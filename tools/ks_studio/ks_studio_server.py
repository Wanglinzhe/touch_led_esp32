#!/usr/bin/env python3
"""
KS Photonics Debug Box — Desktop Studio Local Backend (Pure Python stdlib).

Connects ONLY to STM32G431 USB 2.0 FS CDC (e.g. COM22) over RFC 8439
ChaCha20-Poly1305 AEAD encrypted framing. Provides:
  - Full live telemetry & non-destructive Lissajous polar streaming
  - PC <-> STM32 <-> ESP32 two-way UI synchronization (Setup / Debug / Run / Zero / RstAmp)
  - STC32 P2.4-P2.7 factory debug commands (PIN 8848 gated on UI)
  - Online encrypted firmware updates (STM32 .bin, ESP32 .bin, dual .kspkg) & .kspkg packer
"""
import argparse
import base64
import contextlib
import hashlib
import io
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import threading
import time
import winreg
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

BASE_DIR = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
TOOLS_DIR = Path(__file__).resolve().parent.parent
if not getattr(sys, "frozen", False):
    sys.path.insert(0, str(TOOLS_DIR))
import ks_updater as ku  # noqa: E402

# Live PC Studio encrypted commands (STM32 FW >= 0x2B)
KS_CMD_LIVE_SNAPSHOT = 0x30
KS_CMD_LIVE_POINTS = 0x31
KS_CMD_UI_CONTROL = 0x32
KS_CMD_STC_P2 = 0x33

KS_UI_CMD_APPLY_CONFIG = 1
KS_UI_CMD_START_ACQ = 2
KS_UI_CMD_STOP_ACQ = 3
KS_UI_CMD_ZERO_POS = 4
KS_UI_CMD_RST_AMP = 5
KS_UI_CMD_EXIT_DEBUG = 6
KS_UI_CMD_SELECT_SETUP = 7

UI_CMD_MAP = {
    "ENTER_DEBUG": KS_UI_CMD_APPLY_CONFIG,
    "APPLY_CONFIG": KS_UI_CMD_APPLY_CONFIG,
    "START_ACQ": KS_UI_CMD_START_ACQ,
    "STOP_ACQ": KS_UI_CMD_STOP_ACQ,
    "ZERO_POS": KS_UI_CMD_ZERO_POS,
    "RST_AMP": KS_UI_CMD_RST_AMP,
    "EXIT_DEBUG": KS_UI_CMD_EXIT_DEBUG,
    "SELECT_SETUP": KS_UI_CMD_SELECT_SETUP,
}

LOWER_MODE_TTL = 1 << 0
LOWER_MODE_CAL_OUT_EN = 1 << 1
LOWER_MODE_CORDIC_USE_CAL = 1 << 2
LOWER_UI_FLAG_DEBUG = 1 << 0
LOWER_UI_FLAG_ACQ = 1 << 1

LOWER_STC_P2_CMD_QUERY = 1
LOWER_STC_P2_CMD_APPLY = 2
LOWER_STC_P2_CMD_SAVE = 3
LOWER_STC_P2_CMD_RESET = 4
LOWER_STC_P2_PORT_AUTO = 1 << 5

UI_HTML_PATH = BASE_DIR / "ks_studio_ui.html"

CLIENT_LOCK = threading.Lock()
CLIENT_STATE = {"seen": False, "last_seen": 0.0, "shutdown_at": 0.0}
SERVER_REF = {"srv": None}


def touch_client():
    with CLIENT_LOCK:
        CLIENT_STATE["seen"] = True
        CLIENT_STATE["last_seen"] = time.time()
        CLIENT_STATE["shutdown_at"] = 0.0


def list_com_ports():
    ports = []
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
            i = 0
            while True:
                try:
                    name, val, _ = winreg.EnumValue(key, i)
                    ports.append({"port": val, "dev": name})
                    i += 1
                except OSError:
                    break
    except OSError:
        pass
    def sort_key(item):
        p = item["port"]
        m = re.search(r"(\d+)$", p)
        num = int(m.group(1)) if m else 999
        return (0 if p == "COM22" else (1 if "USBSER" in item["dev"].upper() else 2), num)
    ports.sort(key=sort_key)
    return ports


def parse_live_snapshot(pl: bytes) -> dict:
    if len(pl) < 153 or pl[0] != 0:
        raise RuntimeError(f"Bad LIVE_SNAPSHOT len={len(pl)} st={pl[0] if pl else -1}")
    sync_seq, origin, ui_flags, work_mode, head_pwr, n1, nttl, pitch_nm = struct.unpack_from("<HBBBBHHH", pl, 1)
    vbat_mv, soc, chg, temp_c, pwr_flags = struct.unpack_from("<HBBbB", pl, 13)

    # lower_cordic_telem_t (52 B @ 19..70)
    (pos_nm, pos_active, pos_1vpp, pos_ttl, cycles_1vpp, ttl_edge_rate_hz,
     phase_u16, radius_counts, vpp_avg_mv, sin_vpp_mv, cos_vpp_mv,
     rmin_mv, rmax_mv, dir_1vpp, dir_ttl, sig_q, mode_echo,
     phase_err_ddeg, tv_a, tv_b) = struct.unpack_from("<qiiiIIHHHHHHHbbBBhHH", pl, 19)

    # lower_encoder_t (16 B @ 71..86)
    j2_cnt, j2_idx_pos, j2_idx_cnt, j1_z_seq, j1_z_cnt, enc_flags = struct.unpack_from("<iiHIBB", pl, 71)

    # lower_ttl_wave_t (64 B @ 87..150)
    tw_fs, tw_vel, tw_dph, tw_da, tw_db, tw_cnt, tw_flags = struct.unpack_from("<iihHHBB", pl, 87)
    a_bits = pl[103:119]
    b_bits = pl[119:135]
    z_bits = pl[135:151]
    io_status = pl[151]
    esp_online = pl[152]

    def unpack_bits(raw: bytes, count: int):
        n = min(count, len(raw) * 8)
        return [(raw[i >> 3] >> (i & 7)) & 1 for i in range(n)]

    return {
        "sync_seq": sync_seq,
        "origin": origin,
        "origin_name": {0: "NONE", 1: "ESP32", 2: "PC"}.get(origin, str(origin)),
        "ui_flags": ui_flags,
        "debug_entered": bool(ui_flags & LOWER_UI_FLAG_DEBUG),
        "acquiring": bool((ui_flags & LOWER_UI_FLAG_DEBUG) and (ui_flags & LOWER_UI_FLAG_ACQ)),
        "work_mode": work_mode,
        "is_ttl": bool(work_mode & LOWER_MODE_TTL),
        "cal_out": bool(work_mode & LOWER_MODE_CAL_OUT_EN),
        "head_pwr": head_pwr,
        "interp_1vpp": n1,
        "interp_ttl": nttl,
        "pitch_nm": pitch_nm,
        "power": {
            "vbat_mv": vbat_mv,
            "soc": soc,
            "chg": chg,
            "temp_c": temp_c,
            "flags": pwr_flags,
        },
        "telem": {
            "pos_nm": pos_nm,
            "pos_active": pos_active,
            "pos_1vpp": pos_1vpp,
            "pos_ttl": pos_ttl,
            "cycles_1vpp": cycles_1vpp,
            "ttl_edge_rate_hz": ttl_edge_rate_hz,
            "phase_u16": phase_u16,
            "radius_counts": radius_counts,
            "vpp_avg_mv": vpp_avg_mv,
            "sin_vpp_mv": sin_vpp_mv,
            "cos_vpp_mv": cos_vpp_mv,
            "radius_min_mv": rmin_mv,
            "radius_max_mv": rmax_mv,
            "dir_1vpp": dir_1vpp,
            "dir_ttl": dir_ttl,
            "signal_quality": sig_q,
            "mode_echo": mode_echo,
            "phase_err_ddeg": phase_err_ddeg,
            "tv_a_permille": tv_a,
            "tv_b_permille": tv_b,
        },
        "encoder": {
            "j2_count": j2_cnt,
            "j2_index_pos": j2_idx_pos,
            "j2_index_count": j2_idx_cnt,
            "j1_z_seq": j1_z_seq,
            "j1_z_count": j1_z_cnt,
            "flags": enc_flags,
        },
        "ttl_wave": {
            "sample_rate_hz": tw_fs,
            "vel_edges_s": tw_vel,
            "phase_diff_ddeg": tw_dph,
            "duty_a_permille": tw_da,
            "duty_b_permille": tw_db,
            "sample_count": tw_cnt,
            "flags": tw_flags,
            "a": unpack_bits(a_bits, tw_cnt),
            "b": unpack_bits(b_bits, tw_cnt),
            "z": unpack_bits(z_bits, tw_cnt),
        },
        "io_status": io_status,
        "esp_online": bool(esp_online),
    }


class _LogCapture(io.TextIOBase):
    def __init__(self, manager):
        self.manager = manager
        self._buf = ""

    def write(self, s):
        self._buf += s
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            line = line.strip()
            if line:
                self.manager._on_ota_line(line)
        return len(s)

    def flush(self):
        if self._buf.strip():
            self.manager._on_ota_line(self._buf.strip())
            self._buf = ""


class DeviceManager:
    def __init__(self):
        self.lock = threading.Lock()
        self.cmd_queue = deque()
        self.stop_evt = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)

        self.port = None
        self.want_connected = False
        self.connected = False
        self.last_error = ""
        self.ser = None
        self.sess = None
        self.info = {}
        self.esp_status = {}
        self.snapshot = None
        self.salt = 0

        # Polar Lissajous point ring buffer [seq, r_mv, phase_u16, ts_ms]
        self.points = deque(maxlen=4000)
        self.point_seq = 0
        self.p2_state = None
        self.p2_result_seq = 0

        # OTA job state
        self.ota_running = False
        self.ota_pct = 0
        self.ota_msg = "空闲"
        self.ota_ok = None
        self.ota_logs = deque(maxlen=150)

        self.thread.start()

    def close(self):
        self.stop_evt.set()
        self._disconnect_locked()

    def _disconnect_locked(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.sess = None
        self.connected = False

    def connect(self, port: str):
        with self.lock:
            self.port = port
            self.want_connected = True
            self.last_error = ""
            self._disconnect_locked()
            self.points.clear()
        deadline = time.time() + 3.0
        while time.time() < deadline:
            with self.lock:
                if self.connected:
                    return self.get_status()
                if self.last_error and not self.want_connected:
                    raise RuntimeError(self.last_error)
            time.sleep(0.05)
        with self.lock:
            if not self.connected:
                raise RuntimeError(self.last_error or f"无法连接 {port}")
            return self.get_status()

    def disconnect(self):
        with self.lock:
            self.want_connected = False
            self.last_error = ""
            self._disconnect_locked()
        return {"ok": True}

    def enqueue_ui(self, cmd_name: str, work_mode: int, interp_1vpp: int,
                   interp_ttl: int, pitch_nm: int):
        cmd_id = UI_CMD_MAP.get(cmd_name.upper())
        if cmd_id is None:
            raise ValueError(f"Unknown UI cmd: {cmd_name}")
        evt = threading.Event()
        res_box = {}
        with self.lock:
            if not self.connected or self.ota_running:
                raise RuntimeError("设备未连接或正在固件更新")
            self.cmd_queue.append(("UI", (cmd_id, work_mode, interp_1vpp, interp_ttl, pitch_nm), evt, res_box))
        if not evt.wait(timeout=3.0):
            raise TimeoutError("UI 控制超时")
        if "err" in res_box:
            raise RuntimeError(res_box["err"])
        return res_box["data"]

    def enqueue_stc_p2(self, action: str, mask: int):
        cmap = {
            "QUERY": LOWER_STC_P2_CMD_QUERY,
            "APPLY": LOWER_STC_P2_CMD_APPLY,
            "SAVE": LOWER_STC_P2_CMD_SAVE,
            "RESET": LOWER_STC_P2_CMD_RESET,
        }
        code = cmap.get(action.upper())
        if code is None:
            raise ValueError(f"Unknown STC P2 action: {action}")
        evt = threading.Event()
        res_box = {}
        with self.lock:
            if not self.connected or self.ota_running:
                raise RuntimeError("设备未连接或正在固件更新")
            self.cmd_queue.append(("P2", (code | LOWER_STC_P2_PORT_AUTO, mask & 0x0F), evt, res_box))
        if not evt.wait(timeout=3.0):
            raise TimeoutError("STC P2 指令超时")
        if "err" in res_box:
            raise RuntimeError(res_box["err"])
        return res_box["data"]

    def _on_ota_line(self, line: str):
        with self.lock:
            self.ota_logs.append(line)
            self.ota_msg = line
            m = re.search(r"\((\d+)%\)", line)
            if m:
                self.ota_pct = int(m.group(1))
            elif "Erasing" in line:
                self.ota_pct = max(self.ota_pct, 5)
            elif "COMMIT" in line:
                self.ota_pct = max(self.ota_pct, 96)
            elif "SUCCESS" in line or "COMPLETE" in line:
                self.ota_pct = 100

    def start_ota(self, mode: str, filename: str, raw_bytes: bytes, fw_ver: int):
        with self.lock:
            if self.ota_running:
                raise RuntimeError("已有固件更新任务正在进行")
            if not self.port:
                raise RuntimeError("请先选择并连接 STM32 串口（例如 COM22）")
            port = self.port
            was_wanted = self.want_connected
            self.ota_running = True
            self.ota_pct = 1
            self.ota_ok = None
            self.ota_logs.clear()
            self.ota_msg = f"正在准备升级 {filename} ({len(raw_bytes)} B)..."
            self._disconnect_locked()

        def worker():
            cap = _LogCapture(self)
            try:
                with contextlib.redirect_stdout(cap):
                    if mode == "stm32":
                        ku.do_flash_stm32(port, raw_bytes, fw_ver)
                    elif mode == "esp32":
                        ku.do_flash_esp32(port, raw_bytes)
                    elif mode == "pkg":
                        with tempfile.NamedTemporaryFile(suffix=".kspkg", delete=False) as tf:
                            tf.write(raw_bytes)
                            tmp_path = tf.name
                        try:
                            with zipfile.ZipFile(tmp_path, "r") as zf:
                                manifest = json.loads(zf.read("manifest.json").decode("utf-8"))
                                comps = manifest["components"]
                                if "esp32" in comps:
                                    em = comps["esp32"]
                                    eb = zf.read(em["file"])
                                    if hashlib.sha256(eb).hexdigest() != em["sha256"]:
                                        raise RuntimeError("esp32.bin SHA-256 校验失败")
                                    ku.do_flash_esp32(port, eb)
                                if "stm32" in comps:
                                    sm = comps["stm32"]
                                    sb = zf.read(sm["file"])
                                    if hashlib.sha256(sb).hexdigest() != sm["sha256"]:
                                        raise RuntimeError("stm32.bin SHA-256 校验失败")
                                    ku.do_flash_stm32(port, sb, int(sm["fw_ver"]))
                            print("PACKAGE UPDATE COMPLETE!")
                        finally:
                            with contextlib.suppress(OSError):
                                os.unlink(tmp_path)
                    else:
                        raise ValueError(f"Unsupported OTA mode: {mode}")
                cap.flush()
                with self.lock:
                    self.ota_ok = True
                    self.ota_pct = 100
                    self.ota_msg = "升级成功！正在自动重连设备..."
            except Exception as e:
                cap.flush()
                with self.lock:
                    self.ota_ok = False
                    self.ota_msg = f"升级失败: {e}"
                    self.ota_logs.append(f"ERROR: {e}")
            finally:
                with self.lock:
                    self.ota_running = False
                    self.want_connected = was_wanted

        threading.Thread(target=worker, daemon=True).start()
        return {"ok": True}

    def get_status(self):
        return {
            "connected": self.connected,
            "port": self.port,
            "salt": f"0x{self.salt:08X}" if self.connected else "",
            "error": self.last_error,
            "info": self.info,
            "esp_status": self.esp_status,
            "ota_running": self.ota_running,
        }

    def get_state(self, since_pt_seq: int):
        with self.lock:
            pts = [p for p in self.points if p[0] > since_pt_seq]
            return {
                "connected": self.connected,
                "port": self.port,
                "salt": f"0x{self.salt:08X}" if self.connected else "",
                "error": self.last_error,
                "info": self.info,
                "esp_status": self.esp_status,
                "snapshot": self.snapshot,
                "points": pts,
                "point_seq": self.point_seq,
                "p2_state": self.p2_state,
                "ota_running": self.ota_running,
            }

    def get_ota_status(self):
        with self.lock:
            return {
                "running": self.ota_running,
                "pct": self.ota_pct,
                "msg": self.ota_msg,
                "ok": self.ota_ok,
                "logs": list(self.ota_logs),
            }

    def _loop(self):
        next_snap = 0.0
        next_esp = 0.0
        next_pts = 0.0
        p2_poll_until = 0.0

        while not self.stop_evt.is_set():
            with self.lock:
                ota = self.ota_running
                want = self.want_connected
                port = self.port
                connected = self.connected
            if ota or not want or not port:
                time.sleep(0.05)
                continue

            if not connected:
                try:
                    ser = ku.WinSerial(port)
                    sess = ku.KsSecureSession(ser)
                    hi = sess.handshake(timeout_s=1.2)
                    info = sess.ping(timeout_s=1.2)
                    es = sess.esp_status(timeout_s=1.2) if info["mode"] == 1 else {}
                    with self.lock:
                        self.ser = ser
                        self.sess = sess
                        self.salt = hi["salt"]
                        self.info = info
                        self.esp_status = es
                        self.connected = True
                        self.last_error = ""
                    next_snap = 0.0
                    next_esp = time.time() + 1.5
                    next_pts = 0.0
                except Exception as e:
                    with self.lock:
                        self.last_error = str(e)
                        self._disconnect_locked()
                    time.sleep(0.5)
                continue

            now = time.time()
            try:
                # 1. Process priority UI / STC P2 commands
                while True:
                    with self.lock:
                        item = self.cmd_queue.popleft() if self.cmd_queue else None
                    if item is None:
                        break
                    kind, args, evt, res_box = item
                    try:
                        if kind == "UI":
                            cid, wm, n1, nt, pm = args
                            pl = struct.pack("<BBHHH", cid, wm & 0xFF, n1, nt, pm)
                            r = self.sess.xfer_enc(KS_CMD_UI_CONTROL, pl, timeout_s=1.5)
                            if not r or r[0] != 0:
                                res_box["err"] = f"UI control rejected: {ku.KS_ST_NAMES.get(r[0] if r else -1, r)}"
                            else:
                                seq, uflags, hpwr, ctrl = struct.unpack_from("<HBBB", r, 1)
                                if cid == KS_UI_CMD_START_ACQ:
                                    with self.lock:
                                        self.points.clear()
                                res_box["data"] = {
                                    "sync_seq": seq,
                                    "ui_flags": uflags,
                                    "head_pwr": hpwr,
                                    "ctrl": ctrl,
                                }
                            next_snap = 0.0
                            next_pts = 0.0
                        elif kind == "P2":
                            cflags, mask = args
                            r = self.sess.xfer_enc(KS_CMD_STC_P2, struct.pack("<BB", cflags, mask), timeout_s=1.5)
                            if not r or r[0] != 0 or len(r) < 7:
                                res_box["err"] = "STC P2 command failed"
                            else:
                                p2 = {
                                    "current_mask": r[1],
                                    "eeprom_mask": r[2],
                                    "state": r[3],
                                    "stc_status": r[4],
                                    "ack_seq": r[5],
                                    "active_port": r[6],
                                }
                                with self.lock:
                                    self.p2_state = p2
                                p2_poll_until = time.time() + 1.2
                                res_box["data"] = p2
                    except Exception as e:
                        res_box["err"] = str(e)
                        raise
                    finally:
                        evt.set()

                # 2. Poll STC P2 result shortly after command
                if now < p2_poll_until:
                    r = self.sess.xfer_enc(KS_CMD_STC_P2, b"\x00\x00", timeout_s=0.6)
                    if r and r[0] == 0 and len(r) >= 7:
                        with self.lock:
                            self.p2_state = {
                                "current_mask": r[1],
                                "eeprom_mask": r[2],
                                "state": r[3],
                                "stc_status": r[4],
                                "ack_seq": r[5],
                                "active_port": r[6],
                            }
                        if (r[3] & 0x02) == 0:  # not BUSY
                            p2_poll_until = 0.0

                # 3. Poll live snapshot (~20 Hz)
                if now >= next_snap and self.info.get("stm_fw", 0) >= 0x2B:
                    r = self.sess.xfer_enc(KS_CMD_LIVE_SNAPSHOT, b"", timeout_s=0.8)
                    snap = parse_live_snapshot(r)
                    with self.lock:
                        self.snapshot = snap
                    next_snap = now + 0.05

                # 4. Poll non-destructive Lissajous points (~35 Hz while acquiring)
                acquiring = self.snapshot and self.snapshot.get("acquiring")
                if acquiring and now >= next_pts and self.info.get("stm_fw", 0) >= 0x2B:
                    r = self.sess.xfer_enc(KS_CMD_LIVE_POINTS, b"", timeout_s=0.8)
                    if r and r[0] == 0 and len(r) >= 4:
                        n = r[1]
                        ts_ms = int(time.time() * 1000)
                        with self.lock:
                            for i in range(n):
                                r0, ph0, r1, ph1 = struct.unpack_from("<HHHH", r, 4 + i * 8)
                                self.point_seq += 1
                                self.points.append((self.point_seq, r0, ph0, ts_ms))
                                self.point_seq += 1
                                self.points.append((self.point_seq, r1, ph1, ts_ms))
                    next_pts = now + 0.025

                # 5. Refresh ESP32 OTA status every 2 s
                if now >= next_esp and self.info.get("mode") == 1:
                    es = self.sess.esp_status(timeout_s=0.8)
                    with self.lock:
                        self.esp_status = es
                    next_esp = now + 2.0

                time.sleep(0.008)
            except Exception as e:
                with self.lock:
                    self.last_error = str(e)
                    self._disconnect_locked()
                time.sleep(0.3)


MANAGER = DeviceManager()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send_json(self, code: int, obj):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self):
        ln = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(ln) if ln > 0 else b"{}"
        return json.loads(raw.decode("utf-8"))

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            touch_client()
            html = UI_HTML_PATH.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return
        if u.path == "/api/ports":
            touch_client()
            return self._send_json(200, {"ports": list_com_ports()})
        if u.path == "/api/state":
            touch_client()
            qs = parse_qs(u.query)
            since = int(qs.get("since", ["0"])[0])
            return self._send_json(200, MANAGER.get_state(since))
        if u.path == "/api/ota/status":
            touch_client()
            return self._send_json(200, MANAGER.get_ota_status())
        self._send_json(404, {"error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        if u.path == "/api/shutdown":
            with CLIENT_LOCK:
                if not MANAGER.ota_running:
                    CLIENT_STATE["shutdown_at"] = time.time() + 1.8
            return self._send_json(200, {"ok": True})
        touch_client()
        try:
            body = self._read_json()
            if u.path == "/api/connect":
                return self._send_json(200, MANAGER.connect(body["port"]))
            if u.path == "/api/disconnect":
                return self._send_json(200, MANAGER.disconnect())
            if u.path == "/api/ui":
                data = MANAGER.enqueue_ui(
                    body["cmd"],
                    int(body.get("work_mode", LOWER_MODE_CAL_OUT_EN)),
                    int(body.get("interp_1vpp", 256)),
                    int(body.get("interp_ttl", 5)),
                    int(body.get("pitch_nm", 20000)),
                )
                return self._send_json(200, {"ok": True, "data": data})
            if u.path == "/api/stc_p2":
                data = MANAGER.enqueue_stc_p2(body["action"], int(body.get("mask", 0x0D)))
                return self._send_json(200, {"ok": True, "data": data})
            if u.path == "/api/ota/flash":
                raw = base64.b64decode(body["data_b64"])
                fw_ver = int(str(body.get("fw_ver", "0x2B")), 0)
                return self._send_json(200, MANAGER.start_ota(body["mode"], body.get("filename", "fw.bin"), raw, fw_ver))
            if u.path == "/api/ota/pack":
                manifest = {"format": "kspkg-v1", "created_at": int(time.time()), "components": {}}
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                    if body.get("esp32_b64"):
                        eb = base64.b64decode(body["esp32_b64"])
                        zf.writestr("esp32.bin", eb)
                        manifest["components"]["esp32"] = {
                            "file": "esp32.bin", "size": len(eb),
                            "sha256": hashlib.sha256(eb).hexdigest(),
                            "fw_ver": int(str(body.get("esp32_ver", "0x11")), 0),
                        }
                    if body.get("stm32_b64"):
                        sb = base64.b64decode(body["stm32_b64"])
                        zf.writestr("stm32.bin", sb)
                        manifest["components"]["stm32"] = {
                            "file": "stm32.bin", "size": len(sb),
                            "sha256": hashlib.sha256(sb).hexdigest(),
                            "crc32": f"0x{ku.crc32_ieee(sb):08X}",
                            "fw_ver": int(str(body.get("stm32_ver", "0x2B")), 0),
                        }
                    zf.writestr("manifest.json", json.dumps(manifest, indent=2))
                return self._send_json(200, {
                    "ok": True,
                    "filename": body.get("out_name", "ks_debug_bundle.kspkg"),
                    "data_b64": base64.b64encode(buf.getvalue()).decode("ascii"),
                    "size": len(buf.getvalue()),
                })
            return self._send_json(404, {"error": "not found"})
        except Exception as e:
            return self._send_json(400, {"ok": False, "error": str(e)})


def launch_app_window(url: str):
    profile_dir = os.path.join(tempfile.gettempdir(), "ks_studio_edge_profile")
    edge_paths = [
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    ]
    for p in edge_paths:
        if os.path.exists(p):
            subprocess.Popen([
                p,
                f"--app={url}",
                "--window-size=1280,840",
                f"--user-data-dir={profile_dir}",
                "--no-first-run",
                "--disable-extensions",
            ])
            return
    import webbrowser
    webbrowser.open(url)


def start_auto_exit_watchdog():
    def _watch():
        while True:
            time.sleep(0.4)
            with CLIENT_LOCK:
                seen = CLIENT_STATE["seen"]
                last_seen = CLIENT_STATE["last_seen"]
                shutdown_at = CLIENT_STATE["shutdown_at"]
            if not seen or MANAGER.ota_running:
                continue
            now = time.time()
            if (shutdown_at > 0.0 and now >= shutdown_at) or ((now - last_seen) > 12.0):
                MANAGER.close()
                srv = SERVER_REF["srv"]
                if srv is not None:
                    srv.shutdown()
                return
    threading.Thread(target=_watch, daemon=True).start()


def main():
    ku.crypto_self_test()
    ap = argparse.ArgumentParser()
    ap.add_argument("--http-port", type=int, default=0)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--auto-exit", action="store_true", default=bool(getattr(sys, "frozen", False)))
    ap.add_argument("--no-auto-exit", action="store_true")
    args = ap.parse_args()

    srv = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    SERVER_REF["srv"] = srv
    port = srv.server_address[1]
    url = f"http://127.0.0.1:{port}/"
    print(f"KS Studio running at {url}", flush=True)
    if args.auto_exit and not args.no_auto_exit:
        start_auto_exit_watchdog()
    if not args.no_browser:
        launch_app_window(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        MANAGER.close()
        srv.server_close()


if __name__ == "__main__":
    main()

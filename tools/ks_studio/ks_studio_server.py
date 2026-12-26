#!/usr/bin/env python3
"""
KS Photonics Debug Box — Desktop Studio Local Backend (Pure Python stdlib).

Connects to the debug box over USB CDC with RFC 8439 ChaCha20-Poly1305 AEAD
framing (internal, not exposed in the end-user UI). Supports BOTH display-equipped
(with ESP32-S3) and headless (without ESP32-S3) hardware variants, and checks
a remote encrypted update feed (`latest.json` + `latest.ksenc`) automatically.
"""
import argparse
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
import urllib.request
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

# Live PC Studio commands (FW >= 0x2B, encrypted on wire)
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
KS_UI_CMD_SET_LANG = 8

UI_CMD_MAP = {
    "ENTER_DEBUG": KS_UI_CMD_APPLY_CONFIG,
    "APPLY_CONFIG": KS_UI_CMD_APPLY_CONFIG,
    "START_ACQ": KS_UI_CMD_START_ACQ,
    "STOP_ACQ": KS_UI_CMD_STOP_ACQ,
    "ZERO_POS": KS_UI_CMD_ZERO_POS,
    "RST_AMP": KS_UI_CMD_RST_AMP,
    "EXIT_DEBUG": KS_UI_CMD_EXIT_DEBUG,
    "SELECT_SETUP": KS_UI_CMD_SELECT_SETUP,
    "SET_LANG": KS_UI_CMD_SET_LANG,
}

LOWER_MODE_TTL = 1 << 0
LOWER_MODE_CAL_OUT_EN = 1 << 1
LOWER_UI_FLAG_DEBUG = 1 << 0
LOWER_UI_FLAG_ACQ = 1 << 1
LOWER_UI_FLAG_LANG_ZH = 1 << 2

LOWER_STC_P2_CMD_QUERY = 1
LOWER_STC_P2_CMD_APPLY = 2
LOWER_STC_P2_CMD_SAVE = 3
LOWER_STC_P2_CMD_RESET = 4
LOWER_STC_P2_PORT_AUTO = 1 << 5

DEFAULT_UPDATE_URL = (
    "https://raw.githubusercontent.com/Wanglinzhe/touch_led_esp32/"
    "feature/lower-board-i2c/releases/latest.json"
)

UI_HTML_PATH = BASE_DIR / "ks_studio_ui.html"

CLIENT_LOCK = threading.Lock()
CLIENT_STATE = {"seen": False, "last_seen": 0.0, "shutdown_at": 0.0}
SERVER_REF = {"srv": None}


def resolve_update_url(cli_url: str = "") -> str:
    if cli_url:
        return cli_url
    try:
        cfg_path = Path(os.environ.get("LOCALAPPDATA", "")) / "KS_Photonics_Studio" / "update_config.json"
        if cfg_path.is_file():
            cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
            if cfg.get("manifest_url"):
                return str(cfg["manifest_url"])
    except Exception:
        pass
    return DEFAULT_UPDATE_URL


def fetch_url_bytes(url: str, timeout_s: float = 15.0) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "KS-Photonics-Studio/1.0", "Cache-Control": "no-cache"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return resp.read()


def touch_client():
    with CLIENT_LOCK:
        CLIENT_STATE["seen"] = True
        CLIENT_STATE["last_seen"] = time.time()
        CLIENT_STATE["shutdown_at"] = 0.0


def list_com_ports():
    tier1, tier2 = ku.find_candidate_com_ports()
    ports = [{"port": p, "dev": "VID_0483&PID_5740"} for p in tier1]
    ports.extend({"port": p, "dev": "OTHER"} for p in tier2)
    return ports


def parse_live_snapshot(pl: bytes) -> dict:
    if len(pl) < 153 or pl[0] != 0:
        raise RuntimeError(f"Bad snapshot len={len(pl)} st={pl[0] if pl else -1}")
    sync_seq, origin, ui_flags, work_mode, head_pwr, n1, nttl, pitch_nm = struct.unpack_from("<HBBBBHHH", pl, 1)
    vbat_mv, soc, chg, temp_c, pwr_flags = struct.unpack_from("<HBBbB", pl, 13)

    (pos_nm, pos_active, pos_1vpp, pos_ttl, cycles_1vpp, ttl_edge_rate_hz,
     phase_u16, radius_counts, vpp_avg_mv, sin_vpp_mv, cos_vpp_mv,
     rmin_mv, rmax_mv, dir_1vpp, dir_ttl, sig_q, mode_echo,
     phase_err_ddeg, tv_a, tv_b) = struct.unpack_from("<qiiiIIHHHHHHHbbBBhHH", pl, 19)

    j2_cnt, j2_idx_pos, j2_idx_cnt, j1_z_seq, j1_z_cnt, enc_flags = struct.unpack_from("<iiHIBB", pl, 71)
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
        "ui_flags": ui_flags,
        "debug_entered": bool(ui_flags & LOWER_UI_FLAG_DEBUG),
        "acquiring": bool((ui_flags & LOWER_UI_FLAG_DEBUG) and (ui_flags & LOWER_UI_FLAG_ACQ)),
        "lang_zh": bool(ui_flags & LOWER_UI_FLAG_LANG_ZH),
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


class _SanitizedOtaCapture(io.TextIOBase):
    """Maps low-level updater progress to clean Chinese status text (hides chip/crypto names)."""
    def __init__(self, manager, base_pct: int, span_pct: int, label: str):
        self.manager = manager
        self.base_pct = base_pct
        self.span_pct = span_pct
        self.label = label
        self._buf = ""

    def write(self, s):
        self._buf += s
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            m = re.search(r"\((\d+)%\)", line)
            if m:
                sub = int(m.group(1))
                pct = self.base_pct + (sub * self.span_pct) // 100
                self.manager._set_update_progress(pct, f"{self.label} ({pct}%)...")
            elif "Erasing" in line:
                self.manager._set_update_progress(self.base_pct + 2, "正在准备写入固件...")
            elif "COMMIT" in line:
                self.manager._set_update_progress(self.base_pct + self.span_pct - 2, "正在校验并重启设备...")
        return len(s)

    def flush(self):
        self._buf = ""


class DeviceManager:
    def __init__(self, update_url: str):
        self.update_url = update_url
        self.lock = threading.Lock()
        self.cmd_queue = deque()
        self.stop_evt = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)

        self.port = None
        self.serial_no = ""
        self.want_connected = True
        self.auto_mode = True
        self.scanning = True
        self.initial_scan_done = False
        self.discovered_devices = []
        self.connected = False
        self.last_error = ""
        self.ser = None
        self.sess = None
        self.info = {}
        self.esp_status = {}
        self.snapshot = None
        self.device_uid = ""
        self.unlocked = False
        self.license_perms = 0
        self.i2c_provisioned = False

        self.points = deque(maxlen=4000)
        self.point_seq = 0
        self.p2_state = None

        # Remote encrypted firmware update state (generic UI-facing fields only)
        self.upd_checking = False
        self.upd_last_check = 0.0
        self.upd_meta = None
        self.upd_dismissed_ver = ""
        self.upd_need_stm = False
        self.upd_need_esp = False
        self.upd_running = False
        self.upd_pct = 0
        self.upd_msg = ""
        self.upd_ok = None

        self.thread.start()

    def safe_exit_debug_and_disconnect(self, force_exit_debug: bool = True, timeout_s: float = 0.8):
        with self.lock:
            can_send = self.connected and not self.upd_running
            snap = self.snapshot
        if can_send and (force_exit_debug or (snap and snap.get("debug_entered"))):
            wm = int(snap.get("work_mode", LOWER_MODE_CAL_OUT_EN)) if snap else LOWER_MODE_CAL_OUT_EN
            nt = int(snap.get("interp_ttl", 5)) if snap else 5
            pm = int(snap.get("pitch_nm", 20000)) if snap else 20000
            evt = threading.Event()
            res_box = {}
            with self.lock:
                if self.connected and not self.upd_running:
                    self.cmd_queue.append(("UI", (KS_UI_CMD_EXIT_DEBUG, wm, 2048, nt, pm, 0), evt, res_box))
            evt.wait(timeout=timeout_s)

    def close(self):
        try:
            self.safe_exit_debug_and_disconnect(force_exit_debug=True, timeout_s=0.9)
        except Exception:
            pass
        self.stop_evt.set()
        try:
            if self.thread.is_alive() and threading.current_thread() is not self.thread:
                self.thread.join(timeout=1.2)
        except Exception:
            pass
        with self.lock:
            self.want_connected = False
            self.scanning = False
            self._disconnect_locked()
            self.snapshot = None
            self.port = None
            self.serial_no = ""

    def _disconnect_locked(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.sess = None
        self.connected = False

    def _set_update_progress(self, pct: int, msg: str):
        with self.lock:
            self.upd_pct = max(0, min(100, pct))
            self.upd_msg = msg

    def _recompute_update_need_locked(self):
        meta = self.upd_meta
        if not meta or not self.connected:
            self.upd_need_stm = False
            self.upd_need_esp = False
            return
        cur_stm = int(self.info.get("stm_fw", 0))
        esp_online = bool(self.info.get("esp_online", 0))
        cur_esp = int(self.esp_status.get("esp_fw", 0)) if esp_online else 0
        rem_stm = int(meta.get("stm32_fw", 0))
        rem_esp = int(meta.get("esp32_fw", 0))

        self.upd_need_stm = (rem_stm > 0) and (rem_stm > cur_stm)
        # Headless (no-ESP32) hardware automatically skips display-module firmware
        self.upd_need_esp = esp_online and (rem_esp > 0) and (rem_esp > cur_esp)

    def _trigger_update_check(self, force: bool = False):
        with self.lock:
            if self.upd_checking or self.upd_running or not self.update_url:
                return
            if not force and (time.time() - self.upd_last_check) < 120.0:
                self._recompute_update_need_locked()
                return
            self.upd_checking = True
            self.upd_last_check = time.time()
            url = self.update_url

        def worker():
            try:
                raw = fetch_url_bytes(url, timeout_s=6.0)
                meta = json.loads(raw.decode("utf-8"))
                if meta.get("pkg_url") and meta.get("version"):
                    with self.lock:
                        self.upd_meta = meta
                        self._recompute_update_need_locked()
            except Exception:
                # Silent when offline / unreachable
                pass
            finally:
                with self.lock:
                    self.upd_checking = False

        threading.Thread(target=worker, daemon=True).start()

    def dismiss_update(self):
        with self.lock:
            if self.upd_meta:
                self.upd_dismissed_ver = str(self.upd_meta.get("version", ""))
        return {"ok": True}

    def accept_update(self):
        with self.lock:
            if self.upd_running:
                return {"ok": True}
            if not self.connected or not self.port:
                raise RuntimeError("设备未连接")
            if not self.upd_meta or not (self.upd_need_stm or self.upd_need_esp):
                raise RuntimeError("当前已是最新版本固件")

            port = self.port
            meta = dict(self.upd_meta)
            need_stm = self.upd_need_stm
            need_esp = self.upd_need_esp
            was_wanted = self.want_connected

            self.upd_running = True
            self.upd_pct = 2
            self.upd_ok = None
            self.upd_msg = "正在下载固件更新包..."
            self._disconnect_locked()

        def worker():
            try:
                pkg_url = str(meta["pkg_url"])
                enc_bytes = fetch_url_bytes(pkg_url, timeout_s=60.0)
                want_sha = str(meta.get("pkg_sha256", "")).lower()
                if want_sha and hashlib.sha256(enc_bytes).hexdigest().lower() != want_sha:
                    raise RuntimeError("更新包校验失败，请重试")

                self._set_update_progress(10, "正在校验固件更新包...")
                plain_zip = ku.decrypt_ksenc_package(enc_bytes)

                with zipfile.ZipFile(io.BytesIO(plain_zip), "r") as zf:
                    manifest_raw = zf.read("manifest.json")
                    if "manifest.sig" not in zf.namelist():
                        raise RuntimeError("固件包缺少数字签名")
                    manifest_sig = zf.read("manifest.sig")
                    guard = getattr(sys, "_ks_guard_dll", None)
                    if guard is not None:
                        if len(manifest_sig) != 64 or guard.ks_guard_verify_sig(
                            manifest_raw, len(manifest_raw), manifest_sig
                        ) != 1:
                            raise RuntimeError("固件包签名校验失败")
                    else:
                        import ks_sign_pubkey as kp
                        from cryptography.hazmat.primitives import hashes
                        from cryptography.hazmat.primitives.asymmetric import ec, utils
                        if len(manifest_sig) != 64:
                            raise RuntimeError("固件包签名格式无效")
                        pub = ec.EllipticCurvePublicKey.from_encoded_point(
                            ec.SECP256R1(), kp.KS_SIGN_PUBKEY_UNCOMPRESSED
                        )
                        r = int.from_bytes(manifest_sig[:32], "big")
                        s = int.from_bytes(manifest_sig[32:], "big")
                        try:
                            pub.verify(utils.encode_dss_signature(r, s), manifest_raw, ec.ECDSA(hashes.SHA256()))
                        except Exception:
                            raise RuntimeError("固件包签名校验失败")
                    inner_manifest = json.loads(manifest_raw.decode("utf-8"))
                    comps = inner_manifest.get("components", {})

                    if need_esp and "esp32" in comps:
                        em = comps["esp32"]
                        eb = zf.read(em["file"])
                        if hashlib.sha256(eb).hexdigest().lower() != str(em["sha256"]).lower():
                            raise RuntimeError("固件包内容校验失败")
                        cap = _SanitizedOtaCapture(self, 12, 62 if need_stm else 83, "正在更新固件")
                        with contextlib.redirect_stdout(cap):
                            ku.do_flash_esp32(port, eb)

                    if need_stm and "stm32" in comps:
                        sm = comps["stm32"]
                        sb = zf.read(sm["file"])
                        if hashlib.sha256(sb).hexdigest().lower() != str(sm["sha256"]).lower():
                            raise RuntimeError("固件包内容校验失败")
                        base_p = 74 if (need_esp and "esp32" in comps) else 12
                        span_p = 22 if (need_esp and "esp32" in comps) else 83
                        cap = _SanitizedOtaCapture(self, base_p, span_p, "正在写入固件")
                        with contextlib.redirect_stdout(cap):
                            ku.do_flash_stm32(port, sb, int(sm["fw_ver"]))

                with self.lock:
                    self.upd_ok = True
                    self.upd_pct = 100
                    self.upd_msg = "更新完成！正在重新连接..."
                    self.upd_need_stm = False
                    self.upd_need_esp = False
            except Exception as e:
                with self.lock:
                    self.upd_ok = False
                    self.upd_msg = f"更新失败：{e}"
            finally:
                with self.lock:
                    self.upd_running = False
                    self.auto_mode = True
                    self.want_connected = was_wanted

        threading.Thread(target=worker, daemon=True).start()
        return {"ok": True}

    def _try_open_ks_device(self, port: str, timeout_s: float):
        ser = ku.WinSerial(port)
        try:
            sess = ku.KsSecureSession(ser)
            sess.handshake(timeout_s=timeout_s)
            unlocked = sess.try_auto_unlock()
            info = sess.ping(timeout_s=timeout_s)
            es = {}
            # Headless (no-ESP32) hardware has esp_online=0: never treat as an error
            if unlocked and info["mode"] == 1 and info.get("esp_online") == 1:
                try:
                    es = sess.esp_status(timeout_s=0.8)
                except Exception:
                    es = {}
            return ser, sess, info, es
        except Exception:
            ser.close()
            raise

    def unlock_with_license_file(self, src_path: str) -> dict:
        with self.lock:
            uid_hex = self.device_uid
            connected = self.connected
            sess = self.sess
        meta = ku.install_license_file(src_path, expected_uid_hex=uid_hex if connected else "")
        if connected and sess is not None and meta["uid"] == uid_hex:
            lic_bytes = Path(meta["path"]).read_bytes()
            with self.lock:
                perms = sess.unlock(lic_bytes, timeout_s=2.0)
                self.unlocked = True
                self.license_perms = perms
                if self.info:
                    self.info["unlocked"] = 1
                if self.info.get("mode") == 1 and self.info.get("esp_online") == 1:
                    try:
                        self.esp_status = sess.esp_status(timeout_s=0.8)
                    except Exception:
                        pass
                self._recompute_update_need_locked()
            self._trigger_update_check(force=False)
        return meta

    def connect(self, port: str = ""):
        port = (port or "").strip()
        with self.lock:
            if port:
                self.auto_mode = False
                self.port = port
            else:
                self.auto_mode = True
                self.port = None
            self.want_connected = True
            self.last_error = ""
            self._disconnect_locked()
            self.points.clear()
        deadline = time.time() + 2.5
        while time.time() < deadline:
            with self.lock:
                if self.connected:
                    return self.get_status()
                if not self.auto_mode and self.last_error and not self.want_connected:
                    raise RuntimeError(self.last_error)
            time.sleep(0.05)
        with self.lock:
            if not self.connected:
                if self.auto_mode:
                    return self.get_status()
                raise RuntimeError(self.last_error or f"无法连接 {port}")
            return self.get_status()

    def scan_hardware(self):
        serial_map = ku.get_com_port_serial_map()
        with self.lock:
            if self.connected and self.port:
                dev = {
                    "type": "KS_DEBUG_BOX",
                    "serial": self.serial_no or serial_map.get(self.port, self.port),
                    "port": self.port,
                    "connected": True,
                }
                self.discovered_devices = [dev]
                self.initial_scan_done = True
                return {"ok": True, "devices": [dev]}
            if self.upd_running:
                return {"ok": True, "devices": list(self.discovered_devices)}

        tier1, tier2 = ku.find_candidate_com_ports()
        found_list = []
        for group, to_s in ((tier1, 0.45), (tier2, 0.25)):
            for cand in group:
                if self.stop_evt.is_set():
                    break
                try:
                    ser, _sess, _info, _es = self._try_open_ks_device(cand, timeout_s=to_s)
                    ser.close()
                    found_list.append({
                        "type": "KS_DEBUG_BOX",
                        "serial": serial_map.get(cand, cand),
                        "port": cand,
                        "connected": False,
                    })
                except Exception:
                    pass
            if found_list:
                break

        with self.lock:
            self.discovered_devices = list(found_list)
            self.initial_scan_done = True
            if not found_list:
                self.last_error = "未找到硬件"
            else:
                self.last_error = ""
        return {"ok": True, "devices": found_list}

    def disconnect(self):
        try:
            self.safe_exit_debug_and_disconnect(force_exit_debug=False, timeout_s=0.6)
        except Exception:
            pass
        with self.lock:
            self.want_connected = False
            self.scanning = False
            self.last_error = ""
            self._disconnect_locked()
            self.snapshot = None
            self.port = None
            self.serial_no = ""
            for d in self.discovered_devices:
                d["connected"] = False
        return {"ok": True}

    def enqueue_ui(self, cmd_name: str, work_mode: int, interp_1vpp: int,
                   interp_ttl: int, pitch_nm: int, lang_zh=None):
        cmd_id = UI_CMD_MAP.get(cmd_name.upper())
        if cmd_id is None:
            raise ValueError(f"Unknown UI cmd: {cmd_name}")
        lang_opt = 0 if lang_zh is None else (2 | (1 if lang_zh else 0))
        evt = threading.Event()
        res_box = {}
        with self.lock:
            if not self.connected or self.upd_running:
                raise RuntimeError("设备未连接或正在更新固件")
            self.cmd_queue.append(("UI", (cmd_id, work_mode, interp_1vpp, interp_ttl, pitch_nm, lang_opt), evt, res_box))
        if not evt.wait(timeout=3.0):
            raise TimeoutError("操作超时，请重试")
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
            raise ValueError(f"Unknown P2 action: {action}")
        evt = threading.Event()
        res_box = {}
        with self.lock:
            if not self.connected or self.upd_running:
                raise RuntimeError("设备未连接或正在更新固件")
            self.cmd_queue.append(("P2", (code | LOWER_STC_P2_PORT_AUTO, mask & 0x0F), evt, res_box))
        if not evt.wait(timeout=3.0):
            raise TimeoutError("参数读写超时")
        if "err" in res_box:
            raise RuntimeError(res_box["err"])
        return res_box["data"]

    def get_status(self):
        return {
            "connected": self.connected,
            "unlocked": self.unlocked,
            "device_uid": self.device_uid,
            "i2c_provisioned": self.i2c_provisioned,
            "want_connected": self.want_connected,
            "scanning": self.scanning,
            "initial_scan_done": self.initial_scan_done,
            "port": self.port,
            "serial": self.serial_no,
            "devices": [
                {**d, "connected": bool(self.connected and d.get("port") == self.port)}
                for d in self.discovered_devices
            ],
            "error": self.last_error,
            "updating": self.upd_running,
        }

    def get_state(self, since_pt_seq: int):
        with self.lock:
            pts = [p for p in self.points if p[0] > since_pt_seq]
            ver = str(self.upd_meta.get("version", "")) if self.upd_meta else ""
            available = (
                self.connected
                and not self.upd_running
                and (self.upd_need_stm or self.upd_need_esp)
                and (ver != self.upd_dismissed_ver)
            )
            return {
                "connected": self.connected,
                "want_connected": self.want_connected,
                "scanning": self.scanning,
                "initial_scan_done": self.initial_scan_done,
                "port": self.port,
                "serial": self.serial_no,
                "device_uid": self.device_uid,
                "unlocked": self.unlocked,
                "license_perms": self.license_perms,
                "i2c_provisioned": self.i2c_provisioned,
                "stm_fw": int(self.info.get("stm_fw", 0)) if self.connected else 0,
                "devices": [
                    {**d, "connected": bool(self.connected and d.get("port") == self.port)}
                    for d in self.discovered_devices
                ],
                "error": self.last_error,
                "snapshot": self.snapshot if self.connected else None,
                "points": pts,
                "point_seq": self.point_seq,
                "p2_state": self.p2_state,
                "update": {
                    "available": available,
                    "version": ver,
                    "notes": str(self.upd_meta.get("notes", "")) if self.upd_meta else "",
                    "running": self.upd_running,
                    "pct": self.upd_pct,
                    "msg": self.upd_msg,
                    "ok": self.upd_ok,
                },
            }

    def _loop(self):
        next_snap = 0.0
        next_pts = 0.0
        p2_poll_until = 0.0

        while not self.stop_evt.is_set():
            with self.lock:
                updating = self.upd_running
                want = self.want_connected
                auto_mode = self.auto_mode
                last_port = self.port
                connected = self.connected
            if updating or not want or (not auto_mode and not last_port):
                if not connected:
                    with self.lock:
                        self.scanning = False
                time.sleep(0.05)
                continue

            if not connected:
                with self.lock:
                    self.scanning = True
                found = None
                last_err = ""
                if not auto_mode and last_port:
                    probes = [(last_port, 0.8)]
                else:
                    tier1, tier2 = ku.find_candidate_com_ports()
                    if last_port in tier1:
                        tier1.remove(last_port)
                        tier1.insert(0, last_port)
                    probes = [(p, 0.45) for p in tier1]
                    fallback_probes = [(p, 0.25) for p in tier2]
                probe_groups = [probes] if (not auto_mode) else [probes, fallback_probes]

                for group in probe_groups:
                    for cand, to_s in group:
                        if self.stop_evt.is_set():
                            break
                        with self.lock:
                            if not self.want_connected or self.upd_running:
                                break
                        try:
                            res = self._try_open_ks_device(cand, timeout_s=to_s)
                            found = (cand, res)
                            break
                        except Exception as e:
                            last_err = str(e)
                    if found is not None or self.stop_evt.is_set():
                        break
                    with self.lock:
                        if not self.want_connected or self.upd_running:
                            break

                if found is not None:
                    cand, (ser, sess, info, es) = found
                    serial_map = ku.get_com_port_serial_map()
                    sn = serial_map.get(cand, cand)
                    with self.lock:
                        if self.stop_evt.is_set() or not self.want_connected or self.upd_running:
                            ser.close()
                        else:
                            self.port = cand
                            self.serial_no = sn
                            self.ser = ser
                            self.sess = sess
                            self.info = info
                            self.esp_status = es
                            self.device_uid = str(info.get("uid", sess.uid_hex))
                            self.unlocked = bool(info.get("unlocked", 0))
                            self.license_perms = sess.perms
                            self.i2c_provisioned = bool(info.get("i2c_prov", 0))
                            self.connected = True
                            self.scanning = False
                            self.initial_scan_done = True
                            self.discovered_devices = [{
                                "type": "KS_DEBUG_BOX",
                                "serial": sn,
                                "port": cand,
                                "connected": True,
                            }]
                            self.last_error = ""
                            self._recompute_update_need_locked()
                    if self.connected:
                        self._trigger_update_check(force=False)
                        next_snap = 0.0
                        next_pts = 0.0
                else:
                    stop_after_initial = False
                    with self.lock:
                        if not self.initial_scan_done:
                            self.initial_scan_done = True
                            self.want_connected = False
                            self.scanning = False
                            self.discovered_devices = []
                            self.port = None
                            self.serial_no = ""
                            self.snapshot = None
                            self.last_error = "未找到硬件"
                            stop_after_initial = True
                        elif self.auto_mode:
                            self.port = None
                            self.serial_no = ""
                            self.snapshot = None
                            self.last_error = "未找到硬件"
                        else:
                            self.last_error = last_err
                        self._disconnect_locked()
                    if stop_after_initial:
                        continue
                    # Sleep 0.6s in small slices so disconnect/shutdown/OTA stays instant
                    for _ in range(6):
                        if self.stop_evt.is_set():
                            break
                        with self.lock:
                            if not self.want_connected or self.upd_running:
                                break
                        time.sleep(0.1)
                continue

            now = time.time()
            try:
                while True:
                    with self.lock:
                        item = self.cmd_queue.popleft() if self.cmd_queue else None
                    if item is None:
                        break
                    kind, args, evt, res_box = item
                    try:
                        if kind == "UI":
                            cid, wm, n1, nt, pm, lang_opt = args
                            pl = struct.pack("<BBHHHB", cid, wm & 0xFF, n1, nt, pm, lang_opt & 0xFF)
                            r = self.sess.xfer_enc(KS_CMD_UI_CONTROL, pl, timeout_s=1.5)
                            if not r or r[0] != 0:
                                res_box["err"] = "设备拒绝了当前操作"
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
                                res_box["err"] = "参数命令执行失败"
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
                        if (r[3] & 0x02) == 0:
                            p2_poll_until = 0.0

                if not self.unlocked:
                    time.sleep(0.05)
                    continue

                if now >= next_snap and self.info.get("stm_fw", 0) >= 0x2B:
                    r = self.sess.xfer_enc(KS_CMD_LIVE_SNAPSHOT, b"", timeout_s=0.8)
                    snap = parse_live_snapshot(r)
                    with self.lock:
                        self.snapshot = snap
                    next_snap = now + 0.05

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

                time.sleep(0.008)
            except Exception as e:
                with self.lock:
                    self.last_error = str(e)
                    self._disconnect_locked()
                time.sleep(0.3)


MANAGER = None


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
        self._send_json(404, {"error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        if u.path == "/api/shutdown":
            with CLIENT_LOCK:
                if not MANAGER.upd_running:
                    CLIENT_STATE["shutdown_at"] = time.time() + 1.8
            return self._send_json(200, {"ok": True})
        touch_client()
        try:
            body = self._read_json()
            if u.path == "/api/hardware/scan":
                return self._send_json(200, MANAGER.scan_hardware())
            if u.path == "/api/connect":
                return self._send_json(200, MANAGER.connect(str(body.get("port", "") or "")))
            if u.path == "/api/disconnect":
                return self._send_json(200, MANAGER.disconnect())
            if u.path == "/api/ui":
                data = MANAGER.enqueue_ui(
                    body["cmd"],
                    int(body.get("work_mode", LOWER_MODE_CAL_OUT_EN)),
                    int(body.get("interp_1vpp", 2048)),
                    int(body.get("interp_ttl", 5)),
                    int(body.get("pitch_nm", 20000)),
                )
                return self._send_json(200, {"ok": True, "data": data})
            if u.path == "/api/stc_p2":
                data = MANAGER.enqueue_stc_p2(body["action"], int(body.get("mask", 0x0D)))
                return self._send_json(200, {"ok": True, "data": data})
            if u.path == "/api/update/accept":
                return self._send_json(200, MANAGER.accept_update())
            if u.path == "/api/update/dismiss":
                return self._send_json(200, MANAGER.dismiss_update())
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
            if not seen or MANAGER.upd_running:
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
    global MANAGER
    ku.crypto_self_test()
    ap = argparse.ArgumentParser()
    ap.add_argument("--http-port", type=int, default=0)
    ap.add_argument("--update-url", default="")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--auto-exit", action="store_true", default=bool(getattr(sys, "frozen", False)))
    ap.add_argument("--no-auto-exit", action="store_true")
    args = ap.parse_args()

    MANAGER = DeviceManager(resolve_update_url(args.update_url))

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

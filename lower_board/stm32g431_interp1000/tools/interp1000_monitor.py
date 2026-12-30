#!/usr/bin/env python3
"""
凯上光电 · STM32G431 1Vpp -> 1000x TTL 计数与李萨如调试上位机
Native desktop app (Tkinter + PySerial) — zero browser, zero extra pip deps.

Features:
  - Auto-detects STM32 USB 2.0 FS CDC port (VID:0483 PID:5740)
  - Huge live Count (Self-Decoded A/B), displacement (um / mm @ 5 nm/count), cycles
  - One-click ZERO (also Space hotkey) — clears Target, Emitted, Self-Dec, J2 TIM2 & Z
  - 6-card verification strip: Target / Emitted / Self-Dec / J2 Loopback / Lag+Vel / Z
  - Live dual-trace Lissajous circle (raw vs calibrated) + rolling Count/Velocity chart
  - Live tuning controls (CAL/DRIVE/ZMODE/ZWIDTH/TMIN/LPF/STILL/HYST/DIR/SAVE/PWR/BOOT)
  - CSV data recording export & clean serial disconnect on close

CLI flags:
  --self-test    Verify parsers, unit conversion, CSV export, and UI creation (no serial)
  --live-check   Connect to auto-detected/specified --port for 1.5 s and validate live rows
"""
import argparse
import collections
import csv
import math
import queue
import re
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Deque, Dict, List, Optional, Tuple

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None  # Handled gracefully for --self-test / UI warning

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

NM_PER_COUNT = 5.0        # 20 um / 4000 edges = 5 nm per quadrature edge
EDGES_PER_CYCLE = 4000.0
STD_1VPP_RADIUS = 4914.0  # (1500mV / 2500mV) * 8190 counts @ AFE G=3.0x


def counts_to_vpp(radius_counts: float) -> float:
    return float(radius_counts) / STD_1VPP_RADIUS
CSV_HEADER = [
    "ms", "rs", "rc", "cs", "cc", "rr", "cr", "ph_deg", "emit", "lag", "vel",
    "z_out", "flt", "tgt", "dec", "ill", "j2", "j2z", "cal_ok", "lock", "v5_mv",
]


@dataclass
class StreamSample:
    ms: int = 0
    rs: int = 0
    rc: int = 0
    cs: int = 0
    cc: int = 0
    rr: int = 0
    cr: int = 0
    ph_deg: float = 0.0
    emit: int = 0
    lag: int = 0
    vel: int = 0
    z_out: int = 0
    flt: int = 0
    tgt: int = 0
    dec: int = 0
    ill: int = 0
    j2: int = 0
    j2z: int = 0
    usb_rst: int = 0
    usb_err: int = 0
    usb_susp: int = 0
    usb_drop: int = 0
    usb_pma: int = 0
    cal_ok: int = 0
    lock: int = 0
    v5_mv: int = 0


@dataclass
class StatSnapshot:
    mode: str = "AUTO"
    out_mode: str = "1VPP"
    dac_amp: int = 1067
    dac_off: int = -57
    drive: str = "GPIO"
    tmin_ns: int = 100
    tmin_us: int = 1
    hyst: int = 64
    zwidth: int = 1
    zmode: str = "CYCLE"
    dir_inv: int = 0
    lpf: int = 1
    still: int = 0
    lock: int = 0
    pwr: str = "OFF"
    en_j1: int = 0
    en_j3: int = 0
    v5_mv: int = 0
    cal_valid: int = 0
    fits: int = 0
    sectors: int = 0
    off_s: int = 0
    off_c: int = 0
    gs: int = 16384
    gc: int = 16384
    pk: int = 0
    dphi_deg: float = 0.0
    rms_pct: float = 0.0
    peak_lag: int = 0
    z_in: int = 0
    z_out: int = 0
    flt_text: str = ""
    dec: int = 0
    ill: int = 0
    j2: int = 0
    j2z: int = 0
    usb_rst: int = 0
    usb_err: int = 0
    usb_susp: int = 0
    usb_drop: int = 0
    usb_pma: int = 0


def parse_stream_line(line: str) -> Optional[StreamSample]:
    parts = line.strip().split(",")
    if len(parts) < 13:
        return None
    try:
        s = StreamSample(
            ms=int(parts[0]),
            rs=int(parts[1]),
            rc=int(parts[2]),
            cs=int(parts[3]),
            cc=int(parts[4]),
            rr=int(parts[5]),
            cr=int(parts[6]),
            ph_deg=float(parts[7]),
            emit=int(parts[8]),
            lag=int(parts[9]),
            vel=int(parts[10]),
            z_out=int(parts[11]),
            flt=int(parts[12]),
        )
        if len(parts) >= 21:
            s.tgt = int(parts[13])
            s.dec = int(parts[14])
            s.ill = int(parts[15])
            s.j2 = int(parts[16])
            s.j2z = int(parts[17])
            s.cal_ok = int(parts[18])
            s.lock = int(parts[19])
            s.v5_mv = int(parts[20])
        else:
            s.tgt = s.emit + s.lag
            s.dec = s.emit
        return s
    except ValueError:
        return None


def update_stat_from_line(stat: StatSnapshot, line: str) -> bool:
    ln = line.strip()
    changed = False
    try:
        if ln.startswith("STAT "):
            seen_tmin_ns = False
            for k, v in re.findall(r"(\w+)=([^\s]+)", ln):
                if k == "mode": stat.mode = v
                elif k == "out":
                    stat.out_mode = "1VPP" if v.upper() == "1VPP" else "TTL"
                elif k == "dac_amp": stat.dac_amp = int(v)
                elif k == "dac_off": stat.dac_off = int(v)
                elif k == "drive": stat.drive = v
                elif k == "tmin_ns":
                    stat.tmin_ns = int(v)
                    seen_tmin_ns = True
                elif k == "tmin_us":
                    stat.tmin_us = int(v)
                    if not seen_tmin_ns:
                        stat.tmin_ns = stat.tmin_us * 1000
                elif k == "hyst": stat.hyst = int(v)
                elif k == "zwidth": stat.zwidth = int(v)
                elif k == "zmode": stat.zmode = v
                elif k == "dir": stat.dir_inv = int(v)
                elif k == "lpf": stat.lpf = int(v)
                elif k == "still": stat.still = int(v)
                elif k == "lock": stat.lock = int(v)
                elif k == "pwr": stat.pwr = v
                elif k == "en_j1": stat.en_j1 = int(v)
                elif k == "en_j3": stat.en_j3 = int(v)
                elif k == "v5_mv": stat.v5_mv = int(v)
            changed = True
        elif ln.startswith("CAL "):
            m = re.search(r"off=\((-?\d+),(-?\d+)\)", ln)
            if m:
                stat.off_s, stat.off_c = int(m.group(1)), int(m.group(2))
            for k, v in re.findall(r"(\w+)=([^\s()]+)", ln):
                if k == "valid": stat.cal_valid = int(v)
                elif k == "fits": stat.fits = int(v)
                elif k == "sectors": stat.sectors = int(v, 16)
                elif k == "gs": stat.gs = int(v)
                elif k == "gc": stat.gc = int(v)
                elif k == "pk": stat.pk = int(v)
                elif k == "dphi_deg": stat.dphi_deg = float(v)
                elif k == "rms_pct": stat.rms_pct = float(v)
            changed = True
        elif ln.startswith("OUT "):
            m_z = re.search(r"Z=(\d+)/(\d+)", ln)
            if m_z:
                stat.z_in, stat.z_out = int(m_z.group(1)), int(m_z.group(2))
            m_pl = re.search(r"peak_lag=(\d+)", ln)
            if m_pl:
                stat.peak_lag = int(m_pl.group(1))
            m_f = re.search(r"flt=\[(.*?)\]", ln)
            if m_f:
                stat.flt_text = m_f.group(1).strip()
            changed = True
        elif ln.startswith("CNT "):
            for k, v in re.findall(r"(\w+)=(-?\d+)", ln):
                if k == "dec": stat.dec = int(v)
                elif k == "ill": stat.ill = int(v)
                elif k == "j2": stat.j2 = int(v)
                elif k == "j2z": stat.j2z = int(v)
            changed = True
        elif ln.startswith("USB "):
            for k, v in re.findall(r"(\w+)=(\d+)", ln):
                if k == "rst": stat.usb_rst = int(v)
                elif k == "err": stat.usb_err = int(v)
                elif k == "susp": stat.usb_susp = int(v)
                elif k == "drop": stat.usb_drop = int(v)
                elif k == "pma": stat.usb_pma = int(v)
            changed = True
    except ValueError:
        return False
    return changed


def format_displacement(count: int) -> Tuple[str, str, str]:
    um = count * NM_PER_COUNT / 1000.0
    mm = um / 1000.0
    cyc = count / EDGES_PER_CYCLE
    return f"{um:+,.3f} µm", f"{mm:+,.6f} mm", f"{cyc:+,.4f} 周期"


def detect_stm32_ports() -> Tuple[List[str], Optional[str]]:
    if serial is None:
        return [], None
    ports = list(serial.tools.list_ports.comports())
    names = [p.device for p in ports]
    best = None
    for p in ports:
        if p.vid == 0x0483 and p.pid == 0x5740:
            best = p.device
            break
    if best is None and names:
        for p in ports:
            desc = (p.description or "").upper()
            if "STM" in desc or "USB" in desc:
                best = p.device
                break
    return names, best


class SerialWorker:
    """Non-blocking background serial thread communicating via queues."""

    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self.rx_q: "queue.Queue[Tuple[str, object]]" = queue.Queue()
        self.tx_q: "queue.Queue[str]" = queue.Queue()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._ser = None

    def start(self):
        if serial is None:
            raise RuntimeError("未安装 pyserial，请执行 pip install pyserial")
        self._ser = serial.Serial(self.port, baudrate=self.baud, timeout=0.03, write_timeout=1.5)
        self._ser.reset_input_buffer()
        self._ser.dtr = True
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def send(self, cmd: str):
        self.tx_q.put(cmd)

    def stop(self):
        """Signal worker thread to send STREAM OFF and close handle on its own thread."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.2)
            self._thread = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _run(self):
        buf = bytearray()
        last_stat_t = 0.0
        timeout_streak = 0
        ser = self._ser
        try:
            if ser is None:
                return
            ser.write(b"STAT\r\nSTREAM ON 25\r\n")
            last_stat_t = time.time()
            while not self._stop.is_set():
                try:
                    # Drain outgoing commands without cross-thread flush/races
                    while True:
                        try:
                            cmd = self.tx_q.get_nowait()
                        except queue.Empty:
                            break
                        ser.write((cmd.strip() + "\r\n").encode("ascii", errors="ignore"))
                        timeout_streak = 0

                    # Poll STAT every 1.0 s for Heydemann & USB diagnostics
                    now = time.time()
                    if (now - last_stat_t) >= 1.0:
                        last_stat_t = now
                        ser.write(b"STAT\r\n")
                        timeout_streak = 0

                    n_wait = ser.in_waiting
                    data = ser.read(min(max(n_wait, 1), 2048))
                    if data:
                        timeout_streak = 0
                        buf.extend(data)
                        while True:
                            idx = buf.find(b"\n")
                            if idx < 0:
                                break
                            line = buf[:idx].decode("ascii", errors="replace").strip()
                            del buf[:idx + 1]
                            if not line:
                                continue
                            if line.startswith(("STAT ", "SIG ", "CAL ", "OUT ", "CNT ", "USB ")):
                                self.rx_q.put(("stat", line))
                            elif line.startswith(("OK ", "ERR ")):
                                self.rx_q.put(("msg", line))
                            else:
                                s = parse_stream_line(line)
                                if s is not None:
                                    self.rx_q.put(("sample", s))
                    else:
                        time.sleep(0.005)
                except serial.SerialTimeoutException as e:
                    timeout_streak += 1
                    self.rx_q.put(("warn", f"串口写超时 ({timeout_streak}/3): {e}"))
                    if timeout_streak >= 3:
                        self.rx_q.put(("error", f"连续写超时: {e}"))
                        break
                    time.sleep(0.05)
        except Exception as e:
            self.rx_q.put(("error", str(e)))
        finally:
            if ser is not None:
                try:
                    ser.write(b"STREAM OFF\r\n")
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass
                self._ser = None


class Interp1000MonitorApp:
    kLissajousMax = 100
    kTrendMax = 300
    kLogMax = 50000

    def __init__(self, root: tk.Tk, auto_connect: bool = True):
        self.root = root
        self.root.title("凯上光电 · 1Vpp→1000× TTL 计数与李萨如调试上位机")
        self.root.geometry("1180x760")
        self.root.minsize(1020, 680)
        self.root.configure(bg="#F2F4F8")

        self.worker: Optional[SerialWorker] = None
        self.stat = StatSnapshot()
        self.latest: Optional[StreamSample] = None
        self.connected = False
        self._user_disconnected = False
        self._reconnect_job: Optional[str] = None
        self._reconnect_attempts = 0
        self._controls_synced = False
        self._last_msg = "就绪"

        self.lissajous_pts: Deque[StreamSample] = collections.deque(maxlen=self.kLissajousMax)
        self.trend_pts: Deque[StreamSample] = collections.deque(maxlen=self.kTrendMax)
        self.csv_log: Deque[StreamSample] = collections.deque(maxlen=self.kLogMax)
        self._last_plot_t = 0.0

        self._build_styles()
        self._build_ui()
        self._refresh_ports()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.bind("<space>", self._on_space_zero)
        self.root.after(25, self._poll_ui)

        if auto_connect and self.port_var.get():
            self.root.after(200, self._connect)

    def _build_styles(self):
        st = ttk.Style(self.root)
        try:
            st.theme_use("clam")
        except Exception:
            pass
        st.configure("Card.TFrame", background="#FFFFFF")
        st.configure("TLabel", background="#F2F4F8", font=("Microsoft YaHei UI", 9))

    def _build_ui(self):
        # 1. Top dark header toolbar
        hdr = tk.Frame(self.root, bg="#0F172A", height=52)
        hdr.pack(fill=tk.X, side=tk.TOP)
        hdr.pack_propagate(False)

        tk.Label(
            hdr, text="凯上光电  ·  1Vpp → 1000× TTL 计数调试上位机",
            bg="#0F172A", fg="#F8FAFC", font=("Microsoft YaHei UI", 12, "bold"),
        ).pack(side=tk.LEFT, padx=16)

        self.badge_conn = tk.Label(
            hdr, text="● 未连接", bg="#334155", fg="#E2E8F0",
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=4,
        )
        self.badge_conn.pack(side=tk.LEFT, padx=8)

        self.badge_v5 = tk.Label(
            hdr, text="5V: -- mV", bg="#1E293B", fg="#94A3B8",
            font=("Consolas", 9, "bold"), padx=8, pady=4,
        )
        self.badge_v5.pack(side=tk.LEFT, padx=4)

        self.badge_lock = tk.Label(
            hdr, text="LOCK: --", bg="#1E293B", fg="#94A3B8",
            font=("Consolas", 9, "bold"), padx=8, pady=4,
        )
        self.badge_lock.pack(side=tk.LEFT, padx=4)

        self.badge_flt = tk.Label(
            hdr, text="状态: 正常", bg="#14532D", fg="#DCFCE7",
            font=("Microsoft YaHei UI", 9, "bold"), padx=8, pady=4,
        )
        self.badge_flt.pack(side=tk.LEFT, padx=4)

        # Right side port controls
        self.btn_conn = tk.Button(
            hdr, text="连接", command=self._toggle_connect,
            bg="#2563EB", fg="#FFFFFF", activebackground="#1D4ED8",
            relief=tk.FLAT, font=("Microsoft YaHei UI", 9, "bold"), padx=14, pady=3,
        )
        self.btn_conn.pack(side=tk.RIGHT, padx=(6, 14), pady=10)

        tk.Button(
            hdr, text="刷新", command=self._refresh_ports,
            bg="#334155", fg="#F8FAFC", activebackground="#475569",
            relief=tk.FLAT, font=("Microsoft YaHei UI", 9), padx=10, pady=3,
        ).pack(side=tk.RIGHT, padx=4, pady=10)

        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(hdr, textvariable=self.port_var, width=10, state="readonly")
        self.port_cb.pack(side=tk.RIGHT, padx=6, pady=12)

        tk.Label(hdr, text="串口:", bg="#0F172A", fg="#CBD5E1", font=("Microsoft YaHei UI", 9)).pack(side=tk.RIGHT)

        # 2. Hero DRO panel + ZERO button
        dro = tk.Frame(self.root, bg="#FFFFFF", bd=1, relief=tk.SOLID, highlightbackground="#CBD5E1")
        dro.pack(fill=tk.X, padx=12, pady=(10, 6))

        left_dro = tk.Frame(dro, bg="#FFFFFF")
        left_dro.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=18, pady=10)

        tk.Label(
            left_dro, text="A/B 自解码实时计数 (COUNT, 5 nm/edge · 4000 edges/周期)",
            bg="#FFFFFF", fg="#64748B", font=("Microsoft YaHei UI", 9, "bold"),
        ).pack(anchor="w")

        self.lbl_count = tk.Label(
            left_dro, text="+0", bg="#FFFFFF", fg="#0F172A",
            font=("Consolas", 42, "bold"),
        )
        self.lbl_count.pack(anchor="w")

        sub_row = tk.Frame(left_dro, bg="#FFFFFF")
        sub_row.pack(anchor="w", pady=(2, 0))
        self.lbl_um = tk.Label(sub_row, text="+0.000 µm", bg="#FFFFFF", fg="#0284C7", font=("Consolas", 14, "bold"))
        self.lbl_um.pack(side=tk.LEFT, padx=(0, 18))
        self.lbl_mm = tk.Label(sub_row, text="+0.000000 mm", bg="#FFFFFF", fg="#334155", font=("Consolas", 12))
        self.lbl_mm.pack(side=tk.LEFT, padx=(0, 18))
        self.lbl_cyc = tk.Label(sub_row, text="+0.0000 周期", bg="#FFFFFF", fg="#64748B", font=("Consolas", 12))
        self.lbl_cyc.pack(side=tk.LEFT)

        right_dro = tk.Frame(dro, bg="#FFFFFF")
        right_dro.pack(side=tk.RIGHT, padx=18, pady=10)

        tk.Button(
            right_dro, text="置 零  (ZERO)\n[空格键]", command=self._cmd_zero,
            bg="#16A34A", fg="#FFFFFF", activebackground="#15803D",
            relief=tk.FLAT, font=("Microsoft YaHei UI", 13, "bold"),
            width=14, height=2, cursor="hand2",
        ).pack(side=tk.TOP, pady=(0, 6))

        btn_sub = tk.Frame(right_dro, bg="#FFFFFF")
        btn_sub.pack(side=tk.TOP)
        tk.Button(
            btn_sub, text="保存至 Flash", command=lambda: self._send("SAVE"),
            bg="#0EA5E9", fg="#FFFFFF", relief=tk.FLAT,
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=4,
        ).pack(side=tk.LEFT, padx=3)
        tk.Button(
            btn_sub, text="导出 CSV", command=self._export_csv,
            bg="#475569", fg="#FFFFFF", relief=tk.FLAT,
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=4,
        ).pack(side=tk.LEFT, padx=3)

        # 3. 6-card verification strip
        strip = tk.Frame(self.root, bg="#F2F4F8")
        strip.pack(fill=tk.X, padx=12, pady=(0, 6))
        for i in range(6):
            strip.columnconfigure(i, weight=1, uniform="cards")

        self.cards: Dict[str, Tuple[tk.Label, tk.Label]] = {}
        card_specs = [
            ("tgt",  "目标计数 (Target)",      "0",    "解缠理想边沿"),
            ("emit", "发出计数 (Emitted)",     "0",    "J3 1Vpp 模拟输出"),
            ("dec",  "自解码计数 (Self-Dec)",  "0",    "非法跳变: 0"),
            ("j2",   "J2 硬件回环 (TIM2)",     "0",    "未接回环线"),
            ("vel",  "实时速度 / 滞后",        "0 e/s","lag=0 | 0.00 mm/s"),
            ("z",    "Z 脉冲计数",             "0",    "J2_Z: 0 | CYCLE"),
        ]
        for col, (key, title, val, sub) in enumerate(card_specs):
            f = tk.Frame(strip, bg="#FFFFFF", bd=1, relief=tk.SOLID, highlightbackground="#CBD5E1")
            f.grid(row=0, column=col, sticky="nsew", padx=(0 if col == 0 else 4, 0))
            tk.Label(f, text=title, bg="#FFFFFF", fg="#64748B", font=("Microsoft YaHei UI", 8, "bold")).pack(anchor="w", padx=8, pady=(5, 0))
            lv = tk.Label(f, text=val, bg="#FFFFFF", fg="#0F172A", font=("Consolas", 13, "bold"))
            lv.pack(anchor="w", padx=8)
            ls = tk.Label(f, text=sub, bg="#FFFFFF", fg="#475569", font=("Microsoft YaHei UI", 8))
            ls.pack(anchor="w", padx=8, pady=(0, 5))
            self.cards[key] = (lv, ls)

        # 4. Dual plots row
        plots = tk.Frame(self.root, bg="#F2F4F8")
        plots.pack(fill=tk.BOTH, expand=True, padx=12, pady=(0, 6))

        # Left: Lissajous canvas
        l_box = tk.Frame(plots, bg="#FFFFFF", bd=1, relief=tk.SOLID)
        l_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=False, padx=(0, 6))
        l_hdr = tk.Frame(l_box, bg="#F8FAFC")
        l_hdr.pack(fill=tk.X)
        tk.Label(l_hdr, text="实时李萨如圆 (灰=原始, 绿=矫正后, 虚线=1.000Vpp)", bg="#F8FAFC", fg="#0F172A",
                 font=("Microsoft YaHei UI", 9, "bold")).pack(side=tk.LEFT, padx=8, pady=4)
        tk.Button(l_hdr, text="清轨迹", command=self._clear_plots, bg="#E2E8F0", relief=tk.FLAT,
                  font=("Microsoft YaHei UI", 8), padx=6).pack(side=tk.RIGHT, padx=4, pady=2)
        tk.Button(l_hdr, text="重置校准", command=lambda: self._send("CAL RESET"), bg="#FEE2E2", fg="#991B1B",
                  relief=tk.FLAT, font=("Microsoft YaHei UI", 8), padx=6).pack(side=tk.RIGHT, padx=2, pady=2)

        self.cv_liss = tk.Canvas(l_box, width=320, height=290, bg="#FFFFFF", highlightthickness=0)
        self.cv_liss.pack(padx=6, pady=4)
        self.lbl_cal_info = tk.Label(
            l_box, text="CAL: 等待采集 | 扇区: 0/32 | dphi: 0.00° | RMS: 0.00%",
            bg="#F8FAFC", fg="#334155", font=("Consolas", 8), anchor="w",
        )
        self.lbl_cal_info.pack(fill=tk.X, padx=6, pady=(0, 4))

        # Right: Rolling Count / Velocity trend
        r_box = tk.Frame(plots, bg="#FFFFFF", bd=1, relief=tk.SOLID)
        r_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        r_hdr = tk.Frame(r_box, bg="#F8FAFC")
        r_hdr.pack(fill=tk.X)
        tk.Label(r_hdr, text="实时计数 (蓝) 与速度 (橙) 曲线 — 观察换向与静止锁定",
                 bg="#F8FAFC", fg="#0F172A", font=("Microsoft YaHei UI", 9, "bold")).pack(side=tk.LEFT, padx=8, pady=4)
        self.lbl_trend_info = tk.Label(r_hdr, text="N=0", bg="#F8FAFC", fg="#64748B", font=("Consolas", 8))
        self.lbl_trend_info.pack(side=tk.RIGHT, padx=8)

        self.cv_trend = tk.Canvas(r_box, width=540, height=290, bg="#FFFFFF", highlightthickness=0)
        self.cv_trend.pack(fill=tk.BOTH, expand=True, padx=6, pady=4)

        # 5. Bottom parameter tuning bar
        ctrl = tk.Frame(self.root, bg="#FFFFFF", bd=1, relief=tk.SOLID)
        ctrl.pack(fill=tk.X, padx=12, pady=(0, 6))

        row1 = tk.Frame(ctrl, bg="#FFFFFF")
        row1.pack(fill=tk.X, padx=10, pady=6)

        self.v_out = tk.StringVar(value="1VPP")
        self.v_cal = tk.StringVar(value="AUTO")
        self.v_drv = tk.StringVar(value="GPIO")
        self.v_zmode = tk.StringVar(value="CYCLE")
        self.v_zw = tk.IntVar(value=1)
        self.v_tmin_ns = tk.IntVar(value=100)
        self.v_lpf = tk.IntVar(value=1)
        self.v_still = tk.IntVar(value=0)
        self.v_hyst = tk.IntVar(value=64)
        self.v_dir = tk.IntVar(value=0)

        def add_combo(label, var, values, w=7):
            tk.Label(row1, text=label, bg="#FFFFFF", fg="#334155", font=("Microsoft YaHei UI", 8)).pack(side=tk.LEFT, padx=(6, 2))
            cb = ttk.Combobox(row1, textvariable=var, values=values, width=w, state="readonly")
            cb.pack(side=tk.LEFT, padx=(0, 2))
            return cb

        def add_spin(label, var, lo, hi, w=5, inc=1):
            tk.Label(row1, text=label, bg="#FFFFFF", fg="#334155", font=("Microsoft YaHei UI", 8)).pack(side=tk.LEFT, padx=(6, 2))
            sp = tk.Spinbox(row1, textvariable=var, from_=lo, to=hi, increment=inc, width=w)
            sp.pack(side=tk.LEFT, padx=(0, 2))
            return sp

        add_combo("输出:", self.v_out, ["1VPP", "TTL"], 5)
        add_combo("校准:", self.v_cal, ["AUTO", "FREEZE", "BYPASS"], 7)
        add_combo("驱动:", self.v_drv, ["GPIO", "DAC"], 5)
        add_combo("Z模式:", self.v_zmode, ["CYCLE", "HEAD"], 6)
        add_spin("Z宽:", self.v_zw, 1, 4, 3)
        add_spin("TMIN(ns):", self.v_tmin_ns, 80, 200000, 6, inc=10)
        add_spin("LPF:", self.v_lpf, 0, 6, 3)
        add_spin("STILL:", self.v_still, 0, 32, 3)
        add_spin("HYST:", self.v_hyst, 0, 120, 4)
        add_combo("方向:", self.v_dir, [0, 1], 3)

        tk.Button(
            row1, text="应用参数", command=self._apply_params,
            bg="#2563EB", fg="#FFFFFF", relief=tk.FLAT,
            font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=2,
        ).pack(side=tk.LEFT, padx=(10, 4))

        tk.Button(
            row1, text="极低时延", command=self._cmd_fast,
            bg="#0D9488", fg="#FFFFFF", relief=tk.FLAT,
            font=("Microsoft YaHei UI", 8, "bold"), padx=8, pady=2,
        ).pack(side=tk.LEFT, padx=3)

        self.btn_pwr = tk.Button(
            row1, text="供电: ON/OFF", command=self._toggle_pwr,
            bg="#F59E0B", fg="#FFFFFF", relief=tk.FLAT,
            font=("Microsoft YaHei UI", 8, "bold"), padx=8, pady=2,
        )
        self.btn_pwr.pack(side=tk.LEFT, padx=3)

        tk.Button(
            row1, text="进Bootloader", command=self._cmd_boot,
            bg="#DC2626", fg="#FFFFFF", relief=tk.FLAT,
            font=("Microsoft YaHei UI", 8, "bold"), padx=8, pady=2,
        ).pack(side=tk.RIGHT, padx=2)

        # Status bar
        self.lbl_status = tk.Label(
            self.root, text="提示：接上 J3(A±/B±/Z±) → J2 即可启用硬件 TIM2 编码器回环校验；按空格键一键置零。",
            bg="#E2E8F0", fg="#334155", anchor="w", font=("Microsoft YaHei UI", 8), padx=10, pady=3,
        )
        self.lbl_status.pack(fill=tk.X, side=tk.BOTTOM)

    def _refresh_ports(self):
        names, best = detect_stm32_ports()
        self.port_cb["values"] = names
        if best:
            self.port_var.set(best)
        elif names and self.port_var.get() not in names:
            self.port_var.set(names[0])

    def _cancel_reconnect(self):
        if self._reconnect_job is not None:
            try:
                self.root.after_cancel(self._reconnect_job)
            except Exception:
                pass
            self._reconnect_job = None

    def _toggle_connect(self):
        if self.connected or (self._reconnect_job is not None):
            self._user_disconnect()
        else:
            self._user_disconnected = False
            self._connect()

    def _user_disconnect(self):
        self._user_disconnected = True
        self._cancel_reconnect()
        self._reconnect_attempts = 0
        self._disconnect()

    def _connect(self, silent: bool = False) -> bool:
        port = self.port_var.get().strip()
        if not port:
            if not silent:
                messagebox.showwarning("提示", "未检测到可用串口，请插上 STM32 USB 后点击刷新。")
            return False
        try:
            self._cancel_reconnect()
            worker = SerialWorker(port)
            worker.start()
            self.worker = worker
            self.connected = True
            self._user_disconnected = False
            recovered = self._reconnect_attempts > 0
            self._reconnect_attempts = 0
            self._controls_synced = False
            self.btn_conn.configure(text="断开", bg="#DC2626")
            self.badge_conn.configure(text=f"● 已连接 {port}", bg="#15803D", fg="#FFFFFF")
            if recovered:
                self._set_status(f"已自动恢复连接 {port}。")
            else:
                self._set_status(f"已连接 {port}，实时采样中...")
            return True
        except Exception as e:
            self.worker = None
            if not silent:
                messagebox.showerror("连接失败", f"无法打开 {port}:\n{e}")
            return False

    def _schedule_reconnect(self, reason: str):
        if self._user_disconnected:
            return
        self._cancel_reconnect()
        self._reconnect_attempts += 1
        self.btn_conn.configure(text="取消重连", bg="#B45309")
        self.badge_conn.configure(text=f"● 重连中 ({self._reconnect_attempts})", bg="#D97706", fg="#FFFFFF")
        self._set_status(f"串口异常 ({reason})，1秒后自动重连...")
        self._reconnect_job = self.root.after(1000, self._try_reconnect)

    def _try_reconnect(self):
        self._reconnect_job = None
        if self._user_disconnected or self.connected:
            return
        self._refresh_ports()
        if self._connect(silent=True):
            return
        self._schedule_reconnect("等待设备就绪")

    def _disconnect(self):
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self.connected = False
        if self._reconnect_job is None:
            self.btn_conn.configure(text="连接", bg="#2563EB")
            self.badge_conn.configure(text="● 未连接", bg="#334155", fg="#E2E8F0")
        self._set_status("已断开串口。")

    def _send(self, cmd: str):
        if not self.connected or self.worker is None:
            self._set_status("未连接串口，无法发送命令。")
            return
        self.worker.send(cmd)
        self._set_status(f"已发送: {cmd}")

    def _on_space_zero(self, event):
        if isinstance(event.widget, (tk.Entry, tk.Spinbox, ttk.Combobox)):
            return
        self._cmd_zero()

    def _cmd_zero(self):
        self._send("ZERO")
        self.trend_pts.clear()
        self.csv_log.clear()

    def _apply_params(self):
        cmds = [
            f"OUT {self.v_out.get()}",
            f"CAL {self.v_cal.get()}",
            f"DRIVE {self.v_drv.get()}",
            f"ZMODE {self.v_zmode.get()}",
            f"ZWIDTH {int(self.v_zw.get())}",
            f"TMIN_NS {int(self.v_tmin_ns.get())}",
            f"LPF {int(self.v_lpf.get())}",
            f"STILL {int(self.v_still.get())}",
            f"HYST {int(self.v_hyst.get())}",
            f"DIR {int(self.v_dir.get())}",
        ]
        for c in cmds:
            self._send(c)
        self._set_status("已下发全部参数（如需掉电保存请点击“保存至 Flash”）。")

    def _cmd_fast(self):
        self._controls_synced = False
        self._send("FAST")
        self._send("STAT")
        self._set_status("已下发极低时延预设: TMIN_NS=100 (10 MEdges/s DMA) LPF=1 STILL=0 HYST=64（未拆C30/C31回环可设4000）。")

    def _toggle_pwr(self):
        next_state = "OFF" if self.stat.pwr == "ON" else "ON"
        self._send(f"PWR {next_state}")

    def _cmd_boot(self):
        if not self.connected:
            return
        if messagebox.askyesno("确认重启", "将安全关闭 J1/J3 供电并重启进入 USB Bootloader (0x08000000)，是否继续？"):
            self._send("BOOT")
            self.root.after(200, self._user_disconnect)

    def _clear_plots(self):
        self.lissajous_pts.clear()
        self.trend_pts.clear()

    def _export_csv(self):
        if not self.csv_log:
            messagebox.showinfo("导出 CSV", "当前没有可导出的采样数据。")
            return
        path = filedialog.asksaveasfilename(
            title="导出计数与李萨如采样 CSV",
            defaultextension=".csv",
            initialfile=f"interp1000_log_{time.strftime('%Y%m%d_%H%M%S')}.csv",
            filetypes=[("CSV 文件", "*.csv")],
        )
        if not path:
            return
        rows = list(self.csv_log)
        write_csv_rows(Path(path), rows)
        self._set_status(f"已导出 {len(rows)} 行数据至 {path}")

    def _set_status(self, text: str):
        self._last_msg = text
        self.lbl_status.configure(text=text)

    def _poll_ui(self):
        if self.worker is not None:
            for _ in range(120):
                try:
                    kind, payload = self.worker.rx_q.get_nowait()
                except queue.Empty:
                    break
                if kind == "sample":
                    s: StreamSample = payload  # type: ignore
                    self.latest = s
                    self.lissajous_pts.append(s)
                    self.trend_pts.append(s)
                    self.csv_log.append(s)
                elif kind == "stat":
                    if update_stat_from_line(self.stat, str(payload)):
                        if not self._controls_synced and str(payload).startswith("STAT "):
                            self._sync_controls_from_stat()
                            self._controls_synced = True
                elif kind == "msg":
                    self._set_status(f"设备回复: {payload}")
                elif kind == "warn":
                    self._set_status(f"串口提示: {payload}")
                elif kind == "error":
                    reason = str(payload)
                    self._disconnect()
                    if not self._user_disconnected:
                        self._schedule_reconnect(reason)
                    else:
                        self._set_status(f"串口断开: {reason}")
                    break

        self._update_readouts()
        now = time.time()
        if (now - self._last_plot_t) >= 0.06:
            self._last_plot_t = now
            self._draw_lissajous()
            self._draw_trend()

        self.root.after(25, self._poll_ui)

    def _sync_controls_from_stat(self):
        st = self.stat
        self.v_out.set(st.out_mode)
        self.v_cal.set(st.mode)
        self.v_drv.set(st.drive)
        self.v_zmode.set(st.zmode)
        self.v_zw.set(st.zwidth)
        self.v_tmin_ns.set(st.tmin_ns)
        self.v_lpf.set(st.lpf)
        self.v_still.set(st.still)
        self.v_hyst.set(st.hyst)
        self.v_dir.set(st.dir_inv)

    def _update_readouts(self):
        st = self.stat
        s = self.latest
        cnt = s.dec if s is not None else st.dec
        emit = s.emit if s is not None else cnt
        tgt = s.tgt if s is not None else emit
        lag = s.lag if s is not None else 0
        vel = s.vel if s is not None else 0
        ill = s.ill if s is not None else st.ill
        j2 = s.j2 if s is not None else st.j2
        j2z = s.j2z if s is not None else st.j2z
        z_out = s.z_out if s is not None else st.z_out
        v5 = s.v5_mv if (s is not None and s.v5_mv > 0) else st.v5_mv
        lock = s.lock if s is not None else st.lock

        um_s, mm_s, cyc_s = format_displacement(cnt)
        self.lbl_count.configure(text=f"{cnt:+,d}")
        self.lbl_um.configure(text=um_s)
        self.lbl_mm.configure(text=mm_s)
        self.lbl_cyc.configure(text=cyc_s)

        self.badge_v5.configure(
            text=f"5V: {v5} mV" if v5 else "5V: -- mV",
            fg="#86EFAC" if v5 >= 4200 else "#FCD34D",
        )
        self.badge_lock.configure(
            text="LOCK: 静止锁" if lock else "LOCK: 跟踪中",
            bg="#0369A1" if lock else "#1E293B",
            fg="#E0F2FE" if lock else "#94A3B8",
        )
        if st.flt_text or (s is not None and s.flt != 0):
            ft = st.flt_text or f"0x{s.flt:X}"
            self.badge_flt.configure(text=f"告警: {ft}", bg="#991B1B", fg="#FEE2E2")
        else:
            self.badge_flt.configure(text="状态: 正常", bg="#14532D", fg="#DCFCE7")

        self.cards["tgt"][0].configure(text=f"{tgt:+,d}")
        emit_v, emit_s = self.cards["emit"]
        emit_v.configure(text=f"{emit:+,d}")
        emit_s.configure(text="J3 1Vpp 模拟输出" if st.out_mode == "1VPP" else "TIM7+DMA 输出")

        dec_v, dec_s = self.cards["dec"]
        dec_v.configure(text=f"{cnt:+,d}")
        dec_s.configure(text=f"非法跳变: {ill}", fg="#16A34A" if ill == 0 else "#DC2626")

        j2_v, j2_s = self.cards["j2"]
        j2_v.configure(text=f"{j2:+,d}")
        if j2 == 0 and j2z == 0:
            j2_s.configure(text="未接回环 (J3→J2)", fg="#D97706")
        else:
            diff_j2 = emit - j2
            if diff_j2 == 0:
                j2_s.configure(text="回环一致 (差=0)", fg="#16A34A")
            else:
                j2_s.configure(text=f"差值: {diff_j2:+,d}", fg="#DC2626")

        mm_per_s = vel * NM_PER_COUNT / 1_000_000.0
        self.cards["vel"][0].configure(text=f"{vel:+,d} e/s")
        self.cards["vel"][1].configure(text=f"lag={lag} | {mm_per_s:+.2f} mm/s")

        self.cards["z"][0].configure(text=f"{z_out:,d}")
        self.cards["z"][1].configure(text=f"J2_Z: {j2z} | {st.zmode}")

        sec_cnt = bin(st.sectors).count("1")
        cal_tag = "已锁定" if st.cal_valid else "采集中"
        self.lbl_cal_info.configure(
            text=f"CAL:{cal_tag} ({sec_cnt}/32) off=({st.off_s},{st.off_c}) "
                 f"dphi={st.dphi_deg:+.2f}° rms={st.rms_pct:.2f}% fits={st.fits}"
        )
        self.lbl_trend_info.configure(text=f"N={len(self.trend_pts)}  日志={len(self.csv_log)}")

    def _draw_lissajous(self):
        cv = self.cv_liss
        cv.delete("all")
        w = int(cv["width"])
        h = int(cv["height"])
        cx, cy = w * 0.5, h * 0.52
        full_scale = 6800.0
        scale = (min(w, h) * 0.44) / full_scale
        rad_px = STD_1VPP_RADIUS * scale

        # Grid & nominal 1.000 Vpp reference circle (R=4914)
        cv.create_line(12, cy, w - 12, cy, fill="#E2E8F0")
        cv.create_line(cx, 18, cx, h - 10, fill="#E2E8F0")
        cv.create_oval(cx - rad_px, cy - rad_px, cx + rad_px, cy + rad_px, outline="#64748B", dash=(4, 3), width=1.2)

        pts = list(self.lissajous_pts)
        for p in pts:
            rx = cx + p.rc * scale
            ry = cy - p.rs * scale
            cv.create_oval(rx - 1.5, ry - 1.5, rx + 1.5, ry + 1.5, fill="#CBD5E1", outline="")
        for p in pts:
            gx = cx + p.cc * scale
            gy = cy - p.cs * scale
            cv.create_oval(gx - 2, gy - 2, gx + 2, gy + 2, fill="#16A34A", outline="")
        if pts:
            last = pts[-1]
            lx = cx + last.cc * scale
            ly = cy - last.cs * scale
            cv.create_line(cx, cy, lx, ly, fill="#0284C7", width=1.5)
            cv.create_oval(lx - 4, ly - 4, lx + 4, ly + 4, fill="#0284C7", outline="#FFFFFF")
            cv.create_text(
                8, 6, anchor="nw", fill="#0F172A", font=("Consolas", 8),
                text=f"Raw:{counts_to_vpp(last.rr):.3f}Vpp({last.rr})  "
                     f"Cal:{counts_to_vpp(last.cr):.3f}Vpp({last.cr})  ph={last.ph_deg:+.1f}°",
            )

    def _draw_trend(self):
        cv = self.cv_trend
        cv.delete("all")
        w = max(cv.winfo_width(), 200)
        h = max(cv.winfo_height(), 160)
        pad_l, pad_r, pad_t, pad_b = 76, 56, 22, 22
        pw = w - pad_l - pad_r
        ph = h - pad_t - pad_b

        cv.create_rectangle(pad_l, pad_t, w - pad_r, h - pad_b, outline="#CBD5E1")
        pts = list(self.trend_pts)
        if len(pts) < 2:
            cv.create_text(w * 0.5, h * 0.5, text="等待采样数据...", fill="#94A3B8",
                           font=("Microsoft YaHei UI", 10))
            return

        cnts = [p.dec for p in pts]
        vels = [p.vel for p in pts]
        c_min, c_max = min(cnts), max(cnts)
        if c_max == c_min:
            c_min -= 10
            c_max += 10
        v_abs = max(abs(min(vels)), abs(max(vels)), 100)

        # Zero velocity midline
        vy0 = pad_t + ph * 0.5
        cv.create_line(pad_l, vy0, w - pad_r, vy0, fill="#F1F5F9", dash=(4, 4))

        coords_c: List[float] = []
        coords_v: List[float] = []
        n = len(pts)
        for i, p in enumerate(pts):
            x = pad_l + (i / (n - 1)) * pw
            yc = pad_t + ph - ((p.dec - c_min) / (c_max - c_min)) * ph
            yv = vy0 - (p.vel / v_abs) * (ph * 0.45)
            coords_c.extend((x, yc))
            coords_v.extend((x, yv))

        cv.create_line(*coords_v, fill="#F97316", width=1.4)
        cv.create_line(*coords_c, fill="#2563EB", width=2.0)

        cv.create_text(pad_l - 4, pad_t, anchor="ne", text=f"{c_max:,d}", fill="#2563EB", font=("Consolas", 8))
        cv.create_text(pad_l - 4, h - pad_b, anchor="se", text=f"{c_min:,d}", fill="#2563EB", font=("Consolas", 8))
        cv.create_text(w - pad_r + 4, pad_t, anchor="nw", text=f"+{v_abs}", fill="#F97316", font=("Consolas", 8))
        cv.create_text(w - pad_r + 4, h - pad_b, anchor="sw", text=f"-{v_abs}", fill="#F97316", font=("Consolas", 8))

    def _on_close(self):
        self._user_disconnected = True
        self._cancel_reconnect()
        self._disconnect()
        self.root.destroy()


def write_csv_rows(path: Path, rows: List[StreamSample]):
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        for s in rows:
            w.writerow([
                s.ms, s.rs, s.rc, s.cs, s.cc, s.rr, s.cr, f"{s.ph_deg:.2f}",
                s.emit, s.lag, s.vel, s.z_out, s.flt, s.tgt, s.dec, s.ill,
                s.j2, s.j2z, s.cal_ok, s.lock, s.v5_mv,
            ])


def run_self_test() -> int:
    # 1. Parse 21-column CSV
    sample = parse_stream_line("1234,4000,-100,3900,0,4001,3900,89.50,4000,0,250,1,0,4000,4000,0,4000,1,1,1,4420")
    assert sample is not None
    assert sample.dec == 4000 and sample.j2 == 4000 and sample.ill == 0 and sample.v5_mv == 4420

    # 2. Parse 6-line STAT (incl. USB diagnostics) & malformed-line resilience
    st = StatSnapshot()
    for ln in (
        "STAT mode=AUTO out=1VPP dac_amp=1067 dac_off=-57 drive=GPIO adc_khz=100 tmin_ns=100 tmin_us=1 hyst=90 zwidth=1 zmode=CYCLE dir=0 lpf=4 still=12 lock=1 pwr=ON en_j1=1 en_j3=1 v5_mv=4420",
        "CAL valid=1 fits=20 sectors=0xFFFFFFFF off=(-54,147) gs=13546 gc=14437 pk=-614 dphi_deg=-2.32 rms_pct=1.27",
        "OUT tgt=-893 emit=-893 lag=0 peak_lag=12 vel_e/s=0 Z=1/22 flt=[]",
        "CNT dec=-893 ill=0 j2=-893 j2z=22",
        "USB rst=1 err=2 susp=3 drop=4 pma=5",
    ):
        assert update_stat_from_line(st, ln)
    assert st.dec == -893 and st.j2 == -893 and st.cal_valid == 1 and st.sectors == 0xFFFFFFFF
    assert st.out_mode == "1VPP" and st.dac_amp == 1067 and st.dac_off == -57
    assert st.tmin_ns == 100 and st.tmin_us == 1
    assert st.usb_rst == 1 and st.usb_err == 2 and st.usb_susp == 3 and st.usb_drop == 4 and st.usb_pma == 5
    assert not update_stat_from_line(st, "STAT v5_mv=CORRUPT tmin_us=abc")
    assert not update_stat_from_line(st, "CAL rms_pct=not_a_float")

    # 3. Unit conversion (including standard 1.000 Vpp = 4914 counts)
    um_s, mm_s, cyc_s = format_displacement(4000)
    assert "20.000" in um_s and "0.020000" in mm_s and "1.0000" in cyc_s
    assert abs(counts_to_vpp(4914) - 1.0) < 1e-6

    # 4. CSV export roundtrip
    tmp = Path(__file__).resolve().parent / "_selftest_tmp.csv"
    try:
        write_csv_rows(tmp, [sample])
        assert tmp.exists() and len(tmp.read_text(encoding="utf-8").splitlines()) == 2
    finally:
        tmp.unlink(missing_ok=True)

    # 5. Headless UI build smoke check
    root = tk.Tk()
    root.withdraw()
    app = Interp1000MonitorApp(root, auto_connect=False)
    app.latest = sample
    app.stat = st
    app._update_readouts()
    app._draw_lissajous()
    app._draw_trend()
    root.destroy()
    print("MONITOR SELF-TEST OK.")
    return 0


def run_live_check(port: Optional[str]) -> int:
    if not port:
        _, port = detect_stm32_ports()
    if not port:
        print("ERR: No STM32 port detected", file=sys.stderr)
        return 2
    w = SerialWorker(port)
    w.start()
    samples = 0
    stat_lines = []
    try:
        end = time.time() + 1.6
        while time.time() < end:
            try:
                kind, payload = w.rx_q.get(timeout=0.1)
            except queue.Empty:
                continue
            if kind == "sample":
                samples += 1
            elif kind == "stat":
                stat_lines.append(str(payload))
    finally:
        w.stop()
    print(f"LIVE CHECK {port}: samples={samples}, stat_lines={len(stat_lines)}")
    for ln in stat_lines[:5]:
        print("  " + ln)
    assert samples >= 10, f"Too few live samples: {samples}"
    assert any(ln.startswith("CNT ") for ln in stat_lines), "Missing CNT line in STAT"
    print("LIVE CHECK OK.")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="KS 1Vpp->1000x TTL Monitor")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--live-check", action="store_true")
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    if args.self_test:
        return run_self_test()
    if args.live_check:
        return run_live_check(args.port)

    root = tk.Tk()
    app = Interp1000MonitorApp(root, auto_connect=True)
    if args.port:
        app.port_var.set(args.port)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

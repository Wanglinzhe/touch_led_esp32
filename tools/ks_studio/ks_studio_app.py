#!/usr/bin/env python3
"""
KS Photonics Debug Box — Pure Native Windows Desktop Application (tkinter/ttk/Canvas).

No local web server, no HTTP ports, no browser wrapper.
Reuses DeviceManager from ks_studio_server.py directly in-process.
Guarantees synchronous EXIT_DEBUG (turns off head power, stops acquisition,
resets lower-board debug state) and clean serial port release on window close.
"""
import argparse
import ctypes
import json
import math
import os
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

BASE_DIR = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
TOOLS_DIR = Path(__file__).resolve().parent.parent
if not getattr(sys, "frozen", False):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    sys.path.insert(0, str(TOOLS_DIR))

import ks_updater as ku  # noqa: E402
from ks_studio_server import (  # noqa: E402
    DeviceManager,
    LOWER_MODE_CAL_OUT_EN,
    LOWER_MODE_TTL,
    resolve_update_url,
)

# 1Vpp uses a fixed hidden default of 2048 subdivision (never shown in UI)
FIXED_1VPP_INTERP = 2048
INTERP_TTL = [5, 10, 25, 50, 100, 250, 500, 1000, 2500, 5000, 20000]

ENC_FLAG_J1_Z_LVL = 1
ENC_FLAG_J2_Z_LVL = 2
ENC_FLAG_J1_Z_LATCH = 4
ENC_FLAG_J2_Z_LATCH = 8
ENC_FLAG_J2_Z_VALID = 32

TTL_WAVE_PHASE_VALID = 2
TTL_WAVE_A_LVL = 4
TTL_WAVE_B_LVL = 8
TTL_WAVE_Z_LVL = 16
TTL_WAVE_A_ACTIVE = 64
TTL_WAVE_B_ACTIVE = 128

SIG_OK = 1
SIG_WEAK = 2
SIG_CLIP = 4
SIG_LOST = 8
SIG_USABLE = 64
SIG_PHASE_VALID = 128

# HEIDENHAIN ATS Olive-Cream Palette
C_WIN_BG = "#EDF4C8"
C_CARD_BG = "#F4F9D8"
C_PANEL = "#F8FBE2"
C_BORDER = "#9CA854"
C_HDR = "#D5DF66"
C_HDR_ALT = "#E2EB84"
C_STATUS_BG = "#E6EC96"
C_TOOLBAR_BG = "#EAEAE2"
C_SB_BG = "#F4F6DC"
C_TEXT = "#161A10"
C_SUB = "#2B331C"
C_MUTED = "#4B5536"
C_GREEN = "#168A4E"
C_POS_GREEN = "#006E12"
C_BLUE = "#2074D4"
C_RED = "#D92B2B"
C_AMBER = "#D97706"
C_GRAY_BTN = "#6E7868"

FONT_UI = "Microsoft YaHei UI"
FONT_MONO = "Consolas"

PREFS_PATH = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "KS_Photonics_Studio" / "ui_prefs.json"

I18N = {
    "zh": {
        "title": "凯上调试盒上位机 - KS Photonics Studio",
        "brand": "凯上调试盒",
        "factory": "工厂调试",
        "sb_config": "配置",
        "nav_hw": "配置硬件",
        "nav_lang": "语言选择",
        "nav_lic": "管理产品密钥",
        "conn_unlic": "未授权",
        "lic_hdr": "设备授权管理",
        "lic_cur_uid": "当前设备 ID：",
        "lic_none_dev": "（未连接设备）",
        "lic_st_ok": "已授权",
        "lic_st_lock": "未授权（需导入本机授权文件）",
        "lic_btn_copy": "复制设备 ID",
        "lic_btn_imp": "导入授权文件...",
        "lic_th_uid": "绑定设备 ID",
        "lic_th_id": "授权编号",
        "lic_th_perms": "权限",
        "lic_imp_ok": "授权导入成功！设备已解锁。",
        "lic_imp_saved": "授权文件已校验并保存。",
        "lic_copied": "设备 ID 已复制到剪贴板。",
        "sb_meas": "测量",
        "nav_setup": "读数头选择",
        "nav_debug": "实时调试",
        "conn_ok": "连接正常",
        "conn_search": "搜索设备中...",
        "conn_off": "未连接",
        "hw_prompt": "在该对话框中，选择需要使用的硬件。已找到的硬件在列表中显示。",
        "th_type": "类型",
        "th_serial": "序列号",
        "th_slot": "插槽",
        "hw_type": "凯上调试盒",
        "hw_searching": "正在自动识别硬件...",
        "hw_none": "未检测到硬件，请连接设备后点击“重新扫描”。",
        "hw_found": "已找到 {n} 台硬件设备",
        "hw_conn": "已连接：{p}",
        "btn_rescan": "重新扫描",
        "btn_scanning": "扫描中...",
        "btn_conn": "连接选中硬件",
        "btn_disconn": "断开连接",
        "lang_hdr": "语言选择",
        "selected": "已选中",
        "click_sel": "点击选择",
        "setup_hdr": "读数头类型选择",
        "pwr_on": "读数头供电：已开启",
        "pwr_off": "读数头供电：已关闭",
        "m1_title": "1Vpp 读数头",
        "m1_sub": "A000 正余弦差分信号",
        "mt_title": "TTL 读数头",
        "mt_sub": "KS20-N 数字方波信号",
        "opt_1vpp": "1Vpp 输出选项",
        "cal_desc": "校准输出（CalOut）",
        "ttl_hdr": "TTL 分辨率选择（KS20-N）",
        "sum_1vpp": "1Vpp 读数头 · CalOut: {s}",
        "sum_ttl": "TTL · 分辨率 {r}",
        "btn_enter": "确认并进入调试",
        "no_hw_hdr": "未找到硬件。",
        "no_hw_l1": "该程序无法找到任何硬件！",
        "no_hw_l2": "应进行以下检查：",
        "no_hw_b1": "• 确保已连接硬件并已启动。",
        "no_hw_b2": "• 检查是否已正确安装全部需要的设备。",
        "ok": "OK",
        "st_scan": "正在自动识别设备...",
        "st_off": "未连接",
        "st_upd": "固件更新中...",
        "st_right": "凯上光电 · 凯上调试盒",
        "persist_1vpp": "余辉 500 ms",
        "persist_ttl": "余辉 250 ms",
        "pin_hdr": "工厂调试解锁",
        "pin_prompt": "请输入 4 位调试密码：",
        "pin_ok": "解锁进入",
        "pin_wrong": "密码错误",
        "cancel": "取消",
        "close": "关闭",
        "p2_hdr": "读数头参数调试 (P2.4–P2.7)",
        "p2_swl": "A/B 相模拟幅值（SWL1 / SWL2）",
        "p2_x18": "×1.8（默认）",
        "p2_q": "Q 信号有效电平",
        "p2_p": "P 信号有效电平",
        "p2_hi": "高电平有效 (1)",
        "p2_lo": "低电平有效 (0)",
        "p2_query": "刷新读取",
        "p2_reset": "恢复默认",
        "p2_save": "保存到 EEPROM",
        "p2_close": "关闭并锁定",
        "upd_hdr": "固件更新提醒",
        "upd_found": "发现新版本固件 v{v}",
        "upd_notes": "有可用的固件更新，点击 OK 即可自动更新，或点击“暂不更新”继续使用。",
        "upd_later": "暂不更新",
        "upd_run": "正在更新固件...",
        "upd_done": "更新完成！",
        "upd_fail": "更新失败",
        "done": "完成",
        "upd_no_close": "固件更新正在进行中，请等待完成后再关闭窗口。",
        "conn_fail": "连接失败：",
        "op_fail": "操作失败：",
        "tb_setup": "< 返回设置",
        "tb_start": "开始",
        "tb_stop": "停止",
        "tb_zero": "清零",
        "tb_rst": "重置幅值",
        "tb_cap": "截取 5s",
        "tb_clr": "清除",
        "dbg_plot_1vpp": "李萨如圆   1Vpp",
        "dbg_plot_ttl": "李萨如圆   TTL",
        "dbg_pos_1vpp": "位置测量  [1Vpp]",
        "dbg_pos_ttl": "位置测量  [TTL]",
        "dbg_sig_1vpp": "信号质量  (1Vpp)",
        "dbg_sig_ttl": "信号质量  (TTL)",
        "dir_fwd": "正相 (+)",
        "dir_rev": "反相 (-)",
        "dir_stop": "静止",
        "dir_1ch": "单路异常",
        "q_ok": "正常",
        "q_use": "可用",
        "q_weak": "偏弱",
        "q_clip": "削顶",
        "q_lost": "无信号",
        "lbl_zero": "零位",
    },
    "en": {
        "title": "KS Photonics Studio",
        "brand": "KS Debug Box",
        "factory": "Factory Debug",
        "sb_config": "Configuration",
        "nav_hw": "Configure Hardware",
        "nav_lang": "Language",
        "nav_lic": "Manage Product Keys",
        "conn_unlic": "Unlicensed",
        "lic_hdr": "Device License Management",
        "lic_cur_uid": "Connected Device ID: ",
        "lic_none_dev": "(No device connected)",
        "lic_st_ok": "Licensed",
        "lic_st_lock": "Unlicensed (import matching license)",
        "lic_btn_copy": "Copy Device ID",
        "lic_btn_imp": "Import License...",
        "lic_th_uid": "Bound Device ID",
        "lic_th_id": "License ID",
        "lic_th_perms": "Permissions",
        "lic_imp_ok": "License imported and device unlocked.",
        "lic_imp_saved": "License verified and saved.",
        "lic_copied": "Device ID copied to clipboard.",
        "sb_meas": "Measurement",
        "nav_setup": "Readhead Select",
        "nav_debug": "Live Debug",
        "conn_ok": "Connected",
        "conn_search": "Searching...",
        "conn_off": "Disconnected",
        "hw_prompt": "Select the hardware to use in this dialog. Detected devices are listed below.",
        "th_type": "Type",
        "th_serial": "Serial No.",
        "th_slot": "Port",
        "hw_type": "KS Debug Box",
        "hw_searching": "Scanning for hardware...",
        "hw_none": "No hardware found. Connect the device and click Rescan.",
        "hw_found": "Found {n} device(s)",
        "hw_conn": "Connected: {p}",
        "btn_rescan": "Rescan",
        "btn_scanning": "Scanning...",
        "btn_conn": "Connect Selected",
        "btn_disconn": "Disconnect",
        "lang_hdr": "Language",
        "selected": "ACTIVE",
        "click_sel": "SELECT",
        "setup_hdr": "Readhead Type",
        "pwr_on": "Head Power: ON",
        "pwr_off": "Head Power: OFF",
        "m1_title": "1Vpp Readhead",
        "m1_sub": "A000 Sine/Cosine Analog Signal",
        "mt_title": "TTL Readhead",
        "mt_sub": "KS20-N Digital Quadrature Signal",
        "opt_1vpp": "1Vpp Output Options",
        "cal_desc": "Calibration Output (CalOut)",
        "ttl_hdr": "TTL Resolution (KS20-N)",
        "sum_1vpp": "1Vpp Readhead · CalOut: {s}",
        "sum_ttl": "TTL · Resolution {r}",
        "btn_enter": "Confirm & Enter Debug",
        "no_hw_hdr": "No hardware found.",
        "no_hw_l1": "The program could not find any hardware!",
        "no_hw_l2": "Please check the following:",
        "no_hw_b1": "• Ensure the hardware is connected and powered on.",
        "no_hw_b2": "• Check that all required devices are properly installed.",
        "ok": "OK",
        "st_scan": "Auto-detecting device...",
        "st_off": "Disconnected",
        "st_upd": "Updating firmware...",
        "st_right": "KS Photonics · KS Debug Box",
        "persist_1vpp": "Persistence 500 ms",
        "persist_ttl": "Persistence 250 ms",
        "pin_hdr": "Factory Debug Unlock",
        "pin_prompt": "Enter 4-digit PIN:",
        "pin_ok": "Unlock",
        "pin_wrong": "Wrong PIN",
        "cancel": "Cancel",
        "close": "Close",
        "p2_hdr": "Readhead Parameters (P2.4–P2.7)",
        "p2_swl": "A/B Analog Amplitude (SWL1 / SWL2)",
        "p2_x18": "×1.8 (Default)",
        "p2_q": "Q Signal Polarity",
        "p2_p": "P Signal Polarity",
        "p2_hi": "Active High (1)",
        "p2_lo": "Active Low (0)",
        "p2_query": "Refresh",
        "p2_reset": "Defaults",
        "p2_save": "Save to EEPROM",
        "p2_close": "Close & Lock",
        "upd_hdr": "Firmware Update",
        "upd_found": "New Firmware v{v} Available",
        "upd_notes": "A firmware update is available. Click OK to update now, or Later to continue.",
        "upd_later": "Later",
        "upd_run": "Updating firmware...",
        "upd_done": "Update complete!",
        "upd_fail": "Update failed",
        "done": "Done",
        "upd_no_close": "Firmware update is in progress. Please wait until it finishes.",
        "conn_fail": "Connection failed: ",
        "op_fail": "Operation failed: ",
        "tb_setup": "< Setup",
        "tb_start": "Start",
        "tb_stop": "Stop",
        "tb_zero": "Zero",
        "tb_rst": "Rst Amp",
        "tb_cap": "Capture 5s",
        "tb_clr": "Clear",
        "dbg_plot_1vpp": "X/Y-Display   1Vpp",
        "dbg_plot_ttl": "X/Y-Display   TTL",
        "dbg_pos_1vpp": "Position  [1Vpp]",
        "dbg_pos_ttl": "Position  [TTL]",
        "dbg_sig_1vpp": "Signal  (1Vpp)",
        "dbg_sig_ttl": "Signal  (TTL)",
        "dir_fwd": "FWD (+)",
        "dir_rev": "REV (-)",
        "dir_stop": "STOP",
        "dir_1ch": "1-CH",
        "q_ok": "OK",
        "q_use": "USE",
        "q_weak": "WEAK",
        "q_clip": "CLIP",
        "q_lost": "LOST",
        "lbl_zero": "ZERO",
    },
}


def load_lang_pref() -> str:
    try:
        if PREFS_PATH.is_file():
            d = json.loads(PREFS_PATH.read_text(encoding="utf-8"))
            if d.get("lang") in ("zh", "en"):
                return d["lang"]
    except Exception:
        pass
    return "zh"


def save_lang_pref(lang: str):
    try:
        PREFS_PATH.parent.mkdir(parents=True, exist_ok=True)
        PREFS_PATH.write_text(json.dumps({"lang": lang}, ensure_ascii=False), encoding="utf-8")
    except Exception:
        pass


def fmt_phase(valid: bool, err_ddeg: int) -> str:
    if not valid:
        return "---.-°"
    v = err_ddeg / 10.0
    return f"{'+' if v >= 0 else ''}{v:.1f}°"


def fmt_res_nm(nm: float) -> str:
    if nm >= 1000.0:
        u = nm / 1000.0
        return f"{int(round(u))} um" if abs(u - round(u)) < 1e-3 else f"{u:.3f}".rstrip("0").rstrip(".") + " um"
    return f"{int(round(nm))} nm" if abs(nm - round(nm)) < 1e-3 else f"{nm:.2f}".rstrip("0").rstrip(".") + " nm"


class KsStudioApp:
    def __init__(self, root: tk.Tk, update_url: str, self_test: bool = False):
        self.root = root
        self.self_test = self_test
        self.mgr = DeviceManager(update_url)

        self.lang = load_lang_pref()
        self.active_view = "hw"
        self.sb_collapsed = False
        self.connected = False
        self.unlocked = False
        self.device_uid = ""
        self.debug_entered = False
        self.acquiring = False
        self.work_mode = LOWER_MODE_CAL_OUT_EN
        self.interp_ttl = 5
        self.pitch_nm = 20000

        self.hw_scan_busy = False
        self.no_hw_shown = False
        self.auto_routed = False
        self.selected_port = ""
        self.devices = []
        self.last_sync_seq = -1
        self.lang_synced_on_connect = False
        self.last_stm_fw = 0
        self.last_snap = None
        self.last_port = ""
        self.p2_mask = 0x0D

        self.point_seq = 0
        self.dots = []          # (x_mv, y_mv, ts)
        self.captured_dots = [] # (x_mv, y_mv)
        self.capture_active = False
        self.capture_end = 0.0
        self.last_dot_ts = 0.0

        self.z_flash_until = 0.0
        self.prev_j1z = 0
        self.prev_j2z = 0
        self.z_primed = False

        self.upd_dismissed = False
        self.upd_was_running = False
        self.upd_modal = None
        self.no_hw_modal = None
        self.p2_modal = None
        self.closing = False

        self._setup_window()
        self._build_ui()
        self.apply_language()
        self.apply_visibility()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(60, self._poll_tick)
        self.root.after(40, self._anim_tick)
        if self.self_test:
            self.root.after(150, self._self_test_step)

    def tr(self, key: str) -> str:
        return I18N.get(self.lang, I18N["zh"]).get(key, I18N["zh"].get(key, key))

    def _setup_window(self):
        self.root.title(self.tr("title"))
        self.root.geometry("1260x820")
        self.root.minsize(1024, 680)
        self.root.configure(bg=C_WIN_BG)
        ico = BASE_DIR / "ks_logo.ico"
        if ico.is_file():
            try:
                self.root.iconbitmap(str(ico))
            except Exception:
                pass
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure(
            "KS.Treeview",
            background="#FFFFFF",
            foreground=C_TEXT,
            fieldbackground="#FFFFFF",
            rowheight=30,
            font=(FONT_MONO, 10),
            borderwidth=1,
            relief="solid",
        )
        style.configure(
            "KS.Treeview.Heading",
            background=C_HDR,
            foreground=C_TEXT,
            font=(FONT_UI, 10, "bold"),
            relief="raised",
            padding=(8, 6),
        )
        style.map(
            "KS.Treeview",
            background=[("selected", "#D7F5DF")],
            foreground=[("selected", "#0B4A1E")],
        )

    def _mk_btn(self, parent, text, cmd, bg="#E6ECBE", fg=C_TEXT, border="#7C8758",
                font_sz=9, padx=12, pady=4, bold=True, width=None):
        kw = {
            "text": text,
            "command": cmd,
            "bg": bg,
            "fg": fg,
            "activebackground": bg,
            "activeforeground": fg,
            "font": (FONT_UI, font_sz, "bold" if bold else "normal"),
            "relief": "raised",
            "bd": 1,
            "padx": padx,
            "pady": pady,
            "cursor": "hand2",
            "highlightthickness": 1,
            "highlightbackground": border,
        }
        if width is not None:
            kw["width"] = width
        return tk.Button(parent, **kw)

    def _mk_card(self, parent, hdr_text=""):
        outer = tk.Frame(parent, bg=C_CARD_BG, highlightbackground=C_BORDER, highlightthickness=1)
        hdr = tk.Frame(outer, bg=C_HDR, height=28)
        hdr.pack(fill="x")
        hdr.pack_propagate(False)
        lbl_l = tk.Label(hdr, text=hdr_text, bg=C_HDR, fg=C_TEXT, font=(FONT_UI, 9, "bold"))
        lbl_l.pack(side="left", padx=8)
        lbl_r = tk.Label(hdr, text="", bg=C_HDR, fg=C_TEXT, font=(FONT_MONO, 9, "bold"))
        lbl_r.pack(side="right", padx=8)
        body = tk.Frame(outer, bg=C_CARD_BG)
        body.pack(fill="both", expand=True)
        return outer, hdr, lbl_l, lbl_r, body

    def _build_ui(self):
        # --- Topbar ---
        tb = tk.Frame(self.root, bg="#F2F3EC", height=50, highlightbackground="#B5B9A8", highlightthickness=1)
        tb.pack(fill="x", side="top")
        tb.pack_propagate(False)

        logo_png = BASE_DIR / "ks_logo_topbar.png"
        self._topbar_logo_img = None
        if logo_png.is_file():
            try:
                self._topbar_logo_img = tk.PhotoImage(file=str(logo_png))
                tk.Label(tb, image=self._topbar_logo_img, bg="#F2F3EC", bd=0).pack(side="left", padx=(12, 8), pady=8)
            except Exception:
                pass
        if self._topbar_logo_img is None:
            tk.Label(tb, text="KS", bg="#F2F3EC", fg="#0B3B82", font=(FONT_UI, 13, "bold")).pack(side="left", padx=(12, 8))

        self.lbl_brand = tk.Label(tb, text="", bg="#F2F3EC", fg="#11366C", font=(FONT_UI, 13, "bold"))
        self.lbl_brand.pack(side="left", padx=(0, 12))
        tk.Frame(tb, bg="#C2C7B4", width=1, height=28).pack(side="left", padx=(0, 12))

        self.pill_conn_frm = tk.Frame(tb, bg="#E5E7E3", highlightbackground="#B2B6AE", highlightthickness=1, padx=8, pady=3)
        self.pill_conn_frm.pack(side="left", padx=(0, 8))
        self.pill_dot = tk.Canvas(self.pill_conn_frm, width=10, height=10, bg="#E5E7E3", highlightthickness=0)
        self.pill_dot.pack(side="left", padx=(0, 5))
        self.pill_dot_id = self.pill_dot.create_oval(1, 1, 9, 9, fill="#9CA399", outline="")
        self.lbl_pill_conn = tk.Label(self.pill_conn_frm, text="", bg="#E5E7E3", fg="#4B5248", font=(FONT_UI, 9, "bold"))
        self.lbl_pill_conn.pack(side="left")

        self.pill_pwr_frm = tk.Frame(tb, bg="#E5E7E3", highlightbackground="#B2B6AE", highlightthickness=1, padx=10, pady=3)
        self.pill_pwr_frm.pack(side="left")
        self.lbl_pill_pwr = tk.Label(self.pill_pwr_frm, text="5V: --", bg="#E5E7E3", fg="#4B5248", font=(FONT_MONO, 9, "bold"))
        self.lbl_pill_pwr.pack(side="left")

        self.btn_factory = self._mk_btn(tb, "", self.open_pin_modal, bg=C_AMBER, fg="#FFFFFF", border="#965000")
        self.btn_factory.pack(side="right", padx=12)

        # --- Bottom Status Bar ---
        sb_bar = tk.Frame(self.root, bg=C_STATUS_BG, height=26, highlightbackground=C_BORDER, highlightthickness=1)
        sb_bar.pack(fill="x", side="bottom")
        sb_bar.pack_propagate(False)
        self.lbl_st_left = tk.Label(sb_bar, text="", bg=C_STATUS_BG, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_st_left.pack(side="left", padx=12)
        self.lbl_st_right = tk.Label(sb_bar, text="", bg=C_STATUS_BG, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_st_right.pack(side="right", padx=12)

        # --- Bottom Debug Toolbar (hidden unless connected + debug_entered + active_view == 'debug') ---
        self.debug_toolbar = tk.Frame(self.root, bg=C_TOOLBAR_BG, height=42, highlightbackground="#B5B9A8", highlightthickness=1)
        self.tb_setup = self._mk_btn(self.debug_toolbar, "< Setup", lambda: self.send_ui("EXIT_DEBUG"))
        self.tb_start = self._mk_btn(self.debug_toolbar, "Start", lambda: self.send_ui("START_ACQ"), bg=C_GREEN, fg="#FFF", border="#0F5E34")
        self.tb_stop = self._mk_btn(self.debug_toolbar, "Stop", lambda: self.send_ui("STOP_ACQ"), bg=C_RED, fg="#FFF", border="#8E1616")
        self.tb_zero = self._mk_btn(self.debug_toolbar, "Zero", lambda: self.send_ui("ZERO_POS"))
        self.tb_rst = self._mk_btn(self.debug_toolbar, "Rst Amp", self.on_reset_amp)
        self.tb_cap = self._mk_btn(self.debug_toolbar, "Capture 5s", self.on_capture_5s, bg=C_AMBER, fg="#FFF", border="#965000")
        self.tb_clr = self._mk_btn(self.debug_toolbar, "Clear", self.clear_plot)
        for b in (self.tb_setup, self.tb_start, self.tb_stop, self.tb_zero, self.tb_rst, self.tb_cap, self.tb_clr):
            b.pack(side="left", padx=5, pady=6)

        # --- Center Workspace: Left Collapsible Sidebar + Right Body ---
        ws = tk.Frame(self.root, bg=C_WIN_BG)
        ws.pack(fill="both", expand=True)

        self.sidebar = tk.Frame(ws, bg=C_SB_BG, width=220, highlightbackground=C_BORDER, highlightthickness=1)
        self.sidebar.pack(side="left", fill="y")
        self.sidebar.pack_propagate(False)

        self.sb_hdr = tk.Frame(self.sidebar, bg=C_HDR, height=34, highlightbackground=C_BORDER, highlightthickness=1)
        self.sb_hdr.pack(fill="x")
        self.sb_hdr.pack_propagate(False)
        self.lbl_sb_cfg = tk.Label(self.sb_hdr, text="", bg=C_HDR, fg=C_TEXT, font=(FONT_UI, 10, "bold"))
        self.lbl_sb_cfg.pack(side="left", padx=10)
        self.btn_sb_toggle = tk.Button(
            self.sb_hdr, text="◀", command=self.toggle_sidebar,
            bg="#E9EEBE", fg="#1D3E7A", font=(FONT_UI, 8, "bold"),
            width=2, bd=1, relief="raised", cursor="hand2",
        )
        self.btn_sb_toggle.pack(side="right", padx=4, pady=4)

        self.sb_body = tk.Frame(self.sidebar, bg=C_SB_BG)
        self.sb_body.pack(fill="both", expand=True, pady=4)

        self.nav_hw = self._mk_nav_btn(self.sb_body, lambda: self.navigate("hw"))
        self.nav_hw.pack(fill="x", pady=1)
        self.nav_lang = self._mk_nav_btn(self.sb_body, lambda: self.navigate("lang"))
        self.nav_lang.pack(fill="x", pady=1)
        self.nav_lic = self._mk_nav_btn(self.sb_body, lambda: self.navigate("lic"))
        self.nav_lic.pack(fill="x", pady=1)

        self.sb_meas_grp = tk.Frame(self.sb_body, bg=C_SB_BG)
        self.lbl_sb_meas = tk.Label(
            self.sb_meas_grp, text="", bg=C_HDR, fg=C_TEXT,
            font=(FONT_UI, 9, "bold"), anchor="w", padx=10, pady=5,
        )
        self.lbl_sb_meas.pack(fill="x", pady=(8, 2))
        self.nav_setup = self._mk_nav_btn(self.sb_meas_grp, lambda: self.navigate("setup"))
        self.nav_setup.pack(fill="x", pady=1)
        self.nav_debug = self._mk_nav_btn(self.sb_meas_grp, lambda: self.navigate("debug"))

        self.body = tk.Frame(ws, bg=C_WIN_BG)
        self.body.pack(side="left", fill="both", expand=True, padx=8, pady=8)

        self.page_hw = tk.Frame(self.body, bg=C_WIN_BG)
        self.page_lang = tk.Frame(self.body, bg=C_WIN_BG)
        self.page_lic = tk.Frame(self.body, bg=C_WIN_BG)
        self.page_setup = tk.Frame(self.body, bg=C_WIN_BG)
        self.page_debug = tk.Frame(self.body, bg=C_WIN_BG)

        self._build_hw_page()
        self._build_lang_page()
        self._build_lic_page()
        self._build_setup_page()
        self._build_debug_page()

    def _mk_nav_btn(self, parent, cmd):
        return tk.Button(
            parent, text="", command=cmd, bg=C_SB_BG, fg=C_TEXT,
            activebackground="#DCE89E", activeforeground="#0E4222",
            font=(FONT_UI, 10, "bold"), anchor="w", padx=14, pady=9,
            bd=0, relief="flat", cursor="hand2",
        )

    def _build_hw_page(self):
        box = tk.Frame(self.page_hw, bg="#FFFFFF", highlightbackground=C_BORDER, highlightthickness=1)
        box.pack(fill="both", expand=True)

        self.lbl_hw_prompt = tk.Label(
            box, text="", bg="#FAFDF0", fg=C_TEXT, font=(FONT_UI, 10),
            anchor="w", padx=16, pady=12,
        )
        self.lbl_hw_prompt.pack(fill="x")
        tk.Frame(box, bg="#CFD6AA", height=1).pack(fill="x")

        tbl_wrap = tk.Frame(box, bg="#FFFFFF", padx=16, pady=12)
        tbl_wrap.pack(fill="both", expand=True)
        self.hw_tree = ttk.Treeview(tbl_wrap, columns=("type", "serial", "port"), show="headings", style="KS.Treeview", selectmode="browse")
        self.hw_tree.column("type", width=260, anchor="w")
        self.hw_tree.column("serial", width=400, anchor="w")
        self.hw_tree.column("port", width=180, anchor="w")
        self.hw_tree.pack(fill="both", expand=True)
        self.hw_tree.bind("<<TreeviewSelect>>", self._on_hw_select)
        self.hw_tree.bind("<Double-1>", lambda _e: self.connect_selected_hw())

        self.lbl_hw_empty = tk.Label(tbl_wrap, text="", bg="#FFFFFF", fg=C_MUTED, font=(FONT_UI, 10))
        self.lbl_hw_empty.place(relx=0.5, rely=0.42, anchor="center")

        foot = tk.Frame(box, bg=C_STATUS_BG, highlightbackground=C_BORDER, highlightthickness=1, padx=16, pady=10)
        foot.pack(fill="x", side="bottom")
        self.lbl_hw_status = tk.Label(foot, text="", bg=C_STATUS_BG, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_hw_status.pack(side="left")
        btn_grp = tk.Frame(foot, bg=C_STATUS_BG)
        btn_grp.pack(side="right")
        self.btn_hw_scan = self._mk_btn(btn_grp, "", self.scan_hardware, bg=C_BLUE, fg="#FFF", border="#15488A")
        self.btn_hw_scan.pack(side="left", padx=4)
        self.btn_hw_conn = self._mk_btn(btn_grp, "", self.connect_selected_hw, bg=C_GREEN, fg="#FFF", border="#0F5E34")
        self.btn_hw_conn.pack(side="left", padx=4)
        self.btn_hw_disc = self._mk_btn(btn_grp, "", self.disconnect_hw, bg=C_RED, fg="#FFF", border="#8E1616")
        self.btn_hw_disc.pack(side="left", padx=4)

    def _build_lang_page(self):
        wrap = tk.Frame(self.page_lang, bg=C_WIN_BG)
        wrap.pack(fill="x", padx=24, pady=16)
        card, _, self.lbl_lang_hdr, _, body = self._mk_card(wrap, "")
        card.pack(fill="x")
        grid = tk.Frame(body, bg=C_CARD_BG, padx=18, pady=18)
        grid.pack(fill="x")
        grid.columnconfigure(0, weight=1, uniform="lg")
        grid.columnconfigure(1, weight=1, uniform="lg")

        self.lang_zh_frm, self.lang_zh_badge = self._mk_select_card(grid, "简体中文", "Chinese (Simplified)", lambda: self.set_lang("zh"))
        self.lang_zh_frm.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.lang_en_frm, self.lang_en_badge = self._mk_select_card(grid, "English", "英语", lambda: self.set_lang("en"))
        self.lang_en_frm.grid(row=0, column=1, sticky="nsew", padx=(8, 0))

    def _build_lic_page(self):
        wrap = tk.Frame(self.page_lic, bg=C_WIN_BG)
        wrap.pack(fill="both", expand=True, padx=24, pady=16)
        card, _, self.lbl_lic_hdr, self.lbl_lic_badge, body = self._mk_card(wrap, "")
        card.pack(fill="both", expand=True)

        top = tk.Frame(body, bg="#FAFDF0", padx=18, pady=16)
        top.pack(fill="x")
        self.lbl_lic_uid = tk.Label(top, text="", bg="#FAFDF0", fg=C_TEXT, font=(FONT_MONO, 11, "bold"), anchor="w")
        self.lbl_lic_uid.pack(side="left")
        bgrp = tk.Frame(top, bg="#FAFDF0")
        bgrp.pack(side="right")
        self.btn_lic_copy = self._mk_btn(bgrp, "", self.copy_device_uid, bg=C_BLUE, fg="#FFF", border="#15488A")
        self.btn_lic_copy.pack(side="left", padx=4)
        self.btn_lic_imp = self._mk_btn(bgrp, "", self.import_license_dialog, bg=C_GREEN, fg="#FFF", border="#0F5E34")
        self.btn_lic_imp.pack(side="left", padx=4)
        tk.Frame(body, bg="#CFD6AA", height=1).pack(fill="x")

        tbl_wrap = tk.Frame(body, bg="#FFFFFF", padx=16, pady=12)
        tbl_wrap.pack(fill="both", expand=True)
        self.lic_tree = ttk.Treeview(tbl_wrap, columns=("uid", "id", "perms"), show="headings", style="KS.Treeview", selectmode="browse")
        self.lic_tree.column("uid", width=360, anchor="w")
        self.lic_tree.column("id", width=220, anchor="w")
        self.lic_tree.column("perms", width=160, anchor="center")
        self.lic_tree.pack(fill="both", expand=True)

    def render_lic_page(self):
        uid_txt = self.device_uid if (self.connected and self.device_uid) else self.tr("lic_none_dev")
        self.lbl_lic_uid.configure(text=self.tr("lic_cur_uid") + uid_txt)
        if self.connected and self.unlocked:
            self.lbl_lic_badge.configure(text=self.tr("lic_st_ok"), bg=C_GREEN, fg="#FFFFFF", padx=8, pady=1)
        elif self.connected:
            self.lbl_lic_badge.configure(text=self.tr("lic_st_lock"), bg=C_AMBER, fg="#FFFFFF", padx=8, pady=1)
        else:
            self.lbl_lic_badge.configure(text=self.tr("conn_off"), bg=C_GRAY_BTN, fg="#FFFFFF", padx=8, pady=1)
        self.btn_lic_copy.configure(state="normal" if (self.connected and self.device_uid) else "disabled")
        for iid in self.lic_tree.get_children():
            self.lic_tree.delete(iid)
        for item in ku.list_installed_licenses():
            self.lic_tree.insert("", "end", values=(item["uid"], item["license_id"], f"0x{item['perms']:02X}"))

    def copy_device_uid(self):
        if not self.device_uid:
            return
        self.root.clipboard_clear()
        self.root.clipboard_append(self.device_uid)
        if not self.self_test:
            messagebox.showinfo(self.tr("brand"), self.tr("lic_copied"), parent=self.root)

    def import_license_dialog(self):
        path = filedialog.askopenfilename(
            parent=self.root,
            title=self.tr("lic_btn_imp"),
            filetypes=[("KS License", "*.kslic"), ("All Files", "*.*")],
        )
        if not path:
            return
        try:
            meta = self.mgr.unlock_with_license_file(path)
            self.unlocked = bool(self.mgr.unlocked)
            self.render_lic_page()
            self.update_conn_chrome()
            self.apply_visibility()
            msg = self.tr("lic_imp_ok") if (self.connected and self.unlocked and meta["uid"] == self.device_uid) else self.tr("lic_imp_saved")
            if not self.self_test:
                messagebox.showinfo(self.tr("brand"), msg, parent=self.root)
            if self.connected and self.unlocked:
                self.navigate("setup")
        except Exception as e:
            if not self.self_test:
                messagebox.showerror(self.tr("brand"), str(e), parent=self.root)

    def _mk_select_card(self, parent, title, subtitle, on_click):
        frm = tk.Frame(parent, bg=C_PANEL, highlightbackground="#9FA874", highlightthickness=2, padx=20, pady=18, cursor="hand2")
        lf = tk.Frame(frm, bg=C_PANEL)
        lf.pack(side="left", fill="both", expand=True)
        t = tk.Label(lf, text=title, bg=C_PANEL, fg="#152212", font=(FONT_UI, 16, "bold"), anchor="w")
        t.pack(anchor="w")
        s = tk.Label(lf, text=subtitle, bg=C_PANEL, fg=C_MUTED, font=(FONT_UI, 10), anchor="w")
        s.pack(anchor="w", pady=(4, 0))
        badge = tk.Label(frm, text="", bg="#D6DCC4", fg="#2E3622", font=(FONT_UI, 9, "bold"), padx=12, pady=5)
        badge.pack(side="right")
        for w in (frm, lf, t, s, badge):
            w.bind("<Button-1>", lambda _e: on_click())
        return frm, badge

    def _set_card_active(self, frm, badge, active: bool):
        bg = "#E2F4DF" if active else C_PANEL
        bd = C_GREEN if active else "#9FA874"
        frm.configure(bg=bg, highlightbackground=bd)
        for ch in frm.winfo_children():
            if isinstance(ch, tk.Frame):
                ch.configure(bg=bg)
                for sub in ch.winfo_children():
                    sub.configure(bg=bg)
        badge.configure(
            bg=C_GREEN if active else "#D6DCC4",
            fg="#FFFFFF" if active else "#2E3622",
            text=self.tr("selected") if active else self.tr("click_sel"),
        )

    def _build_setup_page(self):
        wrap = tk.Frame(self.page_setup, bg=C_WIN_BG)
        wrap.pack(fill="x", padx=20, pady=12)

        c1, _, self.lbl_setup_type_hdr, self.lbl_setup_pwr, b1 = self._mk_card(wrap, "")
        c1.pack(fill="x", pady=(0, 12))
        self.lbl_setup_pwr.configure(fg=C_POS_GREEN, font=(FONT_UI, 9, "bold"))
        mg = tk.Frame(b1, bg=C_CARD_BG, padx=14, pady=14)
        mg.pack(fill="x")
        mg.columnconfigure(0, weight=1, uniform="md")
        mg.columnconfigure(1, weight=1, uniform="md")

        self.card_1vpp, self.badge_1vpp = self._mk_select_card(mg, "1Vpp", "", lambda: self.select_mode(False))
        self.card_1vpp.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.card_ttl, self.badge_ttl = self._mk_select_card(mg, "TTL", "", lambda: self.select_mode(True))
        self.card_ttl.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        self.lbl_m1_t, self.lbl_m1_s = self.card_1vpp.winfo_children()[0].winfo_children()
        self.lbl_mt_t, self.lbl_mt_s = self.card_ttl.winfo_children()[0].winfo_children()

        self.param_card, _, self.lbl_param_hdr, _, b2 = self._mk_card(wrap, "")
        self.param_card.pack(fill="x", pady=(0, 12))
        self.cal_row = tk.Frame(b2, bg=C_CARD_BG, padx=18, pady=16)
        self.lbl_cal_desc = tk.Label(self.cal_row, text="", bg=C_CARD_BG, fg=C_TEXT, font=(FONT_UI, 10, "bold"))
        self.lbl_cal_desc.pack(side="left")
        self.btn_cal_out = self._mk_btn(self.cal_row, "CalOut: ON", self.toggle_cal_out, bg=C_GREEN, fg="#FFF", border="#0F5E34")
        self.btn_cal_out.pack(side="right")

        self.ttl_grid = tk.Frame(b2, bg=C_CARD_BG, padx=14, pady=14)
        self.ttl_btns = []
        for idx, n in enumerate(INTERP_TTL):
            r, c = divmod(idx, 6)
            self.ttl_grid.columnconfigure(c, weight=1, uniform="tl")
            b = self._mk_btn(self.ttl_grid, "", lambda val=n: self.select_ttl_interp(val), bg="#F9FCE8", fg=C_TEXT, pady=12, font_sz=10)
            b.grid(row=r, column=c, sticky="nsew", padx=4, pady=4)
            self.ttl_btns.append((n, b))

        foot = tk.Frame(wrap, bg=C_STATUS_BG, highlightbackground=C_BORDER, highlightthickness=1, padx=18, pady=12)
        foot.pack(fill="x")
        self.lbl_setup_sum = tk.Label(foot, text="", bg=C_STATUS_BG, fg="#1A2810", font=(FONT_UI, 11, "bold"))
        self.lbl_setup_sum.pack(side="left")
        self.btn_enter_dbg = self._mk_btn(foot, "", lambda: self.send_ui("ENTER_DEBUG"), bg=C_GREEN, fg="#FFF", border="#0F5E34", font_sz=11, padx=22, pady=8)
        self.btn_enter_dbg.pack(side="right")

    def _build_debug_page(self):
        self.page_debug.columnconfigure(0, weight=54, uniform="dbg")
        self.page_debug.columnconfigure(1, weight=46, uniform="dbg")
        self.page_debug.rowconfigure(0, weight=1)

        left = tk.Frame(self.page_debug, bg=C_WIN_BG)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 4))
        right = tk.Frame(self.page_debug, bg=C_WIN_BG)
        right.grid(row=0, column=1, sticky="nsew", padx=(4, 0))

        # Left Top: X/Y Lissajous
        pcard, _, self.lbl_plot_hdr, self.lbl_plot_persist, pb = self._mk_card(left, "X/Y-Display   1Vpp")
        pcard.pack(fill="both", expand=True, pady=(0, 6))
        self.liss_canvas = tk.Canvas(pb, bg=C_CARD_BG, highlightthickness=0)
        self.liss_canvas.pack(fill="both", expand=True, padx=4, pady=4)

        # Left Bottom: PWT 5-zone / TTL 3-ch scope
        scard, _, self.lbl_strip_hdr, self.lbl_strip_info, sb = self._mk_card(left, "PWT Amp")
        scard.pack(fill="x")
        self.strip_canvas = tk.Canvas(sb, bg=C_CARD_BG, height=96, highlightthickness=0)
        self.strip_canvas.pack(fill="x", padx=4, pady=3)

        # Right Top: Position & Zero Card
        ecard, _, self.lbl_enc_hdr, self.lbl_enc_mode, eb = self._mk_card(right, "Position  [1Vpp]")
        ecard.pack(fill="x", pady=(0, 6))
        eb.configure(bg=C_PANEL)
        top_row = tk.Frame(eb, bg=C_PANEL, padx=14, pady=10)
        top_row.pack(fill="x")
        pos_col = tk.Frame(top_row, bg=C_PANEL)
        pos_col.pack(side="left", fill="x", expand=True)
        self.lbl_pos_val = tk.Label(pos_col, text="+0.0000 mm", bg=C_PANEL, fg=C_POS_GREEN, font=(FONT_MONO, 28, "bold"), anchor="w")
        self.lbl_pos_val.pack(anchor="w")
        self.lbl_pos_sub = tk.Label(pos_col, text="Cnt: 0 · Cyc: 0", bg=C_PANEL, fg=C_SUB, font=(FONT_MONO, 10), anchor="w")
        self.lbl_pos_sub.pack(anchor="w", pady=(2, 0))

        badge_col = tk.Frame(top_row, bg=C_PANEL)
        badge_col.pack(side="right", padx=(8, 0))
        self.lbl_dir_badge = tk.Label(badge_col, text="STOP", bg="#DFE4CF", fg="#3E482C", font=(FONT_UI, 10, "bold"), width=10, pady=4, highlightbackground="#9AA47A", highlightthickness=1)
        self.lbl_dir_badge.pack(anchor="e", pady=(0, 6))

        self.z_frm = tk.Frame(badge_col, bg="#ECEFE2", highlightbackground="#9AA47A", highlightthickness=1, padx=8, pady=4)
        self.z_frm.pack(anchor="e")
        self.z_led = tk.Canvas(self.z_frm, width=14, height=14, bg="#ECEFE2", highlightthickness=0)
        self.z_led.pack(side="left", padx=(0, 6))
        self.z_led_id = self.z_led.create_oval(1, 1, 13, 13, fill="#A6ACA0", outline="#555D4F", width=1.5)
        self.lbl_z_txt = tk.Label(self.z_frm, text="ZERO", bg="#ECEFE2", fg=C_TEXT, font=(FONT_UI, 9, "bold"))
        self.lbl_z_txt.pack(side="left", padx=(0, 6))
        self.lbl_z_sub = tk.Label(self.z_frm, text="L=0 #0", bg="#ECEFE2", fg=C_MUTED, font=(FONT_MONO, 9))
        self.lbl_z_sub.pack(side="left")

        self.lbl_z_info = tk.Label(eb, text="R: ---- mV   Ph: ---.-°   Z: #0", bg=C_PANEL, fg=C_SUB, font=(FONT_MONO, 10), anchor="w", padx=14, pady=6)
        self.lbl_z_info.pack(fill="x")

        # Right Bottom: ATS Tolerance Bars Canvas
        acard, _, self.lbl_amp_hdr, self.lbl_qual_badge, ab = self._mk_card(right, "Signal  (1Vpp)")
        acard.pack(fill="both", expand=True)
        self.lbl_qual_badge.configure(bg=C_GRAY_BTN, fg="#FFFFFF", text="LOST", padx=8, pady=1)
        self.bars_canvas = tk.Canvas(ab, bg=C_CARD_BG, highlightthickness=0)
        self.bars_canvas.pack(fill="both", expand=True, padx=8, pady=(6, 2))
        sum_row = tk.Frame(ab, bg=C_CARD_BG, padx=10, pady=6)
        sum_row.pack(fill="x")
        tk.Frame(ab, bg="#B5BF83", height=1).pack(fill="x", padx=8, before=sum_row)
        self.lbl_sum_left = tk.Label(sum_row, text="SINpp: ---- mV · COSpp: ---- mV", bg=C_CARD_BG, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_sum_left.pack(side="left")
        self.lbl_sum_right = tk.Label(sum_row, text="Rmin..max: ----..---- mV", bg=C_CARD_BG, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_sum_right.pack(side="right")

    # ------------------------------------------------------------------
    # Language / Navigation / Visibility
    # ------------------------------------------------------------------
    def apply_language(self):
        self.root.title(self.tr("title"))
        self.lbl_brand.configure(text=self.tr("brand"))
        self.btn_factory.configure(text=self.tr("factory"))
        self.lbl_sb_cfg.configure(text=self.tr("sb_config"))
        self.nav_hw.configure(text="  " + self.tr("nav_hw"))
        self.nav_lang.configure(text="  " + self.tr("nav_lang"))
        self.nav_lic.configure(text="  " + self.tr("nav_lic"))
        self.lbl_lic_hdr.configure(text=self.tr("lic_hdr"))
        self.btn_lic_copy.configure(text=self.tr("lic_btn_copy"))
        self.btn_lic_imp.configure(text=self.tr("lic_btn_imp"))
        self.lic_tree.heading("uid", text=self.tr("lic_th_uid"))
        self.lic_tree.heading("id", text=self.tr("lic_th_id"))
        self.lic_tree.heading("perms", text=self.tr("lic_th_perms"))
        self.render_lic_page()
        self.lbl_sb_meas.configure(text=self.tr("sb_meas"))
        self.nav_setup.configure(text="  " + self.tr("nav_setup"))
        self.nav_debug.configure(text="  " + self.tr("nav_debug"))

        self.lbl_hw_prompt.configure(text=self.tr("hw_prompt"))
        self.hw_tree.heading("type", text=self.tr("th_type"))
        self.hw_tree.heading("serial", text=self.tr("th_serial"))
        self.hw_tree.heading("port", text=self.tr("th_slot"))
        self.btn_hw_scan.configure(text=self.tr("btn_scanning") if self.hw_scan_busy else self.tr("btn_rescan"))
        self.btn_hw_conn.configure(text=self.tr("btn_conn"))
        self.btn_hw_disc.configure(text=self.tr("btn_disconn"))

        self.lbl_lang_hdr.configure(text=self.tr("lang_hdr"))
        self._set_card_active(self.lang_zh_frm, self.lang_zh_badge, self.lang == "zh")
        self._set_card_active(self.lang_en_frm, self.lang_en_badge, self.lang == "en")

        self.lbl_setup_type_hdr.configure(text=self.tr("setup_hdr"))
        self.lbl_m1_t.configure(text=self.tr("m1_title"))
        self.lbl_m1_s.configure(text=self.tr("m1_sub"))
        self.lbl_mt_t.configure(text=self.tr("mt_title"))
        self.lbl_mt_s.configure(text=self.tr("mt_sub"))
        self.lbl_cal_desc.configure(text=self.tr("cal_desc"))
        self.btn_enter_dbg.configure(text=self.tr("btn_enter"))
        self.lbl_st_right.configure(text=self.tr("st_right"))
        self.tb_setup.configure(text=self.tr("tb_setup"))
        self.tb_start.configure(text=self.tr("tb_start"))
        self.tb_stop.configure(text=self.tr("tb_stop"))
        self.tb_zero.configure(text=self.tr("tb_zero"))
        self.tb_rst.configure(text=self.tr("tb_rst"))
        if not self.capture_active:
            self.tb_cap.configure(text=self.tr("tb_cap"))
        self.tb_clr.configure(text=self.tr("tb_clr"))
        self.lbl_z_txt.configure(text=self.tr("lbl_zero"))

        self.render_hw_table()
        self.render_presets()
        self.update_conn_chrome()
        if self.last_snap is not None:
            self._update_telem_widgets(self.last_snap)

    def set_lang(self, lang: str):
        self.lang = "en" if lang == "en" else "zh"
        save_lang_pref(self.lang)
        self.apply_language()
        if self.connected and self.last_stm_fw >= 0x2D:
            lang_zh = (self.lang == "zh")
            wm, nt, pm = self.work_mode, self.interp_ttl, self.pitch_nm

            def _sync_lang():
                try:
                    self.mgr.enqueue_ui("SET_LANG", wm, FIXED_1VPP_INTERP, nt, pm, lang_zh=lang_zh)
                except Exception:
                    pass

            threading.Thread(target=_sync_lang, daemon=True).start()

    def set_sidebar_collapsed(self, collapsed: bool):
        self.sb_collapsed = bool(collapsed)
        if self.sb_collapsed:
            self.sidebar.configure(width=28)
            self.lbl_sb_cfg.pack_forget()
            self.sb_body.pack_forget()
            self.btn_sb_toggle.configure(text="▶")
        else:
            self.sidebar.configure(width=220)
            self.lbl_sb_cfg.pack(side="left", padx=10)
            self.sb_body.pack(fill="both", expand=True, pady=4)
            self.btn_sb_toggle.configure(text="◀")

    def toggle_sidebar(self):
        self.set_sidebar_collapsed(not self.sb_collapsed)

    def navigate(self, view: str):
        if view in ("setup", "debug") and (not self.connected or not self.unlocked):
            view = "lic" if self.connected else "hw"
        if view == "debug" and not self.debug_entered:
            view = "setup"
        self.active_view = view
        self.set_sidebar_collapsed(view == "debug")
        self.apply_visibility()
        if view == "lic":
            self.render_lic_page()
        elif view == "debug":
            self._redraw_all_debug()

    def apply_visibility(self):
        pages = {
            "hw": self.page_hw,
            "lang": self.page_lang,
            "lic": self.page_lic,
            "setup": self.page_setup,
            "debug": self.page_debug,
        }
        for name, frm in pages.items():
            if name == self.active_view:
                frm.pack(fill="both", expand=True)
            else:
                frm.pack_forget()

        nav_map = {
            "hw": self.nav_hw,
            "lang": self.nav_lang,
            "lic": self.nav_lic,
            "setup": self.nav_setup,
            "debug": self.nav_debug,
        }
        for name, btn in nav_map.items():
            active = (name == self.active_view)
            btn.configure(bg="#DCE89E" if active else C_SB_BG, fg="#0E4222" if active else C_TEXT)

        if self.connected and self.unlocked:
            self.sb_meas_grp.pack(fill="x")
            if self.debug_entered:
                self.nav_debug.pack(fill="x", pady=1)
            else:
                self.nav_debug.pack_forget()
        else:
            self.sb_meas_grp.pack_forget()

        show_tb = self.connected and self.unlocked and self.debug_entered and self.active_view == "debug"
        if show_tb:
            self.debug_toolbar.pack(fill="x", side="bottom")
            self.tb_start.configure(state="disabled" if self.acquiring else "normal")
            self.tb_stop.configure(state="normal" if self.acquiring else "disabled")
        else:
            self.debug_toolbar.pack_forget()

    def update_conn_chrome(self):
        if self.connected and self.unlocked:
            bg, bd, fg, dot, txt = "#DCF5E3", "#3EAD62", "#0A5C26", "#1BC44E", self.tr("conn_ok")
        elif self.connected:
            bg, bd, fg, dot, txt = "#FEF3C7", "#D97706", "#92400E", "#D97706", self.tr("conn_unlic")
        elif self.mgr.scanning or self.mgr.want_connected:
            bg, bd, fg, dot, txt = "#E5E7E3", "#B2B6AE", "#4B5248", "#9CA399", self.tr("conn_search")
        else:
            bg, bd, fg, dot, txt = "#E5E7E3", "#B2B6AE", "#4B5248", "#9CA399", self.tr("conn_off")

        self.pill_conn_frm.configure(bg=bg, highlightbackground=bd)
        self.pill_dot.configure(bg=bg)
        self.pill_dot.itemconfigure(self.pill_dot_id, fill=dot)
        self.lbl_pill_conn.configure(bg=bg, fg=fg, text=txt)

        if not self.connected:
            self.pill_pwr_frm.configure(bg="#E5E7E3", highlightbackground="#B2B6AE")
            self.lbl_pill_pwr.configure(bg="#E5E7E3", fg="#4B5248", text="5V: --")
            if self.mgr.upd_running:
                st_txt = self.tr("st_upd")
            elif self.mgr.scanning or self.mgr.want_connected:
                st_txt = self.tr("st_scan")
            else:
                st_txt = self.tr("st_off")
            self.lbl_st_left.configure(text=st_txt)

    # ------------------------------------------------------------------
    # Hardware Configuration Actions
    # ------------------------------------------------------------------
    def _on_hw_select(self, _evt):
        sel = self.hw_tree.selection()
        if sel:
            vals = self.hw_tree.item(sel[0], "values")
            if len(vals) >= 3:
                self.selected_port = str(vals[2])
                self._update_hw_buttons()

    def _update_hw_buttons(self):
        sel_dev = next((d for d in self.devices if d["port"] == self.selected_port), None)
        can_conn = bool(sel_dev) and not self.hw_scan_busy and not (self.connected and sel_dev.get("connected"))
        self.btn_hw_conn.configure(state="normal" if can_conn else "disabled")
        self.btn_hw_disc.configure(state="normal" if self.connected else "disabled")
        self.btn_hw_scan.configure(
            state="disabled" if self.hw_scan_busy else "normal",
            text=self.tr("btn_scanning") if self.hw_scan_busy else self.tr("btn_rescan"),
        )

    def render_hw_table(self):
        existing = self.hw_tree.get_children()
        for iid in existing:
            self.hw_tree.delete(iid)

        if not self.devices:
            txt = self.tr("hw_searching") if (self.mgr.scanning or self.hw_scan_busy) else self.tr("hw_none")
            self.lbl_hw_empty.configure(text=txt)
            self.lbl_hw_empty.place(relx=0.5, rely=0.42, anchor="center")
        else:
            self.lbl_hw_empty.place_forget()
            if not self.selected_port or not any(d["port"] == self.selected_port for d in self.devices):
                self.selected_port = self.devices[0]["port"]
            for d in self.devices:
                tag = self.tr("hw_type") + (" ✓" if d.get("connected") else "")
                iid = self.hw_tree.insert("", "end", values=(tag, d.get("serial", "-"), d["port"]))
                if d["port"] == self.selected_port:
                    self.hw_tree.selection_set(iid)

        if self.connected and self.last_port:
            self.lbl_hw_status.configure(text=self.tr("hw_conn").format(p=self.last_port))
        elif self.mgr.scanning or self.hw_scan_busy:
            self.lbl_hw_status.configure(text=self.tr("hw_searching"))
        elif self.devices:
            self.lbl_hw_status.configure(text=self.tr("hw_found").format(n=len(self.devices)))
        else:
            self.lbl_hw_status.configure(text=self.tr("no_hw_hdr"))
        self._update_hw_buttons()

    def scan_hardware(self):
        if self.hw_scan_busy:
            return
        self.hw_scan_busy = True
        self.render_hw_table()

        def worker():
            res = self.mgr.scan_hardware()
            devs = res.get("devices", [])
            self.root.after(0, lambda: self._on_scan_done(devs))

        threading.Thread(target=worker, daemon=True).start()

    def _on_scan_done(self, devs):
        self.hw_scan_busy = False
        self.devices = devs
        self.render_hw_table()
        if not devs and not self.connected:
            self.show_no_hw_modal()

    def connect_selected_hw(self):
        if not self.selected_port or self.hw_scan_busy:
            return
        port = self.selected_port
        self.btn_hw_conn.configure(state="disabled")

        def worker():
            err = None
            try:
                self.mgr.connect(port)
            except Exception as e:
                err = str(e)
            self.root.after(0, lambda: self._on_conn_done(err))

        threading.Thread(target=worker, daemon=True).start()

    def _on_conn_done(self, err):
        if err:
            messagebox.showerror(self.tr("brand"), self.tr("conn_fail") + err, parent=self.root)
            self._update_hw_buttons()
            return
        self.point_seq = 0
        self.dots.clear()
        self.last_dot_ts = 0.0
        self.connected = True
        self.auto_routed = False
        self.lang_synced_on_connect = False
        self._close_no_hw_modal()
        self.navigate("debug" if self.debug_entered else "setup")

    def disconnect_hw(self):
        self.mgr.disconnect()
        self.connected = False
        self.last_snap = None
        self.last_port = ""
        self.debug_entered = False
        self.acquiring = False
        self.capture_active = False
        self.auto_routed = False
        self.lang_synced_on_connect = False
        self.last_sync_seq = -1
        self.last_stm_fw = 0
        self.devices = [{**d, "connected": False} for d in self.devices]
        self.update_conn_chrome()
        self.render_hw_table()
        self.navigate("hw")

    # ------------------------------------------------------------------
    # Setup / Readhead Selection
    # ------------------------------------------------------------------
    def render_presets(self):
        is_ttl = (self.work_mode & LOWER_MODE_TTL) != 0
        cal_on = (self.work_mode & LOWER_MODE_CAL_OUT_EN) != 0
        self._set_card_active(self.card_1vpp, self.badge_1vpp, not is_ttl)
        self._set_card_active(self.card_ttl, self.badge_ttl, is_ttl)
        self.btn_cal_out.configure(
            text="CalOut: ON" if cal_on else "CalOut: OFF",
            bg=C_GREEN if cal_on else C_GRAY_BTN,
            highlightbackground="#0F5E34" if cal_on else "#4A5247",
        )
        if is_ttl:
            self.lbl_param_hdr.configure(text=self.tr("ttl_hdr"))
            self.cal_row.pack_forget()
            self.ttl_grid.pack(fill="x")
            for n, b in self.ttl_btns:
                res = fmt_res_nm(self.pitch_nm / 4.0 / n)
                act = (self.interp_ttl == n)
                b.configure(
                    text=res,
                    bg=C_GREEN if act else "#F9FCE8",
                    fg="#FFFFFF" if act else C_TEXT,
                    highlightbackground="#0F5E34" if act else C_BORDER,
                )
            self.lbl_setup_sum.configure(text=self.tr("sum_ttl").format(r=fmt_res_nm(self.pitch_nm / 4.0 / self.interp_ttl)))
        else:
            # 1Vpp: fixed hidden 2048 subdivision; no subdivision grid or value displayed
            self.lbl_param_hdr.configure(text=self.tr("opt_1vpp"))
            self.ttl_grid.pack_forget()
            self.cal_row.pack(fill="x")
            self.lbl_setup_sum.configure(text=self.tr("sum_1vpp").format(s="ON" if cal_on else "OFF"))

    def select_mode(self, ttl: bool):
        if self.acquiring:
            return
        if ttl:
            self.work_mode |= LOWER_MODE_TTL
        else:
            self.work_mode &= ~LOWER_MODE_TTL
        self.render_presets()
        if self.connected:
            self.send_ui("SELECT_SETUP")

    def select_ttl_interp(self, n: int):
        if self.acquiring:
            return
        self.interp_ttl = n
        self.render_presets()
        if self.connected:
            self.send_ui("SELECT_SETUP")

    def toggle_cal_out(self):
        if self.acquiring:
            return
        self.work_mode ^= LOWER_MODE_CAL_OUT_EN
        self.render_presets()
        if self.connected:
            self.send_ui("SELECT_SETUP")

    def send_ui(self, cmd: str):
        if not self.connected:
            return
        try:
            self.mgr.enqueue_ui(cmd, self.work_mode, FIXED_1VPP_INTERP, self.interp_ttl, self.pitch_nm,
                                lang_zh=(self.lang == "zh"))
            if cmd == "ENTER_DEBUG":
                self.debug_entered = True
                self.dots.clear()
                self.last_dot_ts = 0.0
                self.navigate("debug")
            elif cmd == "START_ACQ":
                self.debug_entered = True
                self.acquiring = True
                self.dots.clear()
                self.point_seq = 0
                self.last_dot_ts = 0.0
                self.navigate("debug")
            elif cmd == "STOP_ACQ":
                self.acquiring = False
                self.capture_active = False
                self.apply_visibility()
            elif cmd == "EXIT_DEBUG":
                self.debug_entered = False
                self.acquiring = False
                self.capture_active = False
                self.captured_dots.clear()
                self.last_dot_ts = 0.0
                self.navigate("setup")
        except Exception as e:
            if not self.self_test:
                messagebox.showerror(self.tr("brand"), self.tr("op_fail") + str(e), parent=self.root)

    def on_reset_amp(self):
        self.clear_plot()
        self.send_ui("RST_AMP")

    def clear_plot(self):
        self.dots.clear()
        self.captured_dots.clear()
        self.capture_active = False
        self.last_dot_ts = 0.0
        self.tb_cap.configure(text=self.tr("tb_cap"))

    def on_capture_5s(self):
        if not self.acquiring:
            return
        self.captured_dots.clear()
        self.capture_active = True
        self.capture_end = time.monotonic() + 5.0

    # ------------------------------------------------------------------
    # Telemetry Polling & Drawing (1:1 ESP32 ATS visual parity)
    # ------------------------------------------------------------------
    def _poll_tick(self):
        if self.closing:
            return
        st = self.mgr.get_state(self.point_seq)
        was_conn = self.connected
        self.connected = bool(st["connected"])
        self.unlocked = bool(st.get("unlocked", False))
        self.device_uid = str(st.get("device_uid", "") or "")
        self.last_port = st["port"] or ""
        if not self.hw_scan_busy:
            new_devs = st.get("devices") or []
            if new_devs != self.devices:
                self.devices = new_devs
                self.render_hw_table()

        self.update_conn_chrome()

        if st.get("initial_scan_done") and not self.connected and not self.no_hw_shown and not st["update"]["running"]:
            self.no_hw_shown = True
            self.show_no_hw_modal()

        if self.connected:
            self._close_no_hw_modal()
            self.last_stm_fw = int(st.get("stm_fw", 0))
            if not self.unlocked:
                if not self.auto_routed:
                    self.auto_routed = True
                    self.navigate("lic")
                elif self.active_view == "lic":
                    self.render_lic_page()
            snap = st.get("snapshot")
            if snap:
                self.last_snap = snap
                vbat = snap["power"]["vbat_mv"]
                p_ok = vbat >= 4400
                p_bg, p_bd, p_fg = ("#DCF5E3", "#3EAD62", "#0A5C26") if p_ok else ("#FEF3C7", "#D97706", "#92400E")
                self.pill_pwr_frm.configure(bg=p_bg, highlightbackground=p_bd)
                self.lbl_pill_pwr.configure(bg=p_bg, fg=p_fg, text=f"5V: {vbat} mV")
                self.lbl_setup_pwr.configure(text=self.tr("pwr_on") if snap["head_pwr"] else self.tr("pwr_off"))

                first_snap = not self.lang_synced_on_connect
                if first_snap:
                    self.lang_synced_on_connect = True
                    want_zh = (self.lang == "zh")
                    if self.last_stm_fw >= 0x2D and bool(snap.get("lang_zh", True)) != want_zh:
                        wm0, nt0, pm0 = self.work_mode, self.interp_ttl, self.pitch_nm

                        def _init_lang_push():
                            try:
                                self.mgr.enqueue_ui("SET_LANG", wm0, FIXED_1VPP_INTERP, nt0, pm0, lang_zh=want_zh)
                            except Exception:
                                pass

                        threading.Thread(target=_init_lang_push, daemon=True).start()

                if snap["sync_seq"] != self.last_sync_seq:
                    self.last_sync_seq = snap["sync_seq"]
                    self.debug_entered = snap["debug_entered"]
                    self.acquiring = snap["acquiring"]
                    self.work_mode = snap["work_mode"]
                    self.interp_ttl = snap["interp_ttl"]
                    self.pitch_nm = snap["pitch_nm"]
                    if (not first_snap) and snap.get("origin") == 1 and self.last_stm_fw >= 0x2D:
                        remote_lang = "zh" if snap.get("lang_zh", True) else "en"
                        if remote_lang != self.lang:
                            self.lang = remote_lang
                            save_lang_pref(self.lang)
                            self.apply_language()
                    self.render_presets()
                    if self.active_view == "debug" and not self.debug_entered:
                        self.navigate("setup")
                    else:
                        self.apply_visibility()

                if not self.auto_routed:
                    self.auto_routed = True
                    self.navigate("debug" if snap["debug_entered"] else "setup")

                self._update_telem_widgets(snap)
                self.lbl_st_left.configure(text=f"{st['port']} | {'RUN' if snap['acquiring'] else 'IDLE'}")
            elif not was_conn and not self.auto_routed:
                self.auto_routed = True
                self.navigate("setup")
        else:
            self.last_snap = None
            self.auto_routed = False
            self.lang_synced_on_connect = False
            self.last_sync_seq = -1
            self.last_stm_fw = 0
            if was_conn:
                self.debug_entered = False
                self.acquiring = False
                self.capture_active = False
                self.render_hw_table()
                if self.active_view in ("setup", "debug"):
                    self.navigate("hw")
                else:
                    self.apply_visibility()

        pts = st.get("points") or []
        if pts:
            now = time.monotonic()
            self.last_dot_ts = now
            for seq, r_mv, ph_u16, _ts in pts:
                if seq > self.point_seq:
                    self.point_seq = seq
                ang = ph_u16 * math.tau / 65536.0
                x = r_mv * math.sin(ang)
                y = r_mv * math.cos(ang)
                self.dots.append((x, y, now))
                if self.capture_active:
                    self.captured_dots.append((x, y))
            if len(self.dots) > 2500:
                del self.dots[:-2500]
            if len(self.captured_dots) > 8000:
                del self.captured_dots[:-8000]

        if st.get("p2_state") and self.p2_modal is not None:
            self._render_p2_state(st["p2_state"])
        self._render_update_state(st["update"])

        self.root.after(50, self._poll_tick)

    def _anim_tick(self):
        if self.closing:
            return
        if self.connected and self.debug_entered and self.active_view == "debug":
            self._redraw_all_debug()
        self.root.after(45, self._anim_tick)

    def _redraw_all_debug(self):
        self._draw_lissajous()
        self._draw_strip()
        self._draw_ats_bars()

    def _update_telem_widgets(self, snap: dict):
        t = snap["telem"]
        enc = snap["encoder"]
        tw = snap["ttl_wave"]
        is_ttl = snap["is_ttl"]
        self.lbl_enc_hdr.configure(text=self.tr("dbg_pos_ttl") if is_ttl else self.tr("dbg_pos_1vpp"))
        self.lbl_amp_hdr.configure(text=self.tr("dbg_sig_ttl") if is_ttl else self.tr("dbg_sig_1vpp"))
        self.lbl_enc_mode.configure(text="TTL" if is_ttl else "1 Vpp")
        self.lbl_plot_hdr.configure(text=self.tr("dbg_plot_ttl") if is_ttl else self.tr("dbg_plot_1vpp"))
        self.lbl_plot_persist.configure(text=self.tr("persist_ttl") if is_ttl else self.tr("persist_1vpp"))

        nm = t["pos_nm"]
        sgn = "+" if nm >= 0 else ""
        if abs(nm) >= 1_000_000:
            pos_txt = f"{sgn}{nm / 1e6:.4f} mm"
        elif abs(nm) >= 1_000:
            pos_txt = f"{sgn}{nm / 1e3:.3f} um"
        else:
            pos_txt = f"{sgn}{nm} nm"
        self.lbl_pos_val.configure(text=pos_txt)

        if is_ttl:
            eff_div = max(1, snap["interp_ttl"]) * 4
            spd = (t["ttl_edge_rate_hz"] * snap["pitch_nm"]) / (eff_div * 1e6)
            self.lbl_pos_sub.configure(text=f"Cnt: {t['pos_ttl']:+d} · {t['ttl_edge_rate_hz']} Hz · {spd:.2f} mm/s")
        else:
            self.lbl_pos_sub.configure(text=f"Cnt: {t['pos_1vpp']:+d} · Cyc: {t['cycles_1vpp']:+d}")

        a_act = bool(tw["flags"] & TTL_WAVE_A_ACTIVE)
        b_act = bool(tw["flags"] & TTL_WAVE_B_ACTIVE)
        single_fault = is_ttl and (a_act != b_act)
        if single_fault:
            self.lbl_dir_badge.configure(text=self.tr("dir_1ch"), bg="#FEE2E2", fg="#B91C1C", highlightbackground="#DC2626")
        else:
            d = t["dir_ttl"] if is_ttl else t["dir_1vpp"]
            if d > 0:
                self.lbl_dir_badge.configure(text=self.tr("dir_fwd"), bg="#D7F5DF", fg="#006E12", highlightbackground="#2CA84E")
            elif d < 0:
                self.lbl_dir_badge.configure(text=self.tr("dir_rev"), bg="#E0EEFF", fg="#0B4BA3", highlightbackground="#3B82F6")
            else:
                self.lbl_dir_badge.configure(text=self.tr("dir_stop"), bg="#DFE4CF", fg="#3E482C", highlightbackground="#9AA47A")

        j1z, j2z = enc["j1_z_count"], enc["j2_index_count"]
        latch = bool(enc["flags"] & (ENC_FLAG_J2_Z_LATCH if is_ttl else ENC_FLAG_J1_Z_LATCH))
        if self.z_primed and (latch or (j2z != self.prev_j2z if is_ttl else j1z != self.prev_j1z)):
            self.z_flash_until = time.monotonic() + 0.5
        self.z_primed, self.prev_j1z, self.prev_j2z = True, j1z, j2z
        lit = time.monotonic() < self.z_flash_until
        z_lvl = 1 if (enc["flags"] & (ENC_FLAG_J2_Z_LVL if is_ttl else ENC_FLAG_J1_Z_LVL)) else 0
        z_cnt = j2z if is_ttl else j1z

        z_bg = "#D9F9DE" if lit else "#ECEFE2"
        z_bd = "#1FA44B" if lit else "#9AA47A"
        self.z_frm.configure(bg=z_bg, highlightbackground=z_bd)
        self.z_led.configure(bg=z_bg)
        self.z_led.itemconfigure(self.z_led_id, fill="#1AE04C" if lit else "#A6ACA0", outline="#0D7B2B" if lit else "#555D4F")
        self.lbl_z_txt.configure(bg=z_bg, fg="#0A5C26" if lit else C_TEXT, text=self.tr("lbl_zero"))
        self.lbl_z_sub.configure(bg=z_bg, fg="#0A5C26" if lit else C_MUTED, text=f"L={z_lvl} #{z_cnt}")

        r_disp = (t["vpp_avg_mv"] + 1) // 2 if is_ttl else t["vpp_avg_mv"]
        ph_str = fmt_phase(bool(t["signal_quality"] & SIG_PHASE_VALID), t["phase_err_ddeg"])
        z_sum = f"Z@{enc['j2_index_pos']}" if (is_ttl and (enc["flags"] & ENC_FLAG_J2_Z_VALID)) else f"Z: #{z_cnt}"
        self.lbl_z_info.configure(text=f"R: {r_disp} mV   Ph: {ph_str}   {z_sum}")

        q = t["signal_quality"]
        if q & SIG_LOST:
            q_txt, q_bg = self.tr("q_lost"), C_GRAY_BTN
        elif q & SIG_CLIP:
            q_txt, q_bg = self.tr("q_clip"), "#C93636"
        elif q & SIG_WEAK:
            q_txt, q_bg = self.tr("q_weak"), "#B88214"
        elif q & SIG_USABLE:
            q_txt, q_bg = self.tr("q_use"), C_BLUE
        else:
            q_txt, q_bg = self.tr("q_ok"), "#1E9E46"
        self.lbl_qual_badge.configure(text=q_txt, bg=q_bg)

    def _draw_lissajous(self):
        c = self.liss_canvas
        w, h = c.winfo_width(), c.winfo_height()
        if w < 160 or h < 160:
            return
        c.delete("all")
        pad_l, pad_r, pad_t, pad_b = 42, 42, 8, 8
        side = max(160, min(w - pad_l - pad_r, h - pad_t - pad_b))
        ox = (w - side) / 2.0
        oy = (h - side) / 2.0
        cx, cy = ox + side / 2.0, oy + side / 2.0
        R = side / 2.0 - 8.0

        c.create_rectangle(ox, oy, ox + side, oy + side, fill=C_PANEL, outline="#5C6638", width=1)
        for mv in (-1200, -800, -400, 400, 800, 1200):
            d = (mv / 1500.0) * R
            c.create_line(cx + d, oy + 1, cx + d, oy + side - 1, fill="#D4DE9A")
            c.create_line(ox + 1, cy - d, ox + side - 1, cy - d, fill="#D4DE9A")
        c.create_line(ox + 1, cy, ox + side - 1, cy, fill="#5C6638")
        c.create_line(cx, oy + 1, cx, oy + side - 1, fill="#5C6638")

        for mv, col, lw in ((700, "#2A78D4", 1), (1300, "#2A78D4", 1), (850, "#289958", 1.2), (1150, "#289958", 1.2), (1000, C_GREEN, 1.5)):
            rr = (mv / 1500.0) * R
            c.create_oval(cx - rr, cy - rr, cx + rr, cy + rr, outline=col, width=lw)

        for mv, lbl in ((1200, "+1.2"), (800, "+0.8"), (400, "+0.4"), (0, "0.0"), (-400, "-0.4"), (-800, "-0.8"), (-1200, "-1.2")):
            c.create_text(ox - 6, cy - (mv / 1500.0) * R, text=lbl, fill=C_MUTED, anchor="e", font=(FONT_MONO, 8))
        for i, (lbl, col) in enumerate((("1.30", "#2A78D4"), ("1.15", "#289958"), ("1.00", C_GREEN), ("0.85", "#289958"), ("0.70", "#2A78D4"))):
            c.create_text(ox + side + 6, cy - 48 + i * 24, text=lbl, fill=col, anchor="w", font=(FONT_MONO, 8))

        for x, y in self.captured_dots:
            px = cx + max(-1.0, min(1.0, x / 1500.0)) * R
            py = cy - max(-1.0, min(1.0, y / 1500.0)) * R
            c.create_rectangle(px - 1, py - 1, px + 1, py + 1, fill=C_AMBER, outline="")

        now = time.monotonic()
        is_ttl = self.last_snap["is_ttl"] if self.last_snap else bool(self.work_mode & LOWER_MODE_TTL)
        max_age, mid_age, old_age = (0.25, 0.085, 0.18) if is_ttl else (0.5, 0.175, 0.375)
        self.dots = [d for d in self.dots if (now - d[2]) <= max_age]
        for x, y, ts in self.dots:
            age = now - ts
            col = "#0033CC" if age < mid_age else ("#4A7AE0" if age < old_age else "#A6C0E8")
            px = cx + max(-1.0, min(1.0, x / 1500.0)) * R
            py = cy - max(-1.0, min(1.0, y / 1500.0)) * R
            c.create_rectangle(px - 1.5, py - 1.5, px + 1.5, py + 1.5, fill=col, outline="")

        if self.dots and (not is_ttl or (now - self.last_dot_ts) < max_age):
            lx, ly, _ = self.dots[-1]
            px = cx + max(-1.0, min(1.0, lx / 1500.0)) * R
            py = cy - max(-1.0, min(1.0, ly / 1500.0)) * R
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#E65100", outline="")
            c.create_oval(px - 2, py - 2, px + 2, py + 2, fill="#FFFFFF", outline="")

        if self.capture_active:
            rem = max(0.0, self.capture_end - now)
            self.tb_cap.configure(text=f"Capturing {rem:.1f}s")
            if rem <= 0.0:
                self.capture_active = False
                self.tb_cap.configure(text="Capture 5s")

    def _draw_strip(self):
        c = self.strip_canvas
        w, h = c.winfo_width(), c.winfo_height()
        if w < 60 or h < 40:
            return
        c.delete("all")
        snap = self.last_snap
        is_ttl = snap["is_ttl"] if snap else bool(self.work_mode & LOWER_MODE_TTL)
        z_lit = time.monotonic() < self.z_flash_until

        if not is_ttl:
            self.lbl_strip_hdr.configure(text="PWT Amp")
            if snap:
                t, enc = snap["telem"], snap["encoder"]
                ph_s = fmt_phase(bool(t["signal_quality"] & SIG_PHASE_VALID), t["phase_err_ddeg"])
                zl = 1 if (enc["flags"] & ENC_FLAG_J1_Z_LVL) else 0
                self.lbl_strip_info.configure(text=f"R:{t['vpp_avg_mv']} mV  Ph:{ph_s}  Z:{zl}(#{enc['j1_z_count']})", fg=C_TEXT)
            else:
                self.lbl_strip_info.configure(text="R: ---- mV  Z:0(#0)", fg=C_TEXT)

            bx0, bw, by, bh = 10, w - 20, 8, max(26, int(h * 0.42))
            mx = lambda mv: bx0 + (max(0.0, min(1500.0, mv)) / 1500.0) * bw
            x700, x850, x1000, x1150, x1300 = mx(700), mx(850), mx(1000), mx(1150), mx(1300)
            c.create_rectangle(bx0, by, x700, by + bh, fill="#C8CEC0", outline="")
            c.create_rectangle(x700, by, x850, by + bh, fill="#F0DC18", outline="")
            c.create_rectangle(x850, by, x1150, by + bh, fill="#6EC430", outline="")
            c.create_rectangle(x1150, by, x1300, by + bh, fill="#F0DC18", outline="")
            c.create_rectangle(x1300, by, bx0 + bw, by + bh, fill="#C8CEC0", outline="")
            c.create_line(x1000, by, x1000, by + bh, fill="#285A18", width=1.5)
            c.create_rectangle(bx0, by, bx0 + bw, by + bh, outline="#5C6638", width=1.5)

            if snap:
                rv, rmin, rmax = snap["telem"]["vpp_avg_mv"], snap["telem"]["radius_min_mv"], snap["telem"]["radius_max_mv"]
                xv = max(bx0, min(bx0 + bw - 5, mx(rv) - 2.5))
                c.create_rectangle(xv, by - 2, xv + 5, by + bh + 2, fill="#161A10", outline="")
                if rmax >= rmin and rmax > 0:
                    c.create_rectangle(mx(rmin) - 1.5, by + bh - 6, mx(rmin) + 1.5, by + bh, fill="#161A10", outline="")
                    c.create_rectangle(mx(rmax) - 1.5, by + bh - 6, mx(rmax) + 1.5, by + bh, fill="#161A10", outline="")

            sy = by + bh + 3
            for mv, lbl, anc in ((0, "0.0", "nw"), (700, "0.70", "n"), (850, "0.85", "n"), (1000, "1.00", "n"),
                                 (1150, "1.15", "n"), (1300, "1.30", "n"), (1500, "1.50 V", "ne")):
                c.create_text(mx(mv), sy, text=lbl, fill=C_MUTED, anchor=anc, font=(FONT_MONO, 8))

            zy, zh = h - 14, 10
            c.create_rectangle(bx0, zy, bx0 + bw, zy + zh, fill="#16B848" if z_lit else "#9BA48C", outline="#5C6638")
        else:
            self.lbl_strip_hdr.configure(text="Ua1 / Ua2 / Ua0 (TTL Level)")
            tw = snap["ttl_wave"] if snap else None
            enc = snap["encoder"] if snap else None
            q = snap["telem"]["signal_quality"] if snap else 0
            x0, ww, y_top, wh = 22, w - 30, 6, h - 12
            c.create_rectangle(x0, y_top, x0 + ww, y_top + wh, fill=C_PANEL, outline=C_BORDER)
            for g in range(1, 8):
                gx = x0 + (ww * g) / 8.0
                c.create_line(gx, y_top, gx, y_top + wh, fill="#D4DE9A")

            col_a, col_b, col_z = "#CC1818", "#0038CC", "#008822"
            a_act = bool(tw and (tw["flags"] & TTL_WAVE_A_ACTIVE))
            b_act = bool(tw and (tw["flags"] & TTL_WAVE_B_ACTIVE))
            single_fault = bool(tw and (a_act != b_act))
            if q & SIG_LOST:
                col_a = col_b = "#888E80"
            if single_fault:
                if not a_act:
                    col_a = "#9BA48C"
                if not b_act:
                    col_b = "#9BA48C"

            row_h = max(12, (wh - 12) / 3.0)
            y_a, y_b, y_z = y_top + 4, y_top + 4 + row_h + 3, y_top + 4 + 2 * (row_h + 3)
            sig_h = max(10, row_h - 4)
            for yr, col in ((y_a, col_a), (y_b, col_b), (y_z, col_z)):
                c.create_rectangle(6, yr + (sig_h - 10) / 2, 16, yr + (sig_h + 10) / 2, fill=col, outline="")

            if tw and tw["sample_count"] > 1:
                n = tw["sample_count"]
                dx = ww / max(1, n - 1)
                first_a = first_b = -1
                for i in range(1, n):
                    if not tw["a"][i - 1] and tw["a"][i] and first_a < 0:
                        first_a = x0 + i * dx
                    if not tw["b"][i - 1] and tw["b"][i] and first_a >= 0 and first_b < 0:
                        first_b = x0 + i * dx
                if not single_fault and (tw["flags"] & TTL_WAVE_PHASE_VALID) and first_a >= 0 and first_b > first_a:
                    c.create_rectangle(first_a, y_a + sig_h + 1, first_b, y_a + sig_h + 3.5, fill="#E89B00", outline="")

                for bits, yr, col in ((tw["a"], y_a, col_a), (tw["b"], y_b, col_b), (tw["z"], y_z, col_z)):
                    pts = []
                    for i, bv in enumerate(bits):
                        px = x0 + i * dx
                        py = yr + (0 if bv else sig_h)
                        if i > 0:
                            pts.extend([px, yr + (0 if bits[i - 1] else sig_h)])
                        pts.extend([px, py])
                    if len(pts) >= 4:
                        c.create_line(*pts, fill=col, width=1.6)

                la = 1 if (tw["flags"] & TTL_WAVE_A_LVL) else 0
                lb = 1 if (tw["flags"] & TTL_WAVE_B_LVL) else 0
                zl = 1 if (enc["flags"] & ENC_FLAG_J2_Z_LVL) else 0
                zc = enc["j2_index_count"] if enc else 0
                if single_fault:
                    self.lbl_strip_info.configure(text=f"1-CH FAULT: {'B' if a_act else 'A'} LOST!  A:{la} B:{lb} Z:{zl}", fg=C_RED)
                elif tw["flags"] & TTL_WAVE_PHASE_VALID:
                    rhz = snap["telem"]["ttl_edge_rate_hz"]
                    rstr = f"{rhz/1000:.1f}k" if rhz >= 1000 else f"{rhz}Hz"
                    da = f"{snap['telem']['tv_a_permille']//10}%" if snap["telem"]["tv_a_permille"] <= 1000 else "--%"
                    db = f"{snap['telem']['tv_b_permille']//10}%" if snap["telem"]["tv_b_permille"] <= 1000 else "--%"
                    self.lbl_strip_info.configure(text=f"dPh:{fmt_phase(True, tw['phase_diff_ddeg'])}  DA:{da} DB:{db}  {rstr}", fg=C_TEXT)
                else:
                    self.lbl_strip_info.configure(text=f"TTL STATIC  A:{la} B:{lb} Z:{zl}(#{zc})  Vel:0", fg=C_TEXT)
            else:
                self.lbl_strip_info.configure(text="TTL Level Scope: waiting capture...", fg=C_MUTED)

    def _draw_ats_bars(self):
        c = self.bars_canvas
        w, h = c.winfo_width(), c.winfo_height()
        if w < 180 or h < 120:
            return
        c.delete("all")
        snap = self.last_snap
        is_ttl = snap["is_ttl"] if snap else bool(self.work_mode & LOWER_MODE_TTL)
        tv = snap is not None
        t = snap["telem"] if tv else {}

        if not is_ttl:
            sin_mv = t.get("sin_vpp_mv", 0)
            cos_mv = t.get("cos_vpp_mv", 0)
            ratio_ok = tv and sin_mv > 20 and cos_mv > 20
            ratio_m = round(sin_mv * 1000 / cos_mv) if ratio_ok else 0
            ph_ok = tv and bool(t["signal_quality"] & SIG_PHASE_VALID)
            ph_d = t.get("phase_err_ddeg", 0) if ph_ok else 0
            tva_ok = tv and t["tv_a_permille"] <= 1000
            tvb_ok = tv and t["tv_b_permille"] <= 1000
            tva = t.get("tv_a_permille", 0) if tva_ok else 0
            tvb = t.get("tv_b_permille", 0) if tvb_ok else 0

            rows = [
                ("Sig A", 400, 1400, 850, 1150, 700, 1300, True, False, sin_mv, tv, 200, ["0.4","0.6","0.8","1.0","1.2","1.4"], f"{sin_mv/1000:.3f} V" if tv else "-.--- V", tv and (sin_mv < 700 or sin_mv > 1300)),
                ("Sig B", 400, 1400, 850, 1150, 700, 1300, True, False, cos_mv, tv, 200, ["0.4","0.6","0.8","1.0","1.2","1.4"], f"{cos_mv/1000:.3f} V" if tv else "-.--- V", tv and (cos_mv < 700 or cos_mv > 1300)),
                ("A / B", 600, 1400, 900, 1100, 0, 0, False, True, ratio_m, ratio_ok, 200, ["0.6","0.8","1.0","1.2","1.4"], f"{ratio_m/1000:.3f}" if ratio_ok else "-.---", ratio_ok and (ratio_m < 900 or ratio_m > 1100)),
                ("Pha", -150, 150, -50, 50, 0, 0, False, True, ph_d, ph_ok, 50, ["-15","-10","-5","0","5","10","15"], fmt_phase(ph_ok, ph_d), ph_ok and abs(ph_d) > 50),
                ("TV A", 300, 700, 450, 550, 0, 0, False, True, tva, tva_ok, 100, ["30","40","50","60","70%"], f"{tva/10:.1f} %" if tva_ok else "--.- %", tva_ok and (tva < 450 or tva > 550)),
                ("TV B", 300, 700, 450, 550, 0, 0, False, True, tvb, tvb_ok, 100, ["30","40","50","60","70%"], f"{tvb/10:.1f} %" if tvb_ok else "--.- %", tvb_ok and (tvb < 450 or tvb > 550)),
            ]
            self.lbl_sum_left.configure(fg=C_SUB, text=f"SINpp: {sin_mv} mV · COSpp: {cos_mv} mV" if tv else "SINpp: ---- mV · COSpp: ---- mV")
            self.lbl_sum_right.configure(text=f"Rmin..max: {t['radius_min_mv']}..{t['radius_max_mv']} mV · Rad: {t['radius_counts']}" if tv else "Rmin..max: ----..---- mV")
        else:
            r_mv = (t.get("vpp_avg_mv", 0) + 1) // 2 if tv else 0
            ph_ok = tv and bool(t["signal_quality"] & SIG_PHASE_VALID)
            ph_d = t.get("phase_err_ddeg", 0) if ph_ok else 0
            tva_ok = tv and t["tv_a_permille"] <= 1000
            tvb_ok = tv and t["tv_b_permille"] <= 1000
            tva = t.get("tv_a_permille", 0) if tva_ok else 0
            tvb = t.get("tv_b_permille", 0) if tvb_ok else 0
            rhz = t.get("ttl_edge_rate_hz", 0) if tv else 0
            rk10 = min(10000, rhz // 100)
            r_txt = (f"{rhz/1000:.1f}kHz" if rhz >= 1000 else f"{rhz} Hz") if tv else "--- Hz"

            rows = [
                ("Sig R", 400, 1400, 850, 1150, 700, 1300, True, False, r_mv, tv, 200, ["0.4","0.6","0.8","1.0","1.2","1.4"], f"{r_mv/1000:.3f} V" if tv else "-.--- V", tv and (r_mv < 700 or r_mv > 1300)),
                ("Pha", -150, 150, -50, 50, 0, 0, False, True, ph_d, ph_ok, 50, ["-15","-10","-5","0","5","10","15"], fmt_phase(ph_ok, ph_d), ph_ok and abs(ph_d) > 50),
                ("TV A", 300, 700, 450, 550, 0, 0, False, True, tva, tva_ok, 100, ["30","40","50","60","70%"], f"{tva/10:.1f} %" if tva_ok else "--.- %", tva_ok and (tva < 450 or tva > 550)),
                ("TV B", 300, 700, 450, 550, 0, 0, False, True, tvb, tvb_ok, 100, ["30","40","50","60","70%"], f"{tvb/10:.1f} %" if tvb_ok else "--.- %", tvb_ok and (tvb < 450 or tvb > 550)),
                ("Rate", 0, 5000, 0, 4000, 0, 0, False, False, rk10, tv, 1000, ["0","100","200","300","400","500"], r_txt, tv and rk10 > 4000),
            ]
            tw = snap["ttl_wave"] if tv else None
            a_act = bool(tw and (tw["flags"] & TTL_WAVE_A_ACTIVE))
            b_act = bool(tw and (tw["flags"] & TTL_WAVE_B_ACTIVE))
            if tw and (a_act != b_act):
                self.lbl_sum_left.configure(fg=C_RED, text=f"1-CH FAULT: {'B' if a_act else 'A'} LOST (No Vel / Plot)")
            elif tw and (tw["flags"] & TTL_WAVE_PHASE_VALID):
                da = f"{tva/10:.1f}%" if tva_ok else "--.-%"
                db = f"{tvb/10:.1f}%" if tvb_ok else "--.-%"
                self.lbl_sum_left.configure(fg=C_SUB, text=f"dPh: {fmt_phase(True, tw['phase_diff_ddeg'])} · DA: {da} · DB: {db}")
            else:
                self.lbl_sum_left.configure(fg=C_SUB, text="dPh: ---.-° · DA: --.-% · DB: --.-%")
            vel = (tw["vel_edges_s"] * snap["pitch_nm"]) / (max(1, snap["interp_ttl"]) * 4 * 1e6) if tv else 0.0
            self.lbl_sum_right.configure(text=f"Vel: {vel:+.2f} mm/s · R: {(t['radius_min_mv']+1)//2}..{(t['radius_max_mv']+1)//2} mV" if tv else "Vel: --.-- mm/s")

        pitch = h / max(len(rows), 1)
        lbl_w, val_w = 56, 86
        tx0 = lbl_w + 8
        tw_px = max(60, w - tx0 - val_w - 10)
        th = max(14, min(18, int(pitch * 0.42)))

        for i, (name, vmin, vmax, tol_lo, tol_hi, warn_lo, warn_hi, has_warn, center_orig, val, valid, step, ticks, vtxt, out_r) in enumerate(rows):
            ry = int(i * pitch + max(2, (pitch - th - 14) / 2))
            mx = lambda v, _lo=vmin, _hi=vmax: tx0 + max(0.0, min(1.0, (v - _lo) / (_hi - _lo))) * tw_px

            c.create_text(4, ry + th / 2, text=name, fill=C_TEXT, anchor="w", font=(FONT_UI, 9, "bold"))
            c.create_rectangle(tx0, ry, tx0 + tw_px, ry + th, fill="#FFFFFF", outline="#222222", width=1.5)

            if valid:
                in_ok = tol_lo <= val <= tol_hi
                in_warn = has_warn and (warn_lo <= val <= warn_hi) and not in_ok
                fcol = "#22B048" if in_ok else (C_BLUE if in_warn else C_RED)
                if center_orig:
                    xm, xv = mx((vmin + vmax) / 2.0), mx(val)
                    lx, rx = min(xm, xv), max(xm, xv)
                    if rx - lx < 6:
                        cx = max(tx0 + 1, min(tx0 + tw_px - 7, xv - 3))
                        c.create_rectangle(cx, ry + 1, cx + 6, ry + th - 1, fill=fcol, outline="")
                    else:
                        c.create_rectangle(lx, ry + 1, rx, ry + th - 1, fill=fcol, outline="")
                else:
                    xv = mx(val)
                    c.create_rectangle(tx0 + 1, ry + 1, max(tx0 + 3, min(tx0 + tw_px - 1, xv)), ry + th - 1, fill=fcol, outline="")

            if has_warn:
                c.create_rectangle(mx(warn_lo) - 1, ry, mx(warn_lo) + 1, ry + th, fill=C_BLUE, outline="")
                c.create_rectangle(mx(warn_hi) - 1, ry, mx(warn_hi) + 1, ry + th, fill=C_BLUE, outline="")
            c.create_rectangle(mx(tol_lo) - 1, ry, mx(tol_lo) + 1, ry + th, fill=C_RED, outline="")
            c.create_rectangle(mx(tol_hi) - 1, ry, mx(tol_hi) + 1, ry + th, fill=C_RED, outline="")
            c.create_rectangle(tx0, ry, tx0 + tw_px, ry + th, outline="#222222", width=1.5)

            tv_cur = vmin
            idx_t = 0
            while tv_cur <= vmax + 1e-6:
                px = mx(tv_cur)
                c.create_line(px, ry + th, px, ry + th + 3, fill="#5C6638")
                if idx_t < len(ticks):
                    c.create_text(px, ry + th + 4, text=ticks[idx_t], fill=C_MUTED, anchor="n", font=(FONT_MONO, 8))
                tv_cur += step
                idx_t += 1

            c.create_text(w - 4, ry + th / 2, text=vtxt, fill=(C_MUTED if not valid else (C_RED if out_r else C_TEXT)), anchor="e", font=(FONT_MONO, 9, "bold"))

    # ------------------------------------------------------------------
    # Modals: PWM21 No Hardware, Factory PIN / P2, Remote Update
    # ------------------------------------------------------------------
    def _center_modal(self, win: tk.Toplevel, w: int, h: int):
        self.root.update_idletasks()
        x = self.root.winfo_rootx() + max(0, (self.root.winfo_width() - w) // 2)
        y = self.root.winfo_rooty() + max(0, (self.root.winfo_height() - h) // 2)
        win.geometry(f"{w}x{h}+{x}+{y}")

    def show_no_hw_modal(self):
        if self.no_hw_modal is not None and self.no_hw_modal.winfo_exists():
            return
        win = tk.Toplevel(self.root)
        self.no_hw_modal = win
        win.title(self.tr("no_hw_hdr"))
        win.configure(bg="#F2F2F2")
        win.transient(self.root)
        win.grab_set()
        win.resizable(False, False)
        self._center_modal(win, 500, 210)

        hdr = tk.Frame(win, bg=C_HDR, height=30, highlightbackground="#B4BD72", highlightthickness=1)
        hdr.pack(fill="x")
        hdr.pack_propagate(False)
        tk.Label(hdr, text=self.tr("no_hw_hdr"), bg=C_HDR, fg="#111111", font=(FONT_UI, 10, "bold")).pack(side="left", padx=12)

        body = tk.Frame(win, bg="#F2F2F2", padx=24, pady=18)
        body.pack(fill="both", expand=True)
        ico = tk.Canvas(body, width=48, height=48, bg="#F2F2F2", highlightthickness=0)
        ico.pack(side="left", padx=(0, 20))
        ico.create_oval(3, 3, 45, 45, fill="#D9221A", outline="#6E0A06", width=1.5)
        ico.create_line(15, 15, 33, 33, fill="#FFFFFF", width=4.5, capstyle="round")
        ico.create_line(33, 15, 15, 33, fill="#FFFFFF", width=4.5, capstyle="round")

        tf = tk.Frame(body, bg="#F2F2F2")
        tf.pack(side="left", fill="both", expand=True)
        tk.Label(tf, text=self.tr("no_hw_l1"), bg="#F2F2F2", fg="#111", font=(FONT_UI, 10, "bold"), anchor="w").pack(anchor="w", pady=(0, 8))
        tk.Label(tf, text=self.tr("no_hw_l2"), bg="#F2F2F2", fg="#111", font=(FONT_UI, 9), anchor="w").pack(anchor="w")
        tk.Label(tf, text=self.tr("no_hw_b1"), bg="#F2F2F2", fg="#111", font=(FONT_UI, 9), anchor="w").pack(anchor="w", padx=(10, 0))
        tk.Label(tf, text=self.tr("no_hw_b2"), bg="#F2F2F2", fg="#111", font=(FONT_UI, 9), anchor="w").pack(anchor="w", padx=(10, 0))

        act = tk.Frame(win, bg="#F2F2F2", pady=12)
        act.pack(fill="x")
        self._mk_btn(act, self.tr("ok"), lambda: (self._close_no_hw_modal(), self.navigate("hw")),
                     bg="#E9F0F6", fg="#111", border="#3C7FB1", width=10).pack()

    def _close_no_hw_modal(self):
        if self.no_hw_modal is not None:
            try:
                self.no_hw_modal.destroy()
            except Exception:
                pass
            self.no_hw_modal = None

    def open_pin_modal(self):
        win = tk.Toplevel(self.root)
        win.title(self.tr("pin_hdr"))
        win.configure(bg=C_PANEL)
        win.transient(self.root)
        win.grab_set()
        win.resizable(False, False)
        self._center_modal(win, 340, 175)

        hdr = tk.Frame(win, bg=C_HDR, height=28)
        hdr.pack(fill="x")
        tk.Label(hdr, text=self.tr("pin_hdr"), bg=C_HDR, fg=C_TEXT, font=(FONT_UI, 9, "bold")).pack(side="left", padx=10, pady=4)

        body = tk.Frame(win, bg=C_PANEL, padx=18, pady=14)
        body.pack(fill="both", expand=True)
        tk.Label(body, text=self.tr("pin_prompt"), bg=C_PANEL, fg=C_TEXT, font=(FONT_UI, 10)).pack(anchor="w")
        ent = tk.Entry(body, show="*", font=(FONT_MONO, 12))
        ent.pack(fill="x", pady=8)
        err = tk.Label(body, text="", bg=C_PANEL, fg=C_RED, font=(FONT_UI, 9))
        err.pack(anchor="w")

        def submit(_e=None):
            if ent.get() == "8848":
                win.destroy()
                self.open_p2_modal()
            else:
                err.configure(text=self.tr("pin_wrong"))

        ent.bind("<Return>", submit)
        bf = tk.Frame(body, bg=C_PANEL)
        bf.pack(fill="x", pady=(4, 0))
        self._mk_btn(bf, self.tr("pin_ok"), submit, bg=C_GREEN, fg="#FFF", border="#0F5E34").pack(side="right", padx=(6, 0))
        self._mk_btn(bf, self.tr("cancel"), win.destroy).pack(side="right")
        ent.focus_set()

    def open_p2_modal(self):
        win = tk.Toplevel(self.root)
        self.p2_modal = win
        win.title(self.tr("p2_hdr"))
        win.configure(bg=C_PANEL)
        win.transient(self.root)
        win.grab_set()
        self._center_modal(win, 580, 340)

        hdr = tk.Frame(win, bg=C_HDR, height=28)
        hdr.pack(fill="x")
        tk.Label(hdr, text=self.tr("p2_hdr"), bg=C_HDR, fg=C_TEXT, font=(FONT_UI, 9, "bold")).pack(side="left", padx=10, pady=4)
        self.lbl_p2_st = tk.Label(hdr, text="N/A", bg=C_HDR, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_p2_st.pack(side="right", padx=10)

        body = tk.Frame(win, bg=C_PANEL, padx=16, pady=12)
        body.pack(fill="both", expand=True)

        tk.Label(body, text=self.tr("p2_swl"), bg=C_PANEL, fg=C_TEXT, font=(FONT_UI, 9, "bold")).pack(anchor="w")
        r1 = tk.Frame(body, bg=C_PANEL)
        r1.pack(fill="x", pady=(6, 12))
        self.p2_btn_x10 = self._mk_btn(r1, "×1.0\nSWL1=H, SWL2=H", lambda: self._set_p2_swl(3), pady=8)
        self.p2_btn_x18 = self._mk_btn(r1, f"{self.tr('p2_x18')}\nSWL1=H, SWL2=L", lambda: self._set_p2_swl(1), pady=8)
        self.p2_btn_apc = self._mk_btn(r1, "APC\nSWL1=L, SWL2=H", lambda: self._set_p2_swl(2), pady=8)
        for b in (self.p2_btn_x10, self.p2_btn_x18, self.p2_btn_apc):
            b.pack(side="left", fill="x", expand=True, padx=4)

        r2 = tk.Frame(body, bg=C_PANEL)
        r2.pack(fill="x", pady=(0, 10))
        qf = tk.Frame(r2, bg=C_PANEL)
        qf.pack(side="left", fill="x", expand=True, padx=(0, 6))
        tk.Label(qf, text=self.tr("p2_q"), bg=C_PANEL, font=(FONT_UI, 9, "bold")).pack(anchor="w")
        qbf = tk.Frame(qf, bg=C_PANEL); qbf.pack(fill="x", pady=4)
        self.p2_q_hi = self._mk_btn(qbf, self.tr("p2_hi"), lambda: self._set_p2_bit(2, True))
        self.p2_q_lo = self._mk_btn(qbf, self.tr("p2_lo"), lambda: self._set_p2_bit(2, False))
        self.p2_q_hi.pack(side="left", fill="x", expand=True, padx=2)
        self.p2_q_lo.pack(side="left", fill="x", expand=True, padx=2)

        pf = tk.Frame(r2, bg=C_PANEL)
        pf.pack(side="left", fill="x", expand=True, padx=(6, 0))
        tk.Label(pf, text=self.tr("p2_p"), bg=C_PANEL, font=(FONT_UI, 9, "bold")).pack(anchor="w")
        pbf = tk.Frame(pf, bg=C_PANEL); pbf.pack(fill="x", pady=4)
        self.p2_p_hi = self._mk_btn(pbf, self.tr("p2_hi"), lambda: self._set_p2_bit(3, True))
        self.p2_p_lo = self._mk_btn(pbf, self.tr("p2_lo"), lambda: self._set_p2_bit(3, False))
        self.p2_p_hi.pack(side="left", fill="x", expand=True, padx=2)
        self.p2_p_lo.pack(side="left", fill="x", expand=True, padx=2)

        self.lbl_p2_sum = tk.Label(body, text="mask=0x0D", bg=C_PANEL, fg=C_SUB, font=(FONT_MONO, 9))
        self.lbl_p2_sum.pack(anchor="w", pady=(6, 12))

        ft = tk.Frame(body, bg=C_PANEL)
        ft.pack(fill="x")
        self._mk_btn(ft, self.tr("p2_query"), lambda: self._send_p2("QUERY"), bg=C_BLUE, fg="#FFF", border="#15488A").pack(side="left", padx=3)
        self._mk_btn(ft, self.tr("p2_reset"), lambda: self._send_p2("RESET"), bg=C_AMBER, fg="#FFF", border="#965000").pack(side="left", padx=3)
        self._mk_btn(ft, self.tr("p2_save"), lambda: self._send_p2("SAVE"), bg=C_GREEN, fg="#FFF", border="#0F5E34").pack(side="left", padx=3)

        def close_p2():
            self.p2_modal = None
            win.destroy()

        self._mk_btn(ft, self.tr("p2_close"), close_p2, bg=C_GRAY_BTN, fg="#FFF", border="#4A5247").pack(side="right")
        win.protocol("WM_DELETE_WINDOW", close_p2)
        self._send_p2("QUERY")

    def _set_p2_swl(self, v: int):
        self.p2_mask = (self.p2_mask & ~3) | v
        self._send_p2("APPLY")

    def _set_p2_bit(self, b: int, hi: bool):
        self.p2_mask = (self.p2_mask | (1 << b)) if hi else (self.p2_mask & ~(1 << b))
        self._send_p2("APPLY")

    def _send_p2(self, action: str):
        try:
            d = self.mgr.enqueue_stc_p2(action, self.p2_mask)
            self._render_p2_state(d)
        except Exception as e:
            messagebox.showerror(self.tr("brand"), self.tr("op_fail") + str(e), parent=self.p2_modal or self.root)

    def _render_p2_state(self, p2: dict):
        if self.p2_modal is None or not self.p2_modal.winfo_exists():
            return
        if p2["state"] & 1:
            self.p2_mask = p2["current_mask"] & 0x0F
        swl = self.p2_mask & 3
        def _st(btn, on):
            btn.configure(bg=C_GREEN if on else "#E8ECD0", fg="#FFF" if on else C_TEXT)
        _st(self.p2_btn_x10, swl == 3)
        _st(self.p2_btn_x18, swl == 1)
        _st(self.p2_btn_apc, swl == 2)
        _st(self.p2_q_hi, bool(self.p2_mask & 4))
        _st(self.p2_q_lo, not (self.p2_mask & 4))
        _st(self.p2_p_hi, bool(self.p2_mask & 8))
        _st(self.p2_p_lo, not (self.p2_mask & 8))
        self.lbl_p2_st.configure(text="BUSY..." if (p2["state"] & 2) else f"cur=0x{p2['current_mask']:x} ee=0x{p2['eeprom_mask']:x}")
        self.lbl_p2_sum.configure(text=f"mask=0x{self.p2_mask:02X}  SWL1={1 if (self.p2_mask&1) else 0}  SWL2={1 if (self.p2_mask&2) else 0}  Q={1 if (self.p2_mask&4) else 0}  P={1 if (self.p2_mask&8) else 0}")

    def _render_update_state(self, u: dict):
        if u["running"]:
            self.upd_was_running = True
            win = self._ensure_update_modal()
            self.upd_prompt_frm.pack_forget()
            self.upd_prog_frm.pack(fill="both", expand=True)
            self.upd_btn_done.pack_forget()
            self.upd_bar["value"] = u["pct"]
            self.lbl_upd_msg.configure(text=u["msg"] or self.tr("upd_run"))
            return
        if self.upd_was_running:
            self.upd_was_running = False
            if self.upd_modal is not None and self.upd_modal.winfo_exists():
                self.upd_bar["value"] = 100 if u["ok"] else u["pct"]
                self.lbl_upd_msg.configure(text=u["msg"] or (self.tr("upd_done") if u["ok"] else self.tr("upd_fail")))
                self.upd_btn_done.pack(side="right")
            return
        if u["available"] and not self.upd_dismissed and self.upd_modal is None:
            self._ensure_update_modal()
            self.lbl_upd_ver.configure(text=self.tr("upd_found").format(v=u["version"]))
            self.lbl_upd_notes.configure(text=u["notes"] or self.tr("upd_notes"))

    def _ensure_update_modal(self):
        if self.upd_modal is not None and self.upd_modal.winfo_exists():
            return self.upd_modal
        win = tk.Toplevel(self.root)
        self.upd_modal = win
        win.title(self.tr("upd_hdr"))
        win.configure(bg=C_PANEL)
        win.transient(self.root)
        win.grab_set()
        win.resizable(False, False)
        self._center_modal(win, 460, 200)

        hdr = tk.Frame(win, bg=C_HDR, height=28)
        hdr.pack(fill="x")
        tk.Label(hdr, text=self.tr("upd_hdr"), bg=C_HDR, fg=C_TEXT, font=(FONT_UI, 9, "bold")).pack(side="left", padx=10, pady=4)

        wrap = tk.Frame(win, bg=C_PANEL, padx=16, pady=12)
        wrap.pack(fill="both", expand=True)

        self.upd_prompt_frm = tk.Frame(wrap, bg=C_PANEL)
        self.upd_prompt_frm.pack(fill="both", expand=True)
        self.lbl_upd_ver = tk.Label(self.upd_prompt_frm, text="", bg=C_PANEL, fg="#11366C", font=(FONT_UI, 12, "bold"), anchor="w")
        self.lbl_upd_ver.pack(fill="x", pady=(0, 8))
        self.lbl_upd_notes = tk.Label(self.upd_prompt_frm, text="", bg="#FFFFFF", fg=C_SUB, font=(FONT_UI, 9), anchor="nw", justify="left", wraplength=410, padx=10, pady=8, highlightbackground="#B8C094", highlightthickness=1)
        self.lbl_upd_notes.pack(fill="both", expand=True)
        bf = tk.Frame(self.upd_prompt_frm, bg=C_PANEL, pady=8)
        bf.pack(fill="x")
        self._mk_btn(bf, self.tr("ok"), self._accept_update, bg=C_GREEN, fg="#FFF", border="#0F5E34", width=10).pack(side="right", padx=(8, 0))
        self._mk_btn(bf, self.tr("upd_later"), self._dismiss_update).pack(side="right")

        self.upd_prog_frm = tk.Frame(wrap, bg=C_PANEL)
        self.lbl_upd_msg = tk.Label(self.upd_prog_frm, text="", bg=C_PANEL, fg=C_SUB, font=(FONT_UI, 10, "bold"), anchor="w")
        self.lbl_upd_msg.pack(fill="x", pady=(10, 12))
        self.upd_bar = ttk.Progressbar(self.upd_prog_frm, maximum=100, mode="determinate")
        self.upd_bar.pack(fill="x")
        pf = tk.Frame(self.upd_prog_frm, bg=C_PANEL, pady=10)
        pf.pack(fill="x")
        self.upd_btn_done = self._mk_btn(pf, self.tr("done"), self._close_update_modal)
        return win

    def _accept_update(self):
        try:
            self.mgr.accept_update()
        except Exception as e:
            self.upd_prompt_frm.pack_forget()
            self.upd_prog_frm.pack(fill="both", expand=True)
            self.lbl_upd_msg.configure(text=f"{self.tr('upd_fail')}: {e}")
            self.upd_btn_done.pack(side="right")

    def _dismiss_update(self):
        self.upd_dismissed = True
        self.mgr.dismiss_update()
        self._close_update_modal()

    def _close_update_modal(self):
        if self.upd_modal is not None:
            try:
                self.upd_modal.destroy()
            except Exception:
                pass
            self.upd_modal = None

    # ------------------------------------------------------------------
    # Close & Guaranteed Disconnect
    # ------------------------------------------------------------------
    def on_close(self):
        if self.mgr.upd_running and not self.self_test:
            messagebox.showwarning(self.tr("brand"), self.tr("upd_no_close"), parent=self.root)
            return
        self.closing = True
        try:
            self.mgr.close()
        finally:
            try:
                self.root.destroy()
            except Exception:
                pass

    def _self_test_step(self, attempt: int = 0):
        if self.connected and self.last_snap is not None:
            self.work_mode = LOWER_MODE_CAL_OUT_EN
            self.send_ui("SELECT_SETUP")
            self.send_ui("ENTER_DEBUG")
            self.root.update()
            self._redraw_all_debug()
            self.root.update()
            print(f"SELF_TEST_OK port={self.last_port} vbat={self.last_snap['power']['vbat_mv']}", flush=True)
            self.on_close()
            return
        if attempt >= 30:
            print(f"SELF_TEST_NO_HW init_done={self.mgr.initial_scan_done}", flush=True)
            self.on_close()
            return
        self.root.after(150, lambda: self._self_test_step(attempt + 1))


def main():
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    ku.crypto_self_test()
    ap = argparse.ArgumentParser()
    ap.add_argument("--update-url", default="")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    root = tk.Tk()
    KsStudioApp(root, resolve_update_url(args.update_url), self_test=args.self_test)
    root.mainloop()


if __name__ == "__main__":
    main()

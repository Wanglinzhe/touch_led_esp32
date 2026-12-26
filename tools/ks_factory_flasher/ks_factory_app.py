#!/usr/bin/env python3
"""
KS Factory Flasher — Standalone Single-Unit Production Flashing & Key Issuance GUI.

Enforces strict 1-to-1 per-device binding ("一次只能生成一份"):
  - No batch mode, no manual UID input.
  - Exclusive single-unit run lock.
  - Hash-chained production ledger blocks duplicate UIDs.
  - Physical unplug/change latch locks the button until the board is swapped.
  - Controlled supervisor RMA override with PIN + mandatory reason + audit trail.
"""
import argparse
import ctypes
import os
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, scrolledtext, ttk

import ks_updater as ku
from ks_factory_core import (
    DEFAULT_OUTPUT_DIR,
    FactoryEngine,
    FlashConfig,
    UnitResult,
    _app_base_dir,
    _sign_single_license_in_ram,
    discover_tools,
)
from ks_factory_ledger import FactoryLedger

FONT_UI = "Microsoft YaHei UI"
FONT_MONO = "Consolas"

# Industrial Navy-Slate + Clean Card Palette (visually distinct from KS Studio)
C_BG = "#EDF1F5"
C_HDR = "#0F2B4E"
C_CARD = "#FFFFFF"
C_CARD_HDR = "#DCE5F0"
C_BORDER = "#B0C0D4"
C_TEXT = "#142030"
C_MUTED = "#53657B"
C_BLUE = "#1B5EAB"
C_GREEN = "#15803D"
C_AMBER = "#B45309"
C_RED = "#B91C1C"
C_GRAY = "#64748B"

BASE_DIR = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))

STEPS = [
    ("verify", "1. 固件完整性与签名预检"),
    ("stm32", "2. STM32 主控烧录 (BL + 主程序)"),
    ("esp32", "3. ESP32 显示端烧录 (空片直烧 / 桥接)"),
    ("license", "4. 读取硬件 UID 并签发 1 份专属授权"),
    ("pair", "5. 写入本机唯一随机 I2C 配对密钥"),
    ("lock", "6. 可选硬件写保护 / 读保护 (WRP / RDP1)"),
]


def _default_fw_paths() -> dict:
    fw_dir = _app_base_dir() / "firmware"
    return {
        "stm_bl": str(fw_dir / "stm32_usb_bootloader.bin") if (fw_dir / "stm32_usb_bootloader.bin").is_file() else "",
        "stm_app": str(fw_dir / "grating_lower_g431_signed.bin") if (fw_dir / "grating_lower_g431_signed.bin").is_file() else "",
        "esp_bl": str(fw_dir / "esp32_bootloader.bin") if (fw_dir / "esp32_bootloader.bin").is_file() else "",
        "esp_part": str(fw_dir / "esp32_partition_table.bin") if (fw_dir / "esp32_partition_table.bin").is_file() else "",
        "esp_otadata": str(fw_dir / "esp32_ota_data_initial.bin") if (fw_dir / "esp32_ota_data_initial.bin").is_file() else "",
        "esp_app": str(fw_dir / "grating_ats_console_signed.bin") if (fw_dir / "grating_ats_console_signed.bin").is_file() else "",
    }


class KsFactoryApp:
    def __init__(self, root: tk.Tk, self_test_mode: str = ""):
        self.root = root
        self.self_test_mode = self_test_mode
        self.ledger = FactoryLedger()
        self.engine = FactoryEngine(self.ledger)
        self.step_labels = {}
        self.logo_img = None

        self._setup_window()
        self._build_ui()
        self._refresh_ports()
        self._refresh_stats()
        self._log_tool_status()

        if not self.ledger.chain_ok:
            self._log(f"警告: {self.ledger.chain_error}")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        if self.self_test_mode == "unit":
            self.root.after(200, self._run_self_test_unit)
        elif self.self_test_mode == "live":
            self.root.after(200, self._run_self_test_live)

    def _setup_window(self):
        self.root.title("凯上调试盒 · 产线烧录与单机发证系统")
        self.root.geometry("1180x780")
        self.root.minsize(1020, 680)
        self.root.configure(bg=C_BG)
        ico = BASE_DIR / "ks_factory.ico"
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
        style.configure("Fac.Treeview", rowheight=26, font=(FONT_MONO, 9))
        style.configure("Fac.Treeview.Heading", background=C_CARD_HDR, foreground=C_TEXT, font=(FONT_UI, 9, "bold"))

    def _mk_card(self, parent, title: str):
        outer = tk.Frame(parent, bg=C_CARD, highlightbackground=C_BORDER, highlightthickness=1)
        hdr = tk.Frame(outer, bg=C_CARD_HDR, height=30)
        hdr.pack(fill="x")
        hdr.pack_propagate(False)
        tk.Label(hdr, text=title, bg=C_CARD_HDR, fg=C_TEXT, font=(FONT_UI, 9, "bold")).pack(side="left", padx=10)
        body = tk.Frame(outer, bg=C_CARD, padx=12, pady=10)
        body.pack(fill="both", expand=True)
        return outer, body

    def _build_ui(self):
        # Top Header
        top = tk.Frame(self.root, bg=C_HDR, height=58)
        top.pack(fill="x")
        top.pack_propagate(False)
        logo_p = BASE_DIR / "ks_factory_topbar.png"
        if logo_p.is_file():
            try:
                self.logo_img = tk.PhotoImage(file=str(logo_p))
                tk.Label(top, image=self.logo_img, bg=C_HDR).pack(side="left", padx=(14, 10))
            except Exception:
                pass
        tbox = tk.Frame(top, bg=C_HDR)
        tbox.pack(side="left")
        tk.Label(tbox, text="凯上调试盒 · 产线烧录与单机发证系统", bg=C_HDR, fg="#FFFFFF",
                 font=(FONT_UI, 14, "bold")).pack(anchor="w")
        tk.Label(tbox, text="严格单台模式：每次仅烧录 1 台并仅生成 1 份设备专属密钥，拔下换板后自动解锁下一台",
                 bg=C_HDR, fg="#BFD4F0", font=(FONT_UI, 8)).pack(anchor="w")

        self.lbl_top_pill = tk.Label(top, text="● 就绪 (待接入新板)", bg="#DCFCE7", fg=C_GREEN,
                                     font=(FONT_UI, 9, "bold"), padx=12, pady=4)
        self.lbl_top_pill.pack(side="right", padx=16)

        # Main Split Area
        main = tk.Frame(self.root, bg=C_BG)
        main.pack(fill="both", expand=True, padx=12, pady=10)

        left = tk.Frame(main, bg=C_BG, width=460)
        left.pack(side="left", fill="y", padx=(0, 10))
        left.pack_propagate(False)

        right = tk.Frame(main, bg=C_BG)
        right.pack(side="left", fill="both", expand=True)

        fw = _default_fw_paths()

        # Left Card 1: STM32
        c_stm, b_stm = self._mk_card(left, "STM32G431 主控烧录配置")
        c_stm.pack(fill="x", pady=(0, 8))
        self.var_stm_mode = tk.StringVar(value="swd_daplink")
        r_sm = tk.Frame(b_stm, bg=C_CARD)
        r_sm.pack(fill="x", pady=(0, 6))
        for txt, val in (
            ("DAPLink", "swd_daplink"),
            ("ST-Link", "swd_stlink"),
            ("CubeProg", "stm_cli"),
            ("跳过(仅发证)", "skip"),
        ):
            tk.Radiobutton(r_sm, text=txt, variable=self.var_stm_mode, value=val, bg=C_CARD,
                           font=(FONT_UI, 9), activebackground=C_CARD).pack(side="left", padx=(0, 8))
        self.var_stm_bl = self._mk_file_row(b_stm, "Bootloader:", fw["stm_bl"])
        self.var_stm_app = self._mk_file_row(b_stm, "签名主程序:", fw["stm_app"])
        r_lk = tk.Frame(b_stm, bg=C_CARD)
        r_lk.pack(fill="x", pady=(6, 0))
        self.var_wrp = tk.BooleanVar(value=False)
        self.var_rdp1 = tk.BooleanVar(value=False)
        tk.Checkbutton(r_lk, text="启用 WRP1A (锁BL)", variable=self.var_wrp, bg=C_CARD, font=(FONT_UI, 8)).pack(side="left", padx=(0, 10))
        tk.Checkbutton(r_lk, text="启用 RDP1 (禁SWD读出，禁RDP2)", variable=self.var_rdp1, bg=C_CARD, fg=C_AMBER, font=(FONT_UI, 8, "bold")).pack(side="left")

        # Left Card 2: ESP32
        c_esp, b_esp = self._mk_card(left, "ESP32-S3 显示端烧录配置")
        c_esp.pack(fill="x", pady=(0, 8))
        self.var_esp_mode = tk.StringVar(value="esptool")
        r_em = tk.Frame(b_esp, bg=C_CARD)
        r_em.pack(fill="x", pady=(0, 6))
        for txt, val in (
            ("串口直烧(空片)", "esptool"),
            ("桥接烧录", "bridge"),
            ("无屏版", "headless"),
            ("跳过", "skip"),
        ):
            tk.Radiobutton(r_em, text=txt, variable=self.var_esp_mode, value=val, bg=C_CARD,
                           font=(FONT_UI, 9), activebackground=C_CARD).pack(side="left", padx=(0, 6))
        r_ep = tk.Frame(b_esp, bg=C_CARD)
        r_ep.pack(fill="x", pady=(0, 6))
        tk.Label(r_ep, text="ESP32 串口:", bg=C_CARD, fg=C_MUTED, font=(FONT_UI, 8), width=10, anchor="w").pack(side="left")
        self.var_esp_port = tk.StringVar(value="")
        self.cmb_esp_port = ttk.Combobox(r_ep, textvariable=self.var_esp_port, width=14, state="readonly")
        self.cmb_esp_port.pack(side="left", padx=4)
        tk.Button(r_ep, text="刷新串口", command=self._refresh_ports, font=(FONT_UI, 8), padx=8).pack(side="left", padx=4)

        self.var_esp_bl = self._mk_file_row(b_esp, "Bootloader:", fw["esp_bl"])
        self.var_esp_part = self._mk_file_row(b_esp, "分区表:", fw["esp_part"])
        self.var_esp_ota = self._mk_file_row(b_esp, "OTA Data:", fw["esp_otadata"])
        self.var_esp_app = self._mk_file_row(b_esp, "签名主程序:", fw["esp_app"])

        # Left Card 3: Output & Pairing
        c_out, b_out = self._mk_card(left, "单机发证与配对设置")
        c_out.pack(fill="both", expand=True)
        self.var_prov_i2c = tk.BooleanVar(value=True)
        tk.Checkbutton(b_out, text="同时生成并写入本机唯一随机 I2C 配对密钥", variable=self.var_prov_i2c,
                       bg=C_CARD, font=(FONT_UI, 9, "bold"), fg=C_HDR).pack(anchor="w", pady=(0, 6))
        self.var_out_dir = self._mk_dir_row(b_out, "密钥输出目录:", str(DEFAULT_OUTPUT_DIR))
        r_st = tk.Frame(b_out, bg=C_CARD)
        r_st.pack(fill="x", pady=(6, 4))
        tk.Label(r_st, text="产线工位:", bg=C_CARD, fg=C_MUTED, font=(FONT_UI, 8), width=12, anchor="w").pack(side="left")
        self.var_station = tk.StringVar(value="LINE-01")
        tk.Entry(r_st, textvariable=self.var_station, font=(FONT_MONO, 9), width=18).pack(side="left", padx=4)
        self.lbl_stats = tk.Label(b_out, text="", bg="#F1F5F9", fg=C_TEXT, font=(FONT_UI, 9),
                                  anchor="w", padx=10, pady=8, relief="solid", bd=1)
        self.lbl_stats.pack(fill="x", pady=(10, 0))

        # Right Card 1: Progress & Actions
        c_run, b_run = self._mk_card(right, "单台执行与防重状态")
        c_run.pack(fill="x", pady=(0, 8))

        for key, label in STEPS:
            row = tk.Frame(b_run, bg="#F8FAFC", highlightbackground="#E2E8F0", highlightthickness=1)
            row.pack(fill="x", pady=2)
            tk.Label(row, text=label, bg="#F8FAFC", fg=C_TEXT, font=(FONT_UI, 9), anchor="w", padx=10, pady=5).pack(side="left")
            badge = tk.Label(row, text="等待", bg="#E2E8F0", fg=C_GRAY, font=(FONT_UI, 8, "bold"), width=14, pady=3)
            badge.pack(side="right", padx=6, pady=3)
            self.step_labels[key] = badge

        btn_main = tk.Frame(b_run, bg=C_CARD)
        btn_main.pack(fill="x", pady=(10, 4))
        self.btn_start = tk.Button(
            btn_main, text="▶  开始单台生产烧录（仅生成 1 份密钥）",
            command=lambda: self._start_unit(is_rma=False),
            bg=C_GREEN, fg="#FFFFFF", activebackground="#166534", activeforeground="#FFFFFF",
            font=(FONT_UI, 12, "bold"), pady=10, relief="raised", bd=2, cursor="hand2",
        )
        self.btn_start.pack(fill="x")

        btn_sub = tk.Frame(b_run, bg=C_CARD)
        btn_sub.pack(fill="x", pady=(6, 0))
        tk.Button(btn_sub, text="返修重签 (主管口令)", command=self._open_rma_dialog,
                  bg="#FEF3C7", fg=C_AMBER, font=(FONT_UI, 9, "bold"), padx=10, pady=5).pack(side="left", padx=(0, 6))
        tk.Button(btn_sub, text="产线台账 & 导出 CSV", command=self._open_ledger_dialog,
                  bg="#E0ECFF", fg=C_BLUE, font=(FONT_UI, 9, "bold"), padx=10, pady=5).pack(side="left", padx=(0, 6))
        tk.Button(btn_sub, text="打开密钥输出目录", command=self._open_output_dir,
                  bg="#E2E8F0", fg=C_TEXT, font=(FONT_UI, 9), padx=10, pady=5).pack(side="left", padx=(0, 6))
        tk.Button(btn_sub, text="修改主管口令", command=self._open_pin_dialog,
                  bg="#E2E8F0", fg=C_TEXT, font=(FONT_UI, 9), padx=10, pady=5).pack(side="right")

        self.lbl_banner = tk.Label(
            b_run, text="就绪：请接好单台待产设备后点击“开始单台生产烧录”",
            bg="#E2E8F0", fg=C_TEXT, font=(FONT_UI, 10, "bold"), pady=8,
        )
        self.lbl_banner.pack(fill="x", pady=(10, 0))

        # Right Card 2: Log Console
        c_log, b_log = self._mk_card(right, "烧录与发证日志")
        c_log.pack(fill="both", expand=True)
        self.txt_log = scrolledtext.ScrolledText(b_log, font=(FONT_MONO, 9), bg="#0F172A", fg="#E2E8F0",
                                                 insertbackground="#FFFFFF", state="disabled", height=10)
        self.txt_log.pack(fill="both", expand=True)

    def _mk_file_row(self, parent, label: str, default: str) -> tk.StringVar:
        row = tk.Frame(parent, bg=C_CARD)
        row.pack(fill="x", pady=2)
        tk.Label(row, text=label, bg=C_CARD, fg=C_MUTED, font=(FONT_UI, 8), width=10, anchor="w").pack(side="left")
        var = tk.StringVar(value=default)
        tk.Entry(row, textvariable=var, font=(FONT_MONO, 8)).pack(side="left", fill="x", expand=True, padx=4)
        def pick():
            p = filedialog.askopenfilename(parent=self.root, filetypes=[("Binary", "*.bin"), ("All", "*.*")])
            if p:
                var.set(p)
        tk.Button(row, text="...", command=pick, width=3, font=(FONT_UI, 8)).pack(side="right")
        return var

    def _mk_dir_row(self, parent, label: str, default: str) -> tk.StringVar:
        row = tk.Frame(parent, bg=C_CARD)
        row.pack(fill="x", pady=2)
        tk.Label(row, text=label, bg=C_CARD, fg=C_MUTED, font=(FONT_UI, 8), width=12, anchor="w").pack(side="left")
        var = tk.StringVar(value=default)
        tk.Entry(row, textvariable=var, font=(FONT_MONO, 8)).pack(side="left", fill="x", expand=True, padx=4)
        def pick():
            p = filedialog.askdirectory(parent=self.root)
            if p:
                var.set(p)
        tk.Button(row, text="...", command=pick, width=3, font=(FONT_UI, 8)).pack(side="right")
        return var

    def _log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        def _append():
            self.txt_log.configure(state="normal")
            self.txt_log.insert("end", f"[{ts}] {msg}\n")
            self.txt_log.see("end")
            self.txt_log.configure(state="disabled")
        self.root.after(0, _append)

    def _set_step(self, key: str, state: str, text: str):
        colors = {
            "wait": ("#E2E8F0", C_GRAY),
            "running": ("#DBEAFE", C_BLUE),
            "done": ("#DCFCE7", C_GREEN),
            "skip": ("#F1F5F9", C_GRAY),
            "blocked": ("#FEF3C7", C_AMBER),
            "fail": ("#FEE2E2", C_RED),
        }
        bg, fg = colors.get(state, ("#E2E8F0", C_GRAY))
        def _upd():
            lbl = self.step_labels.get(key)
            if lbl:
                lbl.configure(text=text, bg=bg, fg=fg)
        self.root.after(0, _upd)

    def _reset_steps(self):
        for key, _ in STEPS:
            self._set_step(key, "wait", "等待")

    def _refresh_ports(self):
        t1, t2 = ku.find_candidate_com_ports()
        ports = t1 + t2
        self.cmb_esp_port["values"] = ports
        if ports and self.var_esp_port.get() not in ports:
            # Prefer non-STM32 port if present for ESP32 direct serial
            self.var_esp_port.set(t2[0] if t2 else ports[0])

    def _refresh_stats(self):
        st = self.ledger.stats()
        chain_txt = "哈希链完整 ✓" if st["chain_ok"] else f"异常: {st['chain_error']}"
        self.lbl_stats.configure(
            text=f"累计已产设备：{st['unique_units']} 台   |   返修重签：{st['rma_count']} 次   |   台账：{chain_txt}",
            fg=C_TEXT if st["chain_ok"] else C_RED,
        )

    def _log_tool_status(self):
        t = self.engine.tools
        self._log(
            f"工具检测: OpenOCD={'OK' if t['openocd'] else '未安装'} | "
            f"STM32CLI={'OK' if t['stm_cli'] else '未安装'} | "
            f"esptool={'OK' if t['esptool'] else '未安装'}"
        )

    def _build_cfg(self, is_rma: bool = False, rma_reason: str = "") -> FlashConfig:
        return FlashConfig(
            stm_mode=self.var_stm_mode.get(),
            esp_mode=self.var_esp_mode.get(),
            esp_port=self.var_esp_port.get().strip(),
            stm_bl_path=self.var_stm_bl.get().strip(),
            stm_app_path=self.var_stm_app.get().strip(),
            esp_bl_path=self.var_esp_bl.get().strip(),
            esp_part_path=self.var_esp_part.get().strip(),
            esp_otadata_path=self.var_esp_ota.get().strip(),
            esp_app_path=self.var_esp_app.get().strip(),
            out_lic_dir=self.var_out_dir.get().strip() or str(DEFAULT_OUTPUT_DIR),
            station=self.var_station.get().strip() or "LINE-01",
            provision_i2c=bool(self.var_prov_i2c.get()),
            enable_wrp=bool(self.var_wrp.get()),
            enable_rdp1=bool(self.var_rdp1.get()),
            is_rma=is_rma,
            rma_reason=rma_reason,
        )

    def _start_unit(self, is_rma: bool = False, rma_reason: str = ""):
        if self.engine.running:
            return
        if self.engine.waiting_unplug and not is_rma:
            messagebox.showwarning("请更换板卡", "上一台设备已完成发证，请拔下当前板卡并接入新板卡后再开始。", parent=self.root)
            return
        cfg = self._build_cfg(is_rma=is_rma, rma_reason=rma_reason)
        if cfg.enable_rdp1 and not self.self_test_mode:
            ok = messagebox.askyesno(
                "确认启用硬件读保护",
                "即将对本台设备启用 RDP Level 1（硬件禁止 SWD 读取）。\n仅限正式量产板卡使用，严禁用于研发调试板！\n是否继续？",
                parent=self.root,
            )
            if not ok:
                return

        self._reset_steps()
        self.btn_start.configure(state="disabled", bg=C_GRAY, text="⏳ 正在执行单台烧录与发证...")
        self.lbl_top_pill.configure(text="● 执行中 (单台锁定)", bg="#DBEAFE", fg=C_BLUE)
        self.lbl_banner.configure(text="正在处理当前板卡，期间请勿拔线或接入其他设备...", bg="#DBEAFE", fg=C_BLUE)
        self._log("=" * 52)
        self._log(f"开始{'返修重签' if is_rma else '单台生产'}流程 (STM32={cfg.stm_mode}, ESP32={cfg.esp_mode})")

        def worker():
            res = self.engine.run_single_unit(cfg, self._set_step, self._log)
            self.root.after(0, lambda: self._on_unit_done(res))

        threading.Thread(target=worker, daemon=True).start()

    def _on_unit_done(self, res: UnitResult):
        self._refresh_stats()
        if res.ok:
            self.lbl_top_pill.configure(text="● 完成 — 请拔板换下一台", bg="#FEF3C7", fg=C_AMBER)
            self.lbl_banner.configure(text=f"PASS · UID={res.uid} · 编号={res.license_id} · 请拔下本板换下一台",
                                      bg="#DCFCE7", fg=C_GREEN)
            self.btn_start.configure(state="disabled", bg=C_AMBER, text="🔒 等待拔下当前已发证板卡...")
            self.engine.start_unplug_watcher(lambda: self.root.after(0, self._on_board_unplugged))
        elif res.blocked:
            self.lbl_top_pill.configure(text="● 已拦截 (防重保护)", bg="#FEF3C7", fg=C_AMBER)
            self.lbl_banner.configure(text="已拦截：" + res.message, bg="#FEF3C7", fg=C_AMBER)
            if self.engine.waiting_unplug:
                self.btn_start.configure(state="disabled", bg=C_AMBER, text="🔒 等待拔下当前已发证板卡...")
            else:
                self.btn_start.configure(state="normal", bg=C_GREEN, text="▶  开始单台生产烧录（仅生成 1 份密钥）")
        else:
            self.lbl_top_pill.configure(text="● 失败 — 可重试", bg="#FEE2E2", fg=C_RED)
            self.lbl_banner.configure(text="FAIL：" + res.message, bg="#FEE2E2", fg=C_RED)
            self.btn_start.configure(state="normal", bg=C_GREEN, text="▶  开始单台生产烧录（仅生成 1 份密钥）")

    def _on_board_unplugged(self):
        self._log("检测到板卡已拔出，换机防重锁已自动解除，可接入下一台设备。")
        self.lbl_top_pill.configure(text="● 就绪 (待接入新板)", bg="#DCFCE7", fg=C_GREEN)
        self.lbl_banner.configure(text="换板完成：请接好下一台设备后点击“开始单台生产烧录”", bg="#E2E8F0", fg=C_TEXT)
        self.btn_start.configure(state="normal", bg=C_GREEN, text="▶  开始单台生产烧录（仅生成 1 份密钥）")

    def _open_rma_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("主管返修重签授权")
        win.geometry("420x250")
        win.resizable(False, False)
        win.transient(self.root)
        win.grab_set()
        frm = tk.Frame(win, padx=18, pady=14)
        frm.pack(fill="both", expand=True)
        tk.Label(frm, text="返修重签将记录永久审计日志 (RMA_REISSUE)", fg=C_AMBER, font=(FONT_UI, 9, "bold")).pack(anchor="w", pady=(0, 8))
        tk.Label(frm, text="产线主管口令：", font=(FONT_UI, 9)).pack(anchor="w")
        v_pin = tk.StringVar()
        tk.Entry(frm, textvariable=v_pin, show="*", font=(FONT_MONO, 10)).pack(fill="x", pady=(2, 8))
        tk.Label(frm, text="返修原因（必填）：", font=(FONT_UI, 9)).pack(anchor="w")
        v_reason = tk.StringVar()
        tk.Entry(frm, textvariable=v_reason, font=(FONT_UI, 9)).pack(fill="x", pady=(2, 12))

        def confirm():
            if not self.ledger.verify_supervisor_pin(v_pin.get()):
                messagebox.showerror("口令错误", "主管口令验证失败！", parent=win)
                return
            reason = v_reason.get().strip()
            if not reason:
                messagebox.showwarning("缺少原因", "请填写返修重签原因。", parent=win)
                return
            win.destroy()
            self._start_unit(is_rma=True, rma_reason=reason)

        bf = tk.Frame(frm)
        bf.pack(fill="x")
        tk.Button(bf, text="确认返修重签", command=confirm, bg=C_AMBER, fg="#FFF", font=(FONT_UI, 9, "bold"), padx=14, pady=5).pack(side="right", padx=4)
        tk.Button(bf, text="取消", command=win.destroy, padx=12, pady=5).pack(side="right")

    def _open_pin_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("修改主管口令")
        win.geometry("360x220")
        win.resizable(False, False)
        win.transient(self.root)
        win.grab_set()
        frm = tk.Frame(win, padx=18, pady=14)
        frm.pack(fill="both", expand=True)
        tk.Label(frm, text="原口令：").pack(anchor="w")
        v_old = tk.StringVar()
        tk.Entry(frm, textvariable=v_old, show="*").pack(fill="x", pady=(2, 8))
        tk.Label(frm, text="新口令（至少 4 位）：").pack(anchor="w")
        v_new = tk.StringVar()
        tk.Entry(frm, textvariable=v_new, show="*").pack(fill="x", pady=(2, 12))

        def save():
            try:
                if not self.ledger.change_supervisor_pin(v_old.get(), v_new.get()):
                    messagebox.showerror("失败", "原口令错误。", parent=win)
                    return
                messagebox.showinfo("成功", "主管口令已更新。", parent=win)
                win.destroy()
            except Exception as e:
                messagebox.showerror("失败", str(e), parent=win)

        tk.Button(frm, text="保存新口令", command=save, bg=C_BLUE, fg="#FFF", pady=5).pack(fill="x")

    def _open_ledger_dialog(self):
        win = tk.Toplevel(self.root)
        win.title("产线发证与烧录台账")
        win.geometry("920x480")
        win.transient(self.root)
        cols = ("seq", "time", "event", "uid", "lic_id", "stm", "esp", "i2c", "reason")
        tree = ttk.Treeview(win, columns=cols, show="headings", style="Fac.Treeview")
        for c, t, w in (
            ("seq", "#", 45), ("time", "时间", 145), ("event", "类型", 95),
            ("uid", "硬件 UID", 200), ("lic_id", "授权编号", 130),
            ("stm", "主控", 55), ("esp", "显示端", 55), ("i2c", "I2C配对", 65), ("reason", "备注", 120),
        ):
            tree.heading(c, text=t)
            tree.column(c, width=w, anchor="center" if w < 100 else "w")
        tree.pack(fill="both", expand=True, padx=10, pady=10)
        for e in self.ledger.entries:
            tree.insert("", "end", values=(
                e["seq"], e["timestamp"], e["event"], e["uid"], e["license_id"],
                e["stm_fw"], e["esp_fw"], "是" if e["i2c_provisioned"] else "否", e["rma_reason"],
            ))

        def do_export():
            p = filedialog.asksaveasfilename(
                parent=win, defaultextension=".csv",
                filetypes=[("CSV", "*.csv")], initialfile="factory_ledger.csv",
            )
            if p:
                self.ledger.export_csv(Path(p))
                messagebox.showinfo("导出成功", f"台账已导出至：\n{p}", parent=win)

        tk.Button(win, text="导出 CSV 表格", command=do_export, bg=C_BLUE, fg="#FFF",
                  font=(FONT_UI, 9, "bold"), padx=14, pady=6).pack(pady=(0, 10))

    def _open_output_dir(self):
        d = Path(self.var_out_dir.get().strip() or str(DEFAULT_OUTPUT_DIR))
        d.mkdir(parents=True, exist_ok=True)
        try:
            os.startfile(str(d))  # type: ignore[attr-defined]
        except Exception:
            pass

    def _on_close(self):
        if self.engine.running and not self.self_test_mode:
            messagebox.showwarning("请稍候", "当前正在烧录或发证，请完成后再关闭。", parent=self.root)
            return
        self.engine.stop_unplug_watcher()
        self.root.destroy()

    # ------------------------------------------------------------------
    # Automated Self-Tests (isolated temp dirs — never pollute prod ledger)
    # ------------------------------------------------------------------
    def _run_self_test_unit(self):
        try:
            with tempfile.TemporaryDirectory() as td:
                tdp = Path(td)
                led = FactoryLedger(tdp / "ledger.json", tdp / "cfg.json")
                eng = FactoryEngine(led)
                uid_a = bytes.fromhex("AABBCCDDEEFF001122334455")
                uid_a_hex = uid_a.hex().upper()
                lic, lid = _sign_single_license_in_ram(uid_a, perms=0x0F)
                ku.verify_license_bytes(lic, expected_uid_bytes=uid_a)
                assert eng._gate_check(uid_a, False), "First gate check failed"
                assert not eng._gate_check(uid_a, False), "Second gate check MUST block"
                led.append_record("ISSUE", uid_a_hex, lid, "0" * 64, 0x31, 0x15, "swd", "esptool", True, "TEST")
                assert led.is_uid_issued(uid_a_hex)
                assert led.verify_chain()
                assert not led.verify_supervisor_pin("WRONG")
                assert led.verify_supervisor_pin("KS9527")
                assert eng._gate_check(uid_a, True), "RMA override should pass"
                led.append_record("RMA_REISSUE", uid_a_hex, lid, "0" * 64, 0x31, 0x15, "swd", "esptool", True, "TEST", "rework")
                assert led.verify_chain()
                csv_p = tdp / "out.csv"
                led.export_csv(csv_p)
                assert csv_p.is_file() and csv_p.stat().st_size > 100
                eng.reset_unplug_latch()
                print(f"SELF_TEST_UNIT_OK lid={lid} rows={len(led.entries)}", flush=True)
            self.root.destroy()
        except Exception as e:
            print(f"SELF_TEST_UNIT_FAIL: {e}", flush=True)
            self.root.destroy()
            sys.exit(2)

    def _run_self_test_live(self):
        try:
            with tempfile.TemporaryDirectory() as td:
                tdp = Path(td)
                led = FactoryLedger(tdp / "ledger.json", tdp / "cfg.json")
                eng = FactoryEngine(led)
                cfg = FlashConfig(
                    stm_mode="skip", esp_mode="skip", provision_i2c=False,
                    out_lic_dir=str(tdp / "out"), station="SELFTEST",
                )
                r1 = eng.run_single_unit(cfg, lambda *_: None, lambda m: None)
                assert r1.ok and r1.uid and Path(r1.lic_path).is_file(), f"Run1 failed: {r1}"
                r2 = eng.run_single_unit(cfg, lambda *_: None, lambda m: None)
                assert r2.blocked and not r2.ok, f"Run2 MUST be blocked: {r2}"
                eng.reset_unplug_latch()
                print(f"SELF_TEST_LIVE_OK uid={r1.uid} lid={r1.license_id} esp_fw=0x{r1.esp_fw:02X} i2c_prov={r1.i2c_prov} dup_blocked=True", flush=True)
            self.root.destroy()
        except Exception as e:
            print(f"SELF_TEST_LIVE_FAIL: {e}", flush=True)
            self.root.destroy()
            sys.exit(3)


def main():
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    ap = argparse.ArgumentParser()
    ap.add_argument("--self-test-unit", action="store_true")
    ap.add_argument("--self-test-live", action="store_true")
    args = ap.parse_args()
    mode = "unit" if args.self_test_unit else ("live" if args.self_test_live else "")
    root = tk.Tk()
    KsFactoryApp(root, self_test_mode=mode)
    root.mainloop()


if __name__ == "__main__":
    main()

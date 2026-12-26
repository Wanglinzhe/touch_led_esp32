#!/usr/bin/env python3
"""
KS Factory Flasher — Core Single-Unit Production Engine.

Capabilities:
  - STM32G431 SWD flashing via OpenOCD (DAPLink / ST-Link) or STM32CubeProgrammer
    with optional post-verify WRP1A (pages 0..7) & RDP Level 1 (never RDP2).
  - ESP32-S3 blank-chip direct serial flashing via esptool (splits KSSG v2 trailer
    into the 0x21F000 trailing 4 KB sector so first boot passes signature check)
    OR STM32 USB->I2C bridge OTA OR Headless (STM32-only).
  - Strict single-unit key generation ("一次只能生成一份"):
      * Reads live STM32 96-bit factory hardware UID over ECDH-P256.
      * Exclusive lock (1 unit at a time).
      * Hash-chained ledger blocks duplicate issuance for any already-issued UID.
      * Native C latch + physical unplug watcher lock the button until board swap.
      * Optional supervisor RMA override records immutable RMA_REISSUE entry.
  - Signs exactly 1 KSL1 .kslic in RAM from encrypted vault (ks_factory_vault.ksv)
    and immediately wipes the key buffer in memory.
"""
import ctypes
import hashlib
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils

import ks_updater as ku
from ks_factory_ledger import DATA_DIR, FactoryLedger

LIC_MAGIC = 0x314C534B  # "KSL1" LE
LIC_VERSION = 1
LIC_LEN = 100
LIC_SIGNED_LEN = 36

KSSG_MAGIC = 0x4753534B
KSSG_TRAILER_V1 = 112
KSSG_TRAILER_V2 = 128

ISSUED_ARCHIVE_DIR = DATA_DIR / "issued"
DEFAULT_OUTPUT_DIR = DATA_DIR / "output_licenses"


class UnitBlockedError(RuntimeError):
    """Raised when single-unit or duplicate-UID guard intentionally blocks issuance."""


@dataclass
class FlashConfig:
    stm_mode: str = "swd_daplink"  # swd_daplink | swd_stlink | stm_cli | skip
    esp_mode: str = "esptool"      # esptool | bridge | headless | skip
    esp_port: str = ""
    stm_port: str = ""             # optional override; empty = auto-detect
    stm_bl_path: str = ""
    stm_app_path: str = ""
    esp_bl_path: str = ""
    esp_part_path: str = ""
    esp_otadata_path: str = ""
    esp_app_path: str = ""
    out_lic_dir: str = str(DEFAULT_OUTPUT_DIR)
    station: str = "LINE-01"
    provision_i2c: bool = True
    enable_wrp: bool = False
    enable_rdp1: bool = False
    is_rma: bool = False
    rma_reason: str = ""
    skip_reboot_verify: bool = False


@dataclass
class UnitResult:
    ok: bool = False
    blocked: bool = False
    uid: str = ""
    license_id: str = ""
    lic_path: str = ""
    stm_fw: int = 0
    esp_fw: int = 0
    i2c_prov: bool = False
    event: str = "ISSUE"
    message: str = ""
    steps: dict = field(default_factory=dict)


def _get_factory_dll():
    return getattr(sys, "_ks_factory_dll", None)


def _app_base_dir() -> Path:
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def discover_tools() -> dict:
    """Locate available OpenOCD, STM32_Programmer_CLI, and esptool executables."""
    found = {"openocd": "", "openocd_scripts": "", "stm_cli": "", "esptool": ""}

    # OpenOCD (PATH or ESP-IDF bundled)
    p = shutil.which("openocd")
    if not p:
        root = Path(r"D:\Espressif\tools\openocd-esp32")
        if root.is_dir():
            cands = sorted(root.rglob("openocd.exe"), reverse=True)
            if cands:
                p = str(cands[0])
    if p:
        found["openocd"] = p
        # Locate scripts dir relative to openocd.exe
        exe_p = Path(p)
        for rel in (
            exe_p.parent.parent / "share" / "openocd" / "scripts",
            exe_p.parent / "scripts",
        ):
            if (rel / "target" / "stm32g4x.cfg").is_file():
                found["openocd_scripts"] = str(rel)
                break

    # STM32_Programmer_CLI
    p = shutil.which("STM32_Programmer_CLI")
    if not p:
        cand = Path(r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe")
        if cand.is_file():
            p = str(cand)
    if p:
        found["stm_cli"] = p

    # esptool
    p = shutil.which("esptool") or shutil.which("esptool.exe")
    if not p:
        cand = Path(r"D:\Espressif\python_env\idf5.5_py3.11_env\Scripts\esptool.exe")
        if cand.is_file():
            p = str(cand)
    if p:
        found["esptool"] = p

    return found


def _verify_kssg_bytes(data: bytes, expected_target: int) -> dict:
    """Verify KSSG v1 or v2 signed image against embedded public key."""
    ver = ku._verify_kssg_optional(data, expected_target)
    if ver not in (1, 2):
        raise ValueError("固件缺少有效的数字签名尾标")
    tlen = KSSG_TRAILER_V2 if ver == 2 else KSSG_TRAILER_V1
    tr = data[-tlen:]
    _magic, _v, tgt, fw_ver, plen = struct.unpack_from("<IHHII", tr, 0)
    return {"ver": ver, "target": tgt, "fw_ver": fw_ver, "payload_len": plen, "trailer_len": tlen}


def _sign_single_license_in_ram(uid12: bytes, perms: int = 0x0F) -> tuple:
    """Decrypt signing key strictly in RAM, sign exactly 1 KSL1 .kslic, wipe buffer."""
    if len(uid12) != 12 or not any(uid12):
        raise ValueError("无效的硬件 UID")

    dll = _get_factory_dll()
    key_buf = None
    try:
        if dll is not None:
            vault_path = _app_base_dir() / "ks_factory_vault.ksv"
            if not vault_path.is_file():
                raise RuntimeError("缺少产线签名保险箱文件")
            enc = vault_path.read_bytes()
            out_buf = ctypes.create_string_buffer(len(enc))
            out_len = ctypes.c_size_t(0)
            if dll.ks_factory_decrypt_vault(enc, len(enc), out_buf, len(enc), ctypes.byref(out_len)) != 1:
                raise RuntimeError("签名保险箱校验失败，程序可能已被篡改")
            key_buf = bytearray(out_buf.raw[:out_len.value])
            ctypes.memset(out_buf, 0, len(enc))
            priv_key = serialization.load_pem_private_key(bytes(key_buf), password=None)
        else:
            # Unfrozen local development fallback
            import ks_sec_tool as kt
            priv_key = kt._load_priv_key()

        issued_at = int(time.time())
        lic_id = os.urandom(8)
        hdr = (
            struct.pack("<IHH", LIC_MAGIC, LIC_VERSION, 0)
            + uid12
            + struct.pack("<II", perms & 0xFFFFFFFF, issued_at & 0xFFFFFFFF)
            + lic_id
        )
        der_sig = priv_key.sign(hdr, ec.ECDSA(hashes.SHA256()))
        r, s = utils.decode_dss_signature(der_sig)
        lic = hdr + r.to_bytes(32, "big") + s.to_bytes(32, "big")
        assert len(lic) == LIC_LEN
        # Self-verify against embedded public key before returning
        ku.verify_license_bytes(lic, expected_uid_bytes=uid12)
        return lic, lic_id.hex().upper()
    finally:
        if key_buf is not None:
            for i in range(len(key_buf)):
                key_buf[i] = 0


def _build_combined_stm32(bl_bytes: bytes, app_signed: bytes, fw_ver: int) -> bytes:
    if len(bl_bytes) == 0 or len(bl_bytes) > ku.KS_BL_SIZE:
        raise ValueError(f"Bootloader 体积异常: {len(bl_bytes)} B (上限 {ku.KS_BL_SIZE} B)")
    if len(app_signed) == 0 or len(app_signed) > ku.KS_APP_MAX_SIZE:
        raise ValueError(f"STM32 主程序体积异常: {len(app_signed)} B (上限 {ku.KS_APP_MAX_SIZE} B)")
    app_crc = ku.crc32_ieee(app_signed)
    meta_hdr = struct.pack("<IIIIIII", ku.KS_META_MAGIC, len(app_signed), app_crc, fw_ver, 0, 0xFFFFFFFF, 0xFFFFFFFF)
    meta = meta_hdr + struct.pack("<I", ku.crc32_ieee(meta_hdr))
    full = bytearray([0xFF] * ku.KS_FULL_SIZE)
    full[0:len(bl_bytes)] = bl_bytes
    full[ku.KS_BL_SIZE:ku.KS_BL_SIZE + len(app_signed)] = app_signed
    # Page 62 (0x1F000..0x1F7FF) remains 0xFF until I2C key provisioning!
    full[ku.KS_META_OFFSET:ku.KS_META_OFFSET + len(meta)] = meta
    return bytes(full)


class FactoryEngine:
    def __init__(self, ledger: FactoryLedger):
        self.ledger = ledger
        self.run_lock = threading.Lock()
        self.running = False
        self.waiting_unplug = False
        self.latched_uid = ""
        self.tools = discover_tools()
        self._stop_watch = threading.Event()
        self._watch_thread = None

    def _gate_check(self, uid12: bytes, is_rma: bool) -> bool:
        dll = _get_factory_dll()
        if dll is not None:
            return dll.ks_factory_gate_check_and_latch(uid12, 1 if is_rma else 0) == 1
        if self.waiting_unplug and not is_rma:
            return False
        self.waiting_unplug = True
        self.latched_uid = uid12.hex().upper()
        return True

    def reset_unplug_latch(self):
        dll = _get_factory_dll()
        if dll is not None:
            dll.ks_factory_gate_reset_on_unplug()
        self.waiting_unplug = False
        self.latched_uid = ""

    def start_unplug_watcher(self, on_unlocked_cb: Callable[[], None]):
        self.stop_unplug_watcher()
        self._stop_watch.clear()

        def _watch():
            watched_uid = self.latched_uid
            absent_streak = 0
            while not self._stop_watch.is_set() and self.waiting_unplug:
                time.sleep(0.4)
                present_same = False
                tier1, _ = ku.find_candidate_com_ports()
                for cand in tier1:
                    try:
                        with ku.WinSerial(cand) as ser:
                            s = ku.KsSecureSession(ser)
                            hi = s.handshake(timeout_s=0.45)
                            if hi.get("uid", "").upper() == watched_uid:
                                present_same = True
                                break
                    except Exception:
                        pass
                if not present_same:
                    absent_streak += 1
                    if absent_streak >= 2:
                        self.reset_unplug_latch()
                        try:
                            on_unlocked_cb()
                        except Exception:
                            pass
                        return
                else:
                    absent_streak = 0

        self._watch_thread = threading.Thread(target=_watch, daemon=True)
        self._watch_thread.start()

    def stop_unplug_watcher(self):
        self._stop_watch.set()

    def _run_proc(self, cmd: list, log: Callable[[str], None], timeout_s: int = 120):
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, encoding="utf-8", errors="replace", creationflags=flags,
        )
        t0 = time.time()
        assert proc.stdout is not None
        for line in proc.stdout:
            s = line.rstrip()
            if s:
                log("  " + s)
            if time.time() - t0 > timeout_s:
                proc.kill()
                raise TimeoutError("外部烧录工具执行超时")
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f"烧录工具退出异常 (code={rc})")

    def _flash_stm32_swd(self, cfg: FlashConfig, combined_bin: bytes, log: Callable[[str], None]):
        with tempfile.TemporaryDirectory() as td:
            img_path = Path(td) / "stm32_full_128k.bin"
            img_path.write_bytes(combined_bin)
            img_posix = img_path.as_posix()

            if cfg.stm_mode in ("swd_daplink", "swd_stlink"):
                ocd = self.tools.get("openocd", "")
                scripts = self.tools.get("openocd_scripts", "")
                if not ocd or not scripts:
                    raise RuntimeError("未检测到 OpenOCD 或 STM32G4 脚本库")
                iface = "interface/cmsis-dap.cfg" if cfg.stm_mode == "swd_daplink" else "interface/stlink.cfg"
                log(f"调用 OpenOCD ({iface}) 烧录 128 KB 完整镜像...")
                cmd = [
                    ocd, "-s", scripts,
                    "-f", iface,
                    "-f", "target/stm32g4x.cfg",
                    "-c", f"program {img_posix} 0x08000000 verify reset exit",
                ]
                self._run_proc(cmd, log, timeout_s=90)
                if cfg.enable_wrp or cfg.enable_rdp1:
                    self._apply_stm32_ob(cfg, log)
            elif cfg.stm_mode == "stm_cli":
                cli = self.tools.get("stm_cli", "")
                if not cli:
                    raise RuntimeError("未检测到 STM32_Programmer_CLI")
                log("调用 STM32_Programmer_CLI 烧录 128 KB 完整镜像...")
                cmd = [cli, "-c", "port=SWD", "mode=UR", "-w", str(img_path), "0x08000000", "-v", "-rst"]
                self._run_proc(cmd, log, timeout_s=90)
                if cfg.enable_wrp or cfg.enable_rdp1:
                    self._apply_stm32_ob(cfg, log)
            else:
                raise ValueError(f"不支持的 STM32 烧录模式: {cfg.stm_mode}")

    def _apply_stm32_ob(self, cfg: FlashConfig, log: Callable[[str], None]):
        cli = self.tools.get("stm_cli", "")
        if not cli:
            raise RuntimeError("启用 WRP1A/RDP1 硬件锁需要安装 STM32CubeProgrammer")
        if cfg.enable_wrp:
            log("写入选项字节 WRP1A (保护 Bootloader 页 0..7)...")
            self._run_proc([cli, "-c", "port=SWD", "mode=UR", "-ob", "WRP1A_STRT=0x00", "WRP1A_END=0x07"], log)
        if cfg.enable_rdp1:
            log("写入选项字节 RDP Level 1 (0xBB，严禁 Level 2)...")
            self._run_proc([cli, "-c", "port=SWD", "mode=UR", "-ob", "RDP=0xBB"], log)

    def _flash_esp32_direct(self, cfg: FlashConfig, esp_signed: bytes, meta: dict, log: Callable[[str], None]):
        esptool = self.tools.get("esptool", "")
        if not esptool:
            raise RuntimeError("未检测到 esptool，请确认已安装 ESP-IDF 或 esptool")
        if not cfg.esp_port:
            raise RuntimeError("串口直烧模式必须选择 ESP32 串口号")
        for p_lbl, p_val in (
            ("Bootloader", cfg.esp_bl_path),
            ("分区表", cfg.esp_part_path),
            ("OTA Data", cfg.esp_otadata_path),
        ):
            if not p_val or not Path(p_val).is_file():
                raise RuntimeError(f"缺少 ESP32 {p_lbl} 文件")

        tlen = meta["trailer_len"]
        payload = esp_signed[:-tlen]
        trailer = esp_signed[-tlen:]
        trailer_4k = trailer + (b"\xFF" * (4096 - tlen))

        with tempfile.TemporaryDirectory() as td:
            pl_path = Path(td) / "esp_app_payload.bin"
            tr_path = Path(td) / "esp_trailer_4k.bin"
            pl_path.write_bytes(payload)
            tr_path.write_bytes(trailer_4k)

            # ota_0 = 0x20000 (size 0x200000), trailing 4 KB sector = 0x21F000
            cmd = [
                esptool, "--chip", "esp32s3", "-p", cfg.esp_port, "-b", "460800",
                "--before", "default_reset", "--after", "hard_reset",
                "write_flash", "--flash_mode", "dio", "--flash_size", "8MB", "--flash_freq", "80m",
                "0x0", cfg.esp_bl_path,
                "0x8000", cfg.esp_part_path,
                "0xf000", cfg.esp_otadata_path,
                "0x20000", str(pl_path),
                "0x21F000", str(tr_path),
            ]
            log(f"调用 esptool 烧录 ESP32-S3 空片 ({cfg.esp_port})，含末扇区签名尾标...")
            self._run_proc(cmd, log, timeout_s=150)

    def _find_stm32_port(self, preferred: str, timeout_s: float = 12.0) -> tuple:
        deadline = time.time() + timeout_s
        last_err = ""
        while time.time() < deadline:
            t1, t2 = ku.find_candidate_com_ports()
            ordered = []
            if preferred:
                ordered.append(preferred)
            for p in t1 + t2:
                if p not in ordered:
                    ordered.append(p)
            for cand in ordered:
                try:
                    with ku.WinSerial(cand) as ser:
                        s = ku.KsSecureSession(ser)
                        hi = s.handshake(timeout_s=0.6)
                        if hi["mode"] == 1:
                            return cand, hi
                except Exception as e:
                    last_err = str(e)
            time.sleep(0.3)
        raise TimeoutError(f"未检测到已运行固件的调试盒 USB 端口 ({last_err})")

    def run_single_unit(self,
                        cfg: FlashConfig,
                        on_step: Callable[[str, str, str], None],
                        log: Callable[[str], None]) -> UnitResult:
        """Execute strictly ONE unit production flow under exclusive lock."""
        res = UnitResult(event="RMA_REISSUE" if cfg.is_rma else "ISSUE")
        if not self.run_lock.acquire(blocking=False):
            res.blocked = True
            res.message = "当前已有单台烧录任务在执行，禁止并发操作"
            return res

        self.running = True
        try:
            if self.waiting_unplug and not cfg.is_rma:
                res.blocked = True
                res.message = f"请先拔下上一台已发证设备 ({self.latched_uid}) 并接入新板卡"
                log("BLOCKED: " + res.message)
                return res

            if not self.ledger.verify_chain():
                raise RuntimeError(f"产线台账完整性校验异常：{self.ledger.chain_error}")

            # 1. Pre-check & verify signed firmwares
            on_step("verify", "running", "校验固件签名...")
            stm_fw = 0
            esp_fw = 0
            stm_combined = b""
            esp_signed = b""
            esp_meta = None

            if cfg.stm_mode != "skip":
                bl_bytes = Path(cfg.stm_bl_path).read_bytes()
                app_signed = Path(cfg.stm_app_path).read_bytes()
                sm = _verify_kssg_bytes(app_signed, 1)
                stm_fw = sm["fw_ver"]
                stm_combined = _build_combined_stm32(bl_bytes, app_signed, stm_fw)
                log(f"主控固件校验通过: KSSG v{sm['ver']}, fw=0x{stm_fw:02X}, BL={len(bl_bytes)} B, APP={len(app_signed)} B")

            if cfg.esp_mode in ("esptool", "bridge"):
                esp_signed = Path(cfg.esp_app_path).read_bytes()
                esp_meta = _verify_kssg_bytes(esp_signed, 2)
                esp_fw = esp_meta["fw_ver"]
                log(f"显示端固件校验通过: KSSG v{esp_meta['ver']}, fw=0x{esp_fw:02X}, {len(esp_signed)} B")

            on_step("verify", "done", "通过")

            # 2. Flash STM32 (SWD)
            if cfg.stm_mode == "skip":
                on_step("stm32", "skip", "跳过")
            else:
                on_step("stm32", "running", "正在烧录主控...")
                # Hardware lock runs at the very end AFTER provisioning & verify!
                no_lock_cfg = FlashConfig(**{**cfg.__dict__, "enable_wrp": False, "enable_rdp1": False})
                self._flash_stm32_swd(no_lock_cfg, stm_combined, log)
                log("主控芯片烧录并校验成功")
                on_step("stm32", "done", "通过")

            # 3. Flash ESP32 direct (if blank-chip mode)
            if cfg.esp_mode == "esptool":
                on_step("esp32", "running", "串口直烧中...")
                self._flash_esp32_direct(cfg, esp_signed, esp_meta, log)
                log("显示端空片直烧成功")
                on_step("esp32", "done", "通过")
            elif cfg.esp_mode == "headless":
                on_step("esp32", "skip", "无屏版")
            elif cfg.esp_mode == "skip":
                on_step("esp32", "skip", "跳过")
            else:
                on_step("esp32", "wait", "等待桥接")

            # 4. Detect live STM32 over ECDH-P256, enforce single-unit anti-duplicate gate & issue 1 .kslic
            on_step("license", "running", "读取硬件ID并签发...")
            stm_port, hi = self._find_stm32_port(cfg.stm_port, timeout_s=15.0)
            uid_hex = hi["uid"].upper()
            uid12 = bytes.fromhex(uid_hex)
            stm_fw = hi["stm_fw"]
            res.uid = uid_hex
            log(f"检测到物理设备: port={stm_port}, UID={uid_hex}, fw=0x{stm_fw:02X}")

            prev = self.ledger.find_latest_for_uid(uid_hex)
            if prev is not None and not cfg.is_rma:
                res.blocked = True
                res.message = f"该设备 ({uid_hex}) 已于 {prev['timestamp']} 签发过密钥（编号 {prev['license_id']}），禁止重复生成！如需返修请使用“返修重签”。"
                on_step("license", "blocked", "已签发拦截")
                log("BLOCKED: " + res.message)
                return res

            if not self._gate_check(uid12, cfg.is_rma):
                res.blocked = True
                res.message = "单台防重锁生效中，请先拔下当前设备再操作下一台"
                on_step("license", "blocked", "换机锁拦截")
                log("BLOCKED: " + res.message)
                return res

            lic_bytes, lic_id = _sign_single_license_in_ram(uid12, perms=0x0F)
            lic_sha = hashlib.sha256(lic_bytes).hexdigest()

            out_dir = Path(cfg.out_lic_dir)
            out_dir.mkdir(parents=True, exist_ok=True)
            out_path = out_dir / f"{uid_hex}.kslic"
            out_path.write_bytes(lic_bytes)
            ISSUED_ARCHIVE_DIR.mkdir(parents=True, exist_ok=True)
            (ISSUED_ARCHIVE_DIR / f"{uid_hex}_{lic_id}.kslic").write_bytes(lic_bytes)

            # Verify live hardware accepts this newly issued license
            with ku.WinSerial(stm_port) as ser:
                s = ku.KsSecureSession(ser)
                s.handshake(timeout_s=2.0)
                perms = s.unlock(lic_bytes, timeout_s=2.0)
                info = s.ping(timeout_s=1.5)
                log(f"单机授权签发并实机解锁成功: id={lic_id}, perms=0x{perms:02X}, esp_online={info['esp_online']}")

            res.license_id = lic_id
            res.lic_path = str(out_path)
            on_step("license", "done", f"已签发 ({lic_id[:6]})")

            # 4b. If ESP32 bridge OTA mode, flash after unlocking STM32
            if cfg.esp_mode == "bridge":
                on_step("esp32", "running", "经主控桥接升级...")
                log("开始通过主控桥接更新显示端固件...")
                ku.do_flash_esp32(stm_port, esp_signed, lic_path=str(out_path))
                on_step("esp32", "done", "通过")

            # 5. Provision unique random per-device I2C key
            i2c_ok = False
            if cfg.provision_i2c:
                on_step("pair", "running", "生成并写入独立配对密钥...")
                with ku.WinSerial(stm_port) as ser:
                    s = ku.KsSecureSession(ser)
                    s.handshake(timeout_s=2.0)
                    s.unlock(lic_bytes, timeout_s=2.0)
                    k_i2c = bytearray(os.urandom(32))
                    try:
                        s.provision_i2c(bytes(k_i2c), timeout_s=6.0)
                    finally:
                        for i in range(len(k_i2c)):
                            k_i2c[i] = 0
                    if not cfg.skip_reboot_verify:
                        log("正在重启主控以核验独立配对密钥...")
                        s.xfer_enc(ku.KS_CMD_STM_REBOOT, b"", timeout_s=1.5)
                if not cfg.skip_reboot_verify:
                    time.sleep(1.5)
                    after = ku.wait_for_port_mode(
                        stm_port, want_mode=1, timeout_s=15.0,
                        need_esp_online=(cfg.esp_mode != "headless"),
                        lic_path=str(out_path),
                    )
                    i2c_ok = bool(after.get("i2c_prov", 0))
                    es = after.get("esp_status") or {}
                    if es.get("esp_fw"):
                        esp_fw = int(es["esp_fw"])
                    if not i2c_ok:
                        raise RuntimeError("重启后独立配对密钥状态核验失败")
                else:
                    i2c_ok = True
                log(f"一机一密 I2C 配对成功 (I2C_PROV=1, ESP_FW=0x{esp_fw:02X})")
                on_step("pair", "done", "已配对")
            else:
                # Just read current provisioning / ESP status
                with ku.WinSerial(stm_port) as ser:
                    s = ku.KsSecureSession(ser)
                    s.handshake(timeout_s=2.0)
                    s.unlock(lic_bytes, timeout_s=2.0)
                    info = s.ping(timeout_s=1.5)
                    i2c_ok = bool(info.get("i2c_prov", 0))
                    if info.get("esp_online") == 1:
                        es = s.esp_status(timeout_s=1.5)
                        esp_fw = int(es.get("esp_fw", 0))
                on_step("pair", "skip", "保留现状")

            # 6. Optional hardware lock (ONLY at the very end after everything passed!)
            if cfg.enable_wrp or cfg.enable_rdp1:
                on_step("lock", "running", "写入硬件保护...")
                self._apply_stm32_ob(cfg, log)
                on_step("lock", "done", "已锁定")
            else:
                on_step("lock", "skip", "未启用")

            # Append tamper-evident ledger record
            entry = self.ledger.append_record(
                event=res.event,
                uid_hex=uid_hex,
                license_id=lic_id,
                lic_sha256=lic_sha,
                stm_fw=stm_fw,
                esp_fw=esp_fw,
                stm_mode=cfg.stm_mode,
                esp_mode=cfg.esp_mode,
                i2c_provisioned=i2c_ok,
                station=cfg.station,
                rma_reason=cfg.rma_reason if cfg.is_rma else "",
            )
            res.ok = True
            res.stm_fw = stm_fw
            res.esp_fw = esp_fw
            res.i2c_prov = i2c_ok
            res.message = f"单台完成（台账 #{entry['seq']}）· 请拔下当前设备换下一台"
            log(f"PASS: UID={uid_hex} 授权编号={lic_id} 台账#{entry['seq']} 文件={out_path}")
            return res
        except Exception as e:
            # If failure happened before license was written, release latch so retry is allowed
            if not res.lic_path:
                self.reset_unplug_latch()
            res.ok = False
            res.message = str(e)
            log(f"FAIL: {e}")
            return res
        finally:
            self.running = False
            self.run_lock.release()

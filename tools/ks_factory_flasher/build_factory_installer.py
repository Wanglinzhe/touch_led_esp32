#!/usr/bin/env python3
"""
Builds a hardened, signed standalone Windows production flasher installer:
  dist/凯上调试盒产线烧录工具_Setup.exe

8-step pipeline:
  1. Generate distinct factory badge icon (ks_factory.ico & ks_factory_topbar.png).
  2. Generate random XOR-masked key shares (ks_factory_key.h) & compile native ks_factory_signer.dll.
  3. Encrypt signing key into ks_factory_vault.ksv (ChaCha20-Poly1305; zero raw PEM in dist!).
  4. Compile & encrypt Python modules into ks_factory_app.ksc (zero .py/.pyc in dist!).
  5. Freeze minimal ks_factory_launcher.py via PyInstaller.
  6. Bundle golden universal-signed firmwares, hash all files into ks_factory_integrity.json & sign .sig.
  7. Pack dist/KS_Factory_Flasher/ into build/factory_payload.zip & sign .sig.
  8. Compile installer_factory.cs + ks_sign_pubkey_cs.cs -> dist/凯上调试盒产线烧录工具_Setup.exe.
"""
import hashlib
import json
import marshal
import os
import secrets
import shutil
import struct
import subprocess
import sys
import zipfile
from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
TOOLS_DIR = HERE.parent
REPO_ROOT = TOOLS_DIR.parent
STUDIO_DIR = TOOLS_DIR / "ks_studio"
ATS_ROOT = Path(r"d:\QLDownload\showlcd\touch_led_esp32_ats")

DIST_DIR = HERE / "dist"
BUILD_DIR = HERE / "build"
ICO_PATH = HERE / "ks_factory.ico"
TOPBAR_PNG = HERE / "ks_factory_topbar.png"
KEY_H = HERE / "ks_factory_key.h"
SIGNER_DLL = BUILD_DIR / "ks_factory_signer.dll"
KSC_PATH = BUILD_DIR / "ks_factory_app.ksc"
VAULT_PATH = BUILD_DIR / "ks_factory_vault.ksv"
PAYLOAD_ZIP = BUILD_DIR / "factory_payload.zip"
PAYLOAD_SIG = BUILD_DIR / "factory_payload.zip.sig"
SETUP_EXE = DIST_DIR / "凯上调试盒产线烧录工具_Setup.exe"

GCC_EXE = Path(r"C:\msys64\ucrt64\bin\gcc.exe")
CSC_EXE = Path(r"C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe")
SEC_TOOL = TOOLS_DIR / "ks_sec_tool.py"

APP_MODULES = [
    ("ks_sign_pubkey", TOOLS_DIR / "ks_sign_pubkey.py"),
    ("ks_updater", TOOLS_DIR / "ks_updater.py"),
    ("ks_factory_ledger", HERE / "ks_factory_ledger.py"),
    ("ks_factory_core", HERE / "ks_factory_core.py"),
    ("ks_factory_app", HERE / "ks_factory_app.py"),
]


def _fmt_bytes(data: bytes) -> str:
    return ", ".join(f"0x{b:02X}U" for b in data)


def generate_icon():
    logo = Image.open(STUDIO_DIR / "ks_company_logo.png").convert("RGBA")
    size = 256
    tile = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(tile)
    # Navy-bordered industrial badge distinct from customer app icon
    d.rounded_rectangle([6, 6, size - 6, size - 6], radius=44, fill=(255, 255, 255, 255), outline=(15, 43, 78, 255), width=10)
    max_w, max_h = int(size * 0.72), int(size * 0.64)
    scale = min(max_w / logo.width, max_h / logo.height)
    lw, lh = max(1, round(logo.width * scale)), max(1, round(logo.height * scale))
    tile.alpha_composite(logo.resize((lw, lh), Image.Resampling.LANCZOS), ((size - lw) // 2, int(size * 0.14)))
    # Distinct bottom amber-navy factory stripe
    d.rounded_rectangle([38, 184, 218, 224], radius=12, fill=(15, 43, 78, 255))
    d.rounded_rectangle([54, 198, 202, 210], radius=6, fill=(245, 158, 11, 255))
    tile.save(ICO_PATH, format="ICO", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])

    th = 32
    tw = max(1, round(logo.width * th / logo.height))
    logo.resize((tw, th), Image.Resampling.LANCZOS).save(TOPBAR_PNG)
    print(f"[1/8] Generated factory icon: {ICO_PATH}")


def build_signer_dll() -> tuple:
    if not GCC_EXE.exists():
        raise FileNotFoundError(f"gcc.exe not found: {GCC_EXE}")
    BUILD_DIR.mkdir(parents=True, exist_ok=True)

    ksc_key = secrets.token_bytes(32)
    ks0 = secrets.token_bytes(32)
    ks1 = bytes(a ^ b for a, b in zip(ksc_key, ks0))
    kseed = secrets.randbelow(254) + 1
    km0 = bytes(ks0[i] ^ ((kseed + i * 19) & 0xFF) for i in range(32))
    km1 = bytes(ks1[i] ^ ((kseed ^ (i * 29)) & 0xFF) for i in range(32))

    vlt_key = secrets.token_bytes(32)
    vs0 = secrets.token_bytes(32)
    vs1 = bytes(a ^ b for a, b in zip(vlt_key, vs0))
    vseed = secrets.randbelow(254) + 1
    vm0 = bytes(vs0[i] ^ ((vseed + i * 13) & 0xFF) for i in range(32))
    vm1 = bytes(vs1[i] ^ ((vseed ^ (i * 37)) & 0xFF) for i in range(32))

    hdr = f"""#ifndef KS_FACTORY_KEY_H
#define KS_FACTORY_KEY_H
#include <stdint.h>
#define KS_FACTORY_KSC_SEED 0x{kseed:02X}U
#define KS_FACTORY_VLT_SEED 0x{vseed:02X}U
static const uint8_t k_ks_fac_ksc_share0[32] = {{ {_fmt_bytes(km0)} }};
static const uint8_t k_ks_fac_ksc_share1[32] = {{ {_fmt_bytes(km1)} }};
static const uint8_t k_ks_fac_vlt_share0[32] = {{ {_fmt_bytes(vm0)} }};
static const uint8_t k_ks_fac_vlt_share1[32] = {{ {_fmt_bytes(vm1)} }};
#endif
"""
    KEY_H.write_text(hdr, encoding="utf-8")

    cmd = [
        str(GCC_EXE), "-O2", "-s", "-shared", "-static-libgcc",
        "-Wall", "-Wextra",
        "-I", str(HERE),
        "-I", str(STUDIO_DIR),
        "-I", str(REPO_ROOT / "main"),
        "-o", str(SIGNER_DLL),
        str(HERE / "ks_factory_signer.c"),
        str(STUDIO_DIR / "ks_fw_verify.c"),
        str(REPO_ROOT / "main" / "lower_link_crypto.c"),
    ]
    print("[2/8] Compiling native ks_factory_signer.dll...")
    subprocess.run(cmd, check=True)
    print(f"      ks_factory_signer.dll = {SIGNER_DLL.stat().st_size} B")
    return ksc_key, vlt_key


def build_vault(vlt_key: bytes):
    sys.path.insert(0, str(TOOLS_DIR))
    import ks_sec_tool as kt
    import ks_updater as ku

    raw_pem = kt.PRIV_KEY_PATH.read_bytes()
    nonce = os.urandom(12)
    hdr = b"KSV1" + struct.pack("<HH", 1, 0) + nonce + struct.pack("<I", len(raw_pem))
    cipher, tag = ku.chacha20_poly1305_encrypt(vlt_key, nonce, hdr, raw_pem)
    VAULT_PATH.write_bytes(hdr + cipher + tag)
    print(f"[3/8] Built encrypted signing vault ({VAULT_PATH.stat().st_size} B)")


def build_ksc(ksc_key: bytes):
    sys.path.insert(0, str(TOOLS_DIR))
    import ks_updater as ku

    body = bytearray()
    for mod_name, path in APP_MODULES:
        src = path.read_text(encoding="utf-8")
        code = compile(src, f"<{mod_name}>", "exec", optimize=2)
        cb = marshal.dumps(code)
        nb = mod_name.encode("utf-8")
        body += struct.pack("<H", len(nb)) + nb + struct.pack("<I", len(cb)) + cb
    nonce = os.urandom(12)
    hdr = b"KSC1" + struct.pack("<HH", 1, len(APP_MODULES)) + nonce + struct.pack("<I", len(body))
    cipher, tag = ku.chacha20_poly1305_encrypt(ksc_key, nonce, hdr, bytes(body))
    KSC_PATH.write_bytes(hdr + cipher + tag)
    print(f"[4/8] Built encrypted ks_factory_app.ksc ({KSC_PATH.stat().st_size} B, {len(APP_MODULES)} modules)")


def run_pyinstaller():
    hidden = [
        "tkinter", "tkinter.ttk", "tkinter.messagebox", "tkinter.filedialog", "tkinter.scrolledtext",
        "cryptography", "cryptography.hazmat.primitives.hashes",
        "cryptography.hazmat.primitives.serialization",
        "cryptography.hazmat.primitives.asymmetric.ec",
        "cryptography.hazmat.primitives.asymmetric.utils",
        "csv", "hmac", "tempfile", "subprocess", "shutil", "dataclasses", "typing",
        "urllib", "urllib.request", "urllib.parse", "urllib.error",
        "winreg", "zipfile", "zlib", "hashlib", "json", "struct",
        "ctypes", "ctypes.wintypes", "collections", "contextlib",
        "argparse", "math", "re", "io", "threading", "time", "os", "sys",
        "pathlib", "marshal", "importlib.abc", "importlib.machinery", "types",
    ]
    cmd = [
        sys.executable, "-m", "PyInstaller",
        "--onedir", "--noconsole", "--clean", "--noconfirm",
        "--name", "KS_Factory_Flasher",
        "--icon", str(ICO_PATH),
        "--add-data", f"{ICO_PATH};.",
        "--add-data", f"{TOPBAR_PNG};.",
        "--distpath", str(DIST_DIR),
        "--workpath", str(BUILD_DIR / "pyi"),
        "--specpath", str(BUILD_DIR),
    ]
    for h in hidden:
        cmd.extend(["--hidden-import", h])
    cmd.append(str(HERE / "ks_factory_launcher.py"))
    print("[5/8] Running PyInstaller (factory launcher only)...")
    subprocess.run(cmd, check=True)


def stage_assets_and_sign():
    app_dir = DIST_DIR / "KS_Factory_Flasher"
    shutil.copy2(SIGNER_DLL, app_dir / "ks_factory_signer.dll")
    shutil.copy2(KSC_PATH, app_dir / "ks_factory_app.ksc")
    shutil.copy2(VAULT_PATH, app_dir / "ks_factory_vault.ksv")
    shutil.copy2(ICO_PATH, app_dir / "ks_factory.ico")

    # Stage golden universal-signed firmwares for blank-chip production
    fw_out = app_dir / "firmware"
    fw_out.mkdir(parents=True, exist_ok=True)
    stm_bl = REPO_ROOT / "lower_board" / "stm32g431" / "bootloader" / "Objects" / "stm32_usb_bootloader.bin"
    stm_app = REPO_ROOT / "lower_board" / "stm32g431" / "mdk" / "Objects" / "grating_lower_g431_signed.bin"
    if stm_bl.is_file():
        shutil.copy2(stm_bl, fw_out / "stm32_usb_bootloader.bin")
    if stm_app.is_file():
        shutil.copy2(stm_app, fw_out / "grating_lower_g431_signed.bin")

    esp_bl = ATS_ROOT / "build" / "bootloader" / "bootloader.bin"
    esp_pt = ATS_ROOT / "build" / "partition_table" / "partition-table.bin"
    esp_od = ATS_ROOT / "build" / "ota_data_initial.bin"
    esp_raw = ATS_ROOT / "build" / "grating_ats_console.bin"
    if esp_bl.is_file():
        shutil.copy2(esp_bl, fw_out / "esp32_bootloader.bin")
    if esp_pt.is_file():
        shutil.copy2(esp_pt, fw_out / "esp32_partition_table.bin")
    if esp_od.is_file():
        shutil.copy2(esp_od, fw_out / "esp32_ota_data_initial.bin")
    if esp_raw.is_file():
        # Sign a UNIVERSAL KSSG v2 copy so any fresh production board boots cleanly
        subprocess.run([
            sys.executable, str(SEC_TOOL), "sign-esp32",
            "--in", str(esp_raw),
            "--out", str(fw_out / "grating_ats_console_signed.bin"),
            "--fw-ver", "0x15",
        ], check=True)

    # Sanity check: zero leaked .py/.pyc/.pem
    for bad in ("ks_factory_app", "ks_factory_core", "ks_factory_ledger", "ks_updater", "ks_sign_pubkey"):
        for ext in (".py", ".pyc"):
            leaks = list(app_dir.rglob(f"{bad}{ext}"))
            if leaks:
                raise RuntimeError(f"Unprotected module leaked: {leaks}")
    if list(app_dir.rglob("*.pem")):
        raise RuntimeError("Plaintext PEM leaked into dist!")

    files = {}
    for p in sorted(app_dir.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(app_dir).as_posix()
        if rel in ("ks_factory_integrity.json", "ks_factory_integrity.sig", "Uninstall.exe"):
            continue
        files[rel] = hashlib.sha256(p.read_bytes()).hexdigest()

    man_path = app_dir / "ks_factory_integrity.json"
    sig_path = app_dir / "ks_factory_integrity.sig"
    man_path.write_text(json.dumps({"version": 1, "files": files}, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")
    subprocess.run([sys.executable, str(SEC_TOOL), "sign-file", "--in", str(man_path), "--out", str(sig_path)], check=True)
    print(f"[6/8] Staged firmware & signed ks_factory_integrity.json ({len(files)} files)")


def zip_and_sign():
    app_dir = DIST_DIR / "KS_Factory_Flasher"
    with zipfile.ZipFile(PAYLOAD_ZIP, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for p in sorted(app_dir.rglob("*")):
            if p.is_file():
                zf.write(p, p.relative_to(app_dir).as_posix())
    subprocess.run([sys.executable, str(SEC_TOOL), "sign-file", "--in", str(PAYLOAD_ZIP), "--out", str(PAYLOAD_SIG)], check=True)
    print(f"[7/8] Packed & signed payload: {PAYLOAD_ZIP} ({PAYLOAD_ZIP.stat().st_size / 1024 / 1024:.2f} MB)")


def compile_setup():
    cmd = [
        str(CSC_EXE),
        "/nologo", "/target:winexe", "/optimize+",
        f"/out:{SETUP_EXE}",
        f"/win32icon:{ICO_PATH}",
        f"/resource:{PAYLOAD_ZIP},KS_FACTORY_PAYLOAD.zip",
        f"/resource:{PAYLOAD_SIG},KS_FACTORY_PAYLOAD.zip.sig",
        "/r:System.dll", "/r:System.Core.dll", "/r:System.Drawing.dll",
        "/r:System.Windows.Forms.dll", "/r:System.IO.Compression.dll",
        "/r:System.IO.Compression.FileSystem.dll",
        str(HERE / "installer_factory.cs"),
        str(STUDIO_DIR / "ks_sign_pubkey_cs.cs"),
    ]
    print("[8/8] Compiling signed factory installer via csc.exe...")
    subprocess.run(cmd, check=True)
    print(f"DONE: {SETUP_EXE} ({SETUP_EXE.stat().st_size / 1024 / 1024:.2f} MB)")


def main():
    generate_icon()
    ksc_key, vlt_key = build_signer_dll()
    build_vault(vlt_key)
    build_ksc(ksc_key)
    run_pyinstaller()
    stage_assets_and_sign()
    zip_and_sign()
    compile_setup()


if __name__ == "__main__":
    main()

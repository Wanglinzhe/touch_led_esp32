#!/usr/bin/env python3
"""
Builds a hardened, signed standalone Windows GUI installer:
  dist/凯上调试盒上位机_Setup.exe

7-step pipeline:
  1. Generate multi-resolution ks_logo.ico & topbar PNG via Pillow.
  2. Generate random 256-bit container key shares (ks_guard_key.h) & compile native ks_guard.dll.
  3. Compile & encrypt app Python modules into ks_app.ksc (RFC 8439 ChaCha20-Poly1305).
  4. Freeze minimal ks_studio_launcher.py via PyInstaller (ZERO app .py/.pyc on disk!).
  5. Deploy ks_guard.dll + ks_app.ksc, hash all files into ks_integrity.json & ECDSA-sign ks_integrity.sig.
  6. Pack dist/KS_Studio/ into build/payload.zip & ECDSA-sign build/payload.zip.sig.
  7. Compile installer_gui.cs + ks_sign_pubkey_cs.cs with embedded payload.zip + payload.zip.sig.
"""
import hashlib
import json
import os
import py_compile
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
DIST_DIR = HERE / "dist"
BUILD_DIR = HERE / "build"
ICO_PATH = HERE / "ks_logo.ico"
PAYLOAD_ZIP = BUILD_DIR / "payload.zip"
PAYLOAD_SIG = BUILD_DIR / "payload.zip.sig"
SETUP_EXE = DIST_DIR / "凯上调试盒上位机_Setup.exe"
GUARD_KEY_H = HERE / "ks_guard_key.h"
GUARD_DLL = BUILD_DIR / "ks_guard.dll"
KSC_PATH = BUILD_DIR / "ks_app.ksc"

GCC_EXE = Path(r"C:\msys64\ucrt64\bin\gcc.exe")
CSC_EXE = Path(r"C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe")
SEC_TOOL = TOOLS_DIR / "ks_sec_tool.py"

APP_MODULES = [
    ("ks_sign_pubkey", TOOLS_DIR / "ks_sign_pubkey.py"),
    ("ks_updater", TOOLS_DIR / "ks_updater.py"),
    ("ks_studio_server", HERE / "ks_studio_server.py"),
    ("ks_studio_app", HERE / "ks_studio_app.py"),
]


def _fmt_bytes(data: bytes) -> str:
    return ", ".join(f"0x{b:02X}U" for b in data)


def generate_icon(out_path: Path):
    master_path = HERE / "ks_company_logo.png"
    logo = Image.open(master_path).convert("RGBA")

    size = 256
    tile = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(tile)
    d.rounded_rectangle([6, 6, size - 6, size - 6], radius=44, fill=(255, 255, 255, 255), outline=(200, 212, 228, 255), width=4)

    max_w, max_h = int(size * 0.80), int(size * 0.80)
    scale = min(max_w / logo.width, max_h / logo.height)
    lw, lh = max(1, round(logo.width * scale)), max(1, round(logo.height * scale))
    logo_rs = logo.resize((lw, lh), Image.Resampling.LANCZOS)
    tile.alpha_composite(logo_rs, ((size - lw) // 2, (size - lh) // 2))

    tile.save(out_path, format="ICO", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
    print(f"[1/7] Generated company logo icon: {out_path}")

    th = 30
    tw = max(1, round(logo.width * th / logo.height))
    logo.resize((tw, th), Image.Resampling.LANCZOS).save(HERE / "ks_logo_topbar.png")


def build_guard_dll() -> bytes:
    if not GCC_EXE.exists():
        raise FileNotFoundError(f"gcc.exe not found at {GCC_EXE}")
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    ksc_key = secrets.token_bytes(32)
    share0 = secrets.token_bytes(32)
    share1 = bytes(a ^ b for a, b in zip(ksc_key, share0))
    seed = secrets.randbelow(254) + 1
    m0 = bytes(share0[i] ^ ((seed + i * 17) & 0xFF) for i in range(32))
    m1 = bytes(share1[i] ^ ((seed ^ (i * 31)) & 0xFF) for i in range(32))

    hdr = f"""#ifndef KS_GUARD_KEY_H
#define KS_GUARD_KEY_H
#include <stdint.h>
#define KS_GUARD_MASK_SEED 0x{seed:02X}U
static const uint8_t k_ks_guard_share0[32] = {{ {_fmt_bytes(m0)} }};
static const uint8_t k_ks_guard_share1[32] = {{ {_fmt_bytes(m1)} }};
#endif
"""
    GUARD_KEY_H.write_text(hdr, encoding="utf-8")

    cmd = [
        str(GCC_EXE), "-O2", "-s", "-shared", "-static-libgcc",
        "-Wall", "-Wextra",
        "-I", str(HERE),
        "-I", str(REPO_ROOT / "main"),
        "-o", str(GUARD_DLL),
        str(HERE / "ks_guard.c"),
        str(HERE / "ks_fw_verify.c"),
        str(REPO_ROOT / "main" / "lower_link_crypto.c"),
    ]
    print("[2/7] Compiling native ks_guard.dll...")
    subprocess.run(cmd, check=True)
    print(f"      ks_guard.dll = {GUARD_DLL.stat().st_size} B")
    return ksc_key


def build_ksc_container(ksc_key: bytes):
    import marshal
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
    print(f"[3/7] Built encrypted ks_app.ksc ({KSC_PATH.stat().st_size} B, {len(APP_MODULES)} modules)")


def run_pyinstaller():
    # Minimal launcher ONLY — explicitly pull stdlib/GUI deps while keeping app modules OUT!
    hidden = [
        "tkinter", "tkinter.ttk", "tkinter.messagebox", "tkinter.filedialog",
        "urllib", "urllib.request", "urllib.parse", "urllib.error",
        "http.server", "winreg", "zipfile", "zlib", "hashlib",
        "json", "struct", "ctypes", "ctypes.wintypes", "collections",
        "contextlib", "argparse", "math", "re", "io", "threading",
        "time", "os", "sys", "pathlib", "marshal", "importlib.abc",
        "importlib.machinery", "types",
    ]
    cmd = [
        sys.executable, "-m", "PyInstaller",
        "--onedir",
        "--noconsole",
        "--clean",
        "--noconfirm",
        "--name", "KS_Studio",
        "--icon", str(ICO_PATH),
        "--add-data", f"{ICO_PATH};.",
        "--add-data", f"{HERE / 'ks_logo_topbar.png'};.",
        "--distpath", str(DIST_DIR),
        "--workpath", str(BUILD_DIR / "pyi"),
        "--specpath", str(BUILD_DIR),
    ]
    for h in hidden:
        cmd.extend(["--hidden-import", h])
    cmd.append(str(HERE / "ks_studio_launcher.py"))
    print("[4/7] Running PyInstaller (launcher only)...")
    subprocess.run(cmd, check=True)


def write_and_sign_integrity_manifest():
    app_dir = DIST_DIR / "KS_Studio"
    shutil.copy2(GUARD_DLL, app_dir / "ks_guard.dll")
    shutil.copy2(KSC_PATH, app_dir / "ks_app.ksc")
    shutil.copy2(ICO_PATH, app_dir / "ks_logo.ico")

    # Sanity check: ensure zero app .py/.pyc leaked into dist/KS_Studio
    for bad_name in ("ks_studio_app", "ks_studio_server", "ks_updater", "ks_sign_pubkey"):
        for ext in (".py", ".pyc"):
            leaks = list(app_dir.rglob(f"{bad_name}{ext}"))
            if leaks:
                raise RuntimeError(f"Unprotected app module leaked into dist: {leaks}")

    files = {}
    for p in sorted(app_dir.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(app_dir).as_posix()
        if rel in ("ks_integrity.json", "ks_integrity.sig", "Uninstall.exe", "ui_prefs.json"):
            continue
        files[rel] = hashlib.sha256(p.read_bytes()).hexdigest()

    man_path = app_dir / "ks_integrity.json"
    sig_path = app_dir / "ks_integrity.sig"
    man_obj = {"version": 1, "files": files}
    man_path.write_text(json.dumps(man_obj, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")

    subprocess.run([sys.executable, str(SEC_TOOL), "sign-file", "--in", str(man_path), "--out", str(sig_path)], check=True)
    print(f"[5/7] Signed ks_integrity.json ({len(files)} files hashed)")


def zip_and_sign_payload():
    app_dir = DIST_DIR / "KS_Studio"
    if not (app_dir / "KS_Studio.exe").exists():
        raise FileNotFoundError("PyInstaller output KS_Studio.exe not found")
    with zipfile.ZipFile(PAYLOAD_ZIP, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for p in sorted(app_dir.rglob("*")):
            if p.is_file():
                zf.write(p, p.relative_to(app_dir).as_posix())
    subprocess.run([sys.executable, str(SEC_TOOL), "sign-file", "--in", str(PAYLOAD_ZIP), "--out", str(PAYLOAD_SIG)], check=True)
    print(f"[6/7] Packed & signed payload: {PAYLOAD_ZIP} ({PAYLOAD_ZIP.stat().st_size / 1024 / 1024:.2f} MB)")


def compile_setup_exe():
    if not CSC_EXE.exists():
        raise FileNotFoundError(f"csc.exe not found at {CSC_EXE}")
    cmd = [
        str(CSC_EXE),
        "/nologo",
        "/target:winexe",
        "/optimize+",
        f"/out:{SETUP_EXE}",
        f"/win32icon:{ICO_PATH}",
        f"/resource:{PAYLOAD_ZIP},KS_STUDIO_PAYLOAD.zip",
        f"/resource:{PAYLOAD_SIG},KS_STUDIO_PAYLOAD.zip.sig",
        "/r:System.dll",
        "/r:System.Core.dll",
        "/r:System.Drawing.dll",
        "/r:System.Windows.Forms.dll",
        "/r:System.IO.Compression.dll",
        "/r:System.IO.Compression.FileSystem.dll",
        str(HERE / "installer_gui.cs"),
        str(HERE / "ks_sign_pubkey_cs.cs"),
    ]
    print("[7/7] Compiling signed standalone installer via csc.exe...")
    subprocess.run(cmd, check=True)
    print(f"DONE: {SETUP_EXE} ({SETUP_EXE.stat().st_size / 1024 / 1024:.2f} MB)")


def main():
    generate_icon(ICO_PATH)
    ksc_key = build_guard_dll()
    build_ksc_container(ksc_key)
    run_pyinstaller()
    write_and_sign_integrity_manifest()
    zip_and_sign_payload()
    compile_setup_exe()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Builds a single standalone Windows GUI installer:
  dist/凯上调试盒上位机_Setup.exe

Steps:
  1. Generate multi-resolution ks_logo.ico via Pillow.
  2. Freeze ks_studio_app.py (pure native desktop app) + ks_studio_server.py + ks_updater.py into dist/KS_Studio/.
  3. Pack dist/KS_Studio/ into build/payload.zip.
  4. Compile installer_gui.cs via .NET Framework csc.exe with embedded payload.zip and ks_logo.ico.
"""
import subprocess
import sys
import zipfile
from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
TOOLS_DIR = HERE.parent
DIST_DIR = HERE / "dist"
BUILD_DIR = HERE / "build"
ICO_PATH = HERE / "ks_logo.ico"
PAYLOAD_ZIP = BUILD_DIR / "payload.zip"
SETUP_EXE = DIST_DIR / "凯上调试盒上位机_Setup.exe"
CSC_EXE = Path(r"C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe")


def generate_icon(out_path: Path):
    master_path = HERE / "ks_company_logo.png"
    logo = Image.open(master_path).convert("RGBA")

    # White rounded-square tile with subtle cool border so blue KS logo pops on any wallpaper/taskbar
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
    print(f"[1/4] Generated company logo icon: {out_path}")

    # Refresh crisp topbar PNG (height 30 px) for tk.PhotoImage
    th = 30
    tw = max(1, round(logo.width * th / logo.height))
    logo.resize((tw, th), Image.Resampling.LANCZOS).save(HERE / "ks_logo_topbar.png")


def run_pyinstaller():
    cmd = [
        sys.executable, "-m", "PyInstaller",
        "--onedir",
        "--noconsole",
        "--clean",
        "--noconfirm",
        "--name", "KS_Studio",
        "--icon", str(ICO_PATH),
        "--paths", str(TOOLS_DIR),
        "--add-data", f"{ICO_PATH};.",
        "--add-data", f"{HERE / 'ks_logo_topbar.png'};.",
        "--hidden-import", "ks_updater",
        "--hidden-import", "ks_studio_server",
        "--distpath", str(DIST_DIR),
        "--workpath", str(BUILD_DIR / "pyi"),
        "--specpath", str(BUILD_DIR),
        str(HERE / "ks_studio_app.py"),
    ]
    print("[2/4] Running PyInstaller...")
    subprocess.run(cmd, check=True)


def zip_payload():
    app_dir = DIST_DIR / "KS_Studio"
    if not (app_dir / "KS_Studio.exe").exists():
        raise FileNotFoundError("PyInstaller output KS_Studio.exe not found")
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(PAYLOAD_ZIP, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for p in sorted(app_dir.rglob("*")):
            if p.is_file():
                zf.write(p, p.relative_to(app_dir).as_posix())
    print(f"[3/4] Packed payload: {PAYLOAD_ZIP} ({PAYLOAD_ZIP.stat().st_size / 1024 / 1024:.2f} MB)")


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
        "/r:System.dll",
        "/r:System.Drawing.dll",
        "/r:System.Windows.Forms.dll",
        "/r:System.IO.Compression.dll",
        "/r:System.IO.Compression.FileSystem.dll",
        str(HERE / "installer_gui.cs"),
    ]
    print("[4/4] Compiling standalone installer via csc.exe...")
    subprocess.run(cmd, check=True)
    print(f"DONE: {SETUP_EXE} ({SETUP_EXE.stat().st_size / 1024 / 1024:.2f} MB)")


def main():
    generate_icon(ICO_PATH)
    run_pyinstaller()
    zip_payload()
    compile_setup_exe()


if __name__ == "__main__":
    main()

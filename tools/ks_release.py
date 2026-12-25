#!/usr/bin/env python3
"""
KS Photonics Remote Encrypted Firmware Release Builder.

Packages STM32 (and optional ESP32) binaries into a ZIP manifest, encrypts it
with RFC 8439 ChaCha20-Poly1305 AEAD into `latest.ksenc`, and writes
`latest.json` for automatic detection by KS Photonics Studio clients.

Example:
  python tools/ks_release.py \
    --stm32 lower_board/stm32g431/mdk/Objects/grating_lower_g431.bin --stm32-ver 0x2C \
    --esp32 d:\\QLDownload\\showlcd\\touch_led_esp32_ats\\build\\grating_ats_console.bin --esp32-ver 0x11 \
    --release-ver 1.0.1 \
    --notes "优化无屏版调试盒兼容性与后台运行稳定性" \
    --base-url "https://raw.githubusercontent.com/Wanglinzhe/touch_led_esp32/feature/lower-board-i2c/releases" \
    --out-dir releases
"""
import argparse
import hashlib
import io
import json
import sys
import time
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ks_updater as ku  # noqa: E402


def main():
    ku.crypto_self_test()

    ap = argparse.ArgumentParser(description="Build encrypted remote release (.ksenc + latest.json)")
    ap.add_argument("--stm32", default=None, help="Path to STM32 app binary (.bin)")
    ap.add_argument("--stm32-ver", default="0x00", help="STM32 FW version (e.g. 0x2C)")
    ap.add_argument("--esp32", default=None, help="Path to ESP32 app binary (.bin)")
    ap.add_argument("--esp32-ver", default="0x00", help="ESP32 FW version (e.g. 0x11)")
    ap.add_argument("--release-ver", required=True, help="Human-readable release version (e.g. 1.0.1)")
    ap.add_argument("--notes", default="", help="Release notes displayed to the user")
    ap.add_argument("--base-url", required=True, help="Base URL hosting latest.ksenc")
    ap.add_argument("--out-dir", required=True, help="Output directory for latest.ksenc & latest.json")
    ap.add_argument("--pkg-name", default="latest.ksenc", help="Encrypted package filename")
    args = ap.parse_args()

    if not args.stm32 and not args.esp32:
        raise ValueError("Provide at least one of --stm32 or --esp32")

    stm_ver = int(args.stm32_ver, 0) if args.stm32 else 0
    esp_ver = int(args.esp32_ver, 0) if args.esp32 else 0

    manifest = {
        "format": "kspkg-v1",
        "version": args.release_ver,
        "created_at": int(time.time()),
        "components": {},
    }
    zip_buf = io.BytesIO()
    with zipfile.ZipFile(zip_buf, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        if args.esp32:
            eb = Path(args.esp32).read_bytes()
            zf.writestr("esp32.bin", eb)
            manifest["components"]["esp32"] = {
                "file": "esp32.bin",
                "size": len(eb),
                "sha256": hashlib.sha256(eb).hexdigest(),
                "fw_ver": esp_ver,
            }
        if args.stm32:
            sb = Path(args.stm32).read_bytes()
            zf.writestr("stm32.bin", sb)
            manifest["components"]["stm32"] = {
                "file": "stm32.bin",
                "size": len(sb),
                "sha256": hashlib.sha256(sb).hexdigest(),
                "crc32": f"0x{ku.crc32_ieee(sb):08X}",
                "fw_ver": stm_ver,
            }
        zf.writestr("manifest.json", json.dumps(manifest, indent=2, ensure_ascii=False))

    enc_bytes = ku.encrypt_ksenc_package(zip_buf.getvalue())
    # Round-trip self-check
    assert ku.decrypt_ksenc_package(enc_bytes) == zip_buf.getvalue()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    pkg_path = out_dir / args.pkg_name
    pkg_path.write_bytes(enc_bytes)

    base_url = args.base_url.rstrip("/")
    meta = {
        "version": args.release_ver,
        "stm32_fw": stm_ver,
        "esp32_fw": esp_ver,
        "pkg_url": f"{base_url}/{args.pkg_name}",
        "pkg_sha256": hashlib.sha256(enc_bytes).hexdigest(),
        "pkg_size": len(enc_bytes),
        "notes": args.notes,
        "released_at": int(time.time()),
    }
    meta_path = out_dir / "latest.json"
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(f"Release v{args.release_ver} written:")
    print(f"  {pkg_path} ({len(enc_bytes)} B, SHA256={meta['pkg_sha256'][:16]}...)")
    print(f"  {meta_path} (stm32_fw=0x{stm_ver:02X}, esp32_fw=0x{esp_ver:02X})")


if __name__ == "__main__":
    main()

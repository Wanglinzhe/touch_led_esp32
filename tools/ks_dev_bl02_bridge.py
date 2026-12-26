#!/usr/bin/env python3
"""
DEV-ONLY one-time bootstrap helper for flashing STM32 app 0x31 through legacy
Bootloader v0x02 on an already-deployed development board.

NOT imported by KS_Studio.exe and NOT bundled into ks_app.ksc.
Once Bootloader v0x04 is flashed via SWD, all updates use ECDH-P256 + .kslic.
"""
import argparse
import hashlib
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ks_updater as ku  # noqa: E402

# Legacy v0x02 bootloader handshake key (dev-board bootstrap ONLY)
_LEGACY_BL02_KEY = bytes([
    0x4B, 0x53, 0xA9, 0x17, 0xD2, 0x6E, 0x04, 0x8C,
    0xF1, 0x3A, 0x75, 0xC8, 0x29, 0xB4, 0x60, 0xE3,
    0x12, 0x9D, 0x57, 0xAA, 0x38, 0xC1, 0x4F, 0x86,
    0xE9, 0x0B, 0x73, 0xD6, 0x52, 0xA4, 0x1E, 0x99,
])


class _LegacyV1Session:
    def __init__(self, ser):
        self.ser = ser
        self.session_key = None
        self.salt = 0
        self.sec_seq = 0
        self.frame_seq = 0

    def handshake(self, timeout_s=1.5):
        self.frame_seq = (self.frame_seq + 1) & 0xFFFF
        pl = ku.xfer_raw(self.ser, ku.KS_CMD_SEC_HELLO, self.frame_seq, b"", timeout_s=timeout_s)
        if len(pl) != 24 or pl[0] != 0:
            raise RuntimeError(f"Legacy v1 HELLO failed: len={len(pl)} hex={pl.hex()}")
        mode, fw_ver, sec_ver, salt = struct.unpack_from("<BBBI", pl, 1)
        nonce = struct.pack("<III", 0x5548454C, salt, (mode << 8) | fw_ver)
        if ku.chacha20_poly1305_decrypt(_LEGACY_BL02_KEY, nonce, pl[:8], b"", pl[8:24]) is None:
            raise RuntimeError("Legacy v1 HELLO tag mismatch")
        kdf_nonce = struct.pack("<III", ku.LOWER_SEC_DIR_KDF, salt, 0)
        self.session_key = ku.chacha20_block(_LEGACY_BL02_KEY, 1, kdf_nonce)[:32]
        self.salt = salt
        self.sec_seq = 0
        return {"mode": mode, "fw": fw_ver, "salt": salt}

    def xfer_enc(self, icmd, ipl=b"", timeout_s=2.0):
        self.frame_seq = (self.frame_seq + 1) & 0xFFFF
        self.sec_seq = (self.sec_seq + 1) & 0xFFFFFFFF
        fseq, sseq = self.frame_seq, self.sec_seq
        plain = bytes([icmd]) + ipl
        aad = struct.pack("<BHHI", ku.KS_CMD_SEC_ENVELOPE, fseq, len(plain), sseq)
        nonce = struct.pack("<III", ku.KS_USB_DIR_PC_TO_DEV, self.salt, sseq)
        c, t = ku.chacha20_poly1305_encrypt(self.session_key, nonce, aad, plain)
        resp = ku.xfer_raw(self.ser, ku.KS_CMD_SEC_ENVELOPE, fseq, struct.pack("<I", sseq) + c + t, timeout_s=timeout_s)
        rsseq, = struct.unpack_from("<I", resp, 0)
        rlen = len(resp) - 20
        raad = struct.pack("<BHHI", ku.KS_CMD_SEC_ENVELOPE | 0x80, fseq, rlen, rsseq)
        rnonce = struct.pack("<III", ku.KS_USB_DIR_DEV_TO_PC, self.salt, rsseq)
        out = ku.chacha20_poly1305_decrypt(self.session_key, rnonce, raad, resp[4:4 + rlen], resp[4 + rlen:])
        if out is None or out[0] != (icmd | 0x80):
            raise RuntimeError("Legacy v1 decrypt/cmd mismatch")
        return out[1:]


def main():
    ap = argparse.ArgumentParser(description="Dev-only bootstrap flash through legacy BL v0x02")
    ap.add_argument("--port", default="COM22")
    ap.add_argument("--bin", required=True)
    ap.add_argument("--fw-ver", default="0x31")
    ap.add_argument("--lic", default="", help="Optional .kslic if app is already >= 0x31")
    args = ap.parse_args()

    app = Path(args.bin).read_bytes()
    fw_ver = int(args.fw_ver, 0)
    app_crc = ku.crc32_ieee(app)
    print(f"[DEV-BL02] Target={args.port} size={len(app)}B CRC32=0x{app_crc:08X} fw=0x{fw_ver:02X}")

    # Step 1: Enter bootloader from running app (supports v1 0x30)
    with ku.WinSerial(args.port) as ser:
        s = _LegacyV1Session(ser)
        hi = s.handshake()
        print(f"[DEV-BL02] App v1 hello: mode={hi['mode']} fw=0x{hi['fw']:02X}")
        if hi["mode"] == 1:
            r = s.xfer_enc(ku.KS_CMD_STM_ENTER_BL, b"", timeout_s=1.2)
            if not r or r[0] != 0:
                raise RuntimeError(f"ENTER_BL failed: {r.hex()}")

    time.sleep(1.0)

    # Step 2: Connect to BL v0x02 and flash
    for attempt in range(20):
        try:
            with ku.WinSerial(args.port) as ser:
                s = _LegacyV1Session(ser)
                hi = s.handshake(timeout_s=0.6)
                if hi["mode"] == 0:
                    print(f"[DEV-BL02] BL v0x{hi['fw']:02X} ready (salt=0x{hi['salt']:08X})")
                    r = s.xfer_enc(ku.KS_CMD_STM_BEGIN, struct.pack("<III", len(app), app_crc, fw_ver), timeout_s=6.0)
                    if not r or r[0] != 0:
                        raise RuntimeError(f"STM_BEGIN failed: {r.hex()}")
                    off = 0
                    while off < len(app):
                        chunk = app[off:off + 512]
                        r = s.xfer_enc(ku.KS_CMD_STM_WRITE, struct.pack("<I", off) + chunk, timeout_s=2.5)
                        if len(r) < 5 or r[0] != 0:
                            raise RuntimeError(f"STM_WRITE failed @ 0x{off:X}: {r.hex()}")
                        off, = struct.unpack_from("<I", r, 1)
                    r = s.xfer_enc(ku.KS_CMD_STM_COMMIT, b"", timeout_s=4.0)
                    if len(r) < 5 or r[0] != 0:
                        raise RuntimeError(f"STM_COMMIT failed: {r.hex()}")
                    print("[DEV-BL02] COMMIT OK! Rebooting into ECDH app...")
                    return
        except Exception:
            time.sleep(0.3)
    raise TimeoutError("Failed to connect to BL v0x02")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
KS Photonics Debug Box — Unified Encrypted USB CDC Firmware Updater.

Sole PC interface: STM32G431 USB 2.0 FS CDC (COM22).
Security: RFC 8439 ChaCha20-Poly1305 AEAD with per-session salt from STM32
hardware TRNG (RNG->DR), distinct 256-bit USB master key, and strict monotonic
sec_seq anti-replay on BOTH Bootloader and Main App.

Pure Python standard library using Win32 kernel32 serial I/O (no pip deps).
Commands:
  combine      --bl <bl.bin> --app <app.bin> --fw-ver 0x2A --out <full_128k.bin>
  info         --port COM22
  test-auth    --port COM22
  flash-stm32  --port COM22 --bin <app.bin> [--fw-ver 0x2A]
  flash-esp32  --port COM22 --bin <esp.bin>
  pack         --stm32 <app.bin> --stm32-ver 0x2A --esp32 <esp.bin> --esp32-ver 0x10 --out <bundle.kspkg>
  flash-pkg    --port COM22 --pkg <bundle.kspkg>
"""
import argparse
import ctypes
import ctypes.wintypes as wt
import hashlib
import json
import os
import re
import struct
import sys
import time
import winreg
import zipfile
import zlib
from pathlib import Path

KS_BL_SIZE = 0x4000
KS_APP_BASE = 0x08004000
KS_APP_MAX_SIZE = 0x1B000
KS_META_OFFSET = 0x1F800
KS_FULL_SIZE = 0x20000
KS_META_MAGIC = 0x4B534150

KS_SYNC0 = 0xAA
KS_SYNC1 = 0x55
KS_RESP_FLAG = 0x80
KS_MAX_CHUNK = 512

KS_CMD_PING = 0x01
KS_CMD_SEC_HELLO = 0x02
KS_CMD_SEC_UNLOCK = 0x03

KS_CMD_STM_ENTER_BL = 0x10
KS_CMD_STM_BEGIN = 0x11
KS_CMD_STM_WRITE = 0x12
KS_CMD_STM_COMMIT = 0x13
KS_CMD_STM_REBOOT = 0x14

KS_CMD_ESP_BEGIN = 0x20
KS_CMD_ESP_CHUNK = 0x21
KS_CMD_ESP_COMMIT = 0x22
KS_CMD_ESP_ABORT = 0x23
KS_CMD_ESP_STATUS = 0x24

KS_CMD_PROV_I2C_KEY = 0x34

KS_CMD_SEC_ENVELOPE = 0x7F

KS_USB_SEC_VER = 1
KS_USB_SEC_VER_ECDH = 2
KS_USB_HELLO_V2_RESP_LEN = 84
KS_USB_PING_V2_RESP_LEN = 23
KS_USB_ENV_OVERHEAD = 20

# Domain separators (matching ks_ota_protocol.h & lower_link_crypto.h)
LOWER_SEC_DIR_KDF = 0x4B444631    # "KDF1"
KS_USB_DIR_PC_TO_DEV = 0x50324431  # "P2D1"
KS_USB_DIR_DEV_TO_PC = 0x44325031  # "D2P1"
KS_USB_DIR_HELLO = 0x5548454C      # "UHEL"

KS_LIC_MAGIC = 0x314C534B  # "KSL1" LE
KS_LIC_VERSION = 1
KS_LIC_LEN = 100
KS_LIC_SIGNED_LEN = 36

KS_PERM_DEBUG = 0x01
KS_PERM_FACTORY = 0x02
KS_PERM_OTA = 0x04
KS_PERM_PROVISION = 0x08

LICENSE_DIR = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "KS_Photonics_Studio" / "licenses"

# Dedicated 256-bit key for remote encrypted firmware update packages (.ksenc)
KS_PKG_MASTER_KEY = bytes([
    0x91, 0x2E, 0x6C, 0x44, 0xB7, 0x08, 0xD3, 0x5F,
    0x24, 0xA9, 0x71, 0xE6, 0x38, 0xC2, 0x1B, 0x85,
    0x5A, 0xF0, 0x63, 0x19, 0xDC, 0x47, 0x8E, 0x2A,
    0xB1, 0x0D, 0x74, 0xE9, 0x32, 0x68, 0xCA, 0x53,
])
KS_KSENC_MAGIC = b"KSE1"
KS_KSENC_VER = 1
KS_KSENC_HDR_LEN = 22  # 4B magic + 2B ver + 12B nonce + 4B plain_len


def encrypt_ksenc_package(plain_zip_bytes: bytes, master_key: bytes = KS_PKG_MASTER_KEY) -> bytes:
    """Encrypt & authenticate a firmware bundle zip into .ksenc (RFC 8439 ChaCha20-Poly1305)."""
    nonce = os.urandom(12)
    hdr = KS_KSENC_MAGIC + struct.pack("<H", KS_KSENC_VER) + nonce + struct.pack("<I", len(plain_zip_bytes))
    cipher, tag = chacha20_poly1305_encrypt(master_key, nonce, hdr, plain_zip_bytes)
    return hdr + cipher + tag


def decrypt_ksenc_package(enc_bytes: bytes, master_key: bytes = KS_PKG_MASTER_KEY) -> bytes:
    """Verify & decrypt a .ksenc remote firmware package back into raw zip bytes."""
    if len(enc_bytes) < KS_KSENC_HDR_LEN + 16:
        raise ValueError("Invalid .ksenc package length")
    magic = enc_bytes[:4]
    ver, = struct.unpack_from("<H", enc_bytes, 4)
    if magic != KS_KSENC_MAGIC or ver != KS_KSENC_VER:
        raise ValueError("Invalid .ksenc package header")
    nonce = enc_bytes[6:18]
    plain_len, = struct.unpack_from("<I", enc_bytes, 18)
    if len(enc_bytes) != KS_KSENC_HDR_LEN + plain_len + 16:
        raise ValueError("Corrupted .ksenc package size")
    hdr = enc_bytes[:KS_KSENC_HDR_LEN]
    cipher = enc_bytes[KS_KSENC_HDR_LEN:KS_KSENC_HDR_LEN + plain_len]
    tag = enc_bytes[KS_KSENC_HDR_LEN + plain_len:]
    plain = chacha20_poly1305_decrypt(master_key, nonce, hdr, cipher, tag)
    if plain is None:
        raise ValueError("Package authentication failed (tampered or wrong key)")
    return plain

KS_ST_OK = 0
KS_ST_ERR_AUTH = 9
KS_ESP_OTA_FLAG_SIGNED = 0x01
KS_ESP_OTA_FLAG_SIGNED_V2 = 0x02
KS_KSSG_TRAILER_LEN = 112
KS_KSSG_TRAILER_LEN_V2 = 128
KS_KSSG_MAGIC = 0x4753534B
KS_ST_NAMES = {
    0: "OK",
    1: "ERR_CRC",
    2: "ERR_PARAM",
    3: "ERR_STATE",
    4: "ERR_FLASH",
    5: "ERR_VERIFY",
    6: "ERR_BUSY",
    7: "ERR_TIMEOUT",
    8: "ERR_UNSUP",
    9: "ERR_AUTH",
}

LOWER_ESP_OTA_STM_NAMES = {0: "IDLE", 1: "BEGIN_REQ", 2: "CHUNK_RDY", 3: "FINISH", 4: "ABORT"}
LOWER_ESP_OTA_ESP_NAMES = {0: "IDLE", 1: "READY", 2: "CHUNK_OK", 3: "DONE_OK", 4: "ERROR"}


# ---------------------------------------------------------------------------
# Pure-stdlib RFC 8439 ChaCha20-Poly1305 AEAD
# ---------------------------------------------------------------------------
def _rotl32(v: int, n: int) -> int:
    return ((v << n) | (v >> (32 - n))) & 0xFFFFFFFF


def _qr(s, a, b, c, d):
    s[a] = (s[a] + s[b]) & 0xFFFFFFFF
    s[d] = _rotl32(s[d] ^ s[a], 16)
    s[c] = (s[c] + s[d]) & 0xFFFFFFFF
    s[b] = _rotl32(s[b] ^ s[c], 12)
    s[a] = (s[a] + s[b]) & 0xFFFFFFFF
    s[d] = _rotl32(s[d] ^ s[a], 8)
    s[c] = (s[c] + s[d]) & 0xFFFFFFFF
    s[b] = _rotl32(s[b] ^ s[c], 7)


def chacha20_block(key: bytes, counter: int, nonce: bytes) -> bytes:
    st = [0x61707865, 0x3320646E, 0x79622D32, 0x6B206574]
    st.extend(struct.unpack("<8I", key))
    st.append(counter & 0xFFFFFFFF)
    st.extend(struct.unpack("<3I", nonce))
    w = list(st)
    for _ in range(10):
        _qr(w, 0, 4, 8, 12)
        _qr(w, 1, 5, 9, 13)
        _qr(w, 2, 6, 10, 14)
        _qr(w, 3, 7, 11, 15)
        _qr(w, 0, 5, 10, 15)
        _qr(w, 1, 6, 11, 12)
        _qr(w, 2, 7, 8, 13)
        _qr(w, 3, 4, 9, 14)
    return struct.pack("<16I", *((w[i] + st[i]) & 0xFFFFFFFF for i in range(16)))


def chacha20_xor(key: bytes, counter: int, nonce: bytes, data: bytes) -> bytes:
    out = bytearray(len(data))
    off = 0
    while off < len(data):
        ks = chacha20_block(key, counter, nonce)
        counter = (counter + 1) & 0xFFFFFFFF
        chunk = min(64, len(data) - off)
        for i in range(chunk):
            out[off + i] = data[off + i] ^ ks[i]
        off += chunk
    return bytes(out)


def poly1305_mac(key: bytes, msg: bytes) -> bytes:
    r = int.from_bytes(key[:16], "little") & 0x0FFFFFFC0FFFFFFC0FFFFFFC0FFFFFFF
    s = int.from_bytes(key[16:32], "little")
    p = (1 << 130) - 5
    acc = 0
    for i in range(0, len(msg), 16):
        n = int.from_bytes(msg[i:i + 16] + b"\x01", "little")
        acc = ((acc + n) * r) % p
    return ((acc + s) & ((1 << 128) - 1)).to_bytes(16, "little")


def _pad16(data: bytes) -> bytes:
    rem = len(data) & 15
    return b"" if rem == 0 else b"\x00" * (16 - rem)


def _aead_tag(key: bytes, nonce: bytes, aad: bytes, cipher: bytes) -> bytes:
    otk = chacha20_block(key, 0, nonce)[:32]
    mac_data = aad + _pad16(aad) + cipher + _pad16(cipher) + struct.pack("<QQ", len(aad), len(cipher))
    return poly1305_mac(otk, mac_data)


def chacha20_poly1305_encrypt(key: bytes, nonce: bytes, aad: bytes, plain: bytes):
    cipher = chacha20_xor(key, 1, nonce, plain) if plain else b""
    tag = _aead_tag(key, nonce, aad, cipher)
    return cipher, tag


def _ct_equal(a: bytes, b: bytes) -> bool:
    if len(a) != len(b):
        return False
    diff = 0
    for x, y in zip(a, b):
        diff |= x ^ y
    return diff == 0


def chacha20_poly1305_decrypt(key: bytes, nonce: bytes, aad: bytes, cipher: bytes, tag: bytes):
    expected = _aead_tag(key, nonce, aad, cipher)
    if not _ct_equal(expected, tag):
        return None
    return chacha20_xor(key, 1, nonce, cipher) if cipher else b""


def crypto_self_test():
    """RFC 8439 Section 2.8.2 ChaCha20-Poly1305 known-answer test."""
    key = bytes(range(0x80, 0xA0))
    nonce = bytes([0x07, 0x00, 0x00, 0x00, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47])
    aad = bytes([0x50, 0x51, 0x52, 0x53, 0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7])
    plain = (
        b"Ladies and Gentlemen of the class of '99: If I could offer you only "
        b"one tip for the future, sunscreen would be it."
    )
    exp_cipher = bytes.fromhex(
        "d31a8d34648e60db7b86afbc53ef7ec2a4aded51296e08fea9e2b5a736ee62d6"
        "3dbea45e8ca9671282fafb69da92728b1a71de0a9e060b2905d6a5b67ecd3b36"
        "92ddbdfc7f2d778b8c9803aee328091b58fab324e4fad675945585808b4831d7"
        "bc3ff4def08e4b7a9de576d26586cec64b6116"
    )
    exp_cipher = bytes([
        0xD3, 0x1A, 0x8D, 0x34, 0x64, 0x8E, 0x60, 0xDB,
        0x7B, 0x86, 0xAF, 0xBC, 0x53, 0xEF, 0x7E, 0xC2,
        0xA4, 0xAD, 0xED, 0x51, 0x29, 0x6E, 0x08, 0xFE,
        0xA9, 0xE2, 0xB5, 0xA7, 0x36, 0xEE, 0x62, 0xD6,
        0x3D, 0xBE, 0xA4, 0x5E, 0x8C, 0xA9, 0x67, 0x12,
        0x82, 0xFA, 0xFB, 0x69, 0xDA, 0x92, 0x72, 0x8B,
        0x1A, 0x71, 0xDE, 0x0A, 0x9E, 0x06, 0x0B, 0x29,
        0x05, 0xD6, 0xA5, 0xB6, 0x7E, 0xCD, 0x3B, 0x36,
        0x92, 0xDD, 0xBD, 0x7F, 0x2D, 0x77, 0x8B, 0x8C,
        0x98, 0x03, 0xAE, 0xE3, 0x28, 0x09, 0x1B, 0x58,
        0xFA, 0xB3, 0x24, 0xE4, 0xFA, 0xD6, 0x75, 0x94,
        0x55, 0x85, 0x80, 0x8B, 0x48, 0x31, 0xD7, 0xBC,
        0x3F, 0xF4, 0xDE, 0xF0, 0x8E, 0x4B, 0x7A, 0x9D,
        0xE5, 0x76, 0xD2, 0x65, 0x86, 0xCE, 0xC6, 0x4B,
        0x61, 0x16,
    ])
    exp_tag = bytes([
        0x1A, 0xE1, 0x0B, 0x59, 0x4F, 0x09, 0xE2, 0x6A,
        0x7E, 0x90, 0x2E, 0xCB, 0xD0, 0x60, 0x06, 0x91,
    ])
    c, t = chacha20_poly1305_encrypt(key, nonce, aad, plain)
    assert c == exp_cipher and t == exp_tag, "RFC 8439 encrypt KAT failed"
    p = chacha20_poly1305_decrypt(key, nonce, aad, c, t)
    assert p == plain, "RFC 8439 decrypt KAT failed"
    tampered = bytes([c[0] ^ 1]) + c[1:]
    assert chacha20_poly1305_decrypt(key, nonce, aad, tampered, t) is None, "Tamper test failed"


# ---------------------------------------------------------------------------
# Minimal Win32 serial wrapper (no external dependencies)
# ---------------------------------------------------------------------------
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wt.HANDLE(-1).value
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004


class _DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wt.DWORD),
        ("BaudRate", wt.DWORD),
        ("flags", wt.DWORD),
        ("wReserved", wt.WORD),
        ("XonLim", wt.WORD),
        ("XoffLim", wt.WORD),
        ("ByteSize", wt.BYTE),
        ("Parity", wt.BYTE),
        ("StopBits", wt.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wt.WORD),
    ]


class _COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wt.DWORD),
        ("ReadTotalTimeoutMultiplier", wt.DWORD),
        ("ReadTotalTimeoutConstant", wt.DWORD),
        ("WriteTotalTimeoutMultiplier", wt.DWORD),
        ("WriteTotalTimeoutConstant", wt.DWORD),
    ]


_k32 = ctypes.WinDLL("kernel32", use_last_error=True)
_k32.CreateFileW.argtypes = [wt.LPCWSTR, wt.DWORD, wt.DWORD, wt.LPVOID, wt.DWORD, wt.DWORD, wt.HANDLE]
_k32.CreateFileW.restype = wt.HANDLE
_k32.GetCommState.argtypes = [wt.HANDLE, ctypes.POINTER(_DCB)]
_k32.GetCommState.restype = wt.BOOL
_k32.SetCommState.argtypes = [wt.HANDLE, ctypes.POINTER(_DCB)]
_k32.SetCommState.restype = wt.BOOL
_k32.SetCommTimeouts.argtypes = [wt.HANDLE, ctypes.POINTER(_COMMTIMEOUTS)]
_k32.SetCommTimeouts.restype = wt.BOOL
_k32.SetupComm.argtypes = [wt.HANDLE, wt.DWORD, wt.DWORD]
_k32.SetupComm.restype = wt.BOOL
_k32.PurgeComm.argtypes = [wt.HANDLE, wt.DWORD]
_k32.PurgeComm.restype = wt.BOOL
_k32.WriteFile.argtypes = [wt.HANDLE, wt.LPCVOID, wt.DWORD, ctypes.POINTER(wt.DWORD), wt.LPVOID]
_k32.WriteFile.restype = wt.BOOL
_k32.ReadFile.argtypes = [wt.HANDLE, wt.LPVOID, wt.DWORD, ctypes.POINTER(wt.DWORD), wt.LPVOID]
_k32.ReadFile.restype = wt.BOOL
_k32.CloseHandle.argtypes = [wt.HANDLE]
_k32.CloseHandle.restype = wt.BOOL


class WinSerial:
    def __init__(self, port: str, baud: int = 115200):
        dev = port if port.startswith(r"\\.") else rf"\\.\{port}"
        h = _k32.CreateFileW(dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
        if h == INVALID_HANDLE_VALUE:
            raise OSError(f"CreateFileW({dev}) failed, WinError={ctypes.get_last_error()}")
        self.h = h
        try:
            _k32.SetupComm(h, 65536, 16384)
            dcb = _DCB()
            dcb.DCBlength = ctypes.sizeof(_DCB)
            if not _k32.GetCommState(h, ctypes.byref(dcb)):
                raise OSError(f"GetCommState failed, WinError={ctypes.get_last_error()}")
            dcb.BaudRate = baud
            dcb.ByteSize = 8
            dcb.Parity = 0
            dcb.StopBits = 0
            dcb.flags = (dcb.flags & ~0x3030) | 0x0001
            if not _k32.SetCommState(h, ctypes.byref(dcb)):
                raise OSError(f"SetCommState failed, WinError={ctypes.get_last_error()}")
            to = _COMMTIMEOUTS(0xFFFFFFFF, 0, 5, 0, 500)
            _k32.SetCommTimeouts(h, ctypes.byref(to))
            _k32.PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR)
        except Exception:
            self.close()
            raise

    def purge_rx(self):
        _k32.PurgeComm(self.h, PURGE_RXCLEAR)

    def write(self, data: bytes):
        sent = 0
        n = wt.DWORD(0)
        while sent < len(data):
            chunk = data[sent:]
            if not _k32.WriteFile(self.h, chunk, len(chunk), ctypes.byref(n), None):
                raise OSError(f"WriteFile failed, WinError={ctypes.get_last_error()}")
            sent += n.value

    def read_some(self, max_len: int = 4096) -> bytes:
        buf = ctypes.create_string_buffer(max_len)
        n = wt.DWORD(0)
        if _k32.ReadFile(self.h, buf, max_len, ctypes.byref(n), None) and n.value > 0:
            return buf.raw[:n.value]
        return b""

    def close(self):
        if getattr(self, "h", None):
            _k32.CloseHandle(self.h)
            self.h = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


# ---------------------------------------------------------------------------
# Wire framing & encrypted session layer
# ---------------------------------------------------------------------------
def crc32_ieee(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    hdr = struct.pack("<BHH", cmd, seq & 0xFFFF, len(payload))
    crc = crc32_ieee(hdr + payload)
    return bytes([KS_SYNC0, KS_SYNC1]) + hdr + payload + struct.pack("<I", crc)


def xfer_raw(ser: WinSerial, cmd: int, seq: int, payload: bytes = b"", timeout_s: float = 2.0) -> bytes:
    ser.purge_rx()
    ser.write(build_frame(cmd, seq, payload))
    expected_cmd = cmd | KS_RESP_FLAG
    buf = bytearray()
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        chunk = ser.read_some(1024)
        if chunk:
            buf.extend(chunk)
            while True:
                idx = buf.find(bytes([KS_SYNC0, KS_SYNC1]))
                if idx < 0:
                    if len(buf) > 1:
                        del buf[:-1]
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 7:
                    break
                rcmd, rseq, rlen = struct.unpack_from("<BHH", buf, 2)
                total = 7 + rlen + 4
                if len(buf) < total:
                    break
                body = bytes(buf[2:7 + rlen])
                got_crc, = struct.unpack_from("<I", buf, 7 + rlen)
                del buf[:total]
                if crc32_ieee(body) != got_crc:
                    continue
                if rcmd == expected_cmd and rseq == (seq & 0xFFFF):
                    return bytes(body[5:])
        else:
            time.sleep(0.001)
    raise TimeoutError(f"Timeout waiting for resp cmd=0x{expected_cmd:02X} seq={seq}")


def _get_guard_dll():
    return getattr(sys, "_ks_guard_dll", None)


def _ecdh_generate_keypair():
    guard = _get_guard_dll()
    if guard is not None:
        while True:
            priv = os.urandom(32)
            pub = ctypes.create_string_buffer(64)
            if guard.ks_guard_ecdh_public(priv, pub) == 1:
                return priv, pub.raw
    from cryptography.hazmat.primitives.asymmetric import ec
    sk = ec.generate_private_key(ec.SECP256R1())
    priv = sk.private_numbers().private_value.to_bytes(32, "big")
    pn = sk.public_key().public_numbers()
    pub = pn.x.to_bytes(32, "big") + pn.y.to_bytes(32, "big")
    return priv, pub


def _ecdh_compute_shared(priv_be: bytes, peer_pub_xy: bytes) -> bytes:
    guard = _get_guard_dll()
    if guard is not None:
        out = ctypes.create_string_buffer(32)
        if guard.ks_guard_ecdh_shared(priv_be, peer_pub_xy, out) != 1:
            raise RuntimeError("Invalid peer key during secure handshake")
        return out.raw
    from cryptography.hazmat.primitives.asymmetric import ec
    sk = ec.derive_private_key(int.from_bytes(priv_be, "big"), ec.SECP256R1())
    pk = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), b"\x04" + peer_pub_xy)
    return sk.exchange(ec.ECDH(), pk)


def derive_ecdh_session_key(shared_x: bytes, uid12: bytes, salt: int,
                            q_pc: bytes, q_dev: bytes) -> bytes:
    h = hashlib.sha256()
    h.update(b"KSDH2")
    h.update(shared_x)
    h.update(uid12)
    h.update(struct.pack("<I", salt & 0xFFFFFFFF))
    h.update(q_pc)
    h.update(q_dev)
    return h.digest()


def parse_license_meta(lic_bytes: bytes) -> dict:
    if len(lic_bytes) != KS_LIC_LEN:
        raise ValueError("授权文件长度无效")
    magic, ver, flags = struct.unpack_from("<IHH", lic_bytes, 0)
    if magic != KS_LIC_MAGIC or ver != KS_LIC_VERSION:
        raise ValueError("授权文件格式无效")
    uid = lic_bytes[8:20]
    perms, issued_at = struct.unpack_from("<II", lic_bytes, 20)
    lic_id = lic_bytes[28:36]
    return {
        "uid_bytes": uid,
        "uid": uid.hex().upper(),
        "perms": perms,
        "flags": flags,
        "issued_at": issued_at,
        "license_id": lic_id.hex().upper(),
    }


def verify_license_bytes(lic_bytes: bytes, expected_uid_bytes: bytes = None) -> dict:
    meta = parse_license_meta(lic_bytes)
    uid_chk = expected_uid_bytes if expected_uid_bytes is not None else meta["uid_bytes"]
    if meta["uid_bytes"] != uid_chk:
        raise ValueError("授权文件与当前设备不匹配")
    guard = _get_guard_dll()
    if guard is not None:
        perms_out = ctypes.c_uint32(0)
        if guard.ks_guard_verify_license(lic_bytes, len(lic_bytes), uid_chk, ctypes.byref(perms_out)) != 1:
            raise ValueError("授权文件签名校验失败")
        meta["perms"] = perms_out.value
        return meta
    tools_dir = str(Path(__file__).resolve().parent)
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    import ks_sign_pubkey as kp
    from cryptography.hazmat.primitives import hashes
    from cryptography.hazmat.primitives.asymmetric import ec, utils
    pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), kp.KS_SIGN_PUBKEY_UNCOMPRESSED)
    r = int.from_bytes(lic_bytes[36:68], "big")
    s = int.from_bytes(lic_bytes[68:100], "big")
    try:
        pub.verify(utils.encode_dss_signature(r, s), lic_bytes[:KS_LIC_SIGNED_LEN], ec.ECDSA(hashes.SHA256()))
    except Exception:
        raise ValueError("授权文件签名校验失败")
    return meta


def find_license_for_uid(uid_hex: str):
    if not uid_hex:
        return None
    p = LICENSE_DIR / f"{uid_hex.upper()}.kslic"
    if p.is_file():
        return p
    if LICENSE_DIR.is_dir():
        for cand in LICENSE_DIR.glob("*.kslic"):
            try:
                m = parse_license_meta(cand.read_bytes())
                if m["uid"] == uid_hex.upper():
                    return cand
            except Exception:
                pass
    return None


def install_license_file(src_path: str, expected_uid_hex: str = "") -> dict:
    raw = Path(src_path).read_bytes()
    exp_uid = bytes.fromhex(expected_uid_hex) if expected_uid_hex else None
    meta = verify_license_bytes(raw, expected_uid_bytes=exp_uid)
    LICENSE_DIR.mkdir(parents=True, exist_ok=True)
    dst = LICENSE_DIR / f"{meta['uid']}.kslic"
    dst.write_bytes(raw)
    meta["path"] = str(dst)
    return meta


def list_installed_licenses() -> list:
    out = []
    if not LICENSE_DIR.is_dir():
        return out
    for p in sorted(LICENSE_DIR.glob("*.kslic")):
        try:
            m = verify_license_bytes(p.read_bytes())
            m["path"] = str(p)
            out.append(m)
        except Exception:
            pass
    return out


class KsSecureSession:
    def __init__(self, ser: WinSerial):
        self.ser = ser
        self.session_key = None
        self.salt = 0
        self.sec_seq = 0
        self.frame_seq = 0
        self.uid_bytes = b""
        self.uid_hex = ""
        self.unlocked = False
        self.perms = 0
        self.hello_info = None

    def handshake(self, timeout_s: float = 2.0) -> dict:
        self.frame_seq = (self.frame_seq + 1) & 0xFFFF
        d_pc, q_pc = _ecdh_generate_keypair()
        pl = xfer_raw(self.ser, KS_CMD_SEC_HELLO, self.frame_seq, q_pc, timeout_s=timeout_s)
        if len(pl) != KS_USB_HELLO_V2_RESP_LEN or pl[0] != KS_ST_OK:
            raise RuntimeError(f"SEC_HELLO v2 failed: len={len(pl)} hex={pl.hex()[:32]}")
        mode, fw_ver, sec_ver, salt = struct.unpack_from("<BBBI", pl, 1)
        if sec_ver != KS_USB_SEC_VER_ECDH:
            raise RuntimeError(f"Unsupported USB sec_ver={sec_ver} (expected {KS_USB_SEC_VER_ECDH})")
        uid = bytes(pl[8:20])
        q_dev = bytes(pl[20:84])
        shared_x = _ecdh_compute_shared(d_pc, q_dev)
        self.session_key = derive_ecdh_session_key(shared_x, uid, salt, q_pc, q_dev)
        self.salt = salt
        self.sec_seq = 0
        self.uid_bytes = uid
        self.uid_hex = uid.hex().upper()
        self.unlocked = False
        self.perms = 0
        self.hello_info = {
            "mode": mode,
            "mode_name": "APP" if mode == 1 else "BOOTLOADER",
            "stm_fw": fw_ver,
            "sec_ver": sec_ver,
            "salt": salt,
            "uid": self.uid_hex,
        }
        return self.hello_info

    def unlock(self, lic_bytes: bytes, timeout_s: float = 2.0) -> int:
        if len(lic_bytes) != KS_LIC_LEN:
            raise ValueError("Invalid .kslic license length")
        pl = self.xfer_enc(KS_CMD_SEC_UNLOCK, lic_bytes, timeout_s=timeout_s)
        if not pl or pl[0] != KS_ST_OK or len(pl) < 5:
            st = pl[0] if pl else -1
            raise RuntimeError(f"License unlock rejected: {KS_ST_NAMES.get(st, st)}")
        perms, = struct.unpack_from("<I", pl, 1)
        self.unlocked = True
        self.perms = perms
        return perms

    def try_auto_unlock(self, lic_path: str = "") -> bool:
        p = Path(lic_path) if lic_path else find_license_for_uid(self.uid_hex)
        if p is None or not p.is_file():
            return False
        lic = p.read_bytes()
        try:
            self.unlock(lic)
            return True
        except Exception:
            return False

    def provision_i2c(self, new_key: bytes = None, timeout_s: float = 6.0) -> bytes:
        if new_key is None:
            new_key = os.urandom(32)
        if len(new_key) != 32:
            raise ValueError("I2C key must be 32 bytes")
        pl = self.xfer_enc(KS_CMD_PROV_I2C_KEY, new_key, timeout_s=timeout_s)
        if not pl or pl[0] != KS_ST_OK:
            st = pl[0] if pl else -1
            sub = pl[1] if len(pl) > 1 else 0
            raise RuntimeError(f"PROV_I2C_KEY failed: {KS_ST_NAMES.get(st, st)} (sub={sub})")
        return new_key

    def xfer_enc(self, inner_cmd: int, inner_payload: bytes = b"", timeout_s: float = 2.0) -> bytes:
        if self.session_key is None:
            raise RuntimeError("Encrypted session not established")
        self.frame_seq = (self.frame_seq + 1) & 0xFFFF
        self.sec_seq = (self.sec_seq + 1) & 0xFFFFFFFF
        fseq = self.frame_seq
        sseq = self.sec_seq

        inner_plain = bytes([inner_cmd]) + inner_payload
        inner_len = len(inner_plain)
        aad = struct.pack("<BHHI", KS_CMD_SEC_ENVELOPE, fseq, inner_len, sseq)
        nonce = struct.pack("<III", KS_USB_DIR_PC_TO_DEV, self.salt, sseq)
        cipher, tag = chacha20_poly1305_encrypt(self.session_key, nonce, aad, inner_plain)
        outer_pl = struct.pack("<I", sseq) + cipher + tag

        resp_pl = xfer_raw(self.ser, KS_CMD_SEC_ENVELOPE, fseq, outer_pl, timeout_s=timeout_s)
        if len(resp_pl) == 1 and resp_pl[0] == KS_ST_ERR_AUTH:
            raise RuntimeError("Device rejected frame: ERR_AUTH")
        if len(resp_pl) < KS_USB_ENV_OVERHEAD + 1:
            raise RuntimeError(f"Malformed encrypted response len={len(resp_pl)}: {resp_pl.hex()}")

        r_sseq, = struct.unpack_from("<I", resp_pl, 0)
        if r_sseq != sseq:
            raise RuntimeError(f"Response sec_seq mismatch: got {r_sseq}, want {sseq}")
        r_inner_len = len(resp_pl) - KS_USB_ENV_OVERHEAD
        r_cipher = resp_pl[4:4 + r_inner_len]
        r_tag = resp_pl[4 + r_inner_len:]
        r_aad = struct.pack("<BHHI", KS_CMD_SEC_ENVELOPE | KS_RESP_FLAG, fseq, r_inner_len, r_sseq)
        r_nonce = struct.pack("<III", KS_USB_DIR_DEV_TO_PC, self.salt, r_sseq)
        plain = chacha20_poly1305_decrypt(self.session_key, r_nonce, r_aad, r_cipher, r_tag)
        if plain is None:
            raise RuntimeError("Response authentication tag mismatch!")
        if plain[0] != (inner_cmd | KS_RESP_FLAG):
            raise RuntimeError(f"Inner resp cmd mismatch: 0x{plain[0]:02X} != 0x{inner_cmd | KS_RESP_FLAG:02X}")
        return plain[1:]

    def ping(self, timeout_s: float = 1.2) -> dict:
        pl = self.xfer_enc(KS_CMD_PING, b"", timeout_s=timeout_s)
        if len(pl) < 9 or pl[0] != KS_ST_OK:
            raise RuntimeError(f"PING failed: {pl.hex()}")
        unlocked = pl[9] if len(pl) >= 11 else 0
        i2c_prov = pl[10] if len(pl) >= 11 else 0
        uid = bytes(pl[11:23]) if len(pl) >= KS_USB_PING_V2_RESP_LEN else self.uid_bytes
        return {
            "status": pl[0],
            "mode": pl[1],
            "mode_name": "APP" if pl[1] == 1 else "BOOTLOADER",
            "stm_fw": pl[2],
            "esp_online": pl[3],
            "esp_fw": pl[4],
            "max_chunk": struct.unpack_from("<H", pl, 5)[0],
            "app_max_kb": struct.unpack_from("<H", pl, 7)[0],
            "unlocked": unlocked,
            "i2c_prov": i2c_prov,
            "uid": uid.hex().upper(),
            "salt": self.salt,
        }

    def esp_status(self, timeout_s: float = 1.2) -> dict:
        pl = self.xfer_enc(KS_CMD_ESP_STATUS, b"", timeout_s=timeout_s)
        if len(pl) < 8 or pl[0] != KS_ST_OK:
            raise RuntimeError(f"ESP_STATUS failed: {pl.hex()}")
        part_idx = pl[7]
        return {
            "stm_state": pl[1],
            "esp_state": pl[2],
            "esp_err": pl[3],
            "ack_seq": struct.unpack_from("<H", pl, 4)[0],
            "esp_fw": pl[6],
            "part_idx": part_idx,
            "part_name": f"ota_{part_idx}" if part_idx in (0, 1) else f"unknown({part_idx})",
        }


def _com_port_num(port: str) -> int:
    m = re.search(r"(\d+)$", port)
    return int(m.group(1)) if m else 999


def find_candidate_com_ports():
    """Return (tier1_vid_pid_ports, tier2_all_other_ports) for active COM ports.

    Discovers the KS Photonics debug box strictly via upper/lower-board
    encrypted protocol handshake — never assumes a fixed COM port number.
    Tier 1 prioritizes active STM32 USB CDC (VID_0483&PID_5740) ports for fast
    connect; Tier 2 covers all other active non-Bluetooth serial ports (any
    driver such as USBSER, VCP, Silabser, etc.).
    """
    active = {}
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
            i = 0
            while True:
                try:
                    name, val, _ = winreg.EnumValue(key, i)
                    active[str(val)] = str(name)
                    i += 1
                except OSError:
                    break
    except OSError:
        return [], []

    vid_ports = []
    seen = set()
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Enum\USB\VID_0483&PID_5740") as root:
            i = 0
            while True:
                try:
                    inst = winreg.EnumKey(root, i)
                    i += 1
                    try:
                        with winreg.OpenKey(root, inst + r"\Device Parameters") as dp:
                            pn, _ = winreg.QueryValueEx(dp, "PortName")
                            pn = str(pn)
                            if pn in active and pn not in seen:
                                vid_ports.append(pn)
                                seen.add(pn)
                    except OSError:
                        pass
                except OSError:
                    break
    except OSError:
        pass

    def _fallback_rank(p: str):
        dev_u = active.get(p, "").upper()
        is_usb = 0 if ("USBSER" in dev_u or "VCP" in dev_u) else 1
        return (is_usb, _com_port_num(p))

    fallback_ports = [
        p for p, dev in active.items()
        if p not in seen and "BTHMODEM" not in dev.upper()
    ]
    vid_ports.sort(key=_com_port_num)
    fallback_ports.sort(key=_fallback_rank)
    return vid_ports, fallback_ports


def get_com_port_serial_map() -> dict:
    """Map active STM32 USB CDC PortName (e.g. 'COM22') to USB serial string."""
    serial_map = {}
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Enum\USB\VID_0483&PID_5740") as root:
            i = 0
            while True:
                try:
                    inst = winreg.EnumKey(root, i)
                    i += 1
                    try:
                        with winreg.OpenKey(root, inst + r"\Device Parameters") as dp:
                            pn, _ = winreg.QueryValueEx(dp, "PortName")
                            serial_map[str(pn)] = str(inst)
                    except OSError:
                        pass
                except OSError:
                    break
    except OSError:
        pass
    return serial_map


def wait_for_port_mode(port: str, want_mode: int, timeout_s: float = 12.0,
                       need_esp_online: bool = False, lic_path: str = ""):
    deadline = time.time() + timeout_s
    last_err = None
    while time.time() < deadline:
        tier1, tier2 = find_candidate_com_ports()
        ordered = []
        seen = set()
        if port:
            ordered.append(port)
            seen.add(port)
        for p in tier1 + tier2:
            if p not in seen:
                ordered.append(p)
                seen.add(p)

        for cand in ordered:
            if time.time() >= deadline:
                break
            try:
                with WinSerial(cand) as ser:
                    sess = KsSecureSession(ser)
                    sess.handshake(timeout_s=0.6)
                    sess.try_auto_unlock(lic_path)
                    info = sess.ping(timeout_s=0.6)
                    if info["mode"] == want_mode:
                        if not need_esp_online or info["esp_online"] == 1:
                            if want_mode == 1 and info.get("unlocked"):
                                try:
                                    info["esp_status"] = sess.esp_status(timeout_s=0.8)
                                except Exception:
                                    pass
                            info["port"] = cand
                            return info
            except Exception as e:
                last_err = e
        time.sleep(0.25)
    raise TimeoutError(f"Timed out waiting for mode={want_mode} (esp={need_esp_online}) (last_port={port}, last: {last_err})")


# ---------------------------------------------------------------------------
# High-level update routines
# ---------------------------------------------------------------------------
def _kssg_version(data: bytes) -> int:
    if len(data) > KS_KSSG_TRAILER_LEN_V2:
        magic, ver = struct.unpack_from("<IH", data, len(data) - KS_KSSG_TRAILER_LEN_V2)
        if magic == KS_KSSG_MAGIC and ver == 2:
            return 2
    if len(data) > KS_KSSG_TRAILER_LEN:
        magic, ver = struct.unpack_from("<IH", data, len(data) - KS_KSSG_TRAILER_LEN)
        if magic == KS_KSSG_MAGIC and ver == 1:
            return 1
    return 0


def _has_kssg_trailer(data: bytes) -> bool:
    return _kssg_version(data) in (1, 2)


def _verify_kssg_optional(data: bytes, expected_target: int, device_uid: bytes = None):
    ver = _kssg_version(data)
    if ver == 0:
        return 0
    guard = _get_guard_dll()
    if guard is not None:
        # Lightweight header check when guard DLL is loaded (full ECDSA done by device too)
        tlen = KS_KSSG_TRAILER_LEN_V2 if ver == 2 else KS_KSSG_TRAILER_LEN
        payload = data[:-tlen]
        tr = data[-tlen:]
        _magic, _v, tgt, _fw_ver, plen = struct.unpack_from("<IHHII", tr, 0)
        if tgt != expected_target or plen != len(payload):
            raise ValueError(f"Invalid KSSG trailer metadata (tgt={tgt}, plen={plen})")
        sha_off = 32 if ver == 2 else 16
        if hashlib.sha256(payload).digest() != tr[sha_off:sha_off + 32]:
            raise ValueError("KSSG payload SHA-256 mismatch")
        if ver == 2:
            tuid = tr[16:28]
            if any(tuid) and device_uid is not None and tuid != device_uid:
                raise ValueError("Firmware image is bound to a different device")
        sig_hdr = tr[:64] if ver == 2 else tr[:48]
        sig_rs = tr[64:128] if ver == 2 else tr[48:112]
        if guard.ks_guard_verify_sig(sig_hdr, len(sig_hdr), sig_rs) != 1:
            raise ValueError("KSSG signature invalid")
        return ver

    tools_dir = str(Path(__file__).resolve().parent)
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    import ks_sign_pubkey as kp
    from cryptography.hazmat.primitives import hashes
    from cryptography.hazmat.primitives.asymmetric import ec, utils

    tlen = KS_KSSG_TRAILER_LEN_V2 if ver == 2 else KS_KSSG_TRAILER_LEN
    payload = data[:-tlen]
    tr = data[-tlen:]
    magic, _v, tgt, _fw_ver, plen = struct.unpack_from("<IHHII", tr, 0)
    if magic != KS_KSSG_MAGIC or tgt != expected_target or plen != len(payload):
        raise ValueError(f"Invalid KSSG trailer metadata (tgt={tgt}, plen={plen})")
    if ver == 2:
        tuid = tr[16:28]
        if any(tuid) and device_uid is not None and tuid != device_uid:
            raise ValueError("Firmware image is bound to a different device")
        want_sha = tr[32:64]
        sig_hdr, sig_rs = tr[:64], tr[64:128]
    else:
        want_sha = tr[16:48]
        sig_hdr, sig_rs = tr[:48], tr[48:112]
    if hashlib.sha256(payload).digest() != want_sha:
        raise ValueError("KSSG payload SHA-256 mismatch")
    pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), kp.KS_SIGN_PUBKEY_UNCOMPRESSED)
    r = int.from_bytes(sig_rs[:32], "big")
    s = int.from_bytes(sig_rs[32:], "big")
    pub.verify(utils.encode_dss_signature(r, s), sig_hdr, ec.ECDSA(hashes.SHA256()))
    return ver


def do_flash_stm32(port: str, app_bytes: bytes, fw_ver: int, lic_path: str = ""):
    if len(app_bytes) == 0 or len(app_bytes) > KS_APP_MAX_SIZE:
        raise ValueError(f"Invalid app binary size: {len(app_bytes)} (max {KS_APP_MAX_SIZE})")
    if _has_kssg_trailer(app_bytes):
        ver = _verify_kssg_optional(app_bytes, 1)
        print(f"[STM32] KSSG v{ver} ECDSA-P256 trailer pre-verified.")
    app_crc = crc32_ieee(app_bytes)
    t_start = time.time()

    print(f"[STM32] Encrypted USB update on {port}: {len(app_bytes)} B, CRC32=0x{app_crc:08X}, fw=0x{fw_ver:02X}")

    with WinSerial(port) as ser:
        sess = KsSecureSession(ser)
        hi = sess.handshake()
        if not sess.try_auto_unlock(lic_path):
            raise RuntimeError(f"Device {sess.uid_hex} is locked; import matching .kslic license first")
        info = sess.ping()
        print(f"[STM32] Connected (UID={sess.uid_hex}, salt=0x{hi['salt']:08X}): mode={info['mode_name']} fw=0x{info['stm_fw']:02X}")
        if info["mode"] != 0:
            print("[STM32] Requesting encrypted ENTER_BL...")
            pl = sess.xfer_enc(KS_CMD_STM_ENTER_BL, b"", timeout_s=1.2)
            if not pl or pl[0] != KS_ST_OK:
                raise RuntimeError(f"ENTER_BL failed: {pl.hex()}")

    time.sleep(0.9)
    bl_info = wait_for_port_mode(port, want_mode=0, timeout_s=12.0, lic_path=lic_path)
    bl_port = bl_info.get("port", port)
    print(f"[STM32] Bootloader ready on {bl_port}: fw=0x{bl_info['stm_fw']:02X} max_chunk={bl_info['max_chunk']}B")
    chunk_sz = min(KS_MAX_CHUNK, bl_info["max_chunk"]) & ~7

    with WinSerial(bl_port) as ser:
        sess = KsSecureSession(ser)
        hi = sess.handshake()
        if not sess.try_auto_unlock(lic_path):
            raise RuntimeError(f"Bootloader {sess.uid_hex} is locked; missing matching .kslic")
        print(f"[STM32] BL session unlocked (salt=0x{hi['salt']:08X}). Erasing metadata & app pages...")
        pl = sess.xfer_enc(KS_CMD_STM_BEGIN, struct.pack("<III", len(app_bytes), app_crc, fw_ver), timeout_s=6.0)
        if not pl or pl[0] != KS_ST_OK:
            st = pl[0] if pl else -1
            raise RuntimeError(f"STM_BEGIN failed: {KS_ST_NAMES.get(st, st)}")

        off = 0
        last_pct = -1
        while off < len(app_bytes):
            chunk = app_bytes[off:off + chunk_sz]
            payload = struct.pack("<I", off) + chunk
            pl = sess.xfer_enc(KS_CMD_STM_WRITE, payload, timeout_s=2.5)
            if len(pl) < 5 or pl[0] != KS_ST_OK:
                st = pl[0] if pl else -1
                raise RuntimeError(f"STM_WRITE failed @ 0x{off:X}: {KS_ST_NAMES.get(st, st)}")
            off, = struct.unpack_from("<I", pl, 1)
            pct = (off * 100) // len(app_bytes)
            if pct >= last_pct + 10 or off == len(app_bytes):
                print(f"  Programming: {off}/{len(app_bytes)} B ({pct}%)")
                last_pct = pct

        print("[STM32] Committing & verifying full-image CRC32...")
        pl = sess.xfer_enc(KS_CMD_STM_COMMIT, b"", timeout_s=4.0)
        if len(pl) < 5 or pl[0] != KS_ST_OK:
            st = pl[0] if pl else -1
            calc = struct.unpack_from("<I", pl, 1)[0] if len(pl) >= 5 else 0
            raise RuntimeError(f"STM_COMMIT failed: {KS_ST_NAMES.get(st, st)} calc_crc=0x{calc:08X}")
        calc_crc, = struct.unpack_from("<I", pl, 1)
        print(f"[STM32] COMMIT OK (device CRC32=0x{calc_crc:08X}), rebooting into APP...")

    time.sleep(0.9)
    app_info = wait_for_port_mode(bl_port, want_mode=1, timeout_s=12.0, lic_path=lic_path)
    elapsed = time.time() - t_start
    print(f"[STM32] SUCCESS on {app_info.get('port', bl_port)} in {elapsed:.2f}s! mode={app_info['mode_name']} fw=0x{app_info['stm_fw']:02X} "
          f"esp_online={app_info['esp_online']}")
    return app_info


def do_flash_esp32(port: str, esp_bytes: bytes, force_raw: bool = False, lic_path: str = ""):
    if len(esp_bytes) < 4096 or len(esp_bytes) > 0x200000:
        raise ValueError(f"Invalid ESP32 binary size: {len(esp_bytes)}")
    kver = _kssg_version(esp_bytes)
    t_start = time.time()

    with WinSerial(port) as ser:
        sess = KsSecureSession(ser)
        hi = sess.handshake()
        if not sess.try_auto_unlock(lic_path):
            raise RuntimeError(f"Device {sess.uid_hex} is locked; import matching .kslic license first")
        info = sess.ping()
        if info["mode"] != 1:
            raise RuntimeError("STM32 must be in APP mode to update ESP32")
        if info["esp_online"] != 1:
            raise RuntimeError("ESP32-S3 is not online over I2C")
        before_st = sess.esp_status()
        esp_fw_cur = before_st["esp_fw"]

        ota_flags = 0
        tx_bytes = esp_bytes
        if force_raw:
            ota_flags = KS_ESP_OTA_FLAG_SIGNED_V2 if kver == 2 else (KS_ESP_OTA_FLAG_SIGNED if kver == 1 else 0)
            print(f"[ESP32] RAW mode: kver={kver}, flags={ota_flags}, size={len(tx_bytes)} B")
        elif esp_fw_cur >= 0x15:
            if kver not in (1, 2):
                raise ValueError("ESP32 fw >= 0x15 requires a KSSG-signed binary")
            _verify_kssg_optional(esp_bytes, 2, device_uid=sess.uid_bytes)
            ota_flags = KS_ESP_OTA_FLAG_SIGNED_V2 if kver == 2 else KS_ESP_OTA_FLAG_SIGNED
            print(f"[ESP32] KSSG v{kver} ECDSA-P256 trailer pre-verified (flags={ota_flags}).")
        elif esp_fw_cur >= 0x14:
            if kver == 1:
                _verify_kssg_optional(esp_bytes, 2)
                ota_flags = KS_ESP_OTA_FLAG_SIGNED
                print("[ESP32] KSSG v1 bootstrap for ESP_FW=0x14 (flags=1).")
            else:
                raise ValueError("ESP32 fw=0x14 bootstrap requires a KSSG v1 (--v1) signed binary")
        else:
            if kver in (1, 2):
                _verify_kssg_optional(esp_bytes, 2)
                tlen = KS_KSSG_TRAILER_LEN_V2 if kver == 2 else KS_KSSG_TRAILER_LEN
                tx_bytes = esp_bytes[:-tlen]
                print(f"[ESP32] Bootstrap mode (ESP_FW=0x{esp_fw_cur:02X} < 0x14): verified & stripped KSSG trailer.")

        sha256 = hashlib.sha256(tx_bytes).digest()
        total_sz = len(tx_bytes)
        print(f"[ESP32] Encrypted USB->I2C OTA on {port}: {total_sz} B ({total_sz / 1024:.1f} KB), "
              f"flags={ota_flags}, SHA256={sha256.hex()[:16]}...")
        print(f"[ESP32] Connected (salt=0x{hi['salt']:08X}): STM_FW=0x{info['stm_fw']:02X} "
              f"ESP_FW=0x{esp_fw_cur:02X} PART={before_st['part_name']}")

        print(f"[ESP32] Sending ESP_BEGIN (flags={ota_flags}, SHA-256)...")
        begin_pl = struct.pack("<IB", total_sz, ota_flags) + sha256
        pl = sess.xfer_enc(KS_CMD_ESP_BEGIN, begin_pl, timeout_s=10.0)
        if not pl or pl[0] != KS_ST_OK:
            st = pl[0] if pl else -1
            sub = pl[1] if len(pl) > 1 else 0
            raise RuntimeError(f"ESP_BEGIN failed: {KS_ST_NAMES.get(st, st)} (sub={sub})")

        off = 0
        cseq = 0
        last_pct = -1
        t_data = time.time()
        try:
            while off < total_sz:
                chunk = tx_bytes[off:off + KS_MAX_CHUNK]
                chunk_pl = struct.pack("<H", cseq & 0xFFFF) + chunk
                pl = sess.xfer_enc(KS_CMD_ESP_CHUNK, chunk_pl, timeout_s=6.0)
                if len(pl) < 3 or pl[0] != KS_ST_OK:
                    st = pl[0] if pl else -1
                    sub = pl[1] if len(pl) > 1 else 0
                    raise RuntimeError(f"ESP_CHUNK {cseq} failed: {KS_ST_NAMES.get(st, st)} (sub={sub})")
                off += len(chunk)
                cseq += 1
                pct = (off * 100) // total_sz
                if pct >= last_pct + 5 or off == total_sz:
                    dt = max(0.001, time.time() - t_data)
                    kbps = (off / 1024.0) / dt
                    eta = (total_sz - off) / 1024.0 / max(0.1, kbps)
                    print(f"  Streaming: {off // 1024}/{total_sz // 1024} KB ({pct}%) | {kbps:.1f} KB/s | ETA {eta:.1f}s")
                    last_pct = pct

            print("[ESP32] Sending ESP_COMMIT (SHA-256 + ECDSA verify + swap boot partition)...")
            pl = sess.xfer_enc(KS_CMD_ESP_COMMIT, b"", timeout_s=10.0)
            if not pl or pl[0] != KS_ST_OK:
                st = pl[0] if pl else -1
                sub = pl[1] if len(pl) > 1 else 0
                raise RuntimeError(f"ESP_COMMIT failed: {KS_ST_NAMES.get(st, st)} (sub={sub})")
        except Exception:
            try:
                sess.xfer_enc(KS_CMD_ESP_ABORT, b"", timeout_s=1.0)
            except Exception:
                pass
            raise

    print("[ESP32] Waiting for ESP32-S3 reboot & I2C re-handshake...")
    time.sleep(2.5)
    after_info = wait_for_port_mode(port, want_mode=1, timeout_s=18.0, need_esp_online=True, lic_path=lic_path)
    after_st = after_info.get("esp_status", {})
    elapsed = time.time() - t_start
    print(f"[ESP32] SUCCESS in {elapsed:.2f}s! PART: {before_st['part_name']} -> {after_st.get('part_name', '?')} "
          f"(ESP_FW=0x{after_st.get('esp_fw', 0):02X})")
    return after_info


# ---------------------------------------------------------------------------
# CLI commands
# ---------------------------------------------------------------------------
def cmd_combine(args):
    bl = Path(args.bl).read_bytes()
    app = Path(args.app).read_bytes()
    fw_ver = int(args.fw_ver, 0)
    if len(bl) > KS_BL_SIZE:
        raise ValueError(f"Bootloader too large: {len(bl)} > {KS_BL_SIZE}")
    if len(app) == 0 or len(app) > KS_APP_MAX_SIZE:
        raise ValueError(f"App size invalid: {len(app)} (max {KS_APP_MAX_SIZE})")

    app_crc = crc32_ieee(app)
    meta_hdr = struct.pack("<IIIIIII", KS_META_MAGIC, len(app), app_crc, fw_ver, 0, 0xFFFFFFFF, 0xFFFFFFFF)
    meta_crc = crc32_ieee(meta_hdr)
    meta = meta_hdr + struct.pack("<I", meta_crc)

    full = bytearray([0xFF] * KS_FULL_SIZE)
    full[0:len(bl)] = bl
    full[KS_BL_SIZE:KS_BL_SIZE + len(app)] = app
    full[KS_META_OFFSET:KS_META_OFFSET + len(meta)] = meta

    Path(args.out).write_bytes(full)
    print(f"Combined {args.out}: {len(full)} B | BL={len(bl)} B | APP={len(app)} B (CRC32=0x{app_crc:08X}, fw=0x{fw_ver:02X})")


def cmd_info(args):
    with WinSerial(args.port) as ser:
        sess = KsSecureSession(ser)
        hi = sess.handshake(timeout_s=2.0)
        sess.try_auto_unlock(args.lic)
        info = sess.ping(timeout_s=1.5)
        extra = ""
        if info["mode"] == 1 and info["unlocked"]:
            es = sess.esp_status(timeout_s=1.5)
            extra = (f" ESP_ONLINE={info['esp_online']} ESP_FW=0x{es['esp_fw']:02X} "
                     f"ESP_PART={es['part_name']} OTA_ST={LOWER_ESP_OTA_STM_NAMES.get(es['stm_state'], es['stm_state'])}/"
                     f"{LOWER_ESP_OTA_ESP_NAMES.get(es['esp_state'], es['esp_state'])}")
    print(f"PORT={args.port} SEC=ECDH-P256(v{hi['sec_ver']},salt=0x{hi['salt']:08X}) "
          f"UID={info['uid']} UNLOCKED={info['unlocked']} I2C_PROV={info['i2c_prov']} "
          f"MODE={info['mode_name']} STM_FW=0x{info['stm_fw']:02X} "
          f"MAX_CHUNK={info['max_chunk']}B APP_MAX={info['app_max_kb']}KB{extra}")


def cmd_test_auth(args):
    with WinSerial(args.port) as ser:
        pl = xfer_raw(ser, KS_CMD_PING, 1, b"", timeout_s=1.2)
        if not pl or pl[0] != KS_ST_ERR_AUTH:
            raise RuntimeError(f"SECURITY FAIL: plaintext PING was NOT rejected with ERR_AUTH (got {pl.hex()})")
        print(f"PASS: plaintext KS_CMD_PING rejected with {KS_ST_NAMES[pl[0]]} ({pl[0]})")

        sess = KsSecureSession(ser)
        hi = sess.handshake(timeout_s=2.0)
        locked_info = sess.ping(timeout_s=1.5)
        print(f"PASS: ECDH v2 handshake ok (UID={locked_info['uid']}, unlocked={locked_info['unlocked']}, salt=0x{hi['salt']:08X})")
        r_snap = sess.xfer_enc(0x30, b"", timeout_s=1.0)
        if not r_snap or r_snap[0] != KS_ST_ERR_AUTH:
            raise RuntimeError(f"SECURITY FAIL: locked LIVE_SNAPSHOT not rejected: {r_snap.hex()}")
        print("PASS: locked LIVE_SNAPSHOT rejected with ERR_AUTH")
        if sess.try_auto_unlock(args.lic):
            r_ok = sess.xfer_enc(0x30, b"", timeout_s=1.0)
            if not r_ok or r_ok[0] != 0:
                raise RuntimeError(f"Unlocked LIVE_SNAPSHOT failed: {r_ok.hex()}")
            print(f"PASS: .kslic unlocked (perms=0x{sess.perms:02X}), LIVE_SNAPSHOT ok len={len(r_ok)}")


def cmd_provision_i2c(args):
    with WinSerial(args.port) as ser:
        sess = KsSecureSession(ser)
        sess.handshake(timeout_s=2.0)
        if not sess.try_auto_unlock(args.lic):
            raise RuntimeError(f"Device {sess.uid_hex} is locked; pass --lic <file.kslic>")
        info = sess.ping(timeout_s=1.5)
        key = bytes.fromhex(args.key) if args.key else os.urandom(32)
        print(f"[PROV] Provisioning unique per-device I2C key for UID={info['uid']} (esp_online={info['esp_online']})...")
        sess.provision_i2c(key, timeout_s=6.0)
        print("[PROV] Committed to ESP32 NVS & STM32 Page 62! Rebooting STM32 to verify...")
        sess.xfer_enc(KS_CMD_STM_REBOOT, b"", timeout_s=1.5)
    time.sleep(1.5)
    after = wait_for_port_mode(args.port, want_mode=1, timeout_s=12.0, need_esp_online=True, lic_path=args.lic)
    es = after.get("esp_status", {})
    print(f"[PROV] SUCCESS! UID={after['uid']} I2C_PROV={after['i2c_prov']} "
          f"ESP_ONLINE={after['esp_online']} ESP_FW=0x{es.get('esp_fw', 0):02X}")


def cmd_flash_stm32(args):
    app = Path(args.bin).read_bytes()
    fw_ver = int(args.fw_ver, 0)
    do_flash_stm32(args.port, app, fw_ver, lic_path=args.lic)


def cmd_flash_esp32(args):
    esp = Path(args.bin).read_bytes()
    do_flash_esp32(args.port, esp, force_raw=args.raw, lic_path=args.lic)


def cmd_pack(args):
    manifest = {
        "format": "kspkg-v1",
        "created_at": int(time.time()),
        "components": {},
    }
    with zipfile.ZipFile(args.out, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        if args.esp32:
            b = Path(args.esp32).read_bytes()
            zf.writestr("esp32.bin", b)
            manifest["components"]["esp32"] = {
                "file": "esp32.bin",
                "size": len(b),
                "sha256": hashlib.sha256(b).hexdigest(),
                "fw_ver": int(args.esp32_ver, 0),
            }
        if args.stm32:
            b = Path(args.stm32).read_bytes()
            zf.writestr("stm32.bin", b)
            manifest["components"]["stm32"] = {
                "file": "stm32.bin",
                "size": len(b),
                "sha256": hashlib.sha256(b).hexdigest(),
                "crc32": f"0x{crc32_ieee(b):08X}",
                "fw_ver": int(args.stm32_ver, 0),
            }
        zf.writestr("manifest.json", json.dumps(manifest, indent=2))
    sz = Path(args.out).stat().st_size
    print(f"Packed {args.out}: {sz} B | components={list(manifest['components'].keys())}")


def cmd_flash_pkg(args):
    with zipfile.ZipFile(args.pkg, "r") as zf:
        manifest = json.loads(zf.read("manifest.json").decode("utf-8"))
        comps = manifest["components"]
        # Always update ESP32 FIRST while STM32 bridge is running, then STM32
        if "esp32" in comps:
            meta = comps["esp32"]
            esp_bytes = zf.read(meta["file"])
            got = hashlib.sha256(esp_bytes).hexdigest()
            if got != meta["sha256"]:
                raise RuntimeError("esp32.bin SHA-256 mismatch in package!")
            do_flash_esp32(args.port, esp_bytes)
        if "stm32" in comps:
            meta = comps["stm32"]
            stm_bytes = zf.read(meta["file"])
            got = hashlib.sha256(stm_bytes).hexdigest()
            if got != meta["sha256"]:
                raise RuntimeError("stm32.bin SHA-256 mismatch in package!")
            do_flash_stm32(args.port, stm_bytes, int(meta["fw_ver"]))
    print("PACKAGE UPDATE COMPLETE!")


def main():
    crypto_self_test()

    p = argparse.ArgumentParser(description="KS Photonics Debug Box Encrypted USB CDC Updater")
    sub = p.add_subparsers(dest="cmd", required=True)

    pc = sub.add_parser("combine")
    pc.add_argument("--bl", required=True)
    pc.add_argument("--app", required=True)
    pc.add_argument("--fw-ver", default="0x2A")
    pc.add_argument("--out", required=True)
    pc.set_defaults(func=cmd_combine)

    pi = sub.add_parser("info")
    pi.add_argument("--port", default="COM22")
    pi.add_argument("--lic", default="")
    pi.set_defaults(func=cmd_info)

    pt = sub.add_parser("test-auth")
    pt.add_argument("--port", default="COM22")
    pt.add_argument("--lic", default="")
    pt.set_defaults(func=cmd_test_auth)

    pp = sub.add_parser("provision-i2c")
    pp.add_argument("--port", default="COM22")
    pp.add_argument("--lic", default="")
    pp.add_argument("--key", default="", help="Optional 64-hex key (random if omitted)")
    pp.set_defaults(func=cmd_provision_i2c)

    pf = sub.add_parser("flash-stm32")
    pf.add_argument("--port", default="COM22")
    pf.add_argument("--bin", required=True)
    pf.add_argument("--fw-ver", default="0x31")
    pf.add_argument("--lic", default="")
    pf.set_defaults(func=cmd_flash_stm32)

    pe = sub.add_parser("flash-esp32")
    pe.add_argument("--port", default="COM22")
    pe.add_argument("--bin", required=True)
    pe.add_argument("--lic", default="")
    pe.add_argument("--raw", action="store_true", help="Send binary unmodified (for negative tests)")
    pe.set_defaults(func=cmd_flash_esp32)

    pk = sub.add_parser("pack")
    pk.add_argument("--stm32", default=None)
    pk.add_argument("--stm32-ver", default="0x2A")
    pk.add_argument("--esp32", default=None)
    pk.add_argument("--esp32-ver", default="0x10")
    pk.add_argument("--out", required=True)
    pk.set_defaults(func=cmd_pack)

    pfp = sub.add_parser("flash-pkg")
    pfp.add_argument("--port", default="COM22")
    pfp.add_argument("--pkg", required=True)
    pfp.set_defaults(func=cmd_flash_pkg)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()

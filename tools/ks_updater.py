#!/usr/bin/env python3
"""
KS Photonics Debug Box — Unified USB CDC Firmware Updater (Phase 1: STM32G431).

Pure Python standard library using Win32 kernel32 serial I/O (no pyserial needed).
Commands:
  combine      --bl <bl.bin> --app <app.bin> --fw-ver 0x29 --out <full_128k.bin>
  info         --port COM22
  flash-stm32  --port COM22 --bin <app.bin> [--fw-ver 0x29]
"""
import argparse
import ctypes
import ctypes.wintypes as wt
import struct
import sys
import time
import zlib
from pathlib import Path

KS_BL_SIZE = 0x4000
KS_APP_BASE = 0x08004000
KS_APP_MAX_SIZE = 0x1B800
KS_META_OFFSET = 0x1F800
KS_FULL_SIZE = 0x20000
KS_META_MAGIC = 0x4B534150

KS_SYNC0 = 0xAA
KS_SYNC1 = 0x55
KS_RESP_FLAG = 0x80
KS_MAX_CHUNK = 512

KS_CMD_PING = 0x01
KS_CMD_STM_ENTER_BL = 0x10
KS_CMD_STM_BEGIN = 0x11
KS_CMD_STM_WRITE = 0x12
KS_CMD_STM_COMMIT = 0x13
KS_CMD_STM_REBOOT = 0x14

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
}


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
            # fBinary=1, DTR_CONTROL_DISABLE (0) so app doesn't flood CSV before PING
            dcb.flags = (dcb.flags & ~0x3030) | 0x0001
            if not _k32.SetCommState(h, ctypes.byref(dcb)):
                raise OSError(f"SetCommState failed, WinError={ctypes.get_last_error()}")
            to = _COMMTIMEOUTS(0xFFFFFFFF, 0, 10, 0, 500)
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
# Protocol helpers
# ---------------------------------------------------------------------------
def crc32_ieee(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    hdr = struct.pack("<BHH", cmd, seq & 0xFFFF, len(payload))
    crc = crc32_ieee(hdr + payload)
    return bytes([KS_SYNC0, KS_SYNC1]) + hdr + payload + struct.pack("<I", crc)


def xfer(ser: WinSerial, cmd: int, seq: int, payload: bytes = b"", timeout_s: float = 2.0):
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
            time.sleep(0.002)
    raise TimeoutError(f"Timeout waiting for resp cmd=0x{expected_cmd:02X} seq={seq}")


def ping(ser: WinSerial, seq: int = 1, timeout_s: float = 1.0):
    pl = xfer(ser, KS_CMD_PING, seq, b"", timeout_s=timeout_s)
    if len(pl) < 9 or pl[0] != 0:
        raise RuntimeError(f"PING failed: {pl.hex()}")
    return {
        "status": pl[0],
        "mode": pl[1],
        "mode_name": "APP" if pl[1] == 1 else "BOOTLOADER",
        "stm_fw": pl[2],
        "esp_online": pl[3],
        "esp_fw": pl[4],
        "max_chunk": struct.unpack_from("<H", pl, 5)[0],
        "app_max_kb": struct.unpack_from("<H", pl, 7)[0],
    }


def wait_for_port_mode(port: str, want_mode: int, timeout_s: float = 10.0):
    deadline = time.time() + timeout_s
    last_err = None
    while time.time() < deadline:
        try:
            with WinSerial(port) as ser:
                info = ping(ser, seq=1, timeout_s=0.6)
                if info["mode"] == want_mode:
                    return info
        except Exception as e:
            last_err = e
        time.sleep(0.25)
    raise TimeoutError(f"Timed out waiting for mode={want_mode} on {port} (last: {last_err})")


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
        info = ping(ser, seq=1, timeout_s=1.2)
    print(f"PORT={args.port} MODE={info['mode_name']} STM_FW=0x{info['stm_fw']:02X} "
          f"MAX_CHUNK={info['max_chunk']}B APP_MAX={info['app_max_kb']}KB")


def cmd_flash_stm32(args):
    app = Path(args.bin).read_bytes()
    fw_ver = int(args.fw_ver, 0)
    if len(app) == 0 or len(app) > KS_APP_MAX_SIZE:
        raise ValueError(f"Invalid app binary size: {len(app)} (max {KS_APP_MAX_SIZE})")
    app_crc = crc32_ieee(app)
    t_start = time.time()

    print(f"Updating STM32 over {args.port}: {len(app)} B, CRC32=0x{app_crc:08X}, fw=0x{fw_ver:02X}")

    # Step 1: Ensure device is in Bootloader mode
    with WinSerial(args.port) as ser:
        info = ping(ser, seq=1, timeout_s=1.2)
        print(f"Connected: mode={info['mode_name']} fw=0x{info['stm_fw']:02X}")
        if info["mode"] != 0:
            print("Requesting ENTER_BL...")
            pl = xfer(ser, KS_CMD_STM_ENTER_BL, seq=2, timeout_s=1.0)
            if not pl or pl[0] != 0:
                raise RuntimeError(f"ENTER_BL failed: {pl.hex()}")

    time.sleep(0.9)
    info = wait_for_port_mode(args.port, want_mode=0, timeout_s=10.0)
    print(f"Bootloader ready: fw=0x{info['stm_fw']:02X} max_chunk={info['max_chunk']}B")
    chunk_sz = min(KS_MAX_CHUNK, info["max_chunk"]) & ~7

    # Step 2: Erase & program over USB CDC
    with WinSerial(args.port) as ser:
        seq = 10
        print("Erasing metadata & app pages...")
        pl = xfer(ser, KS_CMD_STM_BEGIN, seq, struct.pack("<III", len(app), app_crc, fw_ver), timeout_s=6.0)
        seq += 1
        if not pl or pl[0] != 0:
            st = pl[0] if pl else -1
            raise RuntimeError(f"STM_BEGIN failed: {KS_ST_NAMES.get(st, st)}")

        off = 0
        last_pct = -1
        while off < len(app):
            chunk = app[off:off + chunk_sz]
            payload = struct.pack("<I", off) + chunk
            for attempt in range(3):
                try:
                    pl = xfer(ser, KS_CMD_STM_WRITE, seq, payload, timeout_s=2.0)
                    seq += 1
                    break
                except TimeoutError:
                    if attempt == 2:
                        raise
            if len(pl) < 5 or pl[0] != 0:
                st = pl[0] if pl else -1
                raise RuntimeError(f"STM_WRITE failed @ 0x{off:X}: {KS_ST_NAMES.get(st, st)}")
            next_off, = struct.unpack_from("<I", pl, 1)
            off = next_off
            pct = (off * 100) // len(app)
            if pct >= last_pct + 10 or off == len(app):
                print(f"  Programming: {off}/{len(app)} B ({pct}%)")
                last_pct = pct

        print("Committing & verifying full-image CRC32...")
        pl = xfer(ser, KS_CMD_STM_COMMIT, seq, b"", timeout_s=4.0)
        if len(pl) < 5 or pl[0] != 0:
            st = pl[0] if pl else -1
            calc = struct.unpack_from("<I", pl, 1)[0] if len(pl) >= 5 else 0
            raise RuntimeError(f"STM_COMMIT failed: {KS_ST_NAMES.get(st, st)} calc_crc=0x{calc:08X}")
        calc_crc, = struct.unpack_from("<I", pl, 1)
        print(f"COMMIT OK (device CRC32=0x{calc_crc:08X}), rebooting into APP...")

    time.sleep(0.9)
    app_info = wait_for_port_mode(args.port, want_mode=1, timeout_s=10.0)
    elapsed = time.time() - t_start
    print(f"SUCCESS in {elapsed:.2f}s! Running mode={app_info['mode_name']} fw=0x{app_info['stm_fw']:02X}")


def main():
    p = argparse.ArgumentParser(description="KS Photonics Debug Box USB CDC Updater")
    sub = p.add_subparsers(dest="cmd", required=True)

    pc = sub.add_parser("combine")
    pc.add_argument("--bl", required=True)
    pc.add_argument("--app", required=True)
    pc.add_argument("--fw-ver", default="0x29")
    pc.add_argument("--out", required=True)
    pc.set_defaults(func=cmd_combine)

    pi = sub.add_parser("info")
    pi.add_argument("--port", default="COM22")
    pi.set_defaults(func=cmd_info)

    pf = sub.add_parser("flash-stm32")
    pf.add_argument("--port", default="COM22")
    pf.add_argument("--bin", required=True)
    pf.add_argument("--fw-ver", default="0x29")
    pf.set_defaults(func=cmd_flash_stm32)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()

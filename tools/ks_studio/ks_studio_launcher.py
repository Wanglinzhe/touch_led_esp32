#!/usr/bin/env python3
"""
KS Photonics Studio — Hardened Native Launcher.

1. Loads native ks_guard.dll and verifies the ECDSA-P256 signed ks_integrity.json
   manifest plus SHA-256 of every deployed file. Exits with code 77 on tamper.
2. Decrypts ks_app.ksc (RFC 8439 ChaCha20-Poly1305) entirely in RAM via
   ks_guard.dll and installs an in-memory import hook for application modules.
"""
import ctypes
import importlib.abc
import importlib.machinery
import marshal
import struct
import sys
import types
from pathlib import Path

EXIT_TAMPER = 77
PROTECTED_MODS = ("ks_sign_pubkey", "ks_updater", "ks_studio_server", "ks_studio_app")


def _app_dir() -> Path:
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def _load_guard(app_dir: Path):
    candidates = [app_dir / "ks_guard.dll"]
    meipass = getattr(sys, "_MEIPASS", None)
    if meipass:
        candidates.append(Path(meipass) / "ks_guard.dll")
    for p in candidates:
        if p.exists():
            dll = ctypes.CDLL(str(p))
            dll.ks_guard_verify_dir.argtypes = [ctypes.c_char_p]
            dll.ks_guard_verify_dir.restype = ctypes.c_int
            dll.ks_guard_decrypt_ksc.argtypes = [
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.POINTER(ctypes.c_size_t),
            ]
            dll.ks_guard_decrypt_ksc.restype = ctypes.c_int
            dll.ks_guard_verify_sig.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p]
            dll.ks_guard_verify_sig.restype = ctypes.c_int
            dll.ks_guard_ecdh_public.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
            dll.ks_guard_ecdh_public.restype = ctypes.c_int
            dll.ks_guard_ecdh_shared.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p]
            dll.ks_guard_ecdh_shared.restype = ctypes.c_int
            dll.ks_guard_verify_license.argtypes = [
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint32),
            ]
            dll.ks_guard_verify_license.restype = ctypes.c_int
            return dll
    return None


def _unpack_ksc_plain(plain: bytes) -> dict:
    # Header already stripped: repeated [name_len u16][name_utf8][code_len u32][marshaled_code]
    off = 0
    mods = {}
    while off < len(plain):
        if off + 2 > len(plain):
            raise ValueError("Truncated KSC entry")
        nlen, = struct.unpack_from("<H", plain, off)
        off += 2
        if off + nlen + 4 > len(plain):
            raise ValueError("Truncated KSC entry name")
        name = plain[off:off + nlen].decode("utf-8")
        off += nlen
        clen, = struct.unpack_from("<I", plain, off)
        off += 4
        if off + clen > len(plain):
            raise ValueError("Truncated KSC entry code")
        mods[name] = marshal.loads(plain[off:off + clen])
        off += clen
    return mods


class _MemoryModuleLoader(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def __init__(self, code_map: dict, virtual_base: Path):
        self.code_map = code_map
        self.virtual_base = virtual_base

    def find_spec(self, fullname, path, target=None):
        if fullname in self.code_map:
            return importlib.machinery.ModuleSpec(fullname, self)
        return None

    def create_module(self, spec):
        return None

    def exec_module(self, module: types.ModuleType):
        code = self.code_map[module.__name__]
        module.__file__ = str(self.virtual_base / f"{module.__name__}.ksc")
        exec(code, module.__dict__)


def _fail_tamper():
    sys.exit(EXIT_TAMPER)


def main():
    app_dir = _app_dir()
    guard = _load_guard(app_dir)
    if guard is None:
        _fail_tamper()

    # 1. Verify signed directory manifest & every file hash via native C DLL
    dir_bytes = str(app_dir).encode("mbcs")
    if guard.ks_guard_verify_dir(dir_bytes) != 1:
        _fail_tamper()

    # 2. Decrypt encrypted Python bytecode container entirely in RAM
    ksc_path = app_dir / "ks_app.ksc"
    if not ksc_path.exists():
        _fail_tamper()
    enc = ksc_path.read_bytes()
    if len(enc) < 40:
        _fail_tamper()
    out_buf = ctypes.create_string_buffer(len(enc))
    out_len = ctypes.c_size_t(0)
    if guard.ks_guard_decrypt_ksc(enc, len(enc), out_buf, len(enc), ctypes.byref(out_len)) != 1:
        _fail_tamper()

    try:
        code_map = _unpack_ksc_plain(out_buf.raw[:out_len.value])
    except Exception:
        _fail_tamper()

    for req in PROTECTED_MODS:
        if req not in code_map:
            _fail_tamper()

    # Expose verified native guard handle to in-memory modules
    sys._ks_guard_dll = guard  # type: ignore[attr-defined]
    sys.meta_path.insert(0, _MemoryModuleLoader(code_map, app_dir))

    import ks_studio_app  # noqa: E402
    ks_studio_app.main()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
KS Factory Flasher — Hardened Native Launcher.

1. Verifies ECDSA-P256 signed ks_factory_integrity.json & every file SHA-256
   via native ks_factory_signer.dll (exits 77 on any tamper).
2. Decrypts ks_factory_app.ksc in RAM and runs application modules purely in memory.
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
PROTECTED_MODS = (
    "ks_sign_pubkey",
    "ks_updater",
    "ks_factory_ledger",
    "ks_factory_core",
    "ks_factory_app",
)


def _app_dir() -> Path:
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def _load_signer(app_dir: Path):
    candidates = [app_dir / "ks_factory_signer.dll"]
    meipass = getattr(sys, "_MEIPASS", None)
    if meipass:
        candidates.append(Path(meipass) / "ks_factory_signer.dll")
    for p in candidates:
        if p.exists():
            dll = ctypes.CDLL(str(p))
            dll.ks_factory_verify_dir.argtypes = [ctypes.c_char_p]
            dll.ks_factory_verify_dir.restype = ctypes.c_int
            dll.ks_factory_decrypt_ksc.argtypes = [
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.POINTER(ctypes.c_size_t),
            ]
            dll.ks_factory_decrypt_ksc.restype = ctypes.c_int
            dll.ks_factory_decrypt_vault.argtypes = [
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.c_char_p, ctypes.c_size_t,
                ctypes.POINTER(ctypes.c_size_t),
            ]
            dll.ks_factory_decrypt_vault.restype = ctypes.c_int
            dll.ks_factory_gate_check_and_latch.argtypes = [ctypes.c_char_p, ctypes.c_int]
            dll.ks_factory_gate_check_and_latch.restype = ctypes.c_int
            dll.ks_factory_gate_reset_on_unplug.argtypes = []
            dll.ks_factory_gate_reset_on_unplug.restype = None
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


def _unpack_ksc(plain: bytes) -> dict:
    off = 0
    mods = {}
    while off < len(plain):
        if off + 2 > len(plain):
            raise ValueError("Truncated KSC")
        nlen, = struct.unpack_from("<H", plain, off)
        off += 2
        if off + nlen + 4 > len(plain):
            raise ValueError("Truncated KSC name")
        name = plain[off:off + nlen].decode("utf-8")
        off += nlen
        clen, = struct.unpack_from("<I", plain, off)
        off += 4
        if off + clen > len(plain):
            raise ValueError("Truncated KSC code")
        mods[name] = marshal.loads(plain[off:off + clen])
        off += clen
    return mods


class _MemLoader(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def __init__(self, code_map: dict, base: Path):
        self.code_map = code_map
        self.base = base

    def find_spec(self, fullname, path, target=None):
        if fullname in self.code_map:
            return importlib.machinery.ModuleSpec(fullname, self)
        return None

    def create_module(self, spec):
        return None

    def exec_module(self, module: types.ModuleType):
        module.__file__ = str(self.base / f"{module.__name__}.ksc")
        exec(self.code_map[module.__name__], module.__dict__)


def main():
    app_dir = _app_dir()
    dll = _load_signer(app_dir)
    if dll is None:
        sys.exit(EXIT_TAMPER)

    if dll.ks_factory_verify_dir(str(app_dir).encode("mbcs")) != 1:
        sys.exit(EXIT_TAMPER)

    ksc_path = app_dir / "ks_factory_app.ksc"
    if not ksc_path.is_file():
        sys.exit(EXIT_TAMPER)
    enc = ksc_path.read_bytes()
    out_buf = ctypes.create_string_buffer(len(enc))
    out_len = ctypes.c_size_t(0)
    if dll.ks_factory_decrypt_ksc(enc, len(enc), out_buf, len(enc), ctypes.byref(out_len)) != 1:
        sys.exit(EXIT_TAMPER)

    try:
        code_map = _unpack_ksc(out_buf.raw[:out_len.value])
    except Exception:
        sys.exit(EXIT_TAMPER)

    for req in PROTECTED_MODS:
        if req not in code_map:
            sys.exit(EXIT_TAMPER)

    sys._ks_factory_dll = dll  # type: ignore[attr-defined]
    sys._ks_guard_dll = dll    # type: ignore[attr-defined]
    sys.meta_path.insert(0, _MemLoader(code_map, app_dir))

    import ks_factory_app  # noqa: E402
    ks_factory_app.main()


if __name__ == "__main__":
    main()

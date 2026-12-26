#!/usr/bin/env python3
"""
KS Photonics Firmware & Per-Device License Signing Tool (ECDSA-P256 + SHA-256).

Unified signed binary trailer:
  KSSG v2 (128 bytes, 8-byte aligned — default):
    [0..3]    magic       = 0x4753534B ("KSSG" LE)
    [4..5]    version     = 2 (u16 LE)
    [6..7]    target      = 1 (STM32), 2 (ESP32), 3 (PC Manifest) (u16 LE)
    [8..11]   fw_ver      = firmware version (u32 LE)
    [12..15]  payload_len = signed payload length in bytes (u32 LE)
    [16..27]  target_uid  = 96-bit device UID (all 0x00 = universal)
    [28..31]  flags       = reserved (0)
    [32..63]  sha256[32]  = SHA-256(payload[0..payload_len])
    [64..95]  sig_r[32]   = ECDSA-P256 R (big-endian) over SHA-256(trailer[0..64])
    [96..127] sig_s[32]   = ECDSA-P256 S (big-endian) over SHA-256(trailer[0..64])

  KSSG v1 (112 bytes — legacy verification & ESP32 0x14->0x15 bootstrap):
    [0..3] magic, [4..5] ver=1, [6..7] target, [8..11] fw_ver, [12..15] payload_len,
    [16..47] sha256[32], [48..111] sig_rs[64]

Per-device offline license (.kslic, KSL1, 100 bytes):
  [0..3]   magic      = 0x314C534B ("KSL1" LE)
  [4..5]   version    = 1 (u16 LE)
  [6..7]   flags      = 0 (u16 LE)
  [8..19]  uid[12]    = bound STM32 96-bit hardware UID
  [20..23] perms      = bitmask (0x01 DEBUG, 0x02 FACTORY, 0x04 OTA, 0x08 PROV)
  [24..27] issued_at  = Unix timestamp (u32 LE)
  [28..35] license_id = random 64-bit ID
  [36..99] sig_rs[64] = ECDSA-P256 (R||S BE) over SHA-256(lic[0..36])
"""
import argparse
import hashlib
import io
import json
import os
import struct
import sys
import time
import zipfile
from pathlib import Path

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils

TOOLS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parent
ATS_ROOT = Path(r"d:\QLDownload\showlcd\touch_led_esp32_ats")

KEY_DIR = TOOLS_DIR / ".keys"
PRIV_KEY_PATH = KEY_DIR / "ks_sign_priv.pem"

KSSG_MAGIC = 0x4753534B  # "KSSG" LE
KSSG_VERSION_V1 = 1
KSSG_VERSION_V2 = 2
KSSG_TRAILER_LEN_V1 = 112
KSSG_SIGNED_HDR_LEN_V1 = 48
KSSG_TRAILER_LEN_V2 = 128
KSSG_SIGNED_HDR_LEN_V2 = 64

KSSG_VERSION = KSSG_VERSION_V1
KSSG_TRAILER_LEN = KSSG_TRAILER_LEN_V1
KSSG_SIGNED_HDR_LEN = KSSG_SIGNED_HDR_LEN_V1

TARGET_STM32 = 1
TARGET_ESP32 = 2
TARGET_PC_MANIFEST = 3

LIC_MAGIC = 0x314C534B  # "KSL1" LE
LIC_VERSION = 1
LIC_LEN = 100
LIC_SIGNED_LEN = 36

PUB_C_TARGETS = [
    REPO_ROOT / "lower_board" / "stm32g431" / "app" / "ks_sign_pubkey.h",
    ATS_ROOT / "main" / "ks_sign_pubkey.h",
    TOOLS_DIR / "ks_studio" / "ks_sign_pubkey.h",
]
PUB_CS_TARGET = TOOLS_DIR / "ks_studio" / "ks_sign_pubkey_cs.cs"
PUB_PY_TARGET = TOOLS_DIR / "ks_sign_pubkey.py"


def _fmt_c_bytes(data: bytes, indent: str = "    ") -> str:
    lines = []
    for i in range(0, len(data), 8):
        chunk = data[i:i + 8]
        lines.append(indent + ", ".join(f"0x{b:02X}U" for b in chunk) + ("," if i + 8 < len(data) else ""))
    return "\n".join(lines)


def _fmt_cs_bytes(data: bytes, indent: str = "            ") -> str:
    lines = []
    for i in range(0, len(data), 8):
        chunk = data[i:i + 8]
        lines.append(indent + ", ".join(f"0x{b:02X}" for b in chunk) + ("," if i + 8 < len(data) else ""))
    return "\n".join(lines)


def _load_priv_key():
    if not PRIV_KEY_PATH.exists():
        raise FileNotFoundError("Signing key not initialized. Run: ks_sec_tool.py init-keys")
    return serialization.load_pem_private_key(PRIV_KEY_PATH.read_bytes(), password=None)


def _get_pub_xy(pub_key):
    nums = pub_key.public_numbers()
    return nums.x.to_bytes(32, "big"), nums.y.to_bytes(32, "big")


def parse_uid12(uid_hex: str) -> bytes:
    clean = (uid_hex or "").strip().replace(":", "").replace("-", "").replace(" ", "")
    if not clean:
        return b"\x00" * 12
    raw = bytes.fromhex(clean)
    if len(raw) != 12:
        raise ValueError(f"UID must be 12 bytes (24 hex chars), got {len(raw)} bytes")
    return raw


def export_public_headers(pub_key):
    qx, qy = _get_pub_xy(pub_key)
    key_id = hashlib.sha256(b"\x04" + qx + qy).hexdigest()[:16].upper()

    c_hdr = f"""#ifndef KS_SIGN_PUBKEY_H
#define KS_SIGN_PUBKEY_H

/* Auto-generated ECDSA-P256 verification public key (KeyID: {key_id}). */
#include <stdint.h>

#define KS_SIGN_PUBKEY_LEN 64U
#define KS_SIGN_PUBKEY_X_INIT {{ \\
{_fmt_c_bytes(qx, "    ").replace(chr(10), " \\" + chr(10))} \\
}}
#define KS_SIGN_PUBKEY_Y_INIT {{ \\
{_fmt_c_bytes(qy, "    ").replace(chr(10), " \\" + chr(10))} \\
}}

static const uint8_t k_ks_sign_pubkey_xy[64] = {{
{_fmt_c_bytes(qx + qy, "    ")}
}};

#endif /* KS_SIGN_PUBKEY_H */
"""
    for path in PUB_C_TARGETS:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(c_hdr, encoding="utf-8")

    cng_blob = struct.pack("<II", 0x31534345, 32) + qx + qy
    cs_src = f"""// Auto-generated ECDSA-P256 verification public key (KeyID: {key_id}).
namespace KsStudioInstaller
{{
    internal static class KsSignPubKey
    {{
        public static readonly byte[] CngPublicBlob = new byte[]
        {{
{_fmt_cs_bytes(cng_blob)}
        }};
    }}
}}
"""
    PUB_CS_TARGET.parent.mkdir(parents=True, exist_ok=True)
    PUB_CS_TARGET.write_text(cs_src, encoding="utf-8")

    py_src = f'''"""Auto-generated ECDSA-P256 verification public key (KeyID: {key_id})."""

KS_SIGN_PUBKEY_X = bytes.fromhex("{qx.hex()}")
KS_SIGN_PUBKEY_Y = bytes.fromhex("{qy.hex()}")
KS_SIGN_PUBKEY_UNCOMPRESSED = b"\\x04" + KS_SIGN_PUBKEY_X + KS_SIGN_PUBKEY_Y
KS_SIGN_KEY_ID = "{key_id}"
'''
    PUB_PY_TARGET.parent.mkdir(parents=True, exist_ok=True)
    PUB_PY_TARGET.write_text(py_src, encoding="utf-8")
    print(f"Exported public key headers (KeyID={key_id}) to {len(PUB_C_TARGETS)} C headers, CS, and PY.")


def _sign_raw_rs(priv_key, data: bytes) -> bytes:
    der_sig = priv_key.sign(data, ec.ECDSA(hashes.SHA256()))
    r, s = utils.decode_dss_signature(der_sig)
    return r.to_bytes(32, "big") + s.to_bytes(32, "big")


def _verify_raw_rs(pub_key, data: bytes, sig_rs: bytes) -> bool:
    if len(sig_rs) != 64:
        return False
    r = int.from_bytes(sig_rs[:32], "big")
    s = int.from_bytes(sig_rs[32:], "big")
    der = utils.encode_dss_signature(r, s)
    try:
        pub_key.verify(der, data, ec.ECDSA(hashes.SHA256()))
        return True
    except InvalidSignature:
        return False


def build_signed_trailer(priv_key, target: int, fw_ver: int, payload: bytes) -> bytes:
    payload_sha = hashlib.sha256(payload).digest()
    hdr = struct.pack("<IHHII", KSSG_MAGIC, KSSG_VERSION_V1, target, fw_ver & 0xFFFFFFFF, len(payload)) + payload_sha
    assert len(hdr) == KSSG_SIGNED_HDR_LEN_V1
    sig_rs = _sign_raw_rs(priv_key, hdr)
    trailer = hdr + sig_rs
    assert len(trailer) == KSSG_TRAILER_LEN_V1
    return trailer


def build_signed_trailer_v2(priv_key, target: int, fw_ver: int, payload: bytes,
                            target_uid: bytes = b"\x00" * 12, flags: int = 0) -> bytes:
    if len(target_uid) != 12:
        raise ValueError("target_uid must be 12 bytes")
    payload_sha = hashlib.sha256(payload).digest()
    hdr = (
        struct.pack("<IHHII", KSSG_MAGIC, KSSG_VERSION_V2, target, fw_ver & 0xFFFFFFFF, len(payload))
        + target_uid
        + struct.pack("<I", flags & 0xFFFFFFFF)
        + payload_sha
    )
    assert len(hdr) == KSSG_SIGNED_HDR_LEN_V2
    sig_rs = _sign_raw_rs(priv_key, hdr)
    trailer = hdr + sig_rs
    assert len(trailer) == KSSG_TRAILER_LEN_V2
    return trailer


def build_device_license(priv_key, uid12: bytes, perms: int = 0x0F,
                         flags: int = 0, issued_at: int = None,
                         license_id: bytes = None) -> bytes:
    if len(uid12) != 12 or uid12 == b"\x00" * 12:
        raise ValueError("Device UID must be 12 non-zero bytes")
    if issued_at is None:
        issued_at = int(time.time())
    if license_id is None:
        license_id = os.urandom(8)
    hdr = struct.pack("<IHH", LIC_MAGIC, LIC_VERSION, flags & 0xFFFF) + uid12 + struct.pack("<II", perms & 0xFFFFFFFF, issued_at & 0xFFFFFFFF) + license_id
    assert len(hdr) == LIC_SIGNED_LEN
    sig_rs = _sign_raw_rs(priv_key, hdr)
    lic = hdr + sig_rs
    assert len(lic) == LIC_LEN
    return lic


def verify_device_license(pub_key, lic: bytes, expected_uid: bytes = None):
    if len(lic) != LIC_LEN:
        return False, f"bad length {len(lic)} != {LIC_LEN}", None
    magic, ver, flags = struct.unpack_from("<IHH", lic, 0)
    if magic != LIC_MAGIC or ver != LIC_VERSION:
        return False, "bad license header", None
    uid = lic[8:20]
    perms, issued_at = struct.unpack_from("<II", lic, 20)
    lic_id = lic[28:36]
    if expected_uid is not None and uid != expected_uid:
        return False, f"UID mismatch ({uid.hex().upper()} != {expected_uid.hex().upper()})", None
    if not _verify_raw_rs(pub_key, lic[:LIC_SIGNED_LEN], lic[LIC_SIGNED_LEN:]):
        return False, "ECDSA signature invalid", None
    return True, "OK", {
        "uid": uid.hex().upper(),
        "perms": perms,
        "flags": flags,
        "issued_at": issued_at,
        "license_id": lic_id.hex().upper(),
    }


def has_kssg_magic(data: bytes) -> bool:
    if len(data) > KSSG_TRAILER_LEN_V2:
        magic, ver = struct.unpack_from("<IH", data, len(data) - KSSG_TRAILER_LEN_V2)
        if magic == KSSG_MAGIC and ver == KSSG_VERSION_V2:
            return True
    if len(data) > KSSG_TRAILER_LEN_V1:
        magic, ver = struct.unpack_from("<IH", data, len(data) - KSSG_TRAILER_LEN_V1)
        if magic == KSSG_MAGIC and ver == KSSG_VERSION_V1:
            return True
    return False


def parse_and_verify_kssg(pub_key, data: bytes, expected_target: int = None,
                          device_uid: bytes = None):
    # Try KSSG v2 first
    if len(data) > KSSG_TRAILER_LEN_V2:
        tr = data[-KSSG_TRAILER_LEN_V2:]
        magic, ver, target, fw_ver, plen = struct.unpack_from("<IHHII", tr, 0)
        if magic == KSSG_MAGIC and ver == KSSG_VERSION_V2:
            payload = data[:-KSSG_TRAILER_LEN_V2]
            if expected_target is not None and target != expected_target:
                return False, f"target mismatch {target} != {expected_target}", None
            if plen != len(payload):
                return False, f"payload_len mismatch {plen} != {len(payload)}", None
            target_uid = tr[16:28]
            if any(target_uid):
                if device_uid is not None and target_uid != device_uid:
                    return False, f"UID mismatch ({target_uid.hex().upper()} != {device_uid.hex().upper()})", None
            want_sha = tr[32:64]
            got_sha = hashlib.sha256(payload).digest()
            if got_sha != want_sha:
                return False, "payload sha256 mismatch", None
            if not _verify_raw_rs(pub_key, tr[:64], tr[64:128]):
                return False, "ECDSA signature invalid", None
            return True, "OK", {
                "version": 2,
                "target": target,
                "fw_ver": fw_ver,
                "payload_len": plen,
                "target_uid": target_uid.hex().upper() if any(target_uid) else "UNIVERSAL",
                "sha256": got_sha.hex(),
            }

    # Fall back to KSSG v1
    if len(data) <= KSSG_TRAILER_LEN_V1:
        return False, "too short", None
    payload = data[:-KSSG_TRAILER_LEN_V1]
    trailer = data[-KSSG_TRAILER_LEN_V1:]
    magic, ver, target, fw_ver, plen = struct.unpack_from("<IHHII", trailer, 0)
    if magic != KSSG_MAGIC:
        return False, "bad magic", None
    if ver != KSSG_VERSION_V1:
        return False, f"bad version {ver}", None
    if expected_target is not None and target != expected_target:
        return False, f"target mismatch {target} != {expected_target}", None
    if plen != len(payload):
        return False, f"payload_len mismatch {plen} != {len(payload)}", None
    want_sha = trailer[16:48]
    got_sha = hashlib.sha256(payload).digest()
    if got_sha != want_sha:
        return False, "payload sha256 mismatch", None
    if not _verify_raw_rs(pub_key, trailer[:48], trailer[48:112]):
        return False, "ECDSA signature invalid", None
    return True, "OK", {
        "version": 1,
        "target": target,
        "fw_ver": fw_ver,
        "payload_len": plen,
        "target_uid": "UNIVERSAL",
        "sha256": got_sha.hex(),
    }


def cmd_init_keys(args):
    if PRIV_KEY_PATH.exists() and not args.force:
        print("Signing key already exists; re-exporting public headers.")
        priv = _load_priv_key()
        export_public_headers(priv.public_key())
        return
    KEY_DIR.mkdir(parents=True, exist_ok=True)
    priv = ec.generate_private_key(ec.SECP256R1())
    pem = priv.private_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PrivateFormat.PKCS8,
        encryption_algorithm=serialization.NoEncryption(),
    )
    PRIV_KEY_PATH.write_bytes(pem)
    export_public_headers(priv.public_key())
    print("ECDSA-P256 signing keypair initialized.")


def cmd_export_pub(_args):
    priv = _load_priv_key()
    export_public_headers(priv.public_key())


def cmd_sign_bin(args, target: int, align8: bool):
    priv = _load_priv_key()
    fw_ver = int(args.fw_ver, 0)
    raw = Path(args.input).read_bytes()
    if has_kssg_magic(raw):
        raise ValueError("Input binary already contains a KSSG trailer")
    if align8 and (len(raw) & 7) != 0:
        raw = raw + (b"\xFF" * (8 - (len(raw) & 7)))
    if args.v1:
        trailer = build_signed_trailer(priv, target, fw_ver, raw)
    else:
        target_uid = parse_uid12(args.target_uid)
        trailer = build_signed_trailer_v2(priv, target, fw_ver, raw, target_uid=target_uid)
    signed = raw + trailer
    ok, msg, meta = parse_and_verify_kssg(priv.public_key(), signed, target)
    assert ok, f"Self-verify failed: {msg}"
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_bytes(signed)
    print(f"Signed KSSG v{meta['version']} target={target} fw=0x{fw_ver:02X} uid={meta['target_uid']}: "
          f"{len(raw)}B payload + {len(trailer)}B trailer = {len(signed)}B -> {out_p}")
    print(f"  payload_sha256={meta['sha256'][:16]}...")


def cmd_sign_file(args):
    priv = _load_priv_key()
    data = Path(args.input).read_bytes()
    sig_rs = _sign_raw_rs(priv, data)
    assert _verify_raw_rs(priv.public_key(), data, sig_rs)
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_bytes(sig_rs)
    print(f"Signed file {args.input} ({len(data)}B) -> {out_p} (64B R||S)")


def cmd_verify_bin(args):
    priv = _load_priv_key()
    data = Path(args.input).read_bytes()
    tgt = int(args.target, 0) if args.target else None
    dev_uid = parse_uid12(args.uid) if args.uid else None
    ok, msg, meta = parse_and_verify_kssg(priv.public_key(), data, tgt, device_uid=dev_uid)
    if not ok:
        print(f"VERIFY FAIL: {msg}", file=sys.stderr)
        sys.exit(1)
    print(f"VERIFY OK: v{meta['version']} target={meta['target']} fw=0x{meta['fw_ver']:02X} "
          f"uid={meta['target_uid']} payload={meta['payload_len']}B sha256={meta['sha256'][:16]}...")


def cmd_verify_file(args):
    priv = _load_priv_key()
    data = Path(args.input).read_bytes()
    sig = Path(args.sig).read_bytes()
    if not _verify_raw_rs(priv.public_key(), data, sig):
        print("VERIFY FAIL: ECDSA signature invalid", file=sys.stderr)
        sys.exit(1)
    print(f"VERIFY OK: {args.input} ({len(data)}B)")


def cmd_issue_license(args):
    priv = _load_priv_key()
    uid = parse_uid12(args.uid)
    perms = int(args.perms, 0)
    lic = build_device_license(priv, uid, perms=perms)
    ok, msg, meta = verify_device_license(priv.public_key(), lic, expected_uid=uid)
    assert ok, f"License self-verify failed: {msg}"
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_bytes(lic)
    print(f"Issued device license: UID={meta['uid']} perms=0x{meta['perms']:02X} id={meta['license_id']} -> {out_p}")


def cmd_verify_license(args):
    priv = _load_priv_key()
    lic = Path(args.input).read_bytes()
    uid = parse_uid12(args.uid) if args.uid else None
    ok, msg, meta = verify_device_license(priv.public_key(), lic, expected_uid=uid)
    if not ok:
        print(f"LICENSE VERIFY FAIL: {msg}", file=sys.stderr)
        sys.exit(1)
    print(f"LICENSE OK: UID={meta['uid']} perms=0x{meta['perms']:02X} id={meta['license_id']} issued={meta['issued_at']}")


def cmd_pack_ksenc(args):
    sys.path.insert(0, str(TOOLS_DIR))
    import ks_updater as ku

    priv = _load_priv_key()
    if not args.stm32 and not args.esp32:
        raise ValueError("Provide at least one of --stm32 or --esp32")

    stm_ver = int(args.stm32_ver, 0) if args.stm32 else 0
    esp_ver = int(args.esp32_ver, 0) if args.esp32 else 0

    manifest = {
        "format": "kspkg-v2",
        "version": args.release_ver,
        "created_at": int(time.time()),
        "components": {},
    }
    zip_buf = io.BytesIO()
    with zipfile.ZipFile(zip_buf, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        if args.esp32:
            eb = Path(args.esp32).read_bytes()
            ok, msg, _ = parse_and_verify_kssg(priv.public_key(), eb, TARGET_ESP32)
            if not ok:
                raise ValueError(f"ESP32 image must be KSSG-signed: {msg}")
            zf.writestr("esp32.bin", eb)
            manifest["components"]["esp32"] = {
                "file": "esp32.bin",
                "size": len(eb),
                "sha256": hashlib.sha256(eb).hexdigest(),
                "fw_ver": esp_ver,
                "signed": True,
            }
        if args.stm32:
            sb = Path(args.stm32).read_bytes()
            ok, msg, _ = parse_and_verify_kssg(priv.public_key(), sb, TARGET_STM32)
            if not ok:
                raise ValueError(f"STM32 image must be KSSG-signed: {msg}")
            zf.writestr("stm32.bin", sb)
            manifest["components"]["stm32"] = {
                "file": "stm32.bin",
                "size": len(sb),
                "sha256": hashlib.sha256(sb).hexdigest(),
                "crc32": f"0x{ku.crc32_ieee(sb):08X}",
                "fw_ver": stm_ver,
                "signed": True,
            }
        mbytes = json.dumps(manifest, indent=2, ensure_ascii=False).encode("utf-8")
        msig = _sign_raw_rs(priv, mbytes)
        zf.writestr("manifest.json", mbytes)
        zf.writestr("manifest.sig", msig)

    enc_bytes = ku.encrypt_ksenc_package(zip_buf.getvalue())
    out_p = Path(args.out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_bytes(enc_bytes)
    print(f"Packed signed .ksenc: {out_p} ({len(enc_bytes)}B)")


def main():
    p = argparse.ArgumentParser(description="KS Photonics ECDSA-P256 Signing & License Tool")
    sub = p.add_subparsers(dest="cmd", required=True)

    pi = sub.add_parser("init-keys")
    pi.add_argument("--force", action="store_true")
    pi.set_defaults(func=cmd_init_keys)

    pe = sub.add_parser("export-pub")
    pe.set_defaults(func=cmd_export_pub)

    ps = sub.add_parser("sign-stm32")
    ps.add_argument("--in", dest="input", required=True)
    ps.add_argument("--out", required=True)
    ps.add_argument("--fw-ver", required=True)
    ps.add_argument("--target-uid", default="", help="Optional 24-hex UID for single-device firmware binding")
    ps.add_argument("--v1", action="store_true", help="Emit legacy 112B KSSG v1 trailer")
    ps.set_defaults(func=lambda a: cmd_sign_bin(a, TARGET_STM32, align8=True))

    pe2 = sub.add_parser("sign-esp32")
    pe2.add_argument("--in", dest="input", required=True)
    pe2.add_argument("--out", required=True)
    pe2.add_argument("--fw-ver", required=True)
    pe2.add_argument("--target-uid", default="", help="Optional 24-hex UID for single-device firmware binding")
    pe2.add_argument("--v1", action="store_true", help="Emit legacy 112B KSSG v1 trailer (for 0x14->0x15 bootstrap)")
    pe2.set_defaults(func=lambda a: cmd_sign_bin(a, TARGET_ESP32, align8=False))

    pf = sub.add_parser("sign-file")
    pf.add_argument("--in", dest="input", required=True)
    pf.add_argument("--out", required=True)
    pf.set_defaults(func=cmd_sign_file)

    pvb = sub.add_parser("verify-bin")
    pvb.add_argument("--in", dest="input", required=True)
    pvb.add_argument("--target", default=None)
    pvb.add_argument("--uid", default="", help="Optional 24-hex device UID to validate binding")
    pvb.set_defaults(func=cmd_verify_bin)

    pvf = sub.add_parser("verify-file")
    pvf.add_argument("--in", dest="input", required=True)
    pvf.add_argument("--sig", required=True)
    pvf.set_defaults(func=cmd_verify_file)

    pl = sub.add_parser("issue-license")
    pl.add_argument("--uid", required=True, help="Target STM32 96-bit hardware UID (24 hex chars)")
    pl.add_argument("--perms", default="0x0F", help="Permission bitmask (default 0x0F = ALL)")
    pl.add_argument("--out", required=True)
    pl.set_defaults(func=cmd_issue_license)

    pvl = sub.add_parser("verify-license")
    pvl.add_argument("--in", dest="input", required=True)
    pvl.add_argument("--uid", default="", help="Optional expected 24-hex device UID")
    pvl.set_defaults(func=cmd_verify_license)

    pk = sub.add_parser("pack-ksenc")
    pk.add_argument("--stm32", default=None)
    pk.add_argument("--stm32-ver", default="0x00")
    pk.add_argument("--esp32", default=None)
    pk.add_argument("--esp32-ver", default="0x00")
    pk.add_argument("--release-ver", required=True)
    pk.add_argument("--out", required=True)
    pk.set_defaults(func=cmd_pack_ksenc)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Tamper-evident hash-chained production ledger & supervisor PIN store.

Strictly tracks every single-unit key issuance (ISSUE) and supervisor rework
re-issuance (RMA_REISSUE) so a hardware UID can NEVER accidentally receive
duplicate licenses without explicit authorization and audit reason.
"""
import csv
import hashlib
import hmac
import json
import os
import time
from pathlib import Path

DATA_DIR = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "KS_Factory_Flasher"
DEFAULT_LEDGER_PATH = DATA_DIR / "factory_ledger.json"
DEFAULT_CONFIG_PATH = DATA_DIR / "factory_config.json"

# Default supervisor PIN ("KS9527") stored solely as salted SHA-256 digest
_DEFAULT_PIN_SALT = "KS_FAC_SUP_V1:"
_DEFAULT_PIN_HASH = hashlib.sha256((_DEFAULT_PIN_SALT + "KS9527").encode("utf-8")).hexdigest()


def _canonical_json(obj: dict) -> bytes:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _compute_entry_hash(entry: dict) -> str:
    body = {k: v for k, v in entry.items() if k != "entry_hash"}
    return hashlib.sha256(_canonical_json(body)).hexdigest()


class FactoryLedger:
    def __init__(self, ledger_path: Path = None, config_path: Path = None):
        self.ledger_path = Path(ledger_path) if ledger_path else DEFAULT_LEDGER_PATH
        self.config_path = Path(config_path) if config_path else DEFAULT_CONFIG_PATH
        self.entries = []
        self.chain_ok = True
        self.chain_error = ""
        self._load()
        self._ensure_config()

    def _ensure_config(self):
        self.config_path.parent.mkdir(parents=True, exist_ok=True)
        if not self.config_path.is_file():
            cfg = {
                "supervisor_pin_salt": _DEFAULT_PIN_SALT,
                "supervisor_pin_hash": _DEFAULT_PIN_HASH,
                "station": "LINE-01",
            }
            self.config_path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    def _load_config(self) -> dict:
        self._ensure_config()
        try:
            return json.loads(self.config_path.read_text(encoding="utf-8"))
        except Exception:
            return {
                "supervisor_pin_salt": _DEFAULT_PIN_SALT,
                "supervisor_pin_hash": _DEFAULT_PIN_HASH,
                "station": "LINE-01",
            }

    def verify_supervisor_pin(self, pin: str) -> bool:
        cfg = self._load_config()
        salt = str(cfg.get("supervisor_pin_salt", _DEFAULT_PIN_SALT))
        want = str(cfg.get("supervisor_pin_hash", _DEFAULT_PIN_HASH))
        got = hashlib.sha256((salt + (pin or "").strip()).encode("utf-8")).hexdigest()
        return hmac.compare_digest(got, want)

    def change_supervisor_pin(self, old_pin: str, new_pin: str) -> bool:
        if not self.verify_supervisor_pin(old_pin):
            return False
        np = (new_pin or "").strip()
        if len(np) < 4:
            raise ValueError("新口令长度至少 4 位")
        cfg = self._load_config()
        salt = f"KS_FAC_{os.urandom(6).hex()}:"
        cfg["supervisor_pin_salt"] = salt
        cfg["supervisor_pin_hash"] = hashlib.sha256((salt + np).encode("utf-8")).hexdigest()
        self.config_path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return True

    def _load(self):
        self.entries = []
        self.chain_ok = True
        self.chain_error = ""
        if not self.ledger_path.is_file():
            return
        try:
            data = json.loads(self.ledger_path.read_text(encoding="utf-8"))
            self.entries = list(data.get("entries", []))
        except Exception as e:
            self.chain_ok = False
            self.chain_error = f"台账文件解析失败: {e}"
            return
        self.verify_chain()

    def verify_chain(self) -> bool:
        prev = "0" * 64
        for idx, entry in enumerate(self.entries, start=1):
            if int(entry.get("seq", -1)) != idx:
                self.chain_ok = False
                self.chain_error = f"台账序号异常 (row={idx})"
                return False
            if entry.get("prev_hash") != prev:
                self.chain_ok = False
                self.chain_error = f"台账哈希链断裂 (row={idx})"
                return False
            calc = _compute_entry_hash(entry)
            if entry.get("entry_hash") != calc:
                self.chain_ok = False
                self.chain_error = f"台账记录被篡改 (row={idx})"
                return False
            prev = calc
        self.chain_ok = True
        self.chain_error = ""
        return True

    def _save(self):
        self.ledger_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.ledger_path.with_suffix(".json.tmp")
        payload = {"format": "ks-factory-ledger-v1", "entries": self.entries}
        tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        os.replace(tmp, self.ledger_path)

    def find_latest_for_uid(self, uid_hex: str):
        u = (uid_hex or "").upper().strip()
        for entry in reversed(self.entries):
            if str(entry.get("uid", "")).upper() == u:
                return entry
        return None

    def is_uid_issued(self, uid_hex: str) -> bool:
        return self.find_latest_for_uid(uid_hex) is not None

    def append_record(self,
                      event: str,
                      uid_hex: str,
                      license_id: str,
                      lic_sha256: str,
                      stm_fw: int,
                      esp_fw: int,
                      stm_mode: str,
                      esp_mode: str,
                      i2c_provisioned: bool,
                      station: str = "LINE-01",
                      rma_reason: str = "") -> dict:
        if event not in ("ISSUE", "RMA_REISSUE"):
            raise ValueError(f"Unsupported event: {event}")
        prev_hash = self.entries[-1]["entry_hash"] if self.entries else ("0" * 64)
        entry = {
            "seq": len(self.entries) + 1,
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "event": event,
            "uid": uid_hex.upper(),
            "license_id": license_id.upper(),
            "lic_sha256": lic_sha256.lower(),
            "stm_fw": f"0x{stm_fw:02X}",
            "esp_fw": f"0x{esp_fw:02X}",
            "stm_mode": stm_mode,
            "esp_mode": esp_mode,
            "i2c_provisioned": bool(i2c_provisioned),
            "station": station or "LINE-01",
            "rma_reason": rma_reason,
            "prev_hash": prev_hash,
        }
        entry["entry_hash"] = _compute_entry_hash(entry)
        self.entries.append(entry)
        self._save()
        return entry

    def stats(self) -> dict:
        unique_uids = {e["uid"] for e in self.entries}
        rma_cnt = sum(1 for e in self.entries if e.get("event") == "RMA_REISSUE")
        return {
            "total_records": len(self.entries),
            "unique_units": len(unique_uids),
            "rma_count": rma_cnt,
            "chain_ok": self.chain_ok,
            "chain_error": self.chain_error,
        }

    def export_csv(self, out_path: Path):
        out_p = Path(out_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        cols = [
            "seq", "timestamp", "event", "uid", "license_id",
            "stm_fw", "esp_fw", "stm_mode", "esp_mode",
            "i2c_provisioned", "station", "rma_reason", "lic_sha256", "entry_hash",
        ]
        with out_p.open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            for e in self.entries:
                w.writerow({k: e.get(k, "") for k in cols})
        return str(out_p)

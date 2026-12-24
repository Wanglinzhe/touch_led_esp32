#!/usr/bin/env python3
"""Capture and verify STM32G431 1Vpp 4-channel raw differential CSV over USB 2.0 FS CDC."""

import argparse
import csv
import math
import os
import statistics
import sys
import time

import serial
from serial.tools import list_ports

STM32_VID = 0x0483
STM32_PID = 0x5740

EXPECTED_COLS = [
    "seq", "ms",
    "sin_p_cnt", "sin_n_cnt", "cos_p_cnt", "cos_n_cnt",
    "sin_p_mv", "sin_n_mv", "cos_p_mv", "cos_n_mv",
    "sin_diff_adc_mv", "cos_diff_adc_mv",
    "sin_j1_mv", "cos_j1_mv",
    "sin_cm_mv", "cos_cm_mv",
    "r_adc_mv", "r_pwm21_mv",
]


def find_stm32_usb_port():
    for p in list_ports.comports():
        if p.vid == STM32_VID and p.pid == STM32_PID:
            return p.device
    return None


def query_esp32(port, timeout=0.6):
    if not port:
        return None
    try:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200
        ser.timeout = 0.2
        ser.dtr = False
        ser.rts = False
        ser.open()
        time.sleep(0.05)
        ser.reset_input_buffer()
        ser.write(b"i\r\n")
        ser.flush()
        deadline = time.time() + timeout
        chunks = []
        while time.time() < deadline:
            data = ser.read(ser.in_waiting or 1)
            if data:
                chunks.append(data)
        ser.close()
        return b"".join(chunks).decode("utf-8", errors="replace").strip()
    except Exception as exc:
        return f"<ESP32 query failed: {exc}>"


def main():
    parser = argparse.ArgumentParser(description="Capture STM32G431 1Vpp 4-ch raw CSV over USB 2.0 CDC")
    parser.add_argument("--port", default="", help="STM32 USB COM port (auto-detect VID:PID 0483:5740 if omitted)")
    parser.add_argument("--seconds", type=float, default=3.0, help="Capture duration in seconds")
    parser.add_argument("--rate", type=int, choices=[100, 200, 500], default=200, help="Stream rate (Hz)")
    parser.add_argument("--out", default=r"d:\QLDownload\showlcd\1vpp_raw_4ch_capture.csv", help="Output CSV path")
    parser.add_argument("--esp-port", default="", help="Optional ESP32 COM port for cross-check (e.g. COM17)")
    args = parser.parse_args()

    port = args.port or find_stm32_usb_port()
    if not port:
        print("ERROR: STM32 USB 2.0 CDC port (0483:5740) not found.")
        print("Available ports:")
        for p in list_ports.comports():
            print(f"  {p.device}: vid={p.vid} pid={p.pid} desc={p.description}")
        sys.exit(2)

    rate_cmd = {100: b"1", 200: b"2", 500: b"5"}[args.rate]
    print(f"Opening STM32 USB CDC port {port} @ {args.rate} Hz for {args.seconds:.1f}s ...")

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = True
    ser.rts = True
    ser.open()

    rows = []
    comments = []
    malformed = 0
    buf = b""

    try:
        time.sleep(0.1)
        ser.reset_input_buffer()
        ser.write(b"S" + rate_cmd)
        ser.flush()

        t_start = time.time()
        while (time.time() - t_start) < args.seconds:
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw_line, buf = buf.split(b"\n", 1)
                line = raw_line.decode("ascii", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("#"):
                    comments.append(line)
                    continue
                if line.startswith("seq,"):
                    continue
                parts = line.split(",")
                if len(parts) != len(EXPECTED_COLS):
                    malformed += 1
                    continue
                try:
                    rec = {
                        "seq": int(parts[0]),
                        "ms": int(parts[1]),
                        "sin_p_cnt": int(parts[2]),
                        "sin_n_cnt": int(parts[3]),
                        "cos_p_cnt": int(parts[4]),
                        "cos_n_cnt": int(parts[5]),
                        "sin_p_mv": float(parts[6]),
                        "sin_n_mv": float(parts[7]),
                        "cos_p_mv": float(parts[8]),
                        "cos_n_mv": float(parts[9]),
                        "sin_diff_adc_mv": float(parts[10]),
                        "cos_diff_adc_mv": float(parts[11]),
                        "sin_j1_mv": float(parts[12]),
                        "cos_j1_mv": float(parts[13]),
                        "sin_cm_mv": float(parts[14]),
                        "cos_cm_mv": float(parts[15]),
                        "r_adc_mv": int(parts[16]),
                        "r_pwm21_mv": int(parts[17]),
                    }
                    rows.append(rec)
                except ValueError:
                    malformed += 1
        ser.write(b"P")
        ser.flush()
    finally:
        ser.close()

    if not rows:
        print(f"ERROR: No valid CSV rows captured (malformed={malformed}).")
        sys.exit(3)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(EXPECTED_COLS)
        for r in rows:
            writer.writerow([r[c] for c in EXPECTED_COLS])

    dt_ms = rows[-1]["ms"] - rows[0]["ms"]
    d_seq = rows[-1]["seq"] - rows[0]["seq"]
    eff_hz = (len(rows) - 1) * 1000.0 / dt_ms if dt_ms > 0 else 0.0

    print(f"Saved {len(rows)} rows to {args.out}")
    print(f"Capture: dt={dt_ms} ms, eff_rate={eff_hz:.1f} Hz, seq={rows[0]['seq']}->{rows[-1]['seq']} (delta={d_seq}), malformed={malformed}")
    if comments:
        print(f"Banner: {comments[0]}")

    def stat_line(label, key, unit):
        vals = [r[key] for r in rows]
        print(f"  {label:16s}: mean={statistics.mean(vals):8.2f} {unit:4s}  min={min(vals):8.2f}  max={max(vals):8.2f}")

    stat_line("SIN+ (PA0 cnt)", "sin_p_cnt", "cnt")
    stat_line("SIN- (PA1 cnt)", "sin_n_cnt", "cnt")
    stat_line("COS+ (PA6 cnt)", "cos_p_cnt", "cnt")
    stat_line("COS- (PA7 cnt)", "cos_n_cnt", "cnt")
    stat_line("SIN+ (PA0 mV)", "sin_p_mv", "mV")
    stat_line("SIN- (PA1 mV)", "sin_n_mv", "mV")
    stat_line("COS+ (PA6 mV)", "cos_p_mv", "mV")
    stat_line("COS- (PA7 mV)", "cos_n_mv", "mV")
    stat_line("SIN_CM", "sin_cm_mv", "mV")
    stat_line("COS_CM", "cos_cm_mv", "mV")
    stat_line("SIN_diff_ADC", "sin_diff_adc_mv", "mV")
    stat_line("COS_diff_ADC", "cos_diff_adc_mv", "mV")
    stat_line("SIN_J1", "sin_j1_mv", "mV")
    stat_line("COS_J1", "cos_j1_mv", "mV")
    stat_line("R_ADC (CORDIC)", "r_adc_mv", "mV")
    stat_line("R_PWM21 (CORDIC)", "r_pwm21_mv", "mV")

    calc_r_adc = [math.hypot(r["sin_diff_adc_mv"], r["cos_diff_adc_mv"]) for r in rows]
    calc_r_pwm21 = [2.0 * math.hypot(r["sin_j1_mv"], r["cos_j1_mv"]) for r in rows]
    print(f"  {'R_ADC (calc)':16s}: mean={statistics.mean(calc_r_adc):8.2f} mV    min={min(calc_r_adc):8.2f}  max={max(calc_r_adc):8.2f}")
    print(f"  {'R_PWM21 (calc)':16s}: mean={statistics.mean(calc_r_pwm21):8.2f} mV    min={min(calc_r_pwm21):8.2f}  max={max(calc_r_pwm21):8.2f}")

    mean_raw_sin = statistics.mean((r["sin_p_cnt"] - r["sin_n_cnt"]) / 2.0 for r in rows)
    mean_raw_cos = statistics.mean((r["cos_p_cnt"] - r["cos_n_cnt"]) / 2.0 for r in rows)
    print(f"  {'raw_sin_14b':16s}: mean={mean_raw_sin:8.1f} cnt")
    print(f"  {'raw_cos_14b':16s}: mean={mean_raw_cos:8.1f} cnt")

    if args.esp_port:
        print(f"\nESP32 cross-check ({args.esp_port}):")
        print(query_esp32(args.esp_port))


if __name__ == "__main__":
    main()

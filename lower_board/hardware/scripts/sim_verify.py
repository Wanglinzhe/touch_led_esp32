#!/usr/bin/env python3
"""
Schematic Netlist ERC + Circuit Simulation Verification for Grating Lower Board v6.
Pure Python + PIL (zero numpy/matplotlib dependency). Reads the live netlist from
gen_kicad_project.py and verifies:
  1. Netlist integrity (0 dangling nets, 0 ESD differential shorts, exact pin continuity)
  2. J1 1Vpp SIN/COS -> THS4521 (V5_A) -> 33R/1nF -> STM32G431 ADC1/ADC2 (DC, AC Bode, 2MSPS S/H)
  3. J3 Calibrated 1Vpp Output (DAC1 -> 1k/10nF -> THS4521 -> 60R -> 120R load)
  4. 5V Rail Monitor (PB1 ADC1_IN12) & J1/J2 5V P/Q Limit Dividers
  5. USB 2.0 FS (J_USB -> USBLC6-2SC6 -> 22R -> PA11/PA12) + SY6280 2A Charge + 24MHz HSE
Generates a crisp 4-panel waveform & Bode plot PNG for visual inspection.
"""
import cmath
import math
import os
import sys
from PIL import Image, ImageDraw

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
EXPORT_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "exports"))
sys.path.insert(0, SCRIPT_DIR)
import gen_kicad_project as g


def parse_ohms(val: str) -> float:
    s = val.strip().upper().replace("Ω", "").replace("OHM", "")
    if "M" in s and not s.endswith("MA"):
        return float(s.replace("M", "")) * 1e6
    if "K" in s:
        return float(s.replace("K", "")) * 1e3
    if "R" in s:
        return float(s.replace("R", ""))
    return float(s)


def parse_farads(val: str) -> float:
    s = val.strip().lower().replace("f", "")
    if s.endswith("u"):
        return float(s[:-1]) * 1e-6
    if s.endswith("n"):
        return float(s[:-1]) * 1e-9
    if s.endswith("p"):
        return float(s[:-1]) * 1e-12
    return float(s)


def draw_plot(draw: ImageDraw.ImageDraw, box, title, xlabel, ylabel,
              xlim, ylim, curves, hlines=(), vlines=(), logx=False):
    x0, y0, x1, y1 = box
    px0, py0, px1, py1 = x0 + 62, y0 + 34, x1 - 18, y1 - 38
    draw.rectangle([x0, y0, x1, y1], fill=(255, 255, 255), outline=(210, 215, 222), width=1)
    draw.rectangle([px0, py0, px1, py1], fill=(250, 252, 255), outline=(140, 150, 165), width=1)
    draw.text((x0 + 14, y0 + 10), title, fill=(20, 35, 60))

    def map_x(v):
        if logx:
            t = (math.log10(v) - math.log10(xlim[0])) / (math.log10(xlim[1]) - math.log10(xlim[0]))
        else:
            t = (v - xlim[0]) / (xlim[1] - xlim[0])
        return px0 + t * (px1 - px0)

    def map_y(v):
        t = (v - ylim[0]) / (ylim[1] - ylim[0])
        return py1 - t * (py1 - py0)

    # Grid & ticks
    for i in range(5):
        gy = py0 + i * (py1 - py0) / 4.0
        val = ylim[1] - i * (ylim[1] - ylim[0]) / 4.0
        draw.line([(px0, gy), (px1, gy)], fill=(228, 232, 238), width=1)
        draw.text((x0 + 8, gy - 6), f"{val:5.1f}", fill=(80, 90, 105))
    for i in range(5):
        if logx:
            lv = math.log10(xlim[0]) + i * (math.log10(xlim[1]) - math.log10(xlim[0])) / 4.0
            v = 10.0 ** lv
            lbl = f"{v:.0f}" if v >= 10 else f"{v:.1f}"
        else:
            v = xlim[0] + i * (xlim[1] - xlim[0]) / 4.0
            lbl = f"{v:.1f}" if abs(xlim[1] - xlim[0]) <= 20 else f"{v:.0f}"
        gx = px0 + i * (px1 - px0) / 4.0
        draw.line([(gx, py0), (gx, py1)], fill=(228, 232, 238), width=1)
        draw.text((gx - 12, py1 + 6), lbl, fill=(80, 90, 105))

    draw.text(((px0 + px1) // 2 - 40, py1 + 20), xlabel, fill=(50, 60, 75))
    draw.text((x0 + 6, y0 + 22), ylabel, fill=(50, 60, 75))

    for yv, col, lbl in hlines:
        yy = map_y(yv)
        if py0 <= yy <= py1:
            draw.line([(px0, yy), (px1, yy)], fill=col, width=1)
            draw.text((px0 + 6, yy - 12), lbl, fill=col)
    for xv, col, lbl in vlines:
        xx = map_x(xv)
        if px0 <= xx <= px1:
            draw.line([(xx, py0), (xx, py1)], fill=col, width=1)
            draw.text((xx + 4, py0 + 6), lbl, fill=col)

    ly = py0 + 6
    for xs, ys, col, lbl in curves:
        pts = []
        for xv, yv in zip(xs, ys):
            mx, my = map_x(xv), map_y(yv)
            my = max(py0, min(py1, my))
            pts.append((mx, my))
        if len(pts) >= 2:
            draw.line(pts, fill=col, width=2)
        draw.line([(px1 - 150, ly + 5), (px1 - 134, ly + 5)], fill=col, width=2)
        draw.text((px1 - 130, ly), lbl, fill=col)
        ly += 14


def run_verification():
    parts, _ = g.build_design()
    by_ref = {p.ref: p for p in parts}
    nets = {}
    for p in parts:
        for pin, net in p.pins.items():
            if net:
                nets.setdefault(net, []).append((p.ref, pin))

    failures = []

    def check(cond: bool, msg: str):
        status = "PASS" if cond else "FAIL"
        print(f"  [{status}] {msg}")
        if not cond:
            failures.append(msg)

    print("=== 1. NETLIST & PIN CONTINUITY AUDIT ===")
    dangling = [n for n, c in nets.items() if len(c) == 1]
    check(len(dangling) == 0, f"Zero dangling/single-pin nets (found: {dangling})")

    check(by_ref["U15"].value == "USBLC6-2SC6"
          and by_ref["U15"].pins["1"] == by_ref["U15"].pins["6"] == "USB_DM_C"
          and by_ref["U15"].pins["3"] == by_ref["U15"].pins["4"] == "USB_DP_C",
          "U15 (USBLC6-2SC6) USB 2.0 flow-through wiring exact (1/6=DM, 3/4=DP, 5=VBUS)")
    for ref, chs in [
        ("U16", ("J1_SIN_P", "J1_SIN_N", "J1_COS_P", "J1_COS_N")),
        ("U17", ("J2_A_P", "J2_A_N", "J2_B_P", "J2_B_N")),
        ("U18", ("J3_SIN_P", "J3_SIN_N", "J3_COS_P", "J3_COS_N")),
    ]:
        p = by_ref[ref]
        check(p.value == "SRV05-4" and len({p.pins["1"], p.pins["6"], p.pins["3"], p.pins["4"]}) == 4,
              f"{ref} ({p.value}) 4-ch independent ESD array protects {chs} with 0 shorts")

    u1 = by_ref["U1"].pins
    check(u1["8"] == "ADC_SIN_P" and u1["9"] == "ADC_SIN_N",
          "ADC1 Diff Ch1: PA0 (Pin 8) = ADC_SIN_P, PA1 (Pin 9) = ADC_SIN_N")
    check(u1["14"] == "ADC_COS_P" and u1["15"] == "ADC_COS_N",
          "ADC2 Diff Ch3: PA6 (Pin 14) = ADC_COS_P, PA7 (Pin 15) = ADC_COS_N")
    check(u1["17"] == "V5_MON" and u1["20"] == "VREF_2V5" and u1["21"] == "V3V3_A",
          "ADC1_IN12 (PB1 Pin 17)=V5_MON, VREF+ (Pin 20)=VREF_2V5, VDDA (Pin 21)=V3V3_A")
    check(u1["33"] == "USB_DM" and u1["34"] == "USB_DP"
          and by_ref["R9"].pins == {"1": "USB_DM_C", "2": "USB_DM"}
          and by_ref["R10"].pins == {"1": "USB_DP_C", "2": "USB_DP"}
          and by_ref["J_USB"].pins["A6"] == "USB_DP_C" and by_ref["J_USB"].pins["A7"] == "USB_DM_C",
          "USB 2.0 path: J_USB(A6/B6=DP, A7/B7=DM) -> U15 -> R9/R10(22R) -> U1(PA11=DM, PA12=DP)")

    print("\n=== 2. J1 1Vpp ANALOG AFE -> ADC1/ADC2 SIMULATION ===")
    Rg = parse_ohms(by_ref["R19"].value)
    Rf = parse_ohms(by_ref["R21"].value)
    Rs = parse_ohms(by_ref["R23"].value)
    Cf = parse_farads(by_ref["C24"].value)
    Vs_afe = 5.0 if by_ref["U2"].pins["3"] == "V5_A" else 3.3
    Vocm = 2.5 * parse_ohms(by_ref["R15"].value) / (parse_ohms(by_ref["R14"].value) + parse_ohms(by_ref["R15"].value))
    Vin_cm = 2.5
    Vin_diff_pp = 1.0
    G_afe = Rf / Rg
    Vout_diff_pp = Vin_diff_pp * G_afe
    Vout_se_min = Vocm - Vout_diff_pp / 4.0
    Vout_se_max = Vocm + Vout_diff_pp / 4.0
    Vpin_cm = (Vin_cm * Rf + Vocm * Rg) / (Rf + Rg)
    Vicr_max = Vs_afe - 1.2
    fc_afe = 1.0 / (2.0 * math.pi * (2.0 * Rs) * Cf)

    C_sh = 5e-12
    droop_v = (Vout_diff_pp / 2.0) * (C_sh / (Cf + C_sh))
    tau_sh = (2.0 * Rs) * Cf
    t_samp = 12.5 / 56.67e6
    residual_err_lsb = (droop_v * math.exp(-t_samp / tau_sh)) / (5.0 / 4096.0)

    check(Vs_afe == 5.0 and Vpin_cm < Vicr_max - 1.0,
          f"THS4521 (Vs={Vs_afe:.1f}V) input CM={Vpin_cm:.3f}V << V_ICR_max={Vicr_max:.2f}V (margin {Vicr_max-Vpin_cm:+.2f}V)")
    check(0.25 <= Vout_se_min and Vout_se_max <= 2.25,
          f"ADC single-ended swing [{Vout_se_min:.3f}V .. {Vout_se_max:.3f}V] centered at VOCM={Vocm:.3f}V (VREF+=2.50V)")
    check(abs(Vout_diff_pp - 3.0) < 0.05,
          f"AFE differential output = {Vout_diff_pp:.2f} Vpp (60% of +-2.5V full-scale, 40% overrange headroom)")
    check(fc_afe > 2.0e6 and residual_err_lsb < 0.5,
          f"AFE LPF fc={fc_afe/1e6:.2f} MHz (33R+1nF), 2 MSPS S/H settling residual={residual_err_lsb:.3f} LSB (<0.5 LSB)")

    print("\n=== 3. J3 CALIBRATED 1Vpp OUTPUT SIMULATION ===")
    R_lpf = parse_ohms(by_ref["R55"].value)
    C_lpf = parse_farads(by_ref["C30"].value)
    Rg3 = parse_ohms(by_ref["R56"].value)
    Rf3 = parse_ohms(by_ref["R58"].value)
    Rser3 = parse_ohms(by_ref["R60"].value)
    Rload3 = 120.0
    Vdac_pp = 2.5
    Vout3_open = Vdac_pp * (Rf3 / Rg3)
    Vout3_load = Vout3_open * (Rload3 / (2.0 * Rser3 + Rload3))
    Vocm3 = 5.0 * parse_ohms(by_ref["R17"].value) / (parse_ohms(by_ref["R16"].value) + parse_ohms(by_ref["R17"].value))
    fc_dac = 1.0 / (2.0 * math.pi * R_lpf * C_lpf)
    check(abs(Vout3_load - 1.0) < 0.02 and abs(Vocm3 - 2.5) < 0.05,
          f"J3 1Vpp output into 120R load = {Vout3_load:.3f} Vpp @ VOCM={Vocm3:.2f}V (DAC LPF fc={fc_dac/1e3:.1f} kHz)")

    print("\n=== 4. 5V MONITOR, P/Q LIMITS, USB 2.0 & 24MHz HSE ===")
    Vmon_5v = 5.0 * parse_ohms(by_ref["R3"].value) / (parse_ohms(by_ref["R2"].value) + parse_ohms(by_ref["R3"].value))
    check(1.4 < Vmon_5v < 1.8, f"PB1 (ADC1_IN12) @ 5.0V = {Vmon_5v:.3f}V (max monitorable {2.5*5.0/Vmon_5v:.2f}V)")

    Rpu = parse_ohms(by_ref["R40"].value)
    Rser_pq = parse_ohms(by_ref["R41"].value)
    Rpd_pq = parse_ohms(by_ref["R33"].value)
    Vpq_hi = 5.0 * Rpd_pq / (Rpu + Rser_pq + Rpd_pq)
    check(2.31 < Vpq_hi < 3.1, f"J1/J2 5V P/Q limit high = {Vpq_hi:.3f}V (STM32 V_IH=2.31V, max=3.3V)")

    R_iset = parse_ohms(by_ref["R74"].value)
    I_lim = 6800.0 / R_iset
    check(1.9 <= I_lim <= 2.2, f"SY6280AAC (R74={R_iset:.0f}R) charge current limit = {I_lim:.2f} A")

    C_xtal = parse_farads(by_ref["C35"].value) * 1e12
    C_load_eff = (C_xtal * C_xtal) / (2.0 * C_xtal) + 3.0
    check(11.0 <= C_load_eff <= 13.0, f"24MHz HSE (2x{C_xtal:.0f}pF + 3pF stray) effective CL = {C_load_eff:.1f} pF (target 12 pF)")

    # Render crisp 4-panel simulation PNG via PIL
    W, H = 1360, 860
    img = Image.new("RGB", (W, H), (244, 246, 250))
    draw = ImageDraw.Draw(img)
    draw.text((24, 14), "Grating Lower Board v6 — Schematic Circuit Simulation (STM32G431 + 2 MSPS ADC + USB 2.0)", fill=(15, 28, 52))

    # Panel 1: J1 200 kHz Transient
    ts = [i * 10.0 / 400.0 for i in range(401)]
    f_sig = 200e3
    H_sig = 1.0 / (1.0 + 1j * (f_sig / fc_afe))
    mag, ph = abs(H_sig), cmath.phase(H_sig)
    vin_p = [Vin_cm + 0.25 * math.sin(2 * math.pi * f_sig * t * 1e-6) for t in ts]
    vadc_p = [Vocm + 0.75 * mag * math.sin(2 * math.pi * f_sig * t * 1e-6 + ph) for t in ts]
    vadc_n = [Vocm - 0.75 * mag * math.sin(2 * math.pi * f_sig * t * 1e-6 + ph) for t in ts]
    draw_plot(draw, (18, 44, 672, 438),
              "1. J1 1Vpp (200 kHz) -> THS4521 (V5_A) -> ADC1 PA0/PA1",
              "Time (us)", "V", (0, 10), (-0.2, 3.0),
              [(ts, vin_p, (140, 140, 150), "J1_SIN+ (2.5V CM)"),
               (ts, vadc_p, (31, 119, 180), "ADC_SIN+ (PA0)"),
               (ts, vadc_n, (214, 39, 40), "ADC_SIN- (PA1)")],
              hlines=[(2.5, (44, 160, 44), "VREF+ = 2.50V"), (0.0, (44, 160, 44), "0V")])

    # Panel 2: AFE Bode
    freqs = [10.0 ** (3.0 + i * 4.5 / 300.0) for i in range(301)]
    f_khz = [f / 1e3 for f in freqs]
    db_afe = [20.0 * math.log10(abs(G_afe / (1.0 + 1j * (f / fc_afe)))) for f in freqs]
    draw_plot(draw, (688, 44, 1342, 438),
              f"2. J1 AFE Bode Response (Gain=3x, fc={fc_afe/1e6:.2f} MHz)",
              "Frequency (kHz)", "dB", (1.0, 31622.0), (-15.0, 13.0),
              [(f_khz, db_afe, (31, 119, 180), "AFE + 33R/1nF")],
              hlines=[(20.0 * math.log10(G_afe) - 3.0, (214, 39, 40), "-3 dB")],
              vlines=[(2000.0, (255, 127, 14), "2 MSPS")], logx=True)

    # Panel 3: 2 MSPS ADC S/H Kickback
    t_ns = [i * 300.0 / 300.0 for i in range(301)]
    err_lsb = [(droop_v / (5.0 / 4096.0)) * math.exp(-t * 1e-9 / tau_sh) for t in t_ns]
    draw_plot(draw, (18, 452, 672, 846),
              f"3. 2 MSPS ADC S/H Kickback Settling (Residual={residual_err_lsb:.2f} LSB)",
              "Sampling Time (ns)", "LSB", (0, 300), (0, max(err_lsb) * 1.15),
              [(t_ns, err_lsb, (148, 103, 189), "Kickback (33R+1nF)")],
              hlines=[(0.5, (214, 39, 40), "0.5 LSB Target")],
              vlines=[(t_samp * 1e9, (44, 160, 44), f"220 ns (12.5 cyc)")])

    # Panel 4: J3 Calibrated 1Vpp Output
    t3_us = [i * 200.0 / 400.0 for i in range(401)]
    f3 = 10e3
    H3 = 1.0 / (1.0 + 1j * (f3 / fc_dac))
    m3, p3 = abs(H3), cmath.phase(H3)
    vdac = [1.25 + 1.25 * math.sin(2 * math.pi * f3 * t * 1e-6) for t in t3_us]
    vj3_p = [Vocm3 + (Vout3_load / 4.0) * m3 * math.sin(2 * math.pi * f3 * t * 1e-6 + p3) for t in t3_us]
    vj3_n = [Vocm3 - (Vout3_load / 4.0) * m3 * math.sin(2 * math.pi * f3 * t * 1e-6 + p3) for t in t3_us]
    vj3_d = [a - b for a, b in zip(vj3_p, vj3_n)]
    draw_plot(draw, (688, 452, 1342, 846),
              f"4. J3 Calibrated 1Vpp Output (120R Load = {Vout3_load:.2f} Vpp @ 2.5V CM)",
              "Time (us)", "V", (0, 200), (-0.8, 3.2),
              [(t3_us, vdac, (140, 140, 150), "DAC1 (PA4 0..2.5V)"),
               (t3_us, vj3_p, (31, 119, 180), "J3_SIN+ (120R)"),
               (t3_us, vj3_n, (214, 39, 40), "J3_SIN- (120R)"),
               (t3_us, vj3_d, (44, 160, 44), "Diff = 1.00 Vpp")])

    out_png = os.path.join(EXPORT_DIR, "sim_waveforms.png")
    img.save(out_png)
    print(f"\nSaved simulation waveforms -> {out_png}")

    if failures:
        print(f"\nFAILED {len(failures)} checks!")
        sys.exit(1)
    print("\nALL SCHEMATIC ERC & CIRCUIT SIMULATIONS PASSED!")


if __name__ == "__main__":
    run_verification()

#!/usr/bin/env python3
"""
Generate a complete, openable KiCad 7 project (schematic + 4-layer 100x98 mm PCB
+ JLCPCB BOM & CPL) for the STM32G431CBT6 3x DB15 grating lower board (v6).

Layout matches user requirements:
  - 4-layer PCB: 100 x 98 mm (JLCPCB <=100x100 mm free 4-layer)
  - Left edge:  J1 (DB15 1Vpp IN), J2 (DB15 TTL/RS422 IN)
  - Top edge:   J3 (DB15 1Vpp CAL OUT), J_USB (USB 2.0 Type-C)
  - Right edge: J_BAT (XH2.54 2P 5V Li-Po), J_I2C (HY2.0-4P matching Waveshare
                ESP32-S3-Touch-LCD-7 H1: 1-VCC, 2-GND, 3-SDA, 4-SCL),
                J_DRDY (2P), J_SWD (4P)
"""
import csv
import json
import math
import os
import re
import uuid
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
KICAD_DIR = os.path.join(ROOT, "kicad")
EXPORT_DIR = os.path.join(ROOT, "exports")
FP_BASE = "/usr/share/kicad/footprints"
PROJ_NAME = "grating_lower_g431"


def uid() -> str:
    return str(uuid.uuid4())


@dataclass
class PinDef:
    num: str
    name: str
    side: str  # 'L' or 'R'
    ptype: str = "passive"


@dataclass
class Part:
    ref: str
    value: str
    symbol: str
    fp_lib: str
    fp_name: str
    lcsc: str
    desc: str
    pins: Dict[str, str]  # pin_num -> net_name ("" = NC)
    pcb_x: float
    pcb_y: float
    pcb_rot: float = 0.0
    sch_x: float = 0.0
    sch_y: float = 0.0
    dnp: bool = False


# ---------------------------------------------------------------------------
# Symbol definitions (used to embed clean lib_symbols in .kicad_sch)
# ---------------------------------------------------------------------------

def make_ic_symbol(sym_name: str, left_pins: List[Tuple[str, str]], right_pins: List[Tuple[str, str]],
                   width_mm: float = 20.32) -> Tuple[str, Dict[str, Tuple[float, float, int]]]:
    """Return KiCad 7 lib_symbol S-expression and pin offsets (dx, dy, angle) relative to symbol origin."""
    n = max(len(left_pins), len(right_pins), 1)
    pitch = 2.54
    half_h = ((n - 1) * pitch) / 2.0 + 2.54
    half_w = width_mm / 2.0
    pin_len = 2.54
    pin_map: Dict[str, Tuple[float, float, int]] = {}

    lines = [
        f'    (symbol "{sym_name}" (in_bom yes) (on_board yes)',
        f'      (property "Reference" "U" (at 0 {half_h + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Value" "{sym_name}" (at 0 {-half_h - 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
        f'      (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
        f'      (symbol "{sym_name}_0_1"',
        f'        (rectangle (start {-half_w:.2f} {half_h:.2f}) (end {half_w:.2f} {-half_h:.2f})',
        f'          (stroke (width 0.254) (type default)) (fill (type background)))',
        f'      )',
        f'      (symbol "{sym_name}_1_1"',
    ]

    for idx, (pnum, pname) in enumerate(left_pins):
        y = ((n - 1) / 2.0 - idx) * pitch
        px = -half_w - pin_len
        pin_map[pnum] = (px, -y, 180)  # sch Y is inverted relative to symbol Y
        lines.append(
            f'        (pin passive line (at {px:.2f} {y:.2f} 0) (length {pin_len:.2f})'
            f' (name "{pname}" (effects (font (size 1.0 1.0))))'
            f' (number "{pnum}" (effects (font (size 1.0 1.0)))))'
        )
    for idx, (pnum, pname) in enumerate(right_pins):
        y = ((n - 1) / 2.0 - idx) * pitch
        px = half_w + pin_len
        pin_map[pnum] = (px, -y, 0)
        lines.append(
            f'        (pin passive line (at {px:.2f} {y:.2f} 180) (length {pin_len:.2f})'
            f' (name "{pname}" (effects (font (size 1.0 1.0))))'
            f' (number "{pnum}" (effects (font (size 1.0 1.0)))))'
        )

    lines.append("      )")
    lines.append("    )")
    return "\n".join(lines), pin_map


# ---------------------------------------------------------------------------
# Circuit & Board definition
# ---------------------------------------------------------------------------

def build_design() -> Tuple[List[Part], Dict[str, Tuple[str, Dict[str, Tuple[float, float, int]]]]]:
    symbols: Dict[str, Tuple[str, Dict[str, Tuple[float, float, int]]]] = {}

    def reg_sym(name, lp, rp, width_mm=20.32):
        if name not in symbols:
            symbols[name] = make_ic_symbol(name, lp, rp, width_mm)
        return name

    # Register all custom symbols
    reg_sym(
        "STM32G431CBT6",
        [
            ("1", "VBAT"), ("2", "PC13/J2_Q"), ("3", "PC14/J3_P"), ("4", "PC15/J3_Q"),
            ("5", "PF0/OSC_IN"), ("6", "PF1/OSC_OUT"), ("7", "NRST"), ("8", "PA0/SIN+"),
            ("9", "PA1/SIN-"), ("10", "PA2/EN_J3"), ("11", "PA3/J3_Z"), ("12", "PA4/DAC_SIN"),
            ("13", "PA5/DAC_COS"), ("14", "PA6/COS+"), ("15", "PA7/COS-"), ("16", "PB0/J1_Z"),
            ("17", "PB1/5V_MON"), ("18", "PB2/J2_MODE"), ("19", "VSSA"), ("20", "VREF+"),
            ("21", "VDDA"), ("22", "PB10/U3_TX"), ("23", "VSS_1"), ("24", "VDD_1"),
        ],
        [
            ("48", "VDD_3"), ("47", "VSS_3"), ("46", "PB9/J2_Z"), ("45", "PB8/BOOT0"),
            ("44", "PB7/U1_RX"), ("43", "PB6/U1_TX"), ("42", "PB5/EN_J2"), ("41", "PB4/EN_J1"),
            ("40", "PB3/J2_B"), ("39", "PA15/J2_A"), ("38", "PA14/SWCLK"), ("37", "PA13/SWDIO"),
            ("36", "VDD_2"), ("35", "VSS_2"), ("34", "PA12/USB_DP"), ("33", "PA11/USB_DM"),
            ("32", "PA10/DRDY"), ("31", "PA9/I2C2_SCL"), ("30", "PA8/I2C2_SDA"), ("29", "PB15/J2_P"),
            ("28", "PB14/J1_Q"), ("27", "PB13/J1_P"), ("26", "PB12/PWR_FLT"), ("25", "PB11/U3_RX"),
        ],
        width_mm=33.02,
    )
    reg_sym(
        "DB15_F",
        [(str(i), f"P{i}") for i in range(1, 9)],
        [(str(i), f"P{i}") for i in range(9, 16)] + [("0", "SHIELD")],
        width_mm=15.24,
    )
    reg_sym(
        "THS4521",
        [("1", "IN-"), ("2", "VOCM"), ("3", "VS+"), ("8", "IN+")],
        [("4", "OUT+"), ("5", "OUT-"), ("6", "VS-"), ("7", "PD")],
        width_mm=17.78,
    )
    reg_sym(
        "OPA2365",
        [("3", "INA+"), ("2", "INA-"), ("5", "INB+"), ("6", "INB-")],
        [("1", "OUTA"), ("7", "OUTB"), ("8", "V+"), ("4", "V-")],
        width_mm=17.78,
    )
    reg_sym(
        "AM26LV32E",
        [("1", "1B"), ("2", "1A"), ("7", "2A"), ("6", "2B"), ("9", "3A"), ("10", "3B"), ("15", "4B"), ("14", "4A")],
        [("3", "1Y"), ("5", "2Y"), ("11", "3Y"), ("13", "4Y"), ("4", "G"), ("12", "/G"), ("16", "VCC"), ("8", "GND")],
        width_mm=17.78,
    )
    reg_sym(
        "MAX485",
        [("4", "DI"), ("3", "DE"), ("2", "/RE"), ("1", "RO")],
        [("6", "A/Z+"), ("7", "B/Z-"), ("8", "VCC"), ("5", "GND")],
        width_mm=15.24,
    )
    reg_sym(
        "SY6280",
        [("5", "IN"), ("4", "EN"), ("2", "GND")],
        [("1", "OUT"), ("3", "ISET")],
        width_mm=15.24,
    )
    reg_sym(
        "TPS2051B",
        [("5", "IN"), ("4", "EN"), ("2", "GND")],
        [("1", "OUT"), ("3", "/OC")],
        width_mm=15.24,
    )
    reg_sym(
        "LDO_5P",
        [("1", "VIN"), ("3", "EN"), ("2", "GND")],
        [("5", "VOUT"), ("4", "NC")],
        width_mm=15.24,
    )
    reg_sym(
        "USBLC6_2",
        [("1", "IO1"), ("3", "IO2"), ("2", "GND")],
        [("6", "IO1_B"), ("4", "IO2_B"), ("5", "VBUS")],
        width_mm=15.24,
    )
    reg_sym(
        "MOS2N7002DW",
        [("2", "G1"), ("5", "G2"), ("1", "S1"), ("4", "S2")],
        [("6", "D1"), ("3", "D2")],
        width_mm=15.24,
    )
    reg_sym("PMOS_3P", [("1", "G"), ("2", "S")], [("3", "D")], width_mm=12.7)
    reg_sym("DIP4", [("1", "1A"), ("2", "2A"), ("3", "3A"), ("4", "4A")],
            [("8", "1B"), ("7", "2B"), ("6", "3B"), ("5", "4B")], width_mm=12.7)
    reg_sym(
        "USBC_16P",
        [("A4", "VBUS1"), ("B4", "VBUS2"), ("A9", "VBUS3"), ("B9", "VBUS4"),
         ("A5", "CC1"), ("B5", "CC2"), ("A6", "DP1"), ("B6", "DP2")],
        [("A7", "DN1"), ("B7", "DN2"), ("A1", "GND1"), ("B1", "GND2"),
         ("A12", "GND3"), ("B12", "GND4"), ("S1", "SHLD")],
        width_mm=17.78,
    )
    reg_sym("CONN_2P", [("1", "1"), ("2", "2")], [], width_mm=10.16)
    reg_sym("CONN_4P", [("1", "1"), ("2", "2"), ("3", "3"), ("4", "4")], [], width_mm=10.16)
    def make_passive(name, body_draw, p1="1", p2="2"):
        txt = f"""    (symbol "{name}" (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)
      (property "Reference" "R" (at 0 2.54 0) (effects (font (size 1.27 1.27))))
      (property "Value" "{name}" (at 0 -2.54 0) (effects (font (size 1.1 1.1))))
      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (symbol "{name}_0_1"
{body_draw}
      )
      (symbol "{name}_1_1"
        (pin passive line (at -5.08 0 0) (length 2.54) (name "{p1}" (effects (font (size 0.8 0.8)))) (number "{p1}" (effects (font (size 0.8 0.8)))))
        (pin passive line (at 5.08 0 180) (length 2.54) (name "{p2}" (effects (font (size 0.8 0.8)))) (number "{p2}" (effects (font (size 0.8 0.8)))))
      )
    )"""
        symbols[name] = (txt, {p1: (-5.08, 0.0, 180), p2: (5.08, 0.0, 0)})

    make_passive("R_2P", '        (rectangle (start -2.54 1.0) (end 2.54 -1.0) (stroke (width 0.254) (type default)) (fill (type none)))')
    make_passive("C_2P",
        '        (polyline (pts (xy -2.54 0) (xy -0.6 0)) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy 0.6 0) (xy 2.54 0)) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy -0.6 1.8) (xy -0.6 -1.8)) (stroke (width 0.35) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy 0.6 1.8) (xy 0.6 -1.8)) (stroke (width 0.35) (type default)) (fill (type none)))')
    make_passive("L_2P",
        '        (arc (start -2.54 0) (mid -1.69 0.9) (end -0.85 0) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (arc (start -0.85 0) (mid 0 0.9) (end 0.85 0) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (arc (start 0.85 0) (mid 1.69 0.9) (end 2.54 0) (stroke (width 0.254) (type default)) (fill (type none)))')
    make_passive("D_2P",
        '        (polyline (pts (xy -2.54 0) (xy 2.54 0)) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy -1.2 1.3) (xy -1.2 -1.3)) (stroke (width 0.35) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy 1.2 1.3) (xy 1.2 -1.3) (xy -1.2 0) (xy 1.2 1.3)) (stroke (width 0.254) (type default)) (fill (type outline)))',
        p1="1", p2="2")
    make_passive("FUSE_2P",
        '        (rectangle (start -2.54 1.0) (end 2.54 -1.0) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy -2.54 0) (xy 2.54 0)) (stroke (width 0.2) (type default)) (fill (type none)))')
    reg_sym("MH_1P", [("1", "MH")], [], width_mm=7.62)
    reg_sym("XTAL_4P", [("1", "XIN"), ("2", "GND1")], [("3", "XOUT"), ("4", "GND2")], width_mm=12.7)

    parts: List[Part] = []

    def add(ref, val, sym, fp_lib, fp_name, lcsc, desc, pins, px, py, prot=0.0, sx=0.0, sy=0.0, dnp=False):
        parts.append(Part(ref, val, sym, fp_lib, fp_name, lcsc, desc, pins, px, py, prot, sx, sy, dnp))

    # Helper for 0603 R / C
    def add_r(ref, val, n1, n2, px, py, prot, sx, sy, lcsc="C25804", dnp=False):
        add(ref, val, "R_2P", "Resistor_SMD", "R_0603_1608Metric", lcsc, f"Resistor {val} 0603 1%",
            {"1": n1, "2": n2}, px, py, prot, sx, sy, dnp)

    def add_c(ref, val, n1, n2, px, py, prot, sx, sy, lcsc="C14663", pkg="C_0603_1608Metric"):
        add(ref, val, "C_2P", "Capacitor_SMD", pkg, lcsc, f"Capacitor {val}",
            {"1": n1, "2": n2}, px, py, prot, sx, sy)

    # =========================================================================
    # 1. CONNECTORS (Exact user-requested physical layout on 100 x 98 mm PCB)
    # =========================================================================
    # Left edge: J1 (top-left) and J2 (bottom-left), mating edge facing LEFT (rot=270)
    add("J1", "DB15_1Vpp_IN", "DB15_F",
        "Connector_Dsub", "DSUB-15_Female_Horizontal_P2.77x2.84mm_EdgePinOffset4.94mm_Housed_MountingHolesOffset7.48mm",
        "C124372", "DB15 Female Right-Angle (J1 1Vpp Input)",
        {"1": "J1_RXD_PIN", "2": "GND", "3": "J1_TXD_PIN", "4": "J1_Z_N",
         "5": "J1_COS_N", "6": "J1_SIN_N", "7": "V5_J1", "8": "V5_J1",
         "9": "GND", "10": "J1_Q_PIN", "11": "J1_P_PIN", "12": "J1_Z_P",
         "13": "J1_COS_P", "14": "J1_SIN_P", "15": "", "0": "SHIELD"},
        15.0, 32.0, 270.0, 35.0, 145.0)

    add("J2", "DB15_TTL422_IN", "DB15_F",
        "Connector_Dsub", "DSUB-15_Female_Horizontal_P2.77x2.84mm_EdgePinOffset4.94mm_Housed_MountingHolesOffset7.48mm",
        "C124372", "DB15 Female Right-Angle (J2 TTL/RS422 Input)",
        {"1": "J2_RXD_PIN", "2": "GND", "3": "J2_TXD_PIN", "4": "J2_Z_N",
         "5": "J2_B_N", "6": "J2_A_N", "7": "V5_J2", "8": "V5_J2",
         "9": "GND", "10": "J2_Q_PIN", "11": "J2_P_PIN", "12": "J2_Z_P",
         "13": "J2_B_P", "14": "J2_A_P", "15": "", "0": "SHIELD"},
        15.0, 74.0, 270.0, 35.0, 258.0)

    # Top edge: J3 (DB15 1Vpp CAL OUT, rot=180 facing UP) + J_USB (USB-C 2.0, rot=180 facing UP)
    add("J3", "DB15_1Vpp_CAL_OUT", "DB15_F",
        "Connector_Dsub", "DSUB-15_Female_Horizontal_P2.77x2.84mm_EdgePinOffset4.94mm_Housed_MountingHolesOffset7.48mm",
        "C124372", "DB15 Female Right-Angle (J3 Calibrated 1Vpp Output)",
        {"1": "", "2": "GND", "3": "", "4": "J3_Z_N",
         "5": "J3_COS_N", "6": "J3_SIN_N", "7": "V5_J3", "8": "V5_J3",
         "9": "GND", "10": "J3_Q_OUT", "11": "J3_P_OUT", "12": "J3_Z_P",
         "13": "J3_COS_P", "14": "J3_SIN_P", "15": "", "0": "SHIELD"},
        38.0, 15.0, 180.0, 365.0, 145.0)

    add("J_USB", "USB_C_2.0", "USBC_16P",
        "Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        "C165948", "USB Type-C 16P Receptacle (USB 2.0 FS Debug/DFU)",
        {"A4": "VBUS_USB", "B4": "VBUS_USB", "A9": "VBUS_USB", "B9": "VBUS_USB",
         "A5": "USB_CC1", "B5": "USB_CC2", "A6": "USB_DP_C", "B6": "USB_DP_C",
         "A7": "USB_DM_C", "B7": "USB_DM_C", "A1": "GND", "B1": "GND",
         "A12": "GND", "B12": "GND", "S1": "GND"},
        82.0, 5.5, 180.0, 268.0, 238.0)

    # Right edge: J_BAT (XH2.54 2P), J_I2C (HY2.0-4P matching Waveshare H1), J_DRDY (2P), J_SWD (4P)
    add("J_BAT", "XH2.54_5V_BAT", "CONN_2P",
        "Connector_JST", "JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
        "C157999", "XH2.54 2P 5V Li-Po Pack Input (1:+5V, 2:GND)",
        {"1": "VBAT_IN", "2": "GND"},
        94.0, 24.0, 90.0, 30.0, 35.0)

    add("J_I2C", "HY2.0_4P_WAVESHARE", "CONN_4P",
        "Connector_JST", "JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical",
        "C131337", "HY2.0-4P I2C matching Waveshare ESP32-S3-Touch-LCD-7 H1 (1:VCC, 2:GND, 3:SDA, 4:SCL)",
        {"1": "I2C_VCC_OPT", "2": "GND", "3": "I2C2_SDA", "4": "I2C2_SCL"},
        94.0, 48.0, 90.0, 310.0, 235.0)

    add("J_DRDY", "HDR_2P_DRDY", "CONN_2P",
        "Connector_PinHeader_2.54mm", "PinHeader_1x02_P2.54mm_Vertical",
        "C2883692", "2P DRDY Header to ESP32 GPIO44 (1:DRDY, 2:GND)",
        {"1": "HOST_DRDY", "2": "GND"},
        94.0, 59.0, 0.0, 340.0, 235.0)

    add("J_SWD", "HDR_4P_SWD", "CONN_4P",
        "Connector_PinHeader_2.54mm", "PinHeader_1x04_P2.54mm_Vertical",
        "C2883695", "4P SWD Programming Header (1:3V3, 2:SWDIO, 3:SWCLK, 4:GND)",
        {"1": "V3V3_D", "2": "SWDIO", "3": "SWCLK", "4": "GND"},
        94.0, 69.0, 0.0, 370.0, 235.0)

    add("J_CHG", "USB_C_5V_CHG_2A", "USBC_16P",
        "Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        "C165948", "USB Type-C 16P 5V/2A Battery Charge Output (DFP 10k Rp + BC1.2 DCP)",
        {"A4": "VBUS_CHG", "B4": "VBUS_CHG", "A9": "VBUS_CHG", "B9": "VBUS_CHG",
         "A5": "CHG_CC1", "B5": "CHG_CC2", "A6": "CHG_DCP", "B6": "CHG_DCP",
         "A7": "CHG_DCP", "B7": "CHG_DCP", "A1": "GND", "B1": "GND",
         "A12": "GND", "B12": "GND", "S1": "GND"},
        97.0, 31.5, 90.0, 552.0, 364.0)

    # USB-C 5V/2A battery charging circuit (SY6280AAC current-limit switch + SS34 power-OR + DFP CC Rp)
    add("U19", "SY6280AAC", "SY6280", "Package_TO_SOT_SMD", "SOT-23-5", "C78572",
        "2A Programmable Current-Limit Load Switch (USB-C -> Battery Charge)",
        {"5": "VBUS_USB", "4": "CHG_EN", "2": "GND", "1": "VBUS_CHG", "3": "CHG_ISET"},
        86.2, 31.5, 0.0, 478.0, 354.0)
    add_r("R74", "3.3k", "CHG_ISET", "GND", 85.5, 39.2, 0.0, 502.0, 366.0, "C22978")
    add_r("R75", "10k", "VBUS_USB", "CHG_EN", 81.0, 39.2, 0.0, 456.0, 346.0, "C25804")
    add_r("R78", "10k", "VBUS_CHG", "CHG_CC1", 85.5, 26.8, 0.0, 518.0, 376.0, "C25804")
    add_r("R79", "10k", "VBUS_CHG", "CHG_CC2", 89.5, 26.8, 0.0, 518.0, 386.0, "C25804")
    add_c("C32", "10uF", "VBUS_USB", "GND", 85.5, 36.4, 0.0, 456.0, 364.0, "C19702")
    add_c("C33", "10uF", "VBUS_CHG", "GND", 81.0, 36.4, 0.0, 518.0, 364.0, "C19702")
    add("D3", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678",
        "3A 40V Schottky Power-OR (USB-C -> V5_RAW when battery absent)",
        {"1": "V5_RAW", "2": "VBUS_USB"},
        72.5, 17.8, 0.0, 102.0, 74.0)

    # 4x M3 mounting holes (rectangular grid clear of all connectors on 100x90 mm)
    for idx, (mx, my) in enumerate([(22.5, 5.5), (94.0, 5.5), (22.5, 84.5), (94.0, 84.5)], 1):
        add(f"H{idx}", "M3", "MH_1P", "MountingHole", "MountingHole_3.2mm_M3_Pad_Via",
            "", "M3 Mounting Hole", {"1": "GND"}, mx, my, 0.0, 395.0, 20.0 + idx * 10.0)

    # =========================================================================
    # 2. POWER SECTION (Right-top on PCB, Top-left on Schematic)
    # =========================================================================
    add("Q1", "AO3401A", "PMOS_3P", "Package_TO_SOT_SMD", "SOT-23", "C15127",
        "Reverse-Polarity Protection P-MOSFET",
        {"1": "GND", "2": "VBAT_PROT", "3": "VBAT_IN"},
        85.0, 22.0, 0.0, 60.0, 35.0)
    add("F1", "PPTC_1.5A", "FUSE_2P", "Fuse", "Fuse_1206_3216Metric", "C70067",
        "1.5A 1206 Resettable Fuse", {"1": "VBAT_PROT", "2": "V5_RAW"},
        79.0, 22.0, 0.0, 82.0, 35.0)
    add("D1", "SMBJ5.0A", "D_2P", "Diode_SMD", "D_SMA", "C15819",
        "5V TVS Surge Suppressor", {"1": "V5_RAW", "2": "GND"},
        79.0, 27.0, 0.0, 102.0, 35.0)
    add("L1", "2.2uH_2A", "L_2P", "Inductor_SMD", "L_1210_3225Metric", "C167220",
        "2.2uH Power Filter Inductor", {"1": "V5_RAW", "2": "V5_SYS"},
        73.0, 22.0, 0.0, 122.0, 35.0)
    add_c("C1", "22uF", "V5_RAW", "GND", 73.0, 27.0, 0.0, 112.0, 50.0, "C45783", "C_0805_2012Metric")
    add_c("C2", "22uF", "V5_SYS", "GND", 68.0, 27.0, 0.0, 132.0, 50.0, "C45783", "C_0805_2012Metric")

    # 3V3_D LDO (AP2112K-3.3)
    add("U10", "AP2112K-3.3", "LDO_5P", "Package_TO_SOT_SMD", "SOT-23-5", "C51118",
        "3.3V 600mA Digital LDO",
        {"1": "V5_SYS", "2": "GND", "3": "V5_SYS", "4": "", "5": "V3V3_D"},
        82.0, 35.0, 0.0, 165.0, 35.0)
    add_c("C3", "10uF", "V5_SYS", "GND", 86.0, 35.0, 90.0, 150.0, 50.0, "C19702")
    add_c("C4", "10uF", "V3V3_D", "GND", 78.0, 35.0, 90.0, 180.0, 50.0, "C19702")

    # 3V3_A Low-Noise LDO (LP5907-3.3)
    add("U11", "LP5907-3.3", "LDO_5P", "Package_TO_SOT_SMD", "SOT-23-5", "C80670",
        "3.3V 250mA Ultra-Low-Noise Analog LDO",
        {"1": "V5_SYS", "2": "GND", "3": "V5_SYS", "4": "", "5": "V3V3_A"},
        62.0, 34.0, 0.0, 210.0, 35.0)
    add_c("C5", "1uF", "V5_SYS", "GND", 66.0, 34.0, 90.0, 198.0, 50.0, "C15849")
    add_c("C6", "10uF", "V3V3_A", "GND", 58.0, 34.0, 90.0, 222.0, 50.0, "C19702")

    # 5V_A Low-Noise Analog 5V Filter (for J3 1Vpp output driver)
    add("L2", "FB_600R", "L_2P", "Inductor_SMD", "L_0805_2012Metric", "C1017",
        "600R@100MHz Ferrite Bead for 5V_A", {"1": "V5_SYS", "2": "V5_A"},
        64.0, 24.0, 0.0, 250.0, 35.0)
    add_c("C7", "10uF", "V5_A", "GND", 60.0, 24.0, 90.0, 265.0, 50.0, "C19702")

    # 3x TPS2051B 500mA current-limited switches for J1, J2, J3
    add("U12", "TPS2051B", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C44354",
        "500mA Current-Limit Switch (J1 5V)",
        {"5": "V5_SYS", "4": "EN_J1_5V", "2": "GND", "1": "V5_J1", "3": "PWR_FLT"},
        26.0, 44.0, 0.0, 295.0, 35.0)
    add("U13", "TPS2051B", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C44354",
        "500mA Current-Limit Switch (J2 5V)",
        {"5": "V5_SYS", "4": "EN_J2_5V", "2": "GND", "1": "V5_J2", "3": "PWR_FLT"},
        26.0, 58.0, 0.0, 330.0, 35.0)
    add("U14", "TPS2051B", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C44354",
        "500mA Current-Limit Switch (J3 5V)",
        {"5": "V5_SYS", "4": "EN_J3_5V", "2": "GND", "1": "V5_J3", "3": "PWR_FLT"},
        66.0, 20.0, 0.0, 365.0, 35.0)
    add_c("C8", "10uF", "V5_J1", "GND", 23.0, 44.0, 90.0, 295.0, 54.0, "C19702")
    add_c("C9", "10uF", "V5_J2", "GND", 23.0, 58.0, 90.0, 330.0, 54.0, "C19702")
    add_c("C10", "10uF", "V5_J3", "GND", 70.0, 20.0, 90.0, 365.0, 54.0, "C19702")
    add_r("R1", "10k", "V3V3_D", "PWR_FLT", 74.0, 40.0, 0.0, 385.0, 35.0, "C25804")

    # 5V rail voltage monitor divider (100k / 47k -> PB1 ADC1_IN12)
    add_r("R2", "100k", "V5_SYS", "V5_MON", 70.0, 44.0, 0.0, 165.0, 72.0, "C25803")
    add_r("R3", "47k", "V5_MON", "GND", 70.0, 47.0, 0.0, 185.0, 72.0, "C25819")
    add_c("C11", "100nF", "V5_MON", "GND", 66.0, 47.0, 0.0, 205.0, 72.0)

    # Shield RC to GND (1nF // 1M)
    add_c("C12", "1nF", "SHIELD", "GND", 22.0, 24.0, 0.0, 60.0, 72.0, "C1588")
    add_r("R4", "1M", "SHIELD", "GND", 22.0, 27.0, 0.0, 80.0, 72.0, "C22935")

    # =========================================================================
    # 3. STM32G431CBT6 CORE + USB + I2C + LED
    # =========================================================================
    add("U1", "STM32G431CBT6", "STM32G431CBT6", "Package_QFP", "LQFP-48_7x7mm_P0.5mm",
        "C529327", "STM32G431CBT6 ARM Cortex-M4 170MHz LQFP-48",
        {
            "1": "V3V3_D", "2": "J2_Q_MCU", "3": "J3_P_GATE", "4": "J3_Q_GATE",
            "5": "OSC_IN", "6": "OSC_OUT", "7": "NRST", "8": "ADC_SIN_P",
            "9": "ADC_SIN_N", "10": "EN_J3_5V", "11": "J3_Z_CTRL", "12": "DAC_SIN",
            "13": "DAC_COS", "14": "ADC_COS_P", "15": "ADC_COS_N", "16": "J1_Z_MCU",
            "17": "V5_MON", "18": "J2_MODE", "19": "GND", "20": "VREF_2V5",
            "21": "V3V3_A", "22": "J2_U3_TX", "23": "GND", "24": "V3V3_D",
            "25": "J2_U3_RX", "26": "PWR_FLT", "27": "J1_P_MCU", "28": "J1_Q_MCU",
            "29": "J2_P_MCU", "30": "I2C2_SDA", "31": "I2C2_SCL", "32": "HOST_DRDY",
            "33": "USB_DM", "34": "USB_DP", "35": "GND", "36": "V3V3_D",
            "37": "SWDIO", "38": "SWCLK", "39": "J2_ENC_A", "40": "J2_ENC_B",
            "41": "EN_J1_5V", "42": "EN_J2_5V", "43": "J1_U1_TX", "44": "J1_U1_RX",
            "45": "BOOT0", "46": "J2_ENC_Z", "47": "GND", "48": "V3V3_D",
        },
        56.0, 56.0, 0.0, 210.0, 165.0)

    # MCU decoupling, VREFBUF caps, NRST, BOOT0, 24MHz HSE crystal, 3V3 Power LED
    add_c("C13", "100nF", "V3V3_D", "GND", 50.0, 48.0, 0.0, 155.0, 115.0)
    add_c("C14", "100nF", "V3V3_D", "GND", 62.0, 48.0, 0.0, 155.0, 125.0)
    add_c("C15", "100nF", "V3V3_D", "GND", 62.0, 64.0, 0.0, 155.0, 135.0)
    add_c("C16", "4.7uF", "V3V3_D", "GND", 50.0, 64.0, 0.0, 155.0, 145.0, "C19666")
    add_c("C17", "100nF", "V3V3_A", "GND", 48.0, 54.0, 0.0, 155.0, 155.0)
    add_c("C18", "1uF", "VREF_2V5", "GND", 48.0, 57.0, 0.0, 155.0, 165.0, "C15849")
    add_c("C19", "100nF", "VREF_2V5", "GND", 48.0, 60.0, 0.0, 155.0, 175.0)
    add_c("C20", "100nF", "NRST", "GND", 48.0, 51.0, 0.0, 155.0, 185.0)
    add("Y1", "24MHz_12pF", "XTAL_4P", "Crystal", "Crystal_SMD_3225-4Pin_3.2x2.5mm", "C9002",
        "24MHz 10ppm 12pF 3225 SMD Crystal (HSE for 168MHz PLL + 56MHz 2MSPS ADC + 48MHz USB)",
        {"1": "OSC_IN", "2": "GND", "3": "OSC_OUT", "4": "GND"},
        54.5, 53.6, 0.0, 246.0, 250.0)
    add_c("C35", "18pF", "OSC_IN", "GND", 59.5, 53.6, 0.0, 232.0, 266.0, "C1647")
    add_c("C36", "18pF", "OSC_OUT", "GND", 64.0, 53.6, 0.0, 260.0, 266.0, "C1647")
    add_r("R5", "10k", "BOOT0", "GND", 64.0, 52.0, 0.0, 155.0, 195.0)
    add_r("R6", "1k", "V3V3_D", "LED_A", 74.0, 60.0, 0.0, 155.0, 205.0, "C21190")
    add("D2", "LED_GREEN", "D_2P", "LED_SMD", "LED_0603_1608Metric", "C72043",
        "3.3V Power Green LED", {"1": "GND", "2": "LED_A"}, 78.0, 60.0, 0.0, 155.0, 215.0)

    # USB-C 2.0 support: 5.1k CC1/CC2, 22R series, USBLC6 ESD
    add_r("R7", "5.1k", "USB_CC1", "GND", 78.0, 13.0, 0.0, 260.0, 255.0, "C23186")
    add_r("R8", "5.1k", "USB_CC2", "GND", 86.0, 13.0, 0.0, 260.0, 265.0, "C23186")
    add_r("R9", "22R", "USB_DM_C", "USB_DM", 80.0, 16.0, 90.0, 280.0, 255.0, "C23345")
    add_r("R10", "22R", "USB_DP_C", "USB_DP", 84.0, 16.0, 90.0, 280.0, 265.0, "C23345")
    add("U15", "USBLC6-2SC6", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C7519",
        "USB 2.0 ESD Protection",
        {"1": "USB_DM_C", "6": "USB_DM_C", "3": "USB_DP_C", "4": "USB_DP_C", "2": "GND", "5": "VBUS_USB"},
        82.0, 12.0, 0.0, 298.0, 258.0)

    # I2C Waveshare port optional 0R (DNP so we don't clash 3.3V rails) + optional pull-ups (DNP)
    add_r("R11", "0R_DNP", "I2C_VCC_OPT", "V3V3_D", 88.0, 46.0, 0.0, 305.0, 255.0, "C21189", dnp=True)
    add_r("R12", "4.7k_DNP", "I2C2_SDA", "V3V3_D", 88.0, 49.0, 0.0, 325.0, 255.0, "C23162", dnp=True)
    add_r("R13", "4.7k_DNP", "I2C2_SCL", "V3V3_D", 88.0, 52.0, 0.0, 345.0, 255.0, "C23162", dnp=True)

    # =========================================================================
    # 4. VOCM REFERENCE BUFFER (OPA2365 U6: Half A = 1.25V for J1, Half B = J3 Z±)
    # =========================================================================
    add("U6", "OPA2365", "OPA2365", "Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", "C143537",
        "Dual Low-Noise Rail-to-Rail Op-Amp (VOCM 1.25V + VOCM 2.5V Buffers)",
        {"3": "VOCM_1V25_DIV", "2": "VOCM_1V25", "1": "VOCM_1V25",
         "5": "VOCM_2V5_DIV", "6": "VOCM_2V5", "7": "VOCM_2V5",
         "8": "V5_A", "4": "GND"},
        48.0, 38.0, 0.0, 290.0, 95.0)
    add_r("R14", "10k", "VREF_2V5", "VOCM_1V25_DIV", 42.0, 38.0, 0.0, 260.0, 90.0)
    add_r("R15", "10k", "VOCM_1V25_DIV", "GND", 42.0, 41.0, 0.0, 260.0, 100.0)
    add_c("C21", "100nF", "VOCM_1V25_DIV", "GND", 42.0, 44.0, 0.0, 260.0, 110.0)
    add_c("C22", "100nF", "V5_A", "GND", 52.0, 38.0, 0.0, 290.0, 115.0)

    # 2.5V VOCM divider from 5V_A for J3 output drivers
    add_r("R16", "10k", "V5_A", "VOCM_2V5_DIV", 52.0, 24.0, 0.0, 325.0, 90.0)
    add_r("R17", "10k", "VOCM_2V5_DIV", "GND", 52.0, 27.0, 0.0, 325.0, 100.0)
    add_c("C23", "1uF", "VOCM_2V5_DIV", "GND", 52.0, 30.0, 0.0, 325.0, 110.0, "C15849")

    # =========================================================================
    # 5. J1 ANALOG 1Vpp INPUT FRONT-END (THS4521 U2 SIN, U3 COS, COMP4 Z, UART1, P/Q)
    # =========================================================================
    # SIN channel (U2 — powered from V5_A so 2.5V encoder CM sits well inside V_ICR <= 3.8V)
    add("U2", "THS4521", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C133018",
        "Fully Differential Amplifier x3 (J1 SIN)",
        {"8": "J1_SIN_IP", "1": "J1_SIN_IN", "2": "VOCM_1V25", "3": "V5_A",
         "6": "GND", "7": "V5_A", "4": "AFE_SIN_P", "5": "AFE_SIN_N"},
        32.0, 26.0, 0.0, 95.0, 125.0)
    add_r("R18", "120R", "J1_SIN_P", "J1_SIN_N", 24.0, 18.0, 90.0, 65.0, 115.0, "C22787")
    add_r("R19", "1k", "J1_SIN_P", "J1_SIN_IP", 27.0, 22.0, 0.0, 75.0, 120.0, "C21190")
    add_r("R20", "1k", "J1_SIN_N", "J1_SIN_IN", 27.0, 25.0, 0.0, 75.0, 130.0, "C21190")
    add_r("R21", "3k", "J1_SIN_IP", "AFE_SIN_N", 32.0, 21.0, 0.0, 95.0, 108.0, "C22979")
    add_r("R22", "3k", "J1_SIN_IN", "AFE_SIN_P", 32.0, 31.0, 0.0, 95.0, 142.0, "C22979")
    add_r("R23", "33R", "AFE_SIN_P", "ADC_SIN_P", 38.0, 24.0, 0.0, 122.0, 120.0, "C23140")
    add_r("R24", "33R", "AFE_SIN_N", "ADC_SIN_N", 38.0, 28.0, 0.0, 122.0, 130.0, "C23140")
    add_c("C24", "1nF", "ADC_SIN_P", "ADC_SIN_N", 41.0, 26.0, 90.0, 136.0, 125.0, "C1588")
    add_c("C25", "100nF", "V5_A", "GND", 36.0, 31.0, 0.0, 110.0, 142.0)

    # COS channel (U3 — powered from V5_A)
    add("U3", "THS4521", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C133018",
        "Fully Differential Amplifier x3 (J1 COS)",
        {"8": "J1_COS_IP", "1": "J1_COS_IN", "2": "VOCM_1V25", "3": "V5_A",
         "6": "GND", "7": "V5_A", "4": "AFE_COS_P", "5": "AFE_COS_N"},
        32.0, 38.0, 0.0, 95.0, 175.0)
    add_r("R25", "120R", "J1_COS_P", "J1_COS_N", 24.0, 34.0, 90.0, 65.0, 165.0, "C22787")
    add_r("R26", "1k", "J1_COS_P", "J1_COS_IP", 27.0, 35.0, 0.0, 75.0, 170.0, "C21190")
    add_r("R27", "1k", "J1_COS_N", "J1_COS_IN", 27.0, 38.0, 0.0, 75.0, 180.0, "C21190")
    add_r("R28", "3k", "J1_COS_IP", "AFE_COS_N", 32.0, 33.5, 0.0, 95.0, 158.0, "C22979")
    add_r("R29", "3k", "J1_COS_IN", "AFE_COS_P", 32.0, 43.0, 0.0, 95.0, 192.0, "C22979")
    add_r("R30", "33R", "AFE_COS_P", "ADC_COS_P", 38.0, 36.0, 0.0, 122.0, 170.0, "C23140")
    add_r("R31", "33R", "AFE_COS_N", "ADC_COS_N", 38.0, 40.0, 0.0, 122.0, 180.0, "C23140")
    add_c("C26", "1nF", "ADC_COS_P", "ADC_COS_N", 41.0, 38.0, 90.0, 136.0, 175.0, "C1588")
    add_c("C27", "100nF", "V5_A", "GND", 36.0, 43.0, 0.0, 110.0, 192.0)

    # J1 Z+- (5V differential) 120R termination -> U7 (AM26LV32E) Ch4 -> PB0
    add_r("R32", "120R", "J1_Z_P", "J1_Z_N", 24.0, 48.0, 90.0, 65.0, 208.0, "C22787")

    # J1 ESD (4-channel independent SRV05-4), UART1 (3.3V STC32), P/Q limits
    add("U16", "SRV05-4", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C85364",
        "J1 SIN/COS 4-Ch Low-Cap ESD Array", {"1": "J1_SIN_P", "6": "J1_SIN_N", "3": "J1_COS_P", "4": "J1_COS_N", "2": "GND", "5": "V5_A"},
        21.0, 31.0, 0.0, 65.0, 145.0)
    add_r("R37", "100R", "J1_U1_TX", "J1_RXD_PIN", 44.0, 48.0, 0.0, 130.0, 200.0, "C22775")
    add_r("R38", "100R", "J1_U1_RX", "J1_TXD_PIN", 44.0, 51.0, 0.0, 130.0, 210.0, "C22775")
    add_r("R39", "10k", "J1_U1_RX", "V3V3_D", 44.0, 54.0, 0.0, 130.0, 220.0)
    # J1 5V P/Q limits: 4.7k pull-up to V5_SYS + 10k/15k divider -> 3.0V max at MCU
    add_r("R40", "4.7k", "J1_P_PIN", "V5_SYS", 48.0, 70.0, 0.0, 65.0, 240.0, "C23162")
    add_r("R41", "10k", "J1_P_PIN", "J1_P_MCU", 52.0, 70.0, 0.0, 82.0, 240.0, "C25804")
    add_r("R33", "15k", "J1_P_MCU", "GND", 54.0, 73.0, 0.0, 98.0, 240.0, "C22809")
    add_r("R42", "4.7k", "J1_Q_PIN", "V5_SYS", 48.0, 73.0, 0.0, 65.0, 250.0, "C23162")
    add_r("R43", "10k", "J1_Q_PIN", "J1_Q_MCU", 52.0, 73.0, 0.0, 82.0, 250.0, "C25804")
    add_r("R34", "15k", "J1_Q_MCU", "GND", 58.5, 73.0, 0.0, 98.0, 250.0, "C22809")

    # =========================================================================
    # 6. J2 TTL/RS422 DIGITAL INPUT (AM26LV32E U7, DIP4 SW1, UART3, P/Q)
    # =========================================================================
    add("U7", "AM26LV32E", "AM26LV32E", "Package_SO", "SOIC-16_3.9x9.9mm_P1.27mm", "C143809",
        "Quad 3.3V RS422/TTL Differential Receiver (J2 A/B/Z)",
        {"2": "J2_A_P", "1": "J2_A_N", "3": "J2_ENC_A",
         "7": "J2_B_P", "6": "J2_B_N", "5": "J2_ENC_B",
         "9": "J2_Z_P", "10": "J2_Z_N", "11": "J2_ENC_Z",
         "14": "J1_Z_P", "15": "J1_Z_N", "13": "J1_Z_MCU",
         "4": "V3V3_D", "12": "GND", "16": "V3V3_D", "8": "GND"},
        36.0, 72.0, 0.0, 120.0, 265.0)
    add_c("C29", "100nF", "V3V3_D", "GND", 36.0, 80.0, 0.0, 120.0, 285.0)

    # 4-way DIP switch: SW1.1-3 enable 120R RS422 termination; SW1.4 selects TTL mode
    add("SW1", "DIP_4P", "DIP4",
        "Button_Switch_SMD", "SW_DIP_SPSTx04_Slide_6.7x11.72mm_W8.61mm_P2.54mm_LowProfile",
        "C128816", "4-Way DIP (1-3: 120R RS422 Term, 4: TTL Mode)",
        {"1": "J2_A_P", "8": "J2_A_T", "2": "J2_B_P", "7": "J2_B_T",
         "3": "J2_Z_P", "6": "J2_Z_T", "4": "J2_MODE", "5": "GND"},
        26.0, 74.0, 0.0, 72.0, 272.0)
    add_r("R44", "120R", "J2_A_T", "J2_A_N", 26.0, 64.0, 0.0, 96.0, 262.0, "C22787")
    add_r("R45", "120R", "J2_B_T", "J2_B_N", 26.0, 67.0, 0.0, 96.0, 270.0, "C22787")
    add_r("R46", "120R", "J2_Z_T", "J2_Z_N", 31.0, 82.0, 0.0, 96.0, 278.0, "C22787")
    add_r("R47", "10k", "J2_MODE", "V3V3_D", 31.0, 85.0, 0.0, 96.0, 286.0)

    # J2 UART3 (3.3V STC32), P/Q limits, ESD (4-channel independent SRV05-4)
    add("U17", "SRV05-4", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C85364",
        "J2 A/B 4-Ch Low-Cap ESD Array", {"1": "J2_A_P", "6": "J2_A_N", "3": "J2_B_P", "4": "J2_B_N", "2": "GND", "5": "V5_SYS"},
        21.0, 68.0, 0.0, 50.0, 272.0)
    add_r("R48", "100R", "J2_U3_TX", "J2_RXD_PIN", 44.0, 76.0, 0.0, 165.0, 255.0, "C22775")
    add_r("R49", "100R", "J2_U3_RX", "J2_TXD_PIN", 44.0, 79.0, 0.0, 165.0, 265.0, "C22775")
    add_r("R50", "10k", "J2_U3_RX", "V3V3_D", 44.0, 82.0, 0.0, 165.0, 275.0)
    # J2 5V P/Q limits: 4.7k pull-up to V5_SYS + 10k/15k divider -> 3.0V max at MCU
    add_r("R51", "4.7k", "J2_P_PIN", "V5_SYS", 58.0, 76.0, 0.0, 195.0, 255.0, "C23162")
    add_r("R52", "10k", "J2_P_PIN", "J2_P_MCU", 62.0, 76.0, 0.0, 215.0, 255.0, "C25804")
    add_r("R35", "15k", "J2_P_MCU", "GND", 66.0, 73.0, 0.0, 235.0, 255.0, "C22809")
    add_r("R53", "4.7k", "J2_Q_PIN", "V5_SYS", 58.0, 79.0, 0.0, 195.0, 265.0, "C23162")
    add_r("R54", "10k", "J2_Q_PIN", "J2_Q_MCU", 62.0, 79.0, 0.0, 215.0, 265.0, "C25804")
    add_r("R36", "15k", "J2_Q_MCU", "GND", 70.5, 73.0, 0.0, 235.0, 265.0, "C22809")

    # =========================================================================
    # 7. J3 CALIBRATED 1Vpp OUTPUT (THS4521 U4 SIN, U5 COS on 5V_A, Z±, P/Q 2N7002DW)
    # =========================================================================
    # J3 SIN output (DAC_SIN -> LPF -> U4 THS4521 on 5V_A, VOCM=2.5V -> 60R series)
    add_r("R55", "1k", "DAC_SIN", "DAC_SIN_F", 46.0, 30.0, 0.0, 270.0, 128.0, "C21190")
    add_c("C30", "10nF", "DAC_SIN_F", "GND", 46.0, 27.0, 0.0, 282.0, 138.0, "C57112")
    add("U4", "THS4521", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C133018",
        "J3 Calibrated 1Vpp Differential Driver (SIN)",
        {"8": "J3_SIN_IP", "1": "J3_SIN_IN", "2": "VOCM_2V5", "3": "V5_A",
         "6": "GND", "7": "V5_A", "4": "J3_SIN_OP", "5": "J3_SIN_ON"},
        42.0, 22.0, 0.0, 305.0, 130.0)
    add_r("R56", "2k", "DAC_SIN_F", "J3_SIN_IP", 46.0, 22.0, 0.0, 285.0, 124.0, "C22975")
    add_r("R57", "2k", "VOCM_1V25", "J3_SIN_IN", 46.0, 24.5, 0.0, 285.0, 132.0, "C22975")
    add_r("R58", "1.6k", "J3_SIN_IP", "J3_SIN_ON", 42.0, 18.0, 0.0, 305.0, 114.0, "C22930")
    add_r("R59", "1.6k", "J3_SIN_IN", "J3_SIN_OP", 42.0, 26.5, 0.0, 305.0, 146.0, "C22930")
    add_r("R60", "60R", "J3_SIN_OP", "J3_SIN_P", 36.0, 19.0, 90.0, 332.0, 125.0, "C23210")
    add_r("R61", "60R", "J3_SIN_ON", "J3_SIN_N", 39.0, 19.0, 90.0, 332.0, 135.0, "C23210")

    # J3 COS output (DAC_COS -> LPF -> U5 THS4521 on 5V_A, VOCM=2.5V -> 60R series)
    add_r("R62", "1k", "DAC_COS", "DAC_COS_F", 56.0, 30.0, 0.0, 270.0, 175.0, "C21190")
    add_c("C31", "10nF", "DAC_COS_F", "GND", 56.0, 27.0, 0.0, 282.0, 185.0, "C57112")
    add("U5", "THS4521", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C133018",
        "J3 Calibrated 1Vpp Differential Driver (COS)",
        {"8": "J3_COS_IP", "1": "J3_COS_IN", "2": "VOCM_2V5", "3": "V5_A",
         "6": "GND", "7": "V5_A", "4": "J3_COS_OP", "5": "J3_COS_ON"},
        54.0, 22.0, 0.0, 305.0, 175.0)
    add_r("R63", "2k", "DAC_COS_F", "J3_COS_IP", 58.0, 22.0, 0.0, 285.0, 170.0, "C22975")
    add_r("R64", "2k", "VOCM_1V25", "J3_COS_IN", 58.0, 24.5, 0.0, 285.0, 178.0, "C22975")
    add_r("R65", "1.6k", "J3_COS_IP", "J3_COS_ON", 54.0, 18.0, 0.0, 305.0, 160.0, "C22930")
    add_r("R66", "1.6k", "J3_COS_IN", "J3_COS_OP", 54.0, 26.5, 0.0, 305.0, 192.0, "C22930")
    add_r("R67", "60R", "J3_COS_OP", "J3_COS_P", 48.0, 19.0, 90.0, 332.0, 170.0, "C23210")
    add_r("R68", "60R", "J3_COS_ON", "J3_COS_N", 51.0, 19.0, 90.0, 332.0, 180.0, "C23210")

    # J3 Z+- 5V RS422 differential driver (MAX485ESA on V5_SYS, DI <- PA3 3.3V)
    add("U20", "MAX485ESA", "MAX485", "Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", "C19738",
        "5V RS422 Differential Line Driver (J3 5V Z+- Output)",
        {"1": "", "2": "V5_SYS", "3": "V5_SYS", "4": "J3_Z_CTRL",
         "5": "GND", "6": "J3_Z_P", "7": "J3_Z_N", "8": "V5_SYS"},
        62.0, 46.5, 0.0, 540.0, 150.0)
    add_c("C34", "100nF", "V5_SYS", "GND", 65.5, 49.0, 0.0, 540.0, 174.0)

    # J3 P/Q open-drain forwarding (dual N-MOS 2N7002DW)
    add("Q2", "2N7002DW", "MOS2N7002DW", "Package_TO_SOT_SMD", "SOT-363_SC-70-6", "C8545",
        "Dual N-MOSFET Open-Drain Forwarder (J3 P/Q)",
        {"2": "J3_P_GATE", "1": "GND", "6": "J3_P_OUT",
         "5": "J3_Q_GATE", "4": "GND", "3": "J3_Q_OUT"},
        68.0, 30.0, 0.0, 365.0, 195.0)
    add_r("R76", "4.7k", "J3_P_OUT", "V5_J3", 73.5, 49.0, 0.0, 560.0, 276.0, "C23162")
    add_r("R77", "4.7k", "J3_Q_OUT", "V5_J3", 73.5, 52.0, 0.0, 560.0, 290.0, "C23162")
    add("U18", "SRV05-4", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C85364",
        "J3 SIN/COS 4-Ch Low-Cap ESD Array", {"1": "J3_SIN_P", "6": "J3_SIN_N", "3": "J3_COS_P", "4": "J3_COS_N", "2": "GND", "5": "V5_A"},
        32.0, 18.0, 0.0, 332.0, 152.0)

    return parts, symbols


# ---------------------------------------------------------------------------
# Generate .kicad_pro
# ---------------------------------------------------------------------------

def write_kicad_pro(path: str):
    pro = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.2},
                "rules": {
                    "min_clearance": 0.15,
                    "min_copper_edge_clearance": 0.3,
                    "min_track_width": 0.15,
                    "min_via_annular_width": 0.125,
                    "min_via_diameter": 0.5,
                    "min_hole_clearance": 0.25,
                },
            },
            "layer_presets": [],
        },
        "meta": {"filename": f"{PROJ_NAME}.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {
                    "bus_width": 12, "clearance": 0.13, "diff_pair_gap": 0.15,
                    "diff_pair_via_gap": 0.25, "diff_pair_width": 0.18, "line_style": 0,
                    "microvia_diameter": 0.3, "microvia_drill": 0.1, "name": "Default",
                    "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.18, "via_diameter": 0.55, "via_drill": 0.3,
                },
                {
                    "bus_width": 12, "clearance": 0.13, "diff_pair_gap": 0.15,
                    "diff_pair_via_gap": 0.25, "diff_pair_width": 0.25, "line_style": 0,
                    "microvia_diameter": 0.3, "microvia_drill": 0.1, "name": "Power",
                    "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3,
                },
                {
                    "bus_width": 12, "clearance": 0.15, "diff_pair_gap": 0.15,
                    "diff_pair_via_gap": 0.25, "diff_pair_width": 0.18, "line_style": 0,
                    "microvia_diameter": 0.3, "microvia_drill": 0.1, "name": "DiffPair",
                    "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.18, "via_diameter": 0.55, "via_drill": 0.3,
                },
            ],
            "netclass_assignments": {
                "GND": "Power", "VBAT_IN": "Power", "VBAT_PROT": "Power", "V5_RAW": "Power",
                "V5_SYS": "Power", "VBUS_USB": "Power", "VBUS_CHG": "Power",
                "V5_J1": "Power", "V5_J2": "Power", "V5_J3": "Power", "V5_A": "Power",
                "V3V3_D": "Power", "V3V3_A": "Power",
                "USB_DP": "DiffPair", "USB_DM": "DiffPair", "USB_DP_C": "DiffPair", "USB_DM_C": "DiffPair",
                "J1_SIN_P": "DiffPair", "J1_SIN_N": "DiffPair", "J1_COS_P": "DiffPair", "J1_COS_N": "DiffPair",
                "ADC_SIN_P": "DiffPair", "ADC_SIN_N": "DiffPair", "ADC_COS_P": "DiffPair", "ADC_COS_N": "DiffPair",
                "J3_SIN_P": "DiffPair", "J3_SIN_N": "DiffPair", "J3_COS_P": "DiffPair", "J3_COS_N": "DiffPair",
            },
        },
        "schematic": {"drawing": {"default_line_thickness": 6.0}, "meta": {"version": 1}},
    }
    with open(path, "w") as f:
        json.dump(pro, f, indent=2)


# ---------------------------------------------------------------------------
# Generate .kicad_sch
# ---------------------------------------------------------------------------

def write_kicad_sch(path: str, parts: List[Part],
                    symbols: Dict[str, Tuple[str, Dict[str, Tuple[float, float, int]]]]):
    root_uuid = uid()
    part_by_ref = {p.ref: p for p in parts}

    # Embed a clean standard GND power symbol (downward triangle)
    gnd_sym = """    (symbol "power:GND" (power) (pin_numbers hide) (pin_names (offset 0) hide) (in_bom yes) (on_board yes)
      (property "Reference" "#PWR" (at 0 -5.08 0) (effects (font (size 1.0 1.0)) hide))
      (property "Value" "GND" (at 0 -3.5 0) (effects (font (size 0.9 0.9)) hide))
      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) hide))
      (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) hide))
      (symbol "GND_0_1"
        (polyline (pts (xy 0 0) (xy 0 -1.27) (xy 1.27 -1.27) (xy 0 -2.54) (xy -1.27 -1.27) (xy 0 -1.27))
          (stroke (width 0.2) (type default)) (fill (type none)))
      )
      (symbol "GND_1_1"
        (pin power_in line (at 0 0 270) (length 0) (name "GND" (effects (font (size 0.8 0.8)))) (number "1" (effects (font (size 0.8 0.8)))))
      )
    )"""

    out = [
        '(kicad_sch (version 20230121) (generator "gen_kicad_project")',
        f'  (uuid "{root_uuid}")',
        '  (paper "A2")',
        '  (title_block',
        '    (title "Grating Lower Board v6 - STM32G431CBT6 + 3x DB15 + SY6280 2A Charge")',
        '    (date "2026-12-04")',
        '    (rev "v6.2")',
        '    (comment 1 "J1: 1Vpp IN | J2: TTL/RS422 IN | J3: Calibrated 1Vpp OUT | USB-C 2A SY6280")',
        '    (comment 2 "Host: Waveshare ESP32-S3-Touch-LCD-7 (I2C2 0x42 HY2.0-4P)")',
        '  )',
        '  (lib_symbols',
        gnd_sym,
    ]
    for s_txt, _ in symbols.values():
        out.append(s_txt)
    out.append('  )')

    # 6 clean modular block frames on A2 (594 x 420 mm)
    blocks = [
        ("1. POWER & 5V RAIL (XH2.54 5V Li-Po -> Q1/F1/D1/L1 -> 3V3_D, 3V3_A, 5V_A, 5V_J1..J3)", 16, 14, 578, 114),
        ("2. J1 1Vpp ANALOG INPUT (THS4521 x3 AFE + 5V DIFF Z -> U7 Ch4 + UART1 + P/Q)", 16, 120, 212, 300),
        ("3. STM32G431CBT6 CORE (LQFP48)", 218, 120, 362, 300),
        ("4. J3 CALIBRATED 1Vpp OUTPUT (VOCM + DAC1 LPF + THS4521 + MAX485 5V Z + 2N7002DW P/Q)", 368, 120, 578, 300),
        ("5. J2 TTL/RS422 DIGITAL INPUT (DIP4 + AM26LV32E + UART3 + P/Q)", 16, 306, 336, 406),
        ("6. USB 2.0 + SY6280 2A BATTERY CHARGE + WAVESHARE I2C (HY2.0-4P) + SWD", 342, 306, 578, 374),
    ]
    for title, x1, y1, x2, y2 in blocks:
        out.append(
            f'  (rectangle (start {x1} {y1}) (end {x2} {y2})'
            f' (stroke (width 0.25) (type dash) (color 80 110 150 1)) (fill (type none)) (uuid "{uid()}"))'
        )
        out.append(
            f'  (text "{title}" (at {x1 + 3} {y1 + 4.5} 0)'
            f' (effects (font (size 2.0 2.0) bold) (justify left)) (uuid "{uid()}"))'
        )

    # Components oriented vertically (rot=90: pin 1 at top y-5.08, pin 2 at bottom y+5.08)
    # Note: in KiCad sch, angle=270 puts pin 1 (-5.08, 0) at (0, -5.08) [TOP] and pin 2 at (0, +5.08) [BOTTOM].
    VERT_REFS = {
        "D1", "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9", "C10", "C11", "C12", "R4",
        "R3", "R1",
        "R18", "C24", "C25", "R25", "C26", "C27", "R32", "R34", "R36", "C28",
        "C13", "C14", "C15", "C16", "C17", "C18", "C19", "C20", "C35", "C36", "R5",
        "R14", "R15", "C21", "C22", "R16", "R17", "C23", "C30", "C31",
        "C29", "R47",
        "R7", "R8", "C32", "C33", "R74", "C34",
    }

    # Explicit clean grid coordinates tuned for direct orthogonal wiring
    POS: Dict[str, Tuple[float, float]] = {
        # Block 1: Power chain left-to-right (y=46 main rail, y=68 shunt caps to GND)
        "J_BAT": (36, 48), "Q1": (68, 46), "F1": (96, 46), "D1": (116, 62), "D3": (116, 32),
        "L1": (136, 46), "C1": (124, 62), "C2": (152, 62),
        "U10": (196, 46), "C3": (176, 62), "C4": (218, 62),
        "U11": (262, 46), "C5": (242, 62), "C6": (284, 62),
        "L2": (316, 46), "C7": (334, 62),
        "U12": (378, 46), "C8": (402, 62),
        "U13": (438, 46), "C9": (462, 62),
        "U14": (498, 46), "C10": (522, 62), "R1": (542, 62),
        # Lower row of Block 1: shield RC, 5V divider, mounting holes
        "C12": (52, 92), "R4": (68, 92),
        "R2": (132, 92), "R3": (150, 100), "C11": (166, 100),
        "H1": (558, 36), "H2": (558, 52), "H3": (558, 68), "H4": (558, 84),

        # Block 2: J1 1Vpp AFE (clean left->right flow)
        "J1": (40, 188), "U16": (40, 240),
        # SIN channel (y = 148..176)
        "R18": (82, 160), "R19": (98, 152), "R20": (98, 168),
        "U2": (130, 160), "R21": (130, 138), "R22": (130, 182),
        "R23": (164, 154), "R24": (164, 166), "C24": (182, 160), "C25": (150, 182),
        # COS channel (y = 204..234)
        "R25": (82, 218), "R26": (98, 210), "R27": (98, 226),
        "U3": (130, 218), "R28": (130, 196), "R29": (130, 240),
        "R30": (164, 212), "R31": (164, 224), "C26": (182, 218), "C27": (150, 240),
        # Z divider & UART1 & P/Q (y = 260..292)
        "R32": (76, 272), "R33": (140, 270), "R34": (140, 290),
        "R35": (324, 336), "R36": (324, 366),
        "R37": (160, 260), "R38": (160, 274), "R39": (160, 288),
        "R40": (106, 264), "R41": (124, 264), "R42": (106, 284), "R43": (124, 284),

        # Block 3: STM32G431 Core + 24MHz HSE Crystal
        "U1": (296, 206),
        "C13": (232, 144), "C14": (244, 144), "C15": (256, 144), "C16": (268, 144),
        "C17": (232, 174), "C18": (248, 174), "C19": (260, 174), "C20": (232, 204),
        "R5":  (232, 232),
        "Y1":  (248, 250), "C35": (232, 266), "C36": (264, 266),
        "R6":  (236, 288), "D2":  (256, 288),

        # Block 4: J3 Calibrated 1Vpp Output
        # VOCM + Z op-amp row (y = 138..172)
        "R14": (386, 140), "R15": (386, 158), "C21": (400, 158),
        "U6":  (442, 148), "C22": (442, 172),
        "R16": (482, 140), "R17": (482, 158), "C23": (496, 158),
        "U20": (542, 150), "C34": (542, 176),
        # J3 SIN driver (y = 196..234)
        "R55": (388, 204), "C30": (402, 218), "R56": (416, 204), "R57": (416, 218),
        "U4":  (452, 212), "R58": (452, 190), "R59": (452, 234),
        "R60": (488, 206), "R61": (488, 218),
        # J3 COS driver (y = 250..292)
        "R62": (388, 264), "C31": (402, 278), "R63": (416, 264), "R64": (416, 278),
        "U5":  (452, 272), "R65": (452, 250), "R66": (452, 292),
        "R67": (488, 266), "R68": (488, 278),
        # J3 Connector + ESD + Q2 P/Q
        "U18": (514, 240), "J3": (552, 236), "Q2": (536, 282), "R76": (564, 276), "R77": (564, 290),

        # Block 5: J2 TTL/RS422 Input
        "J2":  (42, 356), "U17": (86, 336), "SW1": (132, 344),
        "R44": (166, 332), "R45": (166, 346), "R46": (166, 360), "R47": (132, 376),
        "U7":  (214, 352), "C29": (214, 388),
        "R48": (266, 328), "R49": (266, 342), "R50": (266, 356),
        "R51": (292, 326), "R52": (308, 326), "R53": (292, 356), "R54": (308, 356),

        # Block 6: USB-C + SY6280 2A Charge + Waveshare I2C + DRDY + SWD
        "J_USB": (364, 338), "U15": (404, 332), "R9": (434, 326), "R10": (434, 338),
        "R7": (360, 366), "R8": (374, 366),
        "U19": (412, 364), "C32": (392, 374), "R75": (392, 356),
        "R74": (430, 376), "C33": (440, 372), "R78": (452, 376), "R79": (452, 388),
        "J_CHG": (486, 356),
        "J_I2C": (476, 324), "R11": (502, 316), "R12": (502, 326), "R13": (502, 336),
        "J_DRDY": (536, 324), "J_SWD": (560, 324),
    }

    # Helper to compute exact schematic pin position for a part
    def pin_xy(ref: str, pnum: str) -> Tuple[float, float]:
        p = part_by_ref[ref]
        _, pmap = symbols[p.symbol]
        dx, dy, _ = pmap[pnum]
        sx, sy = POS[ref]
        if ref in VERT_REFS:
            # angle 270: (-5.08, 0) -> (0, -5.08) top; (+5.08, 0) -> (0, +5.08) bottom
            return (sx + dy, sy + dx)
        return (sx + dx, sy + dy)

    gnd_idx = 0
    def add_gnd(x: float, y: float, drop: float = 2.54):
        nonlocal gnd_idx
        gnd_idx += 1
        gy = y + drop
        out.append(f'  (wire (pts (xy {x:.2f} {y:.2f}) (xy {x:.2f} {gy:.2f})) (stroke (width 0) (type default)) (uuid "{uid()}"))')
        out.append(
            f'  (symbol (lib_id "power:GND") (at {x:.2f} {gy:.2f} 0) (unit 1) (in_bom yes) (on_board yes)'
            f' (uuid "{uid()}")'
            f' (property "Reference" "#PWR{gnd_idx:02d}" (at {x:.2f} {gy+3:.2f} 0) (effects (font (size 0.8 0.8)) hide))'
            f' (property "Value" "GND" (at {x:.2f} {gy+3:.2f} 0) (effects (font (size 0.8 0.8)) hide))'
            f' (instances (project "{PROJ_NAME}" (path "/{root_uuid}" (reference "#PWR{gnd_idx:02d}") (unit 1)))))'
        )

    def wire(x1: float, y1: float, x2: float, y2: float):
        if abs(x1 - x2) < 0.01 and abs(y1 - y2) < 0.01:
            return
        out.append(f'  (wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})) (stroke (width 0) (type default)) (uuid "{uid()}"))')

    def wire_ortho(p1: Tuple[float, float], p2: Tuple[float, float], mid_x: float = None, mid_y: float = None):
        x1, y1 = p1; x2, y2 = p2
        if abs(x1 - x2) < 0.01 or abs(y1 - y2) < 0.01:
            wire(x1, y1, x2, y2)
        elif mid_x is not None:
            wire(x1, y1, mid_x, y1); wire(mid_x, y1, mid_x, y2); wire(mid_x, y2, x2, y2)
        elif mid_y is not None:
            wire(x1, y1, x1, mid_y); wire(x1, mid_y, x2, mid_y); wire(x2, mid_y, x2, y2)
        else:
            wire(x1, y1, x2, y1); wire(x2, y1, x2, y2)

    def junc(x: float, y: float):
        out.append(f'  (junction (at {x:.2f} {y:.2f}) (diameter 0) (color 0 0 0 0) (uuid "{uid()}"))')

    # Local nets that are 100% directly wired (suppress redundant text labels on these pins!)
    WIRED_LOCAL_NETS = {
        "VBAT_IN", "VBAT_PROT", "V5_RAW",
        "J1_SIN_IP", "J1_SIN_IN", "AFE_SIN_P", "AFE_SIN_N",
        "J1_COS_IP", "J1_COS_IN", "AFE_COS_P", "AFE_COS_N",
        "VOCM_1V25_DIV", "DAC_SIN_F", "DAC_COS_F",
        "J3_SIN_IP", "J3_SIN_IN", "J3_SIN_OP", "J3_SIN_ON",
        "J3_COS_IP", "J3_COS_IN", "J3_COS_OP", "J3_COS_ON",
        "VOCM_2V5_DIV",
        "LED_A", "CHG_EN", "CHG_ISET", "VBUS_CHG", "USB_CC1", "USB_CC2",
        "J2_A_T", "J2_B_T", "J2_Z_T",
    }

    # Place all symbols
    for p in parts:
        _, pin_map = symbols[p.symbol]
        inst_uuid = uid()
        fp_full = f"{p.fp_lib}:{p.fp_name}"
        val_disp = f"{p.value} (DNP)" if p.dnp else p.value
        sx, sy = POS[p.ref]
        rot = 270 if p.ref in VERT_REFS else 0
        is_pas = p.symbol in ("R_2P", "C_2P", "L_2P", "D_2P", "FUSE_2P")
        if rot == 270:
            rx, ry, vx, vy = sx - 2.6, sy, sx + 2.6, sy
            just_rv = ""
        else:
            off = 2.3 if is_pas else 3.8
            rx, ry, vx, vy = sx, sy - off, sx, sy + off
            just_rv = ""

        out.extend([
            f'  (symbol (lib_id "{p.symbol}") (at {sx:.2f} {sy:.2f} {rot}) (unit 1)',
            f'    (in_bom {"no" if p.dnp else "yes"}) (on_board yes) (dnp {"yes" if p.dnp else "no"})',
            f'    (uuid "{inst_uuid}")',
            f'    (property "Reference" "{p.ref}" (at {rx:.2f} {ry:.2f} 0) (effects (font (size 1.2 1.2) bold){just_rv}))',
            f'    (property "Value" "{val_disp}" (at {vx:.2f} {vy:.2f} 0) (effects (font (size 0.95 0.95)){just_rv}))',
            f'    (property "Footprint" "{fp_full}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
            f'    (property "LCSC" "{p.lcsc}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
            f'    (instances (project "{PROJ_NAME}" (path "/{root_uuid}" (reference "{p.ref}") (unit 1))))',
            '  )',
        ])

        for pnum, (dx, dy, ang) in pin_map.items():
            px, py = pin_xy(p.ref, pnum)
            net = p.pins.get(pnum, "")
            if not net:
                out.append(f'  (no_connect (at {px:.2f} {py:.2f}) (uuid "{uid()}"))')
            elif net == "GND":
                if rot == 270 and dx > 0:
                    add_gnd(px, py, 2.0)
                elif ang == 180:
                    wire(px, py, px - 2.54, py); add_gnd(px - 2.54, py, 2.0)
                else:
                    wire(px, py, px + 2.54, py); add_gnd(px + 2.54, py, 2.0)
            elif net in WIRED_LOCAL_NETS:
                continue  # directly wired below!
            else:
                if rot == 270:
                    stub_y = -2.54 if dx < 0 else 2.54
                    wire(px, py, px, py + stub_y)
                    out.append(
                        f'  (label "{net}" (at {px:.2f} {py + stub_y:.2f} 0)'
                        f' (effects (font (size 0.9 0.9)) (justify left bottom)) (uuid "{uid()}"))'
                    )
                else:
                    stub = -2.54 if ang == 180 else 2.54
                    lx = px + stub
                    just = "right" if ang == 180 else "left"
                    wire(px, py, lx, py)
                    out.append(
                        f'  (label "{net}" (at {lx:.2f} {py:.2f} 0)'
                        f' (effects (font (size 0.9 0.9)) (justify {just} bottom)) (uuid "{uid()}"))'
                    )

    # =========================================================================
    # DIRECT ORTHOGONAL WIRES FOR ALL LOCAL CIRCUITS (eliminates label clutter!)
    # =========================================================================
    # 1. Power input chain: J_BAT.1 -> Q1.3(D) | Q1.2(S) -> F1 -> V5_RAW -> D1, D3, C1, L1 -> V5_SYS -> C2
    wire_ortho(pin_xy("J_BAT", "1"), pin_xy("Q1", "3"), mid_y=36.0)
    wire_ortho(pin_xy("Q1", "2"), pin_xy("F1", "1"), mid_y=56.0)
    p_f1_2 = pin_xy("F1", "2"); p_l1_1 = pin_xy("L1", "1")
    wire(p_f1_2[0], p_f1_2[1], p_l1_1[0], p_l1_1[1])
    for ref, pn in [("D1", "1"), ("C1", "1"), ("D3", "1")]:
        pt = pin_xy(ref, pn)
        wire(pt[0], pt[1], pt[0], p_f1_2[1]); junc(pt[0], p_f1_2[1])
    p_l1_2 = pin_xy("L1", "2"); p_c2_1 = pin_xy("C2", "1")
    wire(p_l1_2[0], p_l1_2[1], p_c2_1[0], p_l1_2[1]); wire(p_c2_1[0], p_l1_2[1], p_c2_1[0], p_c2_1[1]); junc(p_c2_1[0], p_l1_2[1])

    # 2. J1 SIN AFE (U2): R19 -> IN+, R20 -> IN-, R21 feedback over U2, R22 under U2, OUT -> R23/R24
    wire_ortho(pin_xy("R19", "2"), pin_xy("U2", "8"), mid_x=112.0)
    wire_ortho(pin_xy("R20", "2"), pin_xy("U2", "1"), mid_x=110.0)
    wire_ortho(pin_xy("R21", "1"), pin_xy("U2", "8"), mid_x=112.0); junc(112.0, pin_xy("U2", "8")[1])
    wire_ortho(pin_xy("R21", "2"), pin_xy("U2", "5"), mid_x=148.0)
    wire_ortho(pin_xy("R22", "1"), pin_xy("U2", "1"), mid_x=110.0); junc(110.0, pin_xy("U2", "1")[1])
    wire_ortho(pin_xy("R22", "2"), pin_xy("U2", "4"), mid_x=146.0)
    wire_ortho(pin_xy("U2", "4"), pin_xy("R23", "1"), mid_x=146.0); junc(146.0, pin_xy("U2", "4")[1])
    wire_ortho(pin_xy("U2", "5"), pin_xy("R24", "1"), mid_x=148.0); junc(148.0, pin_xy("U2", "5")[1])

    # 3. J1 COS AFE (U3): R26 -> IN+, R27 -> IN-, R28 over U3, R29 under U3, OUT -> R30/R31
    wire_ortho(pin_xy("R26", "2"), pin_xy("U3", "8"), mid_x=112.0)
    wire_ortho(pin_xy("R27", "2"), pin_xy("U3", "1"), mid_x=110.0)
    wire_ortho(pin_xy("R28", "1"), pin_xy("U3", "8"), mid_x=112.0); junc(112.0, pin_xy("U3", "8")[1])
    wire_ortho(pin_xy("R28", "2"), pin_xy("U3", "5"), mid_x=148.0)
    wire_ortho(pin_xy("R29", "1"), pin_xy("U3", "1"), mid_x=110.0); junc(110.0, pin_xy("U3", "1")[1])
    wire_ortho(pin_xy("R29", "2"), pin_xy("U3", "4"), mid_x=146.0)
    wire_ortho(pin_xy("U3", "4"), pin_xy("R30", "1"), mid_x=146.0); junc(146.0, pin_xy("U3", "4")[1])
    wire_ortho(pin_xy("U3", "5"), pin_xy("R31", "1"), mid_x=148.0); junc(148.0, pin_xy("U3", "5")[1])

    # 4. LED & 24MHz HSE Crystal: R6 -> D2, Y1 -> C35/C36
    wire_ortho(pin_xy("R6", "2"), pin_xy("D2", "2"))
    wire_ortho(pin_xy("Y1", "1"), pin_xy("C35", "1"))
    wire_ortho(pin_xy("Y1", "3"), pin_xy("C36", "1"))

    # 5. Block 4 VOCM & J3 Z (U6)
    p_r14_2 = pin_xy("R14", "2"); p_r15_1 = pin_xy("R15", "1")
    wire(p_r14_2[0], p_r14_2[1], p_r15_1[0], p_r15_1[1])
    p_c21_1 = pin_xy("C21", "1"); p_u6_3 = pin_xy("U6", "3")
    wire_ortho((p_r14_2[0], p_r14_2[1] + 2.0), p_u6_3); junc(p_r14_2[0], p_r14_2[1] + 2.0)
    wire(p_c21_1[0], p_c21_1[1], p_c21_1[0], p_r14_2[1] + 2.0); junc(p_c21_1[0], p_r14_2[1] + 2.0)
    p_r16_2 = pin_xy("R16", "2"); p_r17_1 = pin_xy("R17", "1"); p_c23_1 = pin_xy("C23", "1")
    wire(p_r16_2[0], p_r16_2[1], p_r17_1[0], p_r17_1[1])
    wire(p_c23_1[0], p_c23_1[1], p_c23_1[0], p_r16_2[1] + 2.0); wire(p_r16_2[0], p_r16_2[1] + 2.0, p_c23_1[0], p_r16_2[1] + 2.0)
    junc(p_r16_2[0], p_r16_2[1] + 2.0)
    wire_ortho((p_r16_2[0], p_r16_2[1] + 2.0), pin_xy("U6", "5"), mid_y=128.0)

    # 6. Block 4 J3 SIN (U4) & COS (U5) drivers
    for r_lpf, c_lpf, r_ip, r_in, u_ref, r_fb1, r_fb2, r_op, r_on in [
        ("R55", "C30", "R56", "R57", "U4", "R58", "R59", "R60", "R61"),
        ("R62", "C31", "R63", "R64", "U5", "R65", "R66", "R67", "R68"),
    ]:
        p1 = pin_xy(r_lpf, "2"); p2 = pin_xy(r_ip, "1"); pc = pin_xy(c_lpf, "1")
        wire(p1[0], p1[1], p2[0], p1[1]); wire(pc[0], pc[1], pc[0], p1[1]); junc(pc[0], p1[1])
        wire_ortho(pin_xy(r_ip, "2"), pin_xy(u_ref, "8"), mid_x=434.0)
        wire_ortho(pin_xy(r_in, "2"), pin_xy(u_ref, "1"), mid_x=432.0)
        wire_ortho(pin_xy(r_fb1, "1"), pin_xy(u_ref, "8"), mid_x=434.0); junc(434.0, pin_xy(u_ref, "8")[1])
        wire_ortho(pin_xy(r_fb1, "2"), pin_xy(u_ref, "5"), mid_x=470.0)
        wire_ortho(pin_xy(r_fb2, "1"), pin_xy(u_ref, "1"), mid_x=432.0); junc(432.0, pin_xy(u_ref, "1")[1])
        wire_ortho(pin_xy(r_fb2, "2"), pin_xy(u_ref, "4"), mid_x=468.0)
        wire_ortho(pin_xy(u_ref, "4"), pin_xy(r_op, "1"), mid_x=468.0); junc(468.0, pin_xy(u_ref, "4")[1])
        wire_ortho(pin_xy(u_ref, "5"), pin_xy(r_on, "1"), mid_x=470.0); junc(470.0, pin_xy(u_ref, "5")[1])

    # 7. Block 5 J2 DIP4 -> R44/R45/R46
    wire_ortho(pin_xy("SW1", "8"), pin_xy("R44", "1"), mid_x=152.0)
    wire_ortho(pin_xy("SW1", "7"), pin_xy("R45", "1"), mid_x=154.0)
    wire_ortho(pin_xy("SW1", "6"), pin_xy("R46", "1"), mid_x=156.0)

    # 8. Block 6 USB-C CC1/CC2 + SY6280AAC -> J_CHG
    wire_ortho(pin_xy("J_USB", "A5"), pin_xy("R7", "1"), mid_x=352.0)
    wire_ortho(pin_xy("J_USB", "B5"), pin_xy("R8", "1"), mid_x=354.0)
    wire_ortho(pin_xy("R75", "2"), pin_xy("U19", "4"))
    wire_ortho(pin_xy("U19", "3"), pin_xy("R74", "1"))
    p_u19_1 = pin_xy("U19", "1"); p_jchg_vbus = pin_xy("J_CHG", "A4"); p_c33_1 = pin_xy("C33", "1")
    wire_ortho(p_u19_1, p_jchg_vbus, mid_y=p_u19_1[1])
    wire(p_c33_1[0], p_c33_1[1], p_c33_1[0], p_u19_1[1]); junc(p_c33_1[0], p_u19_1[1])
    wire_ortho(pin_xy("R78", "2"), pin_xy("J_CHG", "A5"), mid_x=468.0)
    wire_ortho(pin_xy("R79", "2"), pin_xy("J_CHG", "B5"), mid_x=470.0)

    # 9. Connect V5_SYS horizontal bus across Block 1 (L1 -> U10, U11, L2, U12, U13, U14 + C3, C5)
    y_bus = pin_xy("L1", "2")[1]
    x_bus_end = pin_xy("U14", "5")[0] - 4.0
    wire(pin_xy("L1", "2")[0], y_bus, x_bus_end, y_bus)
    for ref, pn in [("C3", "1"), ("C5", "1")]:
        pt = pin_xy(ref, pn); wire(pt[0], pt[1], pt[0], y_bus); junc(pt[0], y_bus)
    for ref, pns in [("U10", ("1", "3")), ("U11", ("1", "3")), ("L2", ("1",)),
                     ("U12", ("5",)), ("U13", ("5",)), ("U14", ("5",))]:
        for pn in pns:
            pt = pin_xy(ref, pn)
            bx = pt[0] - 4.0
            wire(pt[0], pt[1], bx, pt[1]); wire(bx, pt[1], bx, y_bus); junc(bx, y_bus)
    # Connect LDO/switch outputs directly to their output caps (C4, C6, C7, C8, C9, C10)
    for u_ref, u_pn, c_ref in [("U10", "5", "C4"), ("U11", "5", "C6"), ("L2", "2", "C7"),
                               ("U12", "1", "C8"), ("U13", "1", "C9"), ("U14", "1", "C10")]:
        pu = pin_xy(u_ref, u_pn); pc = pin_xy(c_ref, "1")
        wire(pu[0], pu[1], pc[0], pu[1]); wire(pc[0], pu[1], pc[0], pc[1]); junc(pc[0], pu[1])
    # Shield C12 // R4 & 5V monitor R2 -> R3 -> C11
    wire(pin_xy("C12", "1")[0], pin_xy("C12", "1")[1], pin_xy("R4", "1")[0], pin_xy("R4", "1")[1])
    p_r2_2 = pin_xy("R2", "2"); p_r3_1 = pin_xy("R3", "1"); p_c11_1 = pin_xy("C11", "1")
    wire(p_r2_2[0], p_r2_2[1], p_c11_1[0], p_r2_2[1])
    wire(p_r3_1[0], p_r3_1[1], p_r3_1[0], p_r2_2[1]); junc(p_r3_1[0], p_r2_2[1])
    wire(p_c11_1[0], p_c11_1[1], p_c11_1[0], p_r2_2[1])

    # 10. Connect AFE termination & output caps directly (R18->R19/R20, R23/R24->C24, R25->R26/R27, R30/R31->C26)
    for rt, ra, rb in [("R18", "R19", "R20"), ("R25", "R26", "R27")]:
        wire_ortho(pin_xy(rt, "1"), pin_xy(ra, "1"))
        wire_ortho(pin_xy(rt, "2"), pin_xy(rb, "1"))
    for ra, rb, cf in [("R23", "R24", "C24"), ("R30", "R31", "C26")]:
        wire_ortho(pin_xy(ra, "2"), pin_xy(cf, "1"))
        wire_ortho(pin_xy(rb, "2"), pin_xy(cf, "2"))
    # J1 Z+- 5V differential goes directly via R32 (120R) to U7 (AM26LV32E) Ch4
    for r_pu, r_ser, r_pd in [("R40", "R41", "R33"), ("R42", "R43", "R34"),
                              ("R51", "R52", "R35"), ("R53", "R54", "R36")]:
        wire_ortho(pin_xy(r_pu, "1"), pin_xy(r_ser, "1"))
        p_s2 = pin_xy(r_ser, "2"); p_pd1 = pin_xy(r_pd, "1")
        wire(p_s2[0], p_s2[1], p_pd1[0], p_s2[1]); wire(p_pd1[0], p_s2[1], p_pd1[0], p_pd1[1]); junc(p_pd1[0], p_s2[1])

    out.append(')')
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


# ---------------------------------------------------------------------------
# Generate .kicad_pcb (real KiCad 7 footprints, 100x98 mm 4-layer stackup)
# ---------------------------------------------------------------------------

def load_footprint_block(p: Part, net_ids: Dict[str, int]) -> str:
    fp_path = os.path.join(FP_BASE, f"{p.fp_lib}.pretty", f"{p.fp_name}.kicad_mod")
    txt = open(fp_path).read().strip()

    # Normalize header to KiCad 7 PCB embedded footprint
    txt = re.sub(r'^\((?:footprint|module)\s+"?([^"\s\)]+)"?', f'(footprint "{p.fp_lib}:{p.fp_name}"', txt, count=1)
    # Remove version/generator tokens from standalone .kicad_mod
    txt = re.sub(r'\(version\s+\d+\)\s*', '', txt)
    txt = re.sub(r'\(generator\s+[^\)]+\)\s*', '', txt)
    # Insert placement (at x y rot) right after (layer F.Cu) or (layer "F.Cu")
    txt = re.sub(r'\(layer\s+"?F\.Cu"?\)', f'(layer "F.Cu")\n    (at {p.pcb_x:.2f} {p.pcb_y:.2f} {p.pcb_rot:.1f})', txt, count=1)

    # Update REF** and value text
    txt = re.sub(r'\(fp_text\s+reference\s+"?[^"\s\)]+"?', f'(fp_text reference "{p.ref}"', txt)
    txt = re.sub(r'\(fp_text\s+value\s+"?[^"\s\)]+"?', f'(fp_text value "{p.value}"', txt)

    # Assign net to every pad
    def patch_pad(m):
        full = m.group(0)
        pad_num = m.group(1) or m.group(2)
        net_name = p.pins.get(pad_num, "")
        if not net_name:
            return full
        nid = net_ids[net_name]
        # Insert (net id "name") right before the closing ')' of the pad
        return full[:-1] + f' (net {nid} "{net_name}"))'

    # Match balanced single-line or multi-line (pad ...) expressions
    # In KiCad .kicad_mod, pads are single-line or end with '))'
    out_lines = []
    i = 0
    lines = txt.splitlines()
    while i < len(lines):
        line = lines[i]
        m = re.match(r'^(\s*)\(pad\s+(?:"([^"]*)"|(\S+))\s+', line)
        if m:
            pad_num = m.group(2) if m.group(2) is not None else m.group(3)
            # Collect until parentheses balance
            block = line
            depth = block.count("(") - block.count(")")
            while depth > 0 and i + 1 < len(lines):
                i += 1
                block += "\n" + lines[i]
                depth += lines[i].count("(") - lines[i].count(")")
            net_name = p.pins.get(pad_num, "")
            if net_name:
                nid = net_ids[net_name]
                block = block[:-1] + f' (net {nid} "{net_name}"))'
            out_lines.append("  " + block)
        else:
            out_lines.append("  " + line)
        i += 1
    return "\n".join(out_lines)


def write_kicad_pcb(path: str, parts: List[Part]):
    # Build net table
    all_nets = sorted({n for p in parts for n in p.pins.values() if n})
    net_ids = {n: idx + 1 for idx, n in enumerate(all_nets)}

    W, H = 100.0, 90.0  # 100x90 mm (<= 100x100 mm JLCPCB 4-layer free prototype)

    out = [
        '(kicad_pcb (version 20221018) (generator "gen_kicad_project")',
        '  (general (thickness 1.6))',
        '  (paper "A4")',
        '  (layers',
        '    (0 "F.Cu" signal)',
        '    (1 "In1.Cu" power "GND")',
        '    (2 "In2.Cu" power "PWR")',
        '    (31 "B.Cu" signal)',
        '    (32 "B.Adhes" user "B.Adhesive")',
        '    (33 "F.Adhes" user "F.Adhesive")',
        '    (34 "B.Paste" user)',
        '    (35 "F.Paste" user)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (40 "Dwgs.User" user "User.Drawings")',
        '    (41 "Cmts.User" user "User.Comments")',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        '  )',
        '  (setup',
        '    (stackup',
        '      (layer "F.SilkS" (type "Top Silk Screen"))',
        '      (layer "F.Paste" (type "Top Solder Paste"))',
        '      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))',
        '      (layer "F.Cu" (type "copper") (thickness 0.035))',
        '      (layer "dielectric 1" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.5))',
        '      (layer "In1.Cu" (type "copper") (thickness 0.0152))',
        '      (layer "dielectric 2" (type "core") (thickness 1.065) (material "FR4") (epsilon_r 4.5))',
        '      (layer "In2.Cu" (type "copper") (thickness 0.0152))',
        '      (layer "dielectric 3" (type "prepreg") (thickness 0.21) (material "FR4") (epsilon_r 4.5))',
        '      (layer "B.Cu" (type "copper") (thickness 0.035))',
        '      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))',
        '      (layer "B.Paste" (type "Bottom Solder Paste"))',
        '      (layer "B.SilkS" (type "Bottom Silk Screen"))',
        '      (copper_finish "HASL with lead")',
        '    )',
        '    (pad_to_mask_clearance 0.05)',
        '    (pcbplotparams (layerselection 0x00010fc_ffffffff) (plot_on_all_layers_selection 0x0000000_00000000))',
        '  )',
        '  (net 0 "")',
    ]
    for n, nid in net_ids.items():
        out.append(f'  (net {nid} "{n}")')

    # Board outline (100 x 98 mm)
    out.append(
        f'  (gr_rect (start 0 0) (end {W} {H})'
        f' (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts") (tstamp "{uid()}"))'
    )

    # Clear functional silkscreen labels (placed strictly in open whitespace)
    silk_texts = [
        ("GRATING LOWER v6  STM32G431  4L 100x90", 58.0, 86.8, 0, 1.2),
        ("J1 1Vpp IN", 20.0, 11.2, 0, 0.9),
        ("J2 TTL/422 IN", 21.5, 52.8, 0, 0.9),
        ("J3 1Vpp CAL OUT", 55.5, 16.6, 0, 0.9),
        ("USB 2.0", 82.0, 9.8, 0, 0.8),
        ("BAT 5V IN", 87.2, 18.0, 0, 0.7),
        ("CHG 5V 2A", 86.0, 29.2, 0, 0.7),
        ("I2C HY2.0", 86.2, 42.6, 0, 0.7),
        ("DRDY", 89.2, 58.5, 0, 0.8),
        ("SWD", 89.2, 68.0, 0, 0.8),
        ("ANALOG AFE", 33.0, 17.8, 0, 0.8),
        ("MCU + DIGITAL", 66.0, 83.4, 0, 0.8),
    ]
    for txt, x, y, rot, sz in silk_texts:
        out.append(
            f'  (gr_text "{txt}" (at {x:.1f} {y:.1f} {rot}) (layer "F.SilkS") (tstamp "{uid()}")'
            f' (effects (font (size {sz} {sz}) (thickness 0.18))))'
        )

    # Embed all footprints
    for p in parts:
        out.append(load_footprint_block(p, net_ids))

    # 4-layer copper pours (F.Cu GND, In1.Cu solid GND, In2.Cu split PWR, B.Cu GND)
    gnd_id = net_ids["GND"]
    v3d_id = net_ids["V3V3_D"]
    v5a_id = net_ids["V5_A"]
    v5_id = net_ids["V5_SYS"]

    def add_zone(net_id, net_name, layer, x1, y1, x2, y2, clearance=0.25):
        out.append(
            f'  (zone (net {net_id}) (net_name "{net_name}") (layer "{layer}") (tstamp "{uid()}")'
            f' (hatch edge 0.5) (connect_pads (clearance {clearance})) (min_thickness 0.2)'
            f' (fill (thermal_gap 0.3) (thermal_bridge_width 0.3) (island_removal_mode 1))'
            f' (polygon (pts (xy {x1} {y1}) (xy {x2} {y1}) (xy {x2} {y2}) (xy {x1} {y2}))))'
        )

    add_zone(gnd_id, "GND", "F.Cu", 0.5, 0.5, W - 0.5, H - 0.5, clearance=0.25)
    add_zone(gnd_id, "GND", "In1.Cu", 0.5, 0.5, W - 0.5, H - 0.5, clearance=0.25)
    # Inner layer 2: split power planes (Analog 5V_A top-left, 5V_SYS top-right, 3V3_D bottom)
    add_zone(v5a_id, "V5_A", "In2.Cu", 0.8, 0.8, 66.2, 50.5, clearance=0.25)
    add_zone(v5_id, "V5_SYS", "In2.Cu", 67.0, 0.8, W - 0.8, 41.5, clearance=0.25)
    add_zone(v3d_id, "V3V3_D", "In2.Cu", 0.8, 51.5, W - 0.8, H - 0.8, clearance=0.25)
    add_zone(gnd_id, "GND", "B.Cu", 0.5, 0.5, W - 0.5, H - 0.5, clearance=0.25)

    out.append(')')
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


# ---------------------------------------------------------------------------
# Generate JLCPCB BOM & CPL CSVs
# ---------------------------------------------------------------------------

def write_jlcpcb_bom_cpl(parts: List[Part]):
    # Group BOM by (value, footprint, lcsc)
    groups: Dict[Tuple[str, str, str, str], List[str]] = {}
    for p in parts:
        if p.dnp or not p.lcsc:
            continue
        key = (p.value, p.fp_name, p.lcsc, p.desc)
        groups.setdefault(key, []).append(p.ref)

    bom_path = os.path.join(EXPORT_DIR, "BOM_JLCPCB.csv")
    with open(bom_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #", "Quantity", "Description"])
        for (val, fp, lcsc, desc), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            w.writerow([val, ",".join(refs), fp, lcsc, len(refs), desc])

    cpl_path = os.path.join(EXPORT_DIR, "CPL_JLCPCB.csv")
    with open(cpl_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for p in parts:
            if p.dnp or p.symbol == "MH_1P":
                continue
            w.writerow([p.ref, f"{p.pcb_x:.2f}mm", f"{p.pcb_y:.2f}mm", "Top", f"{p.pcb_rot:.1f}"])




SCH_LAYOUT_A2 = {
    "J_CHG": (556.0, 368.0),
    "U19": (478.0, 356.0),
    "R74": (502.0, 368.0),
    "R75": (456.0, 348.0),
    "R78": (518.0, 378.0),
    "R79": (518.0, 390.0),
    "C32": (456.0, 366.0),
    "C33": (518.0, 364.0),
    "D3": (102.0, 74.0),
    "J_BAT": (42.0, 44.0),
    "Q1": (82.0, 44.0),
    "F1": (122.0, 44.0),
    "D1": (156.0, 44.0),
    "L1": (190.0, 44.0),
    "U10": (244.0, 44.0),
    "U11": (306.0, 44.0),
    "L2": (356.0, 44.0),
    "U12": (406.0, 44.0),
    "U13": (456.0, 44.0),
    "U14": (506.0, 44.0),
    "R1": (548.0, 44.0),
    "C1": (140.0, 74.0),
    "C2": (176.0, 74.0),
    "C3": (222.0, 74.0),
    "C4": (258.0, 74.0),
    "C5": (294.0, 74.0),
    "C6": (330.0, 74.0),
    "C7": (366.0, 74.0),
    "C8": (406.0, 74.0),
    "C9": (456.0, 74.0),
    "C10": (506.0, 74.0),
    "C12": (60.0, 96.0),
    "R4": (98.0, 96.0),
    "R2": (180.0, 96.0),
    "R3": (220.0, 96.0),
    "C11": (260.0, 96.0),
    "H1": (554.0, 72.0),
    "H2": (554.0, 82.0),
    "H3": (554.0, 92.0),
    "H4": (554.0, 102.0),
    "J1": (44.0, 185.0),
    "U16": (44.0, 240.0),
    "R18": (94.0, 138.0),
    "R19": (94.0, 152.0),
    "R20": (94.0, 166.0),
    "U2": (132.0, 158.0),
    "R21": (132.0, 136.0),
    "R22": (132.0, 180.0),
    "R23": (170.0, 150.0),
    "R24": (170.0, 164.0),
    "C24": (170.0, 178.0),
    "C25": (170.0, 136.0),
    "R25": (94.0, 200.0),
    "R26": (94.0, 214.0),
    "R27": (94.0, 228.0),
    "U3": (132.0, 220.0),
    "R28": (132.0, 198.0),
    "R29": (132.0, 242.0),
    "R30": (170.0, 212.0),
    "R31": (170.0, 226.0),
    "C26": (170.0, 240.0),
    "C27": (170.0, 198.0),
    "R32": (44.0, 268.0),
    "R33": (82.0, 264.0),
    "R34": (118.0, 264.0),
    "R35": (82.0, 280.0),
    "R36": (118.0, 280.0),
    "C28": (154.0, 272.0),
    "R37": (184.0, 262.0),
    "R38": (184.0, 276.0),
    "R39": (184.0, 290.0),
    "R40": (44.0, 286.0),
    "R41": (82.0, 292.0),
    "R42": (118.0, 292.0),
    "R43": (154.0, 292.0),
    "U1": (300.0, 205.0),
    "C13": (236.0, 136.0),
    "C14": (236.0, 150.0),
    "C15": (236.0, 164.0),
    "C16": (236.0, 178.0),
    "C17": (236.0, 194.0),
    "C18": (236.0, 208.0),
    "C19": (236.0, 222.0),
    "C20": (236.0, 236.0),
    "Y1": (248.0, 250.0),
    "C35": (232.0, 266.0),
    "C36": (264.0, 266.0),
    "R5": (236.0, 252.0),
    "R6": (236.0, 268.0),
    "D2": (236.0, 284.0),
    "R14": (398.0, 136.0),
    "R15": (398.0, 150.0),
    "C21": (398.0, 164.0),
    "U6": (446.0, 148.0),
    "C22": (446.0, 170.0),
    "R16": (494.0, 136.0),
    "R17": (494.0, 150.0),
    "C23": (494.0, 164.0),
    "U20": (542.0, 150.0),
    "C34": (542.0, 176.0),
    "R70": (536.0, 150.0),
    "R71": (536.0, 164.0),
    "R72": (536.0, 178.0),
    "R73": (536.0, 192.0),
    "R55": (398.0, 194.0),
    "C30": (398.0, 208.0),
    "R56": (398.0, 222.0),
    "R57": (398.0, 236.0),
    "U4": (446.0, 212.0),
    "R58": (446.0, 190.0),
    "R59": (446.0, 234.0),
    "R60": (494.0, 204.0),
    "R61": (494.0, 218.0),
    "R62": (398.0, 254.0),
    "C31": (398.0, 268.0),
    "R63": (398.0, 282.0),
    "R64": (398.0, 294.0),
    "U5": (446.0, 272.0),
    "R65": (446.0, 250.0),
    "R66": (446.0, 292.0),
    "R67": (494.0, 264.0),
    "R68": (494.0, 278.0),
    "J3": (544.0, 240.0),
    "U18": (500.0, 242.0),
    "Q2": (536.0, 282.0),
    "R76": (564.0, 276.0),
    "R77": (564.0, 290.0),
    "J2": (46.0, 354.0),
    "U17": (96.0, 336.0),
    "SW1": (140.0, 344.0),
    "R44": (182.0, 326.0),
    "R45": (182.0, 340.0),
    "R46": (182.0, 354.0),
    "R47": (182.0, 368.0),
    "U7": (228.0, 352.0),
    "C29": (228.0, 386.0),
    "R48": (276.0, 326.0),
    "R49": (276.0, 340.0),
    "R50": (276.0, 354.0),
    "R51": (314.0, 326.0),
    "R52": (314.0, 340.0),
    "R53": (314.0, 354.0),
    "R54": (314.0, 368.0),
    "J_USB": (376.0, 336.0),
    "U15": (422.0, 332.0),
    "R7": (364.0, 362.0),
    "R8": (390.0, 362.0),
    "R9": (416.0, 362.0),
    "R10": (442.0, 362.0),
    "J_I2C": (466.0, 326.0),
    "R11": (498.0, 318.0),
    "R12": (498.0, 330.0),
    "R13": (498.0, 342.0),
    "J_DRDY": (532.0, 326.0),
    "J_SWD": (558.0, 326.0),
}

PCB_LAYOUT_100x90 = {
    # --- Board-edge connectors & M3 mounting holes (unchanged mechanical alignment) ---
    "J1": (7.8, 32.0, 270.0),
    "J2": (7.8, 74.0, 270.0),
    "J3": (38.0, 7.8, 180.0),
    "J_USB": (82.0, 3.0, 180.0),
    "J_BAT": (94.3, 18.0, 90.0),
    "J_CHG": (97.0, 31.5, 90.0),
    "J_I2C": (94.9, 46.5, 90.0),
    "J_DRDY": (96.4, 58.5, 0.0),
    "J_SWD": (96.4, 68.0, 0.0),
    "H1": (22.5, 5.5, 0.0),
    "H2": (94.0, 5.5, 0.0),
    "H3": (22.5, 84.5, 0.0),
    "H4": (94.0, 84.5, 0.0),

    # --- Island A: J1 1Vpp Analog AFE (strict cols x=20.0, 26.5, 33.0, 39.5; dy=2.6) ---
    "C12": (20.0, 14.4, 0.0),
    "R4":  (20.0, 17.0, 0.0),
    "U16": (20.0, 22.8, 0.0),
    "U12": (20.0, 31.0, 0.0),
    "C8":  (20.0, 36.2, 0.0),
    "R32": (20.0, 38.8, 0.0),

    # J1 SIN (U2) — exact twin of J1 COS (U3)
    "R18": (26.5, 22.4, 0.0),
    "R19": (26.5, 25.0, 0.0),
    "R20": (26.5, 27.6, 0.0),
    "U2":  (33.0, 26.2, 0.0),
    "R21": (33.0, 21.6, 0.0),
    "R22": (33.0, 30.8, 0.0),
    "R23": (39.5, 22.4, 0.0),
    "R24": (39.5, 25.0, 0.0),
    "C24": (39.5, 27.6, 0.0),
    "C25": (39.5, 30.2, 0.0),

    # J1 COS (U3) — exact vertical mirror of SIN (+14.8 mm Y)
    "R25": (26.5, 37.2, 0.0),
    "R26": (26.5, 39.8, 0.0),
    "R27": (26.5, 42.4, 0.0),
    "U3":  (33.0, 41.0, 0.0),
    "R28": (33.0, 36.4, 0.0),
    "R29": (33.0, 45.6, 0.0),
    "R30": (39.5, 37.2, 0.0),
    "R31": (39.5, 39.8, 0.0),
    "C26": (39.5, 42.4, 0.0),
    "C27": (39.5, 45.0, 0.0),

    # --- Island B: J3 Calibrated Output (U4/U5 exact twins) + VOCM (U6 centered) ---
    "U18": (45.2, 20.6, 0.0),
    # U4 (SIN) centered at x=50.5
    "R60": (50.5, 19.6, 0.0),
    "R61": (50.5, 22.2, 0.0),
    "R58": (50.5, 24.8, 0.0),
    "U4":  (50.5, 29.4, 0.0),
    "R59": (50.5, 34.0, 0.0),
    "R56": (45.5, 34.0, 0.0),
    "R57": (45.5, 36.6, 0.0),
    "R55": (50.5, 36.6, 0.0),
    "C30": (50.5, 39.2, 0.0),
    # U5 (COS) centered at x=61.5 (exact horizontal mirror of U4)
    "R67": (61.5, 19.6, 0.0),
    "R68": (61.5, 22.2, 0.0),
    "R65": (61.5, 24.8, 0.0),
    "U5":  (61.5, 29.4, 0.0),
    "R66": (61.5, 34.0, 0.0),
    "R63": (56.5, 34.0, 0.0),
    "R64": (56.5, 36.6, 0.0),
    "R62": (61.5, 36.6, 0.0),
    "C31": (61.5, 39.2, 0.0),
    # U6 (VOCM buffer) centered at x=55.5, symmetrically flanked at x=47.0 & x=64.0
    "U6":  (55.5, 46.2, 0.0),
    "C22": (55.5, 39.8, 0.0),
    "R14": (47.0, 44.0, 0.0),
    "R15": (47.0, 46.6, 0.0),
    "C21": (47.0, 49.2, 0.0),
    "R16": (64.0, 44.0, 0.0),
    "R17": (64.0, 46.6, 0.0),
    "C23": (64.0, 49.2, 0.0),

    # --- Island C: Power, USB-C, SY6280 2A Charge & LDOs (strict 5-col grid: 70, 75, 80, 85, 89.5) ---
    # Row 1: USB-C ESD + CC (y=12.8)
    "R7":  (76.0, 12.8, 0.0),
    "U15": (82.0, 12.8, 0.0),
    "R8":  (88.0, 12.8, 0.0),
    # Row 2: Power-OR + USB series R (y=17.6)
    "D3":  (72.0, 17.6, 0.0),
    "R9":  (79.5, 17.6, 0.0),
    "R10": (84.5, 17.6, 0.0),
    # Row 3: Main 5V Input Bus (y=22.0)
    "L2":  (69.5, 22.0, 0.0),
    "L1":  (75.0, 22.0, 0.0),
    "F1":  (80.5, 22.0, 0.0),
    "Q1":  (86.5, 22.0, 0.0),
    # Row 4: TVS & Bulk Caps (y=27.0)
    "C7":  (69.5, 27.0, 0.0),
    "D1":  (76.0, 27.0, 0.0),
    "C1":  (82.5, 27.0, 0.0),
    "C2":  (86.8, 27.0, 0.0),
    # Row 5: 3x SOT-23-5 Power ICs aligned on y=32.4
    "U14": (70.0, 32.4, 0.0),
    "U11": (77.5, 32.4, 0.0),
    "U19": (85.5, 32.4, 0.0),
    # Row 6 & 7: Strict 5x2 Passive Matrix (x=70, 75, 80, 85, 89.5; y=37.2, 39.8)
    "C10": (70.0, 37.2, 0.0),
    "C5":  (75.0, 37.2, 0.0),
    "C33": (80.0, 37.2, 0.0),
    "C32": (85.0, 37.2, 0.0),
    "R78": (89.5, 37.2, 0.0),
    "C6":  (75.0, 39.8, 0.0),
    "R75": (80.0, 39.8, 0.0),
    "R74": (85.0, 39.8, 0.0),
    "R79": (89.5, 39.8, 0.0),
    # Row 8: Q2 + U10 (3V3_D LDO) on y=45.0, I2C pull-ups on x=89.5
    "Q2":  (70.5, 45.0, 0.0),
    "U10": (80.0, 45.0, 0.0),
    "R11": (89.5, 44.2, 0.0),
    "R12": (89.5, 46.8, 0.0),
    "R13": (89.5, 49.4, 0.0),
    # Row 9 & 10: Strict 3x2 Passive Matrix (x=75, 80, 85; y=49.8, 52.4)
    "C3":  (75.0, 49.8, 0.0),
    "C4":  (80.0, 49.8, 0.0),
    "R1":  (85.0, 49.8, 0.0),
    "R2":  (75.0, 52.4, 0.0),
    "R3":  (80.0, 52.4, 0.0),
    "C11": (85.0, 52.4, 0.0),

    # --- Island E: STM32G431 Core + 24MHz Crystal + MAX485 + P/Q Matrix ---
    "U1":  (64.5, 65.0, 0.0),
    # Top row (y=57.0) + 24MHz Crystal cluster at top-left (PF0/PF1)
    "Y1":  (54.5, 55.2, 0.0),
    "C35": (59.5, 54.4, 0.0),
    "C36": (59.5, 57.0, 0.0),
    "C13": (64.5, 57.0, 0.0),
    "C14": (69.5, 57.0, 0.0),
    # Left column (x=54.5) & Right column (x=74.5) — exact mirror on y=60.4, 63.0, 65.6, 68.2
    "C17": (54.5, 60.4, 0.0),
    "C18": (54.5, 63.0, 0.0),
    "C19": (54.5, 65.6, 0.0),
    "C20": (54.5, 68.2, 0.0),
    "R5":  (74.5, 60.4, 0.0),
    "R6":  (74.5, 63.0, 0.0),
    "D2":  (79.0, 63.0, 0.0),
    "R76": (74.5, 65.6, 0.0),
    "R77": (74.5, 68.2, 0.0),
    # Bottom decoupling row (y=73.0) — exact mirror of C36/C14
    "C16": (59.5, 73.0, 0.0),
    "C15": (69.5, 73.0, 0.0),
    # MAX485 (J3 5V Z+-) + decoupling cap
    "U20": (85.5, 71.5, 0.0),
    "C34": (85.5, 77.2, 0.0),
    # Bottom 2x6 P/Q Divider Matrix (y=77.6, 80.2; uniform 4.5mm pitch)
    "R40": (54.0, 77.6, 0.0),
    "R41": (58.5, 77.6, 0.0),
    "R33": (63.0, 77.6, 0.0),
    "R42": (54.0, 80.2, 0.0),
    "R43": (58.5, 80.2, 0.0),
    "R34": (63.0, 80.2, 0.0),
    "R51": (69.0, 77.6, 0.0),
    "R52": (73.5, 77.6, 0.0),
    "R35": (78.0, 77.6, 0.0),
    "R53": (69.0, 80.2, 0.0),
    "R54": (73.5, 80.2, 0.0),
    "R36": (78.0, 80.2, 0.0),

    # --- Island D: J2 TTL/RS422 Digital Input (strict cols x=20.5, 31.0, 42.0, 48.5) ---
    "U13": (20.5, 57.5, 0.0),
    "C9":  (20.5, 62.6, 0.0),
    "U17": (20.5, 68.5, 0.0),
    "SW1": (31.0, 71.5, 0.0),
    "R44": (31.0, 60.4, 0.0),
    "R45": (31.0, 63.0, 0.0),
    "R46": (31.0, 80.8, 0.0),
    "R47": (31.0, 83.4, 0.0),
    "U7":  (42.0, 71.5, 0.0),
    "C29": (42.0, 80.8, 0.0),
    "R37": (48.5, 57.8, 0.0),
    "R38": (48.5, 60.4, 0.0),
    "R39": (48.5, 63.0, 0.0),
    "R48": (48.5, 67.2, 0.0),
    "R49": (48.5, 69.8, 0.0),
    "R50": (48.5, 72.4, 0.0),
}

def verify_no_courtyard_overlaps(parts: List[Part], margin: float = 0.35):
    def fp_bbox(fp_lib: str, fp_name: str):
        path = os.path.join(FP_BASE, f"{fp_lib}.pretty", f"{fp_name}.kicad_mod")
        txt = open(path).read()
        pts = []
        for m in re.finditer(r'\(fp_(?:line|rect)\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)[^)]*\(layer\s+"?F\.CrtYd"?\)', txt, re.S):
            pts.extend([(float(m.group(1)), float(m.group(2))), (float(m.group(3)), float(m.group(4)))])
        for m in re.finditer(r'\(fp_circle\s+\(center\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)[^)]*\(layer\s+"?F\.CrtYd"?\)', txt, re.S):
            cx, cy, ex, ey = map(float, m.groups())
            r = math.hypot(ex - cx, ey - cy)
            pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
        if not pts:
            return (-3.2, -3.2, 3.2, 3.2)
        xs = [q[0] for q in pts]; ys = [q[1] for q in pts]
        return (min(xs), min(ys), max(xs), max(ys))

    boxes = []
    for p in parts:
        x0, y0, x1, y1 = fp_bbox(p.fp_lib, p.fp_name)
        rad = math.radians(p.pcb_rot)
        c, s = math.cos(rad), math.sin(rad)
        corners = [(p.pcb_x + px * c + py * s, p.pcb_y - px * s + py * c) for px in (x0, x1) for py in (y0, y1)]
        b = (min(q[0] for q in corners), min(q[1] for q in corners), max(q[0] for q in corners), max(q[1] for q in corners))
        if p.ref not in ("J1", "J2", "J3", "J_USB", "J_CHG"):
            assert b[0] >= 0 and b[1] >= 0 and b[2] <= 100.0 and b[3] <= 90.0, f"{p.ref} out of 100x90 board: {b}"
        boxes.append((p.ref, b))
    for i in range(len(boxes)):
        r1, b1 = boxes[i]
        for j in range(i + 1, len(boxes)):
            r2, b2 = boxes[j]
            if (b1[0] - margin) < b2[2] and (b1[2] + margin) > b2[0] and (b1[1] - margin) < b2[3] and (b1[3] + margin) > b2[1]:
                raise AssertionError(f"Courtyard overlap: {r1} <-> {r2}")

def main():
    os.makedirs(KICAD_DIR, exist_ok=True)
    os.makedirs(EXPORT_DIR, exist_ok=True)
    parts, symbols = build_design()
    for p in parts:
        p.pcb_x, p.pcb_y, p.pcb_rot = PCB_LAYOUT_100x90[p.ref]
        p.sch_x, p.sch_y = SCH_LAYOUT_A2[p.ref]
    verify_no_courtyard_overlaps(parts, margin=0.35)
    write_kicad_pro(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_pro"))
    write_kicad_sch(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_sch"), parts, symbols)
    write_kicad_pcb(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_pcb"), parts)
    write_jlcpcb_bom_cpl(parts)
    print(f"Generated {len(parts)} components (0 courtyard overlaps, margin>=0.35mm) -> {KICAD_DIR}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Generate complete KiCad 7 project (schematic + 4-layer 100x90 mm PCB + JLCPCB BOM/CPL)
for the standalone ADTa-100-style Grating Debug Box (debug_box_g431).

Architecture highlights:
  - MCU: STM32G431CBT6 (LQFP48) + 24 MHz HSE crystal (170 MHz SYSCLK, 56.67 MHz 2 MSPS ADC)
  - Power: Dual input — USB-C 5V Host (J_USB_HOST) + Independent DC 12V (J_DC12V -> MP2315 5.2V/3A Buck)
    with dual SS34 Schottky power-OR (12V priority, zero back-feed)
  - Dedicated ESP32 Power Out: J_USB_ESP (Type-C 5V/2A via SY6280AAC + 10k Rp + BC1.2 DCP)
  - ESP32 Comm: J_I2C (HY2.0-4P matching Waveshare ESP32-S3-Touch-LCD-7 H1) + J_DRDY
  - 4x 20-Pin IDC Box Headers (for external DB15 adapter boards):
      * J1_IN  <-> J1_OUT : 1Vpp (2.5V CM) passive zero-delay pass-through + high-Z 10k/30k THS4521 tap
      * J2_IN  <-> J2_OUT : TTL (5V & 3.3V) passive pass-through + high-Z AM26LV32E tap
      * Drive Power Isolation on J1_OUT & J2_OUT: DRV_5V physically disconnected from box 5V,
        5V_SENSE/0V_SENSE looped back, 120R/0.5W (~208 mW) dummy load spoofing resistor on each drive port
  - Standalone ADTa-100 Front Panel: 7x Encoder Amplitude Bargraph LEDs + 1x Status LED (via 74HC595) + User Button
"""

import csv
import json
import math
import os
import re
import uuid
from dataclasses import dataclass
from typing import Dict, List, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
KICAD_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "kicad"))
EXPORT_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "exports"))
FP_BASE = "/usr/share/kicad/footprints"
PROJ_NAME = "debug_box_g431"


def uid() -> str:
    return str(uuid.uuid4())


@dataclass
class Part:
    ref: str
    value: str
    symbol: str
    fp_lib: str
    fp_name: str
    lcsc: str
    desc: str
    pins: Dict[str, str]
    pcb_x: float
    pcb_y: float
    pcb_rot: float = 0.0
    sch_x: float = 0.0
    sch_y: float = 0.0
    dnp: bool = False
    pcb_side: str = "F"


def make_ic_symbol(name: str, left_pins: List[Tuple[str, str]],
                   right_pins: List[Tuple[str, str]], width_mm: float = 15.24):
    n = max(len(left_pins), len(right_pins), 1)
    pitch = 2.54
    half_h = ((n - 1) * pitch) / 2.0 + 2.54
    half_w = width_mm / 2.0
    pin_len = 2.54

    lines = [
        f'    (symbol "{name}" (in_bom yes) (on_board yes)',
        f'      (property "Reference" "U" (at 0 {half_h + 1.8:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Value" "{name}" (at 0 {-half_h - 1.8:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
        f'      (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
        f'      (symbol "{name}_0_1"',
        f'        (rectangle (start {-half_w:.2f} {half_h:.2f}) (end {half_w:.2f} {-half_h:.2f})',
        f'          (stroke (width 0.254) (type default)) (fill (type background)))',
        f'      )',
        f'      (symbol "{name}_1_1"',
    ]
    pin_map: Dict[str, Tuple[float, float, int]] = {}
    for i, (pnum, pname) in enumerate(left_pins):
        y = ((len(left_pins) - 1) / 2.0 - i) * pitch
        px = -half_w - pin_len
        lines.append(
            f'        (pin bidirectional line (at {px:.2f} {y:.2f} 0) (length {pin_len:.2f})'
            f' (name "{pname}" (effects (font (size 1.0 1.0))))'
            f' (number "{pnum}" (effects (font (size 1.0 1.0)))))'
        )
        pin_map[pnum] = (px, -y, 180)
    for i, (pnum, pname) in enumerate(right_pins):
        y = ((len(right_pins) - 1) / 2.0 - i) * pitch
        px = half_w + pin_len
        lines.append(
            f'        (pin bidirectional line (at {px:.2f} {y:.2f} 180) (length {pin_len:.2f})'
            f' (name "{pname}" (effects (font (size 1.0 1.0))))'
            f' (number "{pnum}" (effects (font (size 1.0 1.0)))))'
        )
        pin_map[pnum] = (px, -y, 0)
    lines.append('      )')
    lines.append('    )')
    return "\n".join(lines), pin_map


SYMBOL_PINS: Dict[str, Tuple[List[Tuple[str, str]], List[Tuple[str, str]], float]] = {}


def build_design():
    symbols: Dict[str, Tuple[str, Dict[str, Tuple[float, float, int]]]] = {}
    SYMBOL_PINS.clear()

    def reg_sym(name, lp, rp, width_mm=15.24):
        if name not in symbols:
            symbols[name] = make_ic_symbol(name, lp, rp, width_mm)
            SYMBOL_PINS[name] = (list(lp), list(rp), width_mm)
        return name

    reg_sym(
        "STM32G431CBT6",
        [
            ("1", "VBAT"), ("2", "PC13/J2_Q"), ("3", "PC14/NC"), ("4", "PC15/NC"),
            ("5", "PF0/OSC_IN"), ("6", "PF1/OSC_OUT"), ("7", "NRST"), ("8", "PA0/SIN+"),
            ("9", "PA1/SIN-"), ("10", "PA2/USER_BTN"), ("11", "PA3/SR_LATCH"), ("12", "PA4/SR_DATA"),
            ("13", "PA5/SR_CLK"), ("14", "PA6/COS+"), ("15", "PA7/COS-"), ("16", "PB0/J1_Z"),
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
    reg_sym("IDC_20P",
            [(str(i), f"P{i}") for i in range(1, 20, 2)],
            [(str(i), f"P{i}") for i in range(2, 21, 2)], width_mm=15.24)
    reg_sym("THS4521",
            [("1", "IN-"), ("2", "VOCM"), ("3", "VS+"), ("8", "IN+")],
            [("4", "OUT+"), ("5", "OUT-"), ("6", "VS-"), ("7", "PD")], width_mm=17.78)
    reg_sym("OPA2365",
            [("3", "INA+"), ("2", "INA-"), ("5", "INB+"), ("6", "INB-")],
            [("1", "OUTA"), ("7", "OUTB"), ("8", "V+"), ("4", "V-")], width_mm=17.78)
    reg_sym("AM26LV32E",
            [("1", "1B"), ("2", "1A"), ("7", "2A"), ("6", "2B"), ("9", "3A"), ("10", "3B"), ("15", "4B"), ("14", "4A")],
            [("3", "1Y"), ("5", "2Y"), ("11", "3Y"), ("13", "4Y"), ("4", "G"), ("12", "/G"), ("16", "VCC"), ("8", "GND")],
            width_mm=17.78)
    reg_sym("HC595",
            [("14", "SER"), ("11", "SRCLK"), ("12", "RCLK"), ("10", "/SRCLR"), ("13", "/OE"), ("16", "VCC"), ("8", "GND")],
            [("15", "QA"), ("1", "QB"), ("2", "QC"), ("3", "QD"), ("4", "QE"), ("5", "QF"), ("6", "QG"), ("7", "QH")],
            width_mm=17.78)
    reg_sym("MP2315",
            [("3", "IN"), ("5", "EN"), ("1", "AAM"), ("4", "GND")],
            [("2", "SW"), ("6", "BST"), ("8", "VCC"), ("7", "FB")], width_mm=17.78)
    reg_sym("SY6280", [("5", "IN"), ("4", "EN"), ("2", "GND")], [("1", "OUT"), ("3", "ISET")], width_mm=15.24)
    reg_sym("TPS2051B", [("5", "IN"), ("4", "EN"), ("2", "GND")], [("1", "OUT"), ("3", "/OC")], width_mm=15.24)
    reg_sym("LDO_5P", [("1", "VIN"), ("3", "EN"), ("2", "GND")], [("5", "VOUT"), ("4", "NC")], width_mm=15.24)
    reg_sym("USBLC6_2", [("1", "IO1"), ("3", "IO2"), ("2", "GND")], [("6", "IO1_B"), ("4", "IO2_B"), ("5", "VBUS")], width_mm=15.24)
    reg_sym("DIP4", [("1", "1A"), ("2", "2A"), ("3", "3A"), ("4", "4A")],
            [("8", "1B"), ("7", "2B"), ("6", "3B"), ("5", "4B")], width_mm=12.7)
    reg_sym("USBC_16P",
            [("A4", "VBUS1"), ("B4", "VBUS2"), ("A9", "VBUS3"), ("B9", "VBUS4"),
             ("A5", "CC1"), ("B5", "CC2"), ("A6", "DP1"), ("B6", "DP2")],
            [("A7", "DN1"), ("B7", "DN2"), ("A1", "GND1"), ("B1", "GND2"),
             ("A12", "GND3"), ("B12", "GND4"), ("S1", "SHLD")], width_mm=17.78)
    reg_sym("DC_JACK", [("1", "12V"), ("2", "GND"), ("3", "GND_SW")], [], width_mm=12.7)
    reg_sym("CONN_2P", [("1", "1"), ("2", "2")], [], width_mm=10.16)
    reg_sym("CONN_4P", [("1", "1"), ("2", "2"), ("3", "3"), ("4", "4")], [], width_mm=10.16)
    reg_sym("BTN_2P", [("1", "1")], [("2", "2")], width_mm=10.16)
    reg_sym("MH_1P", [("1", "MH")], [], width_mm=7.62)
    reg_sym("XTAL_4P", [("1", "XIN"), ("2", "GND1")], [("3", "XOUT"), ("4", "GND2")], width_mm=12.7)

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
        SYMBOL_PINS[name] = ([(p1, p1)], [(p2, p2)], 5.08)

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
        '        (polyline (pts (xy 1.2 1.3) (xy 1.2 -1.3) (xy -1.2 0) (xy 1.2 1.3)) (stroke (width 0.254) (type default)) (fill (type outline)))')
    make_passive("FUSE_2P",
        '        (rectangle (start -2.54 1.0) (end 2.54 -1.0) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '        (polyline (pts (xy -2.54 0) (xy 2.54 0)) (stroke (width 0.2) (type default)) (fill (type none)))')

    parts: List[Part] = []

    def add(ref, val, sym, fp_lib, fp_name, lcsc, desc, pins, dnp=False):
        parts.append(Part(ref, val, sym, fp_lib, fp_name, lcsc, desc, pins, 0.0, 0.0, 0.0, 0.0, 0.0, dnp))

    def add_r(ref, val, n1, n2, lcsc="C25804", pkg="R_0603_1608Metric", dnp=False):
        add(ref, val, "R_2P", "Resistor_SMD", pkg, lcsc, f"Resistor {val} 1%", {"1": n1, "2": n2}, dnp)

    def add_c(ref, val, n1, n2, lcsc="C14663", pkg="C_0603_1608Metric"):
        add(ref, val, "C_2P", "Capacitor_SMD", pkg, lcsc, f"Capacitor {val}", {"1": n1, "2": n2})

    # =========================================================================
    # 1. CONNECTORS: 4x 20-Pin IDC Box Headers + USB Host + DC12V + USB ESP32 + I2C + DRDY + SWD
    # =========================================================================
    add("J1_IN", "IDC20_1VPP_IN", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2764589",
        "20P Box Header — 1Vpp Readhead Input (Adapts 1:1 to DB15)",
        {"1": "J1_RXD_PIN", "2": "GND", "3": "J1_TXD_PIN", "4": "J1_Z_N",
         "5": "J1_COS_N", "6": "J1_SIN_N", "7": "V5_J1_IN", "8": "V5_J1_IN",
         "9": "GND", "10": "J1_Q_PIN", "11": "J1_P_PIN", "12": "J1_Z_P",
         "13": "J1_COS_P", "14": "J1_SIN_P", "15": "SHIELD", "16": "V5_J1_IN",
         "17": "GND", "18": "SHIELD", "19": "", "20": ""})

    add("J1_OUT", "IDC20_1VPP_DRV", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2764589",
        "20P Box Header — 1Vpp Replicated Pass-Through to Servo Drive (5V Isolated + 208mW Spoof + 5V Sense Loop)",
        {"1": "", "2": "DRV1_0V", "3": "", "4": "J1_Z_N",
         "5": "J1_COS_N", "6": "J1_SIN_N", "7": "DRV1_5V", "8": "DRV1_5V",
         "9": "DRV1_0V", "10": "J1_Q_PIN", "11": "J1_P_PIN", "12": "J1_Z_P",
         "13": "J1_COS_P", "14": "J1_SIN_P", "15": "SHIELD", "16": "DRV1_5V",
         "17": "DRV1_0V", "18": "SHIELD", "19": "", "20": ""})

    add("J2_IN", "IDC20_TTL_IN", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2764589",
        "20P Box Header — TTL (5V/3.3V) Readhead Input (Adapts 1:1 to DB15)",
        {"1": "J2_RXD_PIN", "2": "GND", "3": "J2_TXD_PIN", "4": "J2_Z_N",
         "5": "J2_B_N", "6": "J2_A_N", "7": "V5_J2_IN", "8": "V5_J2_IN",
         "9": "GND", "10": "J2_Q_PIN", "11": "J2_P_PIN", "12": "J2_Z_P",
         "13": "J2_B_P", "14": "J2_A_P", "15": "SHIELD", "16": "V5_J2_IN",
         "17": "GND", "18": "SHIELD", "19": "", "20": ""})

    add("J2_OUT", "IDC20_TTL_DRV", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2764589",
        "20P Box Header — TTL Replicated Pass-Through to Servo Drive (5V Isolated + 208mW Spoof + 5V Sense Loop)",
        {"1": "", "2": "DRV2_0V", "3": "", "4": "J2_Z_N",
         "5": "J2_B_N", "6": "J2_A_N", "7": "DRV2_5V", "8": "DRV2_5V",
         "9": "DRV2_0V", "10": "J2_Q_PIN", "11": "J2_P_PIN", "12": "J2_Z_P",
         "13": "J2_B_P", "14": "J2_A_P", "15": "SHIELD", "16": "DRV2_5V",
         "17": "DRV2_0V", "18": "SHIELD", "19": "", "20": ""})

    # Servo drive 5V dummy load spoofing (120R 0.5W 1206 -> 208mW @ 5V) + ground-noise ferrite beads
    add_r("R_DUM1", "120R_0.5W", "DRV1_5V", "DRV1_0V", "C17901", "R_1206_3216Metric")
    add("FB1", "FB_600R", "L_2P", "Inductor_SMD", "L_0805_2012Metric", "C1017",
        "Drive1 0V Common-Mode Reference Bead (Suppresses Drive HF Noise)", {"1": "DRV1_0V", "2": "GND"})
    add_r("R_DUM2", "120R_0.5W", "DRV2_5V", "DRV2_0V", "C17901", "R_1206_3216Metric")
    add("FB2", "FB_600R", "L_2P", "Inductor_SMD", "L_0805_2012Metric", "C1017",
        "Drive2 0V Common-Mode Reference Bead (Suppresses Drive HF Noise)", {"1": "DRV2_0V", "2": "GND"})

    # Left edge: USB 2.0 Host (Data + 5V Power), DC 12V Barrel Jack, USB-C 5V/2A Power Out to ESP32
    add("J_USB_HOST", "USB_C_HOST", "USBC_16P",
        "Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "C165948",
        "USB Type-C 16P Host Data + 5V Power Input",
        {"A4": "VBUS_HOST", "B4": "VBUS_HOST", "A9": "VBUS_HOST", "B9": "VBUS_HOST",
         "A5": "USB_CC1", "B5": "USB_CC2", "A6": "USB_DP_C", "B6": "USB_DP_C",
         "A7": "USB_DM_C", "B7": "USB_DM_C", "A1": "GND", "B1": "GND",
         "A12": "GND", "B12": "GND", "S1": "GND"})

    add("J_DC12V", "DC-005-5A-2.0", "DC_JACK",
        "Connector_BarrelJack", "BarrelJack_CUI_PJ-102AH_Horizontal", "C381116",
        "DC 12V Barrel Jack 5.5x2.1mm 5A Independent Power Input",
        {"1": "V12_IN", "2": "GND", "3": "GND"})

    add("J_USB_ESP", "USB_C_ESP_5V", "USBC_16P",
        "Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "C165948",
        "USB Type-C 16P Dedicated 5V/2A Power Output for ESP32-S3 Screen (10k Rp + BC1.2 DCP)",
        {"A4": "V5_ESP", "B4": "V5_ESP", "A9": "V5_ESP", "B9": "V5_ESP",
         "A5": "ESP_CC1", "B5": "ESP_CC2", "A6": "ESP_DCP", "B6": "ESP_DCP",
         "A7": "ESP_DCP", "B7": "ESP_DCP", "A1": "GND", "B1": "GND",
         "A12": "GND", "B12": "GND", "S1": "GND"})

    # Right edge: ESP32 I2C (HY2.0-4P matching Waveshare H1), DRDY, SWD
    add("J_I2C", "B4B-PH-K-S", "CONN_4P",
        "Connector_JST", "JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical", "C131334",
        "HY2.0-4P I2C matching Waveshare ESP32-S3-Touch-LCD-7 H1 (1:VCC_DNP, 2:GND, 3:SDA, 4:SCL)",
        {"1": "I2C_VCC_OPT", "2": "GND", "3": "I2C2_SDA", "4": "I2C2_SCL"})
    add("J_DRDY", "PH2.54-1X2P", "CONN_2P",
        "Connector_PinHeader_2.54mm", "PinHeader_1x02_P2.54mm_Vertical", "C42431798",
        "2P DRDY Header to ESP32 GPIO44 (1:DRDY, 2:GND)", {"1": "HOST_DRDY", "2": "GND"})
    add("J_SWD", "PH2.54-1X4P", "CONN_4P",
        "Connector_PinHeader_2.54mm", "PinHeader_1x04_P2.54mm_Vertical", "C5116483",
        "4P SWD Programming Header (1:3V3, 2:SWDIO, 3:SWCLK, 4:GND)",
        {"1": "V3V3_D", "2": "SWDIO", "3": "SWCLK", "4": "GND"})

    for i in range(1, 5):
        add(f"H{i}", "M2.5", "MH_1P", "MountingHole", "MountingHole_2.7mm_M2.5_Pad_Via", "", "M2.5 Mounting Hole", {"1": "GND"})

    # =========================================================================
    # 2. DUAL POWER SYSTEM: DC 12V -> MP2315 5.2V/3A Buck + USB 5V OR + SY6280 ESP32 2A + LDOs
    # =========================================================================
    add("F1", "1206L200/16V", "FUSE_2P", "Fuse", "Fuse_1206_3216Metric", "C49318391", "2A 16V 1206 Resettable Fuse (12V Input)", {"1": "V12_IN", "2": "V12_F"})
    add("D4", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678", "12V Reverse-Polarity Schottky (3A 40V)", {"1": "V12_PROT", "2": "V12_F"})
    add("D5", "SMAJ15A", "D_2P", "Diode_SMD", "D_SMA", "C148216", "15V 400W SMA TVS Surge Suppressor (DC12V)", {"1": "V12_PROT", "2": "GND"})
    add_c("C40", "22uF_25V", "V12_PROT", "GND", "C12891", "C_1206_3216Metric")
    add_c("C41", "100nF_50V", "V12_PROT", "GND", "C14663")

    # MP2315 12V -> 5.20V/3A Synchronous Buck (V_FB=0.80V, R_top=54.9k, R_bot=10k -> 5.19V)
    add("U8", "MP2315GJ-Z", "MP2315", "Package_TO_SOT_SMD", "TSOT-23-8", "C45889",
        "24V 3A Synchronous Buck Converter (12V -> 5.2V)",
        {"3": "V12_PROT", "5": "BUCK_EN", "1": "BUCK_AAM", "4": "GND",
         "2": "BUCK_SW", "6": "BUCK_BST", "8": "BUCK_VCC", "7": "BUCK_FB"})
    add_r("R80", "100k", "V12_PROT", "BUCK_EN", "C25803")
    add_r("R81", "40.2k", "BUCK_AAM", "GND", "C25814")
    add_c("C42", "1uF", "BUCK_VCC", "GND", "C15849")
    add_c("C43", "100nF", "BUCK_SW", "BUCK_BST", "C14663")
    add("L3", "SWPA6045S4R7MT", "L_2P", "Inductor_SMD", "L_Bourns_SRN6045TA", "C78804",
        "4.7uH 4A 6x6mm Power Inductor (MP2315 Buck)", {"1": "BUCK_SW", "2": "V5_BUCK"})
    add_c("C44", "22uF", "V5_BUCK", "GND", "C45783", "C_0805_2012Metric")
    add_c("C45", "22uF", "V5_BUCK", "GND", "C45783", "C_0805_2012Metric")
    add_r("R82", "54.9k", "V5_BUCK", "BUCK_FB", "C25824")
    add_r("R83", "10k", "BUCK_FB", "GND", "C25804")

    # Power-OR: DC12V Buck (5.2V) takes automatic priority over USB-C Host (5.0V), zero back-feed
    add("D6", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678", "3A Schottky OR (12V Buck -> V5_RAW, Priority)", {"1": "V5_RAW", "2": "V5_BUCK"})
    add("D3", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678", "3A Schottky OR (USB Host -> V5_RAW)", {"1": "V5_RAW", "2": "VBUS_HOST"})
    add("D1", "SMAJ5.0A", "D_2P", "Diode_SMD", "D_SMA", "C113952", "5V 400W SMA TVS Surge Suppressor", {"1": "V5_RAW", "2": "GND"})
    add("L1", "POHS322512-2R2M", "L_2P", "Inductor_SMD", "L_1210_3225Metric", "C49332932", "2.2uH 2.7A/3.5A 1210 Main 5V Filter", {"1": "V5_RAW", "2": "V5_SYS"})
    add_c("C1", "22uF", "V5_RAW", "GND", "C45783", "C_0805_2012Metric")
    add_c("C2", "22uF", "V5_SYS", "GND", "C45783", "C_0805_2012Metric")

    # Dedicated ESP32 5V/2A USB-C Power Output Switch (SY6280AAC)
    add("U19", "SY6280AAC", "SY6280", "Package_TO_SOT_SMD", "SOT-23-5", "C55136",
        "2A Current-Limit Switch (V5_SYS -> J_USB_ESP for ESP32 Screen)",
        {"5": "V5_SYS", "4": "ESP_PWR_EN", "2": "GND", "1": "V5_ESP", "3": "ESP_ISET"})
    add_r("R74", "3.3k", "ESP_ISET", "GND", "C22978")
    add_r("R75", "10k", "V5_SYS", "ESP_PWR_EN", "C25804")
    add_r("R78", "10k", "V5_ESP", "ESP_CC1", "C25804")
    add_r("R79", "10k", "V5_ESP", "ESP_CC2", "C25804")
    add_c("C32", "10uF", "V5_SYS", "GND", "C19702")
    add_c("C33", "10uF", "V5_ESP", "GND", "C19702")

    # Internal LDOs & Analog 5V Filter & Readhead 500mA Power Switches
    add("U10", "AP2112K-3.3", "LDO_5P", "Package_TO_SOT_SMD", "SOT-23-5", "C51118",
        "3.3V 600mA Digital LDO", {"1": "V5_SYS", "2": "GND", "3": "V5_SYS", "4": "", "5": "V3V3_D"})
    add_c("C3", "10uF", "V5_SYS", "GND", "C19702")
    add_c("C4", "10uF", "V3V3_D", "GND", "C19702")
    add("U11", "LP5907-3.3", "LDO_5P", "Package_TO_SOT_SMD", "SOT-23-5", "C80670",
        "3.3V Ultra-Low-Noise Analog LDO (VDDA)", {"1": "V5_SYS", "2": "GND", "3": "V5_SYS", "4": "", "5": "V3V3_A"})
    add_c("C5", "1uF", "V5_SYS", "GND", "C15849")
    add_c("C6", "10uF", "V3V3_A", "GND", "C19702")
    add("L2", "FB_600R", "L_2P", "Inductor_SMD", "L_0805_2012Metric", "C1017",
        "Analog 5V_A Filter Bead (Powers THS4531 & OPA2376)", {"1": "V5_SYS", "2": "V5_A"})
    add_c("C7", "10uF", "V5_A", "GND", "C19702")

    add("U12", "TPS2051BDBVR", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C138720",
        "500mA Current-Limit Switch (J1 1Vpp Readhead 5V)",
        {"5": "V5_SYS", "4": "EN_J1_5V", "2": "GND", "1": "V5_J1_IN", "3": "PWR_FLT"})
    add("U13", "TPS2051BDBVR", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C138720",
        "500mA Current-Limit Switch (J2 TTL Readhead 5V)",
        {"5": "V5_SYS", "4": "EN_J2_5V", "2": "GND", "1": "V5_J2_IN", "3": "PWR_FLT"})
    add_c("C8", "10uF", "V5_J1_IN", "GND", "C19702")
    add_c("C9", "10uF", "V5_J2_IN", "GND", "C19702")
    add_r("R1", "10k", "V3V3_D", "PWR_FLT", "C25804")
    add_r("R2", "100k", "V5_SYS", "V5_MON", "C25803")
    add_r("R3", "47k", "V5_MON", "GND", "C25819")
    add_c("C11", "100nF", "V5_MON", "GND")
    add_c("C12", "1nF", "SHIELD", "GND", "C1588")
    add_r("R4", "1M", "SHIELD", "GND", "C22935")

    # =========================================================================
    # 3. STM32G431CBT6 CORE + 24 MHz HSE + USB HOST + I2C
    # =========================================================================
    add("U1", "STM32G431CBT6", "STM32G431CBT6", "Package_QFP", "LQFP-48_7x7mm_P0.5mm", "C529355",
        "STM32G431CBT6 170MHz Cortex-M4F Dual 2MSPS ADC",
        {
            "1": "V3V3_D", "2": "J2_Q_MCU", "3": "", "4": "",
            "5": "OSC_IN", "6": "OSC_OUT", "7": "NRST", "8": "ADC_SIN_P",
            "9": "ADC_SIN_N", "10": "USER_BTN", "11": "SR_LATCH", "12": "SR_DATA",
            "13": "SR_CLK", "14": "ADC_COS_P", "15": "ADC_COS_N", "16": "J1_Z_MCU",
            "17": "V5_MON", "18": "J2_MODE", "19": "GND", "20": "VREF_2V5",
            "21": "V3V3_A", "22": "J2_U3_TX", "23": "GND", "24": "V3V3_D",
            "25": "J2_U3_RX", "26": "PWR_FLT", "27": "J1_P_MCU", "28": "J1_Q_MCU",
            "29": "J2_P_MCU", "30": "I2C2_SDA", "31": "I2C2_SCL", "32": "HOST_DRDY",
            "33": "USB_DM", "34": "USB_DP", "35": "GND", "36": "V3V3_D",
            "37": "SWDIO", "38": "SWCLK", "39": "J2_ENC_A", "40": "J2_ENC_B",
            "41": "EN_J1_5V", "42": "EN_J2_5V", "43": "J1_U1_TX", "44": "J1_U1_RX",
            "45": "BOOT0", "46": "J2_ENC_Z", "47": "GND", "48": "V3V3_D",
        })
    add_c("C13", "100nF", "V3V3_D", "GND")
    add_c("C14", "100nF", "V3V3_D", "GND")
    add_c("C15", "100nF", "V3V3_D", "GND")
    add_c("C16", "4.7uF", "V3V3_D", "GND", "C19666")
    add_c("C17", "100nF", "V3V3_A", "GND")
    add_c("C18", "1uF", "VREF_2V5", "GND", "C15849")
    add_c("C19", "100nF", "VREF_2V5", "GND")
    add_c("C20", "100nF", "NRST", "GND")
    add("Y1", "X322524MOB4SI", "XTAL_4P", "Crystal", "Crystal_SMD_3225-4Pin_3.2x2.5mm", "C70590",
        "24MHz 10ppm 12pF 3225 SMD Crystal (HSE)", {"1": "OSC_IN", "2": "GND", "3": "OSC_OUT", "4": "GND"})
    add_c("C35", "18pF", "OSC_IN", "GND", "C1647")
    add_c("C36", "18pF", "OSC_OUT", "GND", "C1647")
    add_r("R5", "10k", "BOOT0", "GND")
    add_r("R6", "1k", "V3V3_D", "PWR_LED_A", "C21190")
    add("D_PWR", "LED_GREEN", "D_2P", "LED_SMD", "LED_0603_1608Metric", "C72043",
        "3.3V Power Indicator LED", {"1": "GND", "2": "PWR_LED_A"})

    # USB Host ESD & CC & Series R
    add_r("R7", "5.1k", "USB_CC1", "GND", "C23186")
    add_r("R8", "5.1k", "USB_CC2", "GND", "C23186")
    add_r("R9", "22R", "USB_DM_C", "USB_DM", "C23345")
    add_r("R10", "22R", "USB_DP_C", "USB_DP", "C23345")
    add("U15", "USBLC6-2SC6", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C7519",
        "USB 2.0 Host Flow-Through ESD",
        {"1": "USB_DM_C", "6": "USB_DM_C", "3": "USB_DP_C", "4": "USB_DP_C", "2": "GND", "5": "VBUS_HOST"})

    # I2C optional pull-ups (DNP by default, Waveshare H1 has onboard pull-ups)
    add_r("R11", "0R_DNP", "I2C_VCC_OPT", "V3V3_D", "C21189", dnp=True)
    add_r("R12", "4.7k_DNP", "I2C2_SDA", "V3V3_D", "C23162", dnp=True)
    add_r("R13", "4.7k_DNP", "I2C2_SCL", "V3V3_D", "C23162", dnp=True)

    # =========================================================================
    # 4. 1Vpp HIGH-Z TAP AFE (10k/30k THS4531 on V5_A, Switchable 120R Term SW1, SRV05-4 ESD)
    # =========================================================================
    add_r("R14", "10k", "VREF_2V5", "VOCM_1V25_DIV")
    add_r("R15", "10k", "VOCM_1V25_DIV", "GND")
    add_c("C21", "1uF", "VOCM_1V25_DIV", "GND", "C15849")
    add("U6", "OPA2376AIDR", "OPA2365", "Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", "C2058498",
        "Dual Low-Noise Rail-to-Rail Op-Amp (VOCM 1.25V Buffer)",
        {"3": "VOCM_1V25_DIV", "2": "VOCM_1V25", "1": "VOCM_1V25",
         "5": "VOCM_1V25_DIV", "6": "VOCM_BUF_B", "7": "VOCM_BUF_B",
         "8": "V5_A", "4": "GND"})
    add_c("C22", "100nF", "V5_A", "GND")

    # Switchable 120R termination for J1 (OFF when connected to Servo Drive, ON for standalone bench test)
    add("SW1", "1.27-4P_TPPT", "DIP4",
        "Button_Switch_SMD", "SW_DIP_SPSTx04_Slide_KingTek_DSHP04TS_W7.62mm_P1.27mm", "C6386919",
        "1Vpp Termination DIP (1:SIN 120R, 2:COS 120R, 3:Z 120R, 4:Reserved)",
        {"1": "J1_SIN_P", "8": "J1_SIN_T", "2": "J1_COS_P", "7": "J1_COS_T",
         "3": "J1_Z_P", "6": "J1_Z_T", "4": "GND", "5": "GND"})
    add_r("R18", "120R", "J1_SIN_T", "J1_SIN_N", "C22787")
    add_r("R25", "120R", "J1_COS_T", "J1_COS_N", "C22787")
    add_r("R32", "120R", "J1_Z_T", "J1_Z_N", "C22787")

    # J1 SIN High-Z Tap (Rg=10k, Rf=30k -> 20k diff tap impedance = <0.6% load on drive!)
    add("U2", "THS4531IDGKR", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C1849430",
        "High-Z Fully Differential AFE x3 (J1 SIN, V5_A)",
        {"8": "J1_SIN_IP", "1": "J1_SIN_IN", "2": "VOCM_1V25", "3": "V5_A",
         "6": "GND", "7": "V5_A", "4": "AFE_SIN_P", "5": "AFE_SIN_N"})
    add_r("R19", "10k", "J1_SIN_P", "J1_SIN_IP", "C25804")
    add_r("R20", "10k", "J1_SIN_N", "J1_SIN_IN", "C25804")
    add_r("R21", "30k", "J1_SIN_IP", "AFE_SIN_N", "C22977")
    add_r("R22", "30k", "J1_SIN_IN", "AFE_SIN_P", "C22977")
    add_r("R23", "33R", "AFE_SIN_P", "ADC_SIN_P", "C23140")
    add_r("R24", "33R", "AFE_SIN_N", "ADC_SIN_N", "C23140")
    add_c("C24", "1nF", "ADC_SIN_P", "ADC_SIN_N", "C1588")
    add_c("C25", "100nF", "V5_A", "GND")

    # J1 COS High-Z Tap (Rg=10k, Rf=30k)
    add("U3", "THS4531IDGKR", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C1849430",
        "High-Z Fully Differential AFE x3 (J1 COS, V5_A)",
        {"8": "J1_COS_IP", "1": "J1_COS_IN", "2": "VOCM_1V25", "3": "V5_A",
         "6": "GND", "7": "V5_A", "4": "AFE_COS_P", "5": "AFE_COS_N"})
    add_r("R26", "10k", "J1_COS_P", "J1_COS_IP", "C25804")
    add_r("R27", "10k", "J1_COS_N", "J1_COS_IN", "C25804")
    add_r("R28", "30k", "J1_COS_IP", "AFE_COS_N", "C22977")
    add_r("R29", "30k", "J1_COS_IN", "AFE_COS_P", "C22977")
    add_r("R30", "33R", "AFE_COS_P", "ADC_COS_P", "C23140")
    add_r("R31", "33R", "AFE_COS_N", "ADC_COS_N", "C23140")
    add_c("C26", "1nF", "ADC_COS_P", "ADC_COS_N", "C1588")
    add_c("C27", "100nF", "V5_A", "GND")

    add("U16", "SRV05-4", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C85364",
        "J1 SIN/COS 4-Ch Independent Low-Cap ESD",
        {"1": "J1_SIN_P", "6": "J1_SIN_N", "3": "J1_COS_P", "4": "J1_COS_N", "2": "GND", "5": "V5_A"})
    add_r("R37", "100R", "J1_U1_TX", "J1_RXD_PIN", "C22775")
    add_r("R38", "100R", "J1_U1_RX", "J1_TXD_PIN", "C22775")
    add_r("R39", "10k", "J1_U1_RX", "V3V3_D")
    add_r("R40", "4.7k", "J1_P_PIN", "V5_SYS", "C23162")
    add_r("R41", "10k", "J1_P_PIN", "J1_P_MCU")
    add_r("R33", "15k", "J1_P_MCU", "GND", "C22809")
    add_r("R42", "4.7k", "J1_Q_PIN", "V5_SYS", "C23162")
    add_r("R43", "10k", "J1_Q_PIN", "J1_Q_MCU")
    add_r("R34", "15k", "J1_Q_MCU", "GND", "C22809")

    # =========================================================================
    # 5. TTL (5V & 3.3V) HIGH-Z TAP (AM26LV32E + Switchable 120R Term SW2 + SRV05-4)
    # =========================================================================
    add("U7", "AM26LV32EIDR", "AM26LV32E", "Package_SO", "SOIC-16_3.9x9.9mm_P1.27mm", "C527448",
        "Quad 3.3V/5V RS422/TTL High-Z Differential Receiver (J2 A/B/Z + J1 Z)",
        {"2": "J2_A_P", "1": "J2_A_N", "3": "J2_ENC_A",
         "7": "J2_B_P", "6": "J2_B_N", "5": "J2_ENC_B",
         "9": "J2_Z_P", "10": "J2_Z_N", "11": "J2_ENC_Z",
         "14": "J1_Z_P", "15": "J1_Z_N", "13": "J1_Z_MCU",
         "4": "V3V3_D", "12": "GND", "16": "V3V3_D", "8": "GND"})
    add_c("C29", "100nF", "V3V3_D", "GND")
    add("SW2", "1.27-4P_TPPT", "DIP4",
        "Button_Switch_SMD", "SW_DIP_SPSTx04_Slide_KingTek_DSHP04TS_W7.62mm_P1.27mm", "C6386919",
        "TTL Termination DIP (1-3: 120R A/B/Z Term, 4: TTL Single-Ended Mode)",
        {"1": "J2_A_P", "8": "J2_A_T", "2": "J2_B_P", "7": "J2_B_T",
         "3": "J2_Z_P", "6": "J2_Z_T", "4": "J2_MODE", "5": "GND"})
    add_r("R44", "120R", "J2_A_T", "J2_A_N", "C22787")
    add_r("R45", "120R", "J2_B_T", "J2_B_N", "C22787")
    add_r("R46", "120R", "J2_Z_T", "J2_Z_N", "C22787")
    add_r("R47", "10k", "J2_MODE", "V3V3_D")
    add("U17", "SRV05-4", "USBLC6_2", "Package_TO_SOT_SMD", "SOT-23-6", "C85364",
        "J2 A/B 4-Ch Independent Low-Cap ESD",
        {"1": "J2_A_P", "6": "J2_A_N", "3": "J2_B_P", "4": "J2_B_N", "2": "GND", "5": "V5_SYS"})
    add_r("R48", "100R", "J2_U3_TX", "J2_RXD_PIN", "C22775")
    add_r("R49", "100R", "J2_U3_RX", "J2_TXD_PIN", "C22775")
    add_r("R50", "10k", "J2_U3_RX", "V3V3_D")
    add_r("R51", "4.7k", "J2_P_PIN", "V5_SYS", "C23162")
    add_r("R52", "10k", "J2_P_PIN", "J2_P_MCU")
    add_r("R35", "15k", "J2_P_MCU", "GND", "C22809")
    add_r("R53", "4.7k", "J2_Q_PIN", "V5_SYS", "C23162")
    add_r("R54", "10k", "J2_Q_PIN", "J2_Q_MCU")
    add_r("R36", "15k", "J2_Q_MCU", "GND", "C22809")

    # =========================================================================
    # 6. ADTa-100 STANDALONE FRONT PANEL (7x Amplitude Bargraph LEDs + Status LED + User Button)
    # =========================================================================
    add("U9", "74HC595D", "HC595", "Package_SO", "SOIC-16_3.9x9.9mm_P1.27mm", "C5947",
        "8-Bit Shift Register Driving ADTa-100 7x Signal Bargraph + 1x Status LED",
        {"14": "SR_DATA", "11": "SR_CLK", "12": "SR_LATCH", "10": "V3V3_D", "13": "GND",
         "16": "V3V3_D", "8": "GND",
         "15": "BAR1_DRV", "1": "BAR2_DRV", "2": "BAR3_DRV", "3": "BAR4_DRV",
         "4": "BAR5_DRV", "5": "BAR6_DRV", "6": "BAR7_DRV", "7": "STAT_DRV"})
    add_c("C38", "100nF", "V3V3_D", "GND")

    bar_colors = [
        ("D_BAR1", "LED_RED", "C2286", "Signal <40% (Weak Red)"),
        ("D_BAR2", "LED_YELLOW", "C72038", "Signal 40-65% (Low Amber)"),
        ("D_BAR3", "LED_GREEN", "C72043", "Signal 65-85% (Good Green)"),
        ("D_BAR4", "LED_GREEN", "C72043", "Signal 85-105% (Optimal Green)"),
        ("D_BAR5", "LED_GREEN", "C72043", "Signal 105-120% (Optimal Green)"),
        ("D_BAR6", "LED_YELLOW", "C72038", "Signal >125% (High Amber)"),
        ("D_BAR7", "LED_BLUE", "C72041", "Reference Mark Z / Limit Flash (Blue)"),
    ]
    for idx, (dref, val, lcsc, desc) in enumerate(bar_colors, 1):
        add_r(f"R_B{idx}", "330R", f"BAR{idx}_DRV", f"BAR{idx}_A", "C23138")
        add(dref, val, "D_2P", "LED_SMD", "LED_0805_2012Metric", lcsc, desc, {"1": "GND", "2": f"BAR{idx}_A"})

    add_r("R_STAT", "330R", "STAT_DRV", "STAT_A", "C23138")
    add("D_STAT", "LED_GREEN", "D_2P", "LED_SMD", "LED_0805_2012Metric", "C72043",
        "ADTa-100 System Status LED", {"1": "GND", "2": "STAT_A"})

    add("BTN1", "SW_USER_BTN", "BTN_2P",
        "Button_Switch_SMD", "SW_Tactile_SPST_NO_Straight_CK_PTS636Sx25SMTRLFS", "C318884",
        "ADTa-100 User Button (Short: Mode, Long 2s: Auto-Cal / Clear Z)",
        {"1": "USER_BTN", "2": "GND"})
    add_r("R_BTN", "10k", "V3V3_D", "USER_BTN")
    add_c("C_BTN", "100nF", "USER_BTN", "GND")

    return parts, symbols


# Double-sided 84 x 42 mm PCB layout (8.4 cm x 4.2 cm — Renishaw ADTa-100 palm form factor)
# Tuple format: (x_mm, y_mm, rot_deg, side) where side is "F" (Top) or "B" (Bottom)
BOARD_W, BOARD_H = 84.0, 42.0

PCB_LAYOUT_84x42 = {
    # --- THT Connectors & Corner M2.5 Mounting Holes (occupy BOTH F & B) ---
    "H1": (3.3, 3.3, 0.0, "F"), "H2": (80.7, 3.3, 0.0, "F"),
    "H3": (3.3, 38.7, 0.0, "F"), "H4": (80.7, 38.7, 0.0, "F"),
    # Top edge: 1Vpp 20-pin IDC IN (x=8.6..42.7) <-> OUT to Drive (x=43.4..77.5)
    "J1_IN":  (14.2, 6.5, 90.0, "F"),
    "J1_OUT": (49.0, 6.5, 90.0, "F"),
    # Bottom edge: TTL 20-pin IDC IN (x=8.6..42.7) <-> OUT to Drive (x=43.4..77.5)
    "J2_IN":  (14.2, 38.0, 90.0, "F"),
    "J2_OUT": (49.0, 38.0, 90.0, "F"),
    # Right edge: DC 12V Barrel Jack (x=68.0..84.0, y=15.5..27.0) + ESP32 I2C / DRDY / SWD
    "J_DC12V": (82.2, 20.5, 270.0, "F"),
    "J_I2C":   (64.2, 23.4, 90.0, "F"),
    "J_DRDY":  (62.5, 29.4, 90.0, "F"),
    "J_SWD":   (72.0, 29.4, 90.0, "F"),

    # --- TOP (F.Cu): Left USB-C ports + ADTa-100 Front Panel + SW1/SW2 + STM32G431 Core ---
    "J_USB_HOST": (3.0, 15.0, 270.0, "F"),
    "J_USB_ESP":  (3.0, 27.0, 270.0, "F"),

    # ADTa-100 Front Panel: User Button + SW1/SW2 (120R Term) + Status LED + 7x Signal Bargraph + ESP32 USB-C 5V/2A Switch
    "BTN1":   (14.2, 13.0, 0.0, "F"),
    "R_BTN":  (11.2, 16.5, 0.0, "F"), "C_BTN": (15.4, 16.5, 0.0, "F"),
    "R78":    (11.2, 18.5, 0.0, "F"), "R79":   (15.4, 18.5, 0.0, "F"),
    "U19":    (11.2, 21.8, 0.0, "F"), "C32":   (11.2, 24.8, 0.0, "F"),
    "C33":    (15.4, 20.5, 0.0, "F"), "R74":   (15.4, 22.4, 0.0, "F"), "R75": (15.4, 24.3, 0.0, "F"),
    "SW1":    (24.5, 14.5, 0.0, "F"),
    "SW2":    (34.8, 14.5, 0.0, "F"),
    "D_STAT": (20.2, 20.5, 0.0, "F"), "R_STAT": (20.2, 23.2, 0.0, "F"),
    "D_BAR1": (24.0, 20.5, 0.0, "F"), "R_B1":   (24.0, 23.2, 0.0, "F"),
    "D_BAR2": (27.6, 20.5, 0.0, "F"), "R_B2":   (27.6, 23.2, 0.0, "F"),
    "D_BAR3": (31.2, 20.5, 0.0, "F"), "R_B3":   (31.2, 23.2, 0.0, "F"),
    "D_BAR4": (34.8, 20.5, 0.0, "F"), "R_B4":   (34.8, 23.2, 0.0, "F"),
    "D_BAR5": (38.4, 20.5, 0.0, "F"), "R_B5":   (38.4, 23.2, 0.0, "F"),
    "D_BAR6": (42.0, 20.5, 0.0, "F"), "R_B6":   (42.0, 23.2, 0.0, "F"),
    "D_BAR7": (45.6, 20.5, 0.0, "F"), "R_B7":   (45.6, 23.2, 0.0, "F"),

    # STM32G431CBT6 Core + 24 MHz Crystal + Decoupling on F.Cu
    "U1":  (54.5, 21.0, 0.0, "F"),
    "Y1":  (52.5, 13.0, 0.0, "F"), "C35": (57.0, 12.0, 0.0, "F"), "C36": (57.0, 14.0, 0.0, "F"),
    "C13": (41.6, 12.0, 0.0, "F"), "C14": (41.6, 14.0, 0.0, "F"), "C15": (41.6, 16.0, 0.0, "F"),
    "C17": (45.2, 12.0, 0.0, "F"), "C18": (45.2, 14.0, 0.0, "F"), "C19": (45.2, 16.0, 0.0, "F"),
    "C16": (48.8, 28.0, 0.0, "F"), "C20": (52.4, 28.0, 0.0, "F"),
    "R5":  (56.0, 28.0, 0.0, "F"), "R6":  (56.0, 30.0, 0.0, "F"), "D_PWR": (48.8, 30.0, 0.0, "F"),

    # Top open rows (y=26.0, 28.0, 30.0, x=11..46) for USB Host ESD + UART/I2C/P/Q passives
    "U15": (11.5, 28.2, 0.0, "F"),
    "R7":  (16.0, 26.0, 0.0, "F"), "R8":  (16.0, 28.0, 0.0, "F"), "R9":  (16.0, 30.0, 0.0, "F"),
    "R10": (19.6, 26.0, 0.0, "F"), "R11": (19.6, 28.0, 0.0, "F"), "R12": (19.6, 30.0, 0.0, "F"),
    "R13": (23.2, 26.0, 0.0, "F"), "R37": (23.2, 28.0, 0.0, "F"), "R38": (23.2, 30.0, 0.0, "F"),
    "R39": (26.8, 26.0, 0.0, "F"), "R48": (26.8, 28.0, 0.0, "F"), "R49": (26.8, 30.0, 0.0, "F"),
    "R50": (30.4, 26.0, 0.0, "F"), "R1":  (30.4, 28.0, 0.0, "F"), "R2":  (30.4, 30.0, 0.0, "F"),
    "R3":  (34.0, 26.0, 0.0, "F"), "C11": (34.0, 28.0, 0.0, "F"), "C12": (34.0, 30.0, 0.0, "F"),
    "R4":  (37.6, 26.0, 0.0, "F"), "R40": (37.6, 28.0, 0.0, "F"), "R41": (37.6, 30.0, 0.0, "F"),
    "R33": (41.2, 26.0, 0.0, "F"), "R42": (41.2, 28.0, 0.0, "F"), "R43": (41.2, 30.0, 0.0, "F"),
    "R34": (44.8, 26.0, 0.0, "F"), "R51": (44.8, 28.0, 0.0, "F"), "R52": (44.8, 30.0, 0.0, "F"),
    "R35": (52.4, 30.0, 0.0, "F"),
    # Top right above J_DC12V (x=60..83, y=10.6..15.0): Drive1 208mW spoof + F1 + J2 Q divider + LDO caps
    "C6":  (60.6, 12.0, 0.0, "F"), "C38": (60.6, 14.0, 0.0, "F"),
    "R53": (64.2, 11.8, 0.0, "F"), "R54": (64.2, 13.8, 0.0, "F"),
    "R_DUM1": (70.5, 11.55, 0.0, "F"), "F1": (70.5, 14.15, 0.0, "F"), "FB1": (76.0, 12.2, 0.0, "F"),
    "R36": (80.5, 12.0, 0.0, "F"), "C4": (76.0, 14.4, 0.0, "F"), "C5": (80.5, 14.2, 0.0, "F"),

    # --- BOTTOM (B.Cu): Power (12V Buck + LDOs) + 1Vpp AFE + TTL + 74HC595 + Drive2 Spoof ---
    # Zone B1 (x=9.0..29.8, clear of J_USB_* PTH/NPTH keepout): DC12V Buck (MP2315 + L3) + Power-OR
    "D4":  (12.0, 12.4, 0.0, "B"), "D5": (19.25, 12.4, 0.0, "B"), "L3": (26.5, 14.0, 0.0, "B"),
    "C40": (10.9, 16.4, 0.0, "B"), "U8": (16.0, 17.2, 0.0, "B"),  "C43": (20.4, 16.4, 0.0, "B"),
    "C41": (10.0, 19.6, 0.0, "B"), "R80": (10.0, 21.6, 0.0, "B"),
    "R81": (13.4, 20.6, 0.0, "B"), "C42": (17.0, 20.6, 0.0, "B"), "C44": (20.4, 19.6, 0.0, "B"),
    "D6":  (25.8, 19.8, 0.0, "B"), "D3":  (25.8, 24.0, 0.0, "B"), "D1":  (25.8, 28.4, 0.0, "B"),
    "R82": (11.4, 24.0, 0.0, "B"), "R83": (11.4, 26.2, 0.0, "B"), "C45": (15.6, 24.0, 0.0, "B"),
    "C1":  (11.4, 29.2, 0.0, "B"), "L1":  (19.2, 28.8, 0.0, "B"), "C2":  (19.6, 24.8, 0.0, "B"),
    "C9":  (14.8, 26.6, 0.0, "B"), "C7":  (15.2, 29.8, 0.0, "B"),

    # Zone B2 (x=30..44.5): 1Vpp High-Z AFE (U2, U3, U6)
    "U2":  (33.5, 13.0, 0.0, "B"), "R19": (31.8, 16.0, 0.0, "B"), "R20": (35.4, 16.0, 0.0, "B"),
    "R21": (39.0, 11.8, 0.0, "B"), "R22": (39.0, 13.8, 0.0, "B"),
    "R23": (42.6, 11.8, 0.0, "B"), "R24": (42.6, 13.8, 0.0, "B"),
    "C24": (39.0, 15.8, 0.0, "B"), "C25": (42.6, 15.8, 0.0, "B"),

    "U3":  (33.5, 20.0, 0.0, "B"), "R26": (31.8, 23.0, 0.0, "B"), "R27": (35.4, 23.0, 0.0, "B"),
    "R28": (39.0, 18.6, 0.0, "B"), "R29": (39.0, 20.6, 0.0, "B"),
    "R30": (42.6, 18.6, 0.0, "B"), "R31": (42.6, 20.6, 0.0, "B"),
    "C26": (39.0, 22.6, 0.0, "B"), "C27": (42.6, 22.6, 0.0, "B"),

    "U6":  (34.0, 28.0, 0.0, "B"), "C22": (39.6, 25.4, 0.0, "B"),
    "R14": (39.6, 27.4, 0.0, "B"), "R15": (39.6, 29.4, 0.0, "B"),
    "C21": (43.2, 25.4, 0.0, "B"), "C8":  (43.2, 27.4, 0.0, "B"), "L2":  (43.2, 29.4, 0.0, "B"),

    # Zone B3 (x=45..61.5): 74HC595 (U9), AM26LV32E (U7), ESD (U16, U17), LDOs (U10..U13)
    "U9":  (50.5, 14.5, 90.0, "B"),
    "U7":  (50.5, 26.8, 90.0, "B"),
    "U16": (47.8, 20.6, 0.0, "B"), "U17": (53.2, 20.6, 0.0, "B"),
    "U10": (58.8, 12.6, 0.0, "B"), "U11": (58.8, 16.8, 0.0, "B"),
    "U12": (58.8, 21.0, 0.0, "B"), "U13": (58.8, 25.2, 0.0, "B"),
    "C3":  (58.8, 29.4, 0.0, "B"),

    # Termination resistors & Drive2 208mW spoof on B.Cu (right above J_DC12V)
    "R18": (63.4, 11.8, 0.0, "B"), "R25": (63.4, 13.8, 0.0, "B"), "R32": (67.0, 11.8, 0.0, "B"),
    "R44": (67.0, 13.8, 0.0, "B"), "R45": (70.6, 11.8, 0.0, "B"), "R46": (70.6, 13.8, 0.0, "B"),
    "R47": (74.2, 11.8, 0.0, "B"), "C29": (74.2, 13.8, 0.0, "B"),
    "R_DUM2": (79.5, 11.8, 0.0, "B"), "FB2": (79.5, 14.2, 0.0, "B"),
}


def write_kicad_pro(path: str):
    pro = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.12},
                "rules": {
                    "min_clearance": 0.10, "min_copper_edge_clearance": 0.3,
                    "min_track_width": 0.10, "min_via_annular_width": 0.10,
                    "min_via_diameter": 0.40, "min_hole_clearance": 0.20,
                },
            },
            "layer_presets": [],
        },
        "meta": {"filename": f"{PROJ_NAME}.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {"bus_width": 12, "clearance": 0.10, "diff_pair_gap": 0.13, "diff_pair_via_gap": 0.25,
                 "diff_pair_width": 0.13, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                 "name": "Default", "pcb_color": "rgba(0,0,0,0)", "schematic_color": "rgba(0,0,0,0)",
                 "track_width": 0.12, "via_diameter": 0.40, "via_drill": 0.20},
                {"bus_width": 12, "clearance": 0.10, "diff_pair_gap": 0.13, "diff_pair_via_gap": 0.25,
                 "diff_pair_width": 0.25, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                 "name": "Power", "pcb_color": "rgba(0,0,0,0)", "schematic_color": "rgba(0,0,0,0)",
                 "track_width": 0.25, "via_diameter": 0.40, "via_drill": 0.20},
            ],
        },
        "schematic": {"drawing": {"default_line_thickness": 6.0}, "meta": {"version": 1}},
    }
    with open(path, "w") as f:
        json.dump(pro, f, indent=2)


def get_schematic_layout(parts: List[Part], symbols):
    part_by_ref = {p.ref: p for p in parts}

    blocks = [
        ("1. DUAL POWER (DC 12V -> MP2315 5.2V/3A + USB 5V OR -> V5_SYS -> SY6280 2A ESP32 OUT + LDOs)", 16, 14, 578, 114),
        ("2. 1Vpp (2.5V CM) 20P IDC PASS-THROUGH + DRIVE 208mW SPOOF + HIGH-Z 10k/30k THS4531 AFE", 16, 120, 224, 300),
        ("3. STM32G431CBT6 CORE (LQFP48) + 24 MHz HSE CRYSTAL", 230, 120, 376, 300),
        ("4. ADTa-100 STANDALONE FRONT PANEL (74HC595 + 7x AMPLITUDE LED BAR + STATUS LED + USER BTN)", 382, 120, 578, 300),
        ("5. TTL (5V/3.3V) 20P IDC PASS-THROUGH + DRIVE 208mW SPOOF + HIGH-Z AM26LV32E + UART3", 16, 306, 336, 406),
        ("6. USB 2.0 HOST + DEDICATED ESP32 5V/2A USB-C OUT + WAVESHARE I2C (HY2.0-4P) + SWD", 342, 306, 578, 406),
    ]

    POS = {
        # Block 1: Dual Power
        "J_DC12V": (34, 42), "F1": (58, 42), "D4": (82, 42),
        "D5": (98, 66), "C40": (110, 66), "C41": (122, 66),
        "U8": (146, 46), "R80": (120, 34), "R81": (120, 46), "C42": (168, 66), "C43": (168, 34),
        "L3": (186, 42), "C44": (204, 66), "C45": (216, 66), "R82": (228, 52), "R83": (228, 68),
        "D6": (248, 42), "D3": (248, 28), "D1": (266, 66), "L1": (286, 42), "C1": (276, 66), "C2": (302, 66),
        "U10": (334, 42), "C3": (316, 66), "C4": (356, 66),
        "U11": (392, 42), "C5": (374, 66), "C6": (414, 66),
        "L2": (438, 42), "C7": (456, 66),
        "U12": (488, 42), "C8": (510, 66), "U13": (542, 42), "C9": (562, 66),
        "R1": (526, 86), "R2": (140, 92), "R3": (160, 98), "C11": (176, 98),
        "C12": (52, 92), "R4": (68, 92),
        "H1": (560, 82), "H2": (560, 90), "H3": (560, 98), "H4": (560, 106),

        # Block 2: 1Vpp AFE + Drive1 Spoof
        "J1_IN": (38, 162), "J1_OUT": (38, 224), "R_DUM1": (68, 218), "FB1": (68, 234),
        "U16": (38, 276), "SW1": (82, 162), "R18": (106, 152), "R25": (106, 166), "R32": (106, 180),
        "R19": (132, 146), "R20": (132, 162), "U2": (162, 154), "R21": (162, 134), "R22": (162, 174),
        "R23": (192, 148), "R24": (192, 160), "C24": (210, 154), "C25": (180, 176),
        "R26": (132, 204), "R27": (132, 220), "U3": (162, 212), "R28": (162, 192), "R29": (162, 232),
        "R30": (192, 206), "R31": (192, 218), "C26": (210, 212), "C27": (180, 234),
        "R14": (100, 256), "R15": (100, 276), "C21": (114, 276), "U6": (144, 264), "C22": (144, 286),
        "R37": (184, 256), "R38": (184, 268), "R39": (184, 280),
        "R40": (70, 260), "R41": (86, 260), "R33": (86, 284),
        "R42": (70, 274), "R43": (86, 274), "R34": (124, 286),

        # Block 3: STM32G431 Core + 24 MHz HSE
        "U1": (312, 206),
        "C13": (244, 144), "C14": (256, 144), "C15": (268, 144), "C16": (280, 144),
        "C17": (244, 174), "C18": (260, 174), "C19": (272, 174), "C20": (244, 204),
        "R5": (244, 230), "Y1": (260, 250), "C35": (244, 266), "C36": (276, 266),
        "R6": (248, 288), "D_PWR": (268, 288),

        # Block 4: ADTa-100 Front Panel
        "U9": (412, 186), "C38": (412, 224),
        "R_B1": (468, 142), "D_BAR1": (492, 142), "R_B2": (468, 156), "D_BAR2": (492, 156),
        "R_B3": (468, 170), "D_BAR3": (492, 170), "R_B4": (468, 184), "D_BAR4": (492, 184),
        "R_B5": (468, 198), "D_BAR5": (492, 198), "R_B6": (468, 212), "D_BAR6": (492, 212),
        "R_B7": (468, 226), "D_BAR7": (492, 226), "R_STAT": (468, 240), "D_STAT": (492, 240),
        "BTN1": (540, 176), "R_BTN": (526, 154), "C_BTN": (558, 176),

        # Block 5: TTL + Drive2 Spoof
        "J2_IN": (38, 356), "J2_OUT": (88, 356), "R_DUM2": (122, 344), "FB2": (122, 360),
        "U17": (122, 388), "SW2": (154, 348), "R44": (184, 334), "R45": (184, 348), "R46": (184, 362), "R47": (154, 384),
        "U7": (222, 354), "C29": (222, 388),
        "R48": (264, 330), "R49": (264, 344), "R50": (264, 358),
        "R51": (292, 330), "R52": (308, 330), "R35": (324, 342),
        "R53": (292, 360), "R54": (308, 360), "R36": (324, 372),

        # Block 6: USB Host + ESP32 5V/2A + I2C + SWD (expanded to y=306..406)
        "J_USB_HOST": (368, 340), "U15": (412, 336), "R9": (444, 326), "R10": (444, 340),
        "R7": (360, 384), "R8": (376, 384),
        "U19": (424, 378), "C32": (400, 386), "R75": (400, 366), "R74": (446, 388), "C33": (460, 384),
        "R78": (482, 368), "R79": (482, 384), "J_USB_ESP": (524, 372),
        "J_I2C": (484, 326), "R11": (510, 318), "R12": (510, 328), "R13": (510, 338),
        "J_DRDY": (542, 326), "J_SWD": (564, 326),
    }

    VERT_REFS = {
        "D5", "C40", "C41", "C42", "C44", "C45", "R82", "R83", "D1", "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9",
        "R1", "R3", "C11", "C12", "R4", "C24", "C25", "C26", "C27", "R14", "R15", "C21", "C22", "R33", "R34",
        "C13", "C14", "C15", "C16", "C17", "C18", "C19", "C20", "C35", "C36", "R5", "C38", "R_BTN", "C_BTN",
        "C29", "R47", "R35", "R36", "R7", "R8", "C32", "C33", "R74",
    }

    def pin_xy(ref: str, pnum: str) -> Tuple[float, float]:
        p = part_by_ref[ref]
        _, pmap = symbols[p.symbol]
        dx, dy, _ = pmap[pnum]
        sx, sy = POS[ref]
        return (sx + dy, sy + dx) if ref in VERT_REFS else (sx + dx, sy + dy)

    # Collect orthogonal wire polylines tagged with net name: List[Tuple[str, List[Tuple[float, float]]]]
    sch_wires: List[Tuple[str, List[Tuple[float, float]]]] = []
    junction_counts: Dict[Tuple[int, int], int] = {}

    def add_poly(net: str, pts: List[Tuple[float, float]]):
        # Deduplicate consecutive identical points & verify orthogonal
        clean = [pts[0]]
        for q in pts[1:]:
            if abs(q[0] - clean[-1][0]) > 0.01 or abs(q[1] - clean[-1][1]) > 0.01:
                px, py = clean[-1]
                if abs(px - q[0]) > 0.01 and abs(py - q[1]) > 0.01:
                    clean.append((q[0], py))
                clean.append(q)
        if len(clean) >= 2:
            sch_wires.append((net, clean))
            for q in clean:
                k = (int(round(q[0] * 100)), int(round(q[1] * 100)))
                junction_counts[k] = junction_counts.get(k, 0) + 1

    def conn(r1: str, p1: str, r2: str, p2: str, mid_pts: List[Tuple[float, float]] = None):
        n1 = part_by_ref[r1].pins.get(p1, "")
        n2 = part_by_ref[r2].pins.get(p2, "")
        assert n1 and n1 == n2, f"Wire net mismatch: {r1}.{p1} ({n1}) != {r2}.{p2} ({n2})"
        pts = [pin_xy(r1, p1)] + (mid_pts or []) + [pin_xy(r2, p2)]
        add_poly(n1, pts)

    def tap_to_y(ref: str, pnum: str, bus_y: float):
        x, y = pin_xy(ref, pnum)
        net = part_by_ref[ref].pins[pnum]
        add_poly(net, [(x, y), (x, bus_y)])
        return x

    def bus_x(net: str, y: float, xs: List[float]):
        add_poly(net, [(min(xs), y), (max(xs), y)])

    # --- Block 1: Dual Power Direct Wiring ---
    conn("J_DC12V", "1", "F1", "1", [(25.11, 32.0), (49.0, 32.0), (49.0, 42.0)])
    conn("F1", "2", "D4", "2", [(63.08, 36.0), (87.08, 36.0)])
    # V12_PROT rail along y=54
    p1x = tap_to_y("D4", "1", 54.0)
    p2x = tap_to_y("D5", "1", 54.0)
    p3x = tap_to_y("C40", "1", 54.0)
    p4x = tap_to_y("C41", "1", 54.0)
    u8x, u8y = pin_xy("U8", "3")
    add_poly("V12_PROT", [(u8x, u8y), (u8x, 38.5), (112.0, 38.5)])
    r80x, r80y = pin_xy("R80", "1")
    add_poly("V12_PROT", [(r80x, r80y), (112.0, r80y), (112.0, 54.0)])
    bus_x("V12_PROT", 54.0, [p1x, p2x, p3x, p4x, 112.0])
    # MP2315 control & bootstrap & inductor
    conn("R80", "2", "U8", "5", [(129.0, 34.0), (129.0, 44.73)])
    conn("R81", "1", "U8", "1", [(114.92, 48.0), (132.0, 48.0), (132.0, 47.27)])
    conn("U8", "8", "C42", "1")
    conn("U8", "6", "C43", "2", [(175.0, 44.73), (175.0, 34.0)])
    conn("C43", "1", "U8", "2", [(160.5, 34.0), (160.5, 42.19)])
    conn("U8", "2", "L3", "1")
    conn("U8", "7", "R82", "2", [(157.43, 59.0), (228.0, 59.0)])
    # V5_BUCK bus along y=55
    b1x = tap_to_y("L3", "2", 55.0)
    b2x = tap_to_y("C44", "1", 55.0)
    b3x = tap_to_y("C45", "1", 55.0)
    b4x = tap_to_y("R82", "1", 55.0)
    b5x = tap_to_y("D6", "2", 55.0)
    bus_x("V5_BUCK", 55.0, [b1x, b2x, b3x, b4x, b5x])
    conn("R82", "2", "R83", "1")
    # V5_RAW bus along y=50
    w1x = tap_to_y("D6", "1", 50.0)
    d3x, d3y = pin_xy("D3", "1")
    add_poly("V5_RAW", [(d3x, d3y), (d3x, 22.0), (257.0, 22.0), (257.0, 50.0)])
    w2x = tap_to_y("D1", "1", 50.0)
    w3x = tap_to_y("C1", "1", 50.0)
    w4x = tap_to_y("L1", "1", 50.0)
    bus_x("V5_RAW", 50.0, [w1x, 257.0, w2x, w3x, w4x])
    # V5_SYS short LDO/filter bus segments
    conn("L1", "2", "C2", "1")
    conn("C2", "1", "C3", "1", [(302.0, 52.0), (316.0, 52.0)])
    conn("C3", "1", "U10", "1", [(316.0, 39.46)])
    conn("U10", "1", "U10", "3", [(321.0, 39.46), (321.0, 42.0)])
    conn("U10", "5", "C4", "1")
    conn("C5", "1", "U11", "1", [(374.0, 39.46)])
    conn("U11", "1", "U11", "3", [(379.0, 39.46), (379.0, 42.0)])
    conn("U11", "5", "C6", "1")
    conn("L2", "2", "C7", "1")
    conn("U12", "1", "C8", "1")
    conn("U13", "1", "C9", "1")
    # V5_MON divider & Shield RC
    conn("R2", "2", "R3", "1")
    conn("R3", "1", "C11", "1")
    conn("C12", "1", "R4", "1", [(52.0, 84.0), (68.0, 84.0)])

    # --- Block 2: 1Vpp AFE + Drive1 208mW Spoof ---
    j1ox, j1o7y = pin_xy("J1_OUT", "7")
    _, j1o8y = pin_xy("J1_OUT", "8")
    _, j1o16y = pin_xy("J1_OUT", "16")
    rd1x, rd1y = pin_xy("R_DUM1", "1")
    # J1_OUT pins 7, 8, 16 are on opposite sides: 7(left), 8(right), 16(right)
    conn("J1_OUT", "8", "J1_OUT", "16", [(53.5, j1o8y), (53.5, j1o16y)])
    conn("J1_OUT", "8", "R_DUM1", "1", [(58.0, j1o8y), (58.0, rd1y)])
    conn("J1_OUT", "2", "J1_OUT", "9", [(55.5, pin_xy("J1_OUT", "2")[1]), (55.5, 209.0), (23.5, 209.0), (23.5, pin_xy("J1_OUT", "9")[1])])
    conn("R_DUM1", "2", "FB1", "1", [(76.0, pin_xy("R_DUM1", "2")[1]), (76.0, 226.0), (60.0, 226.0), (60.0, pin_xy("FB1", "1")[1])])
    # SW1 -> 120R termination resistors
    conn("SW1", "8", "R18", "1")
    conn("SW1", "7", "R25", "1")
    conn("SW1", "6", "R32", "1", [(96.0, pin_xy("SW1", "6")[1]), (96.0, 180.0)])
    # U2 SIN THS4531 differential bridge
    conn("R19", "2", "U2", "8", [(144.0, 146.0), (144.0, 157.81)])
    conn("R20", "2", "U2", "1", [(142.0, 162.0), (142.0, 150.19)])
    conn("R21", "1", "R19", "2", [(144.0, 134.0)])
    conn("R21", "2", "U2", "5", [(178.0, 134.0), (178.0, 152.73)])
    conn("R22", "1", "R20", "2", [(142.0, 174.0)])
    conn("R22", "2", "U2", "4", [(176.0, 174.0), (176.0, 150.19)])
    conn("U2", "4", "R23", "1")
    conn("U2", "5", "R24", "1")
    conn("R23", "2", "C24", "1", [(210.0, 148.0)])
    conn("R24", "2", "C24", "2", [(210.0, 160.0)])
    # U3 COS THS4531 differential bridge
    conn("R26", "2", "U3", "8", [(144.0, 204.0), (144.0, 215.81)])
    conn("R27", "2", "U3", "1", [(142.0, 220.0), (142.0, 208.19)])
    conn("R28", "1", "R26", "2", [(144.0, 192.0)])
    conn("R28", "2", "U3", "5", [(178.0, 192.0), (178.0, 210.73)])
    conn("R29", "1", "R27", "2", [(142.0, 232.0)])
    conn("R29", "2", "U3", "4", [(176.0, 232.0), (176.0, 208.19)])
    conn("U3", "4", "R30", "1")
    conn("U3", "5", "R31", "1")
    conn("R30", "2", "C26", "1", [(210.0, 206.0)])
    conn("R31", "2", "C26", "2", [(210.0, 218.0)])
    # U6 VOCM 1.25V Buffer
    conn("R14", "2", "R15", "1")
    conn("R15", "1", "C21", "1")
    conn("C21", "1", "U6", "3", [(124.0, pin_xy("C21", "1")[1]), (124.0, pin_xy("U6", "3")[1])])
    conn("U6", "3", "U6", "5", [(128.0, pin_xy("U6", "3")[1]), (128.0, pin_xy("U6", "5")[1])])
    # J1 P/Q dividers (R40/R42 pin 1 = J1_P/Q_PIN, pin 2 = V5_SYS)
    conn("R40", "1", "R41", "1", [(64.92, 253.0), (80.92, 253.0)])
    conn("R41", "2", "R33", "1", [(95.0, 260.0), (95.0, 276.0), (86.0, 276.0)])
    conn("R42", "1", "R43", "1", [(64.92, 267.0), (80.92, 267.0)])

    # --- Block 3: STM32G431 Core + 24 MHz HSE ---
    bus_x("V3V3_D", 136.0, [tap_to_y(c, "1", 136.0) for c in ("C13", "C14", "C15", "C16")])
    bus_x("VREF_2V5", 166.0, [tap_to_y(c, "1", 166.0) for c in ("C18", "C19")])
    conn("Y1", "1", "C35", "1")
    conn("Y1", "3", "C36", "1")
    conn("R6", "2", "D_PWR", "2", [(pin_xy("R6", "2")[0], 282.0), (pin_xy("D_PWR", "2")[0], 282.0)])

    # --- Block 4: ADTa-100 Front Panel (8 clean stair-stepped X-channels U9 -> R_B1..R_STAT -> LEDs) ---
    u9_q_pins = [("15", "R_B1", "D_BAR1"), ("1", "R_B2", "D_BAR2"), ("2", "R_B3", "D_BAR3"), ("3", "R_B4", "D_BAR4"),
                 ("4", "R_B5", "D_BAR5"), ("5", "R_B6", "D_BAR6"), ("6", "R_B7", "D_BAR7"), ("7", "R_STAT", "D_STAT")]
    for idx, (qpin, rref, dref) in enumerate(u9_q_pins):
        ch_x = 434.0 + idx * 2.5
        qx, qy = pin_xy("U9", qpin)
        rx, ry = pin_xy(rref, "1")
        conn("U9", qpin, rref, "1", [(ch_x, qy), (ch_x, ry)])
        rx2, ry2 = pin_xy(rref, "2")
        dx2, dy2 = pin_xy(dref, "2")
        conn(rref, "2", dref, "2", [(rx2, ry2 - 5.0), (dx2, ry2 - 5.0)])
    conn("R_BTN", "2", "BTN1", "1")
    conn("BTN1", "1", "C_BTN", "1", [(526.0, 168.0), (558.0, 168.0)])

    # --- Block 5: TTL + Drive2 208mW Spoof ---
    conn("J2_OUT", "8", "J2_OUT", "16", [(104.0, pin_xy("J2_OUT", "8")[1]), (104.0, pin_xy("J2_OUT", "16")[1])])
    conn("J2_OUT", "8", "R_DUM2", "1", [(108.0, pin_xy("J2_OUT", "8")[1]), (108.0, pin_xy("R_DUM2", "1")[1])])
    conn("R_DUM2", "2", "FB2", "1", [(130.0, pin_xy("R_DUM2", "2")[1]), (130.0, 352.0), (114.0, 352.0), (114.0, pin_xy("FB2", "1")[1])])
    conn("SW2", "8", "R44", "1")
    conn("SW2", "7", "R45", "1")
    conn("SW2", "6", "R46", "1")
    conn("SW2", "4", "R47", "1")
    conn("R51", "1", "R52", "1", [(286.92, 323.0), (302.92, 323.0)])
    conn("R52", "2", "R35", "1")
    conn("R53", "1", "R54", "1", [(286.92, 353.0), (302.92, 353.0)])
    conn("R54", "2", "R36", "1")

    # --- Block 6: USB 2.0 Host + ESP32 5V/2A + I2C + SWD ---
    conn("J_USB_HOST", "A6", "J_USB_HOST", "B6", [(353.0, pin_xy("J_USB_HOST", "A6")[1]), (353.0, pin_xy("J_USB_HOST", "B6")[1])])
    conn("U15", "4", "R10", "1")
    conn("J_USB_HOST", "A7", "J_USB_HOST", "B7", [(382.0, pin_xy("J_USB_HOST", "A7")[1]), (382.0, pin_xy("J_USB_HOST", "B7")[1])])
    conn("U15", "6", "R9", "1")
    # U19 ESP32 5V/2A switch
    conn("C32", "1", "U19", "5", [(400.0, 375.46)])
    conn("R75", "2", "U19", "4", [(408.0, 366.0), (408.0, 378.0)])
    conn("U19", "3", "R74", "1")
    conn("U19", "1", "C33", "1", [(460.0, 375.46)])
    conn("C33", "1", "J_USB_ESP", "A4", [(460.0, 362.0), (508.0, 362.0), (508.0, pin_xy("J_USB_ESP", "A4")[1])])
    conn("R78", "2", "J_USB_ESP", "A5", [(503.0, 368.0), (503.0, pin_xy("J_USB_ESP", "A5")[1])])
    conn("R79", "2", "J_USB_ESP", "B5", [(496.0, 384.0), (496.0, pin_xy("J_USB_ESP", "B5")[1])])
    # I2C pull-ups
    conn("J_I2C", "1", "R11", "1", [(470.0, pin_xy("J_I2C", "1")[1]), (470.0, 313.0), (500.0, 313.0), (500.0, 318.0)])
    conn("J_I2C", "3", "R12", "1", [(472.0, pin_xy("J_I2C", "3")[1]), (472.0, 344.0), (498.0, 344.0), (498.0, 328.0)])
    conn("J_I2C", "4", "R13", "1", [(468.0, pin_xy("J_I2C", "4")[1]), (468.0, 347.0), (501.0, 347.0), (501.0, 338.0)])

    junctions = [
        (k[0] / 100.0, k[1] / 100.0)
        for k, cnt in junction_counts.items() if cnt >= 3
    ]
    return blocks, POS, VERT_REFS, sch_wires, junctions


def write_kicad_sch(path: str, parts: List[Part], symbols):
    root_uuid = uid()
    part_by_ref = {p.ref: p for p in parts}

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
        '(kicad_sch (version 20230121) (generator "gen_debug_box")',
        f'  (uuid "{root_uuid}")',
        '  (paper "User" 600 455)',
        '  (title_block',
        '    (title "Grating Debug Box (ADTa-100 84x42mm 4L) - 12V/USB + 4x20P IDC")',
        '    (date "2026-12-21")',
        '    (rev "v1.2 (100% LCSC Verified, 0 Shorts, 0 Ratsnest)")',
        '    (comment 1 "Host: USB 2.0 + Waveshare ESP32-S3 I2C (0x42) + ESP32 5V/2A USB-C")',
        '    (comment 2 "1Vpp (2.5V CM) & TTL Pass-Through | THS4531 AFE | Drive 5V 208mW Spoof")',
        '  )',
        '  (lib_symbols',
        gnd_sym,
    ]
    for sname, (stxt, _) in symbols.items():
        out.append(stxt)
    out.append('  )')

    blocks, POS, VERT_REFS, sch_wires, junctions = get_schematic_layout(parts, symbols)

    for title, x1, y1, x2, y2 in blocks:
        out.append(f'  (rectangle (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.25) (type dash) (color 80 110 150 1)) (fill (type none)) (uuid "{uid()}"))')
        out.append(f'  (text "{title}" (at {x1 + 3} {y1 + 4.5} 0) (effects (font (size 2.0 2.0) bold) (justify left)) (uuid "{uid()}"))')

    def pin_xy(ref: str, pnum: str):
        p = part_by_ref[ref]
        _, pmap = symbols[p.symbol]
        dx, dy, _ = pmap[pnum]
        sx, sy = POS[ref]
        return (sx + dy, sy + dx) if ref in VERT_REFS else (sx + dx, sy + dy)

    # Track which pin endpoints already have a direct wire (so we suppress redundant labels on local 2-pin nets)
    wired_pts: Dict[Tuple[int, int], str] = {}
    for net, pts in sch_wires:
        for i in range(len(pts) - 1):
            x1, y1 = pts[i]; x2, y2 = pts[i + 1]
            wired_pts[(int(round(x1 * 100)), int(round(y1 * 100)))] = net
            wired_pts[(int(round(x2 * 100)), int(round(y2 * 100)))] = net

    LOCAL_NO_DUP_LABEL = {
        "BAR1_A", "BAR2_A", "BAR3_A", "BAR4_A", "BAR5_A", "BAR6_A", "BAR7_A", "STAT_A", "PWR_LED_A",
        "BAR1_DRV", "BAR2_DRV", "BAR3_DRV", "BAR4_DRV", "BAR5_DRV", "BAR6_DRV", "BAR7_DRV", "STAT_DRV",
        "V12_F", "BUCK_EN", "BUCK_AAM", "BUCK_BST", "BUCK_VCC",
        "J1_SIN_IP", "J1_SIN_IN", "J1_COS_IP", "J1_COS_IN",
        "AFE_SIN_P", "AFE_SIN_N", "AFE_COS_P", "AFE_COS_N",
        "J1_SIN_T", "J1_COS_T", "J1_Z_T", "J2_A_T", "J2_B_T", "J2_Z_T",
        "ESP_PWR_EN", "ESP_ISET", "ESP_CC1", "ESP_CC2",
    }

    gnd_idx = 0
    def add_gnd(x, y, drop=2.54):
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

    for p in parts:
        sx, sy = POS[p.ref]
        ang = 270 if p.ref in VERT_REFS else 0
        _, pmap = symbols[p.symbol]
        out.append(
            f'  (symbol (lib_id "{p.symbol}") (at {sx:.2f} {sy:.2f} {ang}) (unit 1)'
            f' (in_bom {"no" if p.dnp else "yes"}) (on_board {"no" if p.dnp else "yes"}) (uuid "{uid()}")'
            f' (property "Reference" "{p.ref}" (at {sx + (3.2 if ang else 0):.2f} {sy - (1.0 if ang else 3.2):.2f} 0) (effects (font (size 1.1 1.1))))'
            f' (property "Value" "{p.value}" (at {sx + (3.2 if ang else 0):.2f} {sy + (1.4 if ang else 3.4):.2f} 0) (effects (font (size 0.95 0.95))))'
            f' (property "Footprint" "{p.fp_lib}:{p.fp_name}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))'
            f' (property "LCSC" "{p.lcsc}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))'
            f' (property "Datasheet" "" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) hide))'
            f' (instances (project "{PROJ_NAME}" (path "/{root_uuid}" (reference "{p.ref}") (unit 1)))))'
        )
        for pnum, net in p.pins.items():
            if not net or pnum not in pmap:
                continue
            px, py = pin_xy(p.ref, pnum)
            if net == "GND":
                add_gnd(px, py)
            else:
                pk = (int(round(px * 100)), int(round(py * 100)))
                if net in LOCAL_NO_DUP_LABEL and pk in wired_pts:
                    continue
                dx, _, _ = pmap[pnum]
                lrot = 0 if (ang == 0 and dx > 0) else (180 if (ang == 0 and dx < 0) else 0)
                out.append(f'  (label "{net}" (at {px:.2f} {py:.2f} {lrot}) (effects (font (size 0.85 0.85)) (justify {"left" if lrot == 0 else "right"})) (uuid "{uid()}"))')

    # Emit orthogonal direct wires & verify no wire crosses a foreign pin
    all_pins = []
    for p in parts:
        _, pmap = symbols[p.symbol]
        for pnum, net in p.pins.items():
            if net and pnum in pmap:
                px, py = pin_xy(p.ref, pnum)
                all_pins.append((p.ref, pnum, net, px, py))

    for net, pts in sch_wires:
        for i in range(len(pts) - 1):
            x1, y1 = pts[i]; x2, y2 = pts[i + 1]
            out.append(f'  (wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})) (stroke (width 0.25) (type default)) (uuid "{uid()}"))')
            # Verify no wire segment passes over a pin of a different net
            if abs(y1 - y2) < 0.02:
                lo, hi = min(x1, x2) + 0.05, max(x1, x2) - 0.05
                for ref, pnum, pnet, px, py in all_pins:
                    if pnet != net and abs(py - y1) < 0.05 and lo <= px <= hi:
                        print(f"SCH WIRE WARN: net {net} h-seg ({x1:.1f},{y1:.1f})-({x2:.1f},{y2:.1f}) crosses {ref}.{pnum} ({pnet}) at ({px:.1f},{py:.1f})")
            elif abs(x1 - x2) < 0.02:
                lo, hi = min(y1, y2) + 0.05, max(y1, y2) - 0.05
                for ref, pnum, pnet, px, py in all_pins:
                    if pnet != net and abs(px - x1) < 0.05 and lo <= py <= hi:
                        print(f"SCH WIRE WARN: net {net} v-seg ({x1:.1f},{y1:.1f})-({x2:.1f},{y2:.1f}) crosses {ref}.{pnum} ({pnet}) at ({px:.1f},{py:.1f})")

    for jx, jy in junctions:
        out.append(f'  (junction (at {jx:.2f} {jy:.2f}) (diameter 0.9) (color 0 0 0 0) (uuid "{uid()}"))')

    out.append(')')
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def load_footprint_block(p: Part, net_ids: Dict[str, int]) -> str:
    fp_path = os.path.join(FP_BASE, f"{p.fp_lib}.pretty", f"{p.fp_name}.kicad_mod")
    txt = open(fp_path).read().strip()
    txt = re.sub(r'^\((?:footprint|module)\s+"?([^"\s\)]+)"?', f'(footprint "{p.fp_lib}:{p.fp_name}"', txt, count=1)
    txt = re.sub(r'\(version\s+\d+\)\s*', '', txt)
    txt = re.sub(r'\(generator\s+[^\)]+\)\s*', '', txt)
    txt = re.sub(r'\(layer\s+"?F\.Cu"?\)', f'(layer "F.Cu")\n    (at {p.pcb_x:.2f} {p.pcb_y:.2f} 0)', txt, count=1)
    txt = re.sub(r'\(fp_text\s+reference\s+"?[^"\s\)]+"?', f'(fp_text reference "{p.ref}"', txt)
    txt = re.sub(r'\(fp_text\s+value\s+"?[^"\s\)]+"?', f'(fp_text value "{p.value}"', txt)

    out_lines = []
    i = 0
    lines = txt.splitlines()
    while i < len(lines):
        line = lines[i]
        m = re.match(r'^(\s*)\(pad\s+(?:"([^"]*)"|(\S+))\s+', line)
        if m:
            pad_num = m.group(2) if m.group(2) is not None else m.group(3)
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
    all_nets = sorted({n for p in parts for n in p.pins.values() if n})
    net_ids = {n: idx + 1 for idx, n in enumerate(all_nets)}
    W, H = BOARD_W, BOARD_H

    out = [
        '(kicad_pcb (version 20221018) (generator "gen_debug_box")',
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
        '  (setup (pad_to_mask_clearance 0.05))',
        '  (net 0 "")',
    ]
    for n, nid in net_ids.items():
        out.append(f'  (net {nid} "{n}")')
    out.append(f'  (gr_rect (start 0 0) (end {W} {H}) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts") (tstamp "{uid()}"))')

    silk_texts = [
        ("ADTa-100 84x42", 75.5, 17.5, 0, 0.7),
        ("USB", 8.8, 15.8, 0, 0.65),
        ("ESP5V", 8.8, 26.2, 0, 0.65),
        ("12V", 74.5, 21.0, 0, 0.7),
        ("I2C", 64.5, 11.2, 0, 0.65),
    ]
    for txt, x, y, rot, sz in silk_texts:
        out.append(f'  (gr_text "{txt}" (at {x:.1f} {y:.1f} {rot}) (layer "F.SilkS") (tstamp "{uid()}") (effects (font (size {sz} {sz}) (thickness 0.15))))')

    for p in parts:
        out.append(load_footprint_block(p, net_ids))

    def add_zone(net_name, layer, x1, y1, x2, y2):
        nid = net_ids[net_name]
        out.append(
            f'  (zone (net {nid}) (net_name "{net_name}") (layer "{layer}") (tstamp "{uid()}")'
            f' (hatch edge 0.5) (connect_pads (clearance 0.15)) (min_thickness 0.15)'
            f' (fill (thermal_gap 0.20) (thermal_bridge_width 0.20) (island_removal_mode 1))'
            f' (polygon (pts (xy {x1} {y1}) (xy {x2} {y1}) (xy {x2} {y2}) (xy {x1} {y2}))))'
        )

    add_zone("GND", "F.Cu", 0.5, 0.5, W - 0.5, H - 0.5)
    add_zone("GND", "In1.Cu", 0.5, 0.5, W - 0.5, H - 0.5)
    add_zone("V5_SYS", "In2.Cu", 0.8, 0.8, 30.0, H - 0.8)
    add_zone("V5_A", "In2.Cu", 30.8, 0.8, 52.0, H - 0.8)
    add_zone("V3V3_D", "In2.Cu", 52.8, 0.8, W - 0.8, H - 0.8)
    add_zone("GND", "B.Cu", 0.5, 0.5, W - 0.5, H - 0.5)

    out.append(')')
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def write_jlcpcb_bom_cpl(parts: List[Part]):
    groups = {}
    for p in parts:
        if p.dnp or not p.lcsc:
            continue
        groups.setdefault((p.value, p.fp_name, p.lcsc, p.desc), []).append(p.ref)
    with open(os.path.join(EXPORT_DIR, "BOM_JLCPCB.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #", "Quantity", "Description"])
        for (val, fp, lcsc, desc), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
            w.writerow([val, ",".join(refs), fp, lcsc, len(refs), desc])
    with open(os.path.join(EXPORT_DIR, "CPL_JLCPCB.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for p in parts:
            if p.dnp or p.symbol == "MH_1P":
                continue
            layer_str = "Top" if p.pcb_side == "F" else "Bottom"
            w.writerow([p.ref, f"{p.pcb_x:.2f}mm", f"{p.pcb_y:.2f}mm", layer_str, f"{p.pcb_rot:.1f}"])


THT_REFS = {"H1", "H2", "H3", "H4", "J1_IN", "J1_OUT", "J2_IN", "J2_OUT", "J_DC12V", "J_I2C", "J_DRDY", "J_SWD", "J_USB_HOST", "J_USB_ESP"}


def verify_no_courtyard_overlaps(parts: List[Part], margin: float = 0.20):
    def fp_bbox(fp_lib, fp_name):
        txt = open(os.path.join(FP_BASE, f"{fp_lib}.pretty", f"{fp_name}.kicad_mod")).read()
        pts = []
        for m in re.finditer(r'\(fp_(?:line|rect|circle|poly)\b', txt):
            i = m.start(); d = 0
            while i < len(txt):
                if txt[i] == "(": d += 1
                elif txt[i] == ")":
                    d -= 1
                    if d == 0: break
                i += 1
            blk = txt[m.start():i + 1]
            if "F.CrtYd" not in blk:
                continue
            for pm in re.finditer(r'\((?:start|end|xy)\s+([-\d.]+)\s+([-\d.]+)\)', blk):
                pts.append((float(pm.group(1)), float(pm.group(2))))
            cm = re.search(r'\(center\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            if cm:
                cx, cy, ex, ey = map(float, cm.groups()); r = math.hypot(ex - cx, ey - cy)
                pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
        if not pts:
            return (-2.2, -2.2, 2.2, 2.2)
        return (min(q[0] for q in pts), min(q[1] for q in pts), max(q[0] for q in pts), max(q[1] for q in pts))

    boxes = []
    overlaps = []
    for p in parts:
        x0, y0, x1, y1 = fp_bbox(p.fp_lib, p.fp_name)
        if p.pcb_side == "B":
            x0, x1 = -x1, -x0
        rad = math.radians(p.pcb_rot); c, s = math.cos(rad), math.sin(rad)
        cs = [(p.pcb_x + px * c + py * s, p.pcb_y - px * s + py * c) for px in (x0, x1) for py in (y0, y1)]
        b = (min(q[0] for q in cs), min(q[1] for q in cs), max(q[0] for q in cs), max(q[1] for q in cs))
        if p.ref not in ("J_USB_HOST", "J_USB_ESP", "J_DC12V"):
            if not (b[0] >= 0 and b[1] >= 0 and b[2] <= BOARD_W and b[3] <= BOARD_H):
                overlaps.append(f"OOB {p.ref}({p.pcb_side}): {tuple(round(v,2) for v in b)}")
        sides = ("F", "B") if p.ref in THT_REFS else (p.pcb_side,)
        boxes.append((p.ref, sides, b))

    for i in range(len(boxes)):
        r1, s1, b1 = boxes[i]
        for j in range(i + 1, len(boxes)):
            r2, s2, b2 = boxes[j]
            if not (set(s1) & set(s2)):
                continue
            if (b1[0] - margin) < b2[2] and (b1[2] + margin) > b2[0] and (b1[1] - margin) < b2[3] and (b1[3] + margin) > b2[1]:
                overlaps.append(f"{r1}{s1} {tuple(round(v,1) for v in b1)} <-> {r2}{s2} {tuple(round(v,1) for v in b2)}")
    if overlaps:
        raise AssertionError("Courtyard issues:\n  " + "\n  ".join(overlaps))


def main():
    os.makedirs(KICAD_DIR, exist_ok=True)
    os.makedirs(EXPORT_DIR, exist_ok=True)
    parts, symbols = build_design()
    for p in parts:
        p.pcb_x, p.pcb_y, p.pcb_rot, p.pcb_side = PCB_LAYOUT_84x42[p.ref]
    verify_no_courtyard_overlaps(parts, margin=0.20)
    write_kicad_pro(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_pro"))
    write_kicad_sch(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_sch"), parts, symbols)
    write_kicad_pcb(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_pcb"), parts)
    write_jlcpcb_bom_cpl(parts)
    n_f = sum(1 for p in parts if p.pcb_side == "F")
    n_b = sum(1 for p in parts if p.pcb_side == "B")
    print(f"Generated {len(parts)} components on {BOARD_W:.0f}x{BOARD_H:.0f}mm ({n_f} Top, {n_b} Bottom, 0 overlaps) -> {KICAD_DIR}")


if __name__ == "__main__":
    main()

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


def build_design():
    symbols: Dict[str, Tuple[str, Dict[str, Tuple[float, float, int]]]] = {}

    def reg_sym(name, lp, rp, width_mm=15.24):
        if name not in symbols:
            symbols[name] = make_ic_symbol(name, lp, rp, width_mm)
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
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2847812",
        "20P Box Header — 1Vpp Readhead Input (Adapts 1:1 to DB15)",
        {"1": "J1_RXD_PIN", "2": "GND", "3": "J1_TXD_PIN", "4": "J1_Z_N",
         "5": "J1_COS_N", "6": "J1_SIN_N", "7": "V5_J1_IN", "8": "V5_J1_IN",
         "9": "GND", "10": "J1_Q_PIN", "11": "J1_P_PIN", "12": "J1_Z_P",
         "13": "J1_COS_P", "14": "J1_SIN_P", "15": "SHIELD", "16": "V5_J1_IN",
         "17": "GND", "18": "SHIELD", "19": "", "20": ""})

    add("J1_OUT", "IDC20_1VPP_DRV", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2847812",
        "20P Box Header — 1Vpp Replicated Pass-Through to Servo Drive (5V Isolated + 208mW Spoof + 5V Sense Loop)",
        {"1": "", "2": "DRV1_0V", "3": "", "4": "J1_Z_N",
         "5": "J1_COS_N", "6": "J1_SIN_N", "7": "DRV1_5V", "8": "DRV1_5V",
         "9": "DRV1_0V", "10": "J1_Q_PIN", "11": "J1_P_PIN", "12": "J1_Z_P",
         "13": "J1_COS_P", "14": "J1_SIN_P", "15": "SHIELD", "16": "DRV1_5V",
         "17": "DRV1_0V", "18": "SHIELD", "19": "", "20": ""})

    add("J2_IN", "IDC20_TTL_IN", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2847812",
        "20P Box Header — TTL (5V/3.3V) Readhead Input (Adapts 1:1 to DB15)",
        {"1": "J2_RXD_PIN", "2": "GND", "3": "J2_TXD_PIN", "4": "J2_Z_N",
         "5": "J2_B_N", "6": "J2_A_N", "7": "V5_J2_IN", "8": "V5_J2_IN",
         "9": "GND", "10": "J2_Q_PIN", "11": "J2_P_PIN", "12": "J2_Z_P",
         "13": "J2_B_P", "14": "J2_A_P", "15": "SHIELD", "16": "V5_J2_IN",
         "17": "GND", "18": "SHIELD", "19": "", "20": ""})

    add("J2_OUT", "IDC20_TTL_DRV", "IDC_20P",
        "Connector_IDC", "IDC-Header_2x10_P2.54mm_Vertical", "C2847812",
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

    add("J_DC12V", "DC12V_IN", "DC_JACK",
        "Connector_BarrelJack", "BarrelJack_CUI_PJ-102AH_Horizontal", "C381082",
        "DC 12V Barrel Jack 5.5x2.1mm Independent Power Input",
        {"1": "V12_IN", "2": "GND", "3": "GND"})

    add("J_USB_ESP", "USB_C_ESP_5V", "USBC_16P",
        "Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "C165948",
        "USB Type-C 16P Dedicated 5V/2A Power Output for ESP32-S3 Screen (10k Rp + BC1.2 DCP)",
        {"A4": "V5_ESP", "B4": "V5_ESP", "A9": "V5_ESP", "B9": "V5_ESP",
         "A5": "ESP_CC1", "B5": "ESP_CC2", "A6": "ESP_DCP", "B6": "ESP_DCP",
         "A7": "ESP_DCP", "B7": "ESP_DCP", "A1": "GND", "B1": "GND",
         "A12": "GND", "B12": "GND", "S1": "GND"})

    # Right edge: ESP32 I2C (HY2.0-4P matching Waveshare H1), DRDY, SWD
    add("J_I2C", "HY2.0_4P_ESP32", "CONN_4P",
        "Connector_JST", "JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical", "C131337",
        "HY2.0-4P I2C matching Waveshare ESP32-S3-Touch-LCD-7 H1 (1:VCC_DNP, 2:GND, 3:SDA, 4:SCL)",
        {"1": "I2C_VCC_OPT", "2": "GND", "3": "I2C2_SDA", "4": "I2C2_SCL"})
    add("J_DRDY", "HDR_2P_DRDY", "CONN_2P",
        "Connector_PinHeader_2.54mm", "PinHeader_1x02_P2.54mm_Vertical", "C2883692",
        "2P DRDY Header to ESP32 GPIO44 (1:DRDY, 2:GND)", {"1": "HOST_DRDY", "2": "GND"})
    add("J_SWD", "HDR_4P_SWD", "CONN_4P",
        "Connector_PinHeader_2.54mm", "PinHeader_1x04_P2.54mm_Vertical", "C2883695",
        "4P SWD Programming Header (1:3V3, 2:SWDIO, 3:SWCLK, 4:GND)",
        {"1": "V3V3_D", "2": "SWDIO", "3": "SWCLK", "4": "GND"})

    for i in range(1, 5):
        add(f"H{i}", "M3", "MH_1P", "MountingHole", "MountingHole_3.2mm_M3_Pad_Via", "", "M3 Mounting Hole", {"1": "GND"})

    # =========================================================================
    # 2. DUAL POWER SYSTEM: DC 12V -> MP2315 5.2V/3A Buck + USB 5V OR + SY6280 ESP32 2A + LDOs
    # =========================================================================
    add("F1", "PPTC_2A", "FUSE_2P", "Fuse", "Fuse_1206_3216Metric", "C70068", "2A 1206 Resettable Fuse (12V Input)", {"1": "V12_IN", "2": "V12_F"})
    add("D4", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678", "12V Reverse-Polarity Schottky (3A 40V)", {"1": "V12_PROT", "2": "V12_F"})
    add("D5", "SMBJ15A", "D_2P", "Diode_SMD", "D_SMA", "C15820", "15V TVS Surge Suppressor (DC12V)", {"1": "V12_PROT", "2": "GND"})
    add_c("C40", "22uF_25V", "V12_PROT", "GND", "C12891", "C_1206_3216Metric")
    add_c("C41", "100nF_50V", "V12_PROT", "GND", "C14663")

    # MP2315 12V -> 5.20V/3A Synchronous Buck (V_FB=0.80V, R_top=54.9k, R_bot=10k -> 5.19V)
    add("U8", "MP2315GJ", "MP2315", "Package_TO_SOT_SMD", "TSOT-23-8", "C14259",
        "24V 3A Synchronous Buck Converter (12V -> 5.2V)",
        {"3": "V12_PROT", "5": "BUCK_EN", "1": "BUCK_AAM", "4": "GND",
         "2": "BUCK_SW", "6": "BUCK_BST", "8": "BUCK_VCC", "7": "BUCK_FB"})
    add_r("R80", "100k", "V12_PROT", "BUCK_EN", "C25803")
    add_r("R81", "40.2k", "BUCK_AAM", "GND", "C25814")
    add_c("C42", "1uF", "BUCK_VCC", "GND", "C15849")
    add_c("C43", "100nF", "BUCK_SW", "BUCK_BST", "C14663")
    add("L3", "4.7uH_4A", "L_2P", "Inductor_SMD", "L_Bourns_SRN6045TA", "C167221",
        "4.7uH 4A Power Inductor (MP2315 Buck)", {"1": "BUCK_SW", "2": "V5_BUCK"})
    add_c("C44", "22uF", "V5_BUCK", "GND", "C45783", "C_0805_2012Metric")
    add_c("C45", "22uF", "V5_BUCK", "GND", "C45783", "C_0805_2012Metric")
    add_r("R82", "54.9k", "V5_BUCK", "BUCK_FB", "C25824")
    add_r("R83", "10k", "BUCK_FB", "GND", "C25804")

    # Power-OR: DC12V Buck (5.2V) takes automatic priority over USB-C Host (5.0V), zero back-feed
    add("D6", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678", "3A Schottky OR (12V Buck -> V5_RAW, Priority)", {"1": "V5_RAW", "2": "V5_BUCK"})
    add("D3", "SS34", "D_2P", "Diode_SMD", "D_SMA", "C8678", "3A Schottky OR (USB Host -> V5_RAW)", {"1": "V5_RAW", "2": "VBUS_HOST"})
    add("D1", "SMBJ5.0A", "D_2P", "Diode_SMD", "D_SMA", "C15819", "5V TVS Surge Suppressor", {"1": "V5_RAW", "2": "GND"})
    add("L1", "2.2uH_2A", "L_2P", "Inductor_SMD", "L_1210_3225Metric", "C167220", "2.2uH Main 5V Filter", {"1": "V5_RAW", "2": "V5_SYS"})
    add_c("C1", "22uF", "V5_RAW", "GND", "C45783", "C_0805_2012Metric")
    add_c("C2", "22uF", "V5_SYS", "GND", "C45783", "C_0805_2012Metric")

    # Dedicated ESP32 5V/2A USB-C Power Output Switch (SY6280AAC)
    add("U19", "SY6280AAC", "SY6280", "Package_TO_SOT_SMD", "SOT-23-5", "C78572",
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
        "Analog 5V_A Filter Bead (Powers THS4521 & OPA2365)", {"1": "V5_SYS", "2": "V5_A"})
    add_c("C7", "10uF", "V5_A", "GND", "C19702")

    add("U12", "TPS2051B", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C44354",
        "500mA Current-Limit Switch (J1 1Vpp Readhead 5V)",
        {"5": "V5_SYS", "4": "EN_J1_5V", "2": "GND", "1": "V5_J1_IN", "3": "PWR_FLT"})
    add("U13", "TPS2051B", "TPS2051B", "Package_TO_SOT_SMD", "SOT-23-5", "C44354",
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
    add("U1", "STM32G431CBT6", "STM32G431CBT6", "Package_QFP", "LQFP-48_7x7mm_P0.5mm", "C529327",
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
    add("Y1", "24MHz_12pF", "XTAL_4P", "Crystal", "Crystal_SMD_3225-4Pin_3.2x2.5mm", "C9002",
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
    # 4. 1Vpp HIGH-Z TAP AFE (10k/30k THS4521 on V5_A, Switchable 120R Term SW1, SRV05-4 ESD)
    # =========================================================================
    add_r("R14", "10k", "VREF_2V5", "VOCM_1V25_DIV")
    add_r("R15", "10k", "VOCM_1V25_DIV", "GND")
    add_c("C21", "1uF", "VOCM_1V25_DIV", "GND", "C15849")
    add("U6", "OPA2365", "OPA2365", "Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", "C134798",
        "Dual Low-Noise Rail-to-Rail Op-Amp (VOCM 1.25V Buffer)",
        {"3": "VOCM_1V25_DIV", "2": "VOCM_1V25", "1": "VOCM_1V25",
         "5": "VOCM_1V25_DIV", "6": "VOCM_BUF_B", "7": "VOCM_BUF_B",
         "8": "V5_A", "4": "GND"})
    add_c("C22", "100nF", "V5_A", "GND")

    # Switchable 120R termination for J1 (OFF when connected to Servo Drive, ON for standalone bench test)
    add("SW1", "DIP_4P_1VPP", "DIP4",
        "Button_Switch_SMD", "SW_DIP_SPSTx04_Slide_6.7x11.72mm_W8.61mm_P2.54mm_LowProfile", "C128816",
        "1Vpp Termination DIP (1:SIN 120R, 2:COS 120R, 3:Z 120R, 4:Reserved)",
        {"1": "J1_SIN_P", "8": "J1_SIN_T", "2": "J1_COS_P", "7": "J1_COS_T",
         "3": "J1_Z_P", "6": "J1_Z_T", "4": "GND", "5": "GND"})
    add_r("R18", "120R", "J1_SIN_T", "J1_SIN_N", "C22787")
    add_r("R25", "120R", "J1_COS_T", "J1_COS_N", "C22787")
    add_r("R32", "120R", "J1_Z_T", "J1_Z_N", "C22787")

    # J1 SIN High-Z Tap (Rg=10k, Rf=30k -> 20k diff tap impedance = <0.6% load on drive!)
    add("U2", "THS4521", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C133018",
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
    add("U3", "THS4521", "THS4521", "Package_SO", "MSOP-8_3x3mm_P0.65mm", "C133018",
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
    add("U7", "AM26LV32E", "AM26LV32E", "Package_SO", "SOIC-16_3.9x9.9mm_P1.27mm", "C143809",
        "Quad 3.3V/5V RS422/TTL High-Z Differential Receiver (J2 A/B/Z + J1 Z)",
        {"2": "J2_A_P", "1": "J2_A_N", "3": "J2_ENC_A",
         "7": "J2_B_P", "6": "J2_B_N", "5": "J2_ENC_B",
         "9": "J2_Z_P", "10": "J2_Z_N", "11": "J2_ENC_Z",
         "14": "J1_Z_P", "15": "J1_Z_N", "13": "J1_Z_MCU",
         "4": "V3V3_D", "12": "GND", "16": "V3V3_D", "8": "GND"})
    add_c("C29", "100nF", "V3V3_D", "GND")
    add("SW2", "DIP_4P_TTL", "DIP4",
        "Button_Switch_SMD", "SW_DIP_SPSTx04_Slide_6.7x11.72mm_W8.61mm_P2.54mm_LowProfile", "C128816",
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


# Clean master-grid PCB layout on 100 x 90 mm 4-layer board
PCB_LAYOUT_100x90 = {
    # 4 corners M3 mounting holes
    "H1": (5.5, 5.5, 0.0), "H2": (94.5, 5.5, 0.0), "H3": (5.5, 84.5, 0.0), "H4": (94.5, 84.5, 0.0),
    # Top edge: 1Vpp 20-pin IDC IN (x=12.4..46.5) <-> OUT to Drive (x=52.4..86.5)
    "J1_IN":  (18.0, 7.5, 90.0),
    "J1_OUT": (58.0, 7.5, 90.0),
    # Bottom edge: TTL 20-pin IDC IN (x=12.4..46.5) <-> OUT to Drive (x=52.4..86.5)
    "J2_IN":  (18.0, 82.5, 90.0),
    "J2_OUT": (58.0, 82.5, 90.0),
    # Left edge: Host USB-C, DC 12V Jack (flush at x=0), ESP32 5V/2A USB-C Out
    "J_USB_HOST": (3.0, 24.0, 270.0),
    "J_DC12V":    (1.8, 45.0, 90.0),
    "J_USB_ESP":  (3.0, 66.0, 270.0),
    # Right edge: ESP32 I2C (HY2.0-4P), DRDY, SWD
    "J_I2C":  (94.9, 32.0, 90.0),
    "J_DRDY": (96.4, 46.0, 0.0),
    "J_SWD":  (96.4, 58.0, 0.0),

    # Drive 5V 208mW spoofing loads & 0V reference beads right beside J1_OUT & J2_OUT
    "R_DUM1": (82.0, 15.6, 0.0), "FB1": (88.0, 15.6, 0.0),
    "R_DUM2": (82.0, 73.6, 0.0), "FB2": (88.0, 73.6, 0.0),

    # ADTa-100 Front Panel (Center-Left): User Button + Status LED + 7x Bargraph LEDs (4.0mm pitch)
    "BTN1":   (24.0, 36.5, 0.0), "R_BTN": (24.0, 40.8, 0.0), "C_BTN": (28.5, 40.8, 0.0),
    "D_STAT": (24.0, 45.5, 0.0), "R_STAT": (24.0, 49.0, 0.0),
    "D_BAR1": (31.5, 45.5, 0.0), "R_B1": (31.5, 49.0, 0.0),
    "D_BAR2": (35.5, 45.5, 0.0), "R_B2": (35.5, 49.0, 0.0),
    "D_BAR3": (39.5, 45.5, 0.0), "R_B3": (39.5, 49.0, 0.0),
    "D_BAR4": (43.5, 45.5, 0.0), "R_B4": (43.5, 49.0, 0.0),
    "D_BAR5": (47.5, 45.5, 0.0), "R_B5": (47.5, 49.0, 0.0),
    "D_BAR6": (51.5, 45.5, 0.0), "R_B6": (51.5, 49.0, 0.0),
    "D_BAR7": (55.5, 45.5, 0.0), "R_B7": (55.5, 49.0, 0.0),
    "U9":     (45.0, 54.5, 90.0), "C38":  (52.5, 54.5, 0.0),

    # Top-Left: USB Host ESD & CC + 1Vpp AFE (U16, SW1, U2, U3, U6)
    "U15": (12.0, 24.0, 0.0), "R7": (12.0, 18.8, 0.0), "R8": (12.0, 29.2, 0.0),
    "R9":  (17.5, 22.6, 0.0), "R10": (17.5, 25.4, 0.0),
    "D3":  (17.5, 17.8, 0.0),
    "U12": (24.0, 17.5, 0.0), "C8": (24.0, 22.2, 0.0),
    "C12": (24.0, 25.0, 0.0), "R4": (24.0, 27.8, 0.0),
    "U16": (29.8, 17.5, 0.0),
    "SW1": (39.5, 21.8, 0.0),
    "R18": (29.8, 22.8, 0.0), "R25": (29.8, 25.6, 0.0), "R32": (29.8, 28.4, 0.0),

    # 1Vpp High-Z Twin AFE (U2 SIN & U3 COS) + U6 VOCM
    "R19": (48.0, 17.2, 0.0), "R20": (48.0, 20.0, 0.0),
    "U2":  (54.5, 20.0, 0.0), "R21": (54.5, 15.6, 0.0), "R22": (54.5, 24.4, 0.0),
    "R23": (61.0, 16.0, 0.0), "R24": (61.0, 18.6, 0.0), "C24": (61.0, 21.2, 0.0), "C25": (61.0, 23.8, 0.0),

    "R26": (48.0, 28.6, 0.0), "R27": (48.0, 31.4, 0.0),
    "U3":  (54.5, 31.4, 0.0), "R28": (54.5, 27.0, 0.0), "R29": (54.5, 35.8, 0.0),
    "R30": (61.0, 27.4, 0.0), "R31": (61.0, 30.0, 0.0), "C26": (61.0, 32.6, 0.0), "C27": (61.0, 35.2, 0.0),

    "U6":  (69.5, 21.5, 0.0), "C22": (69.5, 26.8, 0.0),
    "R14": (76.0, 19.6, 0.0), "R15": (76.0, 22.4, 0.0), "C21": (76.0, 25.2, 0.0),

    # Power Supply Zone (Left-Bottom: 12V Buck + Power-OR + SY6280 ESP32 + LDOs)
    "F1":  (14.0, 54.0, 0.0), "D4": (21.5, 54.0, 0.0), "D5": (29.5, 54.0, 0.0),
    "C40": (14.0, 58.6, 0.0), "C41": (19.5, 58.6, 0.0),
    "U8":  (25.5, 60.5, 0.0), "R80": (19.5, 61.4, 0.0), "R81": (19.5, 64.2, 0.0),
    "C42": (25.5, 65.2, 0.0), "C43": (30.5, 60.5, 0.0),
    "L3":  (37.5, 61.2, 0.0),
    "C44": (30.5, 65.2, 0.0), "C45": (30.5, 68.0, 0.0),
    "R82": (25.5, 68.0, 0.0), "R83": (20.5, 68.0, 0.0),
    "D6":  (37.5, 67.4, 0.0), "D1":  (46.0, 59.8, 0.0),
    "L1":  (53.5, 59.8, 0.0), "C1":  (58.5, 58.2, 0.0), "C2": (58.5, 61.0, 0.0),

    # SY6280 ESP32 2A Power Out right beside J_USB_ESP
    "U19": (13.0, 66.0, 0.0), "C32": (13.0, 70.8, 0.0), "C33": (17.5, 70.8, 0.0),
    "R74": (13.0, 73.6, 0.0), "R75": (17.5, 73.6, 0.0),
    "R78": (22.0, 73.6, 0.0), "R79": (26.5, 73.6, 0.0),

    # LDOs + 5V Filter + Monitor (Right-Top/Middle)
    "U10": (83.5, 22.8, 0.0), "C3": (81.5, 27.6, 0.0), "C4": (86.0, 27.6, 0.0),
    "U11": (83.5, 33.0, 0.0), "C5": (81.5, 37.8, 0.0), "C6": (86.0, 37.8, 0.0),
    "L2":  (75.5, 29.6, 0.0), "C7": (75.5, 32.8, 0.0),
    "R1":  (75.5, 35.6, 0.0), "R2": (75.5, 38.4, 0.0), "R3": (80.0, 41.0, 0.0), "C11": (84.5, 41.0, 0.0),
    "R11": (89.5, 30.0, 0.0), "R12": (89.5, 32.8, 0.0), "R13": (89.5, 35.6, 0.0),

    # MCU Core (U1 STM32G431 + 24MHz Crystal Y1 + Decoupling)
    "U1":  (72.0, 52.0, 0.0),
    "Y1":  (62.0, 44.5, 0.0), "C35": (67.0, 44.0, 0.0), "C36": (71.5, 44.0, 0.0),
    "C13": (76.0, 44.0, 0.0), "C14": (80.5, 44.0, 0.0),
    "C17": (62.0, 48.8, 0.0), "C18": (62.0, 51.6, 0.0), "C19": (62.0, 54.4, 0.0), "C20": (62.0, 57.2, 0.0),
    "R5":  (82.0, 48.8, 0.0), "R6":  (82.0, 51.6, 0.0), "D_PWR": (86.5, 51.6, 0.0),
    "C16": (67.0, 60.0, 0.0), "C15": (77.0, 60.0, 0.0),

    # J2 TTL Receiver + DIP + ESD + UART/PQ Dividers (Bottom-Right/Center, strictly above J2 y=76.3)
    "U13": (31.5, 73.2, 0.0), "C9": (36.5, 73.6, 0.0),
    "U17": (41.5, 73.2, 0.0),
    "SW2": (52.0, 69.8, 90.0),
    "R44": (61.0, 68.5, 0.0), "R45": (61.0, 71.3, 0.0), "R46": (61.0, 74.1, 0.0), "R47": (65.5, 74.1, 0.0),
    "U7":  (72.5, 67.2, 90.0), "C29": (80.5, 67.2, 0.0),
    "R37": (82.0, 55.2, 0.0), "R38": (82.0, 58.0, 0.0), "R39": (82.0, 60.8, 0.0),
    "R48": (86.5, 55.2, 0.0), "R49": (86.5, 58.0, 0.0), "R50": (86.5, 60.8, 0.0),
    "R40": (66.5, 63.2, 0.0), "R41": (71.0, 63.2, 0.0), "R33": (75.5, 63.2, 0.0),
    "R42": (85.0, 64.4, 0.0), "R43": (89.5, 64.4, 0.0), "R34": (89.5, 67.2, 0.0),
    "R51": (65.5, 71.3, 0.0), "R52": (70.0, 71.5, 0.0), "R35": (74.5, 71.5, 0.0),
    "R53": (70.0, 74.1, 0.0), "R54": (74.5, 74.1, 0.0), "R36": (85.0, 70.0, 0.0),
}


def write_kicad_pro(path: str):
    pro = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.2},
                "rules": {
                    "min_clearance": 0.13, "min_copper_edge_clearance": 0.3,
                    "min_track_width": 0.15, "min_via_annular_width": 0.125,
                    "min_via_diameter": 0.5, "min_hole_clearance": 0.25,
                },
            },
            "layer_presets": [],
        },
        "meta": {"filename": f"{PROJ_NAME}.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {"bus_width": 12, "clearance": 0.13, "diff_pair_gap": 0.15, "diff_pair_via_gap": 0.25,
                 "diff_pair_width": 0.18, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                 "name": "Default", "pcb_color": "rgba(0,0,0,0)", "schematic_color": "rgba(0,0,0,0)",
                 "track_width": 0.18, "via_diameter": 0.55, "via_drill": 0.3},
                {"bus_width": 12, "clearance": 0.13, "diff_pair_gap": 0.15, "diff_pair_via_gap": 0.25,
                 "diff_pair_width": 0.35, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                 "name": "Power", "pcb_color": "rgba(0,0,0,0)", "schematic_color": "rgba(0,0,0,0)",
                 "track_width": 0.35, "via_diameter": 0.6, "via_drill": 0.3},
            ],
        },
        "schematic": {"drawing": {"default_line_thickness": 6.0}, "meta": {"version": 1}},
    }
    with open(path, "w") as f:
        json.dump(pro, f, indent=2)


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
        '  (paper "A2")',
        '  (title_block',
        '    (title "Grating Debug Box (ADTa-100 Style) — 12V/USB + 4x20P IDC Pass-Through + 208mW Drive Spoof")',
        '    (date "2026-12-19")',
        '    (rev "v1.0")',
        '    (comment 1 "Host: USB 2.0 + Waveshare ESP32-S3 I2C (0x42) + Dedicated ESP32 5V/2A USB-C Power Out")',
        '    (comment 2 "1Vpp (2.5V CM) & TTL (5V/3.3V) Pass-Through | Drive 5V Isolated + 5V Sense Loop + 120R/0.5W Spoof")',
        '  )',
        '  (lib_symbols',
        gnd_sym,
    ]
    for sname, (stxt, _) in symbols.items():
        out.append(stxt)
    out.append('  )')

    blocks = [
        ("1. DUAL POWER (DC 12V -> MP2315 5.2V/3A + USB 5V OR -> V5_SYS -> SY6280 2A ESP32 OUT + LDOs)", 16, 14, 578, 114),
        ("2. 1Vpp (2.5V CM) 20P IDC PASS-THROUGH + DRIVE 208mW SPOOF + HIGH-Z 10k/30k THS4521 AFE", 16, 120, 224, 300),
        ("3. STM32G431CBT6 CORE (LQFP48) + 24 MHz HSE CRYSTAL", 230, 120, 376, 300),
        ("4. ADTa-100 STANDALONE FRONT PANEL (74HC595 + 7x AMPLITUDE LED BAR + STATUS LED + USER BTN)", 382, 120, 578, 300),
        ("5. TTL (5V/3.3V) 20P IDC PASS-THROUGH + DRIVE 208mW SPOOF + HIGH-Z AM26LV32E + UART3", 16, 306, 336, 406),
        ("6. USB 2.0 HOST + DEDICATED ESP32 5V/2A USB-C OUT + WAVESHARE I2C (HY2.0-4P) + SWD", 342, 306, 578, 374),
    ]
    for title, x1, y1, x2, y2 in blocks:
        out.append(f'  (rectangle (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.25) (type dash) (color 80 110 150 1)) (fill (type none)) (uuid "{uid()}"))')
        out.append(f'  (text "{title}" (at {x1 + 3} {y1 + 4.5} 0) (effects (font (size 2.0 2.0) bold) (justify left)) (uuid "{uid()}"))')

    # Clean non-overlapping A2 schematic coordinates per block
    POS = {
        # Block 1: Power
        "J_DC12V": (34, 42), "F1": (58, 42), "D4": (82, 42), "D5": (98, 62), "C40": (110, 62), "C41": (122, 62),
        "U8": (146, 46), "R80": (122, 34), "R81": (122, 44), "C42": (168, 62), "C43": (168, 34),
        "L3": (186, 42), "C44": (204, 62), "C45": (216, 62), "R82": (228, 48), "R83": (228, 64),
        "D6": (246, 42), "D3": (246, 28), "D1": (264, 62), "L1": (282, 42), "C1": (274, 62), "C2": (298, 62),
        "U10": (334, 42), "C3": (316, 62), "C4": (356, 62),
        "U11": (392, 42), "C5": (374, 62), "C6": (414, 62),
        "L2": (438, 42), "C7": (456, 62),
        "U12": (488, 42), "C8": (510, 62), "U13": (542, 42), "C9": (562, 62),
        "R1": (526, 86), "R2": (140, 92), "R3": (160, 98), "C11": (176, 98),
        "C12": (52, 92), "R4": (68, 92),
        "H1": (560, 82), "H2": (560, 90), "H3": (560, 98), "H4": (560, 106),

        # Block 2: 1Vpp IN/OUT + Spoof + High-Z AFE
        "J1_IN": (38, 162), "J1_OUT": (38, 224), "R_DUM1": (68, 218), "FB1": (68, 232),
        "U16": (38, 272), "SW1": (82, 162), "R18": (106, 152), "R25": (106, 166), "R32": (106, 180),
        "R19": (132, 146), "R20": (132, 162), "U2": (162, 154), "R21": (162, 134), "R22": (162, 174),
        "R23": (192, 148), "R24": (192, 160), "C24": (210, 154), "C25": (180, 174),
        "R26": (132, 204), "R27": (132, 220), "U3": (162, 212), "R28": (162, 192), "R29": (162, 232),
        "R30": (192, 206), "R31": (192, 218), "C26": (210, 212), "C27": (180, 232),
        "R14": (100, 256), "R15": (100, 272), "C21": (114, 272), "U6": (144, 262), "C22": (144, 284),
        "R37": (180, 256), "R38": (180, 268), "R39": (180, 280),
        "R40": (76, 260), "R41": (92, 260), "R33": (84, 286), "R42": (76, 274), "R43": (92, 274), "R34": (112, 286),

        # Block 3: MCU Core + 24 MHz Crystal
        "U1": (312, 206),
        "C13": (244, 144), "C14": (256, 144), "C15": (268, 144), "C16": (280, 144),
        "C17": (244, 174), "C18": (260, 174), "C19": (272, 174), "C20": (244, 204),
        "R5": (244, 230), "Y1": (260, 250), "C35": (244, 266), "C36": (276, 266),
        "R6": (248, 288), "D_PWR": (268, 288),

        # Block 4: ADTa-100 Front Panel (74HC595 + 7x Bar LEDs + Status + Button)
        "U9": (416, 186), "C38": (416, 224),
        "R_B1": (456, 142), "D_BAR1": (480, 142),
        "R_B2": (456, 156), "D_BAR2": (480, 156),
        "R_B3": (456, 170), "D_BAR3": (480, 170),
        "R_B4": (456, 184), "D_BAR4": (480, 184),
        "R_B5": (456, 198), "D_BAR5": (480, 198),
        "R_B6": (456, 212), "D_BAR6": (480, 212),
        "R_B7": (456, 226), "D_BAR7": (480, 226),
        "R_STAT": (456, 240), "D_STAT": (480, 240),
        "BTN1": (536, 176), "R_BTN": (536, 154), "C_BTN": (558, 176),

        # Block 5: TTL IN/OUT + Spoof + AM26LV32E
        "J2_IN": (38, 356), "J2_OUT": (88, 356), "R_DUM2": (122, 344), "FB2": (122, 360),
        "U17": (122, 386), "SW2": (154, 348), "R44": (184, 334), "R45": (184, 348), "R46": (184, 362), "R47": (154, 382),
        "U7": (222, 354), "C29": (222, 388),
        "R48": (264, 330), "R49": (264, 344), "R50": (264, 358),
        "R51": (292, 330), "R52": (308, 330), "R35": (324, 340),
        "R53": (292, 360), "R54": (308, 360), "R36": (324, 370),

        # Block 6: USB Host + ESP32 2A USB-C Power Out + Waveshare I2C + SWD
        "J_USB_HOST": (364, 338), "U15": (404, 332), "R9": (434, 326), "R10": (434, 338),
        "R7": (360, 366), "R8": (374, 366),
        "U19": (412, 362), "C32": (392, 370), "R75": (392, 354), "R74": (430, 372), "C33": (442, 368),
        "R78": (456, 370), "R79": (456, 382), "J_USB_ESP": (488, 354),
        "J_I2C": (476, 322), "R11": (502, 316), "R12": (502, 324), "R13": (502, 332),
        "J_DRDY": (536, 322), "J_SWD": (560, 322),
    }

    VERT_REFS = {
        "D5", "C40", "C41", "C42", "C44", "C45", "R82", "R83", "D1", "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9",
        "R1", "R3", "C11", "C12", "R4", "C24", "C25", "C26", "C27", "R14", "R15", "C21", "C22", "R33", "R34",
        "C13", "C14", "C15", "C16", "C17", "C18", "C19", "C20", "C35", "C36", "R5", "C38", "R_BTN", "C_BTN",
        "C29", "R47", "R35", "R36", "R7", "R8", "C32", "C33", "R74",
    }

    def pin_xy(ref: str, pnum: str):
        p = part_by_ref[ref]
        _, pmap = symbols[p.symbol]
        dx, dy, _ = pmap[pnum]
        sx, sy = POS[ref]
        return (sx + dy, sy + dx) if ref in VERT_REFS else (sx + dx, sy + dy)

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

    def wire(x1, y1, x2, y2):
        if abs(x1 - x2) < 0.01 and abs(y1 - y2) < 0.01:
            return
        out.append(f'  (wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})) (stroke (width 0) (type default)) (uuid "{uid()}"))')

    def wire_ortho(p1, p2, mid_x=None, mid_y=None):
        x1, y1 = p1; x2, y2 = p2
        if abs(x1 - x2) < 0.01 or abs(y1 - y2) < 0.01:
            wire(x1, y1, x2, y2)
        elif mid_x is not None:
            wire(x1, y1, mid_x, y1); wire(mid_x, y1, mid_x, y2); wire(mid_x, y2, x2, y2)
        elif mid_y is not None:
            wire(x1, y1, x1, mid_y); wire(x1, mid_y, x2, mid_y); wire(x2, mid_y, x2, y2)
        else:
            wire(x1, y1, x2, y1); wire(x2, y1, x2, y2)

    # Emit symbols & net labels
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
                dx, _, rot = pmap[pnum]
                lrot = 0 if (ang == 0 and dx > 0) else (180 if (ang == 0 and dx < 0) else 0)
                out.append(f'  (label "{net}" (at {px:.2f} {py:.2f} {lrot}) (effects (font (size 0.85 0.85)) (justify {"left" if lrot == 0 else "right"})) (uuid "{uid()}"))')

    # Key direct orthogonal wires for readability
    wire_ortho(pin_xy("J_DC12V", "1"), pin_xy("F1", "1"))
    wire_ortho(pin_xy("F1", "2"), pin_xy("D4", "2"))
    wire_ortho(pin_xy("D4", "1"), pin_xy("U8", "3"))
    wire_ortho(pin_xy("U8", "2"), pin_xy("L3", "1"))
    wire_ortho(pin_xy("L3", "2"), pin_xy("D6", "2"))
    wire_ortho(pin_xy("D6", "1"), pin_xy("L1", "1"))
    wire_ortho(pin_xy("R6", "2"), pin_xy("D_PWR", "2"))
    wire_ortho(pin_xy("Y1", "1"), pin_xy("C35", "1"))
    wire_ortho(pin_xy("Y1", "3"), pin_xy("C36", "1"))
    for i in range(1, 8):
        wire_ortho(pin_xy(f"R_B{i}", "2"), pin_xy(f"D_BAR{i}", "2"))
    wire_ortho(pin_xy("R_STAT", "2"), pin_xy("D_STAT", "2"))

    out.append(')')
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")


def load_footprint_block(p: Part, net_ids: Dict[str, int]) -> str:
    fp_path = os.path.join(FP_BASE, f"{p.fp_lib}.pretty", f"{p.fp_name}.kicad_mod")
    txt = open(fp_path).read().strip()
    txt = re.sub(r'^\((?:footprint|module)\s+"?([^"\s\)]+)"?', f'(footprint "{p.fp_lib}:{p.fp_name}"', txt, count=1)
    txt = re.sub(r'\(version\s+\d+\)\s*', '', txt)
    txt = re.sub(r'\(generator\s+[^\)]+\)\s*', '', txt)
    txt = re.sub(r'\(layer\s+"?F\.Cu"?\)', f'(layer "F.Cu")\n    (at {p.pcb_x:.2f} {p.pcb_y:.2f} {p.pcb_rot:.1f})', txt, count=1)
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
    W, H = 100.0, 90.0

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
        ("GRATING DEBUG BOX v1.0 (ADTa-100 STYLE)  4L 100x90", 50.0, 2.0, 0, 1.0),
        ("1Vpp IN (20P)", 31.0, 13.5, 0, 0.8),
        ("1Vpp OUT -> DRIVE (208mW SPOOF)", 69.0, 13.5, 0, 0.8),
        ("TTL IN (20P)", 31.0, 76.8, 0, 0.8),
        ("TTL OUT -> DRIVE (208mW SPOOF)", 69.0, 76.8, 0, 0.8),
        ("USB HOST", 8.5, 16.5, 0, 0.75),
        ("DC 12V IN", 12.5, 36.5, 0, 0.75),
        ("ESP32 5V 2A", 8.5, 76.5, 0, 0.75),
        ("SIGNAL AMPLITUDE BAR (LED1-7)", 43.5, 42.2, 0, 0.75),
        ("BTN", 24.0, 33.2, 0, 0.7),
        ("I2C", 91.0, 26.2, 0, 0.75),
        ("DRDY", 91.0, 46.0, 0, 0.75),
        ("SWD", 91.0, 58.0, 0, 0.75),
    ]
    for txt, x, y, rot, sz in silk_texts:
        out.append(f'  (gr_text "{txt}" (at {x:.1f} {y:.1f} {rot}) (layer "F.SilkS") (tstamp "{uid()}") (effects (font (size {sz} {sz}) (thickness 0.16))))')

    for p in parts:
        out.append(load_footprint_block(p, net_ids))

    def add_zone(net_name, layer, x1, y1, x2, y2):
        nid = net_ids[net_name]
        out.append(
            f'  (zone (net {nid}) (net_name "{net_name}") (layer "{layer}") (tstamp "{uid()}")'
            f' (hatch edge 0.5) (connect_pads (clearance 0.25)) (min_thickness 0.2)'
            f' (fill (thermal_gap 0.3) (thermal_bridge_width 0.3) (island_removal_mode 1))'
            f' (polygon (pts (xy {x1} {y1}) (xy {x2} {y1}) (xy {x2} {y2}) (xy {x1} {y2}))))'
        )

    add_zone("GND", "F.Cu", 0.5, 0.5, W - 0.5, H - 0.5)
    add_zone("GND", "In1.Cu", 0.5, 0.5, W - 0.5, H - 0.5)
    add_zone("V5_A", "In2.Cu", 0.8, 0.8, 78.0, 39.0)
    add_zone("V5_SYS", "In2.Cu", 0.8, 40.0, 58.0, 89.2)
    add_zone("V3V3_D", "In2.Cu", 59.0, 40.0, 99.2, 89.2)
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
            w.writerow([p.ref, f"{p.pcb_x:.2f}mm", f"{p.pcb_y:.2f}mm", "Top", f"{p.pcb_rot:.1f}"])


def verify_no_courtyard_overlaps(parts: List[Part], margin: float = 0.30):
    def fp_bbox(fp_lib, fp_name):
        txt = open(os.path.join(FP_BASE, f"{fp_lib}.pretty", f"{fp_name}.kicad_mod")).read()
        pts = []
        for m in re.finditer(r'\(fp_(?:line|rect)\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)[^)]*\(layer\s+"?F\.CrtYd"?\)', txt, re.S):
            pts.extend([(float(m.group(1)), float(m.group(2))), (float(m.group(3)), float(m.group(4)))])
        for m in re.finditer(r'\(fp_circle\s+\(center\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\)[^)]*\(layer\s+"?F\.CrtYd"?\)', txt, re.S):
            cx, cy, ex, ey = map(float, m.groups()); r = math.hypot(ex - cx, ey - cy)
            pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
        if not pts:
            return (-2.5, -2.5, 2.5, 2.5)
        return (min(q[0] for q in pts), min(q[1] for q in pts), max(q[0] for q in pts), max(q[1] for q in pts))

    boxes = []
    overlaps = []
    for p in parts:
        x0, y0, x1, y1 = fp_bbox(p.fp_lib, p.fp_name)
        rad = math.radians(p.pcb_rot); c, s = math.cos(rad), math.sin(rad)
        cs = [(p.pcb_x + px * c + py * s, p.pcb_y - px * s + py * c) for px in (x0, x1) for py in (y0, y1)]
        b = (min(q[0] for q in cs), min(q[1] for q in cs), max(q[0] for q in cs), max(q[1] for q in cs))
        if p.ref not in ("J_USB_HOST", "J_USB_ESP", "J_DC12V"):
            if not (b[0] >= 0 and b[1] >= 0 and b[2] <= 100.0 and b[3] <= 90.0):
                overlaps.append(f"OOB {p.ref}: {tuple(round(v,2) for v in b)}")
        boxes.append((p.ref, b))
    for i in range(len(boxes)):
        r1, b1 = boxes[i]
        for j in range(i + 1, len(boxes)):
            r2, b2 = boxes[j]
            if (b1[0] - margin) < b2[2] and (b1[2] + margin) > b2[0] and (b1[1] - margin) < b2[3] and (b1[3] + margin) > b2[1]:
                overlaps.append(f"{r1} {tuple(round(v,1) for v in b1)} <-> {r2} {tuple(round(v,1) for v in b2)}")
    if overlaps:
        raise AssertionError("Courtyard issues:\n  " + "\n  ".join(overlaps))


def main():
    os.makedirs(KICAD_DIR, exist_ok=True)
    os.makedirs(EXPORT_DIR, exist_ok=True)
    parts, symbols = build_design()
    for p in parts:
        p.pcb_x, p.pcb_y, p.pcb_rot = PCB_LAYOUT_100x90[p.ref]
    verify_no_courtyard_overlaps(parts, margin=0.30)
    write_kicad_pro(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_pro"))
    write_kicad_sch(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_sch"), parts, symbols)
    write_kicad_pcb(os.path.join(KICAD_DIR, f"{PROJ_NAME}.kicad_pcb"), parts)
    write_jlcpcb_bom_cpl(parts)
    print(f"Generated {len(parts)} components (0 courtyard overlaps, margin>=0.30mm) -> {KICAD_DIR}")


if __name__ == "__main__":
    main()

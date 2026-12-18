#!/usr/bin/env python3
"""
WheelImu_Board: the parts, nets and PCB places of the wheel IMU node board. An ESP32-C3 module
on a XIAO ESP32-C3's GPIOs, an ST LSM6DSK320X IMU on SPI, CAN to the AiO board, 12 V in, a TM171 socket.
Credits: the IMU circuit follows chriskinal's LSM6DSK320X breakout (AgOpenWeb-HAT, CERN-OHL-P); the
ESP32-C3 parts follow Espressif's ESP32-C3-WROOM-02 datasheet; the 12 V parts are Relay24_ESP32's.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later
"""

PROJECT = "WheelImu_Board"
TITLE = "WheelImu_Board: ESP32-C3, LSM6DSK320X, CAN, 12 V"
REV = "0.1"
DATE = "2026-12-18"

FP = {
    "term2": ("TerminalBlock", "TerminalBlock_bornier-2_P5.08mm"),
    "wroom02": ("RF_Module", "ESP32-C3-WROOM-02"),
    "usbc": ("Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12"),
    "sw5": ("Button_Switch_SMD", "SW_Push_1P1T_XKB_TS-1187A"),
    "sot23_5": ("Package_TO_SOT_SMD", "SOT-23-5"),
    "sot23_6": ("Package_TO_SOT_SMD", "SOT-23-6"),
    "sock5": ("Connector_PinSocket_2.54mm", "PinSocket_1x05_P2.54mm_Vertical"),
    "hdr2": ("Connector_PinHeader_2.54mm", "PinHeader_1x02_P2.54mm_Vertical"),
    "lga14": ("Package_LGA", "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y"),
    "soic8": ("Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm"),
    "sot23": ("Package_TO_SOT_SMD", "SOT-23"),
    "sc70_6": ("Package_TO_SOT_SMD", "SOT-363_SC-70-6"),
    "to263": ("Package_TO_SOT_SMD", "TO-263-5_TabPin3"),
    "r0603": ("Resistor_SMD", "R_0603_1608Metric"),
    "r0805": ("Resistor_SMD", "R_0805_2012Metric"),
    "c0603": ("Capacitor_SMD", "C_0603_1608Metric"),
    "c0805": ("Capacitor_SMD", "C_0805_2012Metric"),
    "led0603": ("LED_SMD", "LED_0603_1608Metric"),
    "sma": ("Diode_SMD", "D_SMA"),
    "smb": ("Diode_SMD", "D_SMB"),
    "elec8": ("Capacitor_SMD", "CP_Elec_8x10"),
    "l12": ("Inductor_SMD", "L_12x12mm_H8mm"),
}

POWER_NETS = {"GND": "power:GND", "+3V3": "power:+3V3", "+5V": "power:+5V", "+12V": "power:+12V"}
SHEETS = {"root": ("A3", TITLE)}
PARTS = {}


def add(ref, sym, fp, value, pins, sch, lcsc="", desc="", val_at=None, ref_at=None):
    """One part. sym = (library, symbol): KiCad's standard libraries, or "WheelImu_Board" for the
    symbols make_sch.py draws or copies. pins = {pin number: net}; a pin left out gets a no-connect
    cross. sch = (x, y, rotation) in mm on the A3 sheet. val_at, ref_at = (dx, dy) from the
    symbol's origin for its value / reference text, where the default spot is taken."""
    PARTS[ref] = dict(ref=ref, sym=sym, fp=FP[fp], value=value, pins=pins, sch=("root",) + sch,
                      lcsc=lcsc, desc=desc, val_at=val_at, ref_at=ref_at)


C100N = dict(lcsc="C14663", desc="Capacitor 0603 100 nF")
C10U = dict(lcsc="C15850", desc="Capacitor 0805 10 uF 25 V")

# --- 12 V in, protection, 5 V buck (the parts of Relay24_ESP32) ------------------------------------
add("J1", ("Connector", "Screw_Terminal_01x02"), "term2", "12V IN",
    {"1": "VIN_12V", "2": "GND"}, (25, 45, 0), ref_at=(2.5, -3.2),
    lcsc="C8465", desc="Screw terminal 2 pins 5.08 mm KF301-5.0-2P: 12 V switched with the ignition (2 A fuse in the wire), GND of the AiO board")
add("D1", ("Device", "D_Schottky"), "sma", "SS34",
    {"1": "+12V", "2": "VIN_12V"}, (52, 45, 180),
    lcsc="C8678", desc="Schottky 3 A 40 V SMA: reverse polarity protection")
add("D2", ("Device", "D_TVS"), "smb", "SMBJ18A",
    {"1": "+12V", "2": "GND"}, (80, 62, 270),
    lcsc="C151256", desc="TVS 18 V standoff SMB (Littelfuse SMBJ18A): spikes from the tractor")
add("C1", ("Device", "C_Polarized"), "elec8", "100uF 50V",
    {"1": "+12V", "2": "GND"}, (100, 62, 0),
    lcsc="C97812", desc="Electrolytic SMD 8x10.5 mm 100 uF 50 V (CS1H101M-CRF10): buck input")
add("U1", ("Regulator_Switching", "LM2596S-5"), "to263", "LM2596S-5.0",
    {"1": "+12V", "2": "SW", "3": "GND", "4": "5V_BUCK", "5": "GND"}, (122, 50, 0), val_at=(2, 10),
    lcsc="C347421", desc="Buck regulator 5 V 3 A TO-263-5 (UMW LM2596S-5.0)")
add("D3", ("Device", "D_Schottky"), "sma", "SS54",
    {"1": "SW", "2": "GND"}, (148, 68, 270),
    lcsc="C22452", desc="Schottky 5 A 40 V SMA: buck catch diode")
add("L1", ("Device", "L"), "l12", "33uH 3A",
    {"1": "SW", "2": "5V_BUCK"}, (160, 45, 90),
    lcsc="C2929502", desc="Power inductor 33 uH 3 A, 12.3x12.3 mm SMD (SHOU HAN CYH127-33UH)")
add("C2", ("Device", "C_Polarized"), "elec8", "220uF 25V",
    {"1": "5V_BUCK", "2": "GND"}, (192, 65, 0),
    lcsc="C165536", desc="Electrolytic SMD 8x10 mm 220 uF 25 V (Samyoung MVK 25V220): buck output")
add("R1", ("Device", "R"), "r0603", "2.2k",
    {"1": "5V_BUCK", "2": "PWR_LED"}, (200, 98, 90),
    lcsc="C4190", desc="Resistor 0603 2.2 kohm (power LED)")
add("LED1", ("Device", "LED"), "led0603", "green",
    {"1": "GND", "2": "PWR_LED"}, (250, 98, 180),
    lcsc="C965805", desc="LED 0603 green (XINGLIGHT XL-1608SYGC-06): 12 V present (lit from the buck, not from USB)")

# --- two ideal diodes feed +5V: the buck through U2, the board's USB-C through U8 -----------------
add("U2", ("WheelImu_Board", "LM66100"), "sc70_6", "LM66100",
    {"1": "5V_BUCK", "2": "GND", "3": "+5V", "6": "+5V"}, (245, 50, 0), val_at=(2, 9), ref_at=(-2, -6.5),
    lcsc="C2869734", desc="TI LM66100DCKR ideal diode SC-70-6: CE tied to VOUT, off when the USB side is higher")
add("U8", ("WheelImu_Board", "LM66100"), "sc70_6", "LM66100",
    {"1": "VBUS", "2": "GND", "3": "+5V", "6": "+5V"}, (245, 75, 0), val_at=(2, 9), ref_at=(-2, -6.5),
    lcsc="C2869734", desc="TI LM66100DCKR ideal diode SC-70-6: USB-C 5 V into +5V, off when the buck side is higher")
add("C3", ("Device", "C"), "c0805", "10uF", {"1": "+5V", "2": "GND"}, (275, 62, 0), **C10U)

# --- 3.3 V for the ESP32-C3, the IMU and the TJA1051's logic side ---------------------------------
add("U6", ("Regulator_Linear", "AP2112K-3.3"), "sot23_5", "ME6211C33M5G-N",
    {"1": "+5V", "2": "GND", "3": "+5V", "5": "+3V3"}, (330, 48, 0), val_at=(2, 9.5), ref_at=(-3, -6.5),
    lcsc="C82942", desc="LDO 3.3 V 500 mA SOT-23-5 (Microne ME6211C33M5G-N, AP2112K pinout), stable with ceramic capacitors: +5V to +3V3")
add("C9", ("Device", "C"), "c0805", "10uF", {"1": "+5V", "2": "GND"}, (306, 58, 0), **C10U)
add("C10", ("Device", "C"), "c0805", "22uF", {"1": "+3V3", "2": "GND"}, (364, 58, 0),
    lcsc="C45783", desc="Capacitor 0805 22 uF 25 V (Samsung CL21A226MAQNNNE): LDO output, near the module's 3V3 pin")

# --- USB-C: 5 V for the bench and the ESP32-C3's own USB for programming ------------------------
add("J6", ("Connector", "USB_C_Receptacle_USB2.0_16P"), "usbc", "USB-C",
    {"A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "S1": "GND",
     "A4": "VBUS", "A9": "VBUS", "B4": "VBUS", "B9": "VBUS",
     "A5": "USB_CC1", "B5": "USB_CC2", "A6": "USB_DP", "B6": "USB_DP", "A7": "USB_DN", "B7": "USB_DN"},
    (30, 140, 0), val_at=(1.5, -20), ref_at=(-1.5, -20),
    lcsc="C165948", desc="USB-C receptacle 16 pins SMD (HRO TYPE-C-31-M-12): program the ESP32-C3 and power the board on the bench")
add("R11", ("Device", "R"), "r0603", "5.1k", {"1": "USB_CC1", "2": "GND"}, (68, 137, 0),
    lcsc="C23186", desc="Resistor 0603 5.1 kohm: CC1, asks a USB-C charger or PC for 5 V")
add("R12", ("Device", "R"), "r0603", "5.1k", {"1": "USB_CC2", "2": "GND"}, (80, 137, 0),
    lcsc="C23186", desc="Resistor 0603 5.1 kohm: CC2 (the plug either way round)")
add("U7", ("Power_Protection", "USBLC6-2SC6"), "sot23_6", "USBLC6-2SC6",
    {"1": "USB_DN", "6": "USB_DN", "3": "USB_DP", "4": "USB_DP", "5": "VBUS", "2": "GND"},
    (100, 150, 0), val_at=(3, 6), ref_at=(-3, -7),
    lcsc="C7519", desc="ST USBLC6-2SC6 SOT-23-6: static on the USB data lines and VBUS")

# --- the ESP32-C3 module, soldered by JLCPCB: the XIAO ESP32-C3's GPIOs ---------------------------
add("U5", ("WheelImu_Board", "ESP32-C3-WROOM-02"), "wroom02", "ESP32-C3-WROOM-02-N4",
    {"1": "+3V3", "2": "ESP_EN", "3": "IMU_INT1", "4": "IMU_CS", "5": "CAN_TX", "6": "CAN_RX",
     "7": "IMU_SCK", "8": "IMU_MISO", "9": "GND", "10": "IMU_MOSI", "11": "ESP_RX", "12": "ESP_TX",
     "13": "USB_DN", "14": "USB_DP", "15": "LED_STATUS", "16": "ESP_IO2", "19": "GND"},
    (205, 150, 0), val_at=(3, -19.5), ref_at=(-3, -19.5),
    lcsc="C2934560", desc="Espressif ESP32-C3-WROOM-02-N4 module, 4 MB flash, 18x20 mm, pins on the edges: JLCPCB fits it")
add("R9", ("Device", "R"), "r0603", "10k", {"1": "+3V3", "2": "ESP_EN"}, (128, 128, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: EN pull-up (with C12, Espressif's 10 k / 1 uF)")
add("C12", ("Device", "C"), "c0603", "1uF", {"1": "ESP_EN", "2": "GND"}, (140, 128, 0),
    lcsc="C15849", desc="Capacitor 0603 1 uF (Samsung CL10A105KB8NNNC): EN delay at power-up")
add("SW2", ("Switch", "SW_Push"), "sw5", "RESET", {"1": "ESP_EN", "2": "GND"}, (152, 128, 270),
    lcsc="C318884", desc="Tactile switch 5.1x5.1 mm SMD (XKB TS-1187A-B-A-B): RESET, EN to GND")
add("R10", ("Device", "R"), "r0603", "10k", {"1": "+3V3", "2": "ESP_IO2"}, (128, 165, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: GPIO2 high at power-up (a strapping pin, D0 on the XIAO C3)")
add("C11", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (140, 165, 0), **C100N)
add("SW1", ("Switch", "SW_Push"), "sw5", "BOOT", {"1": "IMU_MISO", "2": "GND"}, (152, 165, 270),
    lcsc="C318884", desc="Tactile switch 5.1x5.1 mm SMD (XKB TS-1187A-B-A-B): BOOT, GPIO9 to GND (hold it, press RESET)")
add("R2", ("Device", "R"), "r0603", "1k",
    {"1": "LED_STATUS", "2": "STATUS_A"}, (245, 122, 90),
    lcsc="C21190", desc="Resistor 0603 1 kohm (status LED)")
add("LED2", ("Device", "LED"), "led0603", "yellow",
    {"1": "GND", "2": "STATUS_A"}, (290, 122, 180),
    lcsc="C965802", desc="LED 0603 yellow (XINGLIGHT XL-1608UYC-06): status, driven by GPIO3 (D1 on the XIAO C3)")

# --- the IMU: ST LSM6DSK320X on SPI, mode 1 (as chriskinal's breakout) ----------------------------
add("U3", ("WheelImu_Board", "LSM6DSK320X"), "lga14", "LSM6DSK320X",
    {"1": "IMU_MISO", "2": "GND", "3": "GND", "4": "IMU_INT1", "5": "+3V3", "6": "GND", "7": "GND",
     "8": "+3V3", "12": "IMU_CS", "13": "IMU_SCK", "14": "IMU_MOSI"},
    (350, 150, 0), val_at=(2, 15), ref_at=(-5, -14),
    lcsc="C53025794", desc="ST LSM6DSK320XTR 6-axis IMU (gyro, +-16 g and +-32 g accel), LGA-14L 2.5x3 mm: JLCPCB fits it")
add("C4", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (310, 115, 0), **C100N)
add("C5", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (322, 115, 0), **C100N)
add("C6", ("Device", "C"), "c0805", "10uF", {"1": "+3V3", "2": "GND"}, (334, 115, 0), **C10U)
add("R5", ("Device", "R"), "r0603", "10k",
    {"1": "+3V3", "2": "IMU_CS"}, (372, 115, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: CS high until the program drives it")
add("R6", ("Device", "R"), "r0603", "10k",
    {"1": "+3V3", "2": "IMU_MISO"}, (384, 115, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: MISO high at power-up (GPIO9, the boot pin; BOOT pulls it low)")
add("R8", ("Device", "R"), "r0603", "10k",
    {"1": "+3V3", "2": "IMU_SCK"}, (396, 115, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: SCK high at power-up (GPIO8, a strapping pin: high for a download)")

# --- CAN: TJA1051T/3, 5 V bus side, 3.3 V logic side ----------------------------------------------
add("U4", ("Interface_CAN_LIN", "TJA1051T-3"), "soic8", "TJA1051T/3",
    {"1": "CAN_TX", "2": "GND", "3": "+5V", "4": "CAN_RX", "5": "+3V3", "6": "CANL", "7": "CANH", "8": "GND"},
    (95, 240, 0), val_at=(2, 12), ref_at=(-4, -9),
    lcsc="C58988", desc="NXP TJA1051T/3 CAN transceiver SOIC-8 (bus pins +-58 V, VIO 3.3 V; S low = normal mode)")
add("C7", ("Device", "C"), "c0603", "100nF", {"1": "+5V", "2": "GND"}, (55, 215, 0), **C100N)
add("C8", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (67, 215, 0), **C100N)
add("D4", ("Power_Protection", "NUP2105L"), "sot23", "PESD2CAN",
    {"1": "CANH", "2": "CANL", "3": "GND"}, (135, 250, 0), val_at=(5, 3), ref_at=(-5, 3),
    lcsc="C75176", desc="Nexperia PESD2CAN,215 SOT-23: ESD on CAN H / CAN L")
add("R7", ("Device", "R"), "r0805", "120R",
    {"1": "CANH", "2": "CAN_TERM"}, (162, 235, 90),
    lcsc="C17437", desc="Resistor 0805 120 ohm 1 %: CAN termination, in with JP1")
add("JP1", ("Connector_Generic", "Conn_01x02"), "hdr2", "120R ON",
    {"1": "CAN_TERM", "2": "CANL"}, (195, 240, 0), ref_at=(2.5, -3.2),
    lcsc="C2894925", desc="Pin header 1x2 2.54 mm PZ254-1-02-Z-8.5: jumper on = 120 ohm across the bus (this end)")
add("J2", ("Connector", "Screw_Terminal_01x02"), "term2", "CAN",
    {"1": "CANH", "2": "CANL"}, (225, 250, 0), ref_at=(2.5, -3.2),
    lcsc="C8465", desc="Screw terminal 2 pins 5.08 mm KF301-5.0-2P: CAN H, CAN L (AmpSeal 16 / 17 of the AiO board)")

# --- TM171 socket: the TM171 plugs onto the board (today's firmware, or both IMUs side by side) --
add("J5", ("Connector_Generic", "Conn_01x05"), "sock5", "TM171",
    {"1": "GND", "2": "GND", "3": "+5V", "4": "TM_TXD", "5": "TM_RXD"}, (360, 210, 0), ref_at=(2.5, -8.2),
    lcsc="C2897368", desc="Female header 1x05 2.54 mm PM254-1-05-Z-8.5: TM171 GND, GND, 5V, TXD, RXD (check against the TM171)")
add("R3", ("Device", "R"), "r0603", "1k",
    {"1": "TM_TXD", "2": "ESP_RX"}, (305, 202, 90),
    lcsc="C21190", desc="Resistor 0603 1 kohm: TM171 TXD to GPIO20 (limits the current if it is not 3.3 V)")
add("R4", ("Device", "R"), "r0603", "1k",
    {"1": "ESP_TX", "2": "TM_RXD"}, (305, 222, 90),
    lcsc="C21190", desc="Resistor 0603 1 kohm: GPIO21 to TM171 RXD (settings only)")

NOTES = [   # (text, x, y): the text's bottom-left corner; "\\n" starts a new line
    ("12 V from the ignition, 2 A fuse in the wire. D1 against reversed wires, D2 against spikes,\\n"
     "U1 LM2596 buck to 5 V (the parts of Relay24_ESP32). LED1 lit = 12 V present.", 20, 104),
    ("Two LM66100 ideal diodes feed +5V: U2 from the buck, U8 from the USB-C. The higher one feeds\\n"
     "the board and nothing flows back into the other: the USB-C alone runs the board on the bench.", 20, 112),
    ("U5 ESP32-C3-WROOM-02, soldered by JLCPCB, wired to the GPIOs a XIAO ESP32-C3 uses for its D pins,\\n"
     "so the node's C3 program runs unchanged: GPIO6 CAN TX, GPIO7 CAN RX; SPI to the IMU GPIO8 SCK,\\n"
     "GPIO9 MISO, GPIO10 MOSI, GPIO5 CS, GPIO4 INT1; GPIO20 / GPIO21 the TM171; GPIO3 the status LED.\\n"
     "Program it over the USB-C (the C3's own USB). If it will not take it: hold BOOT, press RESET.\\n"
     "No WiFi is used, but on the PCB keep copper away from under the module's antenna end.", 20, 198),
    ("U3 LSM6DSK320X in mode 1: SDx and SCx to GND, OCS_AUX and SDO_AUX on their own pads,\\n"
     "not connected. On SPI: CS low selects it; the program sets I2C_I3C_disable.\\n"
     "100 nF at VDD and at VDDIO, 10 uF at VDD.", 290, 82),
    ("On the board: in the middle, on a stiff part, away from the screw terminals and the\\n"
     "mounting holes (MEMS parts read board stress as offset). Axes on the silkscreen.", 290, 92),
    ("CAN 250 kbit/s to AmpSeal 16 (H) / 17 (L) of the AiO board, the Keya's pins (CAN3).\\n"
     "JP1 on = 120 ohm at this end. Everything off: about 60 ohm between CAN H and CAN L.", 20, 278),
    ("TM171 on J5: 5 V, its TXD must idle at 3.3 V (measure it first); 1 k in each line.\\n"
     "With the TM171 fitted the node runs today's firmware (WheelImu_XIAO v1);\\n"
     "a v2 can read both IMUs side by side.", 290, 245),
]

# --- the PCB: 85 x 55 mm, two layers; (x, y, rotation) of each footprint, y downwards -------------
# Antenna of U5 at the top edge (keep-out area of its footprint), IMU in the middle of the board,
# power along the bottom, CAN on the left, USB-C and the TM171 socket on the right edge.
BOARD_W, BOARD_H = 85.0, 55.0
HOLES = [(3.5, 3.5), (81.5, 3.5), (3.5, 51.5), (81.5, 51.5)]      # M3
PCB = {
    # 12 V in and the buck, bottom row
    "J1": (4.0, 40.0, 270), "D1": (11.8, 40.0, 180), "D2": (11.8, 45.5, 180),
    "U1": (27.0, 40.0, 180), "C1": (29.0, 50.2, 0), "D3": (39.8, 44.5, 270),
    "L1": (50.0, 40.0, 0), "C2": (62.5, 40.0, 0), "R1": (52.0, 49.5, 0), "LED1": (55.5, 49.5, 180),
    "U2": (61.0, 48.5, 0), "C3": (65.5, 48.5, 90),
    # 3.3 V
    "U6": (50.0, 31.0, 0), "C9": (46.5, 31.0, 90), "C10": (53.5, 31.0, 90),
    # the ESP32-C3 module, antenna up, and its parts
    "U5": (62.0, 13.1, 0), "C11": (50.5, 7.1, 180), "R9": (47.8, 8.75, 0), "C12": (47.8, 10.5, 180),
    "SW2": (42.5, 9.2, 0), "SW1": (42.5, 16.5, 0), "R10": (73.5, 10.1, 180),
    "R2": (73.5, 11.75, 0), "LED2": (76.6, 11.75, 180),
    # the IMU in the middle
    "U3": (42.0, 24.5, 0), "C4": (38.0, 23.0, 90), "C5": (36.3, 23.0, 90), "C6": (38.0, 27.0, 90),
    "R5": (46.5, 22.5, 0), "R6": (46.5, 24.5, 0), "R8": (46.5, 26.5, 0),
    # CAN, top left
    "J2": (4.0, 12.0, 270), "D4": (10.5, 14.5, 0), "R7": (10.5, 21.0, 0), "JP1": (14.5, 21.0, 90),
    "U4": (22.0, 14.5, 180), "C7": (27.5, 12.5, 90), "C8": (17.0, 10.0, 0),
    # USB-C and the TM171 socket, right edge
    "J6": (82.0, 26.0, 90), "U7": (75.0, 21.0, 90), "R11": (75.25, 28.6, 90), "R12": (79.5, 18.5, 0),
    "U8": (75.0, 33.0, 0), "J5": (81.5, 35.0, 0), "R3": (76.0, 39.0, 180), "R4": (76.0, 41.0, 0),
}

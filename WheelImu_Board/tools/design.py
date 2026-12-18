#!/usr/bin/env python3
"""
WheelImu_Board: the parts, nets and PCB places of the wheel IMU node board. An ESP32-C3 chip
on a XIAO ESP32-C3's GPIOs, an ST LSM6DSK320X IMU on SPI, CAN to the AiO board, 12 V in, a TM171 terminal.
Credits: the IMU circuit follows chriskinal's LSM6DSK320X breakout (AgOpenWeb-HAT, CERN-OHL-P); the
ESP32-C3 parts follow Espressif's ESP32-C3 datasheet and hardware design guidelines (schematic checklist);
the buck follows Diodes' AP63205 datasheet.
History: ../README.md changelog and the git log.
Written 2026 by Claude (Anthropic) for renatorgr. SPDX-License-Identifier: GPL-3.0-or-later
"""

PROJECT = "WheelImu_Board"
TITLE = "WheelImu_Board: ESP32-C3, LSM6DSK320X, CAN, 12 V"
REV = "0.4"
DATE = "2026-12-18"

FP = {
    "term2": ("TerminalBlock_Phoenix", "TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal"),
    "term4": ("TerminalBlock_Phoenix", "TerminalBlock_Phoenix_MPT-0,5-4-2.54_1x04_P2.54mm_Horizontal"),
    "qfn32": ("Package_DFN_QFN", "QFN-32-1EP_5x5mm_P0.5mm_EP3.7x3.7mm"),
    "xtal3225": ("Crystal", "Crystal_SMD_3225-4Pin_3.2x2.5mm"),
    "usbc": ("Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12"),
    "sw3": ("Button_Switch_SMD", "SW_SPST_B3U-1000P"),
    "sot23_5": ("Package_TO_SOT_SMD", "SOT-23-5"),
    "sot23_6": ("Package_TO_SOT_SMD", "SOT-23-6"),
    "tsot23_6": ("Package_TO_SOT_SMD", "TSOT-23-6"),
    "hdr2": ("Connector_PinHeader_2.54mm", "PinHeader_1x02_P2.54mm_Vertical"),
    "lga14": ("Package_LGA", "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y"),
    "soic8": ("Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm"),
    "sot23": ("Package_TO_SOT_SMD", "SOT-23"),
    "sc70_6": ("Package_TO_SOT_SMD", "SOT-363_SC-70-6"),
    "r0603": ("Resistor_SMD", "R_0603_1608Metric"),
    "r0805": ("Resistor_SMD", "R_0805_2012Metric"),
    "c0603": ("Capacitor_SMD", "C_0603_1608Metric"),
    "c0805": ("Capacitor_SMD", "C_0805_2012Metric"),
    "c1206": ("Capacitor_SMD", "C_1206_3216Metric"),
    "led0603": ("LED_SMD", "LED_0603_1608Metric"),
    "sma": ("Diode_SMD", "D_SMA"),
    "sod123": ("Diode_SMD", "D_SOD-123"),
    "l4030": ("Inductor_SMD", "L_Sunlord_SWPA4030S"),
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
C22U = dict(lcsc="C45783", desc="Capacitor 0805 22 uF 25 V (Samsung CL21A226MAQNNNE)")

# --- 12 V in, protection, 5 V buck (Diodes' AP63205 datasheet, typical circuit) --------------------
add("J1", ("Connector", "Screw_Terminal_01x02"), "term2", "12V IN",
    {"1": "VIN_12V", "2": "GND"}, (25, 45, 0), ref_at=(2.5, -3.2),
    lcsc="C474920", desc="Screw terminal 2 pins 2.54 mm KF128-2.54-2P (wires up to 0.5 mm2): 12 V switched with the ignition (2 A fuse in the wire), GND of the AiO board")
add("D1", ("Device", "D_Schottky"), "sod123", "B5819W",
    {"1": "+12V", "2": "VIN_12V"}, (52, 45, 180),
    lcsc="C8598", desc="Schottky 1 A 40 V SOD-123 (JSCJ B5819W SL): reverse polarity protection")
add("D2", ("Device", "D_TVS"), "sma", "SMAJ18A",
    {"1": "+12V", "2": "GND"}, (75, 62, 270),
    lcsc="C148219", desc="TVS 18 V standoff 400 W SMA (Littelfuse SMAJ18A): spikes from the tractor")
add("C1", ("Device", "C"), "c1206", "10uF 50V",
    {"1": "+12V", "2": "GND"}, (88, 62, 0),
    lcsc="C13585", desc="Capacitor 1206 10 uF 50 V X5R (Samsung CL31A106KBHNNNE): buck input")
add("C15", ("Device", "C"), "c0603", "100nF",
    {"1": "+12V", "2": "GND"}, (106, 62, 0), **C100N)
add("U1", ("Regulator_Switching", "AP63205WU"), "tsot23_6", "AP63205WU",
    {"1": "5V_BUCK", "2": "+12V", "3": "+12V", "4": "GND", "5": "SW", "6": "BST"}, (135, 50, 0),
    val_at=(2, 10), ref_at=(-3, -7),
    lcsc="C2071056", desc="Diodes AP63205WU-7 buck 5 V 2 A TSOT-23-6 (input 3.8 to 32 V): FB to the 5 V out, EN to the 12 V")
add("C13", ("Device", "C"), "c0603", "100nF",
    {"1": "BST", "2": "SW"}, (155, 38, 90), **C100N)
add("L1", ("Device", "L"), "l4030", "4.7uH",
    {"1": "SW", "2": "5V_BUCK"}, (170, 45, 90),
    lcsc="C57269", desc="Power inductor 4.7 uH 2 A 4x4x3 mm (Sunlord SWPA4030S4R7MT)")
add("C2", ("Device", "C"), "c0805", "22uF",
    {"1": "5V_BUCK", "2": "GND"}, (190, 62, 0), **C22U)
add("C14", ("Device", "C"), "c0805", "22uF",
    {"1": "5V_BUCK", "2": "GND"}, (202, 62, 0), **C22U)
add("R1", ("Device", "R"), "r0603", "1k",
    {"1": "5V_BUCK", "2": "PWR_LED"}, (200, 98, 90),
    lcsc="C21190", desc="Resistor 0603 1 kohm (power LED; the same part as R2, R3, R4)")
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
add("C3", ("Device", "C"), "c0805", "22uF", {"1": "+5V", "2": "GND"}, (275, 62, 0), **C22U)

# --- 3.3 V for the ESP32-C3, the IMU and the TJA1051's logic side ---------------------------------
add("U6", ("Regulator_Linear", "AP2112K-3.3"), "sot23_5", "ME6211C33M5G-N",
    {"1": "+5V", "2": "GND", "3": "+5V", "5": "+3V3"}, (330, 48, 0), val_at=(2, 9.5), ref_at=(-3, -6.5),
    lcsc="C82942", desc="LDO 3.3 V 500 mA SOT-23-5 (Microne ME6211C33M5G-N, AP2112K pinout), stable with ceramic capacitors: +5V to +3V3")
add("C9", ("Device", "C"), "c0805", "22uF", {"1": "+5V", "2": "GND"}, (306, 58, 0), **C22U)
add("C10", ("Device", "C"), "c0805", "22uF", {"1": "+3V3", "2": "GND"}, (364, 58, 0),
    lcsc="C45783", desc="Capacitor 0805 22 uF 25 V (Samsung CL21A226MAQNNNE): 3.3 V at the ESP32-C3 (Espressif: 10 uF or more)")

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

# --- the ESP32-C3 chip, soldered by JLCPCB: the XIAO ESP32-C3's GPIOs (Espressif's schematic checklist)
# No WiFi: LNA_IN (pin 1) stays open, as Espressif allows when the radio is not started, and the
# radio's LC filter on VDD3P3 is left out. The flash is inside the chip: pins 19 to 24 stay open.
add("U5", ("WheelImu_Board", "ESP32-C3"), "qfn32", "ESP32-C3FH4",
    {"2": "+3V3", "3": "+3V3", "6": "ESP_IO2", "7": "ESP_EN", "8": "LED_STATUS", "9": "IMU_INT1",
     "10": "IMU_CS", "11": "+3V3", "12": "CAN_TX", "13": "CAN_RX", "14": "IMU_MISO", "15": "IMU_MOSI",
     "16": "IMU_SCK", "17": "+3V3", "18": "VDD_SPI", "25": "USB_DN", "26": "USB_DP", "27": "ESP_RX",
     "28": "ESP_TX", "29": "XTAL_N", "30": "XTAL_P", "31": "+3V3", "32": "+3V3", "33": "GND"},
    (205, 152, 0), val_at=(8.5, 33.0), ref_at=(7.0, 33.0),
    lcsc="C2858491", desc="Espressif ESP32-C3FH4, RISC-V, 4 MB flash inside, QFN-32 5x5 mm: JLCPCB fits it (also fits: ESP32-C3FN4 C5143572, ESP32-C3FH4AZ C20417906)")
add("Y1", ("Device", "Crystal_GND24"), "xtal3225", "40MHz",
    {"1": "XTAL_P", "2": "GND", "3": "XTAL_N", "4": "GND"}, (245, 196, 0),
    lcsc="C9010", desc="Crystal 40 MHz 15 pF +-10 ppm SMD 3225 (YXC X322540MPB4SI): the ESP32-C3's clock (only 40 MHz works)")
add("C20", ("Device", "C"), "c0603", "22pF", {"1": "XTAL_P", "2": "GND"}, (232, 214, 0),
    lcsc="C1653", desc="Capacitor 0603 22 pF C0G (Samsung CL10C220JB8NNNC): crystal load (15 pF crystal)")
add("C21", ("Device", "C"), "c0603", "22pF", {"1": "XTAL_N", "2": "GND"}, (258, 214, 0),
    lcsc="C1653", desc="Capacitor 0603 22 pF C0G (Samsung CL10C220JB8NNNC): crystal load (15 pF crystal)")
add("C16", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (161, 200, 0),
    lcsc="C14663", desc="Capacitor 0603 100 nF: VDDA (pins 31, 32)")
add("C17", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (173, 200, 0),
    lcsc="C14663", desc="Capacitor 0603 100 nF: VDD3P3_RTC (pin 11)")
add("C18", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (185, 200, 0),
    lcsc="C14663", desc="Capacitor 0603 100 nF: VDD3P3_CPU (pin 17)")
add("C19", ("Device", "C"), "c0603", "1uF", {"1": "VDD_SPI", "2": "GND"}, (197, 200, 0),
    lcsc="C15849", desc="Capacitor 0603 1 uF (Samsung CL10A105KB8NNNC): VDD_SPI (pin 18), the flash inside the chip")
add("R9", ("Device", "R"), "r0603", "10k", {"1": "+3V3", "2": "ESP_EN"}, (128, 128, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: EN pull-up (with C12, Espressif's 10 k / 1 uF)")
add("C12", ("Device", "C"), "c0603", "1uF", {"1": "ESP_EN", "2": "GND"}, (140, 128, 0),
    lcsc="C15849", desc="Capacitor 0603 1 uF (Samsung CL10A105KB8NNNC): EN delay at power-up")
add("R10", ("Device", "R"), "r0603", "10k", {"1": "+3V3", "2": "ESP_IO2"}, (128, 165, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: GPIO2 high at power-up (a strapping pin, D0 on the XIAO C3)")
add("C11", ("Device", "C"), "c0603", "100nF", {"1": "+3V3", "2": "GND"}, (140, 165, 0),
    lcsc="C14663", desc="Capacitor 0603 100 nF: VDD3P3 (pins 2, 3)")
add("SW1", ("Switch", "SW_Push"), "sw3", "BOOT", {"1": "IMU_MOSI", "2": "GND"}, (152, 165, 270),
    lcsc="C231329", desc="Tactile switch 3x2.5 mm SMD (Omron B3U-1000P): BOOT, GPIO9 to GND (hold it while the USB-C goes in; a pen tip presses it)")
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
add("C6", ("Device", "C"), "c0805", "22uF", {"1": "+3V3", "2": "GND"}, (334, 115, 0), **C22U)
add("R5", ("Device", "R"), "r0603", "10k",
    {"1": "+3V3", "2": "IMU_CS"}, (372, 115, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: CS high until the program drives it")
add("R6", ("Device", "R"), "r0603", "10k",
    {"1": "+3V3", "2": "IMU_MISO"}, (384, 115, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: MISO high at power-up (GPIO8, a strapping pin: high for a download)")
add("R8", ("Device", "R"), "r0603", "10k",
    {"1": "+3V3", "2": "IMU_MOSI"}, (396, 115, 0),
    lcsc="C25804", desc="Resistor 0603 10 kohm: MOSI high at power-up (GPIO9, the boot pin; BOOT pulls it low)")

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
    lcsc="C474920", desc="Screw terminal 2 pins 2.54 mm KF128-2.54-2P (wires up to 0.5 mm2): CAN H, CAN L (AmpSeal 16 / 17 of the AiO board)")

# --- TM171 terminal: a TM171 on a short cable, beside the board (today's firmware, or both IMUs side by side)
add("J5", ("Connector", "Screw_Terminal_01x04"), "term4", "TM171",
    {"1": "GND", "2": "+5V", "3": "TM_TXD", "4": "TM_RXD"}, (360, 210, 0), ref_at=(2.5, -5.7),
    lcsc="C474922", desc="Screw terminal 4 pins 2.54 mm KF128-2.54-4P, the same kind as J1 / J2: TM171 GND, 5V, TXD, RXD (one GND wire is enough)")
add("R3", ("Device", "R"), "r0603", "1k",
    {"1": "TM_TXD", "2": "ESP_RX"}, (305, 202, 90),
    lcsc="C21190", desc="Resistor 0603 1 kohm: TM171 TXD to GPIO20 (limits the current if it is not 3.3 V)")
add("R4", ("Device", "R"), "r0603", "1k",
    {"1": "ESP_TX", "2": "TM_RXD"}, (305, 222, 90),
    lcsc="C21190", desc="Resistor 0603 1 kohm: GPIO21 to TM171 RXD (settings only)")

NOTES = [   # (text, x, y): the text's bottom-left corner; "\\n" starts a new line
    ("12 V from the ignition, 2 A fuse in the wire. D1 against reversed wires, D2 against spikes,\\n"
     "U1 AP63205 buck to 5 V (2 A, small parts). LED1 lit = 12 V present.", 20, 104),
    ("Two LM66100 ideal diodes feed +5V: U2 from the buck, U8 from the USB-C. The higher one feeds\\n"
     "the board and nothing flows back into the other: the USB-C alone runs the board on the bench.", 20, 112),
    ("U5 ESP32-C3FH4 chip, soldered by JLCPCB, on the GPIOs a XIAO ESP32-C3 uses for its D pins,\\n"
     "so the node's C3 program runs unchanged: GPIO6 / GPIO7 CAN TX / RX, GPIO20 / GPIO21\\n"
     "the TM171, GPIO3 the status LED. SPI to the IMU (any pins on the C3, these keep the\\n"
     "lines from crossing): GPIO8 MISO, GPIO9 MOSI, GPIO10 SCK, GPIO5 CS, GPIO4 INT1.\\n"
     "Program it over the USB-C (the C3's own USB). If it will not take it: hold BOOT while\\n"
     "the USB-C goes in. No WiFi: no antenna, LNA_IN open. Y1 40 MHz with C20 / C21;\\n"
     "100 nF at each supply pin, 1 uF at VDD_SPI.", 20, 198),
    ("U3 LSM6DSK320X in mode 1: SDx and SCx to GND, OCS_AUX and SDO_AUX on their own pads,\\n"
     "not connected. On SPI: CS low selects it; the program sets I2C_I3C_disable.\\n"
     "100 nF at VDD and at VDDIO, 22 uF at VDD.", 290, 82),
    ("On the board: in the middle, on a stiff part, away from the screw terminals and the\\n"
     "mounting holes (MEMS parts read board stress as offset). Axes on the silkscreen.", 290, 92),
    ("CAN 250 kbit/s to AmpSeal 16 (H) / 17 (L) of the AiO board, the Keya's pins (CAN3).\\n"
     "JP1 on = 120 ohm at this end. Everything off: about 60 ohm between CAN H and CAN L.", 20, 278),
    ("TM171 on J5 (a short cable, one GND wire): 5 V, its TXD must idle at 3.3 V\\n"
     "(measure it first); 1 k in each line. With a TM171 the node runs today's\\n"
     "firmware (WheelImu_XIAO v1); a v2 can read both IMUs side by side.", 290, 245),
]

# --- the PCB: 43 x 38 mm, two layers; (x, y, rotation) of each footprint, y downwards -------------
# The ESP32-C3 chip at the top, turned so that its SPI and CAN pins face left and its USB, TM171 and
# crystal pins face right. The IMU sits left of the chip, turned so that its pins meet the chip's in
# the same order (only CS crosses, on the bottom layer). CAN on the left above J2, the USB-C on the
# right edge, the 5 V and 3.3 V parts under it, the buck in the bottom right corner, the three screw
# terminals side by side along the bottom edge.
BOARD_W, BOARD_H = 43.0, 38.0
HOLES = [(3.5, 3.5), (39.5, 3.5), (3.5, 34.5), (39.5, 34.5)]      # M3
PCB = {
    # the ESP32-C3 (centre on the 0.25 mm routing grid) and its parts
    "U5": (24.0, 10.0, 270),
    "LED2": (15.6, 2.6, 0), "R2": (18.6, 2.6, 180), "R9": (22.0, 2.6, 270), "C12": (23.7, 2.6, 270),
    "R10": (25.4, 2.6, 270), "C11": (27.1, 2.6, 270), "C10": (29.0, 2.8, 270), "C16": (29.8, 5.4, 0),
    "C20": (31.4, 3.0, 90), "Y1": (34.0, 6.4, 270), "C21": (33.0, 10.2, 0),
    "C17": (16.6, 9.5, 180), "C18": (21.25, 16.6, 270), "C19": (22.9, 16.6, 270),
    # the IMU left of the chip, its capacitors and pull-ups; BOOT on the left edge
    "U3": (15.0, 12.5, 270), "C4": (11.8, 12.6, 270), "C5": (14.25, 15.8, 270), "C6": (9.7, 14.8, 90),
    "R5": (17.0, 15.8, 90), "R6": (12.0, 8.8, 90), "R8": (6.2, 9.6, 0), "SW1": (2.9, 12.0, 270),
    # CAN, left, above J2
    "U4": (8.5, 21.0, 270), "C7": (4.3, 19.3, 90), "C8": (4.3, 22.6, 90), "D4": (9.3, 27.6, 0),
    "JP1": (3.0, 26.6, 0), "R7": (6.3, 28.4, 90),
    # the three 2.54 mm screw terminals, side by side along the bottom edge (courtyards 1.46 mm apart)
    "J2": (9.0, 34.4, 0), "J1": (15.54, 34.4, 0), "J5": (22.08, 34.4, 0),
    # 12 V protection above J1; the TM171's 1 k resistors above J5
    "D1": (15.0, 25.6, 180), "D2": (14.9, 28.8, 180),
    "R3": (26.2, 28.6, 90), "R4": (27.9, 28.6, 90),
    # USB-C, right
    "J6": (40.0, 14.0, 90), "U7": (31.6, 13.85, 180), "R11": (32.6, 17.6, 270), "R12": (30.9, 17.6, 270),
    # 5 V and 3.3 V, under the USB-C
    "U8": (28.6, 21.2, 0), "U2": (32.8, 21.2, 0), "C3": (36.0, 21.4, 90),
    "U6": (28.8, 25.0, 0), "C9": (32.1, 25.2, 90), "R1": (30.2, 28.6, 90), "LED1": (31.9, 28.6, 90),
    # the buck, bottom right
    "C2": (39.6, 21.4, 0), "C14": (39.6, 23.5, 0), "C13": (35.0, 25.0, 0),
    "U1": (35.3, 28.3, 90), "L1": (40.5, 27.4, 0), "C1": (33.0, 32.8, 90), "C15": (35.3, 32.2, 90),
}
VERSION_AT = (20.0, 22.0)      # where the silkscreen says the version

"""Main board v2: the single source of the schematic and the PCB (see build.py).

Every part is chosen to be assembled by JLCPCB: each one carries its LCSC number.
Coordinates are on the board, in mm, origin at the top left corner, Y down; the board is 60x60.
Rotation is in degrees (KiCad: counterclockwise on screen).
"""

R0603 = "Resistor_SMD:R_0603_1608Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
LED0603 = "LED_SMD:LED_0603_1608Metric"

# LCSC numbers of the JLCPCB basic passives (0603 unless noted)
LCSC = {
    "R1k": "C21190", "R4.7k": "C23162", "R5.1k": "C23186", "R10k": "C25804",
    "R33k": "C4216", "R56k": "C25796", "R100k": "C25803",
    "C10n": "C57112", "C100n": "C14663", "C1u": "C15849", "C2.2u": "C23630", "C10u": "C19702",
    "C22u/25V": "C45783",   # 0805
}


def R(ref, value, n1, n2, at, rot=0):
    return dict(ref=ref, sym="Device:R", value=value, fp=R0603, lcsc=LCSC["R" + value],
                pins={"1": n1, "2": n2}, at=at, rot=rot)


def C(ref, value, n1, n2, at, rot=0):
    fp = C0805 if value == "22u/25V" else C0603
    return dict(ref=ref, sym="Device:C", value=value, fp=fp, lcsc=LCSC["C" + value],
                pins={"1": n1, "2": n2}, at=at, rot=rot)


def LED(ref, value, lcsc, k, a, at, rot=0):
    return dict(ref=ref, sym="Device:LED", value=value, fp=LED0603, lcsc=lcsc,
                pins={"1": k, "2": a}, at=at, rot=rot)


def conn(ref, value, n, fp, lcsc, nets, at, rot):
    pins = {str(i + 1): net for i, net in enumerate(nets)}
    pins["MP"] = "GND"
    return dict(ref=ref, sym=f"Connector_Generic_MountingPin:Conn_01x{n:02d}_MountingPin",
                value=value, fp=fp, lcsc=lcsc, pins=pins, at=at, rot=rot)


PH = "Connector_JST:JST_PH_S{n}B-PH-SM4-TB_1x0{n}-1MP_P2.00mm_Horizontal"

# Connectors open toward the board edge: rotation 0 = bottom edge, 180 = top, 90 = right, 270 = left
BLOCKS = [
    ("Battery input, reverse polarity protection and 5V buck (motors and LiDAR)", [
        conn("J1", "Battery 6xAA (PH 2P)", 2, PH.format(n=2), "C295747",
             ["VBAT_IN", "GND"], (4.95, 17.5), 270),
        dict(ref="Q1", sym="Transistor_FET:AO3401A", value="AO3401A",
             fp="Package_TO_SOT_SMD:SOT-23", lcsc="C15127",
             pins={"1": "Q1_G", "2": "VBAT", "3": "VBAT_IN"}, at=(12.3, 8.6), rot=0),
        R("R1", "10k", "Q1_G", "GND", (17.0, 7.3), 0),
        C("C1", "22u/25V", "VBAT", "GND", (12.0, 12.6), 0),
        C("C2", "22u/25V", "VBAT", "GND", (12.0, 15.4), 0),
        C("C3", "100n", "VBAT", "GND", (15.6, 11.0), 90),
        dict(ref="U2", sym="Regulator_Switching:TPS563201", value="TPS563201",
             fp="Package_TO_SOT_SMD:SOT-23-6", lcsc="C116592",
             pins={"1": "GND", "2": "BUCK_SW", "3": "VBAT", "4": "BUCK_FB", "5": "BUCK_EN",
                   "6": "BUCK_BST"}, at=(13.0, 19.6), rot=0),
        R("R2", "100k", "VBAT", "BUCK_EN", (19.1, 17.6), 90),
        C("C4", "100n", "BUCK_BST", "BUCK_SW", (17.0, 20.0), 0),
        # Vout = 0.768 * (1 + R3 / R4) = 5.07V
        R("R3", "56k", "+5V", "BUCK_FB", (19.3, 24.0), 90),
        R("R4", "10k", "BUCK_FB", "GND", (19.3, 27.2), 90),
        dict(ref="L1", sym="Device:L", value="4.7u", fp="Inductor_SMD:L_Sunlord_SWPA6045S",
             lcsc="C78804", pins={"1": "BUCK_SW", "2": "+5V"}, at=(15.0, 25.8), rot=0),
        C("C5", "22u/25V", "+5V", "GND", (5.0, 24.0), 0),
        C("C6", "22u/25V", "+5V", "GND", (5.0, 27.0), 0),
    ]),
    ("Battery voltage (VBAT x 33/133 -> ADC)", [
        R("R5", "100k", "VBAT", "VBAT_SENSE", (15.5, 32.0), 90),
        R("R6", "33k", "VBAT_SENSE", "GND", (17.5, 32.0), 90),
        C("C7", "100n", "VBAT_SENSE", "GND", (19.5, 32.0), 90),
    ]),
    ("3V3: from the 5V buck or from USB (USB alone does not power the motors or the LiDAR)", [
        dict(ref="D1", sym="Device:D_Schottky", value="SS34", fp="Diode_SMD:D_SMA", lcsc="C8678",
             pins={"1": "VSYS", "2": "+5V"}, at=(40.5, 44.6), rot=0),
        dict(ref="D2", sym="Device:D_Schottky", value="SS34", fp="Diode_SMD:D_SMA", lcsc="C8678",
             pins={"1": "VSYS", "2": "VBUS"}, at=(40.5, 48.6), rot=0),
        dict(ref="U3", sym="Regulator_Linear:AP2112K-3.3", value="AP2112K-3.3",
             fp="Package_TO_SOT_SMD:SOT-23-5", lcsc="C51118",
             pins={"1": "VSYS", "2": "GND", "3": "VSYS", "5": "+3V3"}, at=(47.0, 45.5), rot=0),
        C("C8", "10u", "VSYS", "GND", (47.0, 42.3), 0),
        C("C9", "10u", "+3V3", "GND", (47.0, 48.6), 0),
    ]),
    ("USB-C (native USB of the ESP32-S3: flashing and console)", [
        dict(ref="J2", sym="Connector:USB_C_Receptacle_USB2.0_16P", value="USB-C",
             fp="Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", lcsc="C165948",
             pins={"A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "SH": "GND",
                   "A4": "VBUS", "A9": "VBUS", "B4": "VBUS", "B9": "VBUS",
                   "A5": "USB_CC1", "B5": "USB_CC2", "A6": "USB_DP", "B6": "USB_DP",
                   "A7": "USB_DN", "B7": "USB_DN"}, at=(30.0, 56.6), rot=0, solid_zone=True),
        R("R7", "5.1k", "USB_CC1", "GND", (23.5, 49.5), 90),
        R("R8", "5.1k", "USB_CC2", "GND", (35.8, 49.5), 90),
        dict(ref="U4", sym="Power_Protection:USBLC6-2SC6", value="USBLC6-2SC6",
             fp="Package_TO_SOT_SMD:SOT-23-6", lcsc="C7519",
             pins={"1": "USB_DN", "6": "USB_DN", "3": "USB_DP", "4": "USB_DP", "2": "GND",
                   "5": "VBUS"}, at=(30.0, 48.6), rot=0),
    ]),
    ("MCU: ESP32-S3-WROOM-1-N16R8 (16MB flash, 8MB octal PSRAM; GPIOs as on the XIAO board)", [
        dict(ref="U1", sym="RF_Module:ESP32-S3-WROOM-1", value="ESP32-S3-WROOM-1-N16R8",
             fp="RF_Module:ESP32-S3-WROOM-1", lcsc="C2913202",
             pins={"1": "GND", "40": "GND", "41": "GND", "2": "+3V3", "3": "EN",
                   "39": "MOT_A_IN1", "38": "MOT_A_IN2", "15": "MOT_B_IN1", "4": "MOT_B_IN2",
                   "5": "ENC_A_A", "6": "ENC_A_B", "7": "ENC_B_A", "12": "ENC_B_B",
                   "17": "LIDAR_MCTR", "36": "LIDAR_TX", "18": "VBAT_SENSE",
                   "19": "I2C_SDA", "20": "I2C_SCL", "21": "IMU_INT1", "22": "MOT_FAULT",
                   "23": "LED_STATUS", "27": "BOOT", "13": "USB_DN", "14": "USB_DP"},
             at=(30.0, 12.8), rot=0),
        C("C10", "22u/25V", "+3V3", "GND", (19.1, 10.2), 90),
        C("C11", "100n", "+3V3", "GND", (19.1, 13.6), 90),
        R("R9", "10k", "+3V3", "EN", (16.6, 14.2), 90),
        C("C12", "1u", "EN", "GND", (16.6, 17.3), 90),
        dict(ref="SW1", sym="Switch:SW_Push", value="RESET", fp="Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
             lcsc="C318884", pins={"1": "EN", "2": "GND"}, at=(13.0, 55.0), rot=0),
        R("R10", "10k", "+3V3", "BOOT", (42.0, 20.0), 90),
        dict(ref="SW2", sym="Switch:SW_Push", value="BOOT/START", fp="Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
             lcsc="C318884", pins={"1": "BOOT", "2": "GND"}, at=(21.0, 55.0), rot=90),
        R("R11", "1k", "LED_STATUS", "LED_A", (52.0, 50.4), 0),
        LED("D3", "green", "C72043", "GND", "LED_A", (52.0, 48.6), 180),
        R("R12", "1k", "+3V3", "PWR_LED_A", (44.0, 32.5), 90),
        LED("D4", "red", "C2286", "GND", "PWR_LED_A", (44.0, 36.0), 90),
    ]),
    ("Motor driver: DRV8833 in IN/IN mode, VM = 5V (TC78H653FTG is out of stock at LCSC)", [
        dict(ref="U5", sym="Driver_Motor:DRV8833PWP", value="DRV8833PWPR",
             fp="Package_SO:HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP3.4x5mm_Mask2.46x2.31mm_ThermalVias",
             lcsc="C50506",
             pins={"1": "MOT_SLEEP", "2": "MOT_A_OUT1", "3": "GND", "4": "MOT_A_OUT2",
                   "5": "MOT_B_OUT2", "6": "GND", "7": "MOT_B_OUT1", "8": "MOT_FAULT",
                   "9": "MOT_B_IN1", "10": "MOT_B_IN2", "11": "MOT_VCP", "12": "+5V",
                   "13": "GND", "14": "MOT_VINT", "15": "MOT_A_IN2", "16": "MOT_A_IN1",
                   "17": "GND"}, at=(30.0, 39.0), rot=0),
        R("R13", "10k", "+3V3", "MOT_SLEEP", (23.0, 36.5), 0),
        R("R14", "10k", "+3V3", "MOT_FAULT", (23.0, 41.5), 0),
        C("C13", "10n", "MOT_VCP", "+5V", (37.0, 35.5), 0),
        C("C14", "2.2u", "MOT_VINT", "GND", (37.0, 37.5), 0),
        C("C15", "22u/25V", "+5V", "GND", (37.3, 39.8), 0),
        C("C16", "100n", "+5V", "GND", (37.0, 41.9), 0),
    ]),
    ("Motors with encoders: M+ M- 3V3 GND A B (A = right edge, B = left edge, as on the old board)", [
        conn("J3", "Motor A (PH 6P)", 6, PH.format(n=6), "C265405",
             ["MOT_A_OUT1", "MOT_A_OUT2", "+3V3", "GND", "ENC_A_A", "ENC_A_B"], (55.05, 38.0), 90),
        C("C17", "100n", "MOT_A_OUT1", "MOT_A_OUT2", (49.0, 38.0), 90),
        R("R15", "10k", "+3V3", "ENC_A_A", (49.0, 32.0), 90),
        R("R16", "10k", "+3V3", "ENC_A_B", (47.0, 32.0), 90),
        conn("J4", "Motor B (PH 6P)", 6, PH.format(n=6), "C265405",
             ["MOT_B_OUT1", "MOT_B_OUT2", "+3V3", "GND", "ENC_B_A", "ENC_B_B"], (4.95, 38.0), 270),
        C("C18", "100n", "MOT_B_OUT1", "MOT_B_OUT2", (11.0, 33.0), 90),
        R("R17", "10k", "+3V3", "ENC_B_A", (11.0, 43.5), 90),
        R("R18", "10k", "+3V3", "ENC_B_B", (13.0, 43.5), 90),
    ]),
    ("YDLIDAR X2: VCC TX RX GND M_CTR (same pinout as the old J6)", [
        conn("J5", "LiDAR (PH 5P)", 5, PH.format(n=5), "C265104",
             ["+5V", "LIDAR_TX", None, "GND", "LIDAR_MCTR"], (55.05, 17.5), 90),
        C("C19", "22u/25V", "+5V", "GND", (48.5, 13.5), 90),
        C("C20", "100n", "+5V", "GND", (48.5, 9.5), 90),
    ]),
    ("IMU (I2C 0x6A) and Qwiic connector", [
        dict(ref="U6", sym="Sensor_Motion:LSM6DS3", value="LSM6DS3TR-C",
             fp="Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", lcsc="C967633",
             pins={"1": "GND", "2": "GND", "3": "GND", "4": "IMU_INT1", "5": "+3V3", "6": "GND",
                   "7": "GND", "8": "+3V3", "12": "+3V3", "13": "I2C_SCL", "14": "I2C_SDA"},
             at=(30.0, 30.5), rot=0, clearance=0.1),   # LGA pads are 0.15 mm apart
        C("C21", "100n", "+3V3", "GND", (26.5, 30.5), 90),
        C("C22", "100n", "+3V3", "GND", (33.5, 30.5), 90),
        R("R19", "4.7k", "+3V3", "I2C_SDA", (40.0, 30.5), 90),
        R("R20", "4.7k", "+3V3", "I2C_SCL", (38.0, 30.5), 90),
        conn("J6", "Qwiic (SH 4P)", 4, "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
             "C160404", ["GND", "+3V3", "I2C_SDA", "I2C_SCL"], (45.0, 56.9), 0),
    ]),
    ("Mounting holes (M3, 50mm pitch, as on the old board)", [
        dict(ref=f"H{i + 1}", sym="Mechanical:MountingHole", value="M3",
             fp="MountingHole:MountingHole_3.2mm_M3", lcsc=None, pins={}, at=at, rot=0)
        for i, at in enumerate([(5, 5), (55, 5), (5, 55), (55, 55)])
    ]),
]

# Nets driven only by passive pins in the schematic (ERC needs a PWR_FLAG on each)
PWR_FLAGS = ["GND", "VBAT", "+5V", "VSYS", "VBUS", "MOT_VINT"]

PARTS = [p for _, parts in BLOCKS for p in parts]

# Silkscreen labels: (text, x, y, rotation)
SILK = [
    ("BAT", 4.5, 10.8, 0),
    ("LiDAR", 55.0, 9.0, 0),
    ("MOT A", 55.0, 27.3, 0),
    ("MOT B", 4.8, 48.5, 0),
    ("RST", 13.0, 51.3, 0),
    ("BOOT", 19.0, 50.4, 0),
    ("esp32-rover v2", 30.0, 44.0, 0),
]

"""Control unit schematic (design stage). Run: python control_unit.py  (needs kiutils, KICAD_SYMBOLS env var)."""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from kigen import Sheet
g = lambda n: round(n * 2.54, 2)
S = Sheet("V2V control unit (in-car): power, processor, CAN, beam-veto relay, pod link")
R_FP, C_FP = "Resistor_SMD:R_0603_1608Metric", "Capacitor_SMD:C_0603_1608Metric"
def res(v, x, y, a, b):
    p = S.place("Device", "R", "R", v, g(x), g(y), R_FP); S.net(p, "1", a); S.net(p, "2", b); return p
def cap(v, x, y, a, b, fp=C_FP):
    p = S.place("Device", "C", "C", v, g(x), g(y), fp); S.net(p, "1", a); S.net(p, "2", b); return p

# ---- 1. power input and protection -------------------------------------------------------------------------
S.text("1. POWER IN: fuse, reverse-polarity diode, load-dump TVS, 12 V to 5 V buck, 5 V to 3.3 V LDO", g(4), g(5), 2.0)
j1 = S.place("Connector_Generic", "Conn_01x02", "J", "12V IN (switched, fused)", g(8), g(14), "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal")
S.net(j1, "Pin_1", "12V_RAW"); S.net(j1, "Pin_2", "GND"); S.flag(j1, "Pin_1"); S.flag(j1, "Pin_2")
f1 = S.place("Device", "Fuse", "F", "3 A [P]", g(20), g(14), "Fuse:Fuse_1812_4532Metric"); S.net(f1, "1", "12V_RAW"); S.net(f1, "2", "12V_F")
d1 = S.place("Device", "D_Schottky", "D", "Schottky, reverse polarity [VERIFY rating]", g(34), g(14), "Diode_SMD:D_SMA")
S.net(d1, "A", "12V_F"); S.net(d1, "K", "12V_P")
d2 = S.place("Device", "D_TVS", "D", "TVS, automotive load-dump rated [VERIFY]", g(34), g(26), "Diode_SMD:D_SMB"); S.net(d2, "A1", "12V_P"); S.net(d2, "A2", "GND")
cap("100 uF [P]", 44, 26, "12V_P", "GND", "Capacitor_SMD:CP_Elec_8x10")
cap("100 nF", 50, 26, "12V_P", "GND")
u4 = S.place("Regulator_Switching", "AP63205WU", "U", "AP63205WU 5 V buck (Vin range [VERIFY])", g(74), g(18))
S.net(u4, "IN", "12V_P"); S.net(u4, "EN", "12V_P"); S.net(u4, "GND", "GND"); S.net(u4, "SW", "SW5"); S.net(u4, "BST", "BST5"); S.net(u4, "FB", "+5V")
cap("10 uF TBD (datasheet)", 58, 26, "12V_P", "GND")
l1 = S.place("Device", "L", "L", "TBD (datasheet)", g(92), g(14), "Inductor_SMD:L_Bourns_SRP5030T"); S.net(l1, "1", "SW5"); S.net(l1, "2", "+5V")
cap("100 nF", 98, 22, "BST5", "SW5")
cap("22 uF TBD (datasheet)", 104, 22, "+5V", "GND")
u2 = S.place("Regulator_Linear", "AMS1117-3.3", "U", "AMS1117-3.3", g(124), g(18))
S.net(u2, "VI", "+5V"); S.net(u2, "VO", "+3V3"); S.net(u2, "GND", "GND")
cap("10 uF", 116, 26, "+5V", "GND"); cap("22 uF", 134, 26, "+3V3", "GND")

# ---- 2. processor -------------------------------------------------------------------------------------------
S.text("2. PROCESSOR: ESP32-S3-WROOM-1 module (not the dev board), reset and boot buttons, programming header", g(4), g(40), 2.0)
u3 = S.place("RF_Module", "ESP32-S3-WROOM-1", "U", "ESP32-S3-WROOM-1", g(70), g(82))
S.net(u3, "3V3", "+3V3"); S.net(u3, "1", "GND")
cap("10 uF", 84, 50, "+3V3", "GND"); cap("100 nF", 90, 50, "+3V3", "GND")
assign = {"EN": "ESP_EN", "IO0": "ESP_IO0", "TXD0": "UART0_TX", "RXD0": "UART0_RX", "IO10": "CAN_TX", "IO11": "CAN_RX",
          "IO21": "CAN_STB", "IO12": "RELAY_DRV", "IO13": "SENSE_REQ", "IO14": "SENSE_OUT", "IO15": "STATUS_LED",
          "IO17": "LINK_TX", "IO18": "LINK_RX", "IO8": "I2C_SDA", "IO9": "I2C_SCL"}
for pin, net in assign.items(): S.net(u3, pin, net)
S.net(u3, "40", "GND"); S.net(u3, "41", "GND")
used = set(assign) | {"3V3", "GND"}
for u in u3.sym.units:
    for p in u.pins:
        if p.name in used or p.number in ("1", "40", "41"): continue
        S.nc(u3, p.number)
res("10 k", 30, 66, "+3V3", "ESP_EN"); cap("1 uF", 36, 66, "ESP_EN", "GND")
sw1 = S.place("Switch", "SW_Push", "SW", "RESET", g(44), g(66), "Button_Switch_SMD:SW_Push_1P1T_NO_CK_KMR2"); S.net(sw1, "1", "ESP_EN"); S.net(sw1, "2", "GND")
res("10 k", 30, 78, "+3V3", "ESP_IO0")
sw2 = S.place("Switch", "SW_Push", "SW", "BOOT", g(44), g(78), "Button_Switch_SMD:SW_Push_1P1T_NO_CK_KMR2"); S.net(sw2, "1", "ESP_IO0"); S.net(sw2, "2", "GND")
j2 = S.place("Connector_Generic", "Conn_01x06", "J", "PROG (UART0 + EN + BOOT)", g(30), g(98), "Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical")
for i, n in enumerate(["GND", "+3V3", "UART0_TX", "UART0_RX", "ESP_EN", "ESP_IO0"], 1): S.net(j2, f"Pin_{i}", n)
S.text("Strapping pins IO0/IO3/IO45/IO46 kept off the signal list except IO0 (boot).", g(4), g(108), 1.27)

# ---- 3. CAN -------------------------------------------------------------------------------------------------
S.text("3. VEHICLE CAN: ESP32-S3 TWAI controller + transceiver (replaces the MCP2515 module) [VERIFY TWAI]", g(104), g(40), 2.0)
u5 = S.place("Interface_CAN_LIN", "TJA1051T-3", "U", "TJA1051T/3", g(116), g(62))
S.net(u5, "TXD", "CAN_TX"); S.net(u5, "RXD", "CAN_RX"); S.net(u5, "VCC", "+5V"); S.net(u5, "VIO", "+3V3"); S.net(u5, "GND", "GND")
S.net(u5, "S", "CAN_STB"); S.net(u5, "CANH", "CANH"); S.net(u5, "CANL", "CANL")
res("10 k (standby low = normal)", 104, 74, "CAN_STB", "GND")
cap("100 nF", 126, 52, "+5V", "GND")
d6 = S.place("Device", "D_TVS", "D", "CAN ESD [TBD]", g(134), g(70), "Diode_SMD:D_SOD-323"); S.net(d6, "A1", "CANH"); S.net(d6, "A2", "GND")
d7 = S.place("Device", "D_TVS", "D", "CAN ESD [TBD]", g(134), g(78), "Diode_SMD:D_SOD-323"); S.net(d7, "A1", "CANL"); S.net(d7, "A2", "GND")
j3 = S.place("Connector_Generic", "Conn_01x02", "J", "CAN (CANH, CANL)", g(146), g(62), "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal")
S.net(j3, "Pin_1", "CANH"); S.net(j3, "Pin_2", "CANL")

# ---- 4. beam-veto relay (fail-safe: closed when unpowered) --------------------------------------------------
S.text("4. BEAM VETO: relay contact COM-NC is closed with no power = pass-through. Energising the coil OPENS the high-beam line.", g(104), g(92), 2.0)
k1 = S.place("Relay", "G5LE-1", "K", "Omron G5LE-1, 12 V coil, contact rating [VERIFY]", g(124), g(106))
S.net(k1, "5", "12V_P"); S.net(k1, "2", "RELAY_LOW"); S.net(k1, "1", "HB_IN"); S.net(k1, "4", "HB_OUT"); S.nc(k1, "3")   # 1 COM, 4 NC, 3 NO; pin roles from the KiCad symbol, [VERIFY against the Omron datasheet]
q1 = S.place("Transistor_FET", "Q_NMOS_GSD", "Q", "N-MOSFET (logic level) TBD", g(112), g(120), "Package_TO_SOT_SMD:SOT-23")
S.net(q1, "G", "RELAY_G"); S.net(q1, "S", "GND"); S.net(q1, "D", "RELAY_LOW")
res("1 k", 100, 118, "RELAY_DRV", "RELAY_G"); res("100 k (gate low at reset)", 100, 126, "RELAY_G", "GND")
d3 = S.place("Device", "D", "D", "flyback diode", g(134), g(116), "Diode_SMD:D_SOD-123"); S.net(d3, "K", "12V_P"); S.net(d3, "A", "RELAY_LOW")
j5 = S.place("Connector_Generic", "Conn_01x02", "J", "HEADLIGHT (HB_IN = request, HB_OUT = to lamp)", g(150), g(106), "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal")
S.net(j5, "Pin_1", "HB_IN"); S.net(j5, "Pin_2", "HB_OUT")
S.text("The relay breaks a low-current control line (e.g. the high-beam relay feed); this depends on the car and is [VERIFY] per vehicle.", g(104), g(130), 1.27)

# ---- 5. beam-state sense ------------------------------------------------------------------------------------
S.text("5. BEAM-STATE SENSE: driver request (HB_IN) and actual output (HB_OUT). Divider values are placeholders [P].", g(4), g(118), 2.0)
for i, (src, dst) in enumerate((("HB_IN", "SENSE_REQ"), ("HB_OUT", "SENSE_OUT"))):
    x = 14 + 24 * i
    res("100 k", x, 130, src, dst); res("22 k", x + 6, 138, dst, "GND")
    z = S.place("Device", "D_Zener", "D", "3.3 V clamp", g(x + 12), g(138), "Diode_SMD:D_SOD-323"); S.net(z, "K", dst); S.net(z, "A", "GND")
    cap("100 nF", x + 18, 138, dst, "GND")

# ---- 6. pod link and status LED -----------------------------------------------------------------------------
S.text("6. ROOF POD LINK + STATUS LED. Link type undecided: UART + I2C shown, long cable may need RS-485/CAN.", g(60), g(124), 2.0)
f2 = S.place("Device", "Polyfuse", "F", "resettable, TBD", g(70), g(130), "Fuse:Fuse_1210_3225Metric"); S.net(f2, "1", "+5V"); S.net(f2, "2", "POD_5V")
j4 = S.place("Connector_Generic", "Conn_01x06", "J", "POD CABLE (5 V, GND, link TX, link RX, SDA, SCL)", g(84), g(132), "Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Horizontal")
for i, n in enumerate(["POD_5V", "GND", "LINK_TX", "LINK_RX", "I2C_SDA", "I2C_SCL"], 1): S.net(j4, f"Pin_{i}", n)
res("1 k", 96, 140, "STATUS_LED", "LED_A")
led = S.place("Device", "LED", "D", "status LED", g(108), g(140), "LED_SMD:LED_0603_1608Metric"); S.net(led, "A", "LED_A"); S.net(led, "K", "GND")
S.flag(d1, "K"); S.flag(u4, "FB")

out = os.path.join(os.path.dirname(__file__), "control_unit.kicad_sch")
S.save(out); print("wrote", out, "parts:", len(S.parts))

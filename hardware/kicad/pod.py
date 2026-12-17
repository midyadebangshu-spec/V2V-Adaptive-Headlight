"""Roof pod schematic (design stage). Block symbols (V2V_BLOCK) mark parts with no pin-accurate library symbol."""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from kigen import Sheet, block_symbol
g = lambda n: round(n * 2.54, 2)
S = Sheet("V2V roof pod: C-V2X module, antennas, barometer, light sensor, cable to control unit")
R_FP, C_FP = "Resistor_SMD:R_0603_1608Metric", "Capacitor_SMD:C_0603_1608Metric"
def res(v, x, y, a, b):
    p = S.place("Device", "R", "R", v, g(x), g(y), R_FP); S.net(p, "1", a); S.net(p, "2", b); return p
def cap(v, x, y, a, b):
    p = S.place("Device", "C", "C", v, g(x), g(y), C_FP); S.net(p, "1", a); S.net(p, "2", b); return p

S.text("BLOCK SYMBOLS: AG15 and VEML7700 are NOT pin-accurate. The Quectel hardware design guide is behind a login. Pin numbers are TBD and must be replaced before a board is drawn.", g(4), g(4), 1.6)
# cable
S.text("1. CABLE TO CONTROL UNIT", g(4), g(12), 2.0)
j1 = S.place("Connector_Generic", "Conn_01x06", "J", "CABLE (5 V, GND, link TX, link RX, SDA, SCL)", g(14), g(26), "Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Horizontal")
for i, n in enumerate(["POD_5V", "GND", "LINK_TX", "LINK_RX", "I2C_SDA", "I2C_SCL"], 1): S.net(j1, f"Pin_{i}", n)
S.flag(j1, "Pin_1"); S.flag(j1, "Pin_2")
cap("10 uF", 26, 40, "POD_5V", "GND"); cap("100 nF", 32, 40, "POD_5V", "GND")
# regulator
S.text("2. POD SUPPLY: 3.3 V for sensors. The AG15 supply range is unknown to me [VERIFY]; it may need its own regulator.", g(44), g(12), 2.0)
u1 = S.place("Regulator_Linear", "AMS1117-3.3", "U", "AMS1117-3.3", g(60), g(26))
S.net(u1, "VI", "POD_5V"); S.net(u1, "VO", "+3V3"); S.net(u1, "GND", "GND")
cap("10 uF", 52, 38, "POD_5V", "GND"); cap("22 uF", 68, 38, "+3V3", "GND")
# AG15 block
ag = block_symbol("AG15_BLOCK", [
    ("A1", "VBAT", "L", "power_in"), ("A2", "GND", "L", "power_in"), ("A3", "UART_TX", "L", "output"), ("A4", "UART_RX", "L", "input"),
    ("A5", "PWRKEY", "L", "input"), ("A6", "RESET_N", "L", "input"),
    ("A7", "ANT_MAIN (C-V2X)", "R", "passive"), ("A8", "ANT_DRX (C-V2X)", "R", "passive"), ("A9", "ANT_GNSS", "R", "passive")],
    description="Quectel AG15 C-V2X module, BLOCK ONLY, pins unverified", ref_prefix="U")
S.text("3. QUECTEL AG15 (in the pod): radio + GNSS. Supply and reset TBD [VERIFY].", g(4), g(52), 2.0)
u2 = S.place("V2V_BLOCK", "AG15_BLOCK", "U", "Quectel AG15 (block)", g(34), g(74), sym=ag, footprint="V2V_Parts:AG15_PLACEHOLDER")
S.net(u2, "VBAT", "AG15_VBAT"); S.net(u2, "GND", "GND"); S.net(u2, "UART_TX", "LINK_RX"); S.net(u2, "UART_RX", "LINK_TX")
S.net(u2, "PWRKEY", "AG15_PWRKEY"); S.net(u2, "RESET_N", "AG15_RESET")
S.net(u2, "ANT_MAIN (C-V2X)", "RF_LOW"); S.net(u2, "ANT_DRX (C-V2X)", "RF_HIGH"); S.net(u2, "ANT_GNSS", "RF_GNSS")
S.text("Supply path for AG15_VBAT is not drawn; PWRKEY/RESET handling not drawn.", g(6), g(92), 1.27)
# antennas
S.text("4. ANTENNAS: two Taoglas DCP.5900.12.4.A.02 5.9 GHz patches (lower = RF_LOW, upper = RF_HIGH, feed pins 25.4 mm apart) on the front face; one Taoglas AGGBP.SLS.25A.07.0060A GNSS patch on a 60 mm cable into a U.FL socket.", g(78), g(58), 2.0)
for i, (net, nm) in enumerate((("RF_LOW", "5.9 GHz lower"), ("RF_HIGH", "5.9 GHz upper"), ("RF_GNSS", "GNSS patch"))):
    if net == "RF_GNSS":
        a = S.place("Connector", "Conn_Coaxial", "AE", "GNSS antenna: U.FL socket for the AGGBP.SLS.25A.07.0060A plug", g(70), g(66 + 12 * i), "Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical")
        S.net(a, "In", "ANT_GNSS"); S.net(a, "Ext", "GND")
        # bias tee for the ACTIVE GNSS antenna (1.8 to 5 V on the coax, 3 to 24.5 mA). Fit the DC-block cap = 100 pF, L1 and the 0R link if the AG15 gives no antenna bias;
        # if the AG15 does supply bias on its GNSS port, fit the DC-block cap as 0 ohm and leave L1 and the 0R link off [VERIFY]. L1 needs a self-resonance well above 1.6 GHz [VERIFY].
        cb = S.place("Device", "C", "C", "100 pF DC block, or 0R if the AG15 gives bias [VERIFY]", g(96), g(66 + 12 * i), C_FP); S.net(cb, "1", "RF_GNSS"); S.net(cb, "2", "ANT_GNSS")
        lb = S.place("Device", "L", "L", "47 nH bias choke [VERIFY SRF]", g(106), g(66 + 12 * i), "Inductor_SMD:L_0603_1608Metric"); S.net(lb, "1", "ANT_GNSS"); S.net(lb, "2", "GNSS_BIAS")
        rb = S.place("Device", "R", "R", "0R bias link (fit with L1)", g(116), g(66 + 12 * i), R_FP); S.net(rb, "1", "GNSS_BIAS"); S.net(rb, "2", "+3V3")
    else:
        a = S.place("Device", "Antenna", "AE", nm + " (DCP.5900.12.4.A.02, feed pin)", g(70), g(66 + 12 * i), "V2V_Parts:DCP_5900_12_4_A_02")
        S.net(a, "A", net)
# sensors
S.text("5. SENSORS ON I2C: barometer (BMP280 is a placeholder, not chosen) and ambient light (VEML7700 breakout, block symbol).", g(4), g(104), 2.0)
u3 = S.place("Sensor_Pressure", "BMP280", "U", "BMP280 (placeholder)", g(30), g(124))
S.net(u3, "VDD", "+3V3"); S.net(u3, "VDDIO", "+3V3"); S.net(u3, "GND", "GND", 0); S.net(u3, "7", "GND")
S.net(u3, "CSB", "+3V3"); S.net(u3, "SDI", "I2C_SDA"); S.net(u3, "SCK", "I2C_SCL"); S.net(u3, "SDO", "GND")
cap("100 nF", 44, 136, "+3V3", "GND")
vm = block_symbol("VEML7700_BREAKOUT_BLOCK", [("1", "VIN", "L", "power_in"), ("2", "GND", "L", "power_in"), ("3", "SCL", "L", "input"), ("4", "SDA", "L", "bidirectional")],
                  description="Ambient light sensor breakout, BLOCK ONLY")
u4 = S.place("V2V_BLOCK", "VEML7700_BREAKOUT_BLOCK", "U", "VEML7700 breakout (block)", g(80), g(124), sym=vm, footprint="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Horizontal")
S.net(u4, "VIN", "+3V3"); S.net(u4, "GND", "GND"); S.net(u4, "SCL", "I2C_SCL"); S.net(u4, "SDA", "I2C_SDA")
res("4.7 k [P]", 98, 114, "+3V3", "I2C_SDA"); res("4.7 k [P]", 104, 114, "+3V3", "I2C_SCL")
S.text("I2C pull-ups are fitted here only (not in the control unit). Cable length versus I2C speed [VERIFY].", g(60), g(142), 1.27)
out = os.path.join(os.path.dirname(__file__), "pod.kicad_sch"); S.save(out); print("wrote", out, len(S.parts))

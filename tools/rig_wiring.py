"""Draw the D1 sensor-rig wiring diagram (docs/d1_rig_wiring.svg).

Usage: python tools/rig_wiring.py

All wires go into the black ST Zio sockets CN7-CN10 (male Dupont ends): the morpho positions
CN11/CN12 are bare holes on Derek's board. Socket pins: ST UM2407 rev 6, figure 16, tables 18-21.
MCU pins are the rev A pin map (hw/pinmap.csv), so the rig wiring matches the flight board.
Nothing here connects an ESC or motors.
"""
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).resolve().parent.parent / "docs" / "d1_rig_wiring.svg"

C = {
    "5v": "#d32f2f", "3v3": "#ef6c00", "gnd": "#212121", "scl": "#b8860b", "sda": "#2e7d32",
    "spi": "#6a1b9a", "uart": "#1565c0", "ibus": "#00838f", "int": "#c2185b", "pps": "#757575",
}

W, H = 1500, 960
svg = []
add = svg.append


def text(x, y, s, size=12, fill="#222", weight="normal", anchor="start", style=""):
    add(f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" font-weight="{weight}" '
        f'text-anchor="{anchor}"{(" font-style=" + chr(34) + style + chr(34)) if style else ""}>{escape(s)}</text>')


# ---- Nucleo and its Zio sockets ------------------------------------------------------
BX0, BX1, BY0, BY1 = 600, 900, 92, 900
ROW0, DR = 140, 21
# name: (odd column x, even column x, first row, number of rows)
CN = {"CN8": (625, 645, 0, 8), "CN9": (625, 645, 10, 15), "CN7": (855, 875, 0, 10), "CN10": (855, 875, 12, 17)}


def row_y(hdr, pin):
    return ROW0 + (CN[hdr][2] + (pin + 1) // 2 - 1) * DR


# used pins: (socket, pin) -> (colour key, callout)
USED = {
    ("CN8", 7): ("3v3", "7  3V3 → bus 3V3"),
    ("CN8", 9): ("5v", "9  5V → bus 5V"),
    ("CN8", 11): ("gnd", "11  GND → bus GND"),
    ("CN9", 12): ("gnd", "12  GND → BMP581 GND"),
    ("CN9", 14): ("spi", "14 (D56) PE2 SPI4_SCK → BMP581 SCK"),
    ("CN9", 16): ("spi", "16 (D57) PE4 CS → BMP581 CS"),
    ("CN9", 18): ("spi", "18 (D58) PE5 SPI4_MISO ← BMP581 SDO"),
    ("CN9", 20): ("spi", "20 (D59) PE6 SPI4_MOSI → BMP581 SDI"),
    ("CN9", 22): ("int", "22 (D60) PE3 ← BMP581 INT"),
    ("CN9", 23): ("gnd", "23  GND → GPS GND"),
    ("CN9", 25): ("uart", "25 (D67) PD0 UART4_RX ← GPS TX"),
    ("CN9", 27): ("uart", "27 (D66) PD1 UART4_TX → GPS RX"),
    ("CN7", 2): ("scl", "2 (D15) PB8 I2C1_SCL → bus SCL"),
    ("CN7", 4): ("sda", "4 (D14) PB9 I2C1_SDA → bus SDA"),
    ("CN7", 8): ("gnd", "8  GND → RX −"),
    ("CN7", 11): ("ibus", "11 (D21) PC7 USART6 ← i-BUS"),
    ("CN10", 18): ("int", "18 (D42) PE8 ← Grove INT1 (accel)"),
    ("CN10", 20): ("int", "20 (D41) PE7 ← Grove INT3 (gyro)"),
    ("CN10", 29): ("pps", "29 (D32) PA0 ← GPS PPS (optional)"),
}


def nucleo():
    add(f'<rect x="{BX0}" y="{BY0}" width="{BX1 - BX0}" height="{BY1 - BY0}" rx="12" fill="#f4f4f2" stroke="#9e9e9e" stroke-width="1.5"/>')
    add(f'<rect x="718" y="72" width="64" height="26" rx="3" fill="#cfd8dc" stroke="#78909c"/>')
    text(750, 66, "ST-LINK USB: power, flashing, USART3 log (no wires)", 11, "#455a64", anchor="middle")
    text(750, 430, "NUCLEO-H753ZI", 18, "#333", "600", "middle")
    text(750, 452, "top view, ST-LINK end up", 11, "#666", anchor="middle")
    text(750, 486, "wires go in the black sockets", 11, "#777", anchor="middle")
    text(750, 501, "CN7–CN10 (male Dupont ends);", 11, "#777", anchor="middle")
    text(750, 516, "bare holes CN11/CN12 not drawn", 11, "#777", anchor="middle")
    text(750, 880, "user USB / Ethernet end", 11, "#777", anchor="middle")
    for name, (xo, xe, r0, n) in CN.items():
        y0 = ROW0 + r0 * DR
        add(f'<rect x="{xo - 12}" y="{y0 - 12}" width="44" height="{(n - 1) * DR + 24}" rx="3" fill="#37474f"/>')
        text(xo + 10, y0 - 18, name, 12, "#37474f", "700", "middle")
        left = xo < 750
        for pin in range(1, 2 * n + 1):
            x, y = (xo if pin % 2 else xe), row_y(name, pin)
            use = USED.get((name, pin))
            if not use:
                add(f'<circle cx="{x}" cy="{y}" r="3.2" fill="#b0bec5"/>')
                continue
            key, lab = use
            add(f'<circle cx="{x}" cy="{y}" r="9" fill="{C[key]}" stroke="#fff" stroke-width="1.2"/>')
            text(x, y + 3.5, str(pin), 9, "#fff", "700", "middle")
            text(xo - 18 if left else xe + 18, y + 4, lab, 11, C[key], "600", "end" if left else "start")
        ix, anc = (xe + 16, "start") if left else (xo - 16, "end")
        text(ix, y0 + 4, "1 · 2", 9, "#666", anchor=anc)
        text(ix, y0 + (n - 1) * DR + 4, f"{2 * n - 1} · {2 * n}", 9, "#666", anchor=anc)


# ---- device cards --------------------------------------------------------------------
def card(x, y, w, title, sub, rows, title_col="#263238"):
    h = 46 + 19 * len(rows) + 8
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="#ffffff" stroke="#b0bec5" stroke-width="1.2"/>')
    text(x + 12, y + 20, title, 13.5, title_col, "700")
    text(x + 12, y + 36, sub, 10.5, "#607d8b")
    for i, (key, pin, dest) in enumerate(rows):
        ry = y + 56 + 19 * i
        dash = ' stroke-dasharray="3,2"' if key == "pps" else ""
        add(f'<line x1="{x + 12}" y1="{ry - 4}" x2="{x + 30}" y2="{ry - 4}" stroke="{C[key]}" stroke-width="4" stroke-linecap="round"{dash}/>')
        text(x + 38, ry, pin, 11.5, "#222", "700")
        text(x + 112, ry, dest, 11.5, "#333")
    return y + h


def cards():
    x, w = 18, 330
    y = card(x, 92, w, "Bus board", "stripboard, 5 strips × 4 male pins; feeds the shared lines", [
        ("sda", "SDA", "in CN7-4 → Grove SDA, GPS SDA"),
        ("scl", "SCL", "in CN7-2 → Grove SCL, GPS SCL"),
        ("3v3", "3V3", "in CN8-7 → Grove VCC, BMP581 Vin"),
        ("5v", "5V", "in CN8-9 → GPS 5V, receiver +"),
        ("gnd", "GND", "in CN8-11 → Grove GND (1 spare)"),
    ]) + 18
    y = card(x, y, w, "Holybro Micro M10 GPS", "u-blox M10 + IST8308 / IST8310 · GH-6 pigtail · 115200", [
        ("5v", "5V", "bus 5V (needs 4.7–5.2 V)"),
        ("uart", "RX", "CN9-27  PD1  UART4_TX"),
        ("uart", "TX", "CN9-25  PD0  UART4_RX"),
        ("scl", "SCL", "bus SCL (compass)"),
        ("sda", "SDA", "bus SDA (compass)"),
        ("gnd", "GND", "CN9-23"),
        ("pps", "PPS", "CN10-29 PA0, only if tapped"),
    ], "#1565c0") + 18
    card(x, y, w, "Adafruit BMP581 (SPI mode)", "3–5 V board, run at 3.3 V · I2C 0x47 if fallback", [
        ("3v3", "Vin", "bus 3V3"),
        ("gnd", "3Vo", "not connected"),
        ("gnd", "GND", "CN9-12"),
        ("spi", "SCL/SCK", "CN9-14  PE2  SPI4_SCK"),
        ("spi", "SDO", "CN9-18  PE5  SPI4_MISO"),
        ("spi", "SDA/SDI", "CN9-20  PE6  SPI4_MOSI"),
        ("spi", "CS", "CN9-16  PE4  (GPIO CS)"),
        ("int", "INT", "CN9-22  PE3  (data ready)"),
    ], "#6a1b9a")

    x, w = 1160, 324
    y = card(x, 92, w, "Grove BMI088 v1.0 (I2C)", "Grove 4-pin → female Dupont · accel 0x19, gyro 0x69", [
        ("gnd", "GND", "bus GND"),
        ("3v3", "VCC", "bus 3V3 (not 5 V: pull-ups go to VCC)"),
        ("sda", "SDA", "bus SDA"),
        ("scl", "SCL", "bus SCL"),
        ("int", "INT3 pad", "CN10-20  PE7  gyro DRDY"),
        ("int", "INT1 pad", "CN10-18  PE8  accel DRDY"),
    ], "#c2185b") + 18
    y = card(x, y, w, "FlySky FS-iA6B", "i-BUS SERVO port, 3-pin servo lead", [
        ("ibus", "signal", "CN7-11  PC7  USART6_RX"),
        ("5v", "+", "bus 5V"),
        ("gnd", "−", "CN7-8"),
    ], "#00838f") + 18

    # notes
    notes = [
        ("Header pin order", True),
        ("Drawn as in ST UM2407 figure 16: odd numbers in one", False),
        ("column, even in the other, pin 1 at the ST-LINK end of", False),
        ("each socket. Count from that end and check", False),
        ("3V3, 5V and GND with a meter before plugging anything in.", False),
        ("Power", True),
        ("All from the ST-LINK USB (500 mA): Nucleo ~0.25 A,", False),
        ("GPS ≤ 0.2 A, receiver ~0.05 A, sensors < 0.01 A.", False),
        ("Check the 5V pin reads ≥ 4.75 V with the GPS running.", False),
        ("Rules", True),
        ("IMU leads ≤ 10 cm; twist INT3 + INT1 along the Grove cable.", False),
        ("Male Dupont into the Nucleo, female on the bus pins; tie down.", False),
        ("Leave PG7 (USB over-current) off: it shares EXTI line 7.", False),
        ("No ESC or motor is connected to this rig.", False),
    ]
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{30 + 17 * len(notes)}" rx="8" fill="#fffde7" stroke="#e0d38a"/>')
    ny = y + 22
    for s, head in notes:
        if head:
            text(x + 12, ny, s, 12, "#5d4037", "700")
        else:
            text(x + 12, ny, s, 11, "#4e342e")
        ny += 17


def legend():
    items = [("5v", "5 V"), ("3v3", "3.3 V"), ("gnd", "GND"), ("scl", "I2C1 SCL"), ("sda", "I2C1 SDA"),
             ("spi", "SPI4 (baro)"), ("uart", "UART4 (GPS)"), ("ibus", "USART6 (i-BUS)"),
             ("int", "data-ready / INT"), ("pps", "PPS (optional)")]
    x, y = 18, 930
    for key, label in items:
        dash = ' stroke-dasharray="3,2"' if key == "pps" else ""
        add(f'<line x1="{x}" y1="{y - 4}" x2="{x + 18}" y2="{y - 4}" stroke="{C[key]}" stroke-width="4" stroke-linecap="round"{dash}/>')
        text(x + 24, y, label, 11, "#333")
        x += 24 + 7 * len(label) + 26


add(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
    f'font-family="Segoe UI, Helvetica, Arial, sans-serif">')
add('<title>D1 sensor rig wiring: NUCLEO-H753ZI</title>')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(18, 32, "D1 sensor rig wiring: NUCLEO-H753ZI sockets CN7–CN10", 20, "#222", "600")
text(18, 54, "MCU pins = the rev A pin map (hw/pinmap.csv), so drivers move to the flight board unchanged. "
     "Generated by tools/rig_wiring.py.", 11.5, "#555")
nucleo()
cards()
legend()
add("</svg>")
OUT.write_text("\n".join(svg) + "\n", encoding="utf-8")
print(f"wrote {OUT}")

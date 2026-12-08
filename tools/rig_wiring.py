"""Draw the D1 sensor-rig wiring diagram (docs/d1_rig_wiring.svg).

Usage: python tools/rig_wiring.py

Nucleo pin positions are from ST UM2407 rev 6, table 22 (ST morpho connector, NUCLEO-H753ZI).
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


# ---- Nucleo and its morpho headers ------------------------------------------------------
BX0, BX1, BY0, BY1 = 600, 900, 92, 900
ROW0, DR = 140, 21
CN11 = (625, 645)   # odd, even column x
CN12 = (855, 875)


def row_y(pin):
    return ROW0 + ((pin + 1) // 2 - 1) * DR


def pin_x(cn, pin):
    return cn[0] if pin % 2 else cn[1]


# used pins: (header, pin) -> colour key
USED = {
    ("CN11", 16): "3v3", ("CN11", 18): "5v", ("CN11", 20): "gnd", ("CN11", 28): "pps",
    ("CN11", 46): "spi", ("CN11", 47): "int", ("CN11", 48): "spi", ("CN11", 49): "gnd",
    ("CN11", 50): "spi", ("CN11", 55): "uart", ("CN11", 57): "uart", ("CN11", 60): "gnd",
    ("CN11", 62): "spi",
    ("CN12", 3): "scl", ("CN12", 5): "sda", ("CN12", 19): "ibus", ("CN12", 20): "gnd",
    ("CN12", 40): "int", ("CN12", 44): "int",
}

# callouts beside each header row: (header, row pin for y, [(text, colour)])
CALLOUTS = [
    ("CN11", 16, [("16 3V3 → bus 3V3", "3v3")]),
    ("CN11", 18, [("18 5V → bus 5V", "5v")]),
    ("CN11", 20, [("20 GND → bus GND", "gnd")]),
    ("CN11", 28, [("28 PA0 TIM5_CH1 ← GPS PPS (optional)", "pps")]),
    ("CN11", 46, [("46 PE2 SPI4_SCK → BMP581 SCK", "spi")]),
    ("CN11", 48, [("47 PE3 ← BMP INT", "int"), ("  ·  48 PE4 CS → BMP CS", "spi")]),
    ("CN11", 50, [("49 GND → BMP GND", "gnd"), ("  ·  50 PE5 MISO ← BMP SDO", "spi")]),
    ("CN11", 55, [("55 PD1 UART4_TX → GPS RX", "uart")]),
    ("CN11", 57, [("57 PD0 UART4_RX ← GPS TX", "uart")]),
    ("CN11", 60, [("60 GND → GPS GND", "gnd")]),
    ("CN11", 62, [("62 PE6 SPI4_MOSI → BMP581 SDI", "spi")]),
    ("CN12", 3, [("3 PB8 I2C1_SCL → bus SCL", "scl")]),
    ("CN12", 5, [("5 PB9 I2C1_SDA → bus SDA", "sda")]),
    ("CN12", 20, [("19 PC7 USART6 ← i-BUS", "ibus"), (" · 20 GND → RX −", "gnd")]),
    ("CN12", 40, [("40 PE8 EXTI8 ← Grove INT1 (accel)", "int")]),
    ("CN12", 44, [("44 PE7 EXTI7 ← Grove INT3 (gyro)", "int")]),
]


def nucleo():
    add(f'<rect x="{BX0}" y="{BY0}" width="{BX1 - BX0}" height="{BY1 - BY0}" rx="12" fill="#f4f4f2" stroke="#9e9e9e" stroke-width="1.5"/>')
    add(f'<rect x="718" y="72" width="64" height="26" rx="3" fill="#cfd8dc" stroke="#78909c"/>')
    text(750, 66, "ST-LINK USB: power, flashing, USART3 log (no wires)", 11, "#455a64", anchor="middle")
    text(750, 430, "NUCLEO-H753ZI", 18, "#333", "600", "middle")
    text(750, 452, "top view, ST-LINK end up", 11, "#666", anchor="middle")
    text(750, 486, "Zio sockets CN7–CN10:", 11, "#777", anchor="middle")
    text(750, 501, "not used (morpho pins only)", 11, "#777", anchor="middle")
    text(750, 880, "user USB / Ethernet end", 11, "#777", anchor="middle")
    for name, cn in (("CN11", CN11), ("CN12", CN12)):
        x0 = cn[0] - 12
        add(f'<rect x="{x0}" y="{ROW0 - 12}" width="44" height="{34 * DR + 24}" rx="3" fill="#37474f"/>')
        text(cn[0] + 10, ROW0 - 18, name, 12, "#37474f", "700", "middle")
        for pin in range(1, 71):
            key = USED.get((name, pin))
            x, y = pin_x(cn, pin), row_y(pin)
            if key:
                add(f'<circle cx="{x}" cy="{y}" r="9" fill="{C[key]}" stroke="#fff" stroke-width="1.2"/>')
                text(x, y + 3.5, str(pin), 9, "#fff", "700", "middle")
            else:
                add(f'<circle cx="{x}" cy="{y}" r="3.2" fill="#b0bec5"/>')
        inner = cn[1] + 16 if name == "CN11" else cn[0] - 16
        anc = "start" if name == "CN11" else "end"
        text(inner, row_y(1) + 4, "1 · 2" if name == "CN11" else "1 · 2", 9, "#666", anchor=anc)
        text(inner, row_y(69) + 4, "69 · 70", 9, "#666", anchor=anc)
    for hdr, pin, parts in CALLOUTS:
        y = row_y(pin) + 4
        if hdr == "CN11":
            x = CN11[0] - 18
            # right-aligned: write parts from the right end leftwards
            tspans = "".join(f'<tspan fill="{C[k]}">{escape(s)}</tspan>' for s, k in parts)
            add(f'<text x="{x}" y="{y}" font-size="11" text-anchor="end" font-weight="600">{tspans}</text>')
        else:
            x = CN12[1] + 18
            tspans = "".join(f'<tspan fill="{C[k]}">{escape(s)}</tspan>' for s, k in parts)
            add(f'<text x="{x}" y="{y}" font-size="11" font-weight="600">{tspans}</text>')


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
        ("sda", "SDA", "in CN12-5 → Grove SDA, GPS SDA"),
        ("scl", "SCL", "in CN12-3 → Grove SCL, GPS SCL"),
        ("3v3", "3V3", "in CN11-16 → Grove VCC, BMP581 Vin"),
        ("5v", "5V", "in CN11-18 → GPS 5V, receiver +"),
        ("gnd", "GND", "in CN11-20 → Grove GND (1 spare)"),
    ]) + 18
    y = card(x, y, w, "Holybro Micro M10 GPS", "u-blox M10 + IST8308 (0x0C) · GH-6 pigtail · 115200", [
        ("5v", "5V", "bus 5V (needs 4.7–5.2 V)"),
        ("uart", "RX", "CN11-55  PD1  UART4_TX"),
        ("uart", "TX", "CN11-57  PD0  UART4_RX"),
        ("scl", "SCL", "bus SCL (compass)"),
        ("sda", "SDA", "bus SDA (compass)"),
        ("gnd", "GND", "CN11-60"),
        ("pps", "PPS", "CN11-28 PA0, only if tapped"),
    ], "#1565c0") + 18
    card(x, y, w, "Adafruit BMP581 (SPI mode)", "3–5 V board, run at 3.3 V · I2C 0x47 if fallback", [
        ("3v3", "Vin", "bus 3V3"),
        ("gnd", "3Vo", "not connected"),
        ("gnd", "GND", "CN11-49"),
        ("spi", "SCL/SCK", "CN11-46  PE2  SPI4_SCK"),
        ("spi", "SDO", "CN11-50  PE5  SPI4_MISO"),
        ("spi", "SDA/SDI", "CN11-62  PE6  SPI4_MOSI"),
        ("spi", "CS", "CN11-48  PE4  (GPIO CS)"),
        ("int", "INT", "CN11-47  PE3  (data ready)"),
    ], "#6a1b9a")

    x, w = 1160, 324
    y = card(x, 92, w, "Grove BMI088 v1.0 (I2C)", "Grove 4-pin → female Dupont · accel 0x19, gyro 0x69", [
        ("gnd", "GND", "bus GND"),
        ("3v3", "VCC", "bus 3V3 (not 5 V: pull-ups go to VCC)"),
        ("sda", "SDA", "bus SDA"),
        ("scl", "SCL", "bus SCL"),
        ("int", "INT3 pad", "CN12-44  PE7  gyro DRDY"),
        ("int", "INT1 pad", "CN12-40  PE8  accel DRDY"),
    ], "#c2185b") + 18
    y = card(x, y, w, "FlySky FS-iA6B", "i-BUS SERVO port, 3-pin servo lead", [
        ("ibus", "signal", "CN12-19  PC7  USART6_RX"),
        ("5v", "+", "bus 5V"),
        ("gnd", "−", "CN12-20"),
    ], "#00838f") + 18

    # notes
    notes = [
        ("Header pin order", True),
        ("Pins drawn as in ST UM2407 table 22: odd numbers in one", False),
        ("row, even in the other, pin 1 at the ST-LINK end. Find the", False),
        ("pin 1 mark on the board first and count in pairs; check", False),
        ("3V3, 5V and GND with a meter before plugging anything in.", False),
        ("Power", True),
        ("All from the ST-LINK USB (500 mA): Nucleo ~0.25 A,", False),
        ("GPS ≤ 0.2 A, receiver ~0.05 A, sensors < 0.01 A.", False),
        ("Check the 5V pin reads ≥ 4.75 V with the GPS running.", False),
        ("Rules", True),
        ("IMU leads ≤ 10 cm; twist INT3 + INT1 along the Grove cable.", False),
        ("Female Dupont on every Nucleo and bus pin; tie at the slots.", False),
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
text(18, 32, "D1 sensor rig wiring: NUCLEO-H753ZI morpho headers", 20, "#222", "600")
text(18, 54, "MCU pins = the rev A pin map (hw/pinmap.csv), so drivers move to the flight board unchanged. "
     "Generated by tools/rig_wiring.py.", 11.5, "#555")
nucleo()
cards()
legend()
add("</svg>")
OUT.write_text("\n".join(svg) + "\n", encoding="utf-8")
print(f"wrote {OUT}")

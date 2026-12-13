"""Draw the D1 stage-1 wiring sheet: Grove BMI088 + FS-iA6B to the NUCLEO-H753ZI
(docs/d1_stage1_wiring.svg).

Usage: python tools/stage1_wiring.py

All wires go into the black ST Zio sockets CN7, CN8 and CN10 (male Dupont ends). The morpho
positions CN11/CN12 beside them are bare holes on Derek's board (no pins fitted), although
UM2407 calls them soldered. Pin assignments: ST UM2407 rev 6, figure 16 and tables 18, 19, 21.
Pin 1 is at the ST-LINK end; on CN8 the odd pins are the outer column, on CN7/CN10 the even
pins are. MCU pins match the rev A pin map (hw/pinmap.csv).
Nothing here connects an ESC or motors.
"""
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).resolve().parent.parent / "docs" / "d1_stage1_wiring.svg"
W, H = 1480, 1400
svg = []
add = svg.append


def text(x, y, s, size=12, fill="#222", weight="normal", anchor="start"):
    add(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" font-weight="{weight}" '
        f'text-anchor="{anchor}">{escape(s)}</text>')


def rect(x, y, w, h, fill, stroke="#9e9e9e", rx=4, sw=1.2, dash=""):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
        f'stroke="{stroke}" stroke-width="{sw}"{d}/>')


# ---- geometry ----------------------------------------------------------------------------
P = 22                  # pin pitch on the drawing
Y1 = 214                # y of row 1 (pins 1-2)
ROWS = 35               # rows of bare holes (pins 1..70): the whole board
BX0, BX1 = 470, 1010    # board outline
BY0, BY1 = 150, Y1 + ROWS * P + 60

# Column x positions. CN11: odd = outer (left). CN12: even = outer (right).
CN11 = {"odd": 500, "even": 500 + P}
CN12 = {"odd": 980 - P, "even": 980}
# Zio sockets inside the morpho headers. CN8 odd (power) column is its outer one; CN7 even
# (Arduino D15, D14, AREF, GND, D13..) column is its outer one.
CN8 = {"odd": 566, "even": 566 + P, "row1": 5}     # CN8 row 1 lines up with CN11 row 5
CN7 = {"odd": 892, "even": 892 + P, "row1": 2}     # CN7 row 1 lines up with CN12 row 2
CN9 = {"odd": 566, "even": 566 + P, "row1": 14}    # below CN8 after a small gap
CN10 = {"odd": 892, "even": 892 + P, "row1": 12.6}  # below CN7 after a small gap
ZIO = {"CN7": CN7, "CN8": CN8, "CN9": CN9, "CN10": CN10}


def ry(row):
    return Y1 + (row - 1) * P


def morpho_xy(hdr, pin):
    cols = CN11 if hdr == "CN11" else CN12
    return cols["odd" if pin % 2 else "even"], ry((pin + 1) // 2)


def zio_xy(hdr, pin):
    z = ZIO[hdr]
    return z["odd" if pin % 2 else "even"], ry(z["row1"] + (pin + 1) // 2 - 1)


# ---- wires -------------------------------------------------------------------------------
# n, colour, label at the device, socket pin, signal, where to count, name in ST's drawing
WIRES = [
    (1, "#212121", "GND (black)", ("CN8", 11), "GND", "outer column, 6th hole", "GND"),
    (2, "#d32f2f", "VCC (red)", ("CN8", 7), "3V3", "outer column, 4th hole", "3V3"),
    (3, "#9e9e9e", "SDA (white)", ("CN7", 4), "PB9 I2C1_SDA", "outer column, 2nd hole", "D14"),
    (4, "#e6b800", "SCL (yellow)", ("CN7", 2), "PB8 I2C1_SCL", "outer column, 1st hole", "D15"),
    (5, "#c2185b", "INT3 pad (TP9)", ("CN10", 20), "PE7 EXTI7", "outer column, 10th hole", "D41"),
    (6, "#00838f", "i-BUS signal", ("CN7", 11), "PC7 USART6_RX", "INNER column, 6th hole", "D21"),
    (7, "#d32f2f", "i-BUS +", ("CN8", 9), "5V", "outer column, 5th hole", "5V"),
    (8, "#212121", "i-BUS −", ("CN7", 8), "GND", "outer column, 4th hole", "GND"),
    (9, "#8e24aa", "INT1 pad (TP7)", ("CN10", 18), "PE8 EXTI8", "outer column, 9th hole", "D42"),
]
USED = {w[3]: w for w in WIRES}

GND_PINS = {("CN8", 13), ("CN10", 5), ("CN10", 17), ("CN10", 22), ("CN10", 27),
            ("CN9", 12), ("CN9", 23)}


def board():
    rect(BX0, BY0, BX1 - BX0, BY1 - BY0, "#f4f4f2", "#9e9e9e", 12, 1.5)
    rect(872, 126, 64, 30, "#cfd8dc", "#78909c", 3)
    text(904, 118, "ST-LINK USB (cable here)", 12, "#455a64", "600", "middle")
    text(740, 176, "NUCLEO-H753ZI · top view · ST-LINK end up", 13, "#333", "600", "middle")
    text(740, 194, "pin 1 of CN7 and CN8 is at this end", 11, "#666", anchor="middle")
    # landmarks at the far end, from a photo of the board
    for x, w, lab in ((665, 60, "user USB"), (848, 92, "Ethernet")):
        rect(x, BY1 - 34, w, 46, "#cfd8dc", "#78909c", 3)
        text(x + w / 2, BY1 - 8, lab, 11, "#455a64", "600", "middle")
    for x, col, lab in ((530, "#1e88e5", "blue button"), (978, "#212121", "black button")):
        add(f'<circle cx="{x}" cy="{BY1 - 28}" r="9" fill="{col}"/>')
        text(x, BY1 - 6, lab, 10, "#555", anchor="middle")
    rect(676, ry(13), 128, 128, "#424242", "#212121", 4)
    text(740, ry(13) + 60, "STM32H753", 13, "#fff", "600", "middle")
    text(740, ry(13) + 78, "(big square chip)", 10, "#ddd", anchor="middle")

    for name, cols, left in (("CN11", CN11, True), ("CN12", CN12, False)):
        x0 = min(cols.values()) - 11
        rect(x0, ry(1) - 11, 2 * P, ROWS * P, "#fafafa", "#bdbdbd", 3)
        text(x0 if left else x0 + 2 * P, ry(1) - 18, name + ": bare holes, not used", 11, "#777",
             "600", "start" if left else "end")
        for row in range(1, ROWS + 1):
            for x in cols.values():
                add(f'<circle cx="{x}" cy="{ry(row)}" r="4.5" fill="#fff" stroke="#c9a227" '
                    f'stroke-width="2"/>')

    for name, n_rows in (("CN8", 8), ("CN7", 10), ("CN9", 15), ("CN10", 17)):
        z = ZIO[name]
        x0, y0 = z["odd"] - 11, ry(z["row1"]) - 11
        rect(x0, y0, 2 * P, n_rows * P, "#263238", "#263238", 3)
        for pin in range(1, 2 * n_rows + 1):
            x, y = zio_xy(name, pin)
            w = USED.get((name, pin))
            if w:
                add(f'<rect x="{x - 7}" y="{y - 7}" width="14" height="14" fill="{w[1]}" '
                    f'stroke="#fff" stroke-width="1.5"/>')
            else:
                fill = "#8d6e63" if (name, pin) in GND_PINS else "#000"
                add(f'<rect x="{x - 4}" y="{y - 4}" width="8" height="8" fill="{fill}" '
                    f'stroke="#90a4ae" stroke-width="1"/>')
        left = name in ("CN8", "CN9")
        tx, anc = (x0 + 2 * P + 8, "start") if left else (x0 - 8, "end")
        ty = y0 + (12 if left else 7 * P + 8 if name == "CN7" else 4 * P)
        text(tx, ty, name, 16, "#263238", "700", anc)
        text(tx, ty + 15, "not used yet" if name == "CN9" else "black socket", 11, "#263238", "600", anc)
        for w in WIRES:
            if w[3][0] == name:
                y = zio_xy(name, w[3][1])[1]
                lab = f"{w[3][1]} {w[6]}" if left else f"{w[6]} {w[3][1]}"
                text(tx, y + 4, lab, 11, "#222", "700", anc)


def badge(x, y, n, col):
    add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="10" fill="{col}" stroke="#fff" stroke-width="1.5"/>')
    fg = "#222" if col in ("#e6b800", "#9e9e9e") else "#fff"
    text(x, y + 4, str(n), 11, fg, "700", "middle")


def wire(n, col, p0, p1, via):
    pts = [p0] + via + [p1]
    d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    add(f'<path d="{d}" fill="none" stroke="#fff" stroke-width="6" stroke-linejoin="round"/>')
    add(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="3.2" stroke-linejoin="round"'
        f'{" stroke-dasharray=" + chr(34) + "7 5" + chr(34) if n in (5, 9) else ""}/>')


def device_cards():
    # Grove BMI088 (left)
    gx, gy = 40, 236
    rect(gx, gy, 300, 250, "#e3f2fd", "#1e88e5", 8, 1.5)
    text(gx + 14, gy + 26, "Grove BMI088 (6-axis IMU)", 15, "#0d47a1", "700")
    text(gx + 14, gy + 44, "I2C: accel 0x19, gyro 0x69 · runs on 3.3 V", 11, "#1565c0")
    rect(gx + 200, gy + 62, 60, 118, "#fafafa", "#757575", 3)
    text(gx + 230, gy + 196, "Grove socket", 10, "#555", anchor="middle")
    pins = []
    for i, (n, lab) in enumerate(((1, "GND"), (2, "VCC"), (3, "SDA"), (4, "SCL"))):
        y = gy + 80 + i * 26
        col = WIRES[n - 1][1]
        add(f'<rect x="{gx + 222}" y="{y - 7}" width="16" height="14" fill="{col}" stroke="#fff"/>')
        text(gx + 192, y + 4, WIRES[n - 1][2], 11, "#222", anchor="end")
        pins.append((gx + 238, y))
    text(gx + 14, gy + 214, "Back pad INT3 (gyro data-ready)", 11, "#ad1457", "600")
    text(gx + 14, gy + 232, "Back pad INT1 (accel, not used yet)", 11, "#8e24aa", "600")
    int_pin = (gx + 300, gy + 210)

    # FS-iA6B (right, low)
    rx, ryy = 1110, 560
    rect(rx, ryy, 330, 200, "#e0f2f1", "#00897b", 8, 1.5)
    text(rx + 14, ryy + 26, "FlySky FS-iA6B receiver", 15, "#004d40", "700")
    text(rx + 14, ryy + 44, "3-pin port marked i-BUS SERVO", 11, "#00695c")
    rect(rx + 24, ryy + 62, 66, 96, "#fafafa", "#757575", 3)
    rpins = []
    for i, n in enumerate((6, 7, 8)):
        y = ryy + 80 + i * 28
        col = WIRES[n - 1][1]
        add(f'<rect x="{rx + 34}" y="{y - 7}" width="16" height="14" fill="{col}" stroke="#fff"/>')
        text(rx + 100, y + 4, WIRES[n - 1][2], 11, "#222")
        rpins.append((rx + 34, y))
    text(rx + 14, ryy + 178, "Read the + / − / signal marks on the case;", 11, "#555")
    text(rx + 14, ryy + 192, "they set the order, not this drawing.", 11, "#555")
    return pins, int_pin, rpins


def draw_wires(gpins, int_pin, rpins):
    # 1 GND, 2 VCC -> CN8 from the left, over the bare holes
    for n, lane in ((1, 400), (2, 380)):
        x, y = zio_xy(*WIRES[n - 1][3])
        g = gpins[n - 1]
        wire(n, WIRES[n - 1][1], g, (x, y), [(lane, g[1]), (lane, y)])
        badge(425, y, n, WIRES[n - 1][1])
    # 3 SDA, 4 SCL -> CN7 over the top of the board and in from the right
    for k, (n, lane) in enumerate(((3, 96), (4, 84))):
        x, y = zio_xy(*WIRES[n - 1][3])
        g = gpins[n - 1]
        xr = 1030 + 16 * k
        wire(n, WIRES[n - 1][1], g, (x, y),
             [(360 - 20 * k, g[1]), (360 - 20 * k, lane), (xr, lane), (xr, y)])
        badge(xr, 140 + 24 * k, n, WIRES[n - 1][1])
    # 5 INT3, 9 INT1 -> CN10 (dashed), along the bottom then up the right side
    for n, dy, yb, xl, xr in ((5, 0, BY1 + 36, 372, 1066), (9, 18, BY1 + 52, 354, 1046)):
        x, y = zio_xy(*WIRES[n - 1][3])
        yp = int_pin[1] + dy
        wire(n, WIRES[n - 1][1], (int_pin[0], yp), (x, y), [(xl, yp), (xl, yb), (xr, yb), (xr, y)])
        badge(xr, y + 44, n, WIRES[n - 1][1])
    # 6 i-BUS signal -> CN7 inner column: in between two rows, then down into the hole
    x, y = zio_xy("CN7", 11)
    p0 = rpins[0]
    wire(6, WIRES[5][1], p0, (x, y), [(1046, p0[1]), (1046, y - P / 2), (x, y - P / 2)])
    badge(1046, y + 14, 6, WIRES[5][1])
    # 8 GND -> CN7-8
    x, y = zio_xy("CN7", 8)
    p0 = rpins[2]
    wire(8, WIRES[7][1], p0, (x, y), [(1084, p0[1]), (1084, y)])
    badge(1084, y + 14, 8, WIRES[7][1])
    # 7 + -> CN8-9 (5V): across the bottom to the left sockets
    x, y = zio_xy("CN8", 9)
    p0 = rpins[1]
    yb7 = BY1 + 18
    wire(7, WIRES[6][1], p0, (x, y), [(1098, p0[1]), (1098, yb7), (452, yb7), (452, y)])
    badge(452, y + 44, 7, WIRES[6][1])


def table():
    x0, y0 = 40, 1138
    text(x0, y0, "Wire list", 16, "#222", "700")
    heads = ("#", "From", "Socket pin", "Where to count (from the ST-LINK end)", "Signal")
    xs = (x0, x0 + 26, x0 + 128, x0 + 205, x0 + 418)
    for xh, h in zip(xs, heads):
        text(xh, y0 + 24, h, 11, "#555", "700")
    for i, (n, col, lab, (hdr, pin), sig, count, name) in enumerate(WIRES):
        y = y0 + 46 + i * 22
        badge(xs[0] + 8, y - 4, n, col)
        dev = "Grove " if n in (1, 2, 3, 4, 5, 9) else "RX "
        text(xs[1], y, dev + lab.split(" (")[0], 11)
        text(xs[2], y, f"{hdr}-{pin}", 11, "#222", "700")
        text(xs[3], y, f"{hdr}, {count}" + (f" ({name})" if name != sig else ""), 11)
        text(xs[4], y, sig, 11)


def notes():
    x0, y0 = 630, 1138
    rect(x0 - 10, y0 - 22, 440, 252, "#fffde7", "#f9a825", 6, 1.2)
    lines = [
        ("Before you start", True),
        ("1. USB unplugged while wiring.", False),
        ("2. Nucleo end: MALE Dupont, pushed into the black sockets.", False),
        ("   Leave the bare gold holes beside them empty.", False),
        ("3. Count holes from the ST-LINK end of each socket.", False),
        ("   Outer column = the one nearer the board edge.", False),
        ("4. Check your count with a meter (continuity, USB unplugged).", False),
        ("   These beep to the USB connector shell (GND):", False),
        ("   CN8 outer 6th and 7th, CN7 outer 4th, CN10 outer 11th.", False),
        ("   CN8 outer 4th (3V3) and 5th (5V) do not.", False),
        ("5. IMU VCC goes to 3V3, never to 5V.", False),
        ("6. Plug in USB. The log should show 'bmi088: ok' and,", False),
        ("   with the transmitter on, rc ~140/s.", False),
    ]
    for i, (s, b) in enumerate(lines):
        text(x0, y0 + i * 17.5, s, 12 if b else 11, "#5d4037", "700" if b else "normal")


def legend():
    x0, y0 = 1100, 1138
    text(x0, y0, "Key", 13, "#222", "700")
    items = [
        ('<rect x="{x}" y="{y}" width="14" height="14" fill="#c62828" stroke="#fff"/>', "socket hole to use (wire colour)"),
        ('<rect x="{x}" y="{y}" width="9" height="9" fill="#8d6e63"/>', "other GND holes (for the meter check)"),
        ('<rect x="{x}" y="{y}" width="9" height="9" fill="#000"/>', "unused socket hole"),
        ('<circle cx="{cx}" cy="{cy}" r="4.5" fill="#fff" stroke="#c9a227" stroke-width="2"/>', "bare plated hole: leave empty"),
    ]
    for i, (shape, lab) in enumerate(items):
        y = y0 + 14 + i * 22
        add(shape.format(x=x0 + 2, y=y, cx=x0 + 8, cy=y + 7))
        text(x0 + 26, y + 11, lab, 11)
    text(x0, y0 + 112, "Dashed wires 5 and 9: optional for now.", 11, "#ad1457")
    text(x0, y0 + 130, "Full rig (baro, GPS, bus board): d1_rig_wiring.svg", 11, "#555")
    text(x0, y0 + 148, "Pins: ST UM2407 rev 6, figure 16, tables 18, 19, 21.", 11, "#555")


add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    f'font-family="Segoe UI, Helvetica, Arial, sans-serif">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(40, 44, "D1 stage 1 wiring: Grove BMI088 + FS-iA6B receiver → NUCLEO-H753ZI", 22, "#111", "700")
text(40, 68, "Seven wires, plus two optional. Everything plugs into the black sockets. No motors, no ESC. Everything runs from the ST-LINK USB.",
     13, "#444")
board()
g, ip, r = device_cards()
draw_wires(g, ip, r)
table()
notes()
legend()
add("</svg>")
OUT.write_text("\n".join(svg), encoding="utf-8")
print("wrote", OUT)

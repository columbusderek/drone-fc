"""Draw the D1 stage-1 wiring sheet: Grove BMI088 + FS-iA6B to the NUCLEO-H753ZI
(docs/d1_stage1_wiring.svg).

Usage: python tools/stage1_wiring.py

Header pin assignments: ST UM2407 rev 6, table 22 (ST morpho CN11/CN12) and tables 18/19 with
figure 16 (ST Zio CN7/CN8). Physical rows: pin 1 at the ST-LINK end; on CN11 the odd pins are
the outer row, on CN12 the even pins are the outer row; each Zio connector sits inside its
morpho header and repeats the morpho row next to it (CN8 = CN11 even rows 5-12, CN7 even
column = CN12 odd rows 2-11). MCU pins match the rev A pin map (hw/pinmap.csv).
Nothing here connects an ESC or motors.
"""
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).resolve().parent.parent / "docs" / "d1_stage1_wiring.svg"
W, H = 1480, 1120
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
ROWS = 23               # rows drawn (pins 1..46)
BX0, BX1 = 470, 1010    # board outline
BY0, BY1 = 150, Y1 + ROWS * P + 22

# Column x positions. CN11: odd = outer (left). CN12: even = outer (right).
CN11 = {"odd": 500, "even": 500 + P}
CN12 = {"odd": 980 - P, "even": 980}
# Zio sockets inside the morpho headers. CN8 odd (power) column is its outer one; CN7 even
# (Arduino D15, D14, AREF, GND, D13..) column is its outer one.
CN8 = {"odd": 566, "even": 566 + P, "row1": 5}     # CN8 row 1 lines up with CN11 row 5
CN7 = {"odd": 892, "even": 892 + P, "row1": 2}     # CN7 row 1 lines up with CN12 row 2


def ry(row):
    return Y1 + (row - 1) * P


def morpho_xy(hdr, pin):
    cols = CN11 if hdr == "CN11" else CN12
    return cols["odd" if pin % 2 else "even"], ry((pin + 1) // 2)


def zio_xy(hdr, pin):
    z = CN8 if hdr == "CN8" else CN7
    return z["odd" if pin % 2 else "even"], ry(z["row1"] + (pin + 1) // 2 - 1)


# ---- wires -------------------------------------------------------------------------------
# n, colour, label at the device, morpho pin, signal, Zio alternative
WIRES = [
    (1, "#212121", "GND (black)", ("CN11", 20), "GND", "CN8-11 GND"),
    (2, "#d32f2f", "VCC (red)", ("CN11", 16), "3V3", "CN8-7 3V3"),
    (3, "#9e9e9e", "SDA (white)", ("CN12", 5), "PB9 I2C1_SDA", "CN7-4 D14"),
    (4, "#e6b800", "SCL (yellow)", ("CN12", 3), "PB8 I2C1_SCL", "CN7-2 D15"),
    (5, "#c2185b", "INT3 pad (TP9)", ("CN12", 44), "PE7 EXTI7", "—  (morpho only)"),
    (6, "#00838f", "i-BUS signal", ("CN12", 19), "PC7 USART6_RX", "CN7-11 D21"),
    (7, "#d32f2f", "i-BUS +", ("CN11", 18), "5V", "CN8-9 5V"),
    (8, "#212121", "i-BUS −", ("CN12", 20), "GND", "CN7-8 GND"),
]
USED = {w[3]: w for w in WIRES}

GND_PINS = {("CN11", 8), ("CN11", 19), ("CN11", 20), ("CN11", 22), ("CN12", 9), ("CN12", 20)}


def board():
    rect(BX0, BY0, BX1 - BX0, BY1 - BY0, "#f4f4f2", "#9e9e9e", 12, 1.5)
    rect(708, 126, 64, 30, "#cfd8dc", "#78909c", 3)
    text(740, 118, "ST-LINK USB (cable here)", 12, "#455a64", "600", "middle")
    text(740, 176, "NUCLEO-H753ZI · top view · ST-LINK end up", 13, "#333", "600", "middle")
    text(740, 194, "pin 1 of every header is at this end", 11, "#666", anchor="middle")
    # board continues
    text(740, BY1 - 8, "… board continues (rows 24-35, Ethernet / user USB end) …", 11, "#888",
         anchor="middle")

    for name, cols, outer_left in (("CN11", CN11, True), ("CN12", CN12, False)):
        x0 = min(cols.values()) - 11
        rect(x0, ry(1) - 11, 2 * P, ROWS * P, "#263238", "#263238", 3)
        if outer_left:
            text(x0, ry(1) - 18, name + " (morpho, male pins)", 12, "#263238", "700")
        else:
            text(x0 + 2 * P, ry(1) - 18, name + " (morpho, male pins)", 12, "#263238", "700", "end")
        for row in range(1, ROWS + 1):
            for parity in ("odd", "even"):
                pin = 2 * row - 1 if parity == "odd" else 2 * row
                x, y = cols[parity], ry(row)
                key = (name, pin)
                if key in USED:
                    col = USED[key][1]
                    add(f'<rect x="{x - 7}" y="{y - 7}" width="14" height="14" fill="{col}" '
                        f'stroke="#fff" stroke-width="1.5"/>')
                else:
                    fill = "#8d6e63" if key in GND_PINS else "#bdbdbd"
                    add(f'<rect x="{x - 4}" y="{y - 4}" width="8" height="8" fill="{fill}"/>')
            # row numbers on the inner side
            lo, hi = 2 * row - 1, 2 * row
            if outer_left:
                text(cols["even"] + 15, ry(row) + 4, f"{lo}·{hi}", 9, "#777")
            else:
                text(cols["odd"] - 15, ry(row) + 4, f"{lo}·{hi}", 9, "#777", anchor="end")
        # outer-side labels: odd/even row note
        if outer_left:
            text(cols["odd"] - 14, ry(ROWS) + 30, "odd pins = outer row", 10, "#555", anchor="start")
        else:
            text(cols["even"] + 14, ry(ROWS) + 30, "even pins = outer row", 10, "#555", anchor="end")

    for name, z, n_rows, used in (("CN8", CN8, 8, {7: 2, 9: 7, 11: 1}),
                                  ("CN7", CN7, 10, {2: 4, 4: 3, 8: 8, 11: 6})):
        x0 = z["odd"] - 11
        y0 = ry(z["row1"]) - 11
        rect(x0, y0, 2 * P, n_rows * P, "#37474f", "#37474f", 3)
        text(x0 + P, y0 + n_rows * P + 16, name + " (Zio, sockets)", 11, "#37474f", "700",
             "middle")
        for row in range(1, n_rows + 1):
            for parity, pin in (("odd", 2 * row - 1), ("even", 2 * row)):
                x, y = z[parity], ry(z["row1"] + row - 1)
                if pin in used:
                    col = WIRES[used[pin] - 1][1]
                    add(f'<rect x="{x - 6}" y="{y - 6}" width="12" height="12" fill="none" '
                        f'stroke="{col}" stroke-width="3"/>')
                else:
                    add(f'<rect x="{x - 4}" y="{y - 4}" width="8" height="8" fill="#111" '
                        f'stroke="#90a4ae" stroke-width="1"/>')
    # Zio key labels (silkscreen names)
    for pin, lab in ((7, "3V3"), (9, "5V"), (11, "GND")):
        x, y = zio_xy("CN8", pin)
        text(x + 2 * P + 2, y + 4, f"{pin} {lab}", 9, "#37474f")
    for pin, lab in ((2, "D15"), (4, "D14"), (8, "GND"), (11, "D21")):
        x, y = zio_xy("CN7", pin)
        anchor_x = CN7["odd"] - 14
        text(anchor_x, y + 4, f"{lab} {pin}", 9, "#37474f", anchor="end")


def badge(x, y, n, col):
    add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="10" fill="{col}" stroke="#fff" stroke-width="1.5"/>')
    fg = "#222" if col in ("#e6b800", "#9e9e9e") else "#fff"
    text(x, y + 4, str(n), 11, fg, "700", "middle")


def wire(n, col, p0, p1, via):
    pts = [p0] + via + [p1]
    d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    add(f'<path d="{d}" fill="none" stroke="#fff" stroke-width="6" stroke-linejoin="round"/>')
    add(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="3.2" stroke-linejoin="round"'
        f'{" stroke-dasharray=" + chr(34) + "7 5" + chr(34) if n == 5 else ""}/>')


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
    text(gx + 14, gy + 214, "Back: INT3 pad TP9 (gyro data-ready).", 11, "#ad1457", "600")
    text(gx + 14, gy + 230, "Optional now: the firmware uses a timer", 11, "#555")
    text(gx + 14, gy + 244, "until this wire is soldered.", 11, "#555")
    int_pin = (gx + 300, gy + 214)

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
    top = 104
    # 1 GND -> CN11-20 (left side, short)
    x, y = morpho_xy("CN11", 20)
    wire(1, WIRES[0][1], gpins[0], (x, y), [(400, gpins[0][1]), (400, y), (x - 22, y)])
    badge(420, y, 1, WIRES[0][1])
    # 2 VCC -> CN11-16
    x, y = morpho_xy("CN11", 16)
    wire(2, WIRES[1][1], gpins[1], (x, y), [(380, gpins[1][1]), (380, y), (x - 22, y)])
    badge(420, y, 2, WIRES[1][1])
    # 3 SDA, 4 SCL -> CN12-5 / CN12-3 over the top of the board
    for k, (pin, lane, idx) in enumerate(((5, 96, 2), (3, 84, 3))):
        x, y = morpho_xy("CN12", pin)
        gy = gpins[idx][1]
        xr = 1030 + 14 * k
        wire(idx + 1, WIRES[idx][1], gpins[idx], (x, y),
             [(360 - 20 * k, gy), (360 - 20 * k, lane), (xr, lane), (xr, y), (x + 8, y)])
        badge(xr, y - 12 if k else y + 12, idx + 1, WIRES[idx][1])
    # 5 INT3 -> CN12-44 (dashed, optional), along the bottom then up the right side
    x, y = morpho_xy("CN12", 44)
    yb = BY1 + 36
    wire(5, WIRES[4][1], int_pin, (x, y), [(int_pin[0] + 30, int_pin[1]),
                                          (int_pin[0] + 30, yb), (1070, yb), (1070, y), (x + 8, y)])
    badge(1070, y - 16, 5, WIRES[4][1])
    # 6 i-BUS signal -> CN12-19, 8 GND -> CN12-20
    for n, pin, xl in ((6, 19, 1056), (8, 20, 1084)):
        x, y = morpho_xy("CN12", pin)
        p0 = rpins[n - 6]
        wire(n, WIRES[n - 1][1], p0, (x, y), [(xl, p0[1]), (xl, y), (x + 8, y)])
        badge(xl, y - 13 if n == 6 else y + 13, n, WIRES[n - 1][1])
    # 7 + -> CN11-18 (5V): across the bottom to the left header
    x, y = morpho_xy("CN11", 18)
    p0 = rpins[1]
    yb7 = BY1 + 18
    wire(7, WIRES[6][1], p0, (x, y), [(1098, p0[1]), (1098, yb7), (440, yb7), (440, y), (x - 22, y)])
    badge(440, y + 14, 7, WIRES[6][1])


def table():
    x0, y0 = 40, 830
    text(x0, y0, "Wire list", 16, "#222", "700")
    heads = ("#", "From", "To (morpho pin)", "Signal", "or Zio socket")
    xs = (x0, x0 + 26, x0 + 170, x0 + 280, x0 + 400)
    for xh, h in zip(xs, heads):
        text(xh, y0 + 24, h, 11, "#555", "700")
    for i, (n, col, lab, (hdr, pin), sig, zio) in enumerate(WIRES):
        y = y0 + 46 + i * 21
        badge(xs[0] + 8, y - 4, n, col)
        dev = "Grove " if n <= 5 else "RX "
        text(xs[1], y, dev + lab.split(" (")[0], 11)
        text(xs[2], y, f"{hdr}-{pin}", 11, "#222", "700")
        text(xs[3], y, sig, 11)
        text(xs[4], y, zio, 11, "#37474f")


def notes():
    x0, y0 = 580, 830
    rect(x0 - 10, y0 - 22, 450, 236, "#fffde7", "#f9a825", 6, 1.2)
    lines = [
        ("Before you start", True),
        ("1. USB unplugged while wiring.", False),
        ("2. Count pins from the ST-LINK end: row 1 = pins 1 and 2.", False),
        ("   CN11 (left edge): odd pins on the outer row.", False),
        ("   CN12 (right edge): even pins on the outer row.", False),
        ("3. Check your count with a meter (continuity, USB unplugged):", False),
        ("   CN11-20 and CN12-20 beep to the USB connector shell (GND);", False),
        ("   CN11-16 and CN11-18 do not.", False),
        ("4. Female Dupont ends go on the morpho pins; male ends", False),
        ("   go in the Zio sockets. Either column of the list works.", False),
        ("5. No bus board needed yet: one I2C device.", False),
        ("6. Plug in USB. The log should show 'bmi088: ok' and,", False),
        ("   with the transmitter on, rc ~140/s.", False),
    ]
    for i, (s, b) in enumerate(lines):
        text(x0, y0 + i * 16.5, s, 12 if b else 11, "#5d4037", "700" if b else "normal")


def legend():
    x0, y0 = 1080, 830
    text(x0, y0, "Key", 13, "#222", "700")
    items = [
        ('<rect x="{x}" y="{y}" width="14" height="14" fill="#c62828" stroke="#fff"/>', "used morpho pin (wire colour)"),
        ('<rect x="{x}" y="{y}" width="12" height="12" fill="none" stroke="#c62828" stroke-width="3"/>', "same signal on a Zio socket"),
        ('<rect x="{x}" y="{y}" width="8" height="8" fill="#8d6e63"/>', "other GND pins (for the meter check)"),
        ('<rect x="{x}" y="{y}" width="8" height="8" fill="#bdbdbd"/>', "unused pin"),
    ]
    for i, (shape, lab) in enumerate(items):
        y = y0 + 14 + i * 22
        add(shape.format(x=x0 + 2, y=y))
        text(x0 + 26, y + 11, lab, 11)
    text(x0, y0 + 112, "Dashed wire 5: optional for now.", 11, "#ad1457")
    text(x0, y0 + 130, "Full rig (baro, GPS, bus board): d1_rig_wiring.svg", 11, "#555")
    text(x0, y0 + 148, "Pins: ST UM2407 rev 6, tables 18, 19, 22.", 11, "#555")


add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    f'font-family="Segoe UI, Helvetica, Arial, sans-serif">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(40, 44, "D1 stage 1 wiring: Grove BMI088 + FS-iA6B receiver → NUCLEO-H753ZI", 22, "#111", "700")
text(40, 68, "Seven wires, plus one optional. No motors, no ESC. Everything runs from the ST-LINK USB.",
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

"""Draw the FS-iA6B pinout and its three wires to the NUCLEO-H753ZI
(docs/d1_receiver_pinout.svg).

Usage: python tools/receiver_pinout.py

Port positions: FlySky FS-iA6B user manual (2024-03-27), receiver overview drawing.
Pin spacing and plug keying: cad/flysky ia6b.stp.
Not in the manual: the order of signal / + / - in the ports. Derek checked the i-BUS SERVO port on
the real receiver with a meter (2026-12-13) and it is as drawn. Where the drawing came from: + in the middle is the
servo-plug convention; signal at the outer end of i-BUS SERVO comes from one Arduino example
(github.com/mckirkus/iBusFlySkyIA6B). The sheet tells the reader to check with a meter.
"""
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).resolve().parent.parent / "docs" / "d1_receiver_pinout.svg"
W, H = 1400, 1010
SIG, POS, NEG = "#00838f", "#d32f2f", "#212121"
svg = []
add = svg.append


def text(x, y, s, size=12, fill="#222", weight="normal", anchor="start"):
    add(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" font-weight="{weight}" '
        f'text-anchor="{anchor}">{escape(s)}</text>')


def rect(x, y, w, h, fill, stroke="#9e9e9e", rx=4, sw=1.2, dash=""):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
        f'stroke="{stroke}" stroke-width="{sw}"{d}/>')


def pin(x, y, col, lab, big=False):
    r = 14 if big else 10
    add(f'<rect x="{x - r}" y="{y - r}" width="{2 * r}" height="{2 * r}" rx="3" fill="{col}" '
        f'stroke="#fff" stroke-width="1.5"/>')
    text(x, y + (6 if big else 4), lab, 17 if big else 12, "#fff", "700", "middle")


def wire(col, pts):
    d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    for c, w in (("#fff", 8), (col, 4)):
        add(f'<path d="{d}" fill="none" stroke="{c}" stroke-width="{w}" stroke-linejoin="round"/>')


# ---- receiver, pin end, label side up (mm -> px, 20 px/mm) -------------------------------
K, FX, FY = 20, 70, 350


def f(mx, my):
    return FX + mx * K, FY + my * K


PX = [5.5 + 2.54 * i for i in range(7)]            # main block columns, left to right
IB = [5.5, 8.04, 10.58, 15.66, 18.2, 20.74]        # i-BUS pins, left to right


def receiver():
    text(FX, 168, "FS-iA6B, looking straight at the pins, label side UP", 16, "#004d40", "700")
    text(FX, 188, "B/VCC is then on the right and CH1 on the left", 12, "#555")
    rect(FX, FY, 26.2 * K, 15 * K, "#eceff1", "#455a64", 8, 2)
    text(FX + 8, FY + 17, "label side", 11, "#607d8b")
    rect(*f(3.4, 1.05), 19.4 * K, 3.2 * K, "#37474f", "#263238", 3)       # i-BUS well
    rect(*f(12.6, 1.05), 0.9 * K, 2.2 * K, "#eceff1", "#eceff1", 2)      # divider
    rect(*f(3.8, 5.4), 18.6 * K, 8.4 * K, "#37474f", "#263238", 3)       # main block well
    for x in PX:                                                        # key notches
        rect(*f(x - 0.5, 4.95), 1.0 * K, 0.55 * K, "#37474f", "#37474f", 0)
    for i, x in enumerate(IB):
        cx, cy = f(x, 2.65)
        if i < 3:
            rect(cx - 8, cy - 8, 16, 16, "#78909c", "#fff", 3)
        else:
            pin(cx, cy, *((NEG, "−"), (POS, "+"), (SIG, "S"))[i - 3], big=True)
    for x in PX:
        for my, col, lab in ((6.9, SIG, "S"), (9.44, POS, "+"), (11.98, NEG, "−")):
            cx, cy = f(x, my)
            pin(cx, cy, col, lab)
    yb = FY + 15 * K
    for x, lab in zip(PX, ("CH1", "CH2", "CH3", "CH4", "CH5", "CH6", "B/VCC")):
        text(f(x, 0)[0], yb + 18, lab, 12, "#222", "700", "middle")
    text(f(5.5, 0)[0], yb + 33, "PPM", 10, "#555", anchor="middle")
    # row notes and port names
    xr = FX + 26.2 * K + 10
    text(xr, f(0, 2.4)[1], "i-BUS SERVO", 13, "#00695c", "700")
    text(xr, f(0, 2.4)[1] + 16, "(right-hand three)", 11, "#555")
    for my, lab in ((6.9, "signal row"), (9.44, "+ row"), (11.98, "− row")):
        text(xr, f(0, my)[1] + 4, lab, 12, "#333")
    text(FX - 12, f(0, 2.65)[1] + 4, "SENS", 12, "#777", "700", "end")
    ax, ay = f(8.04, 3.6)
    add(f'<path d="M {FX - 8},{f(0, 2.65)[1]} L {f(4.6, 0)[0]},{f(0, 2.65)[1]}" stroke="#777" stroke-width="1.5"/>')
    text(FX, yb + 58, "Port positions are from FlySky's manual. The i-BUS SERVO order (S / + / −)", 12, "#2e7d32", "700")
    text(FX, yb + 75, "was confirmed with a meter on our receiver, 2026-12-13. Recheck on any other unit.", 12, "#2e7d32", "700")


# ---- Nucleo sockets ---------------------------------------------------------------------
P = 24
CN8X, CN7X, CN7Y = 850, 1190, 400
CN8Y = CN7Y + 3 * P


def nucleo():
    rect(790, 330, 500, 400, "#f4f4f2", "#9e9e9e", 12, 1.5)
    text(1040, 168, "NUCLEO-H753ZI, top half, ST-LINK USB end up", 16, "#333", "700", "middle")
    text(1040, 188, "black sockets only; CN9 and CN10 are further down", 12, "#555", anchor="middle")
    used = {("CN8", 9): (POS, "+"), ("CN7", 8): (NEG, "−"), ("CN7", 11): (SIG, "S")}
    for name, x0, y0, n in (("CN8", CN8X, CN8Y, 8), ("CN7", CN7X, CN7Y, 10)):
        rect(x0 - 13, y0 - 13, 2 * P + 2, n * P + 2, "#263238", "#263238", 3)
        text(x0 + P / 2, y0 + n * P + 8, name, 15, "#263238", "700", "middle")
        for q in range(1, 2 * n + 1):
            x, y = x0 + (0 if q % 2 else P), y0 + ((q + 1) // 2 - 1) * P
            if (name, q) in used:
                pin(x, y, *used[(name, q)])
            else:
                rect(x - 4, y - 4, 8, 8, "#000", "#90a4ae", 0, 1)
    text(CN8X + P + 22, CN8Y + 4 * P + 4, "CN8-9 (5V)", 13, POS, "700")
    text(CN8X + P + 22, CN8Y + 4 * P + 20, "outer column, 5th hole", 11, "#444")
    text(CN7X - 24, CN7Y + 3 * P - 4, "CN7-8 (GND)", 13, NEG, "700", "end")
    text(CN7X - 24, CN7Y + 3 * P + 12, "outer column, 4th hole", 11, "#444", anchor="end")
    text(CN7X - 24, CN7Y + 5 * P + 24, "CN7-11 (D21)", 13, SIG, "700", "end")
    text(CN7X - 24, CN7Y + 5 * P + 40, "INNER column, 6th hole", 11, "#444", anchor="end")


def wires():
    (xn, y), (xp, _), (xs, _) = (f(m, 2.65) for m in IB[3:])
    top = y - 14
    wire(POS, [(xp, top), (xp, 300), (750, 300), (750, CN8Y + 4 * P), (CN8X - 10, CN8Y + 4 * P)])
    wire(SIG, [(xs, top), (xs, 272), (1010, 272), (1010, CN7Y + 5 * P), (CN7X - 10, CN7Y + 5 * P)])
    wire(NEG, [(xn, top), (xn, 244), (1320, 244), (1320, CN7Y + 3 * P), (CN7X + P + 10, CN7Y + 3 * P)])
    text(640, 294, "+   5 V", 12, POS, "700")
    text(640, 266, "signal   i-BUS, 115200", 12, SIG, "700")
    text(640, 238, "−   GND", 12, NEG, "700")


def locator():
    x0, y0 = 70, 800
    text(x0, y0 - 12, "Where the pins are (label up, from above)", 13, "#222", "700")
    rect(x0 + 50, y0, 250, 138, "#eceff1", "#455a64", 6, 1.8)
    for dy in (28, 110):
        add(f'<path d="M {x0 + 50},{y0 + dy} h -50" stroke="#455a64" stroke-width="4"/>')
    text(x0, y0 + 74, "antennas", 10, "#555")
    rect(x0 + 62, y0 + 12, 150, 114, "#fff", "#90a4ae", 4, 1)
    text(x0 + 137, y0 + 74, "FS-iA6B", 14, "#37474f", "700", "middle")
    for i, lab in enumerate(("B/VCC", "CH6", "CH5", "CH4", "CH3", "CH2", "PPM/CH1")):
        text(x0 + 294, y0 + 18 + i * 18, lab, 10, "#222", anchor="end")
    rect(x0 + 219, y0 + 8, 13, 52, SIG, SIG, 2)
    rect(x0 + 219, y0 + 78, 13, 52, "#90a4ae", "#90a4ae", 2)
    text(x0 + 312, y0 + 38, "← look at this end", 12, "#222", "700")
    text(x0 + 312, y0 + 60, "teal: i-BUS SERVO (use this)", 11, SIG, "700")
    text(x0 + 312, y0 + 78, "grey: i-BUS SENS (don't use)", 11, "#777")


def meter():
    x0, y0 = 640, 800
    rect(x0 - 14, y0 - 30, 720, 196, "#fffde7", "#f9a825", 6, 1.2)
    lines = [
        ("Meter check before any power (continuity, nothing plugged in)", True),
        ("1. + : the middle SERVO pin beeps to the middle pin of CH2 and CH3.", False),
        ("2. − : the inner SERVO pin (toward SENS) beeps to the bottom-row pins of CH2 and CH3.", False),
        ("3. S : the outermost SERVO pin (B/VCC end) beeps to neither of the other two.", False),
        ("If S and − come out swapped, trust the meter and swap those two wires.", False),
        ("If the middle pin isn't +, stop: don't power it.", False),
        ("Wire with USB unplugged. Male-female jumpers: female on the receiver, male in the Nucleo.", False),
        ("The label must say FS-iA6B. The plain FS-iA6 has no i-BUS port.", False),
    ]
    for i, (s, b) in enumerate(lines):
        text(x0, y0 - 8 + i * 22, s, 13.5 if b else 12.5, "#5d4037", "700" if b else "normal")


add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    f'font-family="Segoe UI, Helvetica, Arial, sans-serif">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(40, 50, "FlySky FS-iA6B receiver: pinout and wiring to the Nucleo", 24, "#111", "700")
text(40, 76, "Three wires from the i-BUS SERVO port. S = signal. No motors, no ESC.", 14, "#444")
receiver()
nucleo()
wires()
locator()
meter()
text(40, 992, "Sources: FlySky FS-iA6B manual (2024) for ports; ST UM2407 rev 6 tables 18 and 19 for the Nucleo. "
     "Not to scale. Made by tools/receiver_pinout.py.", 11, "#777")
add("</svg>")
OUT.write_text("\n".join(svg) + "\n", encoding="utf-8", newline="\n")
print("wrote", OUT)

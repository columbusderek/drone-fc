"""Labels the 3D views: python make_frame.py first, then this (from PowerShell: it needs matplotlib).

Each label is tied to a point on the part (x forward, y left, z up, mm, as in frame.scad and camera.scad) and
projected with the same camera OpenSCAD used. Writes out/labelled_above.png and out/labelled_below.png.
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from make_frame import OUT, VIEWS

W, H, FOV = 1300, 900, 22.5            # make_frame.py's picture size; OpenSCAD's vertical field of view

ABOVE = [
    ("GPS and compass", (-57, 0, 99)), ("GPS mast", (-57, -6, 60)), ("Receiver", (-108, -13, 15)),
    ("Receiver antennas", (-170, 23, 19)), ("Flight controller on the ESC\n(stack, simplified)", (-8, 0, 29.6)),
    ("Jetson: heatsink and fan", (99, 2, 70)), ("Jetson: carrier board", (112, -44, 41.8)),
    ("Jetson: power jack (left)", (45, 43, 52)), ("Jetson: USB, Ethernet", (47, -10, 57)), ("Camera HAT (under the Jetson)", (72, -32.5, 25)),
    ("Pico", (131, -14, 25)), ("Remote ID (space reserved)", (-20, -13.5, 66)), ("Tilt motor in its cradle", (161, 6, 40)), ("Worm wheel", (184, 8, 52)),
    ("Camera tube (tilts)", (184, -14, 48)), ("Right camera", (201, -80, 58)), ("Left camera", (201, 72, 60)),
    ("Camera deck", (148, -46, 18.2)), ("Soft mounts (4)", (77, -40.7, 9)), ("Body plates", (60, -42, 1.6)),
    ("Battery (underneath)", (-32.2, -14, -44)), ("Arm, 1/2\" square tube", (60, -88, 0)), ("Motor, 2806.5", (85, -160, 24)),
    ("Propeller, 7\"", (85, -249, 28)), ("Spring leg", (66, -108, -58)),
]
BELOW = [
    ("Battery", (-85, -10, -58.8)), ("Downward sensor\n(height and ground motion)", (120, -6.5, -34)), ("Bottom body plate", (75, -36, -14.3)),
    ("Spring leg", (62, -98, -52)), ("Rubber foot", (73, -127, -75)), ("Arm, 1/2\" square tube", (68, -113, -12.7)),
    ("Motor pad, welded to the arm", (85, -160, 0)), ("Soft mounts (4)", (155, -24, 9)), ("Camera deck", (126, -49, 17)),
    ("Right camera", (196, -90, 30)), ("Left camera", (202, 62, 24)), ("Tilt motor and worm", (177, 10, 23)),
    ("Leg and arm bolts", (41.3, -40, -18)), ("Propeller, 7\"", (3, -194, 25)),
]
POWER = [
    ("12 V regulator\n(for the Jetson)", (84, 14, -0.1)), ("5 V supply\n(for the flight controller)", (78, -15, -4.7)), ("Input capacitor", (57, 11, -2.7)),
    ("Flight controller on the ESC", (0, 0, 29.6)), ("Bottom body plate", (135, -36, -12.7)), ("Rear arm", (-46, -32, 0)), ("Front arm", (55, -78, 0)),
]


def project(p, cam):
    """Pixel of a model point for OpenSCAD's --camera=eye,centre."""
    v = [float(c) for c in cam.split(",")]
    eye, mid = v[:3], v[3:]
    f = [m - e for m, e in zip(mid, eye)]
    n = math.sqrt(sum(c * c for c in f))
    f = [c / n for c in f]
    r = [f[1], -f[0], 0.0]
    n = math.hypot(*r[:2])
    r = [c / n for c in r]
    u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]
    d = [a - b for a, b in zip(p, eye)]
    dot = lambda a, b: sum(x * y for x, y in zip(a, b))
    s = H / 2 / math.tan(math.radians(FOV / 2)) / dot(d, f)
    return W / 2 + s * dot(d, r), H / 2 - s * dot(d, u)


def spread(ys, gap, lo, hi):
    """Move sorted label heights apart so they do not overlap."""
    ys = [min(max(y, lo), hi) for y in ys]
    for _ in range(500):
        for i in range(len(ys) - 1):
            if ys[i + 1] - ys[i] < gap:
                mid = (ys[i] + ys[i + 1]) / 2
                ys[i], ys[i + 1] = mid - gap / 2, mid + gap / 2
        shift = max(lo - ys[0], 0) or min(hi - ys[-1], 0)
        ys = [y + shift for y in ys]
    return ys


def crosses(a, b, c, d):
    """True if segments a-b and c-d cross."""
    side = lambda p, q, t: (q[0] - p[0]) * (t[1] - p[1]) - (q[1] - p[1]) * (t[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def label(view, parts, title, name):
    img = plt.imread(os.path.join(OUT, view + ".png"))
    side = 330
    fig = plt.figure(figsize=((W + 2 * side) / 100, (H + 60) / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, extent=(0, W, H, 0))
    ax.set(xlim=(-side, W + side), ylim=(H + 5, -55))
    ax.axis("off")
    fig.patch.set_facecolor("#f8f8f8")
    ax.text(W / 2, -30, title, ha="center", va="center", fontsize=17, weight="bold", color="#111827")
    pts = sorted(((t, project(p, VIEWS[view][1])) for t, p in parts), key=lambda q: q[1][0])
    half = len(pts) // 2
    for left, group in ((True, pts[:half]), (False, pts[half:])):
        group = sorted(group, key=lambda q: q[1][1])
        lx = -20 if left else W + 20
        ys = spread([q[1][1] for q in group], 58, 30, H - 40)
        for _ in range(50):                                        # swap labels until no two lines cross
            for i in range(len(group)):
                for j in range(i + 1, len(group)):
                    if crosses((lx, ys[i]), group[i][1], (lx, ys[j]), group[j][1]):
                        group[i], group[j] = group[j], group[i]
        for (t, (x, y)), ly in zip(group, ys):
            ax.plot([lx, x], [ly, y], color="#dc2626", lw=1.3, zorder=3)
            ax.plot(x, y, "o", ms=6, mfc="#dc2626", mec="white", mew=1, zorder=4)
            ax.text(lx - 6 if left else lx + 6, ly, t, ha="right" if left else "left", va="center", fontsize=13, color="#111827", zorder=5)
    fig.savefig(os.path.join(OUT, name))


if __name__ == "__main__":
    label("whole", ABOVE, "Drone from above, front to the lower right", "labelled_above.png")
    label("below", BELOW, "Drone from below", "labelled_below.png")
    label("power", POWER, "Power parts: top plate and camera section taken off", "labelled_power.png")

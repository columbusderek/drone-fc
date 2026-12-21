"""Frame layout check, to scale: camera view, prop clearances, centre of mass, ribbon length.

x forward, y right, z up, mm. x, y from the middle of the FC/ESC stack, z = 0 at the top of the arms.
Values marked ESTIMATE are to be replaced by measurements (battery, motors, Jetson, HAT, heights).

Chosen arrangement: the Jetson sits just in front of the FC with the HAT underneath it, the cameras
are out front, and all three share one stiff plate on the damping balls. Only the Jetson's power and
data wires cross the soft mount; the camera ribbons do not. The camera beam turns on a pivot from
straight down to straight up (locked by a screw at first; motor, driven by the Pico, later).

Run: python layout.py   -> prints the checks, writes layout.png next to this file.
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

R = 88.9                            # 7 in prop
F_PX, W_PX, H_PX = 915, 1280, 800   # calibrated B0266 head, unrectified
TX, TY = W_PX / 2 / F_PX, H_PX / 2 / F_PX
BASE = 150.0                        # stereo baseline (the calibrated head)
BEAM_HALF, BEAM_T = 98.0, 16.0      # shortest beam that holds two 40 mm camera boards; depth with lenses
JET = (100.0, 79.0)                 # dev kit carrier: across, front to back
HAT = (65.0, 56.0)                  # CamArray HAT lying flat: across, front to back
FC = (40.0, 60.0)
BATT = (42.5, 137.5, 39.5)          # measured 2026-12-20: across, front to back, height (laid flat)

# heights above the arms
ARM_T, PLATE = 5.0, 2.0
BALL_H = 15.0                       # ESTIMATE: damping balls under load
DECK_Z = BALL_H                     # underside of the vision plate
DECK_T = 3.0
HAT_Z = DECK_Z + DECK_T + 5         # HAT underside
JET_Z = DECK_Z + DECK_T + 20        # carrier underside: room for the HAT and its plugs
JET_TOP = JET_Z + 1.6 + 25          # ESTIMATE: module, heatsink and fan
CAM_Z = DECK_Z + DECK_T + 20        # camera centre, 40 mm boards standing on the plate
SWING_R = math.hypot(BEAM_T / 2, 20)  # beam (40 mm tall) turning about its own centre
TILT_G = 30                         # ESTIMATE: tilt motor, angle sensor, bracket
# Motor 2806.5 1300KV, figures from the user (2026-12-20)
MOTOR_D, MOTOR_H, MOTOR_G = 34.5, 21.0, 55   # measured: bell diameter, flange to bell top (33 to shaft tip - 12 shaft), weight (spec)
MOTOR_HOLES = 19.0                  # "19 x 19": 4 x M3 on a 19 mm CIRCLE (opposite holes 19 apart, neighbours 13.4)
PROP_HUB = 8.0                      # ESTIMATE: prop hub thickness
PROP_Z = MOTOR_H + PROP_HUB / 2     # the prop sits on top of the bell
STACK_TOP = 30.0                    # ESTIMATE: ESC + FC on grommets

# front motor x, y; rear motor x, y; lens front x; Jetson centre x; HAT centre x
LAYOUTS = {
    "firmware placeholder": (100, 145, -120, 100, 150, 76.5, 125),
    "first proposal": (85, 160, -120, 105, 185, 111.5, 160),
    "chosen": (85, 160, -120, 105, 199, 79.5, 79.5),
}


def props_in_view(fx, fy, cx, tilt):
    """True if any point of a front prop lies inside either camera's picture."""
    c, s = math.cos(math.radians(tilt)), math.sin(math.radians(tilt))
    for cam_y in (-BASE / 2, BASE / 2):
        for side in (-1, 1):
            for k in range(0, 360, 2):
                for r in (R, R * 0.8, R * 0.6, R * 0.3):
                    a = math.radians(k)
                    dx, dy = fx + r * math.cos(a) - cx, side * fy + r * math.sin(a) - cam_y
                    dz = PROP_Z - CAM_Z
                    fwd, up = dx * c + dz * s, -dx * s + dz * c
                    if fwd > 0 and abs(dy) < TX * fwd and abs(up) < TY * fwd:
                        return True
    return False


def gap(px, py, xc, length, half):
    """Prop tip to a box centred on the x axis, seen from above."""
    dx, dy = max(abs(px - xc) - length / 2, 0), max(py - half, 0)
    return math.hypot(dx, dy) - R


def masses(p):
    fx, fy, rx, ry, cx, jx, hx = p
    return [("Jetson", 175, jx), ("HAT", 30, hx), ("cameras, beam, plate, dampers", 65, cx - 10),
            ("tilt motor", TILT_G if hx == jx else 0, cx - BEAM_T / 2),
            ("front motors + props", 2 * MOTOR_G + 20, fx), ("rear motors + props", 2 * MOTOR_G + 20, rx), ("frame", 160, -5),
            ("ESC + FC", 33.5, 0), ("GPS", 15, -95), ("receiver", 15, -70), ("12 V regulator", 10, -45),
            ("wiring", 50, -50)]


def check(name, p):
    fx, fy, rx, ry, cx, jx, hx = p
    print(f"\n{name}: front ({fx}, +-{fy}), rear ({rx}, +-{ry}), lens x {cx}, Jetson x {jx}, HAT x {hx}")
    print("  props in the picture, tilt -90 to 90 in 10s:", any(props_in_view(fx, fy, cx, t) for t in range(-90, 91, 10)))
    print(f"  gaps: Jetson to FC {jx - JET[1] / 2 - FC[1] / 2:.0f}, Jetson to front prop {gap(fx, fy, jx, JET[1], JET[0] / 2):.0f}, "
          f"Jetson to rear prop {gap(rx, ry, jx, JET[1], JET[0] / 2):.0f}, beam to front prop {gap(fx, fy, cx - BEAM_T / 2, BEAM_T, BEAM_HALF):.0f}, "
          f"battery to rear prop, from above {ry - BATT[0] / 2 - R:.0f}")
    sweep = PROP_Z - 4, PROP_Z + 4
    print(f"  heights: props {sweep[0]:.0f}..{sweep[1]:.0f}, HAT {HAT_Z:.0f}..{HAT_Z + 10:.0f}, Jetson from {JET_Z:.0f}, lens {CAM_Z:.0f}, battery top {-ARM_T - PLATE:.0f}")
    print(f"  prop to prop: front {2 * fy - 2 * R:.0f}, rear {2 * ry - 2 * R:.0f}, front to rear {math.hypot(fx - rx, fy - ry) - 2 * R:.0f}")
    total = BATT_G + sum(m[1] for m in masses(p))
    mid = (fx + rx) / 2
    batt = (mid * total - sum(m[1] * m[2] for m in masses(p))) / BATT_G
    print(f"  mass {total:.0f} g, motor middle x {mid:.1f}, battery centre for balance x {batt:.0f}")
    if hx == jx:
        ax_x = cx - BEAM_T / 2
        print(f"  tilting beam: pivot x {ax_x:.0f}, swing radius {SWING_R:.1f}, swing to front prop {gap(fx, fy, ax_x, 2 * SWING_R, BEAM_HALF):.0f}")
        lens_z = CAM_Z - BEAM_T / 2
        for what, x, z in (("plate", ax_x - SWING_R - 3, DECK_Z), ("frame nose", block_x(p) + 50, -ARM_T - PLATE), ("front legs", 82, -70)):
            print(f"    looking straight down, {what} is {math.degrees(math.atan2(ax_x - x, lens_z - z)):.0f} deg behind centre (picture edge 24)")
        run = (cx - BEAM_T) - (hx + HAT[1] / 2)
        print(f"  camera ribbon: {BASE / 2:.0f} across + {run:.0f} back + 15 down + 30 folds + 30 tilt slack = {BASE / 2 + run + 75:.0f}")
        block = [(175, jx), (30, hx), (65, cx - 10), (TILT_G, ax_x)]
        print(f"  vision block {sum(m for m, _ in block)} g, its centre x {block_x(p):.0f} (centre the damping balls here)")
    return batt


BATT_G = 504                         # measured


def block_x(p):
    return (175 * p[5] + 30 * p[6] + 65 * (p[4] - 10) + TILT_G * (p[4] - BEAM_T / 2)) / (270 + TILT_G)


def draw(p, batt):
    fx, fy, rx, ry, cx, jx, hx = p
    balls = [block_x(p) - 40, block_x(p) + 40]
    fig, (ax, sd) = plt.subplots(2, 1, figsize=(9, 13.6), dpi=100, height_ratios=[2.15, 1])

    # top view: forward is up
    for s in (-1, 1):
        y0 = s * BASE / 2
        ax.add_patch(Polygon([(y0, cx), (y0 - 300 * TX, cx + 300), (y0 + 300 * TX, cx + 300)], fc="#60a5fa", alpha=0.16))
    for x, y, lab in ((fx, fy, "M0"), (fx, -fy, "M3"), (rx, ry, "M1"), (rx, -ry, "M2")):
        ax.plot([0.12 * y, y], [0.12 * x, x], color="#4b5563", lw=10, solid_capstyle="round", zorder=2)
        ax.add_patch(Circle((y, x), R, fc="#f3f4f6", ec="#9ca3af", ls="--", alpha=0.55, zorder=1))
        ax.add_patch(Circle((y, x), MOTOR_D / 2, fc="#1f2937", zorder=3))
        ax.text(y, x, lab, color="w", ha="center", va="center", fontsize=9, zorder=4)

    def box(xc, length, width, fc, ec, z, ls="-", fill=True):
        ax.add_patch(Rectangle((-width / 2, xc - length / 2), width, length, fc=fc if fill else "none", ec=ec, ls=ls, lw=1.5, zorder=z))
    box(batt, BATT[1], BATT[0], "#fde68a", "#b45309", 3, "--")
    ax.text(0, batt - 30, "battery\n(below)", ha="center", va="center", fontsize=9, zorder=4)
    box(0, FC[1], FC[0], "#a7f3d0", "#047857", 5)
    ax.text(0, 6, "FC on\nESC", ha="center", va="center", fontsize=9, zorder=6)
    deck0 = jx - JET[1] / 2
    deck1 = cx - BEAM_T / 2 - SWING_R - 3
    box((deck0 + deck1) / 2, deck1 - deck0, 76, "#e5e7eb", "#6b7280", 4)
    box(jx, JET[1], JET[0], "#dbeafe", "#1d4ed8", 5)
    box(hx, HAT[1], HAT[0], "none", "#4338ca", 6, "--", False)
    ax.text(0, jx, "Jetson\n(HAT under it,\ndashed)", ha="center", va="center", fontsize=9, zorder=7)
    box(cx - BEAM_T / 2, BEAM_T, 2 * BEAM_HALF, "#93c5fd", "#1e3a8a", 6)
    ax.text(0, cx - BEAM_T / 2, "tilting camera beam, 150 mm apart", ha="center", va="center", fontsize=9, zorder=7)
    ax.text(0, (jx + JET[1] / 2 + cx - BEAM_T) / 2, "one soft-mounted plate", ha="center", va="center", fontsize=8, zorder=7)
    for s in (-1, 1):
        ax.plot([s * BASE / 2, s * 46, s * 30], [cx - BEAM_T, jx + JET[1] / 2 + 10, hx + HAT[1] / 2], color="#ea580c", lw=3, zorder=4.5)
    ax.text(80, 155, "camera\nribbons", color="#c2410c", fontsize=8, va="center", ha="left", zorder=8)
    ax.plot(0, (fx + rx) / 2, marker="+", ms=15, mew=2.5, color="#dc2626", zorder=9)
    ax.text(26, (fx + rx) / 2 - 1, "balance point", color="#dc2626", fontsize=9, va="center", zorder=9)
    ax.text(0, cx + 125, "seen by the cameras (70° each)", ha="center", color="#1d4ed8", fontsize=10)
    ax.set(xlim=(-270, 270), ylim=(-225, 335), aspect="equal", xlabel="mm, right", ylabel="mm, forward",
           title="7-inch deadcat, chosen layout: top view, to scale")
    ax.grid(alpha=0.25)

    # side view: forward is to the right
    def sbox(x0, x1, z0, z1, fc, ec, text="", z=3, ls="-", fs=8):
        sd.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, fc=fc, ec=ec, lw=1.3, zorder=z, ls=ls))
        sd.text((x0 + x1) / 2, (z0 + z1) / 2, text, ha="center", va="center", fontsize=fs, zorder=z + 1)
    sd.add_patch(Polygon([(cx, CAM_Z), (cx + 85, CAM_Z - 85 * TY), (cx + 85, CAM_Z + 85 * TY)], fc="#60a5fa", alpha=0.22))
    for x in (fx, rx):
        sd.plot([x - R, x + R], [PROP_Z, PROP_Z], color="#9ca3af", ls="--", lw=2, zorder=1)
        sbox(x - MOTOR_D / 2, x + MOTOR_D / 2, 0, MOTOR_H, "#d1d5db", "#6b7280", "rear\nmotors" if x < 0 else "", z=1.5, fs=7)
    sbox(batt - BATT[1] / 2 + 12, balls[1] + 10, -ARM_T - PLATE, 0, "#4b5563", "#374151")
    top = -ARM_T - PLATE
    sbox(batt - BATT[1] / 2, batt + BATT[1] / 2, top - BATT[2], top, "#fde68a", "#b45309", "battery", ls="--", fs=9)
    sbox(-FC[1] / 2, FC[1] / 2, 4, STACK_TOP, "#a7f3d0", "#047857", "FC on ESC")
    for b in balls:
        sd.add_patch(Circle((b, BALL_H / 2), BALL_H / 2, fc="#f9a8d4", ec="#be185d", zorder=3))
    sbox(deck0, deck1, DECK_Z, DECK_Z + DECK_T, "#9ca3af", "#4b5563", z=4)
    sbox(hx - HAT[1] / 2, hx + HAT[1] / 2, HAT_Z, HAT_Z + 10, "#c7d2fe", "#4338ca", "HAT", z=4)
    sbox(jx - JET[1] / 2, jx + JET[1] / 2, JET_Z, JET_TOP, "#dbeafe", "#1d4ed8", "Jetson and fan", z=4)
    piv = cx - BEAM_T / 2
    sd.plot([deck1 - 6, piv], [DECK_Z + DECK_T, CAM_Z], color="#4b5563", lw=4, zorder=3.5)
    sd.add_patch(Circle((piv, CAM_Z), SWING_R, fc="none", ec="#1e3a8a", ls=":", lw=1.3, zorder=5))
    sd.add_patch(Circle((piv, CAM_Z), 3, fc="#1e3a8a", zorder=6))
    for s in (-1, 1):
        z0 = CAM_Z + s * BEAM_T / 2
        sd.add_patch(Polygon([(piv, z0), (piv - 70 * TY, z0 + s * 70), (piv + 70 * TY, z0 + s * 70)], fc="#60a5fa", alpha=0.10))
    sbox(cx - BEAM_T, cx, DECK_Z + DECK_T, CAM_Z + 20, "#93c5fd", "#1e3a8a", z=4)
    sd.text(cx + 12, CAM_Z + 24, "camera beam tilts\nfrom down to up", ha="left", fontsize=8)
    sd.plot([-105, -105], [0, 85], color="#6b7280", lw=3, zorder=3)
    sbox(-122, -88, 85, 95, "#fbcfe8", "#9d174d", z=4)
    sd.text(-105, 100, "GPS", ha="center", fontsize=8)
    ground = top - BATT[2] - 15
    for x in (batt - BATT[1] / 2 + 25, 70):
        sd.plot([x, x - 12 if x < 0 else x + 12], [top, ground], color="#6b7280", lw=4, zorder=2)
    sd.axhline(ground, color="#92400e", lw=1.2)
    sd.text((balls[0] + balls[1]) / 2, -15, "damping balls (pink)", fontsize=8, color="#be185d", va="center", ha="center", zorder=6)
    sd.set(xlim=(-225, 295), ylim=(ground - 8, 115), aspect="equal", xlabel="mm, forward", ylabel="mm, up",
           title="Side view, to scale (heights are estimates until measured)")
    sd.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "layout.png"))


if __name__ == "__main__":
    b = {n: check(n, p) for n, p in LAYOUTS.items()}
    draw(LAYOUTS["chosen"], b["chosen"])

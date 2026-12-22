"""Exports the main frame (frame.scad) and the camera section (camera.scad), and checks both.

Writes out/*.dxf (flat cut outlines, mm) and preview PNGs, then prints: clearance checks (each must be
empty), weights, the arm cutting list, and how stiff the arms are. Run: python make_frame.py
"""
import math
import os
import struct
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
SCAD = next(p for p in (r"C:\Program Files\OpenSCAD\openscad.com", r"C:\Program Files\OpenSCAD (Nightly)\openscad.com")
            if os.path.exists(p))
RHO = 2.70e-3                       # g/mm3, aluminium
E = 69e3                            # N/mm2
TUBE, WALL = 12.7, 1.5875           # as in frame.scad
LEG_T, LEG_W, LEG_RM, LEG_EDGE, LEG_A = 2.3, 19.0, 11.15, 41.0, math.radians(38)     # frame.scad: spring legs
MASS = 1.74                         # kg, from layout.py
LEG_FOOT, LEG_PAD, GROUND, PLATE_Z = 14.0, 4.0, -75.0, -14.3
CG_H = 70                           # balance point above the ground: battery 504 g at -37, camera section 375 g at +30
BACK, SHORT, BOLTS = 5, 12, (3, 33)
ISO_X = (77, 155)                   # frame.scad: iso_at
CUTS = {"top": (1.6, 1), "bottom": (1.6, 1), "pad": (3.175, 4), "deck": (1.6, 1), "upright": (1.6, 1), "upright_left": (1.6, 1)}     # thickness, how many
ARMS = {"front": ((30, 9), (85, 160)), "rear": ((-29, 9), (-100, 105))}   # root point, motor
CHECKS = ["pad_edge", "screw_heads", "plate_edge", "hole_overlap", "arms_meet", "spacers_arms", "props", "parts", "legs", "legs_meet", "legs_meet_rear", "leg_access", "ground", "mounts", "antennas", "power_holes", "extras"]
VCHECKS = ["swing", "props", "view", "view_self", "fixed", "deck_edge", "soft_mounts", "stops", "drive", "flow_view", "flow_fit"]
CAMERA = {"power_view", "deck", "upright", "upright_left", "cam_all", "cam_section"}
VIEWS = {   # name: (part, camera, extra)
    "whole": ("cam_all", "470,-520,430,15,0,0", []), "below": ("cam_all", "480,-560,-590,20,5,0", []),
    "top": ("frame", "0,0,1000,0,0,0", ["--projection=o"]), "side": ("cam_all", "0,-1000,10,20,0,10", ["--projection=o"]),
    "mounts": ("cam_all", "-400,-250,240,-85,0,20", []), "power": ("power_view", "300,-230,300,75,0,-5", []),
    "legs": ("cam_all", "360,-420,-330,-10,0,-30", []),
    "flow": ("cam_all", "330,-190,-250,105,0,-15", []),
    "camera_front": ("cam_section", "420,230,210,125,0,38", []), "camera_back": ("cam_section", "-10,-250,230,140,0,35", []),
    "camera_drive": ("cam_section", "95,-75,95,176,8,30", []),
    "camera_down": ("cam_section", "400,-240,130,130,0,35", ["-D", "tilt=-90"])}


def scad(src, out, *args):
    r = subprocess.run([SCAD, "--backend=manifold", "-o", out, *args, os.path.join(HERE, src)],
                       capture_output=True, text=True, timeout=100)
    return r.returncode, r.stdout + r.stderr


def polygons(dxf):
    """Area, centre x and number of outlines in an OpenSCAD DXF (one outer outline, the rest are holes)."""
    t = [x.strip() for x in open(dxf).read().split("\n")]
    outlines, kind, flags = [], None, 0
    for code, val in zip(t[::2], t[1::2]):
        if code == "0":
            kind = val
            if kind == "LWPOLYLINE":
                outlines.append([])
            elif kind in ("LINE", "ARC", "CIRCLE", "SPLINE", "POLYLINE"):
                sys.exit("unexpected DXF entity " + kind)
        elif kind == "LWPOLYLINE":
            if code == "70" and val != "1":
                sys.exit("open outline in " + dxf)
            if code == "10":
                outlines[-1].append([float(val), None])
            elif code == "20":
                outlines[-1][-1][1] = float(val)
    loops = []
    for loop in outlines:
        sides = list(zip(loop, loop[1:] + loop[:1]))
        a = sum(p[0] * q[1] - q[0] * p[1] for p, q in sides) / 2
        cx = sum((p[0] + q[0]) * (p[0] * q[1] - q[0] * p[1]) for p, q in sides) / 6
        loops.append((a, cx))
    signed = [(abs(a), cx if a > 0 else -cx) for a, cx in loops]
    signed.sort(reverse=True)
    area = signed[0][0] - sum(a for a, _ in signed[1:])
    return area, (signed[0][1] - sum(cx for _, cx in signed[1:])) / area, len(signed)


def stl_volume(path):
    tri = [float(v) for line in open(path) if "vertex" in line for v in line.split()[1:]]
    v = 0.0
    for i in range(0, len(tri), 9):
        a, b, c = tri[i:i + 3], tri[i + 3:i + 6], tri[i + 6:i + 9]
        v += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
    return abs(v)


def main():
    os.makedirs(OUT, exist_ok=True)
    jobs = {}
    with ThreadPoolExecutor(8) as pool:
        for n in CUTS:
            jobs[n] = pool.submit(scad, "camera.scad" if n in CAMERA else "frame.scad", os.path.join(OUT, n + ".dxf"), "-D", f'part="{n}"')
        for src, pre, names in (("frame.scad", "chk_", CHECKS), ("camera.scad", "vchk_", VCHECKS)):
            for n in names:
                p = os.path.join(OUT, pre + n + ".stl")
                if os.path.exists(p):
                    os.remove(p)
                jobs[pre + n] = pool.submit(scad, src, p, "-D", f'part="{pre}{n}"', "--export-format=asciistl")
        for n in ("leg", "mast_base", "mast_top", "rx_cradle", "ant_holder", "rid_shelf"):
            jobs[n] = pool.submit(scad, "frame.scad", os.path.join(OUT, n + ".stl"), "-D", f'part="{n}"', "--export-format=asciistl")
        for n in ("must_clash_up", "must_clash_down", "must_clash_flow", "must_clash_soft"):
            jobs[n] = pool.submit(scad, "camera.scad", os.path.join(OUT, n + ".stl"), "-D", f'part="{n}"', "--export-format=asciistl")
        for n, (what, cam, extra) in VIEWS.items():
            jobs["view_" + n] = pool.submit(scad, "camera.scad" if what in CAMERA else "frame.scad", os.path.join(OUT, n + ".png"),
                                            "-D", f'part="{what}"', "--render=true", "--imgsize=1300,900", "--camera=" + cam,
                                            "--colorscheme=Tomorrow", *extra)
    ok = True
    for n, j in jobs.items():
        code, err = j.result()
        bad = [l for l in err.splitlines() if "WARNING" in l or "ERROR" in l]
        empty = "empty" in err.lower()
        if n.startswith(("chk_", "vchk_")):
            p = os.path.join(OUT, n + ".stl")
            v = stl_volume(p) if os.path.exists(p) else 0.0
            good = v < 0.05 and (empty or os.path.exists(p))   # empty, or only touching faces
            ok &= good
            print(f"  {'ok  ' if good else 'FAIL'} {n.replace('vchk_', 'camera section: ').replace('chk_', '')}" + ("" if good else f"  {v:.2f} mm3  {err[-300:]}"))
            if os.path.exists(p):
                os.remove(p)
        elif n.startswith("must_clash"):                             # these must overlap, or the checks prove nothing
            seat = os.path.join(OUT, n + ".stl")
            v = stl_volume(seat) if code == 0 and os.path.exists(seat) else 0.0
            ok &= v > 0.05
            print(f"  {'ok  ' if v > 0.05 else 'FAIL'} must clash, and does: {n[11:]} ({v:.1f} mm3 overlap)")
            if os.path.exists(seat):
                os.remove(seat)
        elif code or bad:
            ok = False
            print("  FAIL", n, bad or err[-300:])

    total, moment, pad_g = 0.0, 0.0, 0.0
    for n, (t, k) in CUTS.items():
        a, cx, loops = polygons(os.path.join(OUT, n + ".dxf"))
        g = a * t * RHO
        print(f"  {n}: {g:.1f} g{' each' if k > 1 else ''}, {loops - 1} holes")
        if n == "pad":
            pad_g = g
        elif n == "deck":
            deck_g = g
        elif n == "upright":
            up_g = g + 26 * 18 * t * RHO                            # and its foot
        elif n != "upright_left":
            total += g
            moment += g * cx
    area, inertia = TUBE ** 2 - (TUBE - 2 * WALL) ** 2, (TUBE ** 4 - (TUBE - 2 * WALL) ** 4) / 12
    for name, (r, m) in ARMS.items():
        L = math.hypot(m[0] - r[0], m[1] - r[1])
        cut, ux = L - SHORT + BACK, (m[0] - r[0]) / L
        g = cut * area * RHO
        total += 2 * (g + pad_g)
        moment += 2 * (g * (r[0] + ux * (cut / 2 - BACK)) + pad_g * (m[0] - 6 * ux))
        print(f"  {name} arm: cut 2 tubes {cut:.1f} mm long; holes {BOLTS[0] + BACK} and {BOLTS[1] + BACK} mm from the body end; "
              f"pad's motor centre {SHORT} mm past the other end; {g + pad_g:.0f} g with its pad")
        free = L - 41                                               # beyond the plates' edge
        d = free ** 3 / 3 / E / inertia
        tip = 0.065 + pad_g / 1000 + 0.24 * free * area * RHO / 1000
        print(f"    {25 * d:.2f} mm up at full thrust (25 N), first bending about {math.sqrt(1000 / d / tip) / 2 / math.pi:.0f} Hz with perfectly stiff joints")
    print(f"  aluminium {total:.0f} g; with about 30 g of screws, spacers and sleeves {total + 30:.0f} g, centre at x {moment / total:.0f}")
    tube_g = math.pi * (12.7 - 0.89) * 0.89 * 190 * RHO
    vision = [("Jetson", 175, 80), ("HAT", 16, 79), ("deck", deck_g, 105), ("uprights", 2 * up_g, 164), ("tube", tube_g, 184),
              ("cameras 2 x 10 g and printed mounts", 38, 200), ("motor with encoder, worm, wheel, spring, bushes, collars (estimate)", 41, 173),
              ("Pico and motor driver (estimate)", 8, 127), ("standoffs, screws (estimate)", 14, 105)]
    vg = sum(g for _, g, _ in vision)
    print("  camera section: " + ", ".join(f"{n} {g:.0f}" for n, g, _ in vision))
    print(f"  camera section {vg:.0f} g, centre at x {sum(g * x for _, g, x in vision) / vg:.0f}; middle of the four soft mounts x {sum(ISO_X) / 2:.0f}")
    vx = sum(g * x for _, g, x in vision) / vg
    front = vg * (vx - ISO_X[0]) / (ISO_X[1] - ISO_X[0]) / 2
    print(f"  each rear soft mount carries {vg / 2 - front:.0f} g, each front one {front:.0f} g (gel bush S: 50 to 188 g each)")
    drop = PLATE_Z - LEG_T - GROUND - LEG_PAD
    run = (drop - 2 * LEG_RM * (1 - math.cos(LEG_A))) / math.sin(LEG_A)
    foot = LEG_EDGE + 2 * LEG_RM * math.sin(LEG_A) + run * math.cos(LEG_A) + LEG_FOOT / 2
    b1 = LEG_EDGE - BOLTS[0] + LEG_W / 2
    b2 = b1 + LEG_RM * LEG_A + run
    end = b2 + LEG_RM * LEG_A + LEG_FOOT
    leg_g = stl_volume(os.path.join(OUT, "leg.stl")) * RHO
    print(f"  leg: cut 4 strips {LEG_W:.0f} x {end:.1f} mm; from the inner end: holes {LEG_W / 2:.1f}, {LEG_W / 2 + 30:.1f} and {end - LEG_FOOT / 2:.1f}; "
          f"bends start at {b1:.1f} (down) and {b2:.1f} (back), {math.degrees(LEG_A):.0f} deg each; {leg_g:.1f} g")
    print(f"  four legs with pads and longer bolts about {4 * (leg_g + 2):.0f} g")
    # spring: vertical force at the pad, strip held at the plate's edge; energy integral along the strip
    lever, inert, flex = foot - LEG_EDGE, LEG_W * LEG_T ** 3 / 12, 0.0
    n = 400
    for k in range(n):
        u = (k + 0.5) / n * (end - LEG_FOOT / 2 - b1)              # along the strip from the plate's edge
        a = LEG_RM * LEG_A
        x = (LEG_RM * math.sin(u / LEG_RM) if u < a else LEG_RM * math.sin(LEG_A) + (u - a) * math.cos(LEG_A) if u < a + run
             else lever - LEG_FOOT / 2 - LEG_RM * math.sin(max(0, 2 * a + run - u) / LEG_RM) if u < 2 * a + run else lever - LEG_FOOT / 2 + u - 2 * a - run)
        flex += (lever - x) ** 2 * (end - LEG_FOOT / 2 - b1) / n
    k_leg = 69000 * inert / flex
    f_yield = 275 * LEG_W * LEG_T ** 2 / 6 / lever
    print(f"  leg spring {k_leg:.1f} N/mm; starts to bend for good at {f_yield:.0f} N ({f_yield / k_leg:.0f} mm)")
    # energy: M v^2 / 2 + M g x = n k x^2 / 2, with n legs sharing the landing
    k_m, w = k_leg * 1000, MASS * 9.81
    for v in (0.5, 1.0, 1.5):
        x = (w + math.sqrt(w * w + 4 * k_m * MASS * v * v)) / (4 * k_m)
        print(f"    four legs at {v} m/s: gives {1000 * x:.1f} mm, {4 * k_m * x / w:.0f} g, stress {k_m * x / f_yield * 275:.0f} of 275 MPa")
    x = f_yield / k_m
    lim = [math.sqrt(max(0, n * k_m * x * x / MASS - 2 * 9.81 * x)) for n in (4, 2, 1)]
    print(f"    stays elastic up to {lim[0]:.2f} m/s on four legs, {lim[1]:.2f} on two, {lim[2]:.2f} on one")
    contact = [[r[i] + (m[i] - r[i]) * foot / math.hypot(m[0] - r[0], m[1] - r[1]) for i in (0, 1)] for r, m in ARMS.values()]
    (fx, fy), (rx, ry) = contact
    side = abs((fx - rx) * -ry - (rx + 7.5) * -(fy - ry)) / math.hypot(fx - rx, fy - ry)
    print(f"  feet at x {fx:.0f}, y +-{fy:.0f} and x {rx:.0f}, y +-{ry:.0f}; balance point {CG_H} mm up; tips over at "
          f"{math.degrees(math.atan2(fx + 7.5, CG_H)):.0f} deg forward, {math.degrees(math.atan2(-7.5 - rx, CG_H)):.0f} back, {math.degrees(math.atan2(side, CG_H)):.0f} sideways")
    print(f"  the battery's tail touches when leaning back {math.degrees(math.atan2(16, rx + 101 + 137.5 / 2)):.0f} deg")
    pm = {n: stl_volume(os.path.join(OUT, n + ".stl")) * 1.27e-3 for n in ("mast_base", "mast_top", "rx_cradle", "ant_holder", "rid_shelf")}
    tube_l = 85 - 1.6 - 5
    tube_g = math.pi * (12.7 - 0.89) * 0.89 * tube_l * RHO
    print("  mounts, printed solid in PETG: " + ", ".join(f"{n} {g:.1f} g" for n, g in pm.items()) + f"; mast tube {tube_l:.1f} mm, {tube_g:.1f} g")
    print("ALL CHECKS OK" if ok else "SOMETHING FAILED")


if __name__ == "__main__":
    main()

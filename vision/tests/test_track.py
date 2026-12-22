"""Stereo cube pose (plan Step 4): synthetic checks against a known pose."""
import json
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np

from p6v import geom
from p6v.cube import CubeSpec
from p6v.track import CubeTracker, StereoRig, _outward, repeatability

ROOT = Path(__file__).resolve().parents[1]
S = CubeSpec()


def real_rig(zero_dist=False):
    # a fixed calibration (the 2026-12-05 one), so rendered results do not move when the live file is refreshed
    cal = json.loads((ROOT / 'configs' / 'stereo_calibration_2026-12-05.json').read_text())
    rig = StereoRig.from_calibration(cal)
    if zero_dist:
        rig.d_l, rig.d_r = np.zeros(5), np.zeros(5)
    return rig


def cube_pose(dist=0.7, rx=25, ry=-35, rz=10, x=0.03, y=-0.02):
    """Cube in front of the left camera, turned so that two or three faces show."""
    return geom.make_T(geom.rot_xyz(*np.radians([rx, ry, rz])), [x, y, dist])


def render(spec, K, T_cam_target, size=(1280, 800), label_m=0.046, px=460, ss=4):
    """Grey image of the cube's labelled faces (planar homographies, no lens distortion), drawn at
    ss x the resolution and area-averaged down like a sensor (a direct warp aliases ~1 px)."""
    K = np.asarray(K, float).copy()
    K[:2] *= ss
    K[:2, 2] += (ss - 1) / 2                                   # pixel centres stay at integer coords
    full, size = size, (size[0] * ss, size[1] * ss)
    img = np.full((size[1], size[0]), 90, np.uint8)
    corners = spec.corners()
    d = spec.dictionary_obj()
    faces = []
    for mid, c in corners.items():
        n = _outward(c)
        centre = geom.apply(T_cam_target, c).mean(0)
        if (T_cam_target[:3, :3] @ n) @ centre >= 0:          # facing away
            continue
        faces.append((np.linalg.norm(centre), mid, c))
    for _, mid, c in sorted(faces, reverse=True):              # far faces first
        s = label_m / spec.marker_m
        cen = c.mean(0)
        lab = cen + (c - cen) * s                              # label corners
        mk = int(round(px * spec.marker_m / label_m))        # 400 px = exactly 40 mm of 46
        m = cv2.aruco.generateImageMarker(d, mid, mk)
        b = (px - mk) // 2
        tile = cv2.copyMakeBorder(m, b, px - mk - b, b, px - mk - b, cv2.BORDER_CONSTANT, value=235)
        dst = geom.project(K, np.zeros(5), T_cam_target, lab).astype(np.float32)
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [px, 0], [px, px], [0, px]]), dst)
        warped = cv2.warpPerspective(tile, H, size, flags=cv2.INTER_LINEAR, borderValue=0)
        mask = cv2.warpPerspective(np.full((px, px), 255, np.uint8), H, size, flags=cv2.INTER_NEAREST)
        img[mask > 0] = warped[mask > 0]
    return cv2.resize(img, full, interpolation=cv2.INTER_AREA)


def drawn_markers():
    """Search setting for drawn cubes: OpenCV 4.8 keeps one of several marker outlines that are close together, and
    on these sharp pictures takes neighbouring faces for one marker.  Real pictures do better with its default
    (2026-12-13, 435 pairs: 0.02 finds 6 markers more and 21 fewer), so this is for the tests only."""
    make = cv2.aruco.DetectorParameters

    def params():
        p = make()
        p.minMarkerDistanceRate = 0.02
        return p
    return mock.patch.object(cv2.aruco, 'DetectorParameters', params)


class Track(unittest.TestCase):
    def test_kabsch_and_refine_exact_points(self):
        """Corners projected through the real lenses, with 0.05 px noise: pose within ~0.05 mm / 0.15 deg at 0.7 m (more at 1 m)."""
        rig = real_rig()
        tr = CubeTracker(S, rig)
        rng = np.random.default_rng(3)
        for k, T in enumerate([cube_pose(), cube_pose(0.5, -20, 40, 0, -0.05, 0.03), cube_pose(1.0, 10, 0, 45)]):
            C = S.corners()
            dl, dr = {}, {}
            for i, c in C.items():
                n = _outward(c)
                for Tc, d, K, dist in ((T, dl, rig.K_l, rig.d_l), (rig.T_rl @ T, dr, rig.K_r, rig.d_r)):
                    cen = geom.apply(Tc, c).mean(0)
                    if -(Tc[:3, :3] @ n) @ cen / np.linalg.norm(cen) > 0.2:
                        d[i] = geom.project(K, dist, Tc, c) + rng.normal(0, 0.05, (4, 2))
            p = tr.estimate(None, None, dets=(dl, dr))
            self.assertTrue(p.ok, p.reason)
            err = np.linalg.norm(p.T_left_target[:3, 3] - T[:3, 3]) * 1000
            rot = np.degrees(geom.rotation_angle(p.T_left_target[:3, :3].T @ T[:3, :3]))
            self.assertLess(err, 0.05 * (T[2, 3] / 0.7) ** 2 + 0.03, k)   # stereo depth noise grows as Z^2
            self.assertLess(rot, 0.12 * T[2, 3] / 0.7 + 0.03, k)
            self.assertLess(p.rms_px, 0.1)

    def test_single_eye_falls_back_to_pnp(self):
        rig = real_rig()
        tr = CubeTracker(S, rig, allow_mono=True)
        T = cube_pose()
        dl = {i: geom.project(rig.K_l, rig.d_l, T, c) for i, c in S.corners().items() if i in (0, 3)}
        p = tr.estimate(None, None, dets=(dl, {}))
        self.assertTrue(p.ok)
        self.assertEqual(p.method, 'mono')
        self.assertFalse(CubeTracker(S, rig).estimate(None, None, dets=(dl, {})).ok)     # default: refused
        self.assertLess(np.linalg.norm(p.T_left_target[:3, 3] - T[:3, 3]) * 1000, 0.5)

    @drawn_markers()
    def test_rendered_images(self):
        """Detection + estimation on rendered images of both eyes (lens distortion off)."""
        rig = real_rig(zero_dist=True)
        tr = CubeTracker(S, rig)
        for T in (cube_pose(), cube_pose(0.55, -30, 30, 20, -0.04, 0.02), cube_pose(0.8, -10, -50, 5)):
            L = render(S, rig.K_l, T)
            R = render(S, rig.K_r, rig.T_rl @ T)
            p = tr.estimate(L, R)
            self.assertTrue(p.ok, p.reason)
            self.assertGreaterEqual(len(p.ids_l), 2)
            err = np.linalg.norm(p.T_left_target[:3, 3] - T[:3, 3]) * 1000
            self.assertLess(err, 0.3, p.summary())
            self.assertLess(np.degrees(geom.rotation_angle(p.T_left_target[:3, :3].T @ T[:3, :3])), 0.3)
            self.assertLess(p.rms_px, 0.5)

    def test_measured_labels(self):
        """Labels off their drawn place: found from synthetic views, and used by the tracker."""
        from tools.calibrate_cube import fit, moved, residuals
        rig, spec = real_rig(), CubeSpec()
        nominal = spec.nominal_corners()
        rng = np.random.default_rng(5)
        truth = moved(nominal, np.c_[rng.normal(0, np.radians(.4), (5, 3)), rng.normal(0, .0003, (5, 3))])
        views, dets = [], []
        for _ in range(120):
            T = cube_pose(rng.uniform(.45, .6), *rng.uniform(-180, 180, 3))
            d = []
            for Tc, K, dist in ((T, rig.K_l, rig.d_l), (rig.T_rl @ T, rig.K_r, rig.d_r)):
                e = {}
                for i, c in truth.items():
                    cen = geom.apply(Tc, c).mean(0)
                    if -(Tc[:3, :3] @ _outward(c)) @ cen / np.linalg.norm(cen) > .25:
                        e[i] = geom.project(K, dist, Tc, c) + rng.normal(0, .05, (4, 2))
                d.append(e)
            g = set(d[0]) & set(d[1])
            if len(g) >= 2:
                views.append(dict(l={i: d[0][i] for i in g}, r={i: d[1][i] for i in g}))
                dets.append(d)
        self.assertGreater(len(views), 30)
        tr = CubeTracker(spec, rig)
        before = np.median(residuals(tr, nominal, views))
        best = moved(nominal, fit(tr, nominal, views))
        self.assertLess(np.median(residuals(tr, best, views)), .1)
        self.assertGreater(before, .3)
        spec = CubeSpec(measured_corners_m={str(i): c.tolist() for i, c in best.items()})
        tr = CubeTracker(spec, rig)
        self.assertGreater(tr.joint_gate_px, 1.0)
        p = tr.estimate(None, None, dets=dets[0])
        self.assertTrue(p.ok)
        self.assertGreaterEqual(len(p.ids_l), 2)

    def test_no_markers(self):
        tr = CubeTracker(S, real_rig())
        img = np.full((800, 1280), 100, np.uint8)
        self.assertFalse(tr.estimate(img, img).ok)

    def test_repeatability(self):
        class P:
            ok = True
        ps = []
        rng = np.random.default_rng(0)
        for _ in range(200):
            p = P()
            p.T_left_target = geom.make_T(t=np.array([0.1, 0, 0.7]) + rng.normal(0, 1e-4, 3))
            ps.append(p)
        r = repeatability(ps)
        self.assertEqual(r['n'], 200)
        self.assertTrue(all(0.08 < s < 0.12 for s in r['sd_mm']))
        self.assertLess(r['sd_rot_deg'], 1e-9)


if __name__ == '__main__':
    unittest.main()

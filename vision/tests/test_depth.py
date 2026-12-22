"""Stereo depth (plan Step 7) on drawn textured walls seen through the real calibration.  Needs the Jetson (VPI)."""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np

from p6v import core, depth, geom
from p6v.board import BoardSpec, Detector
from p6v.synth import BoardScene, Camera

ROOT = Path(__file__).resolve().parents[1]
CAL = json.loads((ROOT / 'configs' / 'stereo_calibration.json').read_text())
CAMS = [Camera(np.array(CAL[e]['K'], float), np.ravel(CAL[e]['dist']).astype(float), tuple(CAL['image_size']))
        for e in ('left', 'right')]
T_RL = np.array(CAL['T_right_left'], float)


def texture(seed=0, n=2048):
    """Random speckle with detail at several sizes, 8-bit range."""
    rng = np.random.default_rng(seed)
    t = sum(cv2.resize(rng.normal(0, 1, (n // k, n // k)).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)
            for k in (2, 4, 8, 16))
    return np.clip(120 + 28 * t, 0, 255).astype(np.float32)


def draw(walls, tex, noise=2.0, seed=0, ss=2):
    """Both eyes' pictures of textured planes [(normal, offset) in the left camera frame, or with a size limit
    (normal, offset, half_size, centre)]; nearest wall wins.  Texture size follows the distance.  Each plane gets its
    own part of the texture: with the same part, two parallel planes look identical from the left eye, and where the
    right eye sees the far one the near one can truly be matched as the far one (found 2026-12-22)."""
    out, rng = [], np.random.default_rng(seed)
    for cam, T in zip(CAMS, (np.eye(4), T_RL)):
        rays = cam.rays(ss)
        d = np.dstack([rays, np.ones(rays.shape[:2], np.float32)]).astype(np.float64)
        o = geom.inv(T)[:3, 3]                                  # eye and rays in the left frame
        d = d @ T[:3, :3]
        best = np.full(d.shape[:2], np.inf)
        img = np.full(d.shape[:2], 90, np.float32)
        for k, wall in enumerate(walls):
            own = np.roll(tex, (977 * k, 1409 * k), (0, 1))
            n, c = np.array(wall[0], float), wall[1]
            s = (c - n @ o) / (d @ n)
            X = o + s[..., None] * d
            a = np.cross(n, [0, 1, 0.])
            a /= np.linalg.norm(a)
            b = np.cross(n, a)
            hit = (s > 0) & (s < best)
            if len(wall) > 2:
                q = X - np.array(wall[3])
                hit &= (np.abs(q @ a) < wall[2]) & (np.abs(q @ b) < wall[2])
            ppm = 900 / abs(c)                                  # about one texture cell per picture pixel
            uv = [np.mod((X @ v) * ppm, tex.shape[0] - 1).astype(np.float32) for v in (a, b)]
            val = cv2.remap(own, uv[0], uv[1], cv2.INTER_LINEAR)
            img[hit], best[hit] = val[hit], s[hit]
        w, h = cam.size
        img = cv2.resize(cv2.GaussianBlur(img, (0, 0), 1.2), (w, h), interpolation=cv2.INTER_AREA)
        out.append(np.clip(img + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8))
    return out


def truth(sd, n, c):
    """Depth picture of plane n.p = c (left camera frame) in the rectified left frame."""
    m = sd.T_rect_left[:3, :3] @ np.array(n, float)
    v, u = np.mgrid[:sd.size[1], :sd.size[0]]
    r = np.dstack([(u - sd.K[0, 2]) / sd.K[0, 0], (v - sd.K[1, 2]) / sd.K[1, 1], np.ones(u.shape)])
    return c / (r @ m)


@unittest.skipIf(core.library_path() is None or not depth.available(), 'no C++ core with NVIDIA VPI here')
class Depth(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sd, cls.tex = depth.StereoDepth(CAL), texture()

    def test_walls_at_known_distance(self):
        for z in (.3, .5, 1., 2.):
            for tilt in (0, 30):
                n = geom.rot_xyz(0, np.radians(tilt), 0) @ [0, 0, 1.]
                Z, _ = self.sd.run(*draw([(n, z * n[2])], self.tex))
                t = truth(self.sd, n, z * n[2])
                ok = (Z > 0) & (t > .3) & (t < 3)
                seen = ok.sum() / ((t > .3) & (t < 3) & (np.arange(Z.shape[1]) > self.sd.fb / t + 5)).sum()
                err = (Z - t)[ok] / self.sd.predicted_error(t[ok], 1.0)     # in half-size pixels of disparity
                with self.subTest(z=z, tilt=tilt):
                    self.assertGreater(seen, .9)
                    self.assertLess(abs(np.median(err)), .06)
                    # Steep and close, the shift changes by a pixel every few pixels: matched less well (0.32).
                    self.assertLess(np.sqrt(np.mean(np.clip(err, -2, 2) ** 2)), .36 if (z, tilt) == (.3, 30) else depth.MATCH_PX)
                    # 0.2-1.1 % there over 5 textures and 2 calibrations; other walls under 1 %.
                    self.assertLess(np.mean(np.abs(err) > 2), .02 if (z, tilt) == (.3, 30) else .01)

    def test_box_in_front_of_a_wall(self):
        for x, z, half in ((.05, .6, .08), (-.05, .6, .08), (.05, .6, .03), (0, .4, .05), (.2, 1., .05)):
            Z, _ = self.sd.run(*draw([([0, 0, 1.], 1.5), ([0, 0, 1.], z, half, [x, 0, z])], self.tex))
            c = np.array([[x - half, -half, z], [x + half, half, z]]) @ self.sd.T_rect_left[:3, :3].T @ self.sd.K.T
            (u0, v0), (u1, v1) = np.round(c[:, :2] / c[:, 2:]).astype(int) + [[6], [-6]]     # the whole face, off its edge
            face = Z[v0:v1, u0:u1]
            with self.subTest(x=x, z=z, half=half):
                self.assertAlmostEqual(float(np.median(face)), z, delta=.004 * (z / .6) ** 2)
                self.assertGreater(np.mean(np.abs(face - z) < .03 * z), .98)
                self.assertAlmostEqual(float(np.median(Z[20:60, 400:600])), 1.5, delta=.02)

    def test_board_check_finds_the_truth_and_a_wrong_depth(self):
        for name, z in (('board', .5), ('depth_target_letter', 1.), ('depth_target_letter', 2.)):
            spec = BoardSpec.load(ROOT / 'configs' / f'{name}.json')
            w, h = spec.size_m()
            R, rng, scene = geom.rot_xyz(.1, .2, .02), np.random.default_rng(3), BoardScene(spec)
            T = geom.make_T(R, [.05, 0, z] - R @ [w / 2, h / 2, 0])
            L, Ri = [scene.view(c, t @ T, rng) for c, t in zip(CAMS, (np.eye(4), T_RL))]
            det = Detector(spec)
            got = depth.board_plane(CAL, spec, det.detect(L), det.detect(Ri))
            with self.subTest(board=name, z=z):
                self.assertIsNotNone(got)
                mid = [w / 2, h / 2, 0, 1]                      # only the distance along the normal enters the check
                # At 2 m the printed corners place the board to 3 mm rms, mean 0 (12 places, 2 calibrations): 3 sigma.
                self.assertLess(abs(R[:, 2] @ (got[0] @ mid - T @ mid)[:3]), (.6 if z == 2 else .2) * self.sd.predicted_error(z))
                Z, _ = self.sd.run(L, Ri)
                r = depth.board_check(self.sd, spec, got[0], Z)
                print(name, z, {k: round(v, 5) for k, v in r.items() if k != 'outline'})
                self.assertGreater(r['known'], .6)
                self.assertLess(r['rms_px'], depth.MATCH_PX)
                off = depth.board_check(self.sd, spec, got[0], Z * 1.01)
                self.assertAlmostEqual(off['bias_m'] - r['bias_m'], .01 * z, delta=.0015 * z)

    def test_blank_pictures_and_bad_input(self):
        blank = np.full((800, 1280), 100, np.uint8)
        Z, grey = self.sd.run(blank, blank)
        self.assertEqual(Z.shape, (400, 640))
        with self.assertRaises(ValueError):
            self.sd.run(blank[:400], blank[:400])

    def test_points_and_plane(self):
        n = geom.rot_xyz(.2, -.3, 0) @ [0, 0, -1.]
        Z = truth(self.sd, self.sd.T_rect_left[:3, :3].T @ n, -.9).astype(np.float32)
        Z += np.random.default_rng(0).normal(0, .002, Z.shape)
        Z[100:150, 100:200] = .5                                # something in front
        m, c = depth.fit_plane(self.sd.points(Z))
        self.assertLess(np.degrees(np.arccos(min(1, m @ n))), .05)
        self.assertAlmostEqual(c, -.9, delta=.0005)


if __name__ == '__main__':
    unittest.main()

"""Stereo VO prototype (plan Step 8): rendered pairs over a textured plane with known motion."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from p6v import geom
from p6v import ba
from p6v.vo import Settings, StereoVO

K = np.array([[467.5, 0, 319.5], [0, 467.5, 199.5], [0, 0, 1.]])
SIZE = (640, 400)
B = 0.15


class Plane:
    """A textured bench (z = 0, 1.2 x 1.2 m) rendered by ray casting at 2x supersampling."""

    def __init__(self, ppm=2000, seed=0):
        rng = np.random.default_rng(seed)
        n = int(1.2 * ppm)
        tex = np.zeros((n, n), np.float32)
        for sigma, amp in ((40, 60), (12, 50), (4, 40), (1.5, 30)):
            noise = cv2.resize(rng.random((n // int(sigma * 2) + 2,) * 2).astype(np.float32), (n, n),
                               interpolation=cv2.INTER_CUBIC)
            tex += amp * noise
        self.tex = cv2.GaussianBlur(tex, (0, 0), .8)
        self.ppm, self.half = ppm, 0.6
        w, h = SIZE
        u, v = np.meshgrid((np.arange(w * 2) + .5) / 2 - .5, (np.arange(h * 2) + .5) / 2 - .5)
        self.rays = np.dstack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)]).astype(np.float32)

    def view(self, T_world_cam, rng):
        R, t = T_world_cam[:3, :3], T_world_cam[:3, 3]
        d = self.rays @ R.T.astype(np.float32)                 # ray directions in the world
        s = -t[2] / d[..., 2]
        P = t + d * s[..., None]
        mx = ((P[..., 0] + self.half) * self.ppm - .5).astype(np.float32)
        my = ((P[..., 1] + self.half) * self.ppm - .5).astype(np.float32)
        hi = cv2.remap(self.tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=90)
        img = cv2.resize(hi, SIZE, interpolation=cv2.INTER_AREA) + rng.normal(0, 1.5, (SIZE[1], SIZE[0]))
        return np.clip(img, 0, 255).astype(np.uint8)


def look_down(x, y, z, yaw=0., tilt=0.):
    """Camera above the bench looking down (optical axis -z), turned by yaw about z and tilted about its x."""
    R = geom.rot_xyz(np.pi, 0, 0)                            # z down
    R = geom.rot_xyz(0, 0, yaw) @ R @ geom.rot_xyz(tilt, 0, 0)
    return geom.make_T(R, [x, y, z])


class VO(unittest.TestCase):
    def run_path(self, poses, **settings):
        plane, rng = Plane(), np.random.default_rng(1)
        vo = StereoVO(K, B, Settings(**{'min_depth_m': 0, **settings}))     # these benches are 0.3 m away
        T_rl = geom.make_T(np.eye(3), [-B, 0, 0])               # right camera sits +B along the left camera's x
        est, path = [], 0.0
        for k, T in enumerate(poses):
            L = plane.view(T, rng)
            R = plane.view(T @ geom.inv(T_rl), rng)
            f = vo.process(L, R)
            self.assertTrue(f.ok, f.note)
            est.append(f.T_world_cam)
            if k:
                path += np.linalg.norm(T[:3, 3] - poses[k - 1][:3, 3])
        T0 = poses[0]
        truth = [geom.inv(T0) @ T for T in poses]               # motion from the first frame, in its camera
        err = [np.linalg.norm(a[:3, 3] - b[:3, 3]) for a, b in zip(est, truth)]
        rot = [np.degrees(geom.rotation_angle(a[:3, :3].T @ b[:3, :3])) for a, b in zip(est, truth)]
        return np.array(err), np.array(rot), path, vo

    def test_translation_and_turn(self):
        n = 120
        poses = [look_down(.15 * np.sin(np.pi * k / n), .08 * k / n, .35 + .05 * np.sin(2 * np.pi * k / n),
                           yaw=.5 * k / n, tilt=.15 * np.sin(np.pi * k / n)) for k in range(n + 1)]
        err0, rot0, _, _ = self.run_path(poses, ba_window=0)
        err, rot, path, vo = self.run_path(poses)
        print(f'synthetic, no adjustment: end error {err0[-1] * 1000:.2f} mm, max {err0.max() * 1000:.2f} mm, '
              f'rot max {rot0.max():.3f} deg; {len(vo.kfs)} keyframes, {len(vo.ba_log)} adjustments')
        print(f'synthetic: path {path * 1000:.0f} mm, end error {err[-1] * 1000:.2f} mm '
              f'({100 * err[-1] / path:.2f} %), max {err.max() * 1000:.2f} mm, rot max {rot.max():.3f} deg')
        self.assertLess(err[-1] / path, .01)
        self.assertLess(rot.max(), .5)

    def sweep(self, n):
        return [look_down(.3 * np.sin(2 * np.pi * k / n), .1 * np.sin(np.pi * k / n), .3,
                          yaw=.3 * np.sin(2 * np.pi * k / n), tilt=.1 * np.sin(2 * np.pi * k / n)) for k in range(n + 1)]

    def test_farther_scene_with_the_distance_limit(self):
        """0.75 m away with the default 0.4 m limit on: the limit takes nothing VO needs."""
        n = 60
        poses = [look_down(.12 * np.sin(np.pi * k / n), .06 * k / n, .75, yaw=.2 * k / n) for k in range(n + 1)]
        err, rot, path, vo = self.run_path(poses, min_depth_m=Settings().min_depth_m)
        print(f'0.75 m: path {path * 1000:.0f} mm, end error {err[-1] * 1000:.2f} mm, rot max {rot.max():.3f} deg')
        self.assertLess(err[-1] / path, .01)
        self.assertLess(rot.max(), .5)

    def test_fast_sweep(self):
        """The sweep 3x faster (up to ~35 px/frame of image motion, no blur): tracking and pose hold."""
        poses = self.sweep(55)
        err, rot, path, vo = self.run_path(poses)
        err0, rot0, _, _ = self.run_path(poses, predict=False)
        print(f'fast sweep: path {path * 1000:.0f} mm, {len(vo.kfs)} keyframes, held {vo.held}; end error '
              f'{err[-1] * 1000:.2f} mm ({100 * err[-1] / path:.2f} %), rot max {rot.max():.3f} deg; '
              f'without prediction {err0[-1] * 1000:.2f} mm, rot max {rot0.max():.3f} deg')
        self.assertLess(err[-1] / path, .01)
        self.assertLess(rot.max(), .5)

    def test_long_sweep_with_keyframes(self):
        """Sweeps across the bench and back (points leave the view, so keyframes and adjustments happen)."""
        n = 160
        poses = [look_down(.3 * np.sin(2 * np.pi * k / n), .1 * np.sin(np.pi * k / n), .3,
                           yaw=.3 * np.sin(2 * np.pi * k / n), tilt=.1 * np.sin(2 * np.pi * k / n)) for k in range(n + 1)]
        err0, rot0, _, vo0 = self.run_path(poses, ba_window=0)
        err, rot, path, vo = self.run_path(poses)
        print(f'sweep: path {path * 1000:.0f} mm, {len(vo.kfs)} keyframes, {len(vo.ba_log)} adjustments; end error '
              f'{err0[-1] * 1000:.2f} mm without, {err[-1] * 1000:.2f} mm with ({100 * err[-1] / path:.2f} %); '
              f'rot max {rot0.max():.3f} / {rot.max():.3f} deg')
        self.assertGreater(len(vo.ba_log), 2)
        self.assertLess(err[-1] / path, .01)
        self.assertLess(rot.max(), .5)

    def test_still_camera_does_not_drift(self):
        poses = [look_down(0, 0, .3)] * 40
        err, rot, _, _ = self.run_path(poses)
        self.assertLess(err.max(), .0005)
        self.assertLess(rot.max(), .05)


class BundleAdjust(unittest.TestCase):
    def test_recovers_poses_and_points(self):
        rng = np.random.default_rng(3)
        X = np.column_stack([rng.uniform(-.3, .3, 400), rng.uniform(-.2, .2, 400), rng.uniform(.4, 1.2, 400)])
        T_wc = [geom.make_T(geom.rot_xyz(.02 * i, -.03 * i, .01 * i), [.03 * i, -.01 * i, .005 * i]) for i in range(6)]
        T_cw = np.array([geom.inv(T) for T in T_wc])
        kf, lm, uv, ur = [], [], [], []
        for i, T in enumerate(T_cw):
            Xc = (T[:3, :3] @ X.T).T + T[:3, 3]
            u = K[0, 0] * Xc[:, 0] / Xc[:, 2] + K[0, 2]
            v = K[1, 1] * Xc[:, 1] / Xc[:, 2] + K[1, 2]
            r = K[0, 0] * (Xc[:, 0] - B) / Xc[:, 2] + K[0, 2]
            seen = rng.random(len(X)) < .7
            for j in np.flatnonzero(seen):
                kf.append(i); lm.append(j)
                uv.append([u[j], v[j]] + rng.normal(0, .3, 2))
                ur.append(r[j] + rng.normal(0, .3) if rng.random() < .5 else np.nan)
        uv, ur = np.array(uv), np.array(ur)
        uv[::50] += 25                                                   # outliers: Huber keeps them small
        T0 = T_cw.copy()
        for i in range(1, 6):
            T0[i] = ba.exp_left(rng.normal(0, [.01, .01, .01, .01, .01, .01])) @ T0[i]
        X0 = X + rng.normal(0, .01, X.shape)
        T1, X1, err, info = ba.bundle_adjust(T0, X0, np.array(kf), np.array(lm), uv, ur, K, B, fixed=1, iters=20)
        self.assertLess(info['cost'], info['cost0'])
        for Ta, Tb in zip(T1, T_cw):
            self.assertLess(np.linalg.norm(geom.inv(Ta)[:3, 3] - geom.inv(Tb)[:3, 3]), .0015)
            self.assertLess(np.degrees(geom.rotation_angle(Ta[:3, :3] @ Tb[:3, :3].T)), .05)
        self.assertLess(np.median(np.linalg.norm(X1 - X, axis=1)), .002)


if __name__ == '__main__':
    unittest.main()

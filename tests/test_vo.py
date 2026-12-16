"""Stereo VO prototype (plan Step 8): rendered pairs over a textured plane with known motion."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from p6v import geom
from p6v.vo import StereoVO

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
    def run_path(self, poses):
        plane, rng = Plane(), np.random.default_rng(1)
        vo = StereoVO(K, B)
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
        err, rot, path, vo = self.run_path(poses)
        print(f'synthetic: path {path * 1000:.0f} mm, end error {err[-1] * 1000:.2f} mm '
              f'({100 * err[-1] / path:.2f} %), max {err.max() * 1000:.2f} mm, rot max {rot.max():.3f} deg')
        self.assertLess(err[-1] / path, .01)
        self.assertLess(rot.max(), .5)

    def test_still_camera_does_not_drift(self):
        poses = [look_down(0, 0, .3)] * 40
        err, rot, _, _ = self.run_path(poses)
        self.assertLess(err.max(), .0005)
        self.assertLess(rot.max(), .05)


if __name__ == '__main__':
    unittest.main()

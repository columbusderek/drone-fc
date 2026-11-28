"""Image-level synthetic stereo rig (Step 1 harness).

Renders a ChArUco board through two distorted pinhole cameras with known intrinsics and
extrinsics, so detection, calibration and every later algorithm can be tested against truth
before the hardware exists. Rendering is exact ray casting: for each output pixel the distorted
ray is intersected with the board plane, supersampled 2x, then blurred and noised.
"""
import json
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from . import geom
from .board import render


@dataclass
class Camera:
    K: np.ndarray
    dist: np.ndarray
    size: tuple   # (width, height)
    _rays: dict = field(default_factory=dict, repr=False)

    def rays(self, ss=2):
        """Unit-depth rays (H*ss, W*ss, 2) in normalized camera coordinates for supersampled pixels."""
        if ss not in self._rays:
            w, h = self.size
            u = (np.arange(w * ss) + .5) / ss - .5
            v = (np.arange(h * ss) + .5) / ss - .5
            uu, vv = np.meshgrid(u, v)
            pix = np.stack([uu.ravel(), vv.ravel()], 1)
            self._rays[ss] = geom.undistort_pixels(self.K, self.dist, pix).reshape(h * ss, w * ss, 2).astype(np.float32)
        return self._rays[ss]


@dataclass
class Rig:
    left: Camera
    right: Camera
    T_right_left: np.ndarray   # maps left-camera points into the right camera

    def to_json(self):
        c = lambda cam: dict(K=cam.K.tolist(), dist=cam.dist.ravel().tolist(), size=list(cam.size))
        return dict(left=c(self.left), right=c(self.right), T_right_left=self.T_right_left.tolist())


def nominal_rig(baseline_m=0.12, seed=None):
    """OV9281 pair (1280x800) with plausible M12-lens intrinsics and small assembly errors.

    Nominal values for testing only; real values come from calibration.
    """
    rng = np.random.default_rng(seed)
    def cam(fx, cx, cy, k):
        K = np.array([[fx, 0, cx], [0, fx * (1 + rng.normal(0, 1e-3)), cy], [0, 0, 1]])
        return Camera(K, np.array(k, float), (1280, 800))
    left = cam(905 + rng.normal(0, 5), 640 + rng.normal(0, 4), 400 + rng.normal(0, 4),
               [-0.29, 0.10, 2e-4, -1e-4, -0.015])
    right = cam(910 + rng.normal(0, 5), 640 + rng.normal(0, 4), 400 + rng.normal(0, 4),
                [-0.28, 0.09, -1e-4, 2e-4, -0.012])
    R = geom.rot_xyz(*np.deg2rad(rng.normal(0, .4, 3)))
    t = np.array([-baseline_m, rng.normal(0, 5e-4), rng.normal(0, 5e-4)])
    return Rig(left, right, geom.make_T(R, t))


class BoardScene:
    def __init__(self, spec, px_per_m=8000):
        self.spec = spec
        self.img, self.origin, self.ppm = render(spec, px_per_m)
        # Pre-blur the texture so the 2x-supersampled lookup does not alias at long range.
        self.img = cv2.GaussianBlur(self.img, (0, 0), 1.2).astype(np.float32)

    def view(self, cam, T_cam_board, rng, ss=2, noise=2.0, blur=0.6, background=110.0):
        rays = cam.rays(ss)
        R, t = T_cam_board[:3, :3], T_cam_board[:3, 3]
        d = np.dstack([rays, np.ones(rays.shape[:2], np.float32)])          # ray directions, z = 1
        n = R[:, 2]                                                         # board normal in camera frame
        denom = d @ n
        s = (n @ t) / np.where(np.abs(denom) < 1e-9, np.nan, denom)         # ray scale to the board plane
        P = d * s[..., None] - t                                            # camera-frame point minus t
        Pb = P @ R                                                          # board-frame coordinates (R^T P)
        mapx = (self.origin[0] + Pb[..., 0] * self.ppm - .5).astype(np.float32)   # pixel centres at integers
        mapy = (self.origin[1] + Pb[..., 1] * self.ppm - .5).astype(np.float32)
        invalid = ~(s > 0) | np.isnan(s)
        mapx[invalid] = -1
        mapy[invalid] = -1
        hi = cv2.remap(self.img, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=background)
        w, h = cam.size
        img = cv2.resize(hi, (w, h), interpolation=cv2.INTER_AREA)
        if blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), blur)
        img = img + rng.normal(0, noise, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)


def random_board_pose(rng, dist_range=(0.35, 0.9), tilt_deg=45, spec=None, cam=None):
    """A board pose in front of the left camera: random distance, tilt and image position."""
    z = rng.uniform(*dist_range)
    w, h = spec.size_m() if spec else (0.26, 0.19)
    R = geom.rot_xyz(*np.deg2rad([rng.uniform(-tilt_deg, tilt_deg), rng.uniform(-tilt_deg, tilt_deg),
                                  rng.uniform(-25, 25)]))
    fx = cam.K[0, 0] if cam is not None else 900.0
    half_w, half_h = 640 / fx * z, 400 / fx * z
    centre = np.array([rng.uniform(-.8, .8) * half_w, rng.uniform(-.75, .75) * half_h, z])
    # Board origin is its top-left corner: place the board centre at `centre`.
    t = centre - R @ np.array([w / 2, h / 2, 0])
    return geom.make_T(R, t)


def visible_corners(spec, cam, T_cam_board, margin_px=8):
    P = geom.apply(T_cam_board, spec.corners_m())
    if np.any(P[:, 2] <= 0.05):
        return np.zeros(0, int)
    px = geom.project(cam.K, cam.dist, T_cam_board, spec.corners_m())
    w, h = cam.size
    ok = (px[:, 0] > margin_px) & (px[:, 0] < w - margin_px) & (px[:, 1] > margin_px) & (px[:, 1] < h - margin_px)
    return np.nonzero(ok)[0]


def make_dataset(out_dir, spec, rig, n_views=30, seed=1, min_common=30, noise=2.0):
    """Write left_XXXX.png / right_XXXX.png and truth.json (rig + per-view T_left_board)."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    scene = BoardScene(spec)
    views = []
    tries = 0
    while len(views) < n_views and tries < n_views * 50:
        tries += 1
        T_l = random_board_pose(rng, spec=spec, cam=rig.left)
        T_r = rig.T_right_left @ T_l
        vl, vr = visible_corners(spec, rig.left, T_l), visible_corners(spec, rig.right, T_r)
        if len(np.intersect1d(vl, vr)) < min_common:
            continue
        k = len(views)
        cv2.imwrite(str(out / f'left_{k:04d}.png'), scene.view(rig.left, T_l, rng, noise=noise))
        cv2.imwrite(str(out / f'right_{k:04d}.png'), scene.view(rig.right, T_r, rng, noise=noise))
        views.append(dict(index=k, T_left_board=T_l.tolist()))
    truth = dict(rig=rig.to_json(), board=spec.__dict__, views=views)
    (out / 'truth.json').write_text(json.dumps(truth, indent=1))
    return truth

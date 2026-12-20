"""NVIDIA cuVSLAM behind StereoVO's interface (process(L, R) -> vo.Frame), to compare it with our own VO.

cuVSLAM 17.0.1 is not in this repository: unpacked on the Jetson in ~/parol6/cuvslam/site (PAROL6_CUVSLAM overrides),
license NVIDIA Community License (commercial use allowed, NVIDIA hardware only). Odometry only: no loop closure, no IMU.
"""
import os
import sys
import time
from dataclasses import dataclass

import cv2
import numpy as np

from . import geom
from .vo import Frame


def load():
    sys.path.insert(0, os.environ.get('PAROL6_CUVSLAM', os.path.expanduser('~/parol6/cuvslam/site')))
    import cuvslam
    cuvslam.warm_up_gpu()
    return cuvslam


@dataclass
class Settings:
    motion_model: bool = True
    denoise: bool = False
    ransac: bool = False                 # its per-frame RANSAC filter (off by default)
    rectified: bool = True               # tells it that rows match, as they do in our rectified pairs
    tracks: int = 0                      # points asked for per frame (0: its own choice)
    upscale: float = 1.                  # enlarge the half-size recordings before it sees them
    fps: float = 50.


class CuVSLAM:
    def __init__(self, K, baseline, size, settings=None):
        cu = load()
        self.s, self.n, self.T, self.ms = settings or Settings(), 0, np.eye(4), []
        u = self.s.upscale
        size = tuple(int(round(u * v)) for v in size)
        cam = lambda x: cu.Camera(size=size, principal=((K[0, 2] + .5) * u - .5, (K[1, 2] + .5) * u - .5), focal=(u * K[0, 0], u * K[1, 1]),
                                  rig_from_camera=cu.Pose(rotation=[0, 0, 0, 1], translation=[x, 0, 0]))
        cfg = cu.Tracker.OdometryConfig(async_sba=False, rectified_stereo_camera=self.s.rectified, enable_observations_export=True,
                                        use_motion_model=self.s.motion_model, use_denoising=self.s.denoise)
        self.tr = cu.Tracker(cu.Rig(cameras=[cam(0.), cam(baseline)]), cfg)
        self.extra = cu.Tracker.Internals() if self.s.ransac or self.s.tracks else None
        if self.s.ransac:
            self.extra.ransac_filter = True
        if self.s.tracks:
            self.extra.num_desired_tracks = self.s.tracks

    def process(self, L, R):
        if self.s.upscale != 1:
            L, R = (cv2.resize(i, None, fx=self.s.upscale, fy=self.s.upscale, interpolation=cv2.INTER_CUBIC) for i in (L, R))
        t0 = time.perf_counter()
        est, _ = self.tr.track(int(self.n * 1e9 / self.s.fps) + 1, [np.ascontiguousarray(L), np.ascontiguousarray(R)],
                               **({'internals': self.extra} if self.extra else {}))
        self.ms.append(1000 * (time.perf_counter() - t0))
        self.n += 1
        p, seen = est.world_from_rig, len(self.tr.get_last_observations(0))
        if p is None:
            return Frame(self.T.copy(), 0, seen, False, False, 'cuVSLAM gave no pose: kept the last one')
        x, y, z, w = np.array(p.pose.rotation, float) / np.linalg.norm(p.pose.rotation)
        self.T = geom.make_T(np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]), p.pose.translation)
        return Frame(self.T.copy(), seen, seen, False)

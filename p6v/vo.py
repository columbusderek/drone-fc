"""Stereo visual odometry, prototype (plan Step 8, step 4): Python/OpenCV, offline on recorded pairs.

Per frame (half-size pairs as recorded, rectified here):
  1. Track the current keyframe's features into this left image, frame to frame (pyramidal KLT, forward-backward
     check).
  2. Camera pose against the keyframe from those 2D tracks and the keyframe's 3D points (PnP + RANSAC, then a
     Levenberg-Marquardt refinement on the inliers, started from the previous pose).
  3. New keyframe when too few tracks or inliers are left: fresh corners (Shi-Tomasi, spread over a grid), each
     matched along its row in the right image (normalised cross-correlation over the disparity range, sub-pixel
     parabola, uniqueness ratio, left-right check) and triangulated from the baseline.
Poses are of the rectified left camera, world = the first frame's rectified left camera; `to_left` turns a motion
into the unrectified left camera's frame (the hand-eye frame).

No loop closure and no bundle adjustment: this is the drift baseline the C++ port has to match or beat.
"""
import json
from dataclasses import dataclass, field

import cv2
import numpy as np

from . import geom


@dataclass
class Settings:
    max_corners: int = 1200              # (2026-12-16 recording: 600 at quality .01 gave 1.5 % loop drift, this 0.55 %)
    quality: float = .001                # Shi-Tomasi quality level (share of the strongest corner in each cell)
    min_distance_px: int = 10
    grid: tuple = (8, 5)                 # corners are picked per cell, so they cover the image
    patch: int = 11                      # stereo matching window (px, odd)
    min_disp_px: float = 4.0             # ~17 m at f 467 px, b 0.15 m
    max_disp_px: float = 420.0           # ~0.17 m: at bench range the eyes see the surface ~30 deg apart
    min_ncc: float = .7                  # (2026-12-16 recording: .85 kept 7 % of corners at 0.25 m)
    unique_ratio: float = .95            # second-best peak (outside +-2 px) must be below ratio * best
    overlap_margin: float = .85          # corners only where the right eye can see: x > margin * low disparity
    klt_win: int = 21
    klt_levels: int = 4
    fb_px: float = 1.0                   # forward-backward KLT error allowed
    ransac_px: float = 1.5
    min_inliers: int = 40
    kf_keep: float = .6                  # new keyframe when live tracks or inliers fall below this share of the
    kf_min: int = 60                     # keyframe's own points, or below kf_min; and only once the image has moved
    kf_move_px: float = 8.0              # median track displacement since the keyframe
    max_depth_m: float = 3.0


@dataclass
class Frame:
    T_world_cam: np.ndarray
    inliers: int
    tracks: int
    keyframe: bool
    ok: bool = True
    note: str = ''


@dataclass
class Rectifier:
    """Half-size rectification from the stereo calibration (frames are recorded at `scale`)."""
    cal: dict
    scale: float = 0.5
    maps: tuple = field(init=False)

    def __post_init__(self):
        s, c = self.scale, self.cal
        w, h = int(round(c['image_size'][0] * s)), int(round(c['image_size'][1] * s))
        r = c['rectification']

        def sc_K(K):
            K = np.array(K, float).copy()
            K[0, 0] *= s; K[1, 1] *= s
            K[0, 2] = (K[0, 2] + .5) * s - .5; K[1, 2] = (K[1, 2] + .5) * s - .5
            return K

        P1, P2 = np.array(r['P1'], float), np.array(r['P2'], float)
        self.K = sc_K(P1[:3, :3])
        self.baseline = float(-P2[0, 3] / P2[0, 0])
        self.R1 = np.array(r['R1'], float)
        self.size = (w, h)
        self.maps = tuple(cv2.initUndistortRectifyMap(sc_K(c[e]['K']), np.array(c[e]['dist'], float),
                                                      np.array(r[R], float), self.K, (w, h), cv2.CV_32FC1)
                          for e, R in (('left', 'R1'), ('right', 'R2')))

    def __call__(self, left, right):
        return tuple(cv2.remap(img, *m, cv2.INTER_LINEAR) for img, m in zip((left, right), self.maps))

    def to_left(self, M):
        """A motion of the rectified left camera, expressed for the unrectified left camera."""
        R = geom.make_T(self.R1)
        return geom.inv(R) @ M @ R


class StereoVO:
    def __init__(self, K, baseline, settings=None):
        self.K, self.b, self.s = np.asarray(K, float), float(baseline), settings or Settings()
        self.T = np.eye(4)                   # world <- current camera
        self.kf = None                       # keyframe: T_world_kf, pts3 (n,3) in kf camera, tracked 2D (n,2), alive
        self.prev = None
        self.T_kf_cur = np.eye(4)
        self.n = 0

    # ------------------------------------------------------------ stereo points
    def corners(self, img, x_min=0):
        """Shi-Tomasi corners spread over a grid, right of x_min (the part of the left image the right eye shares)."""
        s = self.s
        gx, gy = s.grid
        h, w = img.shape
        x_min = int(min(max(0, x_min), w * .6))
        img = img[:, x_min:]
        w = img.shape[1]
        per = max(4, s.max_corners // (gx * gy))
        out = []
        for j in range(gy):
            for i in range(gx):
                x0, x1, y0, y1 = w * i // gx, w * (i + 1) // gx, h * j // gy, h * (j + 1) // gy
                c = cv2.goodFeaturesToTrack(img[y0:y1, x0:x1], per, s.quality, s.min_distance_px, blockSize=5)
                if c is not None:
                    out.append(c.reshape(-1, 2) + [x0 + x_min, y0])
        return np.vstack(out).astype(np.float32) if out else np.zeros((0, 2), np.float32)

    def match_right(self, L, R, pts):
        """Disparity of each left point along its row in the right image; nan where no reliable match."""
        s, hp = self.s, self.s.patch // 2
        h, w = L.shape
        d = np.full(len(pts), np.nan)
        Lf, Rf = L.astype(np.float32), R.astype(np.float32)
        for k, (x, y) in enumerate(pts):
            xi, yi = int(round(x)), int(round(y))
            if yi - hp < 0 or yi + hp >= h or xi - hp < 0 or xi + hp >= w:
                continue
            lo = max(hp, int(xi - s.max_disp_px))
            hi = int(xi - s.min_disp_px)
            if hi - lo < 4:
                continue
            tpl = Lf[yi - hp:yi + hp + 1, xi - hp:xi + hp + 1]
            if tpl.std() < 2:
                continue
            strip = Rf[yi - hp:yi + hp + 1, lo - hp:hi + hp + 1]
            c = cv2.matchTemplate(strip, tpl, cv2.TM_CCOEFF_NORMED).ravel()
            j = int(np.argmax(c))
            best = c[j]
            if best < s.min_ncc or j == 0 or j == len(c) - 1:
                continue
            others = np.r_[c[:max(0, j - 2)], c[j + 3:]]
            if len(others) and others.max() > s.unique_ratio * best:
                continue
            den = c[j - 1] - 2 * best + c[j + 1]
            sub = .5 * (c[j - 1] - c[j + 1]) / den if den < 0 else 0.0
            xr = lo + j + sub
            # left-right check: the right patch matched back along the left row lands on x
            rt = Rf[yi - hp:yi + hp + 1, int(round(xr)) - hp:int(round(xr)) + hp + 1]
            l0, l1 = max(hp, int(round(xr)) + int(s.min_disp_px) - 2), min(w - hp - 1, int(round(xr + s.max_disp_px)))
            if rt.shape != tpl.shape or l1 - l0 < 4:
                continue
            c2 = cv2.matchTemplate(Lf[yi - hp:yi + hp + 1, l0 - hp:l1 + hp + 1], rt, cv2.TM_CCOEFF_NORMED).ravel()
            if abs(l0 + int(np.argmax(c2)) - xi) > 1:
                continue
            d[k] = x - xr
        return d

    def keyframe(self, L, R):
        x_min = self.s.overlap_margin * self.low_disp if getattr(self, 'low_disp', None) else 0
        pts = self.corners(L, x_min)
        d = self.match_right(L, R, pts) if len(pts) else np.zeros(0)
        ok = np.isfinite(d) & (d > 0)
        pts, d = pts[ok], d[ok]
        self.low_disp = float(np.percentile(d, 10)) if len(d) >= 20 else None
        f, cx, cy = self.K[0, 0], self.K[0, 2], self.K[1, 2]
        z = f * self.b / d
        keep = z < self.s.max_depth_m
        pts, z = pts[keep], z[keep]
        P = np.column_stack([(pts[:, 0] - cx) * z / f, (pts[:, 1] - cy) * z / self.K[1, 1], z])
        self.kf = dict(T_world=self.T.copy(), pts3=P, uv=pts.copy(), uv0=pts.copy(), alive=np.ones(len(pts), bool),
                       frame=self.n)
        self.T_kf_cur = np.eye(4)
        return len(pts)

    # ------------------------------------------------------------ per frame
    def track(self, prev, cur, pts):
        s = self.s
        kw = dict(winSize=(s.klt_win, s.klt_win), maxLevel=s.klt_levels,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .01))
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev, cur, pts, None, **kw)
        p0, st0, _ = cv2.calcOpticalFlowPyrLK(cur, prev, p1, None, **kw)
        fb = np.linalg.norm(p0 - pts, axis=1)
        h, w = cur.shape
        ok = (st1.ravel() == 1) & (st0.ravel() == 1) & (fb < s.fb_px) & (p1[:, 0] >= 0) & (p1[:, 1] >= 0) & \
             (p1[:, 0] < w) & (p1[:, 1] < h)
        return p1, ok

    def pose(self, P, uv, guess):
        s = self.s
        if len(P) < s.min_inliers:
            return None, 0
        rv0, tv0 = cv2.Rodrigues(guess[:3, :3])[0], guess[:3, 3].reshape(3, 1)
        ok, rv, tv, inl = cv2.solvePnPRansac(P, uv, self.K, None, rv0.copy(), tv0.copy(), useExtrinsicGuess=True,
                                             iterationsCount=200, reprojectionError=s.ransac_px, confidence=.999,
                                             flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or inl is None or len(inl) < s.min_inliers:
            return None, 0 if inl is None else len(inl)
        inl = inl.ravel()
        rv, tv = cv2.solvePnPRefineLM(P[inl], uv[inl], self.K, None, rv, tv)
        return geom.from_rvec(rv, tv), len(inl)          # kf -> cur (points in kf frame into cur camera)

    def process(self, L, R):
        """One rectified pair. Returns Frame (pose of this camera in the world)."""
        self.n += 1
        if self.kf is None:
            n = self.keyframe(L, R)
            self.prev = L
            return Frame(self.T.copy(), n, n, True, n >= self.s.min_inliers, '' if n >= self.s.min_inliers else 'few points')
        kf = self.kf
        idx = np.flatnonzero(kf['alive'])
        p1, ok = self.track(self.prev, L, kf['uv'][idx].astype(np.float32))
        kf['alive'][idx[~ok]] = False
        kf['uv'][idx[ok]] = p1[ok]
        live = np.flatnonzero(kf['alive'])
        T_cur_kf, n_in = self.pose(kf['pts3'][live].astype(np.float64), kf['uv'][live].astype(np.float64),
                                   geom.inv(self.T_kf_cur))
        note, ok_pose = '', True
        if T_cur_kf is None:
            ok_pose, note = False, f'pose lost ({len(live)} tracks, {n_in} inliers): kept the last pose'
        else:
            self.T_kf_cur = geom.inv(T_cur_kf)
            self.T = kf['T_world'] @ self.T_kf_cur
        self.prev = L
        n0 = len(kf['pts3'])
        moved = np.median(np.linalg.norm(kf['uv'][live] - kf['uv0'][live], axis=1)) if len(live) else np.inf
        weak = len(live) < max(self.s.kf_min, self.s.kf_keep * n0) or n_in < max(self.s.kf_min, self.s.kf_keep * n0)
        new = not ok_pose or (weak and moved > self.s.kf_move_px) or n_in < self.s.min_inliers + 10
        if new:
            self.keyframe(L, R)
        return Frame(self.T.copy(), n_in, len(live), new, ok_pose, note)


def save_trajectory(path, rows, meta):
    """rows: (seq, t, Frame). Poses as 12 numbers (top 3 rows of T_world_cam, rectified left camera)."""
    out = dict(meta, frames=[dict(seq=int(q), t=float(t), T=np.round(f.T_world_cam[:3].ravel(), 7).tolist(),
                                  inliers=int(f.inliers), tracks=int(f.tracks), kf=bool(f.keyframe), ok=bool(f.ok),
                                  **({'note': f.note} if f.note else {})) for q, t, f in rows])
    with open(path, 'w') as fh:
        json.dump(out, fh)

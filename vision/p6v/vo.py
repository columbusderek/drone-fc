"""Stereo visual odometry, prototype (plan Step 8, step 4): Python/OpenCV, offline on recorded pairs.

Per frame (half-size pairs as recorded, rectified here):
  1. Track the live landmarks into this left image, frame to frame (pyramidal KLT, forward-backward check).
  2. Camera pose from those 2D tracks and the landmarks' 3D positions (PnP + RANSAC, then Levenberg-Marquardt on the
     inliers, started from the previous pose); tracks that do not fit are dropped.
  3. New keyframe when the tracks thin out and the image has moved: the live tracks are matched in the right eye
     again (one more sighting each), fresh corners (Shi-Tomasi on a grid, sub-pixel) fill the gaps, matched along
     their row in the right image (NCC over the disparity range, sub-pixel parabola, uniqueness ratio, left-right
     check) and triangulated from the baseline.
  4. Windowed bundle adjustment (ba.py) over the last keyframes: their poses and every point they saw.
Poses are of the rectified left camera, world = the first frame's rectified left camera; `to_left` turns a motion
into the unrectified left camera's frame (the hand-eye frame).

No loop closure: this is the drift baseline the C++ port has to match or beat.
"""
import json
from dataclasses import dataclass, field

import cv2
import numpy as np

from . import ba, geom


@dataclass
class Settings:
    max_corners: int = 1200              # (2026-12-16 recording: 600 at quality .01 gave 1.5 % loop drift, this 0.55 %)
    quality: float = .001                # Shi-Tomasi quality level (share of the strongest corner in each cell)
    min_distance_px: int = 10
    grid: tuple = (8, 5)                 # corners are picked per cell, so they cover the image
    patch: int = 11                      # stereo matching window (px, odd)
    min_disp_px: float = 4.0             # ~17 m at f 467 px, b 0.15 m
    max_disp_px: float = 420.0           # ~0.17 m: at bench range the eyes see the surface ~30 deg apart
    min_depth_m: float = .4              # nearer points are not used (the drone stays >= 0.5 m away; 0: no limit)
    near_search: bool = True             # ... but still searched for, so that a near point is recognised as near and
                                         # dropped instead of taking a look-alike farther away
    min_ncc: float = .7                  # (2026-12-16 recording: .85 kept 7 % of corners at 0.25 m)
    unique_ratio: float = .95            # second-best peak (outside +-2 px) must be below ratio * best
    # Optional: keep a disparity only if its neighbours agree (look-alike keyboard keys matched to the wrong key read
    # 0.25 m as up to 1.8 m). Off: it helps where points are plenty and hurts where they are few (2026-12-18, stops
    # 2-4 of three recordings from three starts each, parol6-generic/docs/FOLLOW_UP.md). 4 neighbours, floor 80 was the best tried.
    support_k: int = 8                   # nearest points asked ...
    support_min: int = 0                 # ... how many must agree (0: off)
    support_tol: float = .12             # ... within this share of the disparity (at least 4 px)
    support_floor: int = 0               # ... and only while at least this many are left; else none is dropped
    overlap_margin: float = .85          # corners only where the right eye can see: x > margin * low disparity
    klt_win: int = 21
    klt_levels: int = 4
    fb_px: float = 1.0                   # forward-backward KLT error allowed
    ransac_px: float = 1.5
    min_inliers: int = 40
    # Fewer points than min_inliers still give a pose when nearly all of them agree; the frame is then marked `low`
    # (2026-12-18: dark bench the eyes hardly shared, 466 frames in a row given up with ~30 good points).
    low_inliers: int = 15                # (>= min_inliers: off)
    low_share: float = .7                # ... share of the tracks that must agree
    kf_gap: int = 5                      # frames between keyframes asked for only because points are few
    kf_keep: float = .6                  # new keyframe when live tracks or inliers fall below this share of the
    kf_max: int = 0                      # a keyframe at the latest after this many frames (0: no limit)
    kf_min: int = 60                     # keyframe's own points, or below kf_min; and only once the image has moved
    kf_move_px: float = 8.0              # median track displacement since the keyframe
    max_depth_m: float = 3.0
    ba_window: int = 8                   # keyframes in the bundle adjustment (< 2: none)
    ba_iters: int = 10
    huber_px: float = 1.0
    ba_drop_px: float = 3.0              # tracks whose newest sighting misfits by more are dropped
    # fast motion. Tested 2026-12-16 on the vo_route at 1x/2x/3x speed (--step; up to ~90 deg/s): the prediction
    # helps a little at every speed; holding keyframes back and weighting by speed did not (worse at 1x/2x, fail the
    # rendered sweep), so they are off. Frames were not blurred at those speeds (sharpness follows the scene).
    predict: bool = True                 # constant-velocity prediction as KLT and PnP starting guess
    coast: int = 5                       # lost frames in a row over which the last motion is carried on (0: stand still)
    fast_px: float = float('inf')        # image speed (px/frame) above which keyframes wait (off)
    kf_must: int = 80                    # ... unless the live tracks fall below this
    gyro_gate_deg: float = 0.0           # with a gyro: a pose whose turn differs from it by more is thrown away (0: off)
    speed_sigma: bool = False            # bundle adjustment trusts a sighting less by max(1, speed / fast_px)


@dataclass
class Frame:
    T_world_cam: np.ndarray
    inliers: int
    tracks: int
    keyframe: bool
    ok: bool = True
    note: str = ''
    low: bool = False                    # pose from few points: do not lean on it
    trust: str = ''                      # with an IMU: start, good, coast or bad (trust.py)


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
    """Landmarks live across keyframes: a point is triangulated once (at the keyframe where it is first matched in
    the right eye), tracked by KLT frame to frame, and observed again at every later keyframe while it lasts; the
    windowed bundle adjustment (ba.py) then refines the last `ba_window` keyframes and their points together."""

    def __init__(self, K, baseline, settings=None):
        self.K, self.b, self.s = np.asarray(K, float), float(baseline), settings or Settings()
        self.T = np.eye(4)                       # world <- current camera
        self.X = np.zeros((0, 3))                # landmark positions (world)
        self.tr_id = np.zeros(0, int)            # live tracks: landmark id, position in the last image
        self.tr_uv = np.zeros((0, 2), np.float32)
        self.kfs = []                            # dict(T_wc, ids, uv, ur, frame)
        self.prev = None
        self.low_disp = None
        self.too_close = 0                       # points the last match_right found nearer than min_depth_m
        self.kf_least = 0                        # no keyframe with fewer points than this (set by vio.py)
        self.n = 0
        self.ba_log = []
        self.vel = np.eye(4)                     # last frame-to-frame motion (camera frame), for the prediction
        self.speed = 0.0                         # median track motion of the last frame, px
        self.lost = 0                            # lost frames in a row
        self.held = 0                            # frames a keyframe was held back for fast motion

    # ------------------------------------------------------------ stereo points
    def corners(self, img, x_min=0, mask=None, per_cell=None):
        """Shi-Tomasi corners spread over a grid, right of x_min (the part of the left image the right eye shares),
        refined to sub-pixel; `per_cell` (gy, gx) caps how many each cell still needs."""
        s = self.s
        gx, gy = s.grid
        h, w = img.shape
        x_min = int(min(max(0, x_min), w * .6))
        per = max(4, s.max_corners // (gx * gy))
        out = []
        for j in range(gy):
            for i in range(gx):
                x0, x1 = x_min + (w - x_min) * i // gx, x_min + (w - x_min) * (i + 1) // gx
                y0, y1 = h * j // gy, h * (j + 1) // gy
                want = per if per_cell is None else per - per_cell[j, i]
                if want < 2:
                    continue
                c = cv2.goodFeaturesToTrack(img[y0:y1, x0:x1], int(want), s.quality, s.min_distance_px, blockSize=5,
                                            mask=None if mask is None else mask[y0:y1, x0:x1])
                if c is not None:
                    out.append(c.reshape(-1, 2) + [x0, y0])
        if not out:
            return np.zeros((0, 2), np.float32)
        pts = np.vstack(out).astype(np.float32)
        cv2.cornerSubPix(img, pts.reshape(-1, 1, 2), (3, 3), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, .01))
        return pts

    def match_right(self, L, R, pts):
        """Disparity of each left point (sub-pixel position) along its row in the right image; nan where no
        reliable match (NCC, sub-pixel parabola, uniqueness, left-right check)."""
        s, p = self.s, self.s.patch
        hp = p // 2
        h, w = L.shape
        d = np.full(len(pts), np.nan)
        near = self.K[0, 0] * self.b / s.min_depth_m if s.min_depth_m > 0 else np.inf     # disparity at min_depth_m
        max_disp = s.max_disp_px if s.near_search else min(s.max_disp_px, near)
        self.too_close = 0
        Lf, Rf = L.astype(np.float32), R.astype(np.float32)
        for k, (x, y) in enumerate(pts):
            if y - hp < 0 or y + hp > h - 1 or x - hp < 0 or x + hp > w - 1:
                continue
            dmax = min(max_disp, x - hp)
            nc = int(dmax - s.min_disp_px) + 1
            if nc < 5:
                continue
            x0 = x - dmax                                             # candidate j <-> right column x0 + j
            tpl = cv2.getRectSubPix(Lf, (p, p), (float(x), float(y)))
            if tpl.std() < 2:
                continue
            strip = cv2.getRectSubPix(Rf, (nc + p - 1, p), (float(x0 + (nc - 1) / 2), float(y)))
            c = cv2.matchTemplate(strip, tpl, cv2.TM_CCOEFF_NORMED).ravel()
            j = int(np.argmax(c))
            best = c[j]
            if best < s.min_ncc or j == 0 or j == len(c) - 1:
                continue
            others = np.r_[c[:max(0, j - 2)], c[j + 3:]]
            if len(others) and others.max() > s.unique_ratio * best:
                continue
            den = c[j - 1] - 2 * best + c[j + 1]
            xr = x0 + j + (.5 * (c[j - 1] - c[j + 1]) / den if den < 0 else 0.0)
            # left-right: the right patch, searched along the left row over the disparity range, lands on x
            lmax = min(max_disp, w - 1 - hp - xr)
            n2 = int(lmax - s.min_disp_px) + 1
            if n2 < 5:
                continue
            l0 = xr + s.min_disp_px
            rt = cv2.getRectSubPix(Rf, (p, p), (float(xr), float(y)))
            c2 = cv2.matchTemplate(cv2.getRectSubPix(Lf, (n2 + p - 1, p), (float(l0 + (n2 - 1) / 2), float(y))), rt,
                                   cv2.TM_CCOEFF_NORMED).ravel()
            if abs(l0 + int(np.argmax(c2)) - x) > 1.5:
                continue
            if x - xr > near:
                self.too_close += 1
                continue
            d[k] = x - xr
        return d

    def supported(self, pts, d, ref_pts, ref_d):
        """Which disparities d at pts agree with enough of their nearest reference points (each point is its own
        nearest one and does not count)."""
        s = self.s
        if not s.support_min or len(pts) == 0:
            return np.ones(len(pts), bool)
        if len(ref_pts) <= s.support_k:
            return np.zeros(len(pts), bool)
        dist = np.linalg.norm(pts[:, None] - ref_pts[None], axis=2)
        near = np.argsort(dist, axis=1)[:, 1:s.support_k + 1]
        tol = np.maximum(4.0, s.support_tol * d)[:, None]
        return (np.abs(ref_d[near] - d[:, None]) < tol).sum(1) >= s.support_min

    def triangulate(self, pts, d):
        f, cx, cy = self.K[0, 0], self.K[0, 2], self.K[1, 2]
        z = f * self.b / d
        return np.column_stack([(pts[:, 0] - cx) * z / f, (pts[:, 1] - cy) * z / self.K[1, 1], z])

    # ------------------------------------------------------------ keyframes
    def keyframe(self, L, R):
        s = self.s
        h, w = L.shape
        # existing tracks: matched again in the right eye (an extra depth measurement for the adjustment)
        d_old = self.match_right(L, R, self.tr_uv) if len(self.tr_uv) else np.zeros(0)
        # new corners where there are no tracks yet
        mask = np.full((h, w), 255, np.uint8)
        gx, gy = s.grid
        x_min = s.overlap_margin * self.low_disp if self.low_disp else 0
        x_min = int(min(max(0, x_min), w * .6))
        per_cell = np.zeros((gy, gx), int)
        for x, y in self.tr_uv:
            cv2.circle(mask, (int(round(x)), int(round(y))), s.min_distance_px, 0, -1)
            if x >= x_min:
                per_cell[min(gy - 1, int(y * gy / h)), min(gx - 1, int((x - x_min) * gx / (w - x_min)))] += 1
        pts = self.corners(L, x_min, mask, per_cell)
        d = self.match_right(L, R, pts) if len(pts) else np.zeros(0)
        ok = np.isfinite(d) & (d > 0)
        pts, d = pts[ok], d[ok]
        if s.support_min:
            o = np.flatnonzero(np.isfinite(d_old))
            ref_p, ref_d = np.vstack([pts, self.tr_uv[o]]), np.r_[d, d_old[o]]
            good = self.supported(ref_p, ref_d, ref_p, ref_d)
            if good.sum() < s.support_floor:     # starved: a few wrong points cost less than too few points
                good[:] = True
            d_old[o[~good[len(pts):]]] = np.nan
            pts, d = pts[good[:len(pts)]], d[good[:len(d)]]
        P = self.triangulate(pts, d)
        keep = (P[:, 2] < s.max_depth_m) & (P[:, 2] > .05)
        pts, d, P = pts[keep], d[keep], P[keep]
        d_all = np.r_[d_old[np.isfinite(d_old)], d]
        if len(d_all) >= 20:
            self.low_disp = float(np.percentile(d_all, 10))
        if len(self.tr_uv) + len(pts) < self.kf_least:                 # nothing to see: with an IMU, wait instead
            return 0
        if len(self.tr_uv) == 0 and len(pts) == 0:
            self.kfs.append(dict(T_wc=self.T.copy(), ids=np.zeros(0, int), uv=np.zeros((0, 2)), ur=np.zeros(0),
                                 frame=self.n))
            self.kf_ids, self.kf_uv = self.tr_id.copy(), self.tr_uv.copy()
            return 0
        new_ids = np.arange(len(self.X), len(self.X) + len(pts))
        Xw = (self.T[:3, :3] @ P.T).T + self.T[:3, 3]
        self.X = np.vstack([self.X, Xw])
        self.kfs.append(dict(T_wc=self.T.copy(), ids=np.r_[self.tr_id, new_ids], speed=self.speed,
                             uv=np.vstack([self.tr_uv, pts]).astype(float),
                             ur=np.r_[self.tr_uv[:, 0] - d_old if len(d_old) else np.zeros(0), pts[:, 0] - d],
                             frame=self.n))
        self.tr_id = np.r_[self.tr_id, new_ids]
        self.tr_uv = np.vstack([self.tr_uv, pts]).astype(np.float32)
        if s.ba_window > 1 and len(self.kfs) >= 2:
            self.adjust()
        self.kf_ids, self.kf_uv = self.tr_id.copy(), self.tr_uv.copy()
        return len(self.tr_id)

    def adjust(self):
        """Bundle adjustment over the last ba_window keyframes (the oldest of them held)."""
        s = self.s
        win = self.kfs[-s.ba_window:]
        kf = np.concatenate([np.full(len(k['ids']), i) for i, k in enumerate(win)])
        ids = np.concatenate([k['ids'] for k in win])
        uv = np.vstack([k['uv'] for k in win])
        ur = np.concatenate([k['ur'] for k in win])
        # points need 3 measured coordinates: two sightings, or one with the right eye
        dims = np.bincount(ids, weights=2 + np.isfinite(ur), minlength=len(self.X))
        use = dims[ids] >= 3
        kf, ids, uv, ur = kf[use], ids[use], uv[use], ur[use]
        if len(ids) < 30:
            return
        pts, lm = np.unique(ids, return_inverse=True)
        T_cw = np.array([geom.inv(k['T_wc']) for k in win])
        sp = np.array([k.get('speed', 0.0) for k in win])[kf]
        sigma = np.maximum(1.0, sp / s.fast_px) if s.speed_sigma else None
        T_cw, Xp, err, info = ba.bundle_adjust(T_cw, self.X[pts], kf, lm, uv, ur, self.K, self.b,
                                                fixed=1, iters=s.ba_iters, huber_px=s.huber_px, sigma=sigma)
        self.X[pts] = Xp
        for k, T in zip(win, T_cw):
            k['T_wc'] = geom.inv(T)
        self.T = win[-1]['T_wc'].copy()
        # drop tracks whose newest sighting does not fit any more
        bad = pts[lm[(kf == len(win) - 1) & (err > s.ba_drop_px)]]
        if len(bad):
            keep = ~np.isin(self.tr_id, bad)
            self.tr_id, self.tr_uv = self.tr_id[keep], self.tr_uv[keep]
        self.ba_log.append(dict(frame=self.n, **info, dropped=int(len(bad)),
                                rms_px=float(np.sqrt(np.mean(err ** 2)))))

    # ------------------------------------------------------------ per frame
    def track(self, prev, cur, pts, guess=None):
        s = self.s
        kw = dict(winSize=(s.klt_win, s.klt_win), maxLevel=s.klt_levels,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .01))
        if guess is None:
            p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev, cur, pts, None, **kw)
        else:
            p1, st1, _ = cv2.calcOpticalFlowPyrLK(prev, cur, pts, guess.astype(np.float32).copy(),
                                                  flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **kw)
        p0, st0, _ = cv2.calcOpticalFlowPyrLK(cur, prev, p1, pts.copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **kw)
        fb = np.linalg.norm(p0 - pts, axis=1)
        h, w = cur.shape
        ok = (st1.ravel() == 1) & (st0.ravel() == 1) & (fb < s.fb_px) & (p1[:, 0] >= 0) & (p1[:, 1] >= 0) & \
             (p1[:, 0] < w) & (p1[:, 1] < h)
        return p1, ok

    def pose(self, P, uv, T_cw_guess):
        """World points -> T_cw of this frame, and which points fit (reprojection within 2 x ransac_px)."""
        s = self.s
        least = min(s.min_inliers, s.low_inliers)
        if len(P) < least:
            return None, np.zeros(len(P), bool)
        rv0, tv0 = cv2.Rodrigues(T_cw_guess[:3, :3])[0], T_cw_guess[:3, 3].reshape(3, 1)
        ok, rv, tv, inl = cv2.solvePnPRansac(P, uv, self.K, None, rv0.copy(), tv0.copy(), useExtrinsicGuess=True,
                                             iterationsCount=200, reprojectionError=s.ransac_px, confidence=.999,
                                             flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or inl is None or len(inl) < least or \
                (len(inl) < s.min_inliers and len(inl) < s.low_share * len(P)):
            return None, np.zeros(len(P), bool)
        inl = inl.ravel()
        rv, tv = cv2.solvePnPRefineLM(P[inl], uv[inl], self.K, None, rv, tv)
        proj = cv2.projectPoints(P, rv, tv, self.K, None)[0].reshape(-1, 2)
        fit = np.linalg.norm(proj - uv, axis=1) < 2 * s.ransac_px
        return geom.from_rvec(rv, tv), fit

    def process(self, L, R, dR=None, step=None):
        """One rectified pair. Returns Frame (pose of this camera in the world). dR: turn since the last pair from a
        gyro (last camera <- this camera, p6v/gyro.py), used instead of the last turn as the starting guess.
        step: the whole motion instead (4x4, from an IMU, p6v/vio.py); also carried on for as long as the pose is lost."""
        self.n += 1
        s = self.s
        if not self.kfs:
            n = self.keyframe(L, R)
            self.prev = L
            return Frame(self.T.copy(), n, n, True, n >= s.min_inliers, '' if n >= s.min_inliers else 'few points')
        ok_pose, note, n_in = True, '', 0
        known = step is not None
        if not known:
            step = self.vel.copy() if s.predict else np.eye(4)
            if dR is not None:
                step[:3, :3] = dR
        T_pred = self.T @ step
        T_cw_pred = geom.inv(T_pred)
        if len(self.tr_uv):
            guess = None
            if s.predict or dR is not None or known:
                Xc = (T_cw_pred[:3, :3] @ self.X[self.tr_id].T).T + T_cw_pred[:3, 3]
                front = Xc[:, 2] > .05
                guess = self.tr_uv.copy()
                guess[front] = ((self.K @ Xc[front].T).T[:, :2] / Xc[front, 2:3]).astype(np.float32)
            p1, ok = self.track(self.prev, L, self.tr_uv, guess)
            self.speed = float(np.median(np.linalg.norm(p1[ok] - self.tr_uv[ok], axis=1))) if ok.any() else 0.0
            self.tr_id, self.tr_uv = self.tr_id[ok], p1[ok]
        T_cw, fit = self.pose(self.X[self.tr_id], self.tr_uv.astype(np.float64), T_cw_pred)
        gate = s.gyro_gate_deg if dR is not None else 0
        if T_cw is not None and gate:
            off = np.degrees(geom.rotation_angle((T_cw @ T_pred)[:3, :3]))
            if off > gate:
                T_cw, note = None, f'turn {off:.1f} deg off the gyro'
        if T_cw is None:
            ok_pose, note = False, note or f'pose lost ({len(self.tr_id)} tracks): kept the last pose'
            self.lost += 1
            if self.lost <= s.coast or known:             # new points are placed from this pose: standing still would bend the path
                self.T = T_pred
            else:
                self.vel = np.eye(4)
                if dR is not None:               # the gyro still knows the turn
                    self.T = self.T @ geom.make_T(dR)
        else:
            self.lost = 0
            T_new = geom.inv(T_cw)
            self.vel = geom.inv(self.T) @ T_new
            self.T = T_new
            n_in = int(fit.sum())
            self.tr_id, self.tr_uv = self.tr_id[fit], self.tr_uv[fit]
        self.prev = L
        n0 = len(self.kf_ids)
        live = len(self.tr_id)
        j = np.searchsorted(self.kf_ids, self.tr_id)
        moved = np.median(np.linalg.norm(self.tr_uv - self.kf_uv[j], axis=1)) if live else np.inf
        weak = live < max(s.kf_min, s.kf_keep * n0)
        few = n_in < s.min_inliers + 10 and self.n - self.kfs[-1]['frame'] >= s.kf_gap
        late = s.kf_max > 0 and self.n - self.kfs[-1]['frame'] >= s.kf_max
        new = not ok_pose or (weak and moved > s.kf_move_px) or few or late
        if new and ok_pose and self.speed > s.fast_px and live >= s.kf_must and n_in >= s.kf_must:
            new = False                          # wait for the motion to ease: blurred frames make poor points
            self.held += 1
        if new:
            had = len(self.kfs)
            self.keyframe(L, R)
            new = len(self.kfs) > had
        return Frame(self.T.copy(), n_in, live, new, ok_pose, note, ok_pose and n_in < s.min_inliers)


def save_trajectory(path, rows, meta):
    """rows: (seq, t, Frame). Poses as 12 numbers (top 3 rows of T_world_cam, rectified left camera)."""
    out = dict(meta, frames=[dict(seq=int(q), t=float(t), T=np.round(f.T_world_cam[:3].ravel(), 7).tolist(),
                                  inliers=int(f.inliers), tracks=int(f.tracks), kf=bool(f.keyframe), ok=bool(f.ok),
                                  **({'low': True} if f.low else {}),
                                  **({'note': f.note} if f.note else {})) for q, t, f in rows])
    with open(path, 'w') as fh:
        json.dump(out, fh)

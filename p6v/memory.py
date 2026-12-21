"""Landmark memory: a layer on top of the camera + IMU estimate (vio.py) that takes out drift when it sees a known place.

The estimate below forgets a point once it leaves its window (3 s or less). Here every keyframe that leaves the window
is kept as a *view*: its picture, its points with their distance, where it was taken and how sure that is. At each new
keyframe the views whose points should be in the picture now are looked up (also after looking away and back), their
patches are drawn as they should look from here, and searched for by correlation around where they should be. Enough
agreeing patches give the camera's place against that view.

What is estimated is only the drift since then: turn about the vertical and shift (4 numbers) between the estimate's world
and the map, with a covariance P that grows with the way flown and quickly while blind. A view is never more certain
than the drone was when it took it, so looking at it can bring P down to the view's own, not below. The estimate
below is not touched: its motion stays smooth, `T` (map <- camera) may jump by a correction.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from . import geom, imu


@dataclass
class MemorySettings:
    walk_m: float = .020                 # drift of the estimate below: m per sqrt(m flown), 1 sigma per axis
    walk_deg: float = .13                # ... deg per sqrt(m flown), about the vertical
    walk_s: float = .002                 # ... and m per sqrt(s), standing still
    blind_acc: float = .06               # while blind the speed goes off by this much per second (m/s^2, 1 sigma) ...
    bad_v: float = .3                    # ... and by this (m/s) while it is bad for another reason
    look_n: int = 3                      # views tried per keyframe
    max_pts: int = 120                   # patches kept per view
    patch: int = 13
    min_ncc: float = .8
    unique: float = .92                  # second best place must be below this share of the best
    r_min: int = 6                       # search radius, px: 3 sigma of the drift, within these
    r_max: int = 20
    coarse: int = 4                      # wider than r_max: first on a picture this many times smaller
    px: float = .7                       # how well a patch is placed, 1 sigma
    disp_px: float = .3                  # how well its disparity was measured, per sighting
    ransac_px: float = 2.0
    min_inliers: int = 10
    min_share: float = .5                # of the patches found
    floor_m: float = .03                 # a look is never better than this
    floor_deg: float = .2
    common: float = .3                   # share of a look's error that the next look at the same place has too
    doubt: bool = True                   # a look that disagrees more than it should counts for less
    gate: float = 23.5                   # chi-square, 4 numbers, 99.99 %
    near_share: float = .12              # no new view within this share of the scene's distance of an old one ...
    near_deg: float = 10.0               # ... looking the same way
    forget_m: float = 30.0
    max_views: int = 500


class Memory:
    def __init__(self, K, baseline, settings=None):
        self.K, self.b, self.s = np.asarray(K, float), float(baseline), settings or MemorySettings()
        self.C = np.eye(4)                                             # map <- world of the estimate below
        self.P = np.zeros((4, 4))                                      # shift (3), turn about up (1), at the camera
        self.T, self.last, self.up = np.eye(4), None, None
        self.views, self.log, self.ways = [], [], {}
        self.blind_s, self.blind_m, self.dark = 0.0, 0.0, False
        self.sum_q = np.zeros(4)                                       # all drift allowed so far (variances)
        self.n = 0

    # ---------------------------------------------------------------- every picture
    def move(self, T_vio, up, dt, level='good', ok=True):
        """The estimate below has a new pose. Returns map <- camera."""
        s = self.s
        self.n += 1
        self.up = up / np.linalg.norm(up)
        T = self.C @ T_vio
        if self.last is not None:
            d = T[:3, 3] - (self.C @ self.last)[:3, 3]
            F = np.eye(4)
            F[:3, 3] = np.cross(self.up, d)
            way = np.linalg.norm(d)
            q = np.r_[np.full(3, s.walk_m ** 2 * way + s.walk_s ** 2 * dt), np.radians(s.walk_deg) ** 2 * way]
            self.blind_s = 0.0 if ok else self.blind_s + dt
            self.dark = level == 'bad' and self.dark or self.blind_s > .3   # bad because it was blind: over once it sees again
            v = s.blind_acc * self.blind_s if self.blind_s > .3 else s.bad_v if level == 'bad' and not self.dark else 0.
            if v:                                                      # goes on in one direction: adds up, not as a walk
                q[:3] += (self.blind_m + v * dt) ** 2 - self.blind_m ** 2
                self.blind_m += v * dt
            else:
                self.blind_m = 0.0
            self.P = F @ self.P @ F.T + np.diag(q)
            self.sum_q += q
        self.last, self.T = T_vio.copy(), T
        self.ways[self.n] = self.sum_q.copy()
        return T

    # ---------------------------------------------------------------- views
    def store(self, img, T_vio, uv, X, seen, n):
        """A keyframe left the window: its picture, pose, points (pixel, place in the estimate's world, sightings), and
        the number of the picture (count of move()) it was."""
        s = self.s
        T = self.C @ T_vio
        Xc = (X - T_vio[:3, 3]) @ T_vio[:3, :3]
        h, w = img.shape
        e = s.patch
        ok = (Xc[:, 2] > .3) & (uv[:, 0] > e) & (uv[:, 1] > e) & (uv[:, 0] < w - e) & (uv[:, 1] < h - e)
        uv, Xc, seen = uv[ok], Xc[ok], seen[ok]
        if len(uv) < 2 * s.min_inliers:
            return False
        sz = Xc[:, 2] ** 2 / (self.K[0, 0] * self.b) * s.disp_px / np.sqrt(np.maximum(1, seen))
        P = self.P - np.diag(self.sum_q - self.ways.get(n, self.sum_q))
        P = clip(P)
        z = np.median(Xc[:, 2])
        for v in self.views:
            if np.linalg.norm(v['T'][:3, 3] - T[:3, 3]) < s.near_share * z and \
                    np.degrees(geom.rotation_angle(v['T'][:3, :3].T @ T[:3, :3])) < s.near_deg:
                if np.trace(v['P'][:3, :3]) <= 1.5 * np.trace(P[:3, :3]):
                    return False                                       # known as well already: the older one stays
                v['old'] = True
        self.views = [v for v in self.views if not v.get('old')]
        k = np.argsort(sz / Xc[:, 2])                                  # the best known, spread over the picture
        cell = (uv[:, 0] * 8 // w + 8 * (uv[:, 1] * 5 // h)).astype(int)
        rank = np.zeros(len(k), int)
        seen_in = {}
        for i in k:
            rank[i] = seen_in[cell[i]] = seen_in.get(cell[i], -1) + 1
        k = np.lexsort((sz / Xc[:, 2], rank))[:s.max_pts]
        small = cv2.resize(img, None, fx=1 / s.coarse, fy=1 / s.coarse, interpolation=cv2.INTER_AREA)
        self.views.append(dict(T=T, P=P, uv=uv[k].astype(float), X=Xc[k], sz=sz[k], img=img, small=small, n=n, used=0))
        here = self.T[:3, 3]
        self.views = [v for v in self.views if np.linalg.norm(v['T'][:3, 3] - here) < s.forget_m][-s.max_views:]
        return True

    def project(self, T_cr, X):
        Y = X @ T_cr[:3, :3].T + T_cr[:3, 3]
        z = np.maximum(Y[:, 2], 1e-3)
        return np.column_stack([self.K[0, 0] * Y[:, 0] / z + self.K[0, 2], self.K[1, 1] * Y[:, 1] / z + self.K[1, 2]]), Y

    def visible(self, T_cr, v, shape):
        h, w = shape
        uv, Y = self.project(T_cr, v['X'])
        e = self.s.patch
        size = v['X'][:, 2] / np.maximum(Y[:, 2], 1e-3)
        ray = np.einsum('ij,ij->i', v['X'] @ T_cr[:3, :3].T, Y) / np.linalg.norm(v['X'], axis=1) / np.linalg.norm(Y, axis=1)
        return uv, (Y[:, 2] > .2) & (uv[:, 0] > e) & (uv[:, 1] > e) & (uv[:, 0] < w - e) & (uv[:, 1] < h - e) & \
            (size > .5) & (size < 2) & (ray > .8)

    def find(self, img, ref, v, T_cr, k, r, scale=1):
        """Patches k of view v, drawn as seen from T_cr (this camera <- the view's), searched within r px. -> places, ok"""
        s, p, hp = self.s, self.s.patch, self.s.patch // 2
        X, uv0 = v['X'][k], v['uv'][k]
        z = X[:, 2:3]
        at = lambda du, dv: X + np.column_stack([du * z[:, 0] / self.K[0, 0], dv * z[:, 0] / self.K[1, 1], np.zeros(len(X))])
        c = self.project(T_cr, X)[0]
        A = np.stack([(self.project(T_cr, at(4, 0))[0] - c) / 4, (self.project(T_cr, at(0, 4))[0] - c) / 4], 2)   # ref px -> px
        det = np.linalg.det(A)
        good = np.abs(det) > .1
        A[~good] = np.eye(2)
        gy, gx = np.mgrid[-hp:hp + 1, -hp:hp + 1]
        g = np.stack([gx.ravel(), gy.ravel()]).astype(float)
        o = (scale - 1) / 2                                            # pixel centres of the smaller picture
        m = np.linalg.inv(A) @ g + ((uv0 - o) / scale)[:, :, None]
        tpl = cv2.remap(ref, m[:, 0].reshape(-1, p).astype(np.float32), m[:, 1].reshape(-1, p).astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(-1, p, p)
        c = (c - o) / scale
        out, n = np.full((len(k), 2), np.nan), 2 * r + p
        for i in np.flatnonzero(good):
            if tpl[i].std() < 3:
                continue
            x, y = np.round(c[i])
            q = cv2.matchTemplate(cv2.getRectSubPix(img, (n, n), (float(x), float(y))), tpl[i], cv2.TM_CCOEFF_NORMED)
            b, a = divmod(int(q.argmax()), q.shape[1])
            best = q[b, a]
            if best < s.min_ncc or not (0 < a < 2 * r and 0 < b < 2 * r):
                continue
            q2 = q.copy()
            q2[max(0, b - 2):b + 3, max(0, a - 2):a + 3] = -1
            if q2.max() > s.unique * best:
                continue
            sub = lambda l, m_, h_: .5 * (l - h_) / (l - 2 * m_ + h_) if l - 2 * m_ + h_ < 0 else 0.
            out[i] = x - r + a + sub(q[b, a - 1], best, q[b, a + 1]), y - r + b + sub(q[b - 1, a], best, q[b + 1, a])
        return out * scale + o, np.isfinite(out[:, 0])

    def fit(self, X, uv, T_cr, px, least):
        rv, tv = cv2.Rodrigues(T_cr[:3, :3])[0], T_cr[:3, 3].reshape(3, 1).copy()
        ok, rv, tv, inl = cv2.solvePnPRansac(X, uv, self.K, None, rv, tv, useExtrinsicGuess=True, iterationsCount=200,
                                             reprojectionError=px, confidence=.999, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or inl is None or len(inl) < least or len(inl) < self.s.min_share * len(X):
            return None, None
        inl = inl.ravel()
        rv, tv = cv2.solvePnPRefineLM(X[inl], uv[inl], self.K, None, rv, tv)
        return geom.from_rvec(rv, tv), inl

    # ---------------------------------------------------------------- every keyframe
    def look(self, img):
        """Search the picture of the last move() for known views and correct. Returns how many helped."""
        s, helped, small = self.s, 0, None
        cand = []
        for v in self.views:
            if np.linalg.norm(v['T'][:3, 3] - self.T[:3, 3]) > s.forget_m:
                continue
            T_cr = geom.inv(self.T) @ v['T']
            if (T_cr[:3, :3] @ [0, 0, 1])[2] < .3:
                continue
            seen = self.visible(T_cr, v, img.shape)[1].sum()
            gain = np.trace((self.P - self.carry(v))[:3, :3])
            if seen >= 2 * s.min_inliers and gain > 0:
                cand.append((seen * gain / (gain + .02 ** 2), id(v), v))
        for _, _, v in sorted(cand, key=lambda c: -c[0])[:s.look_n]:
            T_cr = geom.inv(self.T) @ v['T']
            k = np.flatnonzero(self.visible(T_cr, v, img.shape)[1])
            if len(k) < s.min_inliers:
                continue
            z = np.median(self.project(T_cr, v['X'][k])[1][:, 2])
            P = clip(self.P - self.carry(v))
            r = 3 * self.K[0, 0] * (np.sqrt(np.linalg.eigvalsh(P[:3, :3])[-1]) / z + np.sqrt(P[3, 3]))
            q = dict(n=self.n, ref=v['n'], asked=len(k), r=float(r))
            self.log.append(q)
            if r > s.r_max:
                small = cv2.resize(img, None, fx=1 / s.coarse, fy=1 / s.coarse, interpolation=cv2.INTER_AREA) if small is None else small
                uv, ok = self.find(small, v['small'], v, T_cr, k, int(min(np.ceil(r / s.coarse), 40)), s.coarse)
                T1 = self.fit(v['X'][k[ok]], uv[ok], T_cr, 1.5 * s.coarse, s.min_inliers)[0] if ok.sum() >= s.min_inliers else None
                if T1 is None:
                    q['why'] = f'coarse {int(ok.sum())}'
                    continue
                T_cr = T1
                k = np.flatnonzero(self.visible(T_cr, v, img.shape)[1])
                if len(k) < s.min_inliers:
                    continue
                r = 2 * s.coarse
            uv, ok = self.find(img, v['img'], v, T_cr, k, int(np.clip(np.ceil(r), s.r_min, s.r_max)))
            q['found'] = int(ok.sum())
            if ok.sum() < s.min_inliers:
                q['why'] = 'few'
                continue
            T_new, inl = self.fit(v['X'][k[ok]], uv[ok], T_cr, s.ransac_px, s.min_inliers)
            if T_new is None:
                q['why'] = 'no fit'
                continue
            q['inliers'] = len(inl)
            helped += self.correct(v, T_new, k[ok][inl], q)
        return helped

    def carry(self, v):
        """Covariance of view v's place, felt at the camera: its turn moves us sideways."""
        F = np.eye(4)
        F[:3, 3] = np.cross(self.up, self.T[:3, 3] - v['T'][:3, 3])
        return F @ v['P'] @ F.T

    def correct(self, v, T_cr, k, q):
        s = self.s
        T = v['T'] @ geom.inv(T_cr)                                    # map <- camera, as this view has it
        X, Y = v['X'][k], v['X'][k] @ T_cr[:3, :3].T + T_cr[:3, 3]
        f, zi = self.K[0, 0], 1 / Y[:, 2]
        J = np.zeros((len(k), 2, 3))                                   # px per m of the point, camera frame
        J[:, 0, 0] = J[:, 1, 1] = f * zi
        J[:, 0, 2], J[:, 1, 2] = -f * Y[:, 0] * zi ** 2, -f * Y[:, 1] * zi ** 2
        hat = np.zeros((len(k), 3, 3))
        hat[:, 0, 1], hat[:, 0, 2], hat[:, 1, 2] = -Y[:, 2], Y[:, 1], -Y[:, 0]
        hat -= np.swapaxes(hat, 1, 2).copy()
        G = np.concatenate([-J, J @ hat], 2)                           # by moving, turning the camera (camera frame)
        far = np.einsum('kij,kj->ki', J, (X / X[:, 2:3]) @ T_cr[:3, :3].T) * v['sz'][k][:, None]   # its distance wrong by 1 sigma
        W = np.linalg.inv(s.px ** 2 * np.eye(2) + far[:, :, None] * far[:, None, :])
        cov = np.linalg.inv(np.einsum('kia,kij,kjb->ab', G, W, G) + 1e-9 * np.eye(6))
        B = np.zeros((4, 6))
        B[:3, :3], B[3, 3:] = T[:3, :3], self.up @ T[:3, :3]
        R = 2 * B @ cov @ B.T + np.diag(np.r_[np.full(3, s.floor_m ** 2), np.radians(s.floor_deg) ** 2])
        turn = imu.log(T[:3, :3] @ self.T[:3, :3].T)
        y = np.r_[T[:3, 3] - self.T[:3, 3], turn @ self.up]
        tilt = np.linalg.norm(turn - self.up * (turn @ self.up))
        D = clip(self.P - self.carry(v))
        chi = float(y @ np.linalg.solve(D + R, y))
        q.update(off_mm=float(1000 * np.linalg.norm(y[:3])), sd_mm=float(1000 * np.sqrt(np.trace(R[:3, :3]))), chi=chi, tilt=float(np.degrees(tilt)))
        if chi > s.gate or tilt > np.radians(2):
            q['why'] = 'does not fit'
            return False
        if s.doubt:
            R = R * max(1., chi / 4)
        D = clip(D - s.common * R)                                     # looking again and again does not make it exact
        G = D @ np.linalg.inv(D + (1 - s.common) * R)
        self.shift(G @ y)
        self.P = clip(self.P - G @ D)
        v['used'] += 1
        q['used'] = True
        return True

    def shift(self, d):
        here = self.T[:3, 3].copy()
        R = imu.exp1(self.up * d[3])
        self.C = geom.make_T(R, here - R @ here + d[:3]) @ self.C
        self.T = self.C @ self.last


def clip(P):
    w, V = np.linalg.eigh((P + P.T) / 2)
    return (V * np.maximum(w, 1e-12)) @ V.T

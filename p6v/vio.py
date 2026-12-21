"""Stereo VO + IMU: the windowed adjustment solves camera poses, points, speeds, gravity and the IMU's offsets together.

StereoVIO is StereoVO (vo.py) with three changes: the IMU predicts every picture's pose (and carries it when the view is
lost), keyframes come at least every `kf_max` pictures, and `adjust` adds the IMU between keyframes (imu.py). It runs as
plain VO, gyro-aided, until there are enough keyframes to find gravity and speed (`start`).
The oldest keyframe of the window keeps its place and heading; its tilt may still settle to gravity.
"""
from dataclasses import dataclass, field, replace

import cv2
import numpy as np

from . import ba, geom, imu
from .trust import Trust
from .vo import Settings, StereoVO

G0 = 9.81


@dataclass
class VioSettings(Settings):
    ba_window: int = 10
    kf_max: int = 6                      # pictures; at 20/s 0.3 s
    kf_least: int = 15                   # points a keyframe needs once the IMU runs along
    start_kfs: int = 8                   # keyframes before gravity and speed are looked for
    max_depth_m: float = 12.0
    tilt_sigma: float = .003             # rad per window: how freely the oldest keyframe's tilt settles
    v_sigma: float = .05                 # m/s, oldest keyframe's speed against its last estimate
    bg_sigma: float = .002               # rad/s, its gyro offset
    ba_sigma: float = .05                # m/s^2, its accelerometer offset
    g_sigma: float = .1                  # m/s^2, gravity against its last estimate at the start; / windows since then
    g_sigma_min: float = .002
    ba_zero_sigma: float = .3            # m/s^2: how large an accelerometer offset is believed at all
    carry: bool = True                   # fold a leaving keyframe into a prior on the rest instead of the sigmas above
    hold_g: bool = True                  # when carrying: gravity stays as found at the start, tilt settles to it. Free, it
                                         # and the map can turn together, which no reading contradicts
    start_v_sigma: float = .3            # the same three at the start, when carrying
    start_bg_sigma: float = .01
    start_ba_sigma: float = .2
    gate_px: float = 2.5                 # points farther than this from where the IMU puts them are left out as movers
                                         # (0: off); widened by the IMU's own uncertainty since the last solve:
    gate_forget: bool = True             # a point left out as a mover also loses its earlier sightings
    gate_hot_s: float = 0.6              # no new points for this long within gate_hot_px of a point left out
    gate_hot_px: int = 25
    gate_sigma: float = 3.0              # ... this many times the speed's (1.0 with a loose IMU, see loose_deg)
    gate_accel: float = .1               # ... and m/s^2 of tilt and offset error
    accel_noise: float = 0.0             # m/s^2/sqrt(Hz), if not 0: in place of noise.accel (motor vibration)
    loose_deg: float = 0.0               # how far the IMU swings against the cameras (dampers), 1 sigma per axis
    loose_mm: float = 0.0
    loose_hz: float = 15.0               # ... and how fast
    v_max: float = 20.0                  # m/s; beyond this, or these offsets, the estimate is nonsense: start again
    ba_max: float = 2.0
    bg_max: float = .3
    noise: imu.Noise = field(default_factory=imu.Noise)


def body(T_cw, T_ci):
    """Camera poses (.., 4, 4) world -> camera: IMU attitude and place in the world."""
    RT = np.swapaxes(T_cw[..., :3, :3], -1, -2)
    return RT @ T_ci[:3, :3], np.einsum('...ij,...j->...i', RT, T_ci[:3, 3] - T_cw[..., :3, 3])


def vi_adjust(T_cw, V, Bg, Ba, g, X, kf, lm, uv, ur, K, b, pre, T_ci, s, iters=8, g_sigma=.1,
              prior=None, leave=None):
    """Keyframe states (m): T_cw, speed V, offsets Bg, Ba; gravity g; points X. Sightings as in ba.bundle_adjust;
    pre: m-1 Preints. Returns the same states, err_px per sighting, info.
    prior: what an earlier call returned in info['prior'], on the first of these keyframes; without it the oldest
    keyframe is held by the sigmas in s. leave (k,): sightings to fold, with the oldest keyframe, into a new prior on the
    others (Schur complement); they must not be used again. The prior stays linearized where it was made."""
    T, V, Bg, Ba, g, X = (np.array(x, float) for x in (T_cw, V, Bg, Ba, g, X))
    m, n, N = len(T), len(X), 15 * len(T) + 3
    has_r = np.isfinite(ur)
    meas, sig = np.column_stack([uv, np.where(has_r, ur, 0)]), np.ones(len(kf))
    B, F = imu.Batch(pre), np.arange(m - 1)
    T0, V0, Bg0, Ba0, g0, up = T[0].copy(), V[0].copy(), Bg[0].copy(), Ba[0].copy(), g.copy(), g / np.linalg.norm(g)
    Rb0, pb0 = body(T0, T_ci)
    W0 = np.eye(3) / s.tilt_sigma + np.outer(up, up) * (1 / 1e-5 - 1 / s.tilt_sigma)       # heading held, tilt loose

    def shifted(T, V, Bg, Ba, g, d):
        """States moved by d (.., N): pose increments on the left of T_cw as in ba.py, the rest added."""
        k = d[..., :-3].reshape(d.shape[:-1] + (m, 15))
        E = imu.exp(k[..., :3])
        T2 = np.broadcast_to(np.eye(4), k.shape[:-1] + (4, 4)).copy()
        T2[..., :3, :3] = E @ T[:, :3, :3]
        T2[..., :3, 3] = np.einsum('...ij,...j->...i', E, np.broadcast_to(T[:, :3, 3], k.shape[:-1] + (3,))) + k[..., 3:6]
        return T2, V + k[..., 6:9], Bg + k[..., 9:12], Ba + k[..., 12:], g + d[..., -3:] * (not (s.carry and s.hold_g))

    def imu_res(T, V, Bg, Ba, g):
        """Between keyframes: (.., m-1, 15); leading axes are kept."""
        R, p = body(T, T_ci)
        lead = V.shape[:-2]
        flat = lambda x: x.reshape((-1,) + x.shape[len(lead) + 1:])
        f = np.broadcast_to(F, lead + (m - 1,)).reshape(-1)
        gg = np.broadcast_to(np.asarray(g)[..., None, :], lead + (m - 1, 3)).reshape(-1, 3)
        a = [flat(x[..., :-1, :, :] if x.ndim - len(lead) == 3 else x[..., :-1, :]) for x in (R, p, V, Bg, Ba)]
        c = [flat(x[..., 1:, :, :] if x.ndim - len(lead) == 3 else x[..., 1:, :]) for x in (R, p, V, Bg, Ba)]
        return B.residual(f, *a, *c, gg).reshape(lead + (m - 1, 15))

    def off(st):
        """How far the states are from where the prior was made, as increments."""
        P0, mp = prior['st'], prior['m']
        E = st[0][:mp, :3, :3] @ np.swapaxes(P0[0][:, :3, :3], 1, 2)
        dt = st[0][:mp, :3, 3] - np.einsum('kij,kj->ki', E, P0[0][:, :3, 3])
        k = np.column_stack([imu.log(E), dt] + [st[i][:mp] - P0[i] for i in (1, 2, 3)])
        return np.r_[k.ravel(), st[4] - P0[4]]

    def prior_res(T, V, Bg, Ba, g):
        if prior is not None:
            return prior['r'] + prior['J'] @ off((T, V, Bg, Ba, g))
        R, p = body(T[..., 0, :, :], T_ci)
        turn = imu.log(R @ Rb0.T)
        return np.concatenate([np.einsum('ij,...j->...i', W0, turn), (p - pb0) / 1e-4, (V[..., 0, :] - V0) / s.v_sigma,
                               (Bg[..., 0, :] - Bg0) / s.bg_sigma, (Ba[..., 0, :] - Ba0) / s.ba_sigma,
                               Ba[..., 0, :] / s.ba_zero_sigma, (g - g0) / g_sigma,
                               ((np.linalg.norm(g, axis=-1) - G0) / .005)[..., None]], -1)

    # which states each IMU link sees: only those columns are differentiated, all links at once
    h = np.tile(np.r_[[1e-6] * 3, [1e-6] * 3, [1e-5] * 3, [1e-6] * 3, [1e-5] * 3], 1)

    def jac(T, V, Bg, Ba, g):
        Jl, Jr, Jg = np.zeros((m - 1, 15, 15)), np.zeros((m - 1, 15, 15)), np.zeros((m - 1, 15, 3))
        D, tags = [], []
        for c in range(15):
            for par in (0, 1):                                         # even and odd keyframes apart: no link sees two
                d = np.zeros(N)
                d[:-3].reshape(m, 15)[par::2, c] = h[c]
                D += [d, -d]; tags.append((c, par))
        for c in range(3):
            d = np.zeros(N); d[N - 3 + c] = 1e-4
            D += [d, -d]; tags.append((c, None))
        r = imu_res(*shifted(T, V, Bg, Ba, g, np.array(D)))
        for q, (c, par) in enumerate(tags):
            dr = r[2 * q] - r[2 * q + 1]
            if par is None:
                Jg[:, :, c] = dr / 2e-4
            else:
                left = F % 2 == par
                Jl[left, :, c] = dr[left] / (2 * h[c]); Jr[~left, :, c] = dr[~left] / (2 * h[c])
        if prior is not None:
            return Jl, Jr, Jg, prior['J'], np.r_[np.arange(15 * prior['m']), N - 3 + np.arange(3)]
        D = np.zeros((36, N))
        idx = np.r_[np.arange(15), N - 3 + np.arange(3)]
        hh = np.r_[h, [1e-4] * 3]
        D[np.arange(18), idx], D[18 + np.arange(18), idx] = hh, -hh
        r = prior_res(*shifted(T, V, Bg, Ba, g, D))
        return Jl, Jr, Jg, ((r[:18] - r[18:]) / (2 * hh[:, None])).T, idx

    def total(st, X):
        r, Xc = ba._residuals(st[0], X, kf, lm, meas, has_r, K, b, sig)
        if not (Xc[:, 2] > 1e-3).all():
            return np.inf, None
        w, cost, _ = ba._robust(r, s.huber_px)
        ri, rp = imu_res(*st), prior_res(*st)
        return cost + (ri ** 2).sum() + (rp ** 2).sum(), (r, Xc, w, ri, rp)

    st = (T, V, Bg, Ba, g)
    cost, q = total(st, X)
    cost0, lam, steps = cost, 1e-4, 0
    pose = (15 * np.arange(m)[:, None] + np.arange(6)).ravel()
    for _ in range(iters):
        r, Xc, w, ri, rp = q
        Hpp, gp, Hll, gl, Wd = ba.normal_equations(st[0], Xc, r, w, kf, lm, has_r, K, b, sig, m, n)
        H, gr = np.zeros((N, N)), np.zeros(N)
        Jl, Jr, Jg, J0, i0 = jac(*st)
        for k in range(m - 1):
            i = np.r_[15 * k + np.arange(30), N - 3 + np.arange(3)]
            J = np.hstack([Jl[k], Jr[k], Jg[k]])
            H[np.ix_(i, i)] += J.T @ J
            gr[i] += J.T @ ri[k]
        H[np.ix_(i0, i0)] += J0.T @ J0
        gr[i0] += J0.T @ rp
        W2 = Wd.transpose(1, 2, 0, 3).reshape(6 * m, 3 * n)            # as one matrix: the products below are the slow part
        for a in range(m):
            H[15 * a:15 * a + 6, 15 * a:15 * a + 6] += Hpp[a]
            gr[15 * a:15 * a + 6] += gp[a]
        while True:
            Hinv = np.linalg.inv(Hll + lam * Hll * np.eye(3) + 1e-9 * np.eye(3))
            Y = (Wd.reshape(n, 6 * m, 3) @ Hinv).transpose(1, 0, 2).reshape(6 * m, 3 * n)
            S = H + np.diag(lam * np.diag(H) + 1e-9)
            S[np.ix_(pose, pose)] -= Y @ W2.T
            rhs = -gr
            rhs[pose] += Y @ gl.ravel()
            e = 1 / np.sqrt(np.maximum(np.diag(S), 1e-12))             # very unequal units: scale before solving
            d = e * np.linalg.solve(S * e[:, None] * e, rhs * e)
            dl = np.einsum('nij,nj->ni', Hinv, -gl - (d[pose] @ W2).reshape(n, 3))
            st2, X2 = shifted(*st, d), X + dl
            cost2, q2 = total(st2, X2)
            if cost2 < cost:
                gain, st, X, q, cost = cost - cost2, st2, X2, q2, cost2
                lam, steps = max(lam / 5, 1e-9), steps + 1
                break
            lam *= 5
            if lam > 1e4:
                break
        if lam > 1e4 or gain < 1e-4 * cost:
            break
    r, Xc, w, ri, rp = q
    # how well the newest keyframe is known (1 sigma, from the last step's equations, without damping)
    Hinv = np.linalg.inv(Hll + 1e-6 * np.eye(3))
    S = H + 1e-9 * np.eye(N)
    S[np.ix_(pose, pose)] -= (Wd.reshape(n, 6 * m, 3) @ Hinv).transpose(1, 0, 2).reshape(6 * m, 3 * n) @ W2.T
    e, k = 1 / np.sqrt(np.maximum(np.diag(S), 1e-9)), 15 * (m - 1)
    C = np.linalg.pinv(S * e[:, None] * e, hermitian=True, rcond=1e-13)[k:k + 9, k:k + 9] * e[k:k + 9, None] * e[k:k + 9]
    sd = [float(np.sqrt(max(0, np.trace(C[i:i + 3, i:i + 3])))) for i in (0, 3, 6)]
    links = (ri[:, :9] ** 2).sum(1) / 9
    info = dict(sd_rot=sd[0], sd_pos=sd[1], sd_v=sd[2], link_new=float(links[-1]), link_max=float(links.max()),
                vis_cost=float(r.ravel() @ r.ravel() / max(1, len(kf))), cost0=float(cost0), cost=float(cost), steps=steps, obs=len(kf), imu_cost=float((ri ** 2).sum() / max(1, 9 * (m - 1))))
    if leave is not None:
        H, gr = np.zeros((N, N)), np.zeros(N)
        Jl, Jr, Jg, J0, i0 = jac(*st)
        i, J = np.r_[np.arange(30), N - 3 + np.arange(3)], np.hstack([Jl[0], Jr[0], Jg[0]])
        for i, J, e in ((i, J, ri[0]), (i0, J0, rp)):
            H[np.ix_(i, i)] += J.T @ J
            gr[i] += J.T @ e
        if leave.any():
            u, l2 = np.unique(lm[leave], return_inverse=True)
            Hpp, gp, Hll, gl, Wd = ba.normal_equations(st[0], Xc[leave], r[leave], w[leave], kf[leave], l2, has_r[leave], K, b,
                                                       sig[leave], m, len(u))
            for a in range(m):
                H[15 * a:15 * a + 6, 15 * a:15 * a + 6] += Hpp[a]
                gr[15 * a:15 * a + 6] += gp[a]
            Hinv = np.linalg.inv(Hll + 1e-6 * np.eye(3))
            Y = (Wd.reshape(len(u), 6 * m, 3) @ Hinv).transpose(1, 0, 2).reshape(6 * m, -1)
            H[np.ix_(pose, pose)] -= Y @ Wd.transpose(1, 2, 0, 3).reshape(6 * m, -1).T
            gr[pose] -= Y @ gl.ravel()
        e = 1 / np.sqrt(np.maximum(np.diag(H), 1e-9))
        Hs, gs = H * e[:, None] * e, gr * e
        A = np.linalg.solve(Hs[:15, :15] + 1e-12 * np.eye(15), np.column_stack([Hs[:15, 15:], gs[:15]]))
        Hs, gs, e = Hs[15:, 15:] - Hs[15:, :15] @ A[:, :-1], gs[15:] - Hs[15:, :15] @ A[:, -1], e[15:]
        val, vec = np.linalg.eigh((Hs + Hs.T) / 2)
        ok = val > 1e-10
        val, vec = np.sqrt(val[ok]), vec[:, ok]
        info['prior'] = dict(m=m - 1, st=tuple(x[1:].copy() for x in st[:4]) + (st[4].copy(),),
                             J=val[:, None] * vec.T / e, r=vec.T @ gs / val)
    return st, X, np.linalg.norm(r, axis=1), info


def start(T_cw, pre, T_ci, ba_sigma=.1):
    """Speeds (m, 3), gravity (3) and accelerometer offset from keyframe poses alone: linear least squares. The Preints
    must already use a good gyro offset. Returns V, g, ba, misfit (m/s and m mixed, rms)."""
    m = len(T_cw)
    R, p = body(np.asarray(T_cw), T_ci)
    A, y = [], []
    for k, q in enumerate(pre):
        a = np.zeros((6, 3 * m + 6))
        a[:3, 3 * k:3 * k + 3], a[:3, -6:-3], a[:3, -3:] = np.eye(3) * q.dt, .5 * q.dt ** 2 * np.eye(3), R[k] @ q.Jpa
        a[3:, 3 * k:3 * k + 3], a[3:, 3 * k + 3:3 * k + 6] = -np.eye(3), np.eye(3)
        a[3:, -6:-3], a[3:, -3:] = -q.dt * np.eye(3), -R[k] @ q.Jva
        w = np.r_[[1 / .005] * 3, [1 / .02] * 3]                       # place trusted to 5 mm, speed change to 2 cm/s
        A.append(a * w[:, None]); y.append(np.r_[p[k + 1] - p[k] - R[k] @ q.dp, R[k] @ q.dv] * w)
    z = np.zeros((3, 3 * m + 6)); z[:, -3:] = np.eye(3) / ba_sigma
    A, y = np.vstack(A + [z]), np.r_[np.concatenate(y), np.zeros(3)]
    x = np.linalg.lstsq(A, y, rcond=None)[0]
    return x[:3 * m].reshape(m, 3), x[-6:-3], x[-3:], float(np.sqrt(np.mean((A @ x - y) ** 2)))


class StereoVIO(StereoVO):
    def __init__(self, K, baseline, T_ci, settings=None):
        """T_ci: (rectified left) camera <- IMU."""
        super().__init__(K, baseline, settings or VioSettings())
        s, two = self.s, 2 ** .5                                       # both ends of a link swing
        s.noise = replace(s.noise, accel=s.accel_noise or s.noise.accel, loose_rot=two * np.radians(s.loose_deg),
                          loose_v=two * s.loose_mm / 1000 * 2 * np.pi * s.loose_hz, loose_p=two * s.loose_mm / 1000)
        self.restarts = 0
        self.leaving = None                                            # a list: keyframes that leave the window go here (memory.py)
        self.T_ci, self.t, self.now = np.asarray(T_ci, float), np.zeros(0), None
        self.w, self.a = np.zeros((0, 3)), np.zeros((0, 3))
        self.bg, self.ba, self.g, self.v = np.zeros(3), np.zeros(3), None, None        # v: speed at the last picture
        self.pre, self.windows, self.vi_log, self.kf_t, self.signs = [], 0, [], [], []
        self.hot = []                                                  # (time, places) of points left out as movers
        self.free, self.gated = None, 0                                # IMU alone since the last solve: R, p, v, seconds
        self.trust = Trust()                                           # .level, .why, .speed_sd after each picture
        self.prior, self.first, self.spent = None, 0, np.zeros(0, bool)  # carrying: window start, points folded away

    def add_imu(self, t, w, a):
        self.t, self.w, self.a = np.r_[self.t, np.atleast_1d(t)], np.vstack([self.w, w]), np.vstack([self.a, a])

    def between(self, t0, t1):
        """Preint of the readings from t0 to t1, or None if they do not cover it."""
        if len(self.t) < 2 or self.t[0] > t0 or self.t[-1] < t1 or t1 <= t0:
            return None
        k = np.r_[t0, self.t[(self.t > t0 + 1e-6) & (self.t < t1 - 1e-6)], t1]
        if np.diff(k).max() > .05:
            return None
        f = lambda y: np.column_stack([np.interp(k, self.t, y[:, i]) for i in range(3)])
        return imu.Preint(k, f(self.w), f(self.a), self.bg, self.ba, self.s.noise)

    def process(self, L, R, t):
        last, self.now = self.now, t
        u, _, vt = np.linalg.svd(self.T[:3, :3])                       # coasting multiplies rounding errors by 3 per picture
        self.T[:3, :3] = u @ vt
        step = q = None
        if last is not None:
            q = self.between(last, t)
            if q is not None:
                Rb, p = body(geom.inv(self.T), self.T_ci)
                if self.g is not None:
                    R1, p1, v1 = q.predict(Rb, p, self.v, self.g)
                    if self.free is None:
                        self.free = (Rb, p, self.v, 0.)
                    self.v = v1
                    self.free = q.predict(*self.free[:3], self.g) + (self.free[3] + q.dt,)
                    step = geom.inv(self.T) @ geom.make_T(R1, p1) @ geom.inv(self.T_ci)
                else:
                    step = self.vel.copy()
                    step[:3, :3] = self.T_ci[:3, :3] @ q.dR @ self.T_ci[:3, :3].T
        T_pred, had, v_pred = None if step is None or self.g is None else self.T @ step, len(self.tr_id), self.v
        n_win, self.gated, n_kf = len(self.vi_log), 0, len(self.kfs)
        self.kf_least = self.s.kf_least if self.g is not None else 0     # blind: carry on with the IMU, keep the window
        f = super().process(L, R, step=step)
        if self.leaving is not None and len(self.kfs) > n_kf:
            self.kfs[-1]['img'] = L
        self.sign(f, T_pred, had, v_pred, 0 if last is None else t - last, self.vi_log[-1] if len(self.vi_log) > n_win else None)
        keep = self.t > min([t] + [x for x in self.kf_t[-1:] if x is not None]) - .05
        if keep.sum() < .7 * len(keep):
            self.t, self.w, self.a = self.t[keep], self.w[keep], self.a[keep]
        return f

    def corners(self, img, x_min=0, mask=None, per_cell=None):
        """As StereoVO.corners, but not where movers were seen a moment ago."""
        self.hot = [h for h in self.hot if self.now - h[0] < self.s.gate_hot_s]
        if self.hot:
            mask = np.full(img.shape, 255, np.uint8) if mask is None else mask
            for x, y in np.unique(np.vstack([h[1] for h in self.hot]) // 8, axis=0) * 8 + 4:
                cv2.circle(mask, (int(x), int(y)), self.s.gate_hot_px, 0, -1)
        return super().corners(img, x_min, mask, per_cell)

    def pose(self, P, uv, T_cw_guess):
        """As StereoVO.pose, but points the IMU contradicts are left out first: they move."""
        s = self.s
        if not s.gate_px or self.g is None or self.free is None or not len(P):
            return super().pose(P, uv, T_cw_guess)
        R, p, _, tau = self.free
        T = self.T_ci @ geom.inv(geom.make_T(R, p))
        Xc = P @ T[:3, :3].T + T[:3, 3]
        z = np.maximum(Xc[:, 2], .05)
        off = np.hypot(self.K[0, 0] * Xc[:, 0] / z + self.K[0, 2] - uv[:, 0], self.K[1, 1] * Xc[:, 1] / z + self.K[1, 2] - uv[:, 1])
        slack = s.gate_sigma * self.trust.sd_v * tau + .5 * s.gate_accel * tau ** 2
        ok = (Xc[:, 2] > .05) & (off < s.gate_px + self.K[0, 0] * slack / z)
        self.gated = int((~ok).sum())
        if s.gate_hot_s and self.gated:
            self.hot.append((self.now, uv[~ok]))
        if s.gate_forget and self.gated:
            self.spent = np.r_[self.spent, np.zeros(len(self.X) - len(self.spent), bool)]
            self.spent[self.tr_id[~ok]] = True
        T_cw, fit = super().pose(P[ok], uv[ok], T_cw_guess)
        if T_cw is None:                                               # lost: the movers must not get into the next keyframe
            self.tr_id, self.tr_uv = self.tr_id[ok], self.tr_uv[ok]
            return None, fit
        full = np.zeros(len(P), bool)
        full[np.flatnonzero(ok)[fit]] = True
        return T_cw, full

    def sign(self, f, T_pred, had, v_pred, dt, win):
        """Warning signs of this picture, for the trust signal (trust.py)."""
        h, w = self.prev.shape
        uv = self.tr_uv
        cells = len(set(zip((uv[:, 0] * 8 / w).astype(int), (uv[:, 1] * 5 / h).astype(int)))) if len(uv) else 0
        q = dict(ok=bool(f.ok), low=bool(f.low), inliers=int(f.inliers), had=int(had), gated=self.gated, cells=cells, kf=bool(f.keyframe), dt=dt, started=self.g is not None)
        if T_pred is not None and v_pred is not None:                  # vision (and the solve) against the IMU's step
            q['step_mm'] = float(1000 * np.linalg.norm(f.T_world_cam[:3, 3] - T_pred[:3, 3]))
            q['step_deg'] = float(np.degrees(geom.rotation_angle(T_pred[:3, :3].T @ f.T_world_cam[:3, :3])))
            q['dv'] = float(np.linalg.norm(self.v - v_pred)) if self.v is not None else 0.
        if win and 'sd_v' in win:
            q.update({k: win[k] for k in ('sd_rot', 'sd_pos', 'sd_v', 'link_new', 'link_max', 'vis_cost', 'imu_cost', 'dropped')})
        f.trust = q['trust'] = self.trust.update(q)
        if self.trust.why:
            q['why'] = self.trust.why
        self.signs.append(q)

    # called by keyframe() when the new one is in self.kfs
    def adjust(self):
        s = self.s
        n = len(self.kfs)                                              # pre[i]: from keyframe i to i + 1
        self.kf_t += [None] * (n - 1 - len(self.kf_t))                 # keyframes that came without adjust
        self.pre += [None] * (n - 2 - len(self.pre))
        self.pre.append(self.between(self.kf_t[-1], self.now) if self.kf_t[-1] is not None else None)
        self.kf_t.append(self.now)
        self.kfs[-1].update(v=None if self.v is None else self.v.copy(), bg=self.bg.copy(), ba=self.ba.copy())
        if self.g is None:
            super().adjust()
            self.try_start()
            return
        m = min(len(self.kfs) - self.first if s.carry else s.ba_window, len(self.kfs), 1 + next((i for i, x in enumerate(self.pre[::-1]) if x is None), len(self.pre)))
        if m < 3 or (s.carry and m < len(self.kfs) - self.first):      # readings missing: go on without, start again
            self.g = self.v = self.prior = None
            super().adjust()
            return
        self.solve(m)

    def solve(self, m):
        s, win, pre = self.s, self.kfs[-m:], self.pre[-(m - 1):]
        kf = np.concatenate([np.full(len(k['ids']), i) for i, k in enumerate(win)])
        ids, uv, ur = np.concatenate([k['ids'] for k in win]), np.vstack([k['uv'] for k in win]), np.concatenate([k['ur'] for k in win])
        dims = np.bincount(ids, weights=2 + np.isfinite(ur), minlength=len(self.X))
        T_cw = np.array([geom.inv(k['T_wc']) for k in win])
        z = np.einsum('kj,kj->k', T_cw[kf, 2, :3], self.X[ids]) + T_cw[kf, 2, 3]
        self.spent = np.r_[self.spent, np.zeros(len(self.X) - len(self.spent), bool)]
        use = (dims[ids] >= 3) & (z > .05) & ~self.spent[ids]
        kf, ids, uv, ur = kf[use], ids[use], uv[use], ur[use]
        pts, lm = np.unique(ids, return_inverse=True)
        self.windows += 1
        s1, leave = s, None
        if s.carry:
            if self.prior is None:
                s1 = replace(s, v_sigma=s.start_v_sigma, bg_sigma=s.start_bg_sigma, ba_sigma=s.start_ba_sigma, tilt_sigma=.05)
            if m >= s.ba_window:                                       # tracks of the oldest keyframe that have ended
                leave = np.isin(ids, np.setdiff1d(win[0]['ids'], win[-1]['ids']))
        st, Xp, err, info = vi_adjust(T_cw, [k['v'] for k in win], [k['bg'] for k in win], [k['ba'] for k in win], self.g,
                                      self.X[pts], kf, lm, uv, ur, self.K, self.b, pre, self.T_ci, s1,
                                      g_sigma=s.g_sigma if s.carry else max(s.g_sigma_min, s.g_sigma / self.windows),
                                      prior=self.prior if s.carry else None, leave=leave)
        if leave is not None and self.leaving is not None and 'img' in win[0]:
            k = win[0]
            mine = np.isin(k['ids'], pts)                              # not the movers
            i = k['ids'][mine]
            X = self.X.copy()
            X[pts] = Xp
            self.leaving.append(dict(img=k.pop('img'), T=geom.inv(st[0][0]), uv=k['uv'][mine], X=X[i], n=k['frame'],
                                     seen=np.bincount(ids, minlength=len(X))[i]))
        if leave is not None:
            self.prior, self.first = info.pop('prior'), self.first + 1
            self.spent[ids[leave]] = True
        T_cw, V, Bg, Ba, self.g = st
        self.X[pts], self.free = Xp, None
        for k, T, v, bg, b_a in zip(win, T_cw, V, Bg, Ba):
            k.update(T_wc=geom.inv(T), v=v.copy(), bg=bg.copy(), ba=b_a.copy())
        self.T, self.v, self.bg, self.ba = win[-1]['T_wc'].copy(), V[-1].copy(), Bg[-1].copy(), Ba[-1].copy()
        if not (np.linalg.norm(self.v) < s.v_max and np.abs(self.ba).max() < s.ba_max and np.abs(self.bg).max() < s.bg_max):
            self.g = self.v = self.prior = self.free = None            # try_start needs start_kfs new links
            self.pre = [None] * len(self.pre)
            self.vel, self.restarts = np.eye(4), self.restarts + 1
            self.vi_log.append(dict(frame=self.n, restart=True))
            return
        for k, q in zip(win, pre):                                     # offsets moved far from those used: fold again
            if np.abs(k['bg'] - q.bg).max() > .005 or np.abs(k['ba'] - q.ba).max() > .05:
                q.integrate(k['bg'], k['ba'])
        bad = pts[lm[(kf == m - 1) & (err > s.ba_drop_px)]]
        if len(bad):
            ok = ~np.isin(self.tr_id, bad)
            self.tr_id, self.tr_uv = self.tr_id[ok], self.tr_uv[ok]
        self.vi_log.append(dict(frame=self.n, **info, bg=self.bg.tolist(), ba=self.ba.tolist(), g=self.g.tolist(), dropped=int(len(bad))))

    def try_start(self):
        s, m = self.s, self.s.start_kfs
        if len(self.kfs) < m or any(q is None for q in self.pre[-(m - 1):]):
            return
        win, pre = self.kfs[-m:], self.pre[-(m - 1):]
        T_cw = np.array([geom.inv(k['T_wc']) for k in win])
        R, _ = body(T_cw, self.T_ci)
        for _ in range(3):                                             # gyro offset from the turns between keyframes
            A = np.vstack([q.JRg for q in pre])
            y = np.concatenate([imu.log(q.dR.T @ R[k].T @ R[k + 1]) for k, q in enumerate(pre)])
            bg = pre[0].bg + np.linalg.lstsq(A, y, rcond=None)[0]
            for q in pre:
                q.integrate(bg, np.zeros(3))
        V, g, b_a, miss = start(T_cw, pre, self.T_ci)
        ok = abs(np.linalg.norm(g) - G0) < .5 and np.abs(b_a).max() < .5
        self.vi_log.append(dict(frame=self.n, start=bool(ok), g=g.tolist(), bg=bg.tolist(), ba=b_a.tolist(), miss=miss))
        self.bg = bg
        if not ok:
            return
        self.g, self.ba = g * G0 / np.linalg.norm(g), b_a
        for k, v in zip(win, V):
            k.update(v=v, bg=bg.copy(), ba=b_a.copy())
        for q in pre:
            q.integrate(bg, b_a)
        self.prior, self.first = None, len(self.kfs) - m
        self.solve(m)

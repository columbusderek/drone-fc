"""Windowed bundle adjustment for the stereo VO (plan Step 8): keyframe poses and 3D points together.

Each observation is a point seen in a keyframe's rectified left image (u, v) and, where it was matched, its
column in the right image (ur, same row; the right camera sits `b` along the left camera's x). Levenberg-Marquardt
with Huber weights; the 3x3 point blocks are eliminated (Schur complement), so the solve is only 6 x keyframes.
Poses are T_cw (world -> camera) and get left increments: T_cw <- Exp(w, t) T_cw.
"""
import cv2
import numpy as np


def skew(v):
    """(k,3) -> (k,3,3)."""
    z = np.zeros(len(v))
    return np.stack([np.stack([z, -v[:, 2], v[:, 1]], 1), np.stack([v[:, 2], z, -v[:, 0]], 1),
                     np.stack([-v[:, 1], v[:, 0], z], 1)], 1)


def exp_left(d):
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.asarray(d[:3], float))[0]
    T[:3, 3] = d[3:]
    return T


def _project(T, X, kf, lm, K, b):
    Xc = np.einsum('kij,kj->ki', T[kf, :3, :3], X[lm]) + T[kf, :3, 3]
    z = Xc[:, 2]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    p = np.stack([fx * Xc[:, 0] / z + cx, fy * Xc[:, 1] / z + cy, fx * (Xc[:, 0] - b) / z + cx], 1)
    return p, Xc


def _residuals(T, X, kf, lm, meas, has_r, K, b, sig):
    p, Xc = _project(T, X, kf, lm, K, b)
    r = (p - meas) / sig[:, None]
    r[~has_r, 2] = 0
    return r, Xc


def _robust(r, k):
    e = np.linalg.norm(r, axis=1)
    w = np.where(e <= k, 1.0, k / np.maximum(e, 1e-12))
    cost = np.where(e <= k, e ** 2, 2 * k * e - k * k)
    return w, cost.sum(), e


def normal_equations(T, Xc, r, w, kf, lm, has_r, K, b, sig, m, n):
    """Weighted normal equations of the sightings: pose blocks Hpp (m,6,6), gp, point blocks Hll (n,3,3), gl, and the
    coupling Wd (n,m,6,3)."""
    fx, fy = K[0, 0], K[1, 1]
    z = Xc[:, 2]
    J = np.zeros((len(kf), 3, 3))
    J[:, 0, 0] = fx / z; J[:, 0, 2] = -fx * Xc[:, 0] / z ** 2
    J[:, 1, 1] = fy / z; J[:, 1, 2] = -fy * Xc[:, 1] / z ** 2
    J[:, 2, 0] = fx / z; J[:, 2, 2] = -fx * (Xc[:, 0] - b) / z ** 2
    J[~has_r, 2] = 0
    J /= sig[:, None, None]
    Jp = np.concatenate([-J @ skew(Xc), J], 2)                    # (k,3,6)
    Jl = J @ T[kf, :3, :3]                                        # (k,3,3)
    wr = w[:, None] * r
    Hpp = np.zeros((m, 6, 6)); gp = np.zeros((m, 6))
    Hll = np.zeros((n, 3, 3)); gl = np.zeros((n, 3))
    np.add.at(Hpp, kf, w[:, None, None] * np.einsum('kri,krj->kij', Jp, Jp))
    np.add.at(gp, kf, np.einsum('kri,kr->ki', Jp, wr))
    np.add.at(Hll, lm, w[:, None, None] * np.einsum('kri,krj->kij', Jl, Jl))
    np.add.at(gl, lm, np.einsum('kri,kr->ki', Jl, wr))
    Wd = np.zeros((n, m, 6, 3))
    Wd[lm, kf] = w[:, None, None] * np.einsum('kri,krj->kij', Jp, Jl)
    return Hpp, gp, Hll, gl, Wd


def bundle_adjust(T_cw, X, kf, lm, uv, ur, K, b, fixed=1, iters=10, huber_px=1.0, sigma=None):
    """T_cw (m,4,4); X (n,3); per observation: keyframe index kf (k,), point index lm (k,), uv (k,2), ur (k,) nan
    where the right eye has no match; sigma (k,) the sighting's uncertainty in px units (1 = normal; larger for
    sightings taken while the image moved fast). Poses [0:fixed] are held (gauge). Points need >= 3 measured
    coordinates. Errors returned are in pixels.
    Returns (T_cw, X, err_px per observation, info)."""
    T, X = np.array(T_cw, float), np.array(X, float)
    kf, lm = np.asarray(kf), np.asarray(lm)
    m, n = len(T), len(X)
    has_r = np.isfinite(ur)
    meas = np.column_stack([uv, np.where(has_r, ur, 0)])
    free = np.arange(fixed, m)
    sig = np.ones(len(kf)) if sigma is None else np.asarray(sigma, float)
    r, Xc = _residuals(T, X, kf, lm, meas, has_r, K, b, sig)
    w, cost, _ = _robust(r, huber_px)
    cost0, lam, steps = cost, 1e-3, 0
    for _ in range(iters):
        Hpp, gp, Hll, gl, Wd = normal_equations(T, Xc, r, w, kf, lm, has_r, K, b, sig, m, n)
        while True:
            Hll_d = Hll + lam * Hll * np.eye(3) + 1e-9 * np.eye(3)
            Hinv = np.linalg.inv(Hll_d)
            Hpp_d = Hpp + lam * Hpp * np.eye(6) + 1e-9 * np.eye(6)
            Y = np.einsum('naij,njk->naik', Wd, Hinv)                  # W Hll^-1, per point
            S = -np.einsum('naik,nbjk->aibj', Y, Wd)
            for a in range(m):
                S[a, :, a, :] += Hpp_d[a]
            rhs = -gp + np.einsum('naik,nk->ai', Y, gl)
            S = S[free][:, :, free].reshape(6 * len(free), 6 * len(free))
            dp = np.zeros((m, 6))
            dp[free] = np.linalg.solve(S, rhs[free].ravel()).reshape(-1, 6)
            dl = np.einsum('nij,nj->ni', Hinv, -gl - np.einsum('naij,ai->nj', Wd, dp))
            T2 = np.array([exp_left(d) @ Ti for d, Ti in zip(dp, T)])
            X2 = X + dl
            r2, Xc2 = _residuals(T2, X2, kf, lm, meas, has_r, K, b, sig)
            ok_z = (Xc2[:, 2] > 1e-3).all()
            w2, cost2, _ = _robust(r2, huber_px) if ok_z else (None, np.inf, None)
            if cost2 < cost:
                T, X, r, Xc, w, cost = T2, X2, r2, Xc2, w2, cost2
                lam = max(lam / 3, 1e-7)
                steps += 1
                break
            lam *= 4
            if lam > 1e4:
                break
        if lam > 1e4 or abs(cost0 - cost) < 1e-9:
            break
        if np.abs(dp).max() < 1e-7 and np.abs(dl).max() < 1e-7:
            break
    err = np.linalg.norm(r * sig[:, None], axis=1)
    return T, X, err, dict(cost0=float(cost0), cost=float(cost), steps=steps, obs=len(kf), points=n, poses=m)

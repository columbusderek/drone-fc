"""IMU readings between two pictures, folded into one measurement (preintegration, Forster et al. 2017), and the
residuals it gives between two keyframes.

Body = IMU axes. World = the VO's. A reading: turn rate w (rad/s), specific force a (m/s^2, still and level: +g up).
Turn dR = Ri' Rj, speed change dv = Ri' (vj - vi - g dt), distance dp = Ri' (pj - pi - vi dt - g dt^2 / 2).
"""
from dataclasses import dataclass

import cv2
import numpy as np

exp1 = lambda v: cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


@dataclass
class Noise:
    """Densities. EuRoC's data sheet values times 3 by default: vibration and timing are not in a data sheet."""
    gyro: float = 3 * 1.7e-4             # rad/s/sqrt(Hz)
    accel: float = 3 * 2.0e-3            # m/s^2/sqrt(Hz)
    gyro_walk: float = 2e-5              # rad/s^2/sqrt(Hz)
    accel_walk: float = 3e-3             # m/s^3/sqrt(Hz)
    loose_rot: float = 0.0               # the IMU swings against the cameras (dampers): rad, m/s, m, 1 sigma per link;
    loose_v: float = 0.0                 # unlike the above these do not grow with time
    loose_p: float = 0.0


def hat(v):
    """(..., 3) -> (..., 3, 3)."""
    v = np.asarray(v, float)
    H = np.zeros(v.shape + (3,))
    H[..., 0, 1], H[..., 0, 2], H[..., 1, 2] = -v[..., 2], v[..., 1], -v[..., 0]
    H[..., 1, 0], H[..., 2, 0], H[..., 2, 1] = v[..., 2], -v[..., 1], v[..., 0]
    return H


def exp(v):
    """(..., 3) -> (..., 3, 3)."""
    v = np.asarray(v, float)
    a2 = (v ** 2).sum(-1)[..., None, None]
    a = np.sqrt(a2)
    small = a < 1e-4
    a_ = np.where(small, 1, a)
    s = np.where(small, 1 - a2 / 6, np.sin(a_) / a_)
    c = np.where(small, .5 - a2 / 24, (1 - np.cos(a_)) / a_ ** 2)
    H = hat(v)
    return np.eye(3) + s * H + c * H @ H


def log(R):
    """(..., 3, 3) -> (..., 3), for turns well below 180 deg."""
    c = np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1)
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1) / 2
    s = np.linalg.norm(v, axis=-1)
    k = np.where(s < 1e-7, 1.0, np.arctan2(s, c) / np.where(s < 1e-7, 1, s))
    return v * k[..., None]


class Preint:
    """t (n,), w and a (n, 3): readings from the first picture's time to the second's, both ends included."""

    def __init__(self, t, w, a, bg, ba, noise=None):
        self.t, self.w, self.a, self.noise = np.asarray(t, float), np.asarray(w, float), np.asarray(a, float), noise or Noise()
        self.integrate(bg, ba)

    def integrate(self, bg, ba):
        self.bg, self.ba = np.array(bg, float), np.array(ba, float)
        q = self.noise
        R, v, p, P = np.eye(3), np.zeros(3), np.zeros(3), np.zeros((9, 9))
        JRg, Jvg, Jva, Jpg, Jpa = (np.zeros((3, 3)) for _ in range(5))
        dts = np.diff(self.t)
        W, A = (self.w[:-1] + self.w[1:]) / 2 - self.bg, (self.a[:-1] + self.a[1:]) / 2 - self.ba
        I, step, half, HA = np.eye(3), exp(W * dts[:, None]), exp(W * dts[:, None] / 2), hat(A)
        for k, dt in enumerate(dts):
            Rm = R @ half[k]                                           # force turned by the middle attitude
            acc, RA, E = Rm @ A[k], Rm @ HA[k], step[k].T
            F = np.eye(9)
            F[:3, :3] = E
            F[3:6, :3], F[6:, :3], F[6:, 3:6] = -RA * dt, -.5 * RA * dt * dt, I * dt
            P = F @ P @ F.T
            P[:3, :3] += I * q.gyro ** 2 * dt
            P[3:6, 3:6] += I * q.accel ** 2 * dt
            P[6:, 6:] += I * q.accel ** 2 * dt ** 3 / 4 + 1e-16 * I
            Jm = half[k].T @ JRg - I * dt / 2                          # attitude's share at the middle
            Jpg += Jvg * dt - .5 * RA * dt * dt @ Jm
            Jpa += Jva * dt - .5 * Rm * dt * dt
            Jvg -= RA * dt @ Jm
            Jva -= Rm * dt
            JRg = E @ JRg - (I - hat(W[k]) * dt / 2) * dt
            p = p + v * dt + .5 * acc * dt * dt
            v = v + acc * dt
            R = R @ step[k]
        self.dt, self.dR, self.dv, self.dp, self.P = float(self.t[-1] - self.t[0]), R, v, p, P
        self.JRg, self.Jvg, self.Jva, self.Jpg, self.Jpa = JRg, Jvg, Jva, Jpg, Jpa
        C = np.zeros((15, 15))
        C[:9, :9] = P + np.diag(np.repeat([q.loose_rot ** 2, q.loose_v ** 2, q.loose_p ** 2], 3))
        C[9:12, 9:12], C[12:, 12:] = I * q.gyro_walk ** 2 * self.dt, I * q.accel_walk ** 2 * self.dt
        self.L = np.linalg.inv(np.linalg.cholesky(C))                  # residual x L has unit covariance

    def predict(self, R, p, v, g):
        """State at the second picture from the one at the first (body <- as in the module text)."""
        return R @ self.dR, p + v * self.dt + .5 * g * self.dt ** 2 + R @ self.dp, v + g * self.dt + R @ self.dv


class Batch:
    """Several Preints as arrays, to get many residuals at once."""

    def __init__(self, pre):
        for k in ('dR', 'dv', 'dp', 'JRg', 'Jvg', 'Jva', 'Jpg', 'Jpa', 'bg', 'ba', 'L', 'dt'):
            setattr(self, k, np.array([getattr(p, k) for p in pre]))

    def residual(self, f, Ri, pi, vi, bgi, bai, Rj, pj, vj, bgj, baj, g):
        """f: which Preint each row uses. Whitened, (rows, 15)."""
        mv = lambda M, v: np.einsum('kij,kj->ki', M, v)
        dg, da, dt, RT = bgi - self.bg[f], bai - self.ba[f], self.dt[f][:, None], np.swapaxes(Ri, 1, 2)
        rR = log(np.swapaxes(self.dR[f] @ exp(mv(self.JRg[f], dg)), 1, 2) @ RT @ Rj)
        rv = mv(RT, vj - vi - g * dt) - self.dv[f] - mv(self.Jvg[f], dg) - mv(self.Jva[f], da)
        rp = mv(RT, pj - pi - vi * dt - .5 * g * dt * dt) - self.dp[f] - mv(self.Jpg[f], dg) - mv(self.Jpa[f], da)
        return mv(self.L[f], np.concatenate([rR, rv, rp, bgj - bgi, baj - bai], 1))

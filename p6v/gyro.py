"""Gyro as a helper for the VO: how far the camera turned between two pictures.

The turn is used as the starting guess for tracking and for the pose (vo.StereoVO.process(..., dR=...)); the VO still
measures the motion itself. The gyro's zero error (bias) is learned from the VO's own turns, slowly, so that one bad
picture cannot spoil it.
"""
import cv2
import numpy as np

exp = lambda v: cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]
log = lambda R: cv2.Rodrigues(np.asarray(R, float))[0][:, 0]


class GyroAid:
    def __init__(self, R_cam_imu, tau_s=5.0, max_fix=.1):
        """R_cam_imu turns vectors from the IMU's axes to the (rectified) camera's. tau_s: how slowly the bias follows;
        max_fix: most a single picture may ask for (rad/s)."""
        self.R, self.tau, self.max_fix = np.asarray(R_cam_imu, float), tau_s, max_fix
        self.bias = np.zeros(3)
        self.t, self.w = np.zeros(0), np.zeros((0, 3))

    def add(self, t, w):
        """Readings in time order: t in s, w (n, 3) in rad/s."""
        self.t = np.r_[self.t, np.atleast_1d(t)]
        self.w = np.vstack([self.w, np.atleast_2d(w)])

    def turn(self, t0, t1):
        """Camera at t0 <- camera at t1 (rotation), or None if the readings do not cover the time."""
        if len(self.t) < 2 or self.t[0] > t0 or self.t[-1] < t1 or t1 <= t0:
            return None
        inside = self.t[(self.t > t0) & (self.t < t1)]
        k = np.r_[t0, inside, t1]
        if np.diff(k).max() > .05:                                     # a hole in the readings
            return None
        w = np.column_stack([np.interp(k, self.t, self.w[:, i]) for i in range(3)]) - self.bias
        R = np.eye(3)
        for a, b, dt in zip(w[:-1], w[1:], np.diff(k)):
            R = R @ exp((a + b) / 2 * dt)
        keep = self.t >= t0 - .05
        self.t, self.w = self.t[keep], self.w[keep]
        return self.R @ R @ self.R.T

    def learn(self, dR_gyro, dR_vo, dt):
        """Compare a trusted VO turn with the gyro's (both camera t0 <- t1)."""
        err = self.R.T @ log(dR_vo.T @ dR_gyro) / dt                   # what the gyro reads too much, IMU axes
        self.bias += np.clip(err, -self.max_fix, self.max_fix) * min(1.0, dt / self.tau)

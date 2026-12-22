"""Stereo calibration capture: frame sources, view guidance and auto-capture.

Sources
  synthetic  rendered board in random poses (dry run of the whole workflow, no hardware)
  camera     OpenCV VideoCapture: a GStreamer pipeline string, a /dev/video path or an index.
             layout 'side_by_side' splits one wide frame (Arducam Camarray HAT style);
             'two' opens a second device for the right eye.  rotate=180 turns each eye's image
             half a turn (the B0266 boards sit upside down in vision/cad/stereo_head.scad).
  folder     replays left_*.png / right_*.png pairs (re-run guidance on an old session)

A pair is saved when both eyes see enough common corners, the board has been still for a few
frames, and the pose is new compared with what is already saved (or on a key press).
"""
import json
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from .board import Detector
from .calib import coverage, Detection


# ---------------------------------------------------------------- sources
class SyntheticSource:
    """Board drifting between random poses, so stillness and novelty logic get exercised."""

    def __init__(self, spec, rig=None, seed=0, frames_per_pose=12):
        from . import synth
        self.synth = synth
        self.rig = rig or synth.nominal_rig(seed=seed)
        self.scene = synth.BoardScene(spec)
        self.spec, self.rng, self.n = spec, np.random.default_rng(seed), frames_per_pose
        self.k = 0
        self.T = None

    def read(self):
        if self.k % self.n == 0:
            for _ in range(100):
                T = self.synth.random_board_pose(self.rng, spec=self.spec, cam=self.rig.left)
                if len(self.synth.visible_corners(self.spec, self.rig.left, T)) > 20:
                    self.T = T
                    break
        self.k += 1
        T_r = self.rig.T_right_left @ self.T
        return (self.scene.view(self.rig.left, self.T, self.rng),
                self.scene.view(self.rig.right, T_r, self.rng), time.time())

    def close(self):
        pass


class CameraSource:
    def __init__(self, spec_left, spec_right=None, layout='side_by_side', swap=False, rotate=0):
        def open_(s):
            s = str(s)
            if s.startswith('/dev/video') and hasattr(cv2, 'CAP_V4L2'):
                # Direct V4L2, raw 8-bit grey (B0266: 2560x800 at 50 fps). Preferred over a GStreamer
                # v4l2src pipeline, which stalled after ~8 s on the Jetson (2026-12-05).
                cap = cv2.VideoCapture(s, cv2.CAP_V4L2)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'GREY'))
                    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
            elif s.isdigit():
                cap = cv2.VideoCapture(int(s))
            else:
                cap = cv2.VideoCapture(s, cv2.CAP_GSTREAMER if '!' in s else cv2.CAP_ANY)
            if not cap.isOpened():
                raise RuntimeError(f'Cannot open camera source {s!r}')
            return cap
        if rotate not in (0, 180):
            raise ValueError('rotate must be 0 or 180')
        self.layout, self.swap, self.rotate = layout, swap, rotate
        self._open = open_
        self.specs = [spec_left] + ([spec_right] if layout == 'two' else [])
        self.caps = [open_(x) for x in self.specs]

    def reopen(self):
        """Close and open the device(s) again (after a dropped stream)."""
        self.close()
        self.caps = [self._open(x) for x in self.specs]

    def read(self):
        frames = []
        for cap in self.caps:
            ok, f = cap.read()
            if not ok:
                raise RuntimeError('Camera read failed')
            frames.append(f if f.ndim == 2 else cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
        t = time.time()
        # The driver's own time stamp of this frame (s), for measuring delays; 0 = none.  On the Jetson it is on the
        # processor's hardware counter (CoreTracker.hw_clock), not CLOCK_MONOTONIC.
        self.t_driver = self.caps[0].get(cv2.CAP_PROP_POS_MSEC) / 1000
        if self.layout == 'side_by_side':
            f = frames[0]
            half = f.shape[1] // 2
            l, r = f[:, :half], f[:, half:]
        else:
            l, r = frames
        if self.rotate == 180:      # each eye on its own: rotating the whole frame would swap the halves
            l, r = cv2.rotate(l, cv2.ROTATE_180), cv2.rotate(r, cv2.ROTATE_180)
        return (r, l, t) if self.swap else (l, r, t)

    def close(self):
        for c in self.caps:
            c.release()


class FolderSource:
    def __init__(self, folder):
        self.lefts = sorted(Path(folder).glob('left_*.png'))
        self.i = 0

    def read(self):
        if self.i >= len(self.lefts):
            raise StopIteration
        lp = self.lefts[self.i]
        self.i += 1
        rp = lp.with_name(lp.name.replace('left_', 'right_'))
        return cv2.imread(str(lp), 0), cv2.imread(str(rp), 0), lp.stat().st_mtime

    def close(self):
        pass


# ---------------------------------------------------------------- guidance
@dataclass
class ViewStats:
    n_left: int
    n_right: int
    n_common: int
    centre: np.ndarray      # normalized image position of the left corners' centroid
    scale: float            # sqrt(convex hull area) / image width, left
    tilt: np.ndarray        # (x, y) foreshortening cues from the corner grid, left


def view_stats(dl, dr, size):
    common = np.intersect1d(dl[0], dr[0])
    w, h = size
    if len(dl[0]) < 4:
        return ViewStats(len(dl[0]), len(dr[0]), len(common), np.array([.5, .5]), 0.0, np.zeros(2))
    px = dl[1]
    hull = cv2.convexHull(px.astype(np.float32))
    area = cv2.contourArea(hull)
    centre = px.mean(0) / [w, h]
    # Tilt cue: principal axes ratio of the corner cloud vs a square-on board.
    cov = np.cov((px - px.mean(0)).T)
    evals, evecs = np.linalg.eigh(cov)
    tilt = evecs[:, 0] * (1 - np.sqrt(max(evals[0], 1e-9) / max(evals[1], 1e-9)))
    return ViewStats(len(dl[0]), len(dr[0]), len(common), centre, float(np.sqrt(area) / w), tilt)


def novelty(stats, saved):
    """Distance in a small feature space (position, scale, tilt) to the nearest saved view."""
    if not saved:
        return np.inf
    f = np.r_[stats.centre, 2 * stats.scale, stats.tilt]
    return float(min(np.linalg.norm(f - np.r_[s.centre, 2 * s.scale, s.tilt]) for s in saved))


@dataclass
class Session:
    out: Path
    spec: object
    min_common: int = 20
    still_px: float = 0.6
    still_frames: int = 4
    novelty_min: float = 0.12
    target: int = 30
    saved: list = field(default_factory=list)
    dets_l: list = field(default_factory=list)
    dets_r: list = field(default_factory=list)
    _hist: list = field(default_factory=list)
    _last: dict = field(default_factory=dict)  # previous frame's left corners, kept across saves
    _moved: bool = True                          # board moved since the last save

    def __post_init__(self):
        self.out = Path(self.out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.det = Detector(self.spec)
        self.log = open(self.out / 'capture_log.jsonl', 'a', encoding='utf-8')
        existing = sorted(self.out.glob('left_*.png'))
        self.next_index = (int(existing[-1].stem.split('_')[1]) + 1) if existing else 0

    def process(self, left, right, t, force=False, auto=True):
        dl, dr = self.det.detect(left), self.det.detect(right)
        size = (left.shape[1], left.shape[0])
        st = view_stats(dl, dr, size)
        cur = dict(zip(dl[0].tolist(), dl[1]))
        # Motion since the last save: corner flicker on a still board can shift the novelty stats, so a second
        # save needs real movement (median corner shift > still_px, or a wholly different corner set).
        if not self._moved and cur and self._last:
            d = [np.linalg.norm(cur[i] - self._last[i]) for i in cur if i in self._last]
            self._moved = not d or float(np.median(d)) > self.still_px
        self._last = cur
        # Stillness: common corners moved less than still_px over the last frames.
        self._hist.append(cur)
        self._hist = self._hist[-self.still_frames:]
        still = len(self._hist) == self.still_frames and st.n_common >= self.min_common and all(
            np.median([np.linalg.norm(h[i] - self._hist[-1][i]) for i in self._hist[-1] if i in h] or [99]) < self.still_px
            for h in self._hist[:-1])
        nov = novelty(st, self.saved)
        status = 'ok'
        if st.n_common < self.min_common:
            status = f'need {self.min_common}+ common corners'
        elif not still:
            status = 'hold still'
        elif nov < self.novelty_min or not self._moved:
            status = 'move: new position/angle/distance'
        saved = False
        if force and st.n_common >= self.min_common or (auto and status == 'ok'):
            self._save(left, right, t, st, dl, dr, size)
            saved = True
        return dict(dl=dl, dr=dr, stats=st, still=still, novelty=nov, status=status, saved=saved, size=size)

    def _save(self, left, right, t, st, dl, dr, size):
        k = self.next_index
        self.next_index += 1
        cv2.imwrite(str(self.out / f'left_{k:04d}.png'), left)
        cv2.imwrite(str(self.out / f'right_{k:04d}.png'), right)
        self.saved.append(st)
        name = f'{k:04d}'
        self.dets_l.append(Detection(name, *dl))
        self.dets_r.append(Detection(name, *dr))
        self._hist = []
        self._moved = False
        self.log.write(json.dumps(dict(index=k, t=t, n_left=st.n_left, n_right=st.n_right, n_common=st.n_common,
                                       centre=st.centre.round(3).tolist(), scale=round(st.scale, 3))) + '\n')
        self.log.flush()

    def coverage(self, size):
        return coverage(self.dets_l, size), coverage(self.dets_r, size)


def overlay(left, right, res, session, scale=0.5):
    """Side-by-side preview with corners, a saved-coverage tint and the status line."""
    def eye(img, det, dets):
        v = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        h, w = img.shape
        tint = np.zeros_like(v)
        for d in dets:
            for x, y in d.px.astype(int):
                cv2.circle(tint, (x, y), 18, (0, 90, 0), -1)
        v = cv2.addWeighted(v, 1, tint, .6, 0)
        for x, y in det[1]:
            cv2.circle(v, (int(x), int(y)), 4, (0, 255, 255), 1)
        return cv2.resize(v, (int(w * scale), int(h * scale)))
    view = np.hstack([eye(left, res['dl'], session.dets_l), eye(right, res['dr'], session.dets_r)])
    st = res['stats']
    cl, cr = session.coverage(res['size']) if session.dets_l else (0, 0)
    color = (0, 200, 0) if res['status'] == 'ok' else (0, 165, 255)
    lines = [f"saved {len(session.saved)}/{session.target}   coverage L {cl:.0%} R {cr:.0%}   "
             f"corners L {st.n_left} R {st.n_right} common {st.n_common}",
             f"{res['status']}" + ('   SAVED' if res['saved'] else ''),
             "space: save   a: auto on/off   q: quit and calibrate"]
    for i, s in enumerate(lines):
        cv2.putText(view, s, (10, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, .6, color if i == 1 else (255, 255, 255), 2)
    return view

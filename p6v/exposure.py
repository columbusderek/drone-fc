"""Exposure and analogue gain control for VO (B0266 stereo, OV9281), and the photometric fix for the VO.

The driver has no auto-exposure. This sets exposure and analogue gain live, the drone way: exposure is capped so
motion blur stays near --max-blur-px at the current image motion, and gain makes up the brightness; exposure
grows again (lower noise) when the camera slows down.

Camera model (tools/exposure_probe.py, 2026-12-16, dark room, half-size left eye, 8-bit):
  black level 16.0; signal linear in exposure, 71.8 units per ms (1 unit = 13.9 us); exposure stops growing at the
  frame time (1430 units at 50 fps, 2892 at 25: ratio 2.02); default 681 units = 9.5 ms.
  analogue_gain (listed only while streaming; reset when a stream starts, so set after the stream is up): smooth,
  about value / 100 (GAIN_TABLE). TRAP: when a stream starts the sensor runs at about x2 while the driver reports 100,
  and writing 100 is then ignored as "no change". The first table (2026-12-16) measured its 100 that way, had 300 as
  x1.44 (really x2.95), and made the controller flip 100 <-> 300 (2026-12-17, VO run 211234 lost). So the first
  setting after a stream start is sent with a kick (Controls): a different value first, then the wanted one.
  A new setting shows 3 frames after the command returns.
At 456 px focal length (half size), blur = rate x exposure x f: 90 deg/s at 9.5 ms = 6.8 px, at 2 ms = 1.4 px.

Pieces (pure logic, unit-tested, except Controls):
  CameraModel    units <-> ms, gain value <-> multiplier
  MotionMeter    image motion per frame (px at half size) from phase correlation of small frames, peak-held
  AutoExposure   per frame: measure, decide; returns a setting to send (or None); knows when a setting is in effect
  Photometric    VO side: scales each frame by (exposure x gain) against a slowly following reference, so the
                 tracker sees steady brightness across setting changes
  Controls       v4l2-ctl in a worker thread (the grab loop never waits on it)
"""
import math
import queue
import subprocess
import threading

import cv2
import numpy as np


class CameraModel:
    BLACK = 16.0
    UNITS_PER_MS = 71.8
    FRAME_MARGIN_MS = 0.5                     # exposure stays this far under the frame time
    DELAY_FRAMES = 3
    # 100-300 re-measured 2026-12-17, up and down agree; above: the 2026-12-16 sweep's shape, joined at 300
    GAIN_TABLE = ((100, 1.0), (125, 1.24), (150, 1.47), (175, 1.71), (200, 1.96), (250, 2.44), (300, 2.95),
                  (400, 4.0), (600, 6.0), (800, 8.0), (1000, 10.0), (1300, 13.0), (1590, 19.0))

    def __init__(self, fps=50):
        self.fps = fps

    @property
    def frame_ms(self):
        return 1000.0 / self.fps

    def max_ms(self):
        return self.frame_ms - self.FRAME_MARGIN_MS

    def units(self, ms):
        return int(max(1, min(65523, round(ms * self.UNITS_PER_MS))))

    def ms(self, units):
        return units / self.UNITS_PER_MS

    def gain_mult(self, value):
        v, m = zip(*self.GAIN_TABLE)
        return float(np.interp(value, v, m))

    @property
    def max_gain(self):
        return self.GAIN_TABLE[-1][1]

    def gain_value(self, mult):
        """Smallest usable control value with at least `mult` (100 for mult <= 1)."""
        if mult <= 1.0:
            return 100
        v, m = zip(*self.GAIN_TABLE)
        return int(math.ceil(np.interp(min(mult, m[-1]), m, v)))


class MotionMeter:
    """Global image shift per frame (half-size px) by phase correlation of 4x-reduced frames; the peak of the last
    `hold` frames, so the cap tightens at once and relaxes after the motion has stopped for a while."""

    def __init__(self, reduce=4, hold=25):
        self.reduce, self.hold = reduce, hold
        self.prev, self.win, self.hist = None, None, []

    def update(self, img):
        small = cv2.resize(img, None, fx=1 / self.reduce, fy=1 / self.reduce, interpolation=cv2.INTER_AREA).astype(np.float32)
        if self.win is None or self.win.shape != small.shape[::-1]:
            self.win = cv2.createHanningWindow(small.shape[::-1], cv2.CV_32F)
        shift = 0.0
        if self.prev is not None and self.prev.shape == small.shape:
            (dx, dy), _ = cv2.phaseCorrelate(self.prev, small, self.win)
            shift = math.hypot(dx, dy) * self.reduce
        self.prev = small
        self.hist = (self.hist + [shift])[-self.hold:]
        return max(self.hist)


class AutoExposure:
    """Brightness to `target` (mean grey of the frame, black included) with exposure capped by blur.

    update(seq, img, motion_px) -> None or dict(exposure=units, analogue_gain=value) to send now; call sent(seq) when
    it has gone out (Controls does). setting(seq) -> the (exposure, gain) in effect at frame seq. hold=True freezes the
    settings (still-stop marks compare consecutive frames)."""

    HIGH_PCT, HIGH_LEVEL = 98.0, 240.0     # at most 2 % of pixels above 240: highlights cap the brightness smoothly

    def __init__(self, model=None, target=90.0, max_blur_px=1.5, step=0.25, deadband=0.06, min_ms=0.05,
                 exposure=681, gain=100):
        self.m = model or CameraModel()
        self.target, self.max_blur_px, self.step, self.deadband, self.min_ms = target, max_blur_px, step, deadband, min_ms
        self.cur = (int(exposure), int(gain))       # last sent
        self.history = [(0, self.cur)]              # (first seq in effect, setting)
        self.pending_until = -1                     # frames before this are still old settings: do not judge them
        self.hold = False
        self.last = {}

    # --- what the camera is doing
    def setting(self, seq):
        s = self.history[0][1]
        for first, st in self.history:
            if first <= seq:
                s = st
            else:
                break
        return s

    def sent(self, seq_at_send, setting):
        first = seq_at_send + self.m.DELAY_FRAMES
        self.history = [h for h in self.history if h[0] < first][-50:] + [(first, setting)]
        self.pending_until = first

    def ms_gain(self, setting=None):
        e, g = setting or self.cur
        return self.m.ms(e), self.m.gain_mult(g)

    # --- control
    def measure(self, img):
        sub = img[::4, ::4]
        return float(sub.mean()), float(np.percentile(sub, self.HIGH_PCT))

    def plan(self, total, motion_px):
        """total = wanted exposure ms x gain multiplier -> (units, gain value), exposure first up to the cap."""
        cap = self.m.max_ms()
        if motion_px > 0:
            cap = min(cap, self.max_blur_px / motion_px * self.m.frame_ms)
        cap = max(cap, self.min_ms)
        top = max(1, int(cap * self.m.UNITS_PER_MS))     # rounding never goes over the cap
        if total <= cap:
            return min(self.m.units(total), top), 100
        g = self.m.gain_value(total / cap)
        ms = min(cap, total / self.m.gain_mult(g))
        return min(self.m.units(ms), top), g

    def update(self, seq, img, motion_px=0.0):
        mean, high = self.measure(img)
        ms, gm = self.ms_gain(self.setting(seq))
        self.last = dict(seq=seq, mean=round(mean, 1), high=round(high, 1), motion_px=round(motion_px, 2),
                         ms=round(ms, 3), gain=round(gm, 2))
        if self.hold or seq < self.pending_until:
            return None
        b = self.m.BLACK
        want = (self.target - b) / max(mean - b, 0.5)
        # Highlights: a continuous limit (no flip-flop at a threshold); fully clipped, come down by a step at least.
        hi = (self.HIGH_LEVEL - b) / max(high - b, 0.5)
        if high >= 254:
            hi = min(hi, 0.85)
        want = min(want, hi)
        f = math.exp(max(-self.step, min(self.step, math.log(want)))) if abs(math.log(want)) > self.deadband else 1.0
        total = ms * gm * f
        total = min(max(total, self.min_ms), self.m.max_ms() * self.m.max_gain)
        new = self.plan(total, motion_px)
        e0, g0 = self.cur
        k0, k1 = self.m.ms(e0) * self.m.gain_mult(g0), self.m.ms(new[0]) * self.m.gain_mult(new[1])
        if abs(new[0] - e0) <= max(2, .03 * e0) and abs(math.log(k1 / k0)) <= .03:
            return None                             # not worth a change: neither blur nor brightness would show it
        self.cur = new
        self.pending_until = math.inf               # until sent() says when it takes effect
        return dict(exposure=new[0], analogue_gain=new[1])


class Photometric:
    """Scale frames by (exposure x gain) against a reference that follows slowly (tau frames), so consecutive frames
    agree in brightness across a setting change and the image does not drift dark or clip over a long change."""

    def __init__(self, model=None, tau=100):
        self.m, self.tau, self.ref = model or CameraModel(), tau, None

    def __call__(self, img, exposure, gain, other=None):
        k = self.m.ms(exposure) * self.m.gain_mult(gain)
        if self.ref is None:
            self.ref = k
        self.ref = math.exp(math.log(self.ref) + (math.log(k) - math.log(self.ref)) / self.tau)
        r = self.ref / k
        if abs(r - 1) < 1e-3:
            return (img, other) if other is not None else img
        f = lambda a: np.clip((a.astype(np.float32) - self.m.BLACK) * r + self.m.BLACK, 0, 255).astype(np.uint8)
        return (f(img), f(other)) if other is not None else f(img)


class Leveler:
    """Evens out brightness jumps from the pictures alone, for recordings without an exposure log (else
    Photometric): each pair is scaled so that the left picture agrees with the one before (median ratio on a coarse copy); the total gain leaks back to 1 over tau."""

    def __init__(self, tau=100):
        self.tau, self.prev, self.k = tau, None, 1.0

    def __call__(self, L, R):
        small = cv2.resize(L, None, fx=1 / 16, fy=1 / 16, interpolation=cv2.INTER_AREA).astype(np.float32)
        if self.prev is not None:
            ok = (small > 15) & (small < 240) & (self.prev > 15) & (self.prev < 240)
            if ok.sum() > 100:
                self.k *= float(np.median(self.prev[ok] / small[ok]))
        self.k, self.prev = float(np.clip(self.k ** (1 - 1 / self.tau), .25, 4)), small
        return tuple(np.clip(i * self.k, 0, 255).astype(np.uint8) for i in (L, R))


class Controls:
    """Sends settings with v4l2-ctl from a worker thread; after each send calls done(seq_at_send, setting) where
    seq_at_send = seq_now() when the command returned. apply(setting) replaces anything not yet sent."""

    def __init__(self, device, seq_now, done):
        self.device, self.seq_now, self.done = device, seq_now, done
        self.q = queue.Queue(maxsize=1)
        self.errors = 0
        threading.Thread(target=self._loop, daemon=True, name='exposure').start()

    def apply(self, setting):
        try:
            self.q.get_nowait()
        except queue.Empty:
            pass
        self.q.put_nowait(setting)

    def _loop(self):
        while True:
            s = self.q.get()
            if s is None:
                return
            kick = s.pop('kick', False)
            args = lambda d: ['v4l2-ctl', '-d', self.device] + sum((['-c', f'{k}={int(v)}'] for k, v in d.items()), [])
            try:
                if kick:                  # the driver ignores a value it believes is already set (see the module text)
                    subprocess.run(args({k: int(v) + 1 for k, v in s.items()}), check=True, capture_output=True, timeout=2)
                subprocess.run(args(s), check=True, capture_output=True, timeout=2)
                self.done(self.seq_now(), (int(s['exposure']), int(s['analogue_gain'])))
            except Exception:
                self.errors += 1

    def close(self):
        try:
            self.q.put_nowait(None)
        except queue.Full:
            pass


class ExposureLoop:
    """The recorder's side: frame(seq, img) from the grab thread; setting(seq) for the frame log; restart() after the
    stream reopened (the driver resets controls). auto=False keeps one fixed setting (sent once the stream is up)."""

    def __init__(self, device, ae, auto=True, meter=None, controls=None, seq_now=lambda: 0):
        self.ae, self.auto = ae, auto
        self.meter = meter or MotionMeter()
        self.controls = controls or Controls(device, seq_now, self.ae.sent)
        self.started = False
        self.motion = 0.0

    def frame(self, seq, img):
        if not self.started:                      # stream just up: the driver dropped our settings
            self.started = True
            e, g = self.ae.cur
            self.ae.pending_until = math.inf
            self.controls.apply(dict(exposure=e, analogue_gain=g, kick=True))
            return
        self.motion = self.meter.update(img)
        if self.auto:
            cmd = self.ae.update(seq, img, self.motion)
            if cmd:
                self.controls.apply(cmd)

    def setting(self, seq):
        return self.ae.setting(seq)

    def restart(self):
        self.started = False

    def wait_settled(self, seq):
        """True once frame seq shows the last setting sent (nothing pending)."""
        return seq >= self.ae.pending_until

    def text(self):
        ms, g = self.ae.ms_gain()
        last = self.ae.last
        return (f"exposure {ms:.2f} ms x gain {g:.2f} ({'auto' if self.auto else 'fixed'}; mean {last.get('mean', '-')}, "
                f"motion {self.motion:.1f} px/frame)")

    def close(self):
        self.controls.close()

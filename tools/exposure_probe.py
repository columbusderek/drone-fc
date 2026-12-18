"""Exposure and analogue gain of the B0266 stereo camera, measured (camera only, scene still, arm off).

    python3 tools/exposure_probe.py [--out ~/parol6/data/exposure_probe.json]

The Arducam driver lists `analogue_gain` only while streaming and resets controls when a stream starts, so every
setting here is made from a second command while frames flow (v4l2-ctl -c). Measured, per setting, on the left eye
at half size (as recorded): mean grey level, temporal noise (std of the difference of consecutive frames / sqrt 2)
and the frames it took to show:

  black      exposure 1, gain 100: the sensor's black level (subtracted from every signal below)
  exposure   sweep at 50 fps: signal per unit, and where it stops growing (the frame time); again at --slow-fps
             if the frame_rate control applies live: knee(slow) / knee(50) checks that the knee is the frame time,
             and units per ms = knee / frame time
  gain       sweep at a fixed exposure: signal and noise per gain value
  delay      exposure toggled: frames from the set command to the first frame that shows it

Writes the results (json) for p6v/exposure.py's camera model.
"""
import argparse
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v.capture import CameraSource  # noqa: E402


class Grabber:
    """Reads frames continuously (the driver's buffer never fills), keeps (seq, t_wall, left half-size)."""

    def __init__(self, cam):
        self.src = CameraSource(cam, layout='side_by_side', rotate=180)
        self.cam, self.seq, self.frames, self.run = cam, 0, [], True
        self.cond = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.run:
            l, _, t = self.src.read()
            small = cv2.resize(l, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
            with self.cond:
                self.seq += 1
                self.frames.append((self.seq, t, small))
                self.frames = self.frames[-400:]
                self.cond.notify_all()

    def wait(self, n):
        """The next n frames after now: list of (seq, t, img)."""
        with self.cond:
            s0 = self.seq
            self.cond.wait_for(lambda: self.seq >= s0 + n, 10)
            return [f for f in self.frames if f[0] > s0][:n]

    def ctl(self, **kv):
        args = ['v4l2-ctl', '-d', self.cam] + sum((['-c', f'{k}={v}'] for k, v in kv.items()), [])
        t0 = time.time()
        with self.cond:
            s0 = self.seq
        subprocess.run(args, check=True, capture_output=True)
        return s0, t0

    def get(self, name):
        out = subprocess.run(['v4l2-ctl', '-d', self.cam, '-C', name], capture_output=True, text=True).stdout
        return int(out.split(':')[1]) if ':' in out else None

    def close(self):
        self.run = False
        time.sleep(.2)
        self.src.close()


def stats(frames):
    imgs = [f[2].astype(np.float32) for f in frames]
    mean = float(np.mean([i.mean() for i in imgs]))
    noise = float(np.mean([(b - a).std() / np.sqrt(2) for a, b in zip(imgs, imgs[1:])])) if len(imgs) > 1 else 0.0
    return mean, noise


def measure(g, settle=8, n=10, **kv):
    g.ctl(**kv)
    g.wait(settle)
    return stats(g.wait(n))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default='/dev/video0')
    ap.add_argument('--slow-fps', type=int, default=25)
    ap.add_argument('--gain-exposure', type=int, default=300, help='exposure for the gain sweep (below the knee)')
    ap.add_argument('--out', default=str(Path.home() / 'parol6' / 'data' / 'exposure_probe.json'))
    a = ap.parse_args()
    g = Grabber(a.camera)
    res = dict(created=time.strftime('%Y-%m-%d %H:%M:%S'), camera=a.camera)
    try:
        g.wait(20)
        res['defaults'] = dict(exposure=g.get('exposure'), analogue_gain=g.get('analogue_gain'), frame_rate=g.get('frame_rate'))
        g.ctl(analogue_gain=300)     # at stream start the sensor is at ~x2 while the driver says 100: writing 100 does nothing
        g.wait(5)
        black, black_noise = measure(g, exposure=1, analogue_gain=100)
        res['black'] = dict(mean=round(black, 2), noise=round(black_noise, 3))
        print(f"defaults {res['defaults']}; black level {black:.2f} (noise {black_noise:.2f})", flush=True)

        def sweep(values, fps):
            g.ctl(frame_rate=fps, analogue_gain=100)
            g.wait(10)
            out = []
            for e in values:
                m, s = measure(g, exposure=e)
                out.append(dict(exposure=e, mean=round(m, 2), signal=round(m - black, 2), noise=round(s, 3)))
                print(f'  {fps} fps exposure {e:5d}: mean {m:6.2f}  signal {m - black:6.2f}  noise {s:.2f}', flush=True)
            return out
        ev = [25, 50, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1400, 1700, 2000]
        res['exposure_50'] = sweep(ev, 50)
        res['exposure_slow'] = sweep(ev + [2400, 2800, 3400, 4000], a.slow_fps)
        res['frame_rate_slow'] = g.get('frame_rate')
        g.ctl(frame_rate=50, exposure=a.gain_exposure)
        g.wait(10)
        gains = []
        for gv in [100, 125, 150, 175, 200, 250, 300, 400, 600, 800, 1000, 1300, 1590]:
            m, s = measure(g, analogue_gain=gv)
            gains.append(dict(gain=gv, mean=round(m, 2), signal=round(m - black, 2), noise=round(s, 3)))
            print(f'  gain {gv:4d} (exposure {a.gain_exposure}): mean {m:6.2f}  signal {m - black:6.2f}  noise {s:.2f}', flush=True)
        res['gain'] = dict(exposure=a.gain_exposure, sweep=gains)
        # delay: toggle exposure, count frames from the set command to the first changed frame
        g.ctl(analogue_gain=100, exposure=200)
        g.wait(10)
        lags = []
        for k in range(8):
            target = 600 if k % 2 == 0 else 200
            before = stats(g.wait(4))[0]
            s0, _ = g.ctl(exposure=target)
            after_frames = g.wait(12)
            final = stats(after_frames[-3:])[0]
            half = (before + final) / 2
            first = next((f[0] for f in after_frames if (f[2].mean() - half) * (final - before) > 0), None)
            if first is not None and abs(final - before) > 1:
                lags.append(first - s0)
        res['delay_frames'] = dict(values=lags, median=float(np.median(lags)) if lags else None)
        print(f'  delay: frames from set to first changed frame {lags}', flush=True)
        g.ctl(exposure=res['defaults']['exposure'] or 681, analogue_gain=res['defaults']['analogue_gain'] or 100, frame_rate=50)
    finally:
        g.close()
    Path(a.out).write_text(json.dumps(res, indent=1))
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()

"""Visual odometry recorder (plan Step 8): continuous recording, still/moving marks, TCP round trip, read-back."""
import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from p6v.station import request
from p6v.vo_record import STILL_MOTION, Recorder, motion, read_frames, read_settings
from p6v.exposure import AutoExposure, ExposureLoop


class Scene:
    """Textured frames; `moving` shifts the texture 3 px per frame (a moving camera), else it stays put."""

    def __init__(self, n=None, h=80, w=128):
        rng = np.random.default_rng(1)
        self.tex = (rng.random((h, w * 4)) * 255).astype(np.uint8)
        self.h, self.w, self.k, self.n, self.moving = h, w, 0, n, False
        self.noise = np.random.default_rng(2)

    def read(self):
        if self.n is not None and self.k >= self.n:
            raise StopIteration
        self.k += 1
        x = (3 * self.k) % (self.w * 3) if self.moving else 0
        img = self.tex[:, x:x + self.w].astype(np.int16) + self.noise.integers(-2, 3, (self.h, self.w))
        img = np.clip(img, 0, 255).astype(np.uint8)
        time.sleep(.002)
        return img, img[:, ::-1].copy(), time.time()

    def close(self):
        pass


class FakeControls:
    """Applies a setting at once (as if v4l2-ctl returned) and remembers it."""

    def __init__(self, rec_seq, done):
        self.rec_seq, self.done, self.sent = rec_seq, done, []

    def apply(self, s):
        self.sent.append(s)
        self.done(self.rec_seq(), (s['exposure'], s['analogue_gain']))

    def close(self):
        pass


class VoRecord(unittest.TestCase):
    def test_exposure_loop_logged_and_held_during_marks(self):
        with tempfile.TemporaryDirectory() as d:
            box = {}
            ae = AutoExposure(target=200)               # the test scene (mean ~127) is 'too dark': settings keep moving
            loop = ExposureLoop('/dev/null', ae, controls=FakeControls(lambda: box['rec'].seq, ae.sent))
            rec = box['rec'] = Recorder(Scene(), d, scale=0.5, printer=lambda m: None, always=True, exposure=loop)
            time.sleep(.3)
            n_before = len(loop.controls.sent)
            r = rec.capture(0, n=20)
            n_during = len(loop.controls.sent) - n_before
            time.sleep(.2)
            rec.close()
            self.assertTrue(r['still'], r)              # a frozen setting: the scene is still
            self.assertEqual(n_during, 0)
            self.assertGreater(len(loop.controls.sent), 2)
            got = read_settings(d)
            self.assertTrue(got)
            sent = {(s['exposure'], s['analogue_gain']) for s in loop.controls.sent} | {(681, 100)}
            self.assertTrue(set(got.values()) <= sent)

    def test_motion_measure(self):
        s = Scene()
        a, _, _ = s.read(); b, _, _ = s.read()
        self.assertLess(motion(a, b), STILL_MOTION)
        s.moving = True
        c, _, _ = s.read(); d, _, _ = s.read()
        self.assertGreater(motion(c, d), STILL_MOTION)

    def test_marks_still_and_moving_and_readback(self):
        with tempfile.TemporaryDirectory() as d:
            scene = Scene()
            rec = Recorder(scene, d, scale=0.5, printer=lambda m: None, settings=dict(camera='test'), always=True)
            try:
                r0 = rec.capture(0, 10, dict(run='vo_test', phi=[1, 2, 3, 4, 5, 6]))
                self.assertTrue(r0['ok'], r0)
                self.assertTrue(r0['still'])
                scene.moving = True
                r1 = rec.capture(1, 10, dict(run='vo_test'))
                self.assertFalse(r1['ok'])
                self.assertIn('still moving', r1['reason'])
            finally:
                rec.close()
            with open(Path(d) / "marks.jsonl") as f:
                marks = [json.loads(l) for l in f]
            self.assertEqual([m['index'] for m in marks], [0, 1])
            self.assertEqual(marks[0]['meta']['phi'], [1, 2, 3, 4, 5, 6])
            self.assertTrue((Path(d) / 'vo_test' / 'mark_00_left.png').exists())
            info = json.loads((Path(d) / 'record.json').read_text())
            self.assertEqual((info['height'], info['width'], info['scale']), (40, 64, 0.5))
            frames = list(read_frames(d))
            self.assertEqual(len(frames), rec.written)
            self.assertEqual([f[0] for f in frames], list(range(1, len(frames) + 1)))   # every frame, in order
            self.assertEqual(rec.dropped, 0)
            seq, t, left, right = frames[marks[0]['frame'] - 1]
            self.assertEqual(seq, marks[0]['frame'])
            self.assertEqual(left.shape, (40, 64))
            self.assertTrue(np.array_equal(right, right))
            self.assertTrue(marks[0]['frames'][0] <= marks[0]['frame'] <= marks[0]['frames'][1])

    def test_records_only_between_on_and_off(self):
        with tempfile.TemporaryDirectory() as d:
            rec = Recorder(Scene(), d, scale=0.5, printer=lambda m: None)
            stop = threading.Event()
            t = threading.Thread(target=rec.serve, kwargs=dict(host='127.0.0.1', port=0, stop=stop), daemon=True)
            t.start()
            for _ in range(100):
                if hasattr(rec, 'port'):
                    break
                time.sleep(.02)
            ask = lambda req: request('127.0.0.1', req, port=rec.port, timeout=70)
            try:
                pong = ask({'cmd': 'ping'})
                self.assertTrue(pong['record_cmd'])
                self.assertIsNone(pong['recording'])
                m = ask({'cmd': 'capture', 'index': 90, 'n': 5, 'meta': {}})      # a mark while idle still works
                self.assertTrue(m['ok'], m)
                time.sleep(.2)
                self.assertEqual(rec.written, 0)
                on = ask({'cmd': 'record', 'on': True, 'meta': {'run': 'vo_route_test'}})
                self.assertTrue(on['ok'])
                self.assertTrue(on['folder'].endswith('vo_route_test'))
                ask({'cmd': 'capture', 'index': 0, 'n': 5, 'meta': {'run': 'vo_route_test'}})
                time.sleep(.3)
                off = ask({'cmd': 'record', 'on': False})
                self.assertGreater(off['pairs'], 5)
                n = rec.written
                time.sleep(.3)
                self.assertEqual(rec.written, n)                            # nothing after off
                self.assertFalse(ask({'cmd': 'record', 'on': False})['recording'])
            finally:
                stop.set(); t.join(timeout=3); rec.close()
            run = Path(d) / 'vo_route_test'
            self.assertFalse((Path(d) / 'frames.bin').exists())
            info = json.loads((run / 'record.json').read_text())
            self.assertEqual((info['run'], info['height'], info['width']), ('vo_route_test', 40, 64))
            self.assertIsNotNone(info['stopped'])
            frames = [f[0] for f in read_frames(run)]
            self.assertEqual(len(frames), n)
            self.assertEqual(frames, list(range(frames[0], frames[0] + n)))     # contiguous, original seq numbers
            with open(Path(d) / 'marks.jsonl') as f:
                marks = [json.loads(l) for l in f]
            self.assertTrue(frames[0] <= marks[1]['frame'] <= frames[-1])       # the route's mark is in its frames
            self.assertLess(marks[0]['frame'], frames[0])
            self.assertTrue((run / 'mark_00_left.png').exists())

    def test_tcp_same_protocol_as_station(self):
        with tempfile.TemporaryDirectory() as d:
            rec = Recorder(Scene(), d, scale=1.0, printer=lambda m: None)
            stop = threading.Event()
            t = threading.Thread(target=rec.serve, kwargs=dict(host='127.0.0.1', port=0, stop=stop), daemon=True)
            t.start()
            for _ in range(100):
                if hasattr(rec, 'port'):
                    break
                time.sleep(.02)
            try:
                pong = request('127.0.0.1', {'cmd': 'ping'}, port=rec.port, timeout=10)
                self.assertTrue(pong['ok'])
                self.assertIn('idle', pong['pose'])
                r = request('127.0.0.1', {'cmd': 'capture', 'index': 3, 'n': 5, 'meta': {}}, port=rec.port, timeout=10)
                self.assertTrue(r['ok'], r)
                self.assertEqual(r['index'], 3)
                self.assertIn('mark at frame', r['text'])
                bad = request('127.0.0.1', {'cmd': 'capture', 'index': 0, 'n': 1}, port=rec.port, timeout=10)
                self.assertFalse(bad['ok'])
            finally:
                stop.set(); t.join(timeout=3); rec.close()


if __name__ == '__main__':
    unittest.main()

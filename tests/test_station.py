"""Capture station (plan Step 4): a static capture over TCP from rendered cube images."""
import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np

from p6v import geom
from p6v.cube import CubeSpec
from p6v.station import Station, mean_pose, request, run_dir
from p6v.track import CubeTracker
from test_track import S, cube_pose, real_rig, render


class StillSource:
    """The same rendered pair every read, with a little sensor noise."""

    def __init__(self, left, right):
        self.l, self.r = left, right
        self.rng = np.random.default_rng(0)
        self.t = 0.0

    def read(self):
        import time
        time.sleep(.005)
        self.t += .02
        n = lambda img: np.clip(img + self.rng.normal(0, 1.0, img.shape), 0, 255).astype(np.uint8)
        return n(self.l.astype(float)), n(self.r.astype(float)), self.t

    def close(self):
        pass


class BlankSource(StillSource):
    def __init__(self):
        super().__init__(np.full((800, 1280), 100, np.uint8), np.full((800, 1280), 100, np.uint8))


class StationTests(unittest.TestCase):
    def test_mean_pose(self):
        Ts = [geom.make_T(geom.rot_xyz(*np.radians([a, 0, 0])), [0, 0, z]) for a, z in ((1, .5), (-1, .7))]
        T = mean_pose(Ts)
        self.assertAlmostEqual(T[2, 3], .6)
        self.assertLess(geom.rotation_angle(T[:3, :3]), 1e-6)

    def test_capture_over_tcp(self):
        rig = real_rig(zero_dist=True)
        T = cube_pose()
        src = StillSource(render(S, rig.K_l, T), render(S, rig.K_r, rig.T_rl @ T))
        with tempfile.TemporaryDirectory() as d:
            st = Station(src, CubeTracker(S, rig), d, printer=lambda m: None)
            stop = threading.Event()
            th = threading.Thread(target=st.serve, kwargs=dict(host='127.0.0.1', port=0, stop=stop), daemon=True)
            th.start()
            for _ in range(100):
                if hasattr(st, 'port'):
                    break
                threading.Event().wait(.05)
            try:
                self.assertTrue(request('127.0.0.1', {'cmd': 'ping'}, port=st.port)['cube_ok'])
                r = request('127.0.0.1', {'cmd': 'capture', 'index': 3, 'n': 6, 'meta': {'pulses': [1, 2, 3, 4, 5, 6]}},
                            port=st.port)
                self.assertTrue(r['ok'], r.get('reason'))
                self.assertEqual(r['n_ok'], 6)
                err = np.linalg.norm(np.array(r['T_left_target'])[:3, 3] - T[:3, 3]) * 1000
                self.assertLess(err, 0.3)
                self.assertLess(r['sd_3d_mm'], 0.2)
                self.assertNotIn('frames', r)                                   # stays on the Jetson
                saved = json.loads(Path(r['file']).read_text())
                self.assertEqual(saved['meta']['pulses'], [1, 2, 3, 4, 5, 6])
                self.assertEqual(len(saved['frames']), 6)
                self.assertGreaterEqual(len(saved['corners']['left']), 2)
                c = saved['corners']['left'][str(r['ids_l'][0])]
                self.assertEqual(np.array(c['mean_px']).shape, (4, 2))
                self.assertTrue((Path(d) / 'left_03.png').exists() and (Path(d) / 'right_03.png').exists())
                self.assertFalse(request('127.0.0.1', {'cmd': 'bogus'}, port=st.port)['ok'])
            finally:
                stop.set()
                th.join(3)
                st.close()

    def test_run_dir(self):
        self.assertEqual(run_dir('/d', {'run': 'diag_home_20261206_181639'}), Path('/d/diag_home_20261206_181639'))
        for bad in (None, '', '../x', 'a/b', 'a\b', '..', '.hidden', 'x' * 81, 5):
            self.assertEqual(run_dir('/d', {'run': bad}), Path('/d'), bad)
        self.assertEqual(run_dir('/d', None), Path('/d'))

    def test_each_run_keeps_its_own_captures(self):
        with tempfile.TemporaryDirectory() as d:
            st = Station(BlankSource(), CubeTracker(S, real_rig()), d, printer=lambda m: None)
            try:
                a = st.capture(0, n=2, meta={'run': 'route_a'})
                b = st.capture(0, n=2, meta={'run': 'route_b'})
                c = st.capture(0, n=2)
                self.assertEqual(Path(a['file']), Path(d) / 'route_a' / 'capture_00.json')
                self.assertEqual(Path(b['file']), Path(d) / 'route_b' / 'capture_00.json')
                self.assertEqual(Path(c['file']), Path(d) / 'capture_00.json')
                for f in (a, b, c):
                    self.assertTrue(Path(f['file']).exists())
                    self.assertTrue((Path(f['file']).parent / 'left_00.png').exists())
                self.assertEqual(json.loads(Path(a['file']).read_text())['meta']['run'], 'route_a')
            finally:
                st.close()

    def test_no_cube_fails_cleanly(self):
        with tempfile.TemporaryDirectory() as d:
            st = Station(BlankSource(), CubeTracker(S, real_rig()), d, printer=lambda m: None)
            try:
                r = st.capture(0, n=4)
                self.assertFalse(r['ok'])
                self.assertIn('frames gave a pose', r['reason'])
            finally:
                st.close()


if __name__ == '__main__':
    unittest.main()

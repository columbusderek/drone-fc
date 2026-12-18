"""p6v.exposure against a simulated camera (measured model: black 16, linear in exposure x gain, 3-frame delay)."""
import math
import unittest

import cv2
import numpy as np

from p6v.exposure import AutoExposure, CameraModel, ExposureLoop, MotionMeter, Photometric


class SimCamera:
    """Scene of radiance `light` (grey per ms at gain x1); settings take effect DELAY frames after they are sent."""

    def __init__(self, light, model):
        self.light, self.m, self.seq = light, model, 0
        rng = np.random.default_rng(0)
        self.texture = cv2.GaussianBlur(rng.uniform(.3, 1.7, (400, 640)).astype(np.float32), (0, 0), 3)

    def frame(self, ae):
        self.seq += 1
        e, g = ae.setting(self.seq)
        level = self.light * self.m.ms(e) * self.m.gain_mult(g)
        return self.seq, np.clip(self.m.BLACK + level * self.texture, 0, 255).astype(np.uint8)


def run(ae, cam, n, motion=0.0, light=None):
    for _ in range(n):
        if light is not None:
            cam.light = light
        seq, img = cam.frame(ae)
        cmd = ae.update(seq, img, motion)
        if cmd:
            ae.sent(seq, (cmd['exposure'], cmd['analogue_gain']))
    return img


class Model(unittest.TestCase):
    def test_gain_table(self):
        m = CameraModel()
        self.assertEqual(m.gain_value(0.8), 100)
        for mult in (1.2, 1.5, 2.5, 5.0, 9.0):
            v = m.gain_value(mult)
            self.assertGreaterEqual(m.gain_mult(v), mult - 1e-6)
            self.assertLess(m.gain_mult(v - 1), mult)
        self.assertEqual(m.gain_value(25), 1590)
        mults = [m.gain_mult(v) for v in range(100, 1591, 5)]
        self.assertTrue(all(b > a for a, b in zip(mults, mults[1:])))
        self.assertAlmostEqual(m.gain_mult(300) / m.gain_mult(100), 2.95, delta=.1)   # recordings: x3.0 (n 167)
        self.assertAlmostEqual(m.ms(m.units(9.48)), 9.48, places=1)

    def test_photometric_undoes_a_setting_change(self):
        m = CameraModel()
        ph = Photometric(m, tau=1e9)
        a = np.full((4, 4), 16 + 40, np.uint8)
        b = np.full((4, 4), 16 + 80, np.uint8)            # same scene, exposure doubled
        self.assertEqual(int(ph(a, 400, 100)[0, 0]), 56)
        self.assertEqual(int(ph(b, 800, 100)[0, 0]), 56)


class Control(unittest.TestCase):
    def setUp(self):
        self.m = CameraModel()

    def test_converges_to_target_still(self):
        ae = AutoExposure(self.m, target=90)
        cam = SimCamera(light=5.0, model=self.m)          # 681 units: 16 + 47 = 63, too dark; target needs ~15 ms
        img = run(ae, cam, 120)
        self.assertAlmostEqual(img.mean(), 90, delta=6)
        self.assertEqual(ae.cur[1], 100)                  # still and enough light: exposure only, no gain

    def test_moving_caps_exposure_and_uses_gain(self):
        ae = AutoExposure(self.m, target=90, max_blur_px=1.5)
        cam = SimCamera(light=5.0, model=self.m)
        run(ae, cam, 120)
        img = run(ae, cam, 120, motion=10.0)              # 10 px/frame: cap 1.5/10 x 20 ms = 3 ms
        ms, g = ae.ms_gain()
        self.assertLessEqual(ms, 3.0 + 1e-6)
        self.assertGreater(g, 1.0)
        self.assertAlmostEqual(img.mean(), 90, delta=8)
        run(ae, cam, 150)                                 # still again: back to exposure, gain off
        self.assertEqual(ae.cur[1], 100)

    def test_too_dark_saturates_gain_without_breaking_the_cap(self):
        ae = AutoExposure(self.m, target=90, max_blur_px=1.0)
        cam = SimCamera(light=0.3, model=self.m)
        run(ae, cam, 200, motion=20.0)                    # cap 1 ms
        ms, g = ae.ms_gain()
        self.assertLessEqual(ms, 1.0 + 1e-6)
        self.assertEqual(ae.cur[1], 1590)

    def test_bright_scene_comes_down_and_steps_are_limited(self):
        ae = AutoExposure(self.m, target=90, step=0.25)
        cam = SimCamera(light=40.0, model=self.m)         # clipped at 681 units
        prev, ratios = None, []
        for _ in range(150):
            seq, img = cam.frame(ae)
            cmd = ae.update(seq, img)
            if cmd:
                k = self.m.ms(cmd['exposure']) * self.m.gain_mult(cmd['analogue_gain'])
                if prev:
                    ratios.append(k / prev)
                prev = k
                ae.sent(seq, (cmd['exposure'], cmd['analogue_gain']))
            elif prev is None:
                prev = self.m.ms(ae.cur[0])
        self.assertAlmostEqual(img.mean(), 90, delta=6)
        self.assertTrue(all(math.exp(-.25) * .99 <= r <= math.exp(.25) * 1.01 for r in ratios), ratios)

    def test_highlights_cap_without_oscillating(self):
        """A bright patch (3 % of the frame, 8x the rest) that clips before the mean reaches the target: the
        controller settles with the patch just under the highlight level instead of flipping."""
        ae = AutoExposure(self.m, target=90)
        cam = SimCamera(light=5.0, model=self.m)
        cam.texture[:60, :128] *= 8
        run(ae, cam, 200)
        sent = []
        for _ in range(100):
            seq, img = cam.frame(ae)
            cmd = ae.update(seq, img)
            if cmd:
                sent.append(cmd)
                ae.sent(seq, (cmd['exposure'], cmd['analogue_gain']))
        self.assertLessEqual(len(sent), 1, sent)
        self.assertLess(img.mean(), 90)
        self.assertLess(np.percentile(img, 98), 254)          # within the deadband of 240, not clipped

    def test_settles_at_any_light_even_if_the_gain_table_is_a_little_off(self):
        """No limit cycle between gain values (2026-12-17: 1762 flips 100 <-> 300 in one run)."""
        class Camera(SimCamera):
            def frame(self, ae):
                self.seq += 1
                e, g = ae.setting(self.seq)
                true = self.m.gain_mult(g) ** 1.08                 # up to 25 % more than the table says
                return self.seq, np.clip(16 + self.light * self.m.ms(e) * true * self.texture, 0, 255).astype(np.uint8)
        for light in (1.0, 2.0, 3.0, 3.8, 4.5, 8.0):
            for motion in (0.0, 4.0, 10.0):
                ae, cam = AutoExposure(self.m, target=90), Camera(light, self.m)
                run(ae, cam, 120, motion)
                n = 0
                for _ in range(90):
                    seq, img = cam.frame(ae)
                    cmd = ae.update(seq, img, motion)
                    if cmd:
                        n += 1
                        ae.sent(seq, (cmd['exposure'], cmd['analogue_gain']))
                self.assertLessEqual(n, 1, (light, motion, ae.last))

    def test_first_setting_after_a_stream_start_is_kicked(self):
        class Fake:
            def __init__(self): self.sent = []
            def apply(self, s): self.sent.append(dict(s))
        c = Fake()
        loop = ExposureLoop(None, AutoExposure(self.m), auto=False, controls=c)
        loop.frame(1, np.zeros((400, 640), np.uint8)); loop.frame(2, np.zeros((400, 640), np.uint8))
        loop.restart(); loop.frame(3, np.zeros((400, 640), np.uint8))
        self.assertEqual([s.get('kick') for s in c.sent], [True, True])

    def test_no_decision_on_frames_with_old_settings_and_hold(self):
        ae = AutoExposure(self.m, target=90)
        cam = SimCamera(light=3.0, model=self.m)
        seq, img = cam.frame(ae)
        cmd = ae.update(seq, img)
        self.assertIsNotNone(cmd)
        self.assertIsNone(ae.update(seq + 1, img))        # not sent yet
        ae.sent(seq + 1, (cmd['exposure'], cmd['analogue_gain']))
        self.assertIsNone(ae.update(seq + 3, img))        # takes effect at seq + 4
        self.assertEqual(ae.setting(seq + 3), (681, 100))
        self.assertEqual(ae.setting(seq + 4), (cmd['exposure'], cmd['analogue_gain']))
        ae.hold = True
        self.assertIsNone(ae.update(seq + 10, img))

    def test_motion_meter(self):
        rng = np.random.default_rng(1)
        tex = cv2.GaussianBlur(rng.uniform(0, 255, (500, 800)).astype(np.float32), (0, 0), 2)
        mm = MotionMeter(hold=3)
        for k in range(4):
            out = mm.update(tex[50:450, 50 + 8 * k:690 + 8 * k].astype(np.uint8))
        self.assertAlmostEqual(out, 8, delta=1.5)
        for _ in range(4):
            out = mm.update(tex[50:450, 74:714].astype(np.uint8))
        self.assertLess(out, 1)


if __name__ == '__main__':
    unittest.main()

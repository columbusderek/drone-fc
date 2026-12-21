"""The trust signal on made-up sequences of warning signs (20 pictures/s)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v.trust import Trust  # noqa: E402


def sign(ok=True, link=None, step=10., started=True):
    q = dict(ok=ok, dt=.05, started=started, step_mm=step)
    return q if link is None else dict(q, link_new=link, sd_v=.01)


class TrustTest(unittest.TestCase):
    def run_(self, *parts):
        t, out = Trust(), []
        for n, kw in parts:
            out += [t.update(sign(**kw)) for _ in range(n)]
        return t, out

    def test_start_then_good(self):
        t, out = self.run_((5, dict(started=False)), (20, dict(link=1.)))
        self.assertEqual(out, ['start'] * 5 + ['good'] * 20)
        self.assertLess(t.speed_sd, .05)

    def test_disagreement_is_bad_at_once_and_clears_after_quiet(self):
        t, out = self.run_((5, dict(link=1.)), (1, dict(link=100.)), (15, dict(link=1.)))
        self.assertEqual(out[5:], ['bad'] * 16)
        self.assertEqual(t.why, 'fooled')
        t, out = self.run_((5, dict(link=1.)), (1, dict(link=100.)), (25, dict(link=1.)))
        self.assertEqual(out[-1], 'good')

    def test_jump_is_bad(self):
        t, out = self.run_((5, dict()), (1, dict(step=400.)))
        self.assertEqual((out[-1], t.why), ('bad', 'jump'))

    def test_short_blackout_coasts_long_one_is_bad(self):
        _, out = self.run_((5, dict()), (20, dict(ok=False)), (30, dict()))
        self.assertEqual(out[5:25], ['coast'] * 20)
        self.assertEqual(out[-1], 'good')
        t, out = self.run_((5, dict()), (40, dict(ok=False)))
        self.assertEqual((out[-1], t.why), ('bad', 'blind'))

    def test_flicker_does_not_clear_it(self):
        _, out = self.run_((5, dict()), *[(3, dict(ok=False)), (1, dict())] * 20)
        self.assertEqual(out[-20:], ['bad'] * 20)

    def test_crowded_by_movers(self):
        """Every third picture lost while most points were movers: bad, though never blind for long."""
        t, out = Trust(), []
        for k in range(60):
            out.append(t.update(dict(sign(ok=k % 3 > 0), had=500, gated=450)))
        self.assertEqual((out[-1], t.why), ('bad', 'crowded'))

    def test_speed_uncertainty_grows_while_blind(self):
        a, _ = self.run_((5, dict(link=1.)))
        b, _ = self.run_((5, dict(link=1.)), (20, dict(ok=False)))
        self.assertGreater(b.speed_sd, 2 * a.speed_sd)


if __name__ == '__main__':
    unittest.main()

import sys, tempfile, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from p6v.board import BoardSpec
from p6v.capture import Session, SyntheticSource, novelty, view_stats

SPEC = BoardSpec(11, 8, 0.024, 0.018, 'DICT_5X5_100')


class Capture(unittest.TestCase):
    def test_still_and_novel_views_only(self):
        src = SyntheticSource(SPEC, seed=4, frames_per_pose=8)
        with tempfile.TemporaryDirectory() as d:
            s = Session(d, SPEC, min_common=15)
            saved_at = []
            for k in range(24):                     # three poses of 8 frames each
                l, r, t = src.read()
                if s.process(l, r, t)['saved']:
                    saved_at.append(k)
            s.log.close()
            # Never on the first frames of a pose (must be still), at most once per pose.
            self.assertTrue(all(k % 8 >= s.still_frames - 1 for k in saved_at), saved_at)
            self.assertEqual(len(saved_at), len({k // 8 for k in saved_at}))
            self.assertGreaterEqual(len(saved_at), 2)
            self.assertEqual(len(list(Path(d).glob('left_*.png'))), len(saved_at))

    def test_novelty_zero_for_same_view(self):
        dl = (np.arange(4), np.array([[100., 100], [200, 100], [100, 200], [200, 210]]))
        st = view_stats(dl, dl, (1280, 800))
        self.assertEqual(novelty(st, [st]), 0.0)
        self.assertEqual(novelty(st, []), np.inf)


if __name__ == '__main__':
    unittest.main()

"""End-to-end: render a synthetic stereo dataset, calibrate it, compare with truth and REQ-A4."""
import sys, tempfile, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import numpy as np
from p6v import synth
from p6v.board import BoardSpec

SPEC = BoardSpec(11, 8, 0.024, 0.018, 'DICT_5X5_100')


class CalibrateSynthetic(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import stereo_calibrate
        cls.tmp = tempfile.TemporaryDirectory()
        board = Path(cls.tmp.name) / 'board.json'
        SPEC.save(board)
        cls.rig = synth.nominal_rig(0.12, seed=2)
        synth.make_dataset(cls.tmp.name, SPEC, cls.rig, n_views=24, seed=2)
        cls.res = stereo_calibrate.run(cls.tmp.name, board, log=lambda m: None)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_meets_req_a4(self):
        p = self.res['report']['pass']
        self.assertTrue(p['reprojection'] and p['epipolar'] and p['known_distance'], self.res['report'])

    def test_matches_truth(self):
        tc = self.res['truth_check']
        for eye in ('left', 'right'):
            self.assertLess(abs(tc[eye]['fx_pct']), 0.2)
            self.assertLess(abs(tc[eye]['cx_px']), 2.0)
        self.assertLess(abs(tc['baseline_pct']), 0.1)
        self.assertLess(tc['rotation_deg'], 0.05)

    def test_output_schema(self):
        r = self.res
        self.assertEqual(r['schema'], 'p6v.stereo_calibration/1')
        self.assertEqual(np.array(r['rectification']['P2']).shape, (3, 4))
        self.assertAlmostEqual(r['baseline_m'], 0.12, places=3)


if __name__ == '__main__':
    unittest.main()

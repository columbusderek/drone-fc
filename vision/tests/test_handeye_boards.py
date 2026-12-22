"""Hand-eye board poses (plan Step 8): synthetic marks of the letter board, pose read back from the mark pictures."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import cv2
import numpy as np
from handeye_boards import board_poses
from p6v import geom
from p6v.board import BoardSpec
from p6v.synth import BoardScene, nominal_rig

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / 'configs' / 'depth_target_letter.json'


class HandEyeBoards(unittest.TestCase):
    def test_marks_give_board_pose(self):
        spec, rig, rng = BoardSpec.load(BOARD), nominal_rig(0.15, seed=4), np.random.default_rng(4)
        scene = BoardScene(spec)
        w, h = spec.size_m()
        truth = []
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            cal = dict(rig.to_json(), created='test', image_size=[1280, 800])
            for e in ('left', 'right'):
                cal[e] = dict(K=cal[e]['K'], dist=cal[e]['dist'])
            (d / 'cal.json').write_text(json.dumps(cal))
            run = d / 'register_test'
            run.mkdir()
            with open(d / 'marks.jsonl', 'w') as f:
                for i, (tilt, z) in enumerate([(0, .35), (25, .4), (-20, .3)]):
                    R = geom.rot_xyz(np.deg2rad(tilt), np.deg2rad(10), np.deg2rad(5))
                    T = geom.make_T(R, [0, 0, z] - R @ [w / 2, h / 2, 0])
                    truth.append(T)
                    for e, cam, Tc in (('left', rig.left, T), ('right', rig.right, rig.T_right_left @ T)):
                        cv2.imwrite(str(run / f'mark_{i:02d}_{e}.png'), scene.view(cam, Tc, rng))
                    f.write(json.dumps(dict(index=i, frame=10 * i, still=True,
                                            meta=dict(run='register_test', phi=[i] * 6))) + '\n')
                f.write(json.dumps(dict(index=3, meta=dict(run='register_test'))) + '\n')   # pictures missing
            res = board_poses(d, board=BOARD, calib=d / 'cal.json')
        marks = res['marks']
        self.assertEqual([m['index'] for m in marks], [0, 1, 2, 3])
        self.assertIn('missing', marks[3]['reason'])
        for m, T in zip(marks[:3], truth):
            got = np.array(m['T_left_board'])
            self.assertLess(np.linalg.norm(got[:3, 3] - T[:3, 3]), .002, m)
            self.assertLess(np.degrees(geom.rotation_angle(got[:3, :3].T @ T[:3, :3])), .5, m)
            self.assertLess(m['fit_rms_mm'], 1.0)
            self.assertEqual(m['meta']['phi'], [m['index']] * 6)


if __name__ == '__main__':
    unittest.main()

import json, sys, tempfile, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import cv2
import numpy as np
from p6v.board import BoardSpec, Detector, render

SPEC = BoardSpec(11, 8, 0.024, 0.018, 'DICT_5X5_100')


class Board(unittest.TestCase):
    def test_render_detects_every_corner_at_true_position(self):
        img, origin, ppm = render(SPEC, 3000)
        ids, px = Detector(SPEC).detect(img)
        self.assertEqual(len(ids), SPEC.n_corners)
        expect = origin + SPEC.corners_m()[ids, :2] * ppm - .5
        self.assertLess(np.abs(px - expect).max(), 0.6)

    def test_save_load(self):
        with tempfile.TemporaryDirectory() as d:
            SPEC.save(Path(d) / 'b.json')
            self.assertEqual(BoardSpec.load(Path(d) / 'b.json'), SPEC)

    def test_identify_board(self):
        import identify_board
        for spec in (SPEC, BoardSpec(9, 7, .025, .019, 'DICT_4X4_50')):
            img, _, _ = render(spec, 2500)
            name, x, y, legacy = identify_board.identify(img, log=lambda m: None)
            self.assertEqual((name.split('_')[1], x, y), (spec.dictionary.split('_')[1], spec.squares_x, spec.squares_y))


if __name__ == '__main__':
    unittest.main()

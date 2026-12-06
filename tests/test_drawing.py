import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from controllers.ur5e_controller.game_functions.drawing import (  # noqa: E402
    mark_size_for_cell,
    mark_strokes,
)


class DrawingTest(unittest.TestCase):
    def test_mark_size_scales_with_cell_size(self):
        self.assertAlmostEqual(mark_size_for_cell(0.08), 0.0552)
        self.assertAlmostEqual(mark_size_for_cell(0.10), 0.069)
        with self.assertRaises(ValueError):
            mark_size_for_cell(0.0)

    def test_x_has_two_diagonal_strokes(self):
        strokes = mark_strokes((1.0, 2.0), "X", 0.06)
        self.assertEqual(len(strokes), 2)
        self.assertEqual(len(strokes[0]), 2)
        self.assertEqual(len(strokes[1]), 2)
        self.assertAlmostEqual(strokes[0][0][0], 0.97)
        self.assertAlmostEqual(strokes[0][0][1], 1.97)
        self.assertAlmostEqual(strokes[0][1][0], 1.03)
        self.assertAlmostEqual(strokes[0][1][1], 2.03)

    def test_o_has_one_closed_16_point_polygon(self):
        strokes = mark_strokes((0.0, 0.0), "O", 0.06)
        self.assertEqual(len(strokes), 1)
        self.assertEqual(len(strokes[0]), 16)
        radius = math.hypot(*strokes[0][0])
        self.assertAlmostEqual(radius, 0.03, places=12)
        self.assertEqual(len({point for point in strokes[0]}), 16)

    def test_bad_arguments(self):
        with self.assertRaises(ValueError):
            mark_strokes((0.0,), "X", 0.06)
        with self.assertRaises(ValueError):
            mark_strokes((0.0, 0.0), "Z", 0.06)
        with self.assertRaises(ValueError):
            mark_strokes((0.0, 0.0), "X", 0.0)


if __name__ == "__main__":
    unittest.main()

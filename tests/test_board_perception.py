"""Tests for robotics_functions/board_perception.py and view_pose.py, on
real wrist-camera frames saved in Webots at the view pose (tests/data):

    view_A.png / view_B.png   red dash in (2,0), blue dash in (0,1), seen by A and by B
    after_redraw.png          red dashes in (2,1) and (1,0), blue dash in (0,1) (A)
    cool.png                  red (2,1), blue (0,1) under blue-tinted light (A)
"""

import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "controllers" / "ur5e_controller"), str(ROOT)]

from controllers.ur5e_controller.robotics_functions.board_perception import (  # noqa: E402
    board_text, perceive_board,
)
from controllers.ur5e_controller.robotics_functions.view_pose import grid_lines_px  # noqa: E402

DATA = Path(__file__).resolve().parent / "data"


def load(name):
    img = cv2.imread(str(DATA / name))
    assert img is not None, name
    return img


class PerceiveBoardTest(unittest.TestCase):
    def test_robot_a(self):
        self.assertEqual(board_text(perceive_board(load("view_A.png"), "UR5e_A")), ".O.|...|X..")

    def test_robot_b_sees_the_same_board(self):
        """B's image is rotated 180 deg; the result is in the shared convention."""
        self.assertEqual(board_text(perceive_board(load("view_B.png"), "UR5e_B")), ".O.|...|X..")

    def test_three_marks(self):
        self.assertEqual(board_text(perceive_board(load("after_redraw.png"), "UR5e_A")), ".O.|X..|.X.")

    def test_cool_light(self):
        self.assertEqual(board_text(perceive_board(load("cool.png"), "UR5e_A")), ".O.|...|.X.")

    def test_empty_board(self):
        """An all-white frame has no marks."""
        white = np.full((480, 640, 3), 245, np.uint8)
        self.assertEqual(board_text(perceive_board(white, "UR5e_A")), "...|...|...")


class GridTest(unittest.TestCase):
    def test_measured_lines(self):
        """The measured lines are spaced 101-104 px (1 px reading error); the
        model uses even spacing, within 2 px (cells keep a 15 px margin)."""
        xs, ys = grid_lines_px(0.24)
        np.testing.assert_allclose(xs, [109, 212, 316, 417], atol=2)
        np.testing.assert_allclose(ys, [86, 189, 293, 395], atol=2)

    def test_scales_with_board_size(self):
        xs, _ = grid_lines_px(0.30)
        self.assertAlmostEqual((xs[3] - xs[0]) / 0.30, (417 - 109) / 0.24, delta=3)


if __name__ == "__main__":
    unittest.main()

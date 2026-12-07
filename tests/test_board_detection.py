"""Tests for robotics_functions/board_detection.py: edge detection of the
board on real wrist-camera frames (tests/data, see test_board_perception.py)
and the pixel -> table conversion."""

import math
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "controllers" / "ur5e_controller"), str(ROOT)]

import frames  # noqa: E402
from controllers.ur5e_controller.robotics_functions import board_detection as bd  # noqa: E402
from controllers.ur5e_controller.robotics_functions.board_perception import (  # noqa: E402
    board_text, perceive_board,
)
from controllers.ur5e_controller.robotics_functions.view_pose import NOMINAL_BOARD  # noqa: E402

DATA = Path(__file__).resolve().parent / "data"


def load(name):
    img = cv2.imread(str(DATA / name))
    assert img is not None, name
    return img


class DetectBoardTest(unittest.TestCase):
    def test_view_a(self):
        """Measured in Webots: grid centre (263, 240.5) px, outline 314.5 px."""
        d = bd.detect_board(load("view_A.png"))
        np.testing.assert_allclose(d["center_px"], (263.0, 240.5), atol=1.5)
        self.assertAlmostEqual(d["side_px"], 314.5, delta=2)
        self.assertAlmostEqual(d["angle_deg"], 0.0, delta=0.5)

    def test_view_b(self):
        d = bd.detect_board(load("view_B.png"))
        np.testing.assert_allclose(d["center_px"], (263.0, 240.5), atol=1.5)
        self.assertAlmostEqual(d["side_px"], 314.5, delta=2)

    def test_rotated_board(self):
        """Rotate the frame 10 deg about the board centre: the angle follows."""
        img = load("view_A.png")
        M = cv2.getRotationMatrix2D((263.0, 240.5), -10, 1.0)
        img = cv2.warpAffine(img, M, (640, 480), borderValue=(40, 60, 90))
        d = bd.detect_board(img)
        self.assertIsNotNone(d)
        a = (d["angle_deg"] + 45) % 90 - 45
        self.assertAlmostEqual(abs(a), 10.0, delta=1.0)

    def test_scaled_and_shifted_board(self):
        """Find the board's actual image position and size, not a larger scene contour."""
        original = load("view_A.png")
        for scale, dx, dy in ((0.8, 30, 20), (1.2, 20, 0)):
            with self.subTest(scale=scale, dx=dx, dy=dy):
                M = cv2.getRotationMatrix2D((263.0, 240.5), 0, scale)
                M[0, 2] += dx
                M[1, 2] += dy
                img = cv2.warpAffine(original, M, (640, 480), borderValue=(45, 55, 75))
                d = bd.detect_board(img)
                self.assertIsNotNone(d)
                np.testing.assert_allclose(d["center_px"], (263 + dx, 240.5 + dy), atol=1.5)
                self.assertAlmostEqual(d["side_px"], 314.5 * scale, delta=3)
                self.assertEqual(
                    board_text(perceive_board(img, "UR5e_A", detection=d)),
                    ".O.|...|X..",
                )

    def test_board_with_clipped_outer_border(self):
        """Recover the full board when only its central grid lines are visible."""
        img = np.full((480, 640, 3), 245, np.uint8)
        for x in (155, 372):
            cv2.line(img, (x, 0), (x, 479), (15, 15, 15), 8)
        for y in (133, 349):
            cv2.line(img, (0, y), (639, y), (15, 15, 15), 8)
        cv2.line(img, (235, 213), (291, 269), (0, 0, 255), 10)
        cv2.line(img, (235, 269), (291, 213), (0, 0, 255), 10)
        cv2.circle(img, (480, 241), 42, (255, 0, 0), 9)

        detection = bd.detect_board(img)
        self.assertIsNotNone(detection)
        np.testing.assert_allclose(detection["center_px"], (263, 240.5), atol=1)
        self.assertAlmostEqual(detection["side_px"], 3 * 217 + bd.SIDE_OFFSET_PX, delta=2)
        estimated_size = (detection["side_px"] - bd.SIDE_OFFSET_PX) * 0.43 / bd.FOCAL_PX
        self.assertAlmostEqual(estimated_size, 0.5, delta=0.01)
        self.assertEqual(
            board_text(perceive_board(img, "UR5e_A", detection=detection)),
            "...|.XO|...",
        )

    def test_no_board(self):
        self.assertIsNone(bd.detect_board(np.full((480, 640, 3), 90, np.uint8)))

    def test_dim_light_lowers_edge_strength(self):
        """The edge strength (Sobel) follows the light: half the brightness,
        about half the strength. This is what the lighting experiment varies."""
        img = load("view_A.png")
        bright = bd.detect_board(img)["edge_strength"]
        dim = bd.detect_board((img * 0.5).astype(np.uint8))
        self.assertIsNotNone(dim)
        self.assertLess(dim["edge_strength"], 0.7 * bright)

    def test_marks_with_detection(self):
        for name, robot, want in [("view_A.png", "UR5e_A", ".O.|...|X.."),
                                  ("view_B.png", "UR5e_B", ".O.|...|X.."),
                                  ("after_redraw.png", "UR5e_A", ".O.|X..|.X."),
                                  ("cool.png", "UR5e_A", ".O.|...|.X.")]:
            img = load(name)
            got = perceive_board(img, robot, detection=bd.detect_board(img))
            self.assertEqual(board_text(got), want, name)


class BoardFromDetectionTest(unittest.TestCase):
    """A synthetic camera above the board: project the true board into pixels,
    then check board_from_detection gives it back."""

    def setUp(self):
        self.name = "UR5e_A"
        self.true = frames.board()
        self.c = frames.world_to_base(self.true["center"], self.name)
        # Flange pointing down, x along base +x; 0.43 m above the board.
        self.R = np.array([[1.0, 0, 0], [0, -1.0, 0], [0, 0, -1.0]])
        F = self.c + np.array([0.02, -0.03, 0.43 - bd.CAM_Z])
        self.T06 = np.eye(4)
        self.T06[:3, :3], self.T06[:3, 3] = self.R, F

    def project(self, p):
        F = self.T06[:3, 3]
        cam = F + bd.CAM_X * self.R[:, 0]
        depth = F[2] + bd.CAM_Z - p[2]
        d = p - cam
        return (bd.PRINCIPAL_PX[0] + d @ -self.R[:, 0] * bd.FOCAL_PX / depth,
                bd.PRINCIPAL_PX[1] + d @ self.R[:, 1] * bd.FOCAL_PX / depth)

    def test_round_trip(self):
        u, v = self.project(self.c)
        np.testing.assert_allclose(bd.pixel_to_base(u, v, self.T06, self.c[2]), self.c, atol=1e-9)

    def test_centre_size_yaw(self):
        side_px = self.true["size"] * bd.FOCAL_PX / 0.43 + bd.SIDE_OFFSET_PX
        det = {"center_px": self.project(self.c), "side_px": side_px, "angle_deg": 0.0}
        est = bd.board_from_detection(det, self.T06, self.name, NOMINAL_BOARD)
        np.testing.assert_allclose(est["center"][:2], self.true["center"][:2], atol=1e-6)
        self.assertAlmostEqual(est["size"], self.true["size"], places=6)
        d_yaw = (est["yaw"] - self.true["yaw"] + math.pi / 4) % (math.pi / 2) - math.pi / 4
        self.assertAlmostEqual(d_yaw, 0.0, places=3)

    def test_bigger_board(self):
        """A board 1.25x as large in the image is 1.25x as large on the table."""
        side_px = 0.30 * bd.FOCAL_PX / 0.43 + bd.SIDE_OFFSET_PX
        det = {"center_px": self.project(self.c), "side_px": side_px, "angle_deg": 0.0}
        est = bd.board_from_detection(det, self.T06, self.name, NOMINAL_BOARD)
        self.assertAlmostEqual(est["size"], 0.30, places=6)


if __name__ == "__main__":
    unittest.main()

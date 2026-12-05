"""Tests for controllers/ur5e_controller/frames.py (SPEC W4).

Run from the repo root:
    .venv/bin/python3 -m unittest discover tests -v
"""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "controllers" / "ur5e_controller"))
import frames  # noqa: E402

DEFAULT_BOARD = frames.board()


class FramesTest(unittest.TestCase):
    def setUp(self):
        frames.set_board(center=DEFAULT_BOARD["center"], size=DEFAULT_BOARD["size"],
                         yaw=DEFAULT_BOARD["yaw"])

    def assertClose(self, a, b, tol=1e-4):
        np.testing.assert_allclose(np.asarray(a, float), np.asarray(b, float), atol=tol)

    # --- base <-> world ----------------------------------------------------
    def test_round_trip(self):
        rng = np.random.default_rng(0)
        for name in ("UR5e_A", "UR5e_B", "A", "B"):
            for p in rng.uniform(-2, 4, size=(20, 3)):
                self.assertClose(frames.base_to_world(frames.world_to_base(p, name), name), p, 1e-12)
                self.assertClose(frames.world_to_base(frames.base_to_world(p, name), name), p, 1e-12)

    def test_board_centre_matches_supervisor(self):
        # Measured with the Supervisor in Webots (DEVLOG Steps 5 and 9).
        c = frames.board()["center"]
        self.assertClose(frames.world_to_base(c, "A"), [0.55, 0.10, 0.001])
        self.assertClose(frames.world_to_base(c, "B"), [0.55, -0.10, 0.001])

    def test_base_origin(self):
        self.assertClose(frames.base_to_world([0, 0, 0], "A"), [0, 2.2, 0.7])
        self.assertClose(frames.base_to_world([0, 0, 0], "B"), [0, 3.3, 0.7])

    def test_set_base_pose_from_supervisor_orientation(self):
        t, rot = frames.base_pose("A")
        frames.set_base_pose("A", t, rot.flatten().tolist())   # 9 row-major numbers
        self.assertClose(frames.base_pose("A")[1], rot, 1e-12)

    def test_unknown_robot(self):
        with self.assertRaises(KeyError):
            frames.world_to_base([0, 0, 0], "C")

    # --- cells -------------------------------------------------------------
    def test_cell_convention(self):
        c = frames.board()["center"]
        self.assertClose(frames.cell_center_world(1, 1), c)
        self.assertClose(frames.cell_center_world(0, 0), c + [-0.08, 0.08, 0])   # B side, -x
        self.assertClose(frames.cell_center_world(2, 2), c + [0.08, -0.08, 0])   # A side, +x

    def test_row_nearest_each_robot(self):
        # Row 2 is one cell (0.08 m) closer to A than the centre; row 0 to B.
        self.assertClose(frames.cell_center_base(2, 1, "A"), [0.47, 0.10, 0.001])
        self.assertClose(frames.cell_center_base(0, 1, "B"), [0.47, -0.10, 0.001])

    def test_size_changes_cells(self):
        frames.set_board(size=0.30)
        self.assertAlmostEqual(frames.cell_size(), 0.10)
        c = frames.board()["center"]
        self.assertClose(frames.cell_center_world(0, 0), c + [-0.10, 0.10, 0])

    def test_yaw(self):
        frames.set_board(yaw=np.pi / 2)
        c = frames.board()["center"]
        # Row 0's offset (0, +cell) turns 90 deg about z into (-cell, 0).
        self.assertClose(frames.cell_center_world(0, 1), c + [-0.08, 0, 0])

    def test_rotation_matrix_same_as_yaw(self):
        yaw = 0.3
        frames.set_board(yaw=yaw)
        expected = frames.cell_center_world(0, 0)
        c, s = np.cos(yaw), np.sin(yaw)
        frames.set_board(yaw=0.0)
        frames.set_board(rotation=[c, -s, 0, s, c, 0, 0, 0, 1])
        self.assertClose(frames.cell_center_world(0, 0), expected, 1e-12)

    def test_corners(self):
        c = frames.board()["center"]
        h = 0.12
        corners = frames.board_corners_world()
        self.assertClose(corners[0], c + [-h, h, 0])    # (0,0) corner
        self.assertClose(corners[2], c + [h, -h, 0])    # (2,2) corner

    def test_board_yaw_base(self):
        # A's base is turned +90 deg, B's -90 deg; the board has yaw 0.
        self.assertAlmostEqual(frames.board_yaw_base("A"), -np.pi / 2, places=4)
        self.assertAlmostEqual(frames.board_yaw_base("B"), np.pi / 2, places=4)
        frames.set_board(yaw=0.3)
        self.assertAlmostEqual(frames.board_yaw_base("B"), np.pi / 2 + 0.3, places=4)

    def test_bad_cell(self):
        with self.assertRaises(ValueError):
            frames.cell_center_world(3, 0)


if __name__ == "__main__":
    unittest.main()

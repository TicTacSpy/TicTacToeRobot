"""TurnTest.TRUST_CAMERA: the game plays from the board the camera sees."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "controllers" / "ur5e_controller"))
from controllers.ur5e_controller.experiment.turn_test import TurnTest  # noqa: E402


class FakeLink:
    def __init__(self, me="A", moves=()):
        self.me = me
        self.moves = list(moves)
        self.over = None
        self.done = []

    def send_over(self, result):
        self.over = result

    def send_done(self, r, c):
        self.done.append((r, c))
        self.moves.append((self.me, r, c))


def game(trust, moves=()):
    test = TurnTest("UR5e_A", FakeLink("A", moves))
    test.TRUST_CAMERA = trust
    return test


EMPTY = [[None] * 3 for _ in range(3)]


class TrustCameraTest(unittest.TestCase):
    def test_camera_sees_a_finished_board(self):
        """Red light: the camera reads a full row of X, so the game ends."""
        test = game(trust=True)
        seen = [["X", "X", "X"], [None] * 3, [None] * 3]
        test._choose_and_draw(seen)
        self.assertEqual(test.link.over, "X")
        self.assertEqual(test.state, "OVER")

    def test_game_over_from_the_camera_board_plus_my_move(self):
        """The camera saw two X in row 0 that the move log does not have:
        my X in (0, 2) completes the row on the camera's board."""
        test = game(trust=True, moves=[("B", 2, 2)])
        test.play_board = [["X", "X", None], [None] * 3, [None, None, "O"]]
        test.cell, test.state = (0, 2), "DRAW"
        test._on_finished()
        self.assertEqual(test.link.over, "X")
        self.assertEqual(test.state, "OVER")

    def test_off_plays_from_the_move_log(self):
        """Same as above without TRUST_CAMERA: the move log has no X row."""
        test = game(trust=False, moves=[("B", 2, 2)])
        test.play_board = [["X", "X", None], [None] * 3, [None, None, "O"]]
        test.cell, test.state = (0, 2), "DRAW"
        test._on_finished()
        self.assertIsNone(test.link.over)
        self.assertEqual(test.state, "WAIT")


if __name__ == "__main__":
    unittest.main()

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from controllers.ur5e_controller.game_functions.game_logic import (  # noqa: E402
    blunder_move, choose_move, minimax, winner,
)


class GameLogicTest(unittest.TestCase):
    def test_row_win(self):
        board = [["X", "X", "X"], [None, "O", None], [None, "O", None]]
        self.assertEqual(winner(board), "X")

    def test_column_win(self):
        board = [["X", "O", None], ["X", "O", None], [None, "O", "X"]]
        self.assertEqual(winner(board), "O")

    def test_diagonal_win(self):
        board = [["X", "O", None], [None, "X", "O"], [None, None, "X"]]
        self.assertEqual(winner(board), "X")

    def test_full_board_is_draw(self):
        board = [["X", "O", "X"], ["X", "O", "O"], ["O", "X", "X"]]
        self.assertEqual(winner(board), "draw")

    def test_open_board_is_unresolved(self):
        board = [["X", None, None], [None, "X", None], ["O", None, None]]
        self.assertIsNone(winner(board))


class ChooseMoveTest(unittest.TestCase):
    def test_takes_the_win(self):
        board = [["X", "X", None], ["O", "O", None], [None, None, None]]
        self.assertEqual(choose_move(board, "X"), (0, 2))

    def test_blunder_loses(self):
        """After X takes a corner, O's only safe reply is the centre; every
        blunder must lose against perfect play."""
        board = [["X", None, None], [None, None, None], [None, None, None]]
        for _ in range(20):
            r, c = blunder_move([row[:] for row in board], "O")
            self.assertNotEqual((r, c), (1, 1))
            after = [row[:] for row in board]
            after[r][c] = "O"
            self.assertEqual(minimax(after, "X", "O"), -1)

    def test_blunder_falls_back_to_a_free_cell(self):
        board = [["X", "O", "X"], ["X", "O", "O"], ["O", "X", None]]
        self.assertEqual(blunder_move(board, "X"), (2, 2))

    def test_blunder_rate_one_uses_blunder(self):
        board = [["X", None, None], [None, None, None], [None, None, None]]
        self.assertNotEqual(choose_move(board, "O", mistake_rate=1.0, mistake="blunder"), (1, 1))


if __name__ == "__main__":
    unittest.main()

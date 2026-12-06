import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from controllers.ur5e_controller.game_functions.game_logic import winner  # noqa: E402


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


if __name__ == "__main__":
    unittest.main()

"""Small tic-tac-toe board helpers used by the turn-taking demo."""


def winner(board):
    """Return "X", "O", "draw", or None for an unresolved 3x3 board."""
    for mark in ("X", "O"):
        for row in range(3):
            if all(board[row][col] == mark for col in range(3)):
                return mark
        for col in range(3):
            if all(board[row][col] == mark for row in range(3)):
                return mark
        if all(board[i][i] == mark for i in range(3)):
            return mark
        if all(board[i][2 - i] == mark for i in range(3)):
            return mark

    if all(board[row][col] is not None for row in range(3) for col in range(3)):
        return "draw"
    return None

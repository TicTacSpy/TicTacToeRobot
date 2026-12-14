"""Small tic-tac-toe board helpers used by the turn-taking demo."""

import functools
import random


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


def free_cells(board):
    """Return every (r, c) whose cell is still empty."""
    return [(r, c) for r in range(3) for c in range(3) if board[r][c] is None]


def minimax(board, turn, me):
    """Score this board for `me`, if `turn` moves next and both sides play perfectly.

    Results are cached by position: tic-tac-toe has only a few thousand
    positions, so the first move takes milliseconds instead of ~3.6 s (which
    froze the whole simulation, since Webots waits for every controller).
    """
    return _minimax_cached(tuple(tuple(row) for row in board), turn, me)


@functools.lru_cache(maxsize=None)
def _minimax_cached(cells, turn, me):
    board = [list(row) for row in cells]
    # 1. Stop: the game is over, so score it.
    result = winner(board)
    if result == me:
        return 1
    if result == "draw":
        return 0
    if result is not None:      # the opponent won
        return -1

    # 2. Not over: try every free cell.
    other = "O" if turn == "X" else "X"
    scores = []
    for r, c in free_cells(board):
        board[r][c] = turn                          # pretend to play here
        scores.append(_minimax_cached(tuple(tuple(row) for row in board), other, me))  # opponent moves next
        board[r][c] = None                          # undo

    # 3. I take the best score; the opponent takes the worst one for me.
    return max(scores) if turn == me else min(scores)


def blunder_move(board, me):
    """A move that loses against perfect play, if there is one; otherwise a
    random free cell. None if the board is full."""
    cells = free_cells(board)
    if not cells:
        return None
    other = "O" if me == "X" else "X"
    losing = []
    for r, c in cells:
        board[r][c] = me
        if minimax(board, other, me) < 0:
            losing.append((r, c))
        board[r][c] = None
    return random.choice(losing or cells)


def choose_move(board, me, mistake_rate=0.0, mistake="random"):
    """Return the (r, c) with the best minimax score for `me`.

    mistake_rate: chance (0..1) of making a mistake instead, so a game
    between two robots does not always end in a draw.
    mistake: "random" plays a random free cell (often harmless, so many
    games still end in a draw); "blunder" plays a move that lets the
    opponent force a win (blunder_move), so almost every game has a winner.
    """
    if random.random() < mistake_rate:
        if mistake == "blunder":
            return blunder_move(board, me)
        cells = free_cells(board)
        return random.choice(cells) if cells else None

    other = "O" if me == "X" else "X"

    # Win right away if possible (minimax alone treats a slow win the same).
    for r, c in free_cells(board):
        board[r][c] = me
        won = winner(board) == me
        board[r][c] = None
        if won:
            return (r, c)

    best_score, best_cell = None, None
    for r, c in free_cells(board):
        board[r][c] = me
        score = minimax(board, other, me)
        board[r][c] = None
        if best_score is None or score > best_score:
            best_score, best_cell = score, (r, c)
    return best_cell

"""Stroke geometry for the tic-tac-toe marks.

The returned points are in the robot base frame.  The caller supplies the
cell centre and mark size, and converts the resulting points to pen-tip
waypoints at the board's drawing height.
"""

import math

MARK_CELL_FRACTION = 0.69


def mark_size_for_cell(cell_size):
    """Return a mark bounding size that occupies 69% of one board cell."""
    cell_size = float(cell_size)
    if not math.isfinite(cell_size) or cell_size <= 0:
        raise ValueError("cell_size must be a positive finite number")
    return cell_size * MARK_CELL_FRACTION


def mark_strokes(center_xy, mark, size):
    """Return pen-down stroke point lists for an X or O.

    ``center_xy`` is (x, y), ``size`` is the side length of the mark's
    bounding square, and the mark is fitted to that bounding size.

    X: two diagonal strokes.
    O: one 16-vertex polygon tracing a circle.
    """
    if len(center_xy) != 2:
        raise ValueError("center_xy must contain exactly two coordinates")

    cx, cy = (float(center_xy[0]), float(center_xy[1]))
    size = float(size)
    if not math.isfinite(cx) or not math.isfinite(cy):
        raise ValueError("center_xy coordinates must be finite")
    if not math.isfinite(size) or size <= 0:
        raise ValueError("size must be a positive finite number")

    mark = str(mark).upper()
    half = 0.5 * size

    if mark == "X":
        return [
            [(cx - half, cy - half), (cx + half, cy + half)],
            [(cx - half, cy + half), (cx + half, cy - half)],
        ]

    if mark == "O":
        return [[
            (cx + half * math.cos(2 * math.pi * i / 16),
             cy + half * math.sin(2 * math.pi * i / 16))
            for i in range(16)
        ]]

    raise ValueError("mark must be 'X' or 'O'")

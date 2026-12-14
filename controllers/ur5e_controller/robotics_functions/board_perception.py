"""Read the board from one wrist-camera frame taken at the view pose
(SPEC 4.3 / 4.5 PERCEIVE). A first, simple version that P2 can replace or
improve (V1-V3); the interface stays perceive_board(img_bgr, robot_name).

Method:
    1. Find the cells. With a detection from board_detection.detect_board
       (edge detection), warp the board's 4 detected corners to a WARP_PX
       square and cut it in thirds; otherwise use the grid's expected pixels
       at the view pose (view_pose.grid_lines_px, scaled for the board
       size). Each cell keeps a CELL_MARGIN band inside, so the black grid
       lines are not counted.
    2. In each cell count red ink pixels (A's X) and blue ink pixels (B's O)
       with HSV thresholds (red wraps around H = 0).
    3. A cell holds a mark if its ink fraction is at least MIN_INK_FRACTION;
       if both colours pass, the larger one wins.
    4. B looks from the other side, so its image is rotated 180 deg: image
       cell (i, j) is board cell (2 - i, 2 - j). The result is always in the
       shared convention (SPEC 4.4).

The thresholds work under the normal light. Under coloured or dim light
they are expected to fail sometimes; that is what Experiment 2 measures.
"""

import cv2
import numpy as np

from controllers.ur5e_controller.robotics_functions.view_pose import grid_lines_px

CELL_MARGIN = 0.15        # fraction of a cell skipped on each side (grid lines are ~4 px)
WARP_PX = 300             # side of the straightened board image
MIN_INK_FRACTION = 0.02   # a 3 cm test dash is ~4 %, an X or O ~10 %
SATURATION_MIN = 100
VALUE_MIN = 50


def ink_masks(bgr):
    """Boolean masks of red and blue ink pixels."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    coloured = (s > SATURATION_MIN) & (v > VALUE_MIN)
    red = coloured & ((h < 10) | (h > 170))
    blue = coloured & (h > 100) & (h < 130)
    return red, blue


def cell_ink(img_bgr, board_size=0.24, detection=None, view_height=None):
    """Red and blue ink fractions per IMAGE cell: two 3x3 arrays, row 0 at
    the top of the image, col 0 on the left. detection: optional result of
    board_detection.detect_board (then the board is straightened first)."""
    if detection is not None:
        square = np.float32([[0, 0], [WARP_PX, 0], [WARP_PX, WARP_PX], [0, WARP_PX]])
        M = cv2.getPerspectiveTransform(np.float32(detection["corners_px"]), square)
        img_bgr = cv2.warpPerspective(img_bgr, M, (WARP_PX, WARP_PX))
        xs = ys = [WARP_PX * k / 3 for k in range(4)]
    else:
        xs, ys = (grid_lines_px(board_size) if view_height is None
                  else grid_lines_px(board_size, view_height))
    red, blue = ink_masks(img_bgr)
    red_f, blue_f = np.zeros((3, 3)), np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            mx = CELL_MARGIN * (xs[j + 1] - xs[j])
            my = CELL_MARGIN * (ys[i + 1] - ys[i])
            y0, y1 = int(round(ys[i] + my)), int(round(ys[i + 1] - my))
            x0, x1 = int(round(xs[j] + mx)), int(round(xs[j + 1] - mx))
            area = max(1, (y1 - y0) * (x1 - x0))
            red_f[i, j] = red[y0:y1, x0:x1].sum() / area
            blue_f[i, j] = blue[y0:y1, x0:x1].sum() / area
    return red_f, blue_f


def perceive_board(img_bgr, robot_name, board_size=0.24, detection=None, view_height=None):
    """3x3 board in the shared convention: 'X' (red), 'O' (blue) or None.
    detection: optional board_detection.detect_board result (preferred);
    view_height: the view pose's height, for the grid without a detection."""
    red_f, blue_f = cell_ink(img_bgr, board_size, detection, view_height)
    flip = robot_name.endswith("B")
    board = [[None] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            r, b = red_f[i, j], blue_f[i, j]
            mark = None
            if max(r, b) >= MIN_INK_FRACTION:
                mark = "X" if r >= b else "O"
            if flip:
                board[2 - i][2 - j] = mark
            else:
                board[i][j] = mark
    return board


def board_text(board):
    """One-line text of a board, e.g. 'X.O|...|..X'."""
    return "|".join("".join(c or "." for c in row) for row in board)

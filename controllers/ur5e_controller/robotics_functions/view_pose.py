"""The wrist-camera view pose (SPEC 4.3), shared by the game (turn_test) and
the lighting / view tests, and where the board's grid lines appear in the
image at that pose.

View pose: the pen tip VIEW_HEIGHT above the board centre, shifted
VIEW_SHIFT toward image-right so the board sits left of the gripper fingers
(which cover x > ~495 px), heading aligned with the board. Tested in Webots
for A and B: all 9 cells visible and upright; B's image is rotated 180 deg.

The numbers were tuned with the pen that used to be fixed in the gripper
(VIEW_TIP_OFFSET). view_tip() moves the target by the difference to the
held pen's tip offset, so the flange, and so the camera, always ends up in
the same place, and the pixel numbers below hold with any pen.
"""

import numpy as np

VIEW_HEIGHT = 0.25       # pen-tip height above the board at the view pose (camera ~0.43 m up)
# 554 px * 0.08 m / 0.43 m ≈ 104 px: the board moves left, clear of the fingers.
VIEW_SHIFT = 0.08
VIEW_TIP_OFFSET = np.array([0.014, 0.0006, -0.1775])   # flange frame, the old fixed pen

# Where the board is expected (world frame, from the world design). The view
# pose aims here; the camera then measures the real centre, size and yaw
# (board_detection.py). It must only be close enough for the board to be in
# view: about +-10 cm for the 0.24 m board.
NOMINAL_BOARD = {"center": np.array([-0.1, 2.75, 0.701]), "size": 0.24, "yaw": 0.0}

# Grid in the image at the view pose, measured in Webots on a 0.24 m board
# (640x480): vertical lines at x = 109, 212, 316, 417 px, horizontal lines at
# y = 86, 189, 293, 395 px, the same for A and B within 1 px. The camera is
# at a fixed height above the board centre, so for another board size the
# grid scales about the same centre.
GRID_CENTER_PX = (263.0, 240.5)
PX_PER_M = 102.8 / 0.08          # cell spacing in px per metre on the board plane


def view_tip(board_center, rot, tip_offset):
    """Pen-tip target (base frame) for the view pose. rot: the drawing
    flange orientation (PenTest.rot); tip_offset: the held pen's tip in the
    flange frame."""
    image_right = -rot[:, 0]                 # base-frame direction of image +x
    tip = np.array(board_center, dtype=float) + VIEW_SHIFT * image_right
    tip[2] = board_center[2] + VIEW_HEIGHT
    return tip + rot @ (np.array(tip_offset, dtype=float) - VIEW_TIP_OFFSET)


def grid_lines_px(board_size=0.24):
    """Pixel positions of the 4 vertical (x) and 4 horizontal (y) grid lines,
    outer border included, for a board of side board_size (m)."""
    cell = board_size / 3 * PX_PER_M
    cx, cy = GRID_CENTER_PX
    offsets = (-1.5, -0.5, 0.5, 1.5)
    return [cx + k * cell for k in offsets], [cy + k * cell for k in offsets]

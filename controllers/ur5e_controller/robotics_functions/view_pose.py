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

# Bigger boards (experiment 1): the camera goes higher so the whole board
# fits in the image. Pinhole: px per metre = FOCAL_PX / camera height, so
# the camera is FOCAL_PX / PX_PER_M ≈ 0.431 m above the board at VIEW_HEIGHT.
FOCAL_PX = 320 / np.tan(np.radians(30))          # 554.26 px (60 deg field of view, 640 px)
CAMERA_ABOVE_TIP = FOCAL_PX / PX_PER_M - VIEW_HEIGHT   # ≈ 0.181 m
# Largest board side in the image: the board is centred at x = 263 px and
# the fingers cover x > ~495 px, so ~410 px leaves a margin on every side.
# Boards up to ~0.32 m keep VIEW_HEIGHT.
MAX_BOARD_PX = 410.0
# The camera sits CAMERA_SHIFT behind the pen tip along image-right (tip
# offset 0.014 m and camera 0.0496 m along the flange x axis), so VIEW_SHIFT
# = CAMERA_SHIFT + the board centre's pixel offset (320 - 263) at the camera height.
CAMERA_SHIFT = VIEW_SHIFT - (320.0 - GRID_CENTER_PX[0]) / PX_PER_M


def view_height(board_size):
    """Pen-tip height above the board for the view pose: VIEW_HEIGHT, or
    higher so a board of side board_size (m) spans at most MAX_BOARD_PX."""
    camera = FOCAL_PX * float(board_size) / MAX_BOARD_PX
    return max(VIEW_HEIGHT, camera - CAMERA_ABOVE_TIP)


def view_shift(height=VIEW_HEIGHT):
    """VIEW_SHIFT for a view pose `height` above the board: keeps the board
    centre at GRID_CENTER_PX in the image (VIEW_SHIFT at VIEW_HEIGHT)."""
    return CAMERA_SHIFT + (320.0 - GRID_CENTER_PX[0]) * (height + CAMERA_ABOVE_TIP) / FOCAL_PX


def view_tip(board_center, rot, tip_offset, height=VIEW_HEIGHT):
    """Pen-tip target (base frame) for the view pose. rot: the drawing
    flange orientation (PenTest.rot); tip_offset: the held pen's tip in the
    flange frame; height: pen tip above the board (view_height())."""
    image_right = -rot[:, 0]                 # base-frame direction of image +x
    tip = np.array(board_center, dtype=float) + view_shift(height) * image_right
    tip[2] = board_center[2] + height
    return tip + rot @ (np.array(tip_offset, dtype=float) - VIEW_TIP_OFFSET)


def grid_lines_px(board_size=0.24, height=VIEW_HEIGHT):
    """Pixel positions of the 4 vertical (x) and 4 horizontal (y) grid lines,
    outer border included, for a board of side board_size (m) seen from a
    view pose `height` above it."""
    cell = board_size / 3 * FOCAL_PX / (height + CAMERA_ABOVE_TIP)
    cx, cy = GRID_CENTER_PX
    offsets = (-1.5, -0.5, 0.5, 1.5)
    return [cx + k * cell for k in offsets], [cy + k * cell for k in offsets]

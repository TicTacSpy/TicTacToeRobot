"""Coordinate frames shared by both arms (SPEC W4, D3).

Frames
------
world   Webots world frame: z up, table top at z = 0.70.
base    A robot's own base frame, the frame FK/IK (kinematic_helpers) work in.
        Checked against the Supervisor: FK and Webots agree to ~1 mm (DEVLOG Steps 7, 9).

Board cell convention (agreed 2026-12-04)
-----------------------------------------
Seen from above with A at the bottom and B at the top, like a matrix:

            UR5e_B (O, blue)
       +-----+-----+-----+
       | 0,0 | 0,1 | 0,2 |   row 0: nearest B   (world +y side)
       +-----+-----+-----+
       | 1,0 | 1,1 | 1,2 |
       +-----+-----+-----+
       | 2,0 | 2,1 | 2,2 |   row 2: nearest A   (world -y side)
       +-----+-----+-----+
     col 0 (world -x)  ->  col 2 (world +x)
            UR5e_A (X, red)

board[r][c] in perception, (r, c) from game logic and "DONE A n r c" messages
all use this convention, for both robots.

The board pose and size are module state, not constants: Experiment 1 changes
the size, so the controller reads them from the Supervisor (set_board) and
cell centres follow automatically.
"""

import numpy as np

# --- Robot bases (world frame), from worlds/TicTacToeRobot.wbt -------------
# Only rotated about z. set_base_pose() can overwrite them from the Supervisor.
def _rot_z(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

_BASES = {
    "UR5e_A": (np.array([0.0, 2.2, 0.7]), _rot_z(1.570846325)),
    "UR5e_B": (np.array([0.0, 3.3, 0.7]), _rot_z(-1.570796)),
}
_ALIASES = {"A": "UR5e_A", "B": "UR5e_B"}

# --- Board (world frame), defaults from the world file ----------------------
_board = {
    "center": np.array([-0.1, 2.75, 0.701]),   # centre of the top surface
    "size": 0.24,                              # side length (m)
    "yaw": 0.0,                                # rotation about world z (rad)
}


def _key(name):
    key = _ALIASES.get(name, name)
    if key not in _BASES:
        raise KeyError(f"unknown robot {name!r}; expected one of {sorted(_BASES)} or A/B")
    return key


# --- Robot base <-> world ----------------------------------------------------
def set_base_pose(name, translation, rotation):
    """Overwrite a robot's base pose, e.g. from the Supervisor.
    rotation: 3x3 matrix, or the 9 numbers of Node.getOrientation() (row-major)."""
    _BASES[_key(name)] = (np.array(translation, dtype=float),
                          np.array(rotation, dtype=float).reshape(3, 3))


def base_pose(name):
    """(translation, 3x3 rotation) of the robot's base in the world frame."""
    t, rot = _BASES[_key(name)]
    return t.copy(), rot.copy()


def world_to_base(p, name):
    """World point -> the robot's base frame:  p_base = R^T (p_world - t)."""
    t, rot = _BASES[_key(name)]
    return rot.T @ (np.asarray(p, dtype=float) - t)


def base_to_world(p, name):
    """Base-frame point -> world:  p_world = R p_base + t."""
    t, rot = _BASES[_key(name)]
    return rot @ np.asarray(p, dtype=float) + t


# --- Board ---------------------------------------------------------------------
def set_board(center=None, size=None, yaw=None, rotation=None):
    """Update the board pose/size. Give either yaw (rad) or rotation
    (3x3 or 9 row-major numbers, e.g. Node.getOrientation()); only the
    rotation about world z is kept."""
    if center is not None:
        _board["center"] = np.array(center, dtype=float)
    if size is not None:
        _board["size"] = float(size)
    if rotation is not None:
        rot = np.array(rotation, dtype=float).reshape(3, 3)
        yaw = np.arctan2(rot[1, 0], rot[0, 0])
    if yaw is not None:
        _board["yaw"] = float(yaw)


def board():
    """Current board as a dict: center (world), size (m), yaw (rad)."""
    return {"center": _board["center"].copy(), "size": _board["size"], "yaw": _board["yaw"]}


def _pick(board):
    """The given board dict (e.g. a camera estimate, same keys as board()),
    or the module's board (set from the Supervisor) if None."""
    return _board if board is None else board


def board_yaw_base(name, board=None):
    """Angle (rad) of the board's x edge in robot `name`'s base frame, in
    (-pi, pi]. The board's edges run along this angle + k * 90 deg."""
    _, rot = base_pose(name)
    a = _pick(board)["yaw"] - np.arctan2(rot[1, 0], rot[0, 0])
    return float(np.arctan2(np.sin(a), np.cos(a)))


def cell_size(board=None):
    return _pick(board)["size"] / 3.0


def _board_to_world(dx, dy, board=None):
    """Offset (dx, dy) in the board's own xy frame -> world point on the board surface."""
    b = _pick(board)
    c, s = np.cos(b["yaw"]), np.sin(b["yaw"])
    return np.array(b["center"], dtype=float) + np.array([c * dx - s * dy, s * dx + c * dy, 0.0])


def cell_center_world(r, c, board=None):
    """World position of the centre of cell (r, c), on the board surface.
    board: optional board dict (e.g. the camera's estimate); default: the
    module's board."""
    if not (0 <= r <= 2 and 0 <= c <= 2):
        raise ValueError(f"cell ({r}, {c}) is outside the 3x3 board")
    cell = cell_size(board)
    # col grows toward +x, row grows toward -y (row 0 is on B's side).
    return _board_to_world((c - 1) * cell, (1 - r) * cell, board)


def cell_center_base(r, c, name, board=None):
    """Cell centre in the given robot's base frame (what IK needs)."""
    return world_to_base(cell_center_world(r, c, board), name)


def board_corners_world(board=None):
    """The 4 outer corners in world frame, in cell order: (0,0) corner,
    (0,2) corner, (2,2) corner, (2,0) corner. Useful for perception checks."""
    h = _pick(board)["size"] / 2.0
    return [_board_to_world(-h, h, board), _board_to_world(h, h, board),
            _board_to_world(h, -h, board), _board_to_world(-h, -h, board)]

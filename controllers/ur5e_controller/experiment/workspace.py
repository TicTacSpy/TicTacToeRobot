"""Experiment 1 setup, offline (no Webots): where on the table can BOTH arms
draw, and where can a board of a given size go?

For every point of a 1 cm grid on the board plane (world frame), each arm
solves IK (the game's own Newton-Raphson solver) for the pen tip at drawing
height and at pen-up height (LIFT higher), with the drawing orientation (pen
straight down, heading aligned with a board of yaw 0). The grid is flooded
outward from the nominal board centre, each point seeded with its
neighbour's solution, like an arm moving there continuously. A point is in
an arm's workspace if both heights converge (< 1 mm, < ~0.5 deg) with the
elbow inside its joint limit (+-pi).

The shared workspace is where both arms can draw. A board of side s fits
at centre c if its whole square lies in the shared workspace, inside the
table, and clear of the pen holders.

Experiment 1 conditions: three sizes, the largest board the wrist camera
sees whole from the usual view pose (CAMERA_MAX_BOARD; the view pose is
not raised for the experiment), 2/3 and 1/3 of it; each size at six
positions (the "corner" uses the largest axis-aligned rectangle inside
the shared workspace):
  "center": midway between the two arms (and their cameras), (0, 2.75);
  "corner": the rectangle's corner on A's (red) side, to A's left (world -x),
            the board's corner on the rectangle's corner;
  "left":   as far left (world -x) as the board fits in the shared
            workspace (the lens, not the rectangle), nearest y = 2.75.
Out of bounds on purpose (part of the board outside the shared workspace):
  "tip_center":  the board's centre on the lens's left tip, where A's and
                 B's reach arcs meet;
  "tip_quarter": 1/4 of the board's width left of that tip;
  "front_A_quarter": straight in front of A (x = 0), 1/4 of the board's
                 depth past the lens's arc on A's side (toward A).

    .venv/bin/python -m controllers.ur5e_controller.experiment.workspace

writes output/experiments/workspace.npz (the maps) and workspace.png, and
prints the test_world_parameters.json values for each condition.
"""

from collections import deque
from pathlib import Path

import cv2
import numpy as np

from controllers.ur5e_controller import frames
from controllers.ur5e_controller.experiment.pen_test import LIFT, PEN_GAP, PenTest
from controllers.ur5e_controller.robotics_functions.view_pose import (
    NOMINAL_BOARD, PX_PER_M, VIEW_TIP_OFFSET,
)

OUT_DIR = Path(__file__).resolve().parents[3] / "output" / "experiments"

GRID = 0.01                           # m
TABLE_X = (-1.1, 1.1)                 # table top, world frame (worlds/TicTacToeRobot.wbt)
TABLE_Y = (2.05, 3.45)
BOARD_Z = 0.701                       # board surface
HOLDERS = [(0.3, 2.6), (0.3, 2.9)]    # pen holders A, B (world x, y)
HOLDER_HALF = 0.015 + 0.01            # holder half-width + 1 cm margin
POS_TOL = 1e-3                        # m
ROT_TOL = 1e-2                        # Frobenius norm of the rotation difference
START_Q = [-0.343, -1.2, 1.5, -2.0, -1.57, 1.03]   # ur5e_controller's initial guess


class Arm:
    """IK for one arm's pen tip with the drawing orientation, in world coordinates."""

    def __init__(self, name, tip_offset=VIEW_TIP_OFFSET):
        self.name = name
        pen = PenTest()
        pen.align_to_board(frames.board_yaw_base(name, board={"yaw": 0.0}))
        self.ik, self.rot, self.rotvec = pen.ik, pen.rot, pen.rotvec
        self.tip_offset = np.array(tip_offset, dtype=float)

    def solve(self, tip_world, seed):
        """(ok, q): IK for the pen tip at tip_world (world frame), from seed."""
        p = frames.world_to_base(np.array(tip_world, dtype=float), self.name)
        flange = p - self.rot @ self.tip_offset
        q = self.ik.getInverseKinematics([*flange, *self.rotvec], seed)
        t = self.ik.getTransformMatrix(q)
        ok = (np.linalg.norm(t[:3, 3] - flange) < POS_TOL
              and np.linalg.norm(t[:3, :3] - self.rot) < ROT_TOL
              and abs(q[2]) <= np.pi
              and np.all(np.abs(q) <= 2 * np.pi))
        return ok, q


def grid_axes():
    xs = np.round(np.arange(TABLE_X[0], TABLE_X[1] + GRID / 2, GRID), 4)
    ys = np.round(np.arange(TABLE_Y[0], TABLE_Y[1] + GRID / 2, GRID), 4)
    return xs, ys


def reach_map(arm, xs, ys, start_xy=NOMINAL_BOARD["center"][:2]):
    """Boolean map [len(ys), len(xs)]: the arm can draw at (x, y)."""
    z_down = BOARD_Z + PEN_GAP
    reach = np.zeros((len(ys), len(xs)), dtype=bool)
    seen = np.zeros_like(reach)
    i0 = int(np.argmin(np.abs(ys - start_xy[1])))
    j0 = int(np.argmin(np.abs(xs - start_xy[0])))

    ok, q0 = arm.solve([xs[j0], ys[i0], z_down + LIFT], START_Q)
    if not ok:
        raise RuntimeError(f"{arm.name}: start point not reachable")
    queue = deque([(i0, j0, q0)])
    seen[i0, j0] = True
    while queue:
        i, j, seed = queue.popleft()
        ok_up, q_up = arm.solve([xs[j], ys[i], z_down + LIFT], seed)
        ok_down, _ = arm.solve([xs[j], ys[i], z_down], q_up) if ok_up else (False, None)
        if not (ok_up and ok_down):
            continue
        reach[i, j] = True
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < len(ys) and 0 <= b < len(xs) and not seen[a, b]:
                seen[a, b] = True
                queue.append((a, b, q_up))
    return reach


def free_map(xs, ys):
    """Boolean map: the board may cover (x, y): on the table, off the holders."""
    X, Y = np.meshgrid(xs, ys)
    free = np.ones(X.shape, dtype=bool)
    for hx, hy in HOLDERS:
        free &= ~((np.abs(X - hx) <= HOLDER_HALF) & (np.abs(Y - hy) <= HOLDER_HALF))
    return free


def board_fits(allowed, size):
    """Boolean map of board centres where a size x size board lies entirely
    in `allowed` (a grid erosion by the board's square)."""
    k = int(round(size / GRID)) + 1
    kernel = np.ones((k, k), dtype=np.uint8)
    out = cv2.erode(allowed.astype(np.uint8), kernel, borderValue=0)
    return out.astype(bool)


def compute(out_dir=OUT_DIR):
    xs, ys = grid_axes()
    maps = {}
    for name in ("UR5e_A", "UR5e_B"):
        print(f"[workspace] {name}: flooding {len(xs)} x {len(ys)} grid ...", flush=True)
        maps[name] = reach_map(Arm(name), xs, ys)
        print(f"[workspace] {name}: {maps[name].sum() * GRID**2:.3f} m^2 reachable")
    both = maps["UR5e_A"] & maps["UR5e_B"]
    out_dir.mkdir(parents=True, exist_ok=True)
    np.savez(out_dir / "workspace.npz", xs=xs, ys=ys,
             reach_A=maps["UR5e_A"], reach_B=maps["UR5e_B"], both=both,
             free=free_map(xs, ys))
    return load(out_dir)


def load(out_dir=OUT_DIR):
    return dict(np.load(out_dir / "workspace.npz"))


def describe(ws):
    xs, ys, both = ws["xs"], ws["ys"], ws["both"]
    rows = np.where(both.any(axis=1))[0]
    cols = np.where(both.any(axis=0))[0]
    print(f"[workspace] shared: {both.sum() * GRID**2:.3f} m^2, "
          f"x {xs[cols[0]]:+.2f}..{xs[cols[-1]]:+.2f}, y {ys[rows[0]]:.2f}..{ys[rows[-1]]:.2f}")
    for y in (2.45, 2.55, 2.65, 2.75, 2.85, 2.95, 3.05):
        i = int(np.argmin(np.abs(ys - y)))
        js = np.where(both[i])[0]
        span = f"x {xs[js[0]]:+.2f}..{xs[js[-1]]:+.2f}" if len(js) else "none"
        print(f"    y = {y:.2f}: {span}")
    allowed = both & ws["free"]
    for s in np.arange(0.10, 0.80, 0.02):
        if not board_fits(allowed, s).any():
            print(f"[workspace] largest board that fits anywhere: {s - 0.02:.2f} m")
            break


def draw(ws, path, boards=(), title=""):
    """PNG of the table: A's reach red, B's blue, shared purple; holders
    black; optional boards (center_xy, size) outlined in green; a single
    board is drawn with its 3x3 grid (one experiment run)."""
    xs, ys = ws["xs"], ws["ys"]
    px = 4                                             # pixels per grid cell
    h, w = len(ys), len(xs)
    img = np.full((h, w, 3), 235, np.uint8)
    img[ws["reach_A"]] = (170, 170, 255)
    img[ws["reach_B"]] = (255, 190, 150)
    img[ws["both"]] = (200, 120, 200)
    img[~ws["free"]] = (0, 0, 0)
    img = cv2.resize(img[::-1], (w * px, h * px), interpolation=cv2.INTER_NEAREST)

    def to_px(x, y):
        return (int(round((x - xs[0]) / GRID * px)), int(round((ys[-1] - y) / GRID * px)))

    for name, colour in (("UR5e_A", (0, 0, 200)), ("UR5e_B", (200, 0, 0))):
        bx, by = frames.base_pose(name)[0][:2]
        cv2.circle(img, to_px(bx, by), int(0.08 / GRID * px), colour, -1)
        cv2.putText(img, name[-1], to_px(bx + 0.1, by - 0.02),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, colour, 2)
    for (cx, cy), s in boards:
        cv2.rectangle(img, to_px(cx - s / 2, cy + s / 2), to_px(cx + s / 2, cy - s / 2),
                      (0, 150, 0), 2)
        if len(boards) == 1:                      # one run: white board with its grid
            cv2.rectangle(img, to_px(cx - s / 2, cy + s / 2), to_px(cx + s / 2, cy - s / 2),
                          (255, 255, 255), -1)
            for k in range(4):
                d = -s / 2 + k * s / 3
                cv2.line(img, to_px(cx + d, cy - s / 2), to_px(cx + d, cy + s / 2), (0, 120, 0), 2)
                cv2.line(img, to_px(cx - s / 2, cy + d), to_px(cx + s / 2, cy + d), (0, 120, 0), 2)
    cv2.putText(img, "+x ->", (10, h * px - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
    if title:
        cv2.putText(img, title, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
    cv2.imwrite(str(path), img)


def largest_rectangle(mask):
    """Largest-area axis-aligned rectangle of True cells: (i0, i1, j0, j1),
    inclusive row (y) and column (x) indices (histogram / stack method)."""
    best, rect = 0, None
    heights = np.zeros(mask.shape[1], dtype=int)
    for i in range(mask.shape[0]):
        heights = np.where(mask[i], heights + 1, 0)
        stack = []                                  # (start column, height)
        for j in range(mask.shape[1] + 1):
            h = heights[j] if j < mask.shape[1] else 0
            start = j
            while stack and stack[-1][1] >= h:
                s0, sh = stack.pop()
                if sh * (j - s0) > best:
                    best, rect = sh * (j - s0), (i - sh + 1, i, s0, j - 1)
                start = s0
            stack.append((start, h))
    return rect


CENTER_XY = (0.0, 2.75)          # midway between the bases (0, 2.2) and (0, 3.3)

# Largest board the camera sees whole at the usual view pose (pen tip
# 0.25 m above the board, camera ~0.43 m): the board is centred at x = 263 px
# and the fingers cover x > ~495 px, so ~410 px leaves a margin on every
# side; PX_PER_M px per metre on the board plane -> 0.319 m, rounded down.
CAMERA_MAX_BOARD = np.floor(410.0 / PX_PER_M * 100) / 100       # 0.31 m
SIZE_FRACTIONS = (1.0, 2 / 3, 1 / 3)


def leftmost_center(allowed, xs, ys, size, y_pref=CENTER_XY[1]):
    """Centre (x, y) on the grid with the smallest x where a size x size
    board lies entirely in `allowed`; ties go to the y nearest y_pref."""
    half = size / 2 + 1e-9
    best = None
    for i, y in enumerate(ys):
        rows = np.where(np.abs(ys - y) <= half)[0]
        if ys[rows[0]] > y - half + GRID or ys[rows[-1]] < y + half - GRID:
            continue                                 # square runs off the grid
        band = allowed[rows].all(axis=0)             # columns free over the whole height
        for j, x in enumerate(xs):
            if best is not None and x > best[0]:
                break
            cols = np.where(np.abs(xs - x) <= half)[0]
            if xs[cols[0]] > x - half + GRID or xs[cols[-1]] < x + half - GRID:
                continue
            if band[cols].all():
                key = (x, abs(y - y_pref))
                if best is None or key < (best[0], abs(best[1] - y_pref)):
                    best = (float(x), float(y))
                break
    return best


def conditions(ws, max_size=CAMERA_MAX_BOARD, fractions=SIZE_FRACTIONS):
    """Experiment 1: [(size, position name, (x, y))] for each size
    (max_size * fraction, to the cm) x 6 positions."""
    xs, ys = ws["xs"], ws["ys"]
    i0, i1, j0, j1 = largest_rectangle(ws["both"])
    x0, x1, y0, y1 = xs[j0], xs[j1], ys[i0], ys[i1]
    print(f"[workspace] largest rectangle: x {x0:+.2f}..{x1:+.2f} ({x1 - x0:.2f} m), "
          f"y {y0:.2f}..{y1:.2f} ({y1 - y0:.2f} m)")
    both = ws["both"]
    j_tip = int(np.where(both.any(axis=0))[0][0])           # leftmost shared column
    tip = (float(xs[j_tip]), float(np.mean(ys[both[:, j_tip]])))
    j_front = int(np.argmin(np.abs(xs - frames.base_pose("UR5e_A")[0][0])))
    arc_a = float(ys[np.where(both[:, j_front])[0][0]])      # lens edge in front of A
    print(f"[workspace] lens left tip ({tip[0]:+.2f}, {tip[1]:.2f}); "
          f"arc in front of A at y = {arc_a:.2f}")
    out = []
    for size in np.round(max_size * np.array(fractions), 2):
        out.append((float(size), "center", CENTER_XY))
        # A is at low y: the rectangle's A-side edge is y0; A's left is -x.
        out.append((float(size), "corner",
                    (round(float(x0 + size / 2), 3), round(float(y0 + size / 2), 3))))
        lx, ly = leftmost_center(ws["both"] & ws["free"], xs, ys, size)
        out.append((float(size), "left", (round(lx, 3), round(ly, 3))))
        out.append((float(size), "tip_center", (round(tip[0], 3), round(tip[1], 3))))
        # Left edge at tip - size/4: the left quarter of the board is out.
        out.append((float(size), "tip_quarter",
                    (round(tip[0] + size / 4, 3), round(tip[1], 3))))
        # A-side edge at arc - size/4: the quarter nearest A is out.
        out.append((float(size), "front_A_quarter",
                    (round(float(xs[j_front]), 3), round(arc_a + size / 4, 3))))
    return out


if __name__ == "__main__":
    import json

    ws = load() if (OUT_DIR / "workspace.npz").exists() else compute()
    describe(ws)
    conds = conditions(ws)
    print("[workspace] experiment 1 conditions (test_world_parameters.json):")
    for size, where, (x, y) in conds:
        params = {"board_size_m": size, "board_center_xy": [x, y],
                  "lighting_condition": "level_1.00"}
        print(f"    {size:.2f} m {where:15s} "
              f"{json.dumps(params)}")
    draw(ws, OUT_DIR / "workspace.png", [((x, y), size) for size, _, (x, y) in conds])
    print(f"[workspace] wrote {OUT_DIR / 'workspace.png'}")

"""Turn-taking game (SPEC W5 / 4.5): A and B take turns drawing X/O marks,
signalling each other over the radio, until the board has a winner or is full.

Run it by setting both robots' controllerArgs to ["turn_test"] in the world.

States:  HOME -> WAIT -> LOOK (move the wrist camera to the view pose)
         -> SEE (wait SEE_TICKS, take a frame, perceive_board -> 3x3 board,
            cross-check it with the DONE move log, choose a cell with minimax)
         -> DRAW (X or O in that cell, then back home) -> send DONE -> WAIT ...
         The last move checks the board for a winner or a full board and
         sends OVER. Receiving OVER also ends in OVER.

The board is found by the camera only (USE_CAMERA): at the view pose the
frame goes to board_detection.detect_board (Canny edges) and
board_from_detection turns it into the board's centre, size and yaw. The
cells, the mark size and the next view pose all come from that estimate
(self.board_est). If no board is found, the robot looks again (up to
LOOK_RETRIES times), then keeps its last estimate (or the nominal board).
The Supervisor's true board is only used to print and log the error.

If the camera's marks disagree with the move log, the robot prints a
perception error and plays from the move log, so the game goes on (SPEC 4.5).
Each frame is saved to output/game/move<n>_<A|B>.png and each look adds a row
to output/game/vision_log.csv (detection, estimate, true board, errors).

Motion (waypoints, IK, settling, pen calibration) is inherited from PenTest.
Cell positions come from frames.cell_center_base(), using the agreed cell
convention (row 0 nearest B, row 2 nearest A, col 0 on the world -x side).
"""

import csv
import math
from pathlib import Path

import cv2
import numpy as np

import frames
from controllers.ur5e_controller.robotics_functions.board_perception import (
    board_text,
    perceive_board,
)
from controllers.ur5e_controller.robotics_functions.board_detection import (
    board_from_detection,
    detect_board,
)
from controllers.ur5e_controller.robotics_functions.view_pose import NOMINAL_BOARD, view_tip
from controllers.ur5e_controller.game_functions.drawing import (
    mark_size_for_cell,
    mark_strokes,
)
from controllers.ur5e_controller.game_functions.game_logic import choose_move, winner
from turns import MARKS
from controllers.ur5e_controller.experiment.pen_test import PenTest, PEN_GAP, LIFT, STEP

# Nominal home for a 0.24 m board. _home_tip() keeps the pen 13 cm outside the
# current board footprint, so the idle arm stays clear as the board grows.
HOME_TIP = np.array([0.30, 0.0, 0.25])
HOME_CLEARANCE = 0.13
DASH_LEN = 0.03     # length of the dash drawn in a cell
SEE_TICKS = 31      # wait at the view pose before taking the frame (0.5 s): the arm settles
GAME_OUT_DIR = Path(__file__).resolve().parents[3] / "output" / "game"
LOOK_RETRIES = 2    # extra frames to try when no board is found
BOARD_SIZE_REL_TOL = 0.25
# run_id / lighting: the experiment run (test_world_parameters.json), so
# the rows of different runs can be told apart (experiment/summarize_results.py).
VISION_LOG_FIELDS = [
    "run_id", "lighting", "trust_camera",
    "robot", "move", "try", "found", "edge_strength",
    "est_x", "est_y", "est_size", "est_yaw_deg",
    "true_x", "true_y", "true_size", "true_yaw_deg",
    "center_err_mm", "size_err_mm", "yaw_err_deg",
    "seen", "logged", "marks_ok",
]

# Alternate scripted moves through all nine cells. This avoids declaring a
# draw merely because one arm ran out of entries in a demonstration list.
TEST_CELLS = {
    "A": [(0, 0), (0, 2), (1, 0), (1, 2), (2, 1)],
    "B": [(0, 1), (1, 1), (2, 0), (2, 2)],
}


class TurnTest(PenTest):
    # True: pick each cell with minimax. False: follow the scripted self.cells
    # (light_test / view_test need a fixed game, so they turn this off).
    USE_MINIMAX = True
    # Chance that each robot blunders (plays a move that lets the opponent
    # force a win) instead of the minimax move. A moves first, so it blunders
    # more often. In 4000 simulated games: A wins 45 %, B 49 %, draw 6 %.
    # (Random mistakes leave many draws: 10 % / 10 % random gave 68 % draws.)
    MISTAKE_RATE = {"A": 0.75, "B": 0.55}
    MISTAKE_KIND = "blunder"
    # True: look at the board with the wrist camera before every move.
    USE_CAMERA = True
    # Experiments (test_world_parameters.json "trust_camera"): play from the
    # board the camera sees, not from the move log, so a misread board
    # changes the game: the move choice, and when the game is over (the
    # camera's board plus my own move). Off for demos: a misread board is only
    # logged (PERCEPTION ERROR) and the game plays from the move log.
    TRUST_CAMERA = False

    def __init__(self, robot_name, link, expected_board_size=None, expected_board_center=None,
                 run_info=None):
        """robot_name: "UR5e_A"/"UR5e_B" (for frames). link: a turns.TurnLink.
        expected_board_size / expected_board_center (world x, y): where the
        board is set up (test_world_parameters.json); the view pose aims there
        and the camera measures the real board. run_info: {"run_id", "lighting"}
        written on every vision_log.csv row."""
        self.run_info = dict(run_info or {})
        self.play_board = None      # the board the last move was chosen from
        self.robot_name = robot_name
        self.link = link
        if expected_board_size is None:
            expected_board_size = NOMINAL_BOARD["size"]
        self.expected_board_size = float(expected_board_size)
        if not math.isfinite(self.expected_board_size) or self.expected_board_size <= 0:
            raise ValueError("expected_board_size must be a positive finite number")
        self.nominal_board = dict(NOMINAL_BOARD)
        self.nominal_board["center"] = np.array(NOMINAL_BOARD["center"], dtype=float).copy()
        self.nominal_board["size"] = self.expected_board_size
        if expected_board_center is not None:
            self.nominal_board["center"][:2] = np.array(expected_board_center, dtype=float)[:2]
        self.cells = list(TEST_CELLS[link.me])
        self.cell = None
        self.state = "HOME"
        self.see_wait = 0
        self.vision = {"agree": 0, "disagree": 0}
        self.board_est = None       # camera estimate of the board (frames.board() format)
        self.look_tries = 0
        super().__init__()          # builds the first waypoints: go home

    def _build_waypoints(self):
        """Initial plan (also rebuilt by calibrate()): just go home."""
        return [(self._home_tip(), False)]

    def _drawing_board(self):
        """The board to draw on: the camera estimate when the game uses the
        camera, else None (frames then uses the true board; the scripted
        light / view tests)."""
        return self.board_est if self.USE_CAMERA else None

    def _home_tip(self):
        board = self._drawing_board()
        if board is None:
            board = self.nominal_board if self.USE_CAMERA else frames.board()
        centre = frames.world_to_base(np.array(board["center"], dtype=float), self.robot_name)
        yaw = frames.board_yaw_base(self.robot_name, board=board)
        half_extent_x = 0.5 * float(board["size"]) * (
            abs(np.cos(yaw)) + abs(np.sin(yaw)))
        return np.array([
            centre[0] - half_extent_x - HOME_CLEARANCE,
            HOME_TIP[1],
            HOME_TIP[2],
        ])

    def _cell_center(self, r, c):
        return frames.cell_center_base(r, c, self.robot_name, board=self._drawing_board())

    def _dash_waypoints(self, r, c):
        """Approach, a DASH_LEN dash along the base y axis through the
        centre of cell (r, c), lift, then go home."""
        centre = self._cell_center(r, c)
        x = centre[0]
        z_down = centre[2] + PEN_GAP
        z_up = z_down + LIFT
        y0 = centre[1] - DASH_LEN / 2

        wps = [(np.array([x, y0, z_up]), False),
               (np.array([x, y0, z_down]), False)]
        for i in range(1, int(round(DASH_LEN / STEP)) + 1):
            wps.append((np.array([x, y0 + i * STEP, z_down]), True))
        wps.append((np.array([x, y0 + DASH_LEN, z_up]), False))
        wps.append((self._home_tip(), False))
        return wps

    def _mark_waypoints(self, r, c):
        """Build pen-up/pen-down waypoints for this arm's X or O mark."""
        centre = self._cell_center(r, c)
        z_down = centre[2] + PEN_GAP
        z_up = z_down + LIFT
        mark = MARKS[self.link.me]
        mark_size = mark_size_for_cell(frames.cell_size(self._drawing_board()))
        strokes = mark_strokes(centre[:2], mark, mark_size)

        wps = []
        for stroke in strokes:
            start_x, start_y = stroke[0]
            wps.append((np.array([start_x, start_y, z_up]), False))
            wps.append((np.array([start_x, start_y, z_down]), False))

            points = list(stroke)
            if mark == "O":
                points.append(points[0])
            for point_index in range(1, len(points)):
                px, py = points[point_index - 1]
                qx, qy = points[point_index]
                distance = float(np.hypot(qx - px, qy - py))
                segments = max(1, int(round(distance / STEP)))
                for i in range(1, segments + 1):
                    t = i / segments
                    x = px + t * (qx - px)
                    y = py + t * (qy - py)
                    wps.append((np.array([x, y, z_down]), True))
            end_x, end_y = points[-1]
            wps.append((np.array([end_x, end_y, z_up]), False))

        wps.append((self._home_tip(), False))
        return wps

    # ------------------------------------------------------------------
    def getRobotCommand(self, tt, current_q, current_image_bgr):
        for msg in self.link.poll():
            print(f"[turn_test] received {msg}")

        if self.state == "WAIT":
            if self.link.game_over:
                self.state = "OVER"
                print(f"[turn_test] game over: {self.link.result}")
            elif self.link.my_turn:
                self._start_move()

        if self.state == "SEE":
            self.ik.setTransformMatrix(current_q)
            self.see_wait -= 1
            if self.see_wait <= 0 and current_image_bgr is not None:
                board = self._read_board(current_image_bgr, current_q)
                if board is None:                    # no board found: look again
                    self.see_wait = SEE_TICKS
                else:
                    self._choose_and_draw(board)
            return [*current_q, self.box_held]       # hold still while looking

        if self.state in ("WAIT", "OVER"):
            self.ik.setTransformMatrix(current_q)
            return [*current_q, self.box_held]       # hold still
        return super().getRobotCommand(tt, current_q, current_image_bgr)

    def _view_tip(self):
        """Pen-tip target of the view pose (robotics_functions/view_pose.py):
        above the camera's last board estimate, or the nominal board before
        the first look (and in the scripted tests without the camera)."""
        if not self.USE_CAMERA:
            return view_tip(self.board_center, self.rot, self.tip_offset)
        board = self.board_est or self.nominal_board
        centre = frames.world_to_base(np.array(board["center"], dtype=float), self.robot_name)
        return view_tip(centre, self.rot, self.tip_offset)

    def _read_board(self, img, current_q):
        """Find the board (edges) and the marks (colour), save the frame,
        log the error against the true board, cross-check the marks with
        the move log. Returns the board to play from, or None to look again."""
        n = len(self.link.moves)
        GAME_OUT_DIR.mkdir(parents=True, exist_ok=True)
        suffix = f"_try{self.look_tries}" if self.look_tries else ""
        cv2.imwrite(str(GAME_OUT_DIR / f"move{n}_{self.link.me}{suffix}.png"), img)
        row = {"robot": self.link.me, "move": n, "try": self.look_tries}

        det = detect_board(img)
        if det is not None:
            T06 = self.ik.getTransformMatrix(current_q)
            estimate = board_from_detection(det, T06, self.robot_name, self.nominal_board)
            if self._board_size_is_plausible(estimate["size"]):
                self.board_est = estimate
                row["edge_strength"] = round(det["edge_strength"], 1)
                self._compare_with_truth(row)
            else:
                print(f"[vision] rejected implausible board size "
                      f"{estimate['size'] * 1000:.1f} mm; expected about "
                      f"{self.expected_board_size * 1000:.1f} mm")
                det = None
        row["found"] = det is not None
        if det is None:
            self.look_tries += 1
            if self.look_tries <= LOOK_RETRIES:
                print(f"[vision] no board found, looking again ({self.look_tries}/{LOOK_RETRIES})")
                self._log_vision(row)
                return None
            print("[vision] BOARD NOT FOUND: drawing on the "
                  f"{'last estimate' if self.board_est else 'nominal board'}")
            if self.board_est is None:
                self.board_est = dict(self.nominal_board)
            seen = perceive_board(img, self.robot_name, self.board_est["size"])
        else:
            seen = perceive_board(img, self.robot_name, detection=det)
        self.look_tries = 0

        logged = self._board_from_moves()
        row.update(seen=board_text(seen), logged=board_text(logged), marks_ok=seen == logged)
        self._log_vision(row)
        if seen == logged:
            self.vision["agree"] += 1
            print(f"[vision] camera sees {board_text(seen)}, matches the move log")
            return seen
        self.vision["disagree"] += 1
        if self.TRUST_CAMERA:
            print(f"[vision] PERCEPTION ERROR: camera sees {board_text(seen)}, "
                  f"move log says {board_text(logged)}; trusting the camera")
            return seen
        print(f"[vision] PERCEPTION ERROR: camera sees {board_text(seen)}, "
              f"move log says {board_text(logged)}; playing from the move log")
        return logged

    def _board_size_is_plausible(self, size):
        """Reject a square/cell mistaken for the configured full board."""
        return abs(float(size) / self.expected_board_size - 1.0) <= BOARD_SIZE_REL_TOL

    def _compare_with_truth(self, row):
        """Print the camera estimate and its error against the Supervisor's
        true board (only measured here, never used to draw)."""
        est = self.board_est
        row.update(est_x=round(est["center"][0], 4), est_y=round(est["center"][1], 4),
                   est_size=round(est["size"], 4), est_yaw_deg=round(math.degrees(est["yaw"]), 2))
        try:
            true = frames.board()
        except Exception:                 # no Supervisor truth (e.g. offline tests)
            true = None
        if true is None:
            print(f"[vision] board estimate: centre {np.round(est['center'][:2], 4)} m, "
                  f"size {est['size'] * 1000:.1f} mm, yaw {row['est_yaw_deg']:+.2f} deg")
            return
        d_yaw = (est["yaw"] - true["yaw"] + math.pi / 4) % (math.pi / 2) - math.pi / 4
        row.update(true_x=round(true["center"][0], 4), true_y=round(true["center"][1], 4),
                   true_size=round(true["size"], 4), true_yaw_deg=round(math.degrees(true["yaw"]), 2),
                   center_err_mm=round(1000 * float(np.hypot(*(np.array(est["center"][:2])
                                                               - np.array(true["center"][:2])))), 2),
                   size_err_mm=round(1000 * (est["size"] - true["size"]), 2),
                   yaw_err_deg=round(math.degrees(d_yaw), 2))
        print(f"[vision] board estimate: centre error {row['center_err_mm']:.1f} mm, "
              f"size {est['size'] * 1000:.1f} mm (true {true['size'] * 1000:.1f}), "
              f"yaw error {row['yaw_err_deg']:+.2f} deg, edge strength {row['edge_strength']}")

    def _log_vision(self, row):
        """Append one row to output/game/vision_log.csv. A file from an older
        version (other columns) is moved aside to vision_log_old.csv first."""
        path = GAME_OUT_DIR / "vision_log.csv"
        if path.exists():
            with path.open(newline="") as f:
                header = next(csv.reader(f), None)
            if header != VISION_LOG_FIELDS:
                path.replace(path.with_name("vision_log_old.csv"))
        new = not path.exists()
        info = getattr(self, "run_info", {})     # tests may build the object without __init__
        row = {**{k: info.get(k, "") for k in ("run_id", "lighting", "trust_camera")}, **row}
        with path.open("a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=VISION_LOG_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)

    def _board_from_moves(self):
        """Rebuild the 3x3 board from every DONE move seen so far."""
        board = [[None for _ in range(3)] for _ in range(3)]
        for who, r, c in self.link.moves:
            board[r][c] = MARKS[who]
        return board

    def _start_move(self):
        if self.USE_CAMERA:
            self.waypoints = [(self._view_tip(), False)]
            self.idx = 0
            self.goal_q = None
            self.done = False
            self.state = "LOOK"
            print("[turn_test] my turn: looking at the board")
            return
        self._choose_and_draw(self._board_from_moves())

    def _choose_and_draw(self, board):
        self.play_board = [list(row) for row in board]
        if self.TRUST_CAMERA:
            seen_result = winner(board)
            if seen_result is not None:
                self._end_game(seen_result, "the camera sees a finished board")
                return
        if self.USE_MINIMAX:
            self.cell = choose_move(board, MARKS[self.link.me],
                                    mistake_rate=self.MISTAKE_RATE[self.link.me],
                                    mistake=self.MISTAKE_KIND)
            if self.cell is None:
                print("[turn_test] board is full, nothing to play")
                return
        elif not self.cells:
            # This should only be reachable if both scripted lists are exhausted
            # before board state was detected as full.
            print("[turn_test] no scripted moves left")
            return
        else:
            self.cell = self.cells.pop(0)
        self.waypoints = self._mark_waypoints(*self.cell)
        self.idx = 0
        self.goal_q = None
        self.done = False
        self.state = "DRAW"
        print(f"[turn_test] my turn: drawing in cell {self.cell}")

    def _end_game(self, result, source):
        """Announce the result and stop. With TRUST_CAMERA the result comes
        from the camera, so the move log's own result is printed next to it."""
        self.link.send_over(result)
        self.state = "OVER"
        msg = (f"[turn_test] game over: {result} ({source}) | camera agreed with the "
               f"move log {self.vision['agree']}/{sum(self.vision.values())} times")
        if self.TRUST_CAMERA:
            msg += f" | move log says: {winner(self._board_from_moves()) or 'not over'}"
        print(msg)

    def _on_finished(self):
        if self.state == "HOME":
            self.state = "WAIT"
            print("[turn_test] at home, waiting for my turn")
        elif self.state == "LOOK":
            self.state = "SEE"
            self.see_wait = SEE_TICKS
        elif self.state == "DRAW":
            r, c = self.cell
            self.link.send_done(r, c)
            print(f"[turn_test] sent DONE {self.link.me} {r} {c}")

            if self.TRUST_CAMERA and self.play_board is not None:
                board = [list(row) for row in self.play_board]
                board[r][c] = MARKS[self.link.me]
                source = "camera board + my move"
            else:
                board = self._board_from_moves()
                source = "move log"
            result = winner(board)
            if result is not None:
                self._end_game(result, source)
            else:
                self.state = "WAIT"

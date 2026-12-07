"""Turn-taking game (SPEC W5 / 4.5): A and B take turns drawing X/O marks,
signalling each other over the radio, until the board has a winner or is full.

Run it by setting both robots' controllerArgs to ["turn_test"] in the world.

States:  HOME -> WAIT -> LOOK (move the wrist camera to the view pose)
         -> SEE (wait SEE_TICKS, take a frame, perceive_board -> 3x3 board,
            cross-check it with the DONE move log, choose a cell with minimax)
         -> DRAW (X or O in that cell, then back home) -> send DONE -> WAIT ...
         The last move checks the board for a winner or a full board and
         sends OVER. Receiving OVER also ends in OVER.

If the camera's board disagrees with the move log, the robot prints a
perception error and plays from the move log, so the game goes on (SPEC 4.5).
Each frame is saved to output/game/move<n>_<A|B>.png.

Motion (waypoints, IK, settling, pen calibration) is inherited from PenTest.
Cell positions come from frames.cell_center_base(), using the agreed cell
convention (row 0 nearest B, row 2 nearest A, col 0 on the world -x side).
"""

from pathlib import Path

import cv2
import numpy as np

import frames
from controllers.ur5e_controller.robotics_functions.board_perception import (
    board_text,
    perceive_board,
)
from controllers.ur5e_controller.robotics_functions.view_pose import view_tip
from controllers.ur5e_controller.game_functions.drawing import (
    mark_size_for_cell,
    mark_strokes,
)
from controllers.ur5e_controller.game_functions.game_logic import choose_move, winner
from turns import MARKS
from controllers.ur5e_controller.experiment.pen_test import PenTest, PEN_GAP, LIFT, STEP

# Pen-tip home in the robot's own base frame: in front of the base and high,
# 13 cm short of the board's near edge (0.43 m), so the idle arm stays clear
# of the board while the other one draws.
HOME_TIP = np.array([0.30, 0.0, 0.25])
DASH_LEN = 0.03     # length of the dash drawn in a cell
SEE_TICKS = 31      # wait at the view pose before taking the frame (0.5 s): the arm settles
GAME_OUT_DIR = Path(__file__).resolve().parents[3] / "output" / "game"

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

    def __init__(self, robot_name, link):
        """robot_name: "UR5e_A"/"UR5e_B" (for frames). link: a turns.TurnLink."""
        self.robot_name = robot_name
        self.link = link
        self.cells = list(TEST_CELLS[link.me])
        self.cell = None
        self.state = "HOME"
        self.see_wait = 0
        self.vision = {"agree": 0, "disagree": 0}
        super().__init__()          # builds the first waypoints: go home

    def _build_waypoints(self):
        """Initial plan (also rebuilt by calibrate()): just go home."""
        return [(HOME_TIP.copy(), False)]

    def _dash_waypoints(self, r, c):
        """Approach, a DASH_LEN dash along the base y axis through the
        centre of cell (r, c), lift, then go home."""
        centre = frames.cell_center_base(r, c, self.robot_name)
        x = centre[0]
        z_down = centre[2] + PEN_GAP
        z_up = z_down + LIFT
        y0 = centre[1] - DASH_LEN / 2

        wps = [(np.array([x, y0, z_up]), False),
               (np.array([x, y0, z_down]), False)]
        for i in range(1, int(round(DASH_LEN / STEP)) + 1):
            wps.append((np.array([x, y0 + i * STEP, z_down]), True))
        wps.append((np.array([x, y0 + DASH_LEN, z_up]), False))
        wps.append((HOME_TIP.copy(), False))
        return wps

    def _mark_waypoints(self, r, c):
        """Build pen-up/pen-down waypoints for this arm's X or O mark."""
        centre = frames.cell_center_base(r, c, self.robot_name)
        z_down = centre[2] + PEN_GAP
        z_up = z_down + LIFT
        mark = MARKS[self.link.me]
        mark_size = mark_size_for_cell(frames.cell_size())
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
            wps.append((np.array([qx, qy, z_up]), False))

        wps.append((HOME_TIP.copy(), False))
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
                self._choose_and_draw(self._read_board(current_image_bgr))
            return [*current_q, self.box_held]       # hold still while looking

        if self.state in ("WAIT", "OVER"):
            self.ik.setTransformMatrix(current_q)
            return [*current_q, self.box_held]       # hold still
        return super().getRobotCommand(tt, current_q, current_image_bgr)

    def _view_tip(self):
        """Pen-tip target of the view pose (robotics_functions/view_pose.py)."""
        return view_tip(self.board_center, self.rot, self.tip_offset)

    def _read_board(self, img):
        """Perceive the board, save the frame, cross-check with the move log.
        Returns the board to play from."""
        seen = perceive_board(img, self.robot_name, frames.board()["size"])
        logged = self._board_from_moves()
        n = len(self.link.moves)
        GAME_OUT_DIR.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(GAME_OUT_DIR / f"move{n}_{self.link.me}.png"), img)
        if seen == logged:
            self.vision["agree"] += 1
            print(f"[vision] camera sees {board_text(seen)}, matches the move log")
            return seen
        self.vision["disagree"] += 1
        print(f"[vision] PERCEPTION ERROR: camera sees {board_text(seen)}, "
              f"move log says {board_text(logged)}; playing from the move log")
        return logged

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

            board = [[None for _ in range(3)] for _ in range(3)]
            for who, move_r, move_c in self.link.moves:
                board[move_r][move_c] = MARKS[who]
            result = winner(board)
            if result is not None:
                self.link.send_over(result)
                self.state = "OVER"
                print(f"[turn_test] game over: {result} | camera agreed with the move log "
                      f"{self.vision['agree']}/{sum(self.vision.values())} times")
            else:
                self.state = "WAIT"

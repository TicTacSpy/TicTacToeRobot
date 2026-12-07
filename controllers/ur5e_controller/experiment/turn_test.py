"""Turn-taking test (SPEC W5): A and B take turns drawing X/O marks, signalling
each other over the radio, until the board has a winner or is full.

Run it by setting both robots' controllerArgs to ["turn_test"] in the world.

States:  HOME -> WAIT -> DRAW (X or O in a cell, then back home) -> send DONE
         -> WAIT -> ...      The last move checks the board for a winner or
         a full board and sends OVER. Receiving OVER also ends in OVER.

Motion (waypoints, IK, settling, pen calibration) is inherited from PenTest.
Cell positions come from frames.cell_center_base(), using the agreed cell
convention (row 0 nearest B, row 2 nearest A, col 0 on the world -x side).
"""

import numpy as np

import frames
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
    # Chance that each robot plays a random cell instead of the minimax move.
    # Both robots slip sometimes, so either side can win.
    MISTAKE_RATE = {"A": 0.1, "B": 0.1}

    def __init__(self, robot_name, link):
        """robot_name: "UR5e_A"/"UR5e_B" (for frames). link: a turns.TurnLink."""
        self.robot_name = robot_name
        self.link = link
        self.cells = list(TEST_CELLS[link.me])
        self.cell = None
        self.state = "HOME"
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

        if self.state in ("WAIT", "OVER"):
            self.ik.setTransformMatrix(current_q)
            return [*current_q, self.box_held]       # hold still
        return super().getRobotCommand(tt, current_q, current_image_bgr)

    def _board_from_moves(self):
        """Rebuild the 3x3 board from every DONE move seen so far."""
        board = [[None for _ in range(3)] for _ in range(3)]
        for who, r, c in self.link.moves:
            board[r][c] = MARKS[who]
        return board

    def _start_move(self):
        if self.USE_MINIMAX:
            self.cell = choose_move(self._board_from_moves(), MARKS[self.link.me],
                                    mistake_rate=self.MISTAKE_RATE[self.link.me])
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
                print(f"[turn_test] game over: {result}")
            else:
                self.state = "WAIT"

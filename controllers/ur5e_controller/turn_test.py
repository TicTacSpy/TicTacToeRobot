"""Turn-taking test (SPEC W5): A and B take turns drawing a short dash in a
cell, signalling each other over the radio, until one runs out of cells and
sends OVER.

Run it by setting both robots' controllerArgs to ["turn_test"] in the world.

States:  HOME -> WAIT -> DRAW (dash in a cell, then back home) -> send DONE
         -> WAIT -> ...      When it is my turn and I have no cells left,
         I send "OVER draw" -> OVER.  Receiving OVER also ends in OVER.

Motion (waypoints, IK, settling, pen calibration) is inherited from PenTest.
Cell positions come from frames.cell_center_base(), using the agreed cell
convention (row 0 nearest B, row 2 nearest A, col 0 on the world -x side).
"""

import numpy as np

import frames
from pen_test import PenTest, PEN_GAP, LIFT, STEP

# Pen-tip home in the robot's own base frame: in front of the base and high,
# 13 cm short of the board's near edge (0.43 m), so the idle arm stays clear
# of the board while the other one draws.
HOME_TIP = np.array([0.30, 0.0, 0.25])
DASH_LEN = 0.03     # length of the dash drawn in a cell

# Cells each arm draws in, in order. A: (2,0), (1,1), (0,2); B: (0,0), (2,2).
# B runs out first and sends "OVER draw" on its third turn.
TEST_CELLS = {"A": [(2, 0), (1, 1), (0, 2)], "B": [(0, 0), (2, 2)]}


class TurnTest(PenTest):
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

    def _start_move(self):
        if not self.cells:
            self.link.send_over("draw")
            self.state = "OVER"
            print("[turn_test] no cells left: sent OVER draw")
            return
        self.cell = self.cells.pop(0)
        self.waypoints = self._dash_waypoints(*self.cell)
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
            self.state = "WAIT"
            print(f"[turn_test] sent DONE {self.link.me} {r} {c}")

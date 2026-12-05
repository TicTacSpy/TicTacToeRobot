"""Lighting test (SPEC W6): check that the scene brightness can be changed
from code, and save wrist-camera frames of red and blue ink at several
brightness levels (test frames for P2's HSV thresholds, V1 / E2).

Run it by setting both robots' controllerArgs to ["light_test"].

    A draws a red dash in cell (2,1)  -> DONE
    B draws a blue dash in cell (0,1) -> DONE, then waits at HOME
    A moves its camera above the board centre, then for each level in
    LEVELS sets the lighting, waits WAIT_TICKS, saves one camera frame to
    output/light_test/level_<k>.png and prints the image brightness.
    A restores level 1 and sends OVER.

Turn-taking and drawing are inherited from TurnTest / PenTest.
"""

from pathlib import Path

import cv2
import numpy as np

from turn_test import TurnTest

LEVELS = (0.25, 0.5, 1.0, 1.5, 2.0)
WAIT_TICKS = 31          # time on each level before the frame is saved (31 x 16 ms ≈ 0.5 s)
VIEW_HEIGHT = 0.25       # pen-tip height above the board at the view pose (camera ~0.43 m up)
OUT_DIR = Path(__file__).resolve().parents[2] / "output" / "light_test"

CELLS = {"A": [(2, 1)], "B": [(0, 1)]}


class LightTest(TurnTest):
    def __init__(self, robot_name, link, lighting):
        """lighting: a lighting.Lighting (only used by A)."""
        super().__init__(robot_name, link)
        self.cells = list(CELLS[link.me])
        self.lighting = lighting
        self.levels = []
        self.wait = 0

    def _start_move(self):
        if self.cells or self.link.me != "A":
            return super()._start_move()
        # A's second turn: look at the board instead of drawing.
        cx, cy, bz = self.board_center
        self.waypoints = [(np.array([cx, cy, bz + VIEW_HEIGHT]), False)]
        self.idx = 0
        self.goal_q = None
        self.done = False
        self.state = "VIEW"
        print("[light_test] moving the camera above the board")

    def _on_finished(self):
        if self.state != "VIEW":
            return super()._on_finished()
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        self.levels = list(LEVELS)
        self.state = "CYCLE"
        self._next_level()

    def _next_level(self):
        self.lighting.set_level(self.levels[0])
        self.wait = WAIT_TICKS
        print(f"[light_test] level {self.levels[0]}: {self.lighting.get()}")

    def getRobotCommand(self, tt, current_q, current_image_bgr):
        if self.state != "CYCLE":
            return super().getRobotCommand(tt, current_q, current_image_bgr)

        self.ik.setTransformMatrix(current_q)
        hold = [*current_q, self.box_held]
        self.wait -= 1
        if self.wait > 0 or current_image_bgr is None:
            return hold

        level = self.levels.pop(0)
        path = OUT_DIR / f"level_{level:.2f}.png"
        cv2.imwrite(str(path), current_image_bgr)
        gray = cv2.cvtColor(current_image_bgr, cv2.COLOR_BGR2GRAY)
        print(f"[light_test] saved {path.name}: mean gray {gray.mean():.0f} / 255, "
              f"saturated {100 * np.mean(gray >= 250):.1f} %, "
              f"dark {100 * np.mean(gray <= 5):.1f} %")

        if self.levels:
            self._next_level()
        else:
            self.lighting.set_level(1.0)
            self.link.send_over("draw")
            self.state = "OVER"
            print(f"[light_test] done: lighting back to level 1, frames in {OUT_DIR}")
        return hold

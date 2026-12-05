"""Lighting test (SPEC W6): check which light changes keep the Pen ink, and
save wrist-camera frames of red and blue ink under each lighting condition
(test frames for P2's HSV thresholds, V1 / E2).

Run it by setting both robots' controllerArgs to ["light_test"].

    A draws a red dash in cell (2,1)  -> DONE
    B draws a blue dash in cell (0,1) -> DONE, then waits at HOME
    A moves its camera above the board centre, then for each entry of SHOTS
    (brightness levels, then shadows / light colour / light direction):
    resets the light, applies the change, waits WAIT_TICKS, saves one frame
    to output/light_test/<name>.png and prints the image brightness and the
    number of red / blue ink pixels.
    A resets the light and draws one more red dash in REDRAW_CELL (can the
    board still take ink after all those changes?), looks again, saves
    after_redraw.png and sends OVER.

Turn-taking and drawing are inherited from TurnTest / PenTest.
"""

from pathlib import Path

import cv2
import numpy as np

from turn_test import TurnTest

WAIT_TICKS = 31          # time on each condition before the frame is saved (31 x 16 ms ≈ 0.5 s)
VIEW_HEIGHT = 0.25       # pen-tip height above the board at the view pose (camera ~0.43 m up)
# The gripper fingers always cover the right ~quarter of the wrist-camera
# image. Moving the camera toward image-right (-x of the drawing flange
# orientation, about base -y) slides the board left in the image:
# 554 px * 0.08 m / 0.43 m ≈ 104 px, so the whole board is clear of the fingers.
VIEW_SHIFT = 0.08
OUT_DIR = Path(__file__).resolve().parents[2] / "output" / "light_test"

CELLS = {"A": [(2, 1)], "B": [(0, 1)]}
REDRAW_CELL = (1, 0)     # A's extra dash after the light changes (middle row, left column)

# (file name, set_level argument or None, set_light arguments). Each starts from reset().
SHOTS = [
    ("level_0.25", 0.25, {}),
    ("level_0.50", 0.5, {}),
    ("level_1.00", 1.0, {}),
    ("level_1.50", 1.5, {}),
    ("level_2.00", 2.0, {}),
    ("shadows", None, {"castShadows": True}),             # the arm's shadow falls on the board
    ("warm", None, {"color": [1.0, 0.6, 0.3]}),           # orange light: white board looks reddish
    ("cool", None, {"color": [0.4, 0.6, 1.0]}),           # blue light: white board looks bluish
    ("oblique", None, {"direction": [0.8, 0.0, -0.6]}),   # 37 deg above the horizon, from world -x
]


# Pixel boxes (x0, y0, x1, y1) in A's frame at this view pose. With the
# heading aligned to the board (PenTest.align_to_board) the board is upright
# in the image. Measured on level_1.00.png (Webots, 640x480): grid lines at
# x = 109, 212, 316, 417 and y = 86, 189, 293, 395 px (cells ~103 px), so
# the board spans x 108-418, y 85-396. BOARD_BOX is that minus 12 px.
# The red pen tip is always at the same pixels.
BOARD_BOX = (120, 97, 406, 384)
PEN_TIP_BOX = (425, 215, 470, 265)


def ink_pixels(bgr, on_board_only=False):
    """Rough count of red and blue pixels (simple HSV thresholds).
    Whole frame: in dim light the brown table also counts as red, which shows
    how a naive threshold fails. on_board_only: only inside BOARD_BOX, without
    the pen tip, so the counts are the ink."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    coloured = (s > 100) & (v > 50)
    if on_board_only:
        keep = np.zeros(coloured.shape, bool)
        x0, y0, x1, y1 = BOARD_BOX
        keep[y0:y1, x0:x1] = True
        x0, y0, x1, y1 = PEN_TIP_BOX
        keep[y0:y1, x0:x1] = False
        coloured &= keep
    red = coloured & ((h < 10) | (h > 170))
    blue = coloured & (h > 100) & (h < 130)
    return int(red.sum()), int(blue.sum())


class LightTest(TurnTest):
    def __init__(self, robot_name, link, lighting):
        """lighting: a lighting.Lighting (only used by A)."""
        super().__init__(robot_name, link)
        self.cells = list(CELLS[link.me])
        self.lighting = lighting
        self.shots = []
        self.then = None
        self.wait = 0

    def _view_tip(self):
        """Pen-tip target for the view pose: above the board centre, shifted
        toward image-right so the board sits left of the gripper fingers."""
        image_right = -self.rot[:, 0]          # base-frame direction of image +x
        tip = self.board_center + VIEW_SHIFT * image_right
        tip[2] = self.board_center[2] + VIEW_HEIGHT
        return tip

    def _start_move(self):
        if self.cells or self.link.me != "A":
            return super()._start_move()
        # A's second turn: look at the board instead of drawing.
        self._go("VIEW", [(self._view_tip(), False)])
        print("[light_test] moving the camera above the board")

    def _go(self, state, waypoints):
        self.waypoints = waypoints
        self.idx = 0
        self.goal_q = None
        self.done = False
        self.state = state

    def _on_finished(self):
        if self.state == "VIEW":
            OUT_DIR.mkdir(parents=True, exist_ok=True)
            self._begin_shots(SHOTS, then=self._redraw)
        elif self.state == "REDRAW":
            self._begin_shots([("after_redraw", None, {})], then=self._finish)
        else:
            super()._on_finished()

    # --- taking pictures under each condition -------------------------
    def _begin_shots(self, shots, then):
        self.shots = list(shots)
        self.then = then
        self.state = "SHOOT"
        self._apply_next()

    def _apply_next(self):
        name, level, light = self.shots[0]
        self.lighting.reset()
        if level is not None:
            self.lighting.set_level(level)
        if light:
            self.lighting.set_light(**light)
        self.wait = WAIT_TICKS
        print(f"[light_test] {name}: level {self.lighting.level()}, "
              f"intensity {self.lighting.get()['intensity']}, {light or 'no other change'}")

    def _redraw(self):
        self.lighting.reset()
        self.cell = REDRAW_CELL
        self._go("REDRAW", self._dash_waypoints(*REDRAW_CELL) + [(self._view_tip(), False)])
        print(f"[light_test] light reset; drawing one more dash in cell {REDRAW_CELL}")

    def _finish(self):
        self.lighting.reset()
        self.link.send_over("draw")
        self.state = "OVER"
        print(f"[light_test] done: light back to the world-file values, frames in {OUT_DIR}")

    def getRobotCommand(self, tt, current_q, current_image_bgr):
        if self.state != "SHOOT":
            return super().getRobotCommand(tt, current_q, current_image_bgr)

        self.ik.setTransformMatrix(current_q)
        hold = [*current_q, self.box_held]
        self.wait -= 1
        if self.wait > 0 or current_image_bgr is None:
            return hold

        name = self.shots.pop(0)[0]
        cv2.imwrite(str(OUT_DIR / f"{name}.png"), current_image_bgr)
        gray = cv2.cvtColor(current_image_bgr, cv2.COLOR_BGR2GRAY)
        red, blue = ink_pixels(current_image_bgr)
        red_b, blue_b = ink_pixels(current_image_bgr, on_board_only=True)
        print(f"[light_test] saved {name}.png: mean gray {gray.mean():.0f} / 255, "
              f"saturated {100 * np.mean(gray >= 250):.1f} % | "
              f"red/blue px on board {red_b}/{blue_b}, whole frame {red}/{blue}")

        if self.shots:
            self._apply_next()
        else:
            self.then()
        return hold

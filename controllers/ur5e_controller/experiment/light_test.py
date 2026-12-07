"""Lighting test (SPEC W6): capture one lighting condition per simulation run.

Set both robots' controllerArgs to ["light_test"].
The condition is read from test_world_parameters.json, applied once at
startup, and held for the whole run.

    A and B take turns drawing a scripted game under the selected condition.
    On A's second turn it captures one frame, returns home, and continues the
    game. The light stays fixed through the actual win.

Turn-taking and drawing are inherited from TurnTest / PenTest.
"""

from pathlib import Path

import cv2
import numpy as np

from controllers.ur5e_controller.experiment.lighting import LIGHT_CONDITIONS
from controllers.ur5e_controller.experiment.turn_test import HOME_TIP, TurnTest

WAIT_TICKS = 31          # time on each condition before the frame is saved (31 x 16 ms ≈ 0.5 s)
VIEW_HEIGHT = 0.25       # pen-tip height above the board at the view pose (camera ~0.43 m up)
# The gripper fingers always cover the right ~quarter of the wrist-camera
# image. Moving the camera toward image-right (-x of the drawing flange
# orientation, about base -y) slides the board left in the image:
# 554 px * 0.08 m / 0.43 m ≈ 104 px, so the whole board is clear of the fingers.
VIEW_SHIFT = 0.08
# Tip offset (flange frame) of the pen fixed in the toolSlot when the view
# pose and the pixel numbers below were measured. Since W8 the arms hold a
# picked-up pen with a different offset; _view_tip() compensates.
VIEW_TIP_OFFSET = np.array([0.014, 0.0006, -0.1775])
# repo/output/light_test (this file is repo/controllers/ur5e_controller/experiment/light_test.py)
OUT_DIR = Path(__file__).resolve().parents[3] / "output" / "light_test"

LIGHT_TEST_CELLS = {
    "A": [(0, 0), (0, 1), (0, 2)],
    "B": [(1, 0), (1, 1)],
}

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
    USE_MINIMAX = False     # this test plays a fixed scripted game

    def __init__(self, robot_name, link, lighting, condition="level_1.00"):
        """lighting: a lighting.Lighting (only used by A)."""
        if condition not in LIGHT_CONDITIONS:
            raise ValueError(f"unknown light condition {condition!r}; "
                             f"choose one of {sorted(LIGHT_CONDITIONS)}")
        super().__init__(robot_name, link)
        self.cells = list(LIGHT_TEST_CELLS[link.me])
        self.lighting = lighting
        self.condition = condition
        self.did_capture = False
        self.shots = []
        self.then = None
        self.wait = 0

        if self.lighting is not None:
            print(f"[light_test] using condition {condition}")

    def _view_tip(self):
        """Pen-tip target for the view pose: above the board centre, shifted
        toward image-right so the board sits left of the gripper fingers."""
        image_right = -self.rot[:, 0]          # base-frame direction of image +x
        tip = self.board_center + VIEW_SHIFT * image_right
        tip[2] = self.board_center[2] + VIEW_HEIGHT
        # VIEW_HEIGHT / VIEW_SHIFT were tuned with the old fixed pen
        # (VIEW_TIP_OFFSET). Move the target by the difference so the flange,
        # and so the camera, ends up in the same place with any pen.
        return tip + self.rot @ (self.tip_offset - VIEW_TIP_OFFSET)

    def _start_move(self):
        if self.link.me == "A" and not self.did_capture and len(self.link.moves) >= 2:
            self._go("VIEW", [(self._view_tip(), False)])
            print("[light_test] moving to capture the board; game will continue")
            return
        super()._start_move()

    def _go(self, state, waypoints):
        self.waypoints = waypoints
        self.idx = 0
        self.goal_q = None
        self.done = False
        self.state = state

    def _on_finished(self):
        if self.state == "VIEW":
            OUT_DIR.mkdir(parents=True, exist_ok=True)
            self._begin_shots([(self.condition, None, {})], then=self._return_home)
        elif self.state == "RETURN":
            self.did_capture = True
            self._start_move()
        else:
            super()._on_finished()

    # --- taking pictures under each condition -------------------------
    def _begin_shots(self, shots, then):
        self.shots = list(shots)
        self.then = then
        self.state = "SHOOT"
        self._apply_next()

    def _apply_next(self):
        name = self.shots[0][0]
        self.wait = WAIT_TICKS
        details = self.lighting.get() if self.lighting is not None else {}
        print(f"[light_test] capturing {name}: "
              f"intensity {details.get('intensity', 'unchanged')}")

    def _return_home(self):
        self._go("RETURN", [(HOME_TIP.copy(), False)])
        print("[light_test] frame saved; returning to the game")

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

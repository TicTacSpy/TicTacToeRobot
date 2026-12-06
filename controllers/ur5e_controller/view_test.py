"""View-pose test: does each arm's wrist camera see the board as SPEC §4.3
predicts? A should see the §4.4 layout (row 0 at the top, col 0 on the
left); B, looking from the other side, the same board rotated 180 deg.

Run it by setting both robots' controllerArgs to ["view_test"].

    A draws a red dash in (2,0), B a blue dash in (0,1)  (an asymmetric pattern)
    A goes to its view pose, saves output/light_test/view_A.png, goes home,
      and hands the turn over (it repeats its DONE for (2,0): nothing new drawn)
    B goes to its view pose, saves view_B.png, goes home and sends OVER.

Only one arm is away from HOME at a time. The lighting is not touched.
Expected: view_A has red bottom-left, blue top-middle;
          view_B has red top-right, blue bottom-middle.
"""

import controllers.ur5e_controller.experiment.light_test as light_test
from controllers.ur5e_controller.experiment.light_test import LightTest
from controllers.ur5e_controller.experiment.turn_test import HOME_TIP

CELLS = {"A": [(2, 0)], "B": [(0, 1)]}


class ViewTest(LightTest):
    def __init__(self, robot_name, link):
        super().__init__(robot_name, link, lighting=None)
        self.cells = list(CELLS[link.me])

    def _start_move(self):
        if self.cells:
            return super()._start_move()          # TurnTest: draw the dash
        self._go("VIEW", [(self._view_tip(), False)])
        print("[view_test] moving the camera above the board")

    def _on_finished(self):
        if self.state == "VIEW":
            light_test.OUT_DIR.mkdir(parents=True, exist_ok=True)
            self._begin_shots([(f"view_{self.link.me}", None, {})], then=self._go_home)
        elif self.state == "RETURN":
            if self.link.me == "A":
                self.link.send_done(*CELLS["A"][0])
                self.state = "WAIT"
                print("[view_test] back home, B's turn to look")
            else:
                self.link.send_over("draw")
                self.state = "OVER"
                print("[view_test] back home, done")
        else:
            super()._on_finished()

    def _apply_next(self):
        """Take the picture without touching the lighting."""
        self.wait = light_test.WAIT_TICKS
        print(f"[view_test] at the view pose, saving {self.shots[0][0]}.png")

    def _go_home(self):
        self._go("RETURN", [(HOME_TIP.copy(), False)])

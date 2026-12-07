"""Grasp test (W8): each arm picks its physical pen out of its holder,
holds it through a fast move, and draws with it.

Run it by setting both robots' controllerArgs to ["grasp_test"]. Needs the
world nodes DEF PEN_A / DEF PEN_B (protos/PhysicalPen.proto, a pen Robot
with its own Pen device and the pen_ink controller) standing in their
PenHolders. The arms take turns over the radio (turns.TurnLink): A goes
first and sends DONE when it is home again; then B goes and sends OVER.

Each arm's sequence:
    the pickup (robotics_functions/pen_pickup.py, PenPickup.pickup_steps)
    shake: SHAKES fast moves between two points (joint speed SHAKE_SPEED)
    re-measure the pen tip in the flange frame (Supervisor), then draw a
    DASH_LEN dash through its DRAW_CELL with the pen tip
    go home, gripper still closed

After each stage the Supervisor reports where the pen sits in the hand:
the pen tip in the flange frame, the angle between the pen axis and the
tool axis, and the change since it was first grasped. If the pen slips or
falls, these numbers jump.
"""

import numpy as np

import frames
from controllers.ur5e_controller.experiment.pen_test import PEN_GAP, LIFT, STEP
from controllers.ur5e_controller.robotics_functions.pen_pickup import (
    HOME, PenPickup, SLOW, SPEED,
)

SHAKE_SPEED = 1.5         # fast moves to test the grip
SHAKES = 1
SHAKE_POINTS = [np.array([0.40, 0.10, 0.30]), np.array([0.30, -0.25, 0.35])]
DRAW_CELL = {"A": (2, 1), "B": (0, 1)}
DASH_LEN = 0.04


class GraspTest(PenPickup):
    def __init__(self, robot_name, supervisor, link):
        """link: a turns.TurnLink (A starts, B waits for A's DONE)."""
        self.link = link
        self.cell = DRAW_CELL[link.me]
        super().__init__(robot_name, supervisor, tag="grasp_test")

    def _plan(self):
        steps = [("report", "in the holder, before the grasp")] + self.pickup_steps()
        for i in range(SHAKES):
            for p in SHAKE_POINTS:
                steps.append(("move", p, SHAKE_SPEED))
            steps.append(("report", f"after fast shake {i + 1}"))

        c = frames.cell_center_base(*self.cell, self.robot_name)
        z_down = c[2] + PEN_GAP
        y0 = c[1] - DASH_LEN / 2
        steps += [("move", HOME, SPEED),
                  ("measure",),
                  ("move", np.array([c[0], y0, z_down + LIFT]), SPEED),
                  ("move", np.array([c[0], y0, z_down]), SLOW)]
        for i in range(1, int(round(DASH_LEN / STEP)) + 1):
            steps.append(("move", np.array([c[0], y0 + i * STEP, z_down]), SLOW))
        steps += [("move", np.array([c[0], y0 + DASH_LEN, z_down + LIFT]), SLOW),
                  ("report", f"after drawing a dash in cell {self.cell}"),
                  ("move", HOME, SPEED),
                  ("report", "home, done")]
        return steps

    def getRobotCommand(self, tt, current_q, current_image_bgr):
        for msg in self.link.poll():
            print(f"[grasp_test] received {msg}")
        if self.steps is None and not self.link.my_turn:
            self.ik.setTransformMatrix(current_q)
            return [*current_q, self.closed]        # B waits until A is done
        return super().getRobotCommand(tt, current_q, current_image_bgr)

    def _on_steps_done(self):
        self.finished = True
        if self.link.me == "A":
            self.link.send_done(*self.cell)
            print("[grasp_test] done, B's turn")
        else:
            self.link.send_over("draw")
            print("[grasp_test] done")

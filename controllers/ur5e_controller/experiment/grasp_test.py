"""Grasp test (W8): each arm picks its physical pen out of its holder,
holds it through a fast move, and draws with it.

Run it by setting both robots' controllerArgs to ["grasp_test"]. Needs the
world nodes DEF PEN_A / DEF PEN_B (protos/PhysicalPen.proto, a pen Robot
with its own Pen device and the pen_ink controller) standing in their
PenHolders. The arms take turns over the radio (turns.TurnLink): A goes
first and sends DONE when it is home again; then B goes and sends OVER.
The pen fixed in each gripper's toolSlot is hidden.

Each arm's sequence (positions are targets for the grasp point between the
finger pads, GRASP_OFFSET in the flange frame, until the pen is re-measured):
    open the gripper, go above the pen, lower around it, close, wait
    lift out of the holder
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
from controllers.ur5e_controller.experiment.pen_test import PenTest, PEN_GAP, LIFT, STEP

GRASP_OFFSET = np.array([0.0, 0.0, -0.14])  # finger grasp point, flange frame (toolSlot (0, 0.14, 0))
GRASP_ABOVE_TIP = 0.065   # grasp the pen this far above its tip (fingers stay above the holder walls)
APPROACH = 0.12           # height above the grasp point when moving in and out
CLOSE_TICKS = 62          # wait after closing the gripper (1 s)
SPEED = 0.5               # normal joint speed limit (rad/s)
SLOW = 0.25               # around the holder
SHAKE_SPEED = 1.5         # fast moves to test the grip
SHAKES = 1
SHAKE_POINTS = [np.array([0.40, 0.10, 0.30]), np.array([0.30, -0.25, 0.35])]
HOME = np.array([0.30, 0.0, 0.30])
DRAW_CELL = {"A": (2, 1), "B": (0, 1)}
DASH_LEN = 0.04


def hide_fixed_pen(supervisor, device_name="pen"):
    """Make the pen fixed in the toolSlot invisible (transparency 1 on every
    PBRAppearance under its Pen node), so it does not cover the grasped pen
    in the view or the wrist camera. Appearance fields are base-node fields:
    changing them regenerates nothing and keeps the ink. Returns the number
    of shapes hidden."""
    device = supervisor.getDevice(device_name)
    node = supervisor.getFromDevice(device._tag) if device else None
    if node is None:
        return 0
    count = 0
    todo = [node]
    while todo:
        n = todo.pop()
        children = n.getField("children")
        if children is not None:
            todo += [children.getMFNode(i) for i in range(children.getCount())]
        appearance = n.getField("appearance")
        if appearance is not None and appearance.getSFNode() is not None:
            transparency = appearance.getSFNode().getField("transparency")
            if transparency is not None:
                transparency.setSFFloat(1.0)
                count += 1
    return count


class GraspTest(PenTest):
    def __init__(self, robot_name, supervisor, link):
        """link: a turns.TurnLink (A starts, B waits for A's DONE)."""
        self.robot_name = robot_name
        self.link = link
        self.cell = DRAW_CELL[link.me]
        self.pen = supervisor.getFromDef(f"PEN_{link.me}")
        if self.pen is None:
            raise LookupError(f"no node with DEF PEN_{link.me} in the world")
        hidden = hide_fixed_pen(supervisor)
        print(f"[grasp_test] fixed pen in the gripper hidden ({hidden} shapes)")
        self.steps = None
        self.step_i = 0
        self.wait = 0
        self.closed = False
        self.ref = None             # pen pose in the hand right after the grasp
        super().__init__()
        self.tip_offset = GRASP_OFFSET.copy()

    def calibrate(self, tip_offset, board_center):
        """Keep the grasp-point offset; the fixed toolSlot pen is not used."""
        self.board_center = np.array(board_center, dtype=float)

    def _build_waypoints(self):
        return []

    # --- plan ---------------------------------------------------------
    def _plan(self):
        tip = frames.world_to_base(self.pen.getPosition(), self.robot_name)
        grasp = tip + np.array([0.0, 0.0, GRASP_ABOVE_TIP])
        above = grasp + np.array([0.0, 0.0, APPROACH])
        print(f"[grasp_test] pen tip in the holder (base frame) = {np.round(tip, 4)}")

        steps = [("report", "in the holder, before the grasp"),
                 ("grip", False, 10),
                 ("move", HOME, SPEED),
                 ("move", above, SPEED),
                 ("move", grasp, SLOW),
                 ("grip", True, CLOSE_TICKS),
                 ("report", "grasped, still in the holder"),
                 ("move", above, SLOW),
                 ("report", "lifted out of the holder")]
        for i in range(SHAKES):
            for p in SHAKE_POINTS:
                steps.append(("move", p, SHAKE_SPEED))
            steps.append(("report", f"after fast shake {i + 1}"))

        c = frames.cell_center_base(*self.cell, self.robot_name)
        z_down = c[2] + PEN_GAP
        y0 = c[1] - DASH_LEN / 2
        steps += [("move", HOME, SPEED),
                  ("remeasure",),
                  ("move", np.array([c[0], y0, z_down + LIFT]), SPEED),
                  ("move", np.array([c[0], y0, z_down]), SLOW)]
        for i in range(1, int(round(DASH_LEN / STEP)) + 1):
            steps.append(("move", np.array([c[0], y0 + i * STEP, z_down]), SLOW))
        steps += [("move", np.array([c[0], y0 + DASH_LEN, z_down + LIFT]), SLOW),
                  ("report", f"after drawing a dash in cell {self.cell}"),
                  ("move", HOME, SPEED),
                  ("report", "home, done")]
        return steps

    # --- running ------------------------------------------------------
    def getRobotCommand(self, tt, current_q, current_image_bgr):
        for msg in self.link.poll():
            print(f"[grasp_test] received {msg}")
        self.ik.setTransformMatrix(current_q)
        hold = [*current_q, self.closed]
        if self.steps is None:
            if not self.link.my_turn:
                return hold                 # B waits until A is done
            self.steps = self._plan()
        if self.step_i >= len(self.steps):
            return hold

        step = self.steps[self.step_i]
        kind = step[0]
        if kind == "move":
            return self._move(tt, current_q, step[1], step[2])
        if kind == "grip":
            if self.wait == 0:
                self.closed = step[1]
                self.wait = step[2]
                print(f"[grasp_test] gripper {'closing' if self.closed else 'opening'}")
            self.wait -= 1
            if self.wait == 0:
                self.step_i += 1
            return [*current_q, self.closed]
        if kind == "report":
            self._report(step[1], current_q)
        elif kind == "remeasure":
            off, _ = self._pen_in_hand(current_q)
            self.tip_offset = off
            print(f"[grasp_test] pen tip re-measured: drawing with tip offset "
                  f"{np.round(off * 1000, 1)} mm (flange frame)")
        self.step_i += 1
        if self.step_i == len(self.steps):
            if self.link.me == "A":
                self.link.send_done(*self.cell)
                print("[grasp_test] done, B's turn")
            else:
                self.link.send_over("draw")
                print("[grasp_test] done")
        return hold

    def _move(self, tt, current_q, target, speed):
        if self.goal_q is None:
            self.joint_limit = speed
            self.segment_start_tt = tt
            self.start_q = np.array(current_q, dtype=float)
            flange = target - self.rot @ self.tip_offset
            self.goal_q = np.array(
                self.ik.getInverseKinematics([*flange, *self.rotvec], current_q), dtype=float)
            err_mm = 1000 * np.linalg.norm(self.ik.getTransformMatrix(self.goal_q)[:3, 3] - flange)
            if err_mm > 1.0:
                print(f"[grasp_test] WARNING: IK off by {err_mm:.1f} mm at step {self.step_i}")
        cmd = self.traj_gen.generateTrajectory(
            positions=[np.append(self.start_q, self.closed), np.append(self.goal_q, self.closed)],
            tt=tt)
        if np.allclose(cmd[:6], self.goal_q) and self._settled(tt):
            self.settle_start = None
            self.goal_q = None
            self.step_i += 1
        return list(cmd)

    # --- where is the pen in the hand? -------------------------------
    def _pen_in_hand(self, current_q):
        """Pen tip in the flange frame (m) and the angle (deg) between the
        pen's writing axis and the tool axis, from the Supervisor."""
        q = self.measured_q if self.measured_q is not None else current_q
        T = self.ik.getTransformMatrix(q)
        tip = frames.world_to_base(self.pen.getPosition(), self.robot_name)
        base_rot = frames.base_pose(self.robot_name)[1]
        pen_rot = base_rot.T @ np.array(self.pen.getOrientation()).reshape(3, 3)
        offset = T[:3, :3].T @ (tip - T[:3, 3])
        cos = np.clip(np.dot(-pen_rot[:, 2], -T[:3, 2]), -1.0, 1.0)
        return offset, float(np.degrees(np.arccos(cos)))

    def _report(self, tag, current_q):
        offset, tilt = self._pen_in_hand(current_q)
        height = self.pen.getPosition()[2] - 0.70
        msg = (f"[grasp_test] {tag}: pen tip in flange frame {np.round(offset * 1000, 1)} mm, "
               f"pen vs tool axis {tilt:.1f} deg, tip {height * 1000:.0f} mm above the table")
        if tag.startswith("grasped"):
            self.ref = (offset, tilt)
        elif self.ref is not None:
            moved = 1000 * np.linalg.norm(offset - self.ref[0])
            msg += f" | since the grasp: moved {moved:.1f} mm, turned {tilt - self.ref[1]:+.1f} deg"
        print(msg)

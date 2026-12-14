"""Pen pickup (W8): each arm takes its PhysicalPen out of its PenHolder at
startup, then measures where the pen tip sits in the hand.

The pens are not fixed in the grippers any more. A pen is its own small
Robot (protos/PhysicalPen.proto, DEF PEN_A / PEN_B) with its own Pen device
and the ink always on; a Pen only leaves ink within 1 cm of the board, so
the arm "puts the pen down" just by lowering it (PEN_GAP) and lifts it away
(LIFT). Checked in Webots: the grasped pen moves ~1.5 mm and turns < 0.5 deg
in the hand, also through fast moves (DEVLOG Steps 20-21).

    PenPickup    the pickup motion as a list of steps, plus the Supervisor
                 report of where the pen sits in the hand. GraspTest builds
                 on it.
    PickupFirst  wraps any drawing behaviour (PenTest, TurnTest, LightTest,
                 ViewTest): runs the pickup, then calibrates the behaviour
                 with the measured tip offset and hands over to it. When the
                 game is over (behaviour.state == "OVER"), the winner raises
                 its arm, then both arms put their pens back. The behaviour
                 itself is not changed.

Pickup steps (positions are targets for the grasp point between the finger
pads, GRASP_OFFSET in the flange frame):
    open the gripper, go to HOME, above the pen, lower around it (slowly),
    close and wait, lift out of the holder, go to HOME,
    measure the pen tip in the flange frame (Supervisor) -> tip_offset

Put-back steps (pen-tip targets, with the tip_offset measured again at
HOME, because the pen may slide a little in the hand while it points up):
    go to HOME, measure and align the pen vertically, above the holder centre,
    lower slowly to the same height used at pickup plus PUT_GAP, open the
    gripper and wait (the pen drops onto the holder floor), lift, go to HOME.
Winner (before the put-back): from HOME, raise the arm straight up with the
gripper and pen pointing at the sky (UPRIGHT joint angles, keeping the base
and last wrist joint), hold RAISE_TICKS, back to the same HOME joint angles.
Both moves are in joint space: the upright pose is a singular pose for IK.
"""

import numpy as np
from scipy.spatial.transform import Rotation as R

import frames
from turns import MARKS
from controllers.ur5e_controller.experiment.pen_test import PenTest

GRASP_OFFSET = np.array([0.0, 0.0, -0.14])  # finger grasp point, flange frame (toolSlot (0, 0.14, 0))
GRASP_ABOVE_TIP = 0.065   # grasp the pen this far above its tip (fingers stay above the holder walls)
APPROACH = 0.12           # height above the grasp point when moving in and out
CLOSE_TICKS = 62          # wait after closing the gripper (1 s)
SPEED = 1.0               # normal joint speed limit (rad/s), as PenTest's JOINT_SPEED
SLOW = 0.5                # around the holder
HOME = np.array([0.30, 0.0, 0.30])   # grasp-point home, base frame
PUT_GAP = 0.001           # 1 mm clearance above the pickup height to limit impact
OPEN_TICKS = 62           # wait after opening the gripper (1 s): the pen settles
# Winner's raised arm: shoulder lift, elbow, wrist 1, wrist 2 (rad). The arm
# points straight up and the flange z axis straight down, so the tool axis
# (-z), the gripper and the pen point up; pen tip ~1.28 m above the table.
UPRIGHT = (-np.pi / 2, 0.0, -np.pi, -np.pi / 2)
RAISE_TICKS = 94          # hold the raised arm (1.5 s)


class PenPickup(PenTest):
    def __init__(self, robot_name, supervisor, tag="pen_pickup"):
        self.robot_name = robot_name
        self.tag = tag
        me = robot_name[-1]                  # "UR5e_A" -> "A"
        self.pen = supervisor.getFromDef(f"PEN_{me}")
        if self.pen is None:
            raise LookupError(f"no node with DEF PEN_{me} in the world")
        self.holder = supervisor.getFromDef(f"PEN_HOLDER_{me}")
        if self.holder is None:
            raise LookupError(f"no node with DEF PEN_HOLDER_{me} in the world")
        self.steps = None
        self.step_i = 0
        self.wait = 0
        self.closed = False
        self.finished = False
        self.phase = "pickup"
        self.q_before_raise = None  # joint angles the winner raises its arm from
        self.holder_tip = None      # pen tip in the holder (base frame), set by pickup_steps()
        self.ref = None             # pen pose in the hand right after the grasp
        super().__init__()
        self.tip_offset = GRASP_OFFSET.copy()

    def calibrate(self, tip_offset, board_center):
        """Keep the grasp-point offset until the pen is measured in the hand."""
        self.board_center = np.array(board_center, dtype=float)

    def _build_waypoints(self):
        return []

    # --- plan ---------------------------------------------------------
    def pickup_steps(self):
        tip = frames.world_to_base(self.pen.getPosition(), self.robot_name)
        self.holder_tip = tip
        grasp = tip + np.array([0.0, 0.0, GRASP_ABOVE_TIP])
        above = grasp + np.array([0.0, 0.0, APPROACH])
        print(f"[{self.tag}] pen tip in the holder (base frame) = {np.round(tip, 4)}")
        return [("grip", False, 10),
                ("move", HOME, SPEED),
                ("move", above, SPEED),
                ("move", grasp, SLOW),
                ("grip", True, CLOSE_TICKS),
                ("report", "grasped, still in the holder"),
                ("move", above, SLOW),
                ("report", "lifted out of the holder"),
                ("move", HOME, SPEED),
                ("measure",)]

    def put_back_steps(self):
        """Return the pen over the holder centre at its pickup height + gap."""
        release = frames.world_to_base(
            self.holder.getPosition(), self.robot_name)
        release[2] = self.holder_tip[2] + PUT_GAP
        above = release + np.array([0.0, 0.0, APPROACH])
        return [("move", HOME, SPEED),
                ("measure", "align_pen"),
                ("move", above, SPEED),
                ("move", release, SLOW),
                ("grip", False, OPEN_TICKS),
                ("report_holder", "pen back in the holder"),
                ("move", above, SLOW),
                ("move", HOME, SPEED)]

    def raise_steps(self):
        """The winner raises its arm straight up, gripper pointing at the sky,
        holds it, and comes back to the same joint angles."""
        return [("move", HOME, SPEED),
                ("raise_up", SPEED),
                ("hold", RAISE_TICKS),
                ("raise_down", SPEED)]

    def start(self, steps, phase):
        """Run another list of steps (after the pickup finished)."""
        self.steps = list(steps)
        self.step_i = 0
        self.wait = 0
        self.goal_q = None
        self.settle_start = None
        self.finished = False
        self.phase = phase

    def _plan(self):
        return self.pickup_steps()

    def _on_steps_done(self):
        self.finished = True
        print(f"[{self.tag}] {self.phase} done")

    # --- running ------------------------------------------------------
    def getRobotCommand(self, tt, current_q, current_image_bgr):
        self.ik.setTransformMatrix(current_q)
        if self.steps is None:
            self.steps = self._plan()
        hold = [*current_q, self.closed]
        if self.step_i >= len(self.steps):
            return hold

        step = self.steps[self.step_i]
        kind = step[0]
        if kind == "move":
            return self._move(tt, current_q, step[1], step[2])
        if kind == "raise_up":
            if self.goal_q is None:
                self.q_before_raise = np.array(current_q, dtype=float)
                print(f"[{self.tag}] raising the arm")
            q = self.q_before_raise
            return self._move_joints(tt, current_q, [q[0], *UPRIGHT, q[5]], step[1])
        if kind == "raise_down":
            return self._move_joints(tt, current_q, self.q_before_raise, step[1])
        if kind in ("grip", "hold"):
            if self.wait == 0:
                if kind == "grip":
                    self.closed = step[1]
                    print(f"[{self.tag}] gripper {'closing' if self.closed else 'opening'}")
                self.wait = step[-1]
            self.wait -= 1
            if self.wait == 0:
                self.step_i += 1
            return [*current_q, self.closed]
        if kind == "report":
            self._report(step[1], current_q)
        elif kind == "report_holder":
            now = frames.world_to_base(self.pen.getPosition(), self.robot_name)
            moved = 1000 * (now - self.holder_tip)
            print(f"[{self.tag}] {step[1]}: tip moved {np.round(moved, 1)} mm "
                  f"from where it was picked up")
        elif kind == "measure":
            self.tip_offset, tilt = self._pen_in_hand(current_q)
            print(f"[{self.tag}] pen tip measured in the hand: tip offset "
                  f"{np.round(self.tip_offset * 1000, 1)} mm (flange frame), "
                  f"pen vs tool axis {tilt:.1f} deg")
            if len(step) > 1 and step[1] == "align_pen":
                self._align_pen_for_putback(current_q)
        self.step_i += 1
        if self.step_i == len(self.steps):
            self._on_steps_done()
        return hold

    def _move(self, tt, current_q, target, speed):
        """Move the pen tip (or grasp point) to `target`, base frame."""
        if self.goal_q is None:
            flange = target - self.rot @ self.tip_offset
            goal = np.array(
                self.ik.getInverseKinematics([*flange, *self.rotvec], current_q), dtype=float)
            err_mm = 1000 * np.linalg.norm(self.ik.getTransformMatrix(goal)[:3, 3] - flange)
            if err_mm > 1.0:
                print(f"[{self.tag}] WARNING: IK off by {err_mm:.1f} mm at step {self.step_i}")
            return self._move_joints(tt, current_q, goal, speed)
        return self._move_joints(tt, current_q, self.goal_q, speed)

    def _move_joints(self, tt, current_q, goal_q, speed):
        """Move to the joint angles `goal_q`; next step when there and settled."""
        if self.goal_q is None:
            self.joint_limit = speed
            self.segment_start_tt = tt
            self.start_q = np.array(current_q, dtype=float)
            self.goal_q = np.array(goal_q, dtype=float)
        cmd = self.traj_gen.generateTrajectory(
            positions=[np.append(self.start_q, self.closed), np.append(self.goal_q, self.closed)],
            tt=tt)
        if np.allclose(cmd[:6], self.goal_q) and self._settled(tt):
            self.settle_start = None
            self.goal_q = None
            self.step_i += 1
            if self.step_i == len(self.steps):
                self._on_steps_done()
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

    def _align_pen_for_putback(self, current_q):
        """Adjust the flange target so the measured pen axis is vertical."""
        q = self.measured_q if self.measured_q is not None else current_q
        T = self.ik.getTransformMatrix(q)
        base_rot = frames.base_pose(self.robot_name)[1]
        pen_rot = base_rot.T @ np.array(self.pen.getOrientation()).reshape(3, 3)
        pen_rot_flange = T[:3, :3].T @ pen_rot
        self.rot = self.rot @ pen_rot_flange.T
        self.rotvec = R.from_matrix(self.rot).as_rotvec()

    def _report(self, tag, current_q):
        offset, tilt = self._pen_in_hand(current_q)
        height = self.pen.getPosition()[2] - 0.70
        msg = (f"[{self.tag}] {tag}: pen tip in flange frame {np.round(offset * 1000, 1)} mm, "
               f"pen vs tool axis {tilt:.1f} deg, tip {height * 1000:.0f} mm above the table")
        if tag.startswith("grasped"):
            self.ref = (offset, tilt)
        elif self.ref is not None:
            moved = 1000 * np.linalg.norm(offset - self.ref[0])
            msg += f" | since the grasp: moved {moved:.1f} mm, turned {tilt - self.ref[1]:+.1f} deg"
        print(msg)


class PickupFirst:
    """Run a PenPickup, then calibrate `behaviour` with the measured tip
    offset and hand every later step over to it. Looks like the behaviour to
    ur5e_controller (pen_down, tip_from_flange, ... are passed through)."""

    def __init__(self, pickup, behaviour):
        self.pickup = pickup
        self.behaviour = behaviour
        self.board_center = None
        self.measured_q = None
        self.handed_over = False
        self.ending = False

    def calibrate(self, tip_offset, board_center):
        """Only the board centre is used; the tip offset comes from the pickup."""
        self.board_center = np.array(board_center, dtype=float)
        self.pickup.calibrate(tip_offset, board_center)

    def align_to_board(self, board_yaw):
        self.behaviour.align_to_board(board_yaw)
        return self.pickup.align_to_board(board_yaw)

    def getRobotCommand(self, tt, current_q, current_image_bgr):
        self.pickup.measured_q = self.behaviour.measured_q = self.measured_q
        if not self.pickup.finished:
            return self.pickup.getRobotCommand(tt, current_q, current_image_bgr)
        if not self.handed_over:
            board_center = self.board_center
            if board_center is None:
                board_center = self.behaviour.board_center
            self.behaviour.calibrate(self.pickup.tip_offset, board_center)
            self.handed_over = True
            print(f"[pen] calibrated tip offset (flange frame) = "
                  f"{np.round(self.pickup.tip_offset, 4)}, measured in the hand")
        if not self.ending and self._game_over():
            self._start_ending()
        if self.ending:
            return self.pickup.getRobotCommand(tt, current_q, current_image_bgr)
        return self.behaviour.getRobotCommand(tt, current_q, current_image_bgr)

    def _game_over(self):
        return (getattr(self.behaviour, "state", None) == "OVER"
                and getattr(self.behaviour, "link", None) is not None)

    def _start_ending(self):
        link = self.behaviour.link
        won = MARKS[link.me] == link.result
        steps = (self.pickup.raise_steps() if won else []) + self.pickup.put_back_steps()
        self.pickup.start(steps, "raise arm and put the pen back" if won else "put the pen back")
        self.ending = True
        print(f"[pen] game over ({link.result}): "
              + ("I won, raising my arm, then " if won else "")
              + "putting the pen back in the holder")

    def __getattr__(self, name):
        # Only called for attributes not found on the wrapper itself.
        return getattr(self.__dict__["behaviour"], name)

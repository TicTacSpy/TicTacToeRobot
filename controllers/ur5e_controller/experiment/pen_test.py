"""Pen test (W2/W3): the robot draws one straight 10 cm line on the board.

Run it by setting the robot's controllerArgs to ["pen_test"] in the world.
Works for both arms: everything is in the robot's own base frame, and each
arm draws in the board row nearest to itself (ROW_OFFSET), along its base y
axis, so A and B can run at the same time without meeting over the board.

Sequence (all positions are pen-TIP targets in the robot's base frame):
    above line start -> lower to pen height
    -> trace the line in 1 cm steps (pen down) -> lift (pen up) -> hold

The pen tip is a fixed offset from the flange (t06 origin), expressed in the
flange frame: tip = p06 + R06 @ tip_offset. The pen is tilted in the gripper,
so the offset is not a plain "PEN_LENGTH straight down"; ur5e_controller
measures it with the Supervisor at startup and passes it to calibrate().
"""

import numpy as np
from scipy.spatial.transform import Rotation as R

from controllers.ur5e_controller.robotics_functions.inverse_kinematics import InverseKinematics
from controllers.ur5e_controller.robotics_functions.trajectory_generation import TrajectoryGeneration

# HW4 overhead pose. Only its flange heading is used now (for the drawing
# orientation); the arm no longer moves there, because A and B would both
# end up over the board centre and collide.
BIRD_EYE_Q = [-0.1, -1.6, 1.6, -1.7, -1.6, 0.0]

# Fallback tip offset in the flange frame if no Supervisor measurement:
# 0.18 m along the tool axis, which is -z of t06.
DEFAULT_TIP_OFFSET = np.array([0.0, 0.0, -0.18])
DEFAULT_BOARD_CENTER = np.array([0.55, 0.10, 0.001])  # A's base frame (Supervisor, DEVLOG Step 5)

# Joint speed limit for drawing and travel (rad/s). 0.5 until 2026-12-07; 1.0
# brings a whole game to ~78 s of sim time. The held pen stayed put in the
# grasp test at 1.5 rad/s.
JOINT_SPEED = 1.0
PEN_GAP = 0.0       # target the board surface; Pen maxDistance is 0.01 m
LIFT = 0.04         # pen-up height above the drawing height
LINE_LEN = 0.10     # length of the test line
ROW_OFFSET = -0.08  # draw one cell (0.08 m) closer to the robot than the board centre
STEP = 0.01        # spacing of trace waypoints, keeps the joint-space path close to a straight line

# The real joints lag the commanded trajectory (Webots position control), by
# up to ~7 mm at the tip. Before the pen goes down or up, wait for the measured
# joints to reach the goal. The timeout only triggers a warning; it must not
# let the pen continue before the arm has settled.
SETTLE_TOL = 1e-3       # rad (~0.5 mm at the tip)
SETTLE_WARNING_AFTER = 125  # ticks (2 s)


class PenTest:
    def __init__(self):
        # InverseKinematics / TrajectoryGeneration read and write these attributes on us.
        self.ik = InverseKinematics(self)
        self.traj_gen = TrajectoryGeneration(self)
        self.joint_limit = JOINT_SPEED
        self.box_held = True        # gripper flag: keep the fingers closed around the pen
        self.segment_start_tt = 0
        self.start_q = None
        self.goal_q = None

        self.pen_down = False       # read by ur5e_controller to call pen.write()
        self.done = False
        self.measured_q = None      # real joint angles, set by ur5e_controller every step
        self.settle_start = None    # tick when we started waiting for the arm to settle
        self.settle_warning_sent = False

        bird = self.ik.getTransformMatrix(BIRD_EYE_Q)
        self.rot = self._vertical(bird[:3, :3])        # flange orientation while drawing
        self.rotvec = R.from_matrix(self.rot).as_rotvec()
        self.calibrate(DEFAULT_TIP_OFFSET, DEFAULT_BOARD_CENTER)
        self.idx = 0                # index of the waypoint being moved to

    # ------------------------------------------------------------------
    def calibrate(self, tip_offset, board_center):
        """Set the pen tip offset (flange frame) and board centre (base frame),
        then rebuild the waypoints."""
        self.tip_offset = np.array(tip_offset, dtype=float)
        self.board_center = np.array(board_center, dtype=float)
        self.waypoints = self._build_waypoints()

    def align_to_board(self, board_yaw):
        """Turn the drawing heading (flange x axis, kept horizontal) to the
        board edge direction (board_yaw + k * 90 deg, base frame) closest to
        the current one, so the wrist camera sees the board edges parallel to
        the image edges. Returns the change in degrees."""
        heading = np.arctan2(self.rot[1, 0], self.rot[0, 0])
        k = np.round((heading - board_yaw) / (np.pi / 2))
        new = board_yaw + k * np.pi / 2
        x = np.array([np.cos(new), np.sin(new), 0.0])
        self.rot = self._vertical(np.column_stack((x, np.cross([0.0, 0.0, 1.0], x), [0.0, 0.0, 1.0])))
        self.rotvec = R.from_matrix(self.rot).as_rotvec()
        self.waypoints = self._build_waypoints()
        delta = np.arctan2(np.sin(new - heading), np.cos(new - heading))
        return float(np.degrees(delta))

    @staticmethod
    def _vertical(rot):
        """Keep the heading of `rot` but make its z axis point straight up,
        so the tool axis (-z) points straight down."""
        z = np.array([0.0, 0.0, 1.0])
        x = rot[:, 0] - rot[:, 0].dot(z) * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return np.column_stack((x, y, z))

    def _build_waypoints(self):
        """List of (tip_position, pen_down_during_this_segment): a line along
        the base y axis through the board row nearest to this robot."""
        cx, cy, board_z = self.board_center
        z_down = board_z + PEN_GAP
        z_up = z_down + LIFT
        x = cx + ROW_OFFSET
        y0, y1 = cy - LINE_LEN / 2, cy + LINE_LEN / 2

        wps = [
            (np.array([x, y0, z_up]), False),       # above the start of the line
            (np.array([x, y0, z_down]), False),     # lower to drawing height
        ]
        n = int(round(LINE_LEN / STEP))
        for i in range(1, n + 1):                   # trace, pen down
            wps.append((np.array([x, y0 + i * STEP, z_down]), True))
        wps.append((np.array([x, y1, z_up]), False))  # lift
        return wps

    def tip_from_flange(self, current_q):
        """Pen tip position in the base frame predicted by FK."""
        T = self.ik.getTransformMatrix(current_q)
        return T[:3, 3] + T[:3, :3] @ self.tip_offset

    # ------------------------------------------------------------------
    def _start_segment(self, tt, current_q):
        self.segment_start_tt = tt
        self.start_q = np.array(current_q, dtype=float)
        if self.idx == 0:
            print("[pen_test] moving above the line start")

        tip, pen = self.waypoints[self.idx]
        self.pen_down = pen
        flange = tip - self.rot @ self.tip_offset
        self.goal_q = np.array(
            self.ik.getInverseKinematics([*flange, *self.rotvec], current_q), dtype=float)

        reached = self.ik.getTransformMatrix(self.goal_q)[:3, 3]
        err_mm = 1000 * np.linalg.norm(reached - flange)
        if err_mm > 1.0:
            print(f"[pen_test] WARNING: IK off by {err_mm:.1f} mm at waypoint {self.idx}")

    def getRobotCommand(self, tt, current_q, current_image_bgr):
        self.ik.setTransformMatrix(current_q)
        if self.done:
            return [*current_q, self.box_held]

        if self.goal_q is None:
            self._start_segment(tt, current_q)

        cmd = self.traj_gen.generateTrajectory(
            positions=[np.append(self.start_q, self.box_held),
                       np.append(self.goal_q, self.box_held)],
            tt=tt)

        if np.allclose(cmd[:6], self.goal_q):     # commanded trajectory finished
            if self._needs_settle() and not self._settled(tt):
                return list(cmd)                  # hold the goal until the arm catches up
            self.settle_start = None
            self.settle_warning_sent = False
            self.idx += 1
            self.goal_q = None
            if self.idx >= len(self.waypoints):
                self.done = True
                self.pen_down = False
                self._on_finished()
        return list(cmd)

    def _on_finished(self):
        """Called once when the last waypoint is reached. Subclasses override it."""
        print("[pen_test] done: line drawn, pen up")

    def _needs_settle(self):
        """True if the next segment switches the pen (down or up)."""
        nxt = self.idx + 1
        next_pen = self.waypoints[nxt][1] if nxt < len(self.waypoints) else False
        return next_pen != self.pen_down

    def _settled(self, tt):
        if self.measured_q is None:
            return True
        if self.settle_start is None:
            self.settle_start = tt
        err = np.max(np.abs(np.array(self.measured_q) - self.goal_q))
        if err < SETTLE_TOL:
            return True
        if (tt - self.settle_start > SETTLE_WARNING_AFTER
                and not self.settle_warning_sent):
            print(f"[pen_test] WARNING: arm has not settled (max joint error "
                  f"{err:.4f} rad); holding position until it does")
            self.settle_warning_sent = True
        return False

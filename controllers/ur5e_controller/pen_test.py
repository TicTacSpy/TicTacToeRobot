"""W2 pen test: robot A draws one straight 10 cm red line on the board.

Run it by setting the robot's controllerArgs to ["pen_test"] in the world.

Sequence (all positions are the flange = t06 origin, in A's base frame):
    bird-eye joints -> above line start -> lower to pen height
    -> trace the line in 1 cm steps (pen down) -> lift (pen up) -> hold

The pen is mounted PEN_LENGTH out along the tool axis, which points along
-z of t06. With the flange z axis kept vertical, the pen tip sits straight
below the flange, so  flange_z = tip_z + PEN_LENGTH.
"""

import numpy as np
from scipy.spatial.transform import Rotation as R

from inverse_kinematics import InverseKinematics
from trajectory_generation import TrajectoryGeneration

# HW4 overhead pose; its flange is roughly above the board (see DEVLOG Step 1).
BIRD_EYE_Q = [-0.1, -1.6, 1.6, -1.7, -1.6, 0.0]

PEN_LENGTH = 0.18   # flange -> pen tip along the tool axis (world: Pose translation 0 0.18 0)
BOARD_Z = 0.001     # board top in A's base frame (world z 0.701 - base z 0.70)
PEN_GAP = 0.003     # tip height above the board when drawing; must be < Pen maxDistance (0.01)
LIFT = 0.04         # pen-up height above the drawing height
LINE_LEN = 0.10     # length of the test line
STEP = 0.01         # spacing of trace waypoints, keeps the joint-space path close to a straight line


class PenTest:
    def __init__(self):
        # InverseKinematics / TrajectoryGeneration read and write these attributes on us.
        self.ik = InverseKinematics(self)
        self.traj_gen = TrajectoryGeneration(self)
        self.joint_limit = 0.5      # rad/s
        self.box_held = True        # gripper flag: keep the fingers closed around the pen
        self.segment_start_tt = 0
        self.start_q = None
        self.goal_q = None

        self.pen_down = False       # read by ur5e_controller to call pen.write()
        self.done = False

        bird = self.ik.getTransformMatrix(BIRD_EYE_Q)
        self.rotvec = R.from_matrix(self._vertical(bird[:3, :3])).as_rotvec()
        self.waypoints = self._build_waypoints(bird[:3, 3])
        self.idx = -1               # -1 = first segment, a plain joint move to BIRD_EYE_Q

    # ------------------------------------------------------------------
    @staticmethod
    def _vertical(rot):
        """Keep the heading of `rot` but make its z axis point straight up,
        so the pen (along -z) is exactly vertical."""
        z = np.array([0.0, 0.0, 1.0])
        x = rot[:, 0] - rot[:, 0].dot(z) * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return np.column_stack((x, y, z))

    def _build_waypoints(self, center):
        """List of (flange_position, pen_down_during_this_segment)."""
        z_down = BOARD_Z + PEN_GAP + PEN_LENGTH
        z_up = z_down + LIFT
        y = center[1]
        x0, x1 = center[0] - LINE_LEN / 2, center[0] + LINE_LEN / 2

        wps = [
            (np.array([x0, y, z_up]), False),      # above the start of the line
            (np.array([x0, y, z_down]), False),    # lower to drawing height
        ]
        n = int(round(LINE_LEN / STEP))
        for i in range(1, n + 1):                  # trace, pen down
            wps.append((np.array([x0 + i * STEP, y, z_down]), True))
        wps.append((np.array([x1, y, z_up]), False))  # lift
        return wps

    def tip_from_flange(self, current_q):
        """Pen tip position in the base frame predicted by FK (for calibration)."""
        T = self.ik.getTransformMatrix(current_q)
        return T[:3, 3] - PEN_LENGTH * T[:3, 2]

    # ------------------------------------------------------------------
    def _start_segment(self, tt, current_q):
        self.segment_start_tt = tt
        self.start_q = np.array(current_q, dtype=float)
        if self.idx < 0:
            self.goal_q = np.array(BIRD_EYE_Q, dtype=float)
            print("[pen_test] moving to bird-eye pose")
            return

        pos, pen = self.waypoints[self.idx]
        self.pen_down = pen
        self.goal_q = np.array(
            self.ik.getInverseKinematics([*pos, *self.rotvec], current_q), dtype=float)

        reached = self.ik.getTransformMatrix(self.goal_q)[:3, 3]
        err_mm = 1000 * np.linalg.norm(reached - pos)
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

        if np.allclose(cmd[:6], self.goal_q):     # this segment is finished
            self.idx += 1
            self.goal_q = None
            if self.idx >= len(self.waypoints):
                self.done = True
                self.pen_down = False
                print("[pen_test] done: line drawn, pen up")
        return list(cmd)

"""Tests for robotics_functions/pen_pickup.py (W8) without Webots: a fake
pen stands in its holder until the gripper closes on it, then follows the
grasp point 2.5 mm lower than planned (as measured in Webots)."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation as R

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "controllers" / "ur5e_controller"), str(ROOT)]

import frames  # noqa: E402
from controllers.ur5e_controller.experiment import light_test  # noqa: E402
from controllers.ur5e_controller.experiment.pen_test import (  # noqa: E402
    PenTest, SETTLE_WARNING_AFTER,
)
from controllers.ur5e_controller.experiment.turn_test import TurnTest  # noqa: E402
from controllers.ur5e_controller.robotics_functions import view_pose  # noqa: E402
from controllers.ur5e_controller.robotics_functions.pen_pickup import (  # noqa: E402
    CLOSE_TICKS,
    GRASP_OFFSET,
    PUT_GAP,
    PenPickup,
    PickupFirst,
)

HELD_TIP = np.array([0.0, 0.0, -0.2025])      # tip in the flange frame once grasped
START_A = [-0.2498, -1.4832, 1.9782, -2.0657, -1.5708, 1.3210]


class FakePen:
    def __init__(self, position=(0.3, 2.6, 0.708)):
        self.pickup = None
        self.held = False
        self.position = position

    def getPosition(self):
        p = self.pickup
        if p.closed and p.steps and p.steps[p.step_i - 1][0] == "grip":
            self.held = True
        if not self.held:
            return self.position
        T = p.ik.getTransformMatrix(p.measured_q)
        return list(frames.base_to_world(T[:3, 3] + T[:3, :3] @ HELD_TIP, p.robot_name))

    def getOrientation(self):
        return list(np.eye(3).ravel())


class FakeSupervisor:
    def __init__(self, pen, holder_position=(0.3, 2.6, 0.7), pen_name="PEN_A"):
        self.pen = pen
        self.holder_position = holder_position
        self.pen_name = pen_name

    def getFromDef(self, name):
        if name == self.pen_name:
            return self.pen
        if name in ("PEN_HOLDER_A", "PEN_HOLDER_B"):
            return SimpleNamespace(getPosition=lambda: self.holder_position)
        return None


def run(controller, ticks=4000):
    """Drive the controller like ur5e_controller does (no lag: measured = commanded)."""
    q = START_A
    for tt in range(ticks):
        controller.measured_q = q
        q = controller.getRobotCommand(tt, q, None)[:6]
    return q


class PenPickupTest(unittest.TestCase):
    def make(self):
        pen = FakePen()
        pickup = PenPickup("UR5e_A", FakeSupervisor(pen))
        pen.pickup = pickup
        return pickup

    def test_missing_pen(self):
        with self.assertRaises(LookupError):
            PenPickup("UR5e_B", FakeSupervisor(FakePen()))

    def test_picks_up_and_measures_tip(self):
        pickup = self.make()
        np.testing.assert_allclose(pickup.tip_offset, GRASP_OFFSET)
        run(pickup, 3000)
        self.assertTrue(pickup.finished)
        self.assertTrue(pickup.closed)                     # still holding the pen
        np.testing.assert_allclose(pickup.tip_offset, HELD_TIP, atol=1e-6)

    def test_blue_pickup_uses_the_shared_pickup_motion(self):
        pickup = PenPickup.__new__(PenPickup)
        pickup.robot_name = "UR5e_B"
        pickup.tag = "pen_pickup"
        pickup.pen = SimpleNamespace(getPosition=lambda: [-0.3, 3.05, 0.7095])

        steps = pickup.pickup_steps()
        self.assertEqual(
            [step[0] for step in steps],
            ["grip", "move", "move", "move", "grip", "report",
             "move", "report", "move", "measure"],
        )
        self.assertEqual(steps[4], ("grip", True, CLOSE_TICKS))
        self.assertEqual(steps[3][2], 0.5)
        self.assertEqual(steps[6][2], 0.5)
        np.testing.assert_allclose(
            frames.base_to_world(pickup.holder_tip, "UR5e_B"),
            [-0.3, 3.05, 0.7095],
        )

    def test_put_back_targets_holder_center_after_off_center_pickup(self):
        holder_position = [-0.3, 3.05, 0.7]
        pen = FakePen(position=(-0.294, 3.05, 0.7095))
        pickup = PenPickup(
            "UR5e_B",
            FakeSupervisor(pen, holder_position=holder_position, pen_name="PEN_B"),
        )
        pen.pickup = pickup

        pickup.pickup_steps()
        release = pickup.put_back_steps()[3][1]

        expected = frames.world_to_base(holder_position, "UR5e_B")
        expected[2] = pickup.holder_tip[2] + PUT_GAP
        np.testing.assert_allclose(release, expected)
        self.assertLessEqual(release[2] - pickup.holder_tip[2], 0.001 + 1e-12)

    def test_putback_corrects_pen_tilt_after_measurement(self):
        pickup = self.make()
        base_rot = frames.base_pose(pickup.robot_name)[1]
        pen_tilt = R.from_euler("x", 5, degrees=True).as_matrix()
        pickup.pen.getOrientation = lambda: (base_rot @ pen_tilt).ravel()
        pickup.ik = SimpleNamespace(
            setTransformMatrix=lambda q: None,
            getTransformMatrix=lambda q: np.eye(4),
        )
        pickup.rot = np.eye(3)
        pickup.pickup_steps()
        pickup.steps = pickup.put_back_steps()
        pickup.step_i = 1

        pickup.getRobotCommand(0, np.zeros(6), None)

        pen_rot_after = pickup.rot @ pen_tilt
        np.testing.assert_allclose(pen_rot_after[:, 2], [0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(pickup.rotvec, R.from_matrix(pickup.rot).as_rotvec())


class PickupFirstTest(unittest.TestCase):
    def test_hands_over_with_measured_offset(self):
        pen = FakePen()
        pickup = PenPickup("UR5e_A", FakeSupervisor(pen))
        pen.pickup = pickup
        behaviour = PenTest()
        wrapper = PickupFirst(pickup, behaviour)
        centre = frames.world_to_base(frames.board()["center"], "UR5e_A")
        wrapper.calibrate(None, centre)
        wrapper.align_to_board(frames.board_yaw_base("UR5e_A"))
        np.testing.assert_allclose(pickup.rot, behaviour.rot)

        run(wrapper, 3000)
        self.assertTrue(wrapper.handed_over)
        np.testing.assert_allclose(behaviour.tip_offset, HELD_TIP, atol=1e-6)
        np.testing.assert_allclose(behaviour.board_center, centre)
        self.assertIs(wrapper.done, behaviour.done)        # attributes pass through


class FakeLink:
    def __init__(self, me, result):
        self.me, self.result = me, result


class FakeGame(PenTest):
    """A behaviour whose game is already over."""
    def __init__(self, me, result):
        super().__init__()
        self.state = "OVER"
        self.link = FakeLink(me, result)


class EndingTest(unittest.TestCase):
    def play(self, result):
        pen = FakePen()
        pickup = PenPickup("UR5e_A", FakeSupervisor(pen))
        pen.pickup = pickup
        wrapper = PickupFirst(pickup, FakeGame("A", result))
        wrapper.calibrate(None, frames.world_to_base(frames.board()["center"], "UR5e_A"))
        run(wrapper, 6000)
        return wrapper, pickup

    def test_winner_raises_then_puts_back(self):
        wrapper, pickup = self.play("X")               # A plays X
        self.assertTrue(wrapper.ending and pickup.finished)
        kinds = [s[0] for s in pickup.steps]
        self.assertIn("hold", kinds)                   # the raised arm
        self.assertFalse(pickup.closed)                # gripper open: pen released

    def test_loser_and_draw_only_put_back(self):
        for result in ("O", "draw"):
            wrapper, pickup = self.play(result)
            self.assertTrue(wrapper.ending and pickup.finished)
            self.assertNotIn("hold", [s[0] for s in pickup.steps])
            self.assertFalse(pickup.closed)


class ViewTipTest(unittest.TestCase):
    def test_camera_stays_put_with_any_pen(self):
        """_view_tip() moves the target by the tip offset change, so the
        flange (and the camera) ends up in the same place."""
        test = light_test.LightTest.__new__(light_test.LightTest)
        test.robot_name = "UR5e_A"
        PenTest.__init__(test)
        test.board_center = np.array([0.55, 0.10, 0.001])
        flanges = []
        for offset in (view_pose.VIEW_TIP_OFFSET, HELD_TIP):
            test.tip_offset = np.array(offset)
            flanges.append(test._view_tip() - test.rot @ test.tip_offset)
        np.testing.assert_allclose(flanges[0], flanges[1], atol=1e-12)

    def test_output_dir_is_repo_output(self):
        self.assertEqual(light_test.OUT_DIR, ROOT / "output" / "light_test")


class DrawingHeightTest(unittest.TestCase):
    def test_board_estimate_must_match_configured_scale(self):
        game = TurnTest.__new__(TurnTest)
        game.expected_board_size = 0.5

        self.assertFalse(game._board_size_is_plausible(0.1591))
        self.assertTrue(game._board_size_is_plausible(0.5054))

    def test_settle_timeout_does_not_advance_pen_before_contact(self):
        test = PenTest.__new__(PenTest)
        test.goal_q = np.zeros(6)
        test.measured_q = np.full(6, 0.01)
        test.settle_start = 0
        test.settle_warning_sent = False

        self.assertFalse(test._settled(SETTLE_WARNING_AFTER + 1))
        self.assertTrue(test.settle_warning_sent)

        test.measured_q = np.zeros(6)
        self.assertTrue(test._settled(SETTLE_WARNING_AFTER + 2))

    def test_intermediate_stroke_waypoint_does_not_wait_for_settling(self):
        test = PenTest.__new__(PenTest)
        test.idx = 1
        test.waypoints = [(np.zeros(3), False), (np.zeros(3), True), (np.ones(3), True)]
        test.pen_down = True
        test.goal_q = np.zeros(6)
        test.start_q = np.zeros(6)
        test.box_held = True
        test.done = False
        test.ik = SimpleNamespace(setTransformMatrix=lambda q: None)
        test.traj_gen = SimpleNamespace(
            generateTrajectory=lambda positions, tt: positions[-1])
        test.measured_q = np.full(6, 0.01)
        test.settle_start = None
        test.settle_warning_sent = False

        test.getRobotCommand(0, np.zeros(6), None)
        self.assertEqual(test.idx, 2)

    def test_small_board_game_waypoints_target_surface(self):
        board = {"center": np.array([-0.1, 2.75, 0.701]), "size": 0.1, "yaw": 0.0}
        game = TurnTest.__new__(TurnTest)
        game.robot_name = "UR5e_A"
        game.board_est = board
        game.link = SimpleNamespace(me="A")

        waypoints = game._mark_waypoints(1, 1)
        surface_z = frames.world_to_base(board["center"], game.robot_name)[2]
        drawing_z = [point[2] for point, pen_down in waypoints if pen_down]

        self.assertTrue(drawing_z)
        np.testing.assert_allclose(drawing_z, surface_z, atol=1e-12)

    def test_large_board_home_stays_outside_board_footprint(self):
        board = {"center": np.array([-0.1, 2.75, 0.701]), "size": 0.5, "yaw": 0.0}
        game = TurnTest.__new__(TurnTest)
        game.robot_name = "UR5e_A"
        game.board_est = board
        game.link = SimpleNamespace(me="A")

        home = game._home_tip()
        centre = frames.world_to_base(board["center"], game.robot_name)
        half_extent = board["size"] / 2
        self.assertGreaterEqual(centre[0] - half_extent - home[0], 0.1)
        np.testing.assert_allclose(game._build_waypoints()[0][0], home)
        np.testing.assert_allclose(game._mark_waypoints(1, 1)[-1][0], home)

    def test_o_waypoints_keep_pen_down_until_the_loop_closes(self):
        board = {"center": np.array([-0.1, 2.75, 0.701]), "size": 0.5, "yaw": 0.0}
        game = TurnTest.__new__(TurnTest)
        game.robot_name = "UR5e_A"
        game.board_est = board
        game.link = SimpleNamespace(me="B")

        waypoints = game._mark_waypoints(1, 1)
        down_indices = [i for i, (_, down) in enumerate(waypoints) if down]
        self.assertTrue(down_indices)
        self.assertEqual(down_indices, list(range(down_indices[0], down_indices[-1] + 1)))
        np.testing.assert_allclose(waypoints[down_indices[-1]][0][:2], waypoints[1][0][:2])


if __name__ == "__main__":
    unittest.main()

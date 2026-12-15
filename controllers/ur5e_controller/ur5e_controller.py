"""ur5e_controller controller."""

from pathlib import Path
import sys

PROJECT_ROOT = str(Path(__file__).resolve().parents[2])
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from controller import Robot, Supervisor
import numpy as np
import frames
from your_code_here import RobotPlacerWithVision

# Behaviour is picked by the robot's controllerArgs in the world file:
#   controllerArgs ["pen_test"]  -> W2 pen test (pen_test.py)
#   controllerArgs ["turn_test"] -> W5 turn-taking test (turn_test.py), set on both arms
#   controllerArgs ["light_test"] -> W6 lighting run using test_world_parameters.json
#   controllerArgs ["view_test"]  -> view-pose test for A and B (view_test.py), set on both arms
#   controllerArgs ["grasp_test"] -> W8 test: A, then B, picks its pen out of its holder and draws (grasp_test.py)
#   (no args)                    -> HW4 pick-and-place (your_code_here.py)
MODE = sys.argv[1] if len(sys.argv) > 1 else "hw4"

# ===== Optional: fast live preview with OpenCV =====
try:
    import cv2
    _HAS_CV2 = True
except Exception:
    _HAS_CV2 = False
    print("[camera] OpenCV not available; will skip live preview.")

# -----------------------------------------------------------------------------
# Init
# -----------------------------------------------------------------------------
robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
ROBOT_NAME = robot.getName()   # "UR5e_A" or "UR5e_B"; both arms share this controller

# Both arms print into the same Webots console, so prefix every print() with
# the robot name. Wrapping the builtin covers every module (pen_test,
# your_code_here, teammates' code) without anyone changing their prints.
import builtins
_builtin_print = builtins.print
def _print_with_robot_name(*args, sep=" ", **kwargs):
    # Join with the caller's sep first, so the prefix is always followed by one space.
    msg = (" " if sep is None else sep).join(str(a) for a in args)
    _builtin_print(f"[{ROBOT_NAME}] {msg}", **kwargs)
builtins.print = _print_with_robot_name

print(f"[controller] robot = {ROBOT_NAME}")

# -----------------------------------------------------------------------------
# UR5e arm joints (6-DoF)
# -----------------------------------------------------------------------------
arm_joint_names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
motors = [robot.getDevice(n) for n in arm_joint_names]
for m in motors:
    ps = m.getPositionSensor()
    ps.enable(timestep)

# -----------------------------------------------------------------------------
# Robotiq 2F-85 gripper (two finger motors under toolSlot)
# Names come from your world: Robotiq2f85Gripper { name "robotiq_2f85" }
# So the device names are:
#   "robotiq_2f85::left finger joint", "robotiq_2f85::right finger joint"
# -----------------------------------------------------------------------------
GRIP_MIN = 0.0
GRIP_MAX = 0.80  # typical range on actuated finger joints; adjust if needed

def _safe_get_device(name):
    try:
        return robot.getDevice(name)
    except Exception:
        return None

gripper_left  = _safe_get_device("robotiq_2f85::left finger joint")
gripper_right = _safe_get_device("robotiq_2f85::right finger joint")

if gripper_left and gripper_right:
    for g in (gripper_left, gripper_right):
        try:
            g.setVelocity(1.5)
        except Exception:
            pass
        try:
            g.setForce(50.0)
        except Exception:
            pass
    print("[gripper] Robotiq 2F-85 finger motors found.")
else:
    print("[gripper] Could not find Robotiq 2F-85 motors. "
          "Expected: 'robotiq_2f85::left finger joint' and "
          "'robotiq_2f85::right finger joint'.")

def set_gripper_q(q):
    """Set finger joint target (radians) to both fingers."""
    if not (gripper_left and gripper_right):
        return
    q = float(np.clip(q, GRIP_MIN, GRIP_MAX))
    gripper_left.setPosition(q)
    gripper_right.setPosition(q)

def set_gripper_normalized(g):
    """g in [0,1]: 0=open, 1=closed."""
    g = float(np.clip(g, 0.0, 1.0))
    q = GRIP_MIN + g * (GRIP_MAX - GRIP_MIN)
    set_gripper_q(q)

def set_gripper_width_mm(width_mm, max_open_mm=85.0):
    """Approximate map from opening width (mm) to joint value; tune as needed."""
    width_mm = float(np.clip(width_mm, 0.0, max_open_mm))
    set_gripper_normalized(1.0 - width_mm / max_open_mm)

# -----------------------------------------------------------------------------
# Wrist camera (correct BGRA → BGR for OpenCV preview)
# -----------------------------------------------------------------------------
cam = _safe_get_device("wrist_camera")
if cam:
    cam.enable(timestep)
    cam_w, cam_h = cam.getWidth(), cam.getHeight()
    print(f"[camera] Enabled wrist_camera at {cam_w}x{cam_h}")
else:
    cam_w = cam_h = None
    print("[camera] No device named 'wrist_camera' found.")

def _camera_step_preview():
    if not (cam and _HAS_CV2):
        return
    img_bytes = cam.getImage()
    if img_bytes is None:
        return
    # Webots returns BGRA
    bgra = np.frombuffer(img_bytes, dtype=np.uint8).reshape((cam_h, cam_w, 4))
    bgr = cv2.cvtColor(bgra, cv2.COLOR_BGRA2BGR)
    cv2.imshow(f"Wrist Camera {ROBOT_NAME}", bgr)
    if cv2.waitKey(1) & 0xFF == 27:  # ESC closes
        cv2.destroyAllWindows()
    return bgr

# -----------------------------------------------------------------------------
# Pen. There is no pen in the toolSlot any more: each arm picks up its own
# PhysicalPen (DEF PEN_A / PEN_B, ink always on) from its PenHolder first
# (robotics_functions/pen_pickup.py). A Pen device here is only used if a
# world still has one in the toolSlot.
# -----------------------------------------------------------------------------
pen = _safe_get_device("pen")
if pen:
    pen.write(False)
    print("[pen] Pen device found in the toolSlot.")

# Supervisor ground truth, used to check where the pen tip really is: the
# PhysicalPen's origin is its tip.
self_node = robot.getSelf()
pen_node = robot.getFromDef(f"PEN_{ROBOT_NAME[-1]}")
if pen_node is None:
    print(f"[pen] WARNING: no node with DEF PEN_{ROBOT_NAME[-1]} in the world.")
board_node = robot.getFromDef("BOARD")

from controllers.ur5e_controller.experiment.lighting import Lighting
from controllers.ur5e_controller.robotics_functions.view_pose import NOMINAL_BOARD
from controllers.ur5e_controller.experiment.world_parameters import (
    load_test_world_parameters,
)

WORLD_PARAMETERS = load_test_world_parameters()
# Where the board is set up (experiment 1 moves it). The robots are told
# this nominal board; the camera measures the real one during the game.
nominal_board = dict(NOMINAL_BOARD)
nominal_board["center"] = np.array([*WORLD_PARAMETERS["board_center_xy"],
                                    NOMINAL_BOARD["center"][2]])
nominal_board["size"] = WORLD_PARAMETERS["board_size_m"]

# Only A puts the board where the parameters say. TicTacToeBoard is a
# template PROTO: a new `size` regenerates it, which deletes the old node and
# its fields. A second Supervisor writing to the old node (B used to) crashed
# Webots (segfault in WbSFDouble::setValue, DEVLOG Step 44). So A sets the
# translation first and the size last, and B only waits for the new board
# (wait_for_board() after the first step).
if board_node is None:
    raise LookupError("no node with DEF BOARD in the world")
board_size = WORLD_PARAMETERS["board_size_m"]
board_translation = [float(v) for v in nominal_board["center"]]
if ROBOT_NAME.endswith("A"):
    size_field = board_node.getField("size")
    translation_field = board_node.getField("translation")
    if size_field is None or translation_field is None:
        raise LookupError("DEF BOARD has no size / translation field")
    if np.abs(np.array(translation_field.getSFVec3f()) - board_translation).max() > 1e-6:
        translation_field.setSFVec3f(board_translation)
    if size_field.getSFFloat() != board_size:
        size_field.setSFFloat(board_size)      # last: this regenerates the board node


def wait_for_board(max_steps=60):
    """Step until DEF BOARD has the size and position from the parameters
    (A sets them; the PROTO is regenerated), then return the new node."""
    for _ in range(max_steps):
        node = robot.getFromDef("BOARD")
        if node is not None:
            field = node.getField("size")
            pos = node.getPosition()
            if (field is not None and abs(field.getSFFloat() - board_size) < 1e-9
                    and np.hypot(pos[0] - board_translation[0], pos[1] - board_translation[1]) < 1e-3):
                return node
        if robot.step(timestep) == -1:
            break
    print("[world_params] WARNING: the board did not reach the size / position "
          "from test_world_parameters.json")
    return robot.getFromDef("BOARD")

lighting = None
if ROBOT_NAME.endswith("A"):
    lighting = Lighting(robot)
    lighting.set_condition(WORLD_PARAMETERS["lighting_condition"])
    print(f"[world_params] run_id={WORLD_PARAMETERS['run_id'] or '-'}, board_size_m={board_size}, "
          f"board_center_xy={WORLD_PARAMETERS['board_center_xy']}, "
          f"trust_camera={WORLD_PARAMETERS['trust_camera']}, "
          f"lighting_condition={WORLD_PARAMETERS['lighting_condition']}")

def sync_frames_from_supervisor():
    """Refresh frames.py with this robot's base pose and the board pose/size
    from the Supervisor (call after a step). Warns if the base pose differs
    from the constants in frames.py, i.e. if the world file was edited."""
    t = np.array(self_node.getPosition())
    rot = np.array(self_node.getOrientation()).reshape(3, 3)
    t0, rot0 = frames.base_pose(ROBOT_NAME)
    if np.linalg.norm(t - t0) > 1e-3 or np.abs(rot - rot0).max() > 1e-3:
        print(f"[frames] WARNING: base pose differs from frames.py constants "
              f"(world file changed?): t = {np.round(t, 4)}")
    frames.set_base_pose(ROBOT_NAME, t, rot)

    if board_node is not None:
        size_field = board_node.getField("size")
        frames.set_board(center=board_node.getPosition(),
                         size=size_field.getSFFloat() if size_field else None,
                         rotation=board_node.getOrientation())

def world_to_base(p):
    """World point -> this robot's base frame."""
    return frames.world_to_base(p, ROBOT_NAME)

def report_pen(tag, q):
    """Print the real pen tip (Supervisor), board gap, and FK prediction."""
    if pen_node is None:
        return
    tip_true = world_to_base(pen_node.getPosition())
    msg = f"[pen] {tag}: tip (Supervisor, base frame) = {np.round(tip_true, 4)}"
    if board_node is not None:
        board_z = world_to_base(board_node.getPosition())[2]
        gap_mm = 1000 * (tip_true[2] - board_z)
        msg += f" | board gap = {gap_mm:+.1f} mm"
    if hasattr(rpwv, "tip_from_flange"):
        tip_fk = rpwv.tip_from_flange(q)
        diff_mm = 1000 * (tip_true - tip_fk)
        msg += f" | FK = {np.round(tip_fk, 4)} | diff (mm) = {np.round(diff_mm, 1)}"
    print(msg)

# -----------------------------------------------------------------------------
# Main loop
# -----------------------------------------------------------------------------
tt = 0

if MODE == "pen_test":
    from controllers.ur5e_controller.experiment.pen_test import PenTest
    rpwv = PenTest()
elif MODE == "turn_test":
    from turns import TurnLink
    from controllers.ur5e_controller.experiment import turn_test
    from controllers.ur5e_controller.experiment.turn_test import TurnTest
    # controllerArgs ["turn_test", "x_wins"]: a short scripted game that A (X)
    # wins with the bottom row, to see the end-of-game behaviour. Minimax is
    # turned off so the scripted cells are used.
    if len(sys.argv) > 2 and sys.argv[2] == "x_wins":
        turn_test.TEST_CELLS = {"A": [(2, 0), (2, 1), (2, 2)], "B": [(0, 0), (0, 1)]}
        TurnTest.USE_MINIMAX = False
    # Force a winner: ["turn_test", "a_wins"] A plays perfectly and B always
    # blunders (A wins every game); ["turn_test", "b_wins"] the reverse (B
    # wins 98 %, draw 2 %). Simulated over 4000 games. Without an option both
    # robots blunder sometimes (TurnTest.MISTAKE_RATE): either can win.
    elif len(sys.argv) > 2 and sys.argv[2] == "a_wins":
        TurnTest.MISTAKE_RATE = {"A": 0.0, "B": 1.0}
    elif len(sys.argv) > 2 and sys.argv[2] == "b_wins":
        TurnTest.MISTAKE_RATE = {"A": 1.0, "B": 0.0}
    if len(sys.argv) > 2:
        print(f"[turn_test] option {sys.argv[2]}: mistake rates {TurnTest.MISTAKE_RATE}, "
              f"minimax {TurnTest.USE_MINIMAX}")
        print("[turn_test] scripted game: X wins with row 2")
    link = TurnLink(robot, ROBOT_NAME[-1], timestep)   # "UR5e_A" -> "A"
    rpwv = TurnTest(
        ROBOT_NAME, link, expected_board_size=WORLD_PARAMETERS["board_size_m"],
        expected_board_center=WORLD_PARAMETERS["board_center_xy"],
        run_info={"run_id": WORLD_PARAMETERS["run_id"],
                  "lighting": WORLD_PARAMETERS["lighting_condition"],
                  "trust_camera": WORLD_PARAMETERS["trust_camera"]})
    rpwv.TRUST_CAMERA = WORLD_PARAMETERS["trust_camera"]
elif MODE == "light_test":
    from turns import TurnLink
    from controllers.ur5e_controller.experiment.light_test import LightTest
    link = TurnLink(robot, ROBOT_NAME[-1], timestep)
    rpwv = LightTest(ROBOT_NAME, link, lighting,
                     WORLD_PARAMETERS["lighting_condition"])
elif MODE == "view_test":
    from turns import TurnLink
    from view_test import ViewTest
    rpwv = ViewTest(ROBOT_NAME, TurnLink(robot, ROBOT_NAME[-1], timestep))
elif MODE == "grasp_test":
    from turns import TurnLink
    from controllers.ur5e_controller.experiment.grasp_test import GraspTest
    rpwv = GraspTest(ROBOT_NAME, robot, TurnLink(robot, ROBOT_NAME[-1], timestep))
else:
    rpwv = RobotPlacerWithVision()

# Drawing modes first pick up the pen, then run unchanged with the tip
# offset measured in the hand (grasp_test does its own pickup).
if MODE in ("pen_test", "turn_test", "light_test", "view_test"):
    from controllers.ur5e_controller.robotics_functions.pen_pickup import (
        PenPickup, PickupFirst,
    )
    rpwv = PickupFirst(PenPickup(ROBOT_NAME, robot), rpwv)
print(f"[controller] mode = {MODE}")

current_q  = [-0.343, -1.2, 1.5, -2.0, -1.57, 1.03]

# Start from the arm's real joint angles (sensors are valid after one step).
if robot.step(timestep) != -1:
    board_node = wait_for_board()
    current_q = [m.getPositionSensor().getValue() for m in motors]
    sync_frames_from_supervisor()
    board_center = None
    if board_node is not None:
        b = frames.board()
        print(f"[board] TRUE (Supervisor, for error only): center (base frame) = "
              f"{np.round(world_to_base(b['center']), 4)} | size = {b['size']:.3f} m | "
              f"cell = {frames.cell_size():.3f} m")
        # The robot itself only knows the nominal board (where the world
        # design puts it); the camera measures the real one during the game.
        board_center = world_to_base(nominal_board["center"])

    # Board centre for the behaviour. The pen tip offset is measured later,
    # in the hand, right after the pickup (PenPickup "measure" step).
    if hasattr(rpwv, "calibrate") and board_center is not None:
        rpwv.calibrate(None, board_center)

    # Turn the drawing / viewing heading to the board edges, so the wrist
    # camera sees the board square to the image (DEVLOG Step 16p).
    if hasattr(rpwv, "align_to_board") and board_node is not None:
        turned = rpwv.align_to_board(frames.board_yaw_base(ROBOT_NAME, board=nominal_board))
        print(f"[pen] heading aligned to the board edges (turned {turned:+.1f} deg)")

last_pen_down = False
end_screenshot_saved = False
stroke_gap_min_mm = None
stroke_gap_max_mm = None

try:
    while robot.step(timestep) != -1:

        bgr = _camera_step_preview()

        # Real joint angles (the commanded current_q runs slightly ahead of them).
        measured_q = [m.getPositionSensor().getValue() for m in motors]
        rpwv.measured_q = measured_q

        desired_command = rpwv.getRobotCommand(tt, current_q, bgr)

        current_q = desired_command[:-1]

        for j, motor in enumerate(motors):
            motor.setPosition(desired_command[j])

        pen_down = bool(getattr(rpwv, "pen_down", False))
        if pen_down and pen_node is not None and board_node is not None:
            tip_true = world_to_base(pen_node.getPosition())
            board_z = world_to_base(board_node.getPosition())[2]
            gap_mm = 1000 * (tip_true[2] - board_z)
            if stroke_gap_min_mm is None:
                stroke_gap_min_mm = gap_mm
                stroke_gap_max_mm = gap_mm
            else:
                stroke_gap_min_mm = min(stroke_gap_min_mm, gap_mm)
                stroke_gap_max_mm = max(stroke_gap_max_mm, gap_mm)
        if pen_down != last_pen_down:
            if pen:
                pen.write(pen_down)
            # PhysicalPen is a separate Robot, so report its Supervisor pose
            # even when this UR5e has no Pen device in its toolSlot.
            report_pen("pen DOWN" if pen_down else "pen UP", measured_q)
            if not pen_down and stroke_gap_min_mm is not None:
                print(f"[pen] stroke board-gap range = "
                      f"{stroke_gap_min_mm:+.1f} to {stroke_gap_max_mm:+.1f} mm "
                      "(Pen maxDistance 10 mm)")
                stroke_gap_min_mm = None
                stroke_gap_max_mm = None
            last_pen_down = pen_down

        if desired_command[-1]:
            set_gripper_normalized(1) # closed
           
        else:
            set_gripper_normalized(0) # open



        # End of the game (experiments): once this arm has put its pen back,
        # save the 3D view (the Supervisor's exportImage) next to the game's
        # camera frames. Each arm saves its own; the later one shows the end.
        if (MODE == "turn_test" and not end_screenshot_saved
                and getattr(rpwv, "ending", False) and rpwv.pickup.finished):
            turn_test.GAME_OUT_DIR.mkdir(parents=True, exist_ok=True)
            shot = turn_test.GAME_OUT_DIR / f"end_{ROBOT_NAME[-1]}.png"
            robot.exportImage(str(shot), 90)
            print(f"[experiment] end of game: 3D view saved to {shot}")
            end_screenshot_saved = True

        tt += 1
finally:
    if _HAS_CV2:
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass

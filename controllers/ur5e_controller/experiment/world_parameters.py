"""Load the shared test-world settings from test_world_parameters.json."""

import json
import math
from pathlib import Path

from controllers.ur5e_controller.experiment.lighting import LIGHT_CONDITIONS

PARAMETERS_FILE = Path(__file__).with_name("test_world_parameters.json")
# Board centre (world x, y) used when the file has no board_center_xy: the
# world file's DEF BOARD position.
DEFAULT_BOARD_CENTER_XY = (-0.1, 2.75)


def load_test_world_parameters(path=PARAMETERS_FILE):
    """Load and validate board size, board centre and lighting condition parameters."""
    with Path(path).open(encoding="utf-8") as parameters_file:
        parameters = json.load(parameters_file)

    if not isinstance(parameters, dict):
        raise ValueError("test world parameters must be a JSON object")

    unknown = set(parameters) - {"board_size_m", "board_center_xy", "lighting_condition", "run_id", "trust_camera"}
    if unknown:
        raise ValueError(f"unknown test world parameter(s): {sorted(unknown)}")

    board_size = parameters.get("board_size_m")
    if isinstance(board_size, bool) or not isinstance(board_size, (int, float)) \
            or not math.isfinite(board_size) or board_size <= 0:
        raise ValueError("board_size_m must be a positive finite number")

    center = parameters.get("board_center_xy", list(DEFAULT_BOARD_CENTER_XY))
    if not isinstance(center, list) or len(center) != 2 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in center):
        raise ValueError("board_center_xy must be [x, y] in metres (world frame)")

    condition = parameters.get("lighting_condition")
    if not isinstance(condition, str) or condition not in LIGHT_CONDITIONS:
        raise ValueError(f"lighting_condition must be one of {sorted(LIGHT_CONDITIONS)}")

    # Optional experiment run label (docs/EXPERIMENTS_RUNBOOK.md), e.g. "S01"
    # or "L03": written to vision_log.csv so the summary can group the games.
    run_id = parameters.get("run_id", "")
    if not isinstance(run_id, str):
        raise ValueError("run_id must be a string, e.g. \"S01\"")

    # Experiments: play from the board the camera sees (TurnTest.TRUST_CAMERA).
    trust_camera = parameters.get("trust_camera", False)
    if not isinstance(trust_camera, bool):
        raise ValueError("trust_camera must be true or false")

    return {"board_size_m": float(board_size),
            "board_center_xy": [float(v) for v in center],
            "lighting_condition": condition,
            "run_id": run_id,
            "trust_camera": trust_camera}

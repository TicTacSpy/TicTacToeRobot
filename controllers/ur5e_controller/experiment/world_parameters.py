"""Load the shared test-world settings from test_world_parameters.json."""

import json
import math
from pathlib import Path

from controllers.ur5e_controller.experiment.lighting import LIGHT_CONDITIONS

PARAMETERS_FILE = Path(__file__).with_name("test_world_parameters.json")


def load_test_world_parameters(path=PARAMETERS_FILE):
    """Load and validate board size and lighting condition parameters."""
    with Path(path).open(encoding="utf-8") as parameters_file:
        parameters = json.load(parameters_file)

    if not isinstance(parameters, dict):
        raise ValueError("test world parameters must be a JSON object")

    unknown = set(parameters) - {"board_size_m", "lighting_condition"}
    if unknown:
        raise ValueError(f"unknown test world parameter(s): {sorted(unknown)}")

    board_size = parameters.get("board_size_m")
    if isinstance(board_size, bool) or not isinstance(board_size, (int, float)) \
            or not math.isfinite(board_size) or board_size <= 0:
        raise ValueError("board_size_m must be a positive finite number")

    condition = parameters.get("lighting_condition")
    if not isinstance(condition, str) or condition not in LIGHT_CONDITIONS:
        raise ValueError(f"lighting_condition must be one of {sorted(LIGHT_CONDITIONS)}")

    return {"board_size_m": float(board_size), "lighting_condition": condition}

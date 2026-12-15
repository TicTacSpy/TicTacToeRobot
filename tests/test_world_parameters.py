import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from controllers.ur5e_controller.experiment.world_parameters import load_test_world_parameters  # noqa: E402


class WorldParametersTest(unittest.TestCase):
    def test_loads_shared_parameters_file(self):
        params = load_test_world_parameters()
        self.assertEqual(params["board_size_m"], 0.24)
        self.assertEqual(params["board_center_xy"], [-0.1, 2.75])
        self.assertEqual(params["lighting_condition"], "level_1.00")

    def test_board_center_defaults_to_the_world_position(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "params.json"
            path.write_text(json.dumps({"board_size_m": 0.3, "lighting_condition": "warm"}),
                            encoding="utf-8")
            self.assertEqual(load_test_world_parameters(path)["board_center_xy"], [-0.1, 2.75])

    def test_run_id_is_optional(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "params.json"
            path.write_text(json.dumps({"board_size_m": 0.21, "lighting_condition": "red",
                                        "run_id": "L04"}), encoding="utf-8")
            self.assertEqual(load_test_world_parameters(path)["run_id"], "L04")
        self.assertEqual(load_test_world_parameters()["run_id"], "")

    def test_trust_camera_is_optional(self):
        self.assertFalse(load_test_world_parameters()["trust_camera"])
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "params.json"
            path.write_text(json.dumps({"board_size_m": 0.21, "lighting_condition": "red",
                                        "trust_camera": True}), encoding="utf-8")
            self.assertTrue(load_test_world_parameters(path)["trust_camera"])

    def test_rejects_invalid_values(self):
        for params in (
            {"board_size_m": 0, "lighting_condition": "warm"},
            {"board_size_m": 0.24, "lighting_condition": "unknown"},
            {"board_size_m": 0.24, "lighting_condition": "warm", "unexpected": True},
            {"board_size_m": 0.24, "lighting_condition": "warm", "board_center_xy": [0.0]},
            {"board_size_m": 0.24, "lighting_condition": "warm", "board_center_xy": [0.0, "a"]},
            {"board_size_m": 0.24, "lighting_condition": "warm", "run_id": 3},
            {"board_size_m": 0.24, "lighting_condition": "warm", "trust_camera": "yes"},
        ):
            with tempfile.TemporaryDirectory() as temp_dir:
                path = Path(temp_dir) / "params.json"
                path.write_text(json.dumps(params), encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_test_world_parameters(path)


if __name__ == "__main__":
    unittest.main()

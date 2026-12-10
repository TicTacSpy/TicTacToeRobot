import json
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controllers.ur5e_controller.robotics_functions.pen_trace import (  # noqa: E402
    PenTraceRecorder,
    board_local_contact,
)
from tools.add_animation_pen_marks import (  # noqa: E402
    add_marks_to_files,
    build_mark_segments,
    matrix_to_axis_angle,
)


class PenTraceTest(unittest.TestCase):
    def test_contact_is_limited_to_board_and_pen_distance(self):
        identity = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        self.assertEqual(
            board_local_contact((0.01, 0.0, 0.01), (0, 0, 0), identity, 0.2),
            (0.01, 0.0),
        )
        self.assertIsNone(
            board_local_contact((0.01, 0.0, 0.0101), (0, 0, 0), identity, 0.2)
        )
        self.assertIsNone(
            board_local_contact((0.101, 0.0, 0.0), (0, 0, 0), identity, 0.2)
        )

    def test_trace_writes_only_touch_points_and_separates_strokes(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "trace.jsonl"
            recorder = PenTraceRecorder(
                path, "A", (0, 0, 0), [1, 0, 0, 0, 1, 0, 0, 0, 1],
                0.2, (1, 0, 0),
            )
            recorder.update(0.032, (0.0, 0.0, 0.0))
            recorder.update(0.064, (0.01, 0.0, 0.0))
            recorder.update(0.096, (0.2, 0.0, 0.0))
            recorder.update(0.128, (0.0, 0.01, 0.0))
            recorder.close()

            events = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(events[1]["point"], [0.0, 0.0])
            self.assertEqual(events[2]["time_ms"], 64)
            self.assertFalse(events[3]["touching"])
            self.assertEqual(events[4]["point"], [0.0, 0.01])


class AnimationPenMarksTest(unittest.TestCase):
    def test_rotation_matrix_converts_to_identity_axis_angle(self):
        self.assertEqual(
            matrix_to_axis_angle([1, 0, 0, 0, 1, 0, 0, 0, 1]),
            (0.0, 0.0, 1.0, 0.0),
        )

    def test_strokes_break_on_non_contact_and_are_densified(self):
        header = {"ink_width": 0.005, "ink_color": [1, 0, 0]}
        strokes = [
            (header, [(32, (0.0, 0.0)), (64, (0.01, 0.0))]),
            (header, [(96, (0.0, 0.1))]),
        ]
        segments = build_mark_segments(strokes, frame_ms=32, max_time_ms=128)
        self.assertGreater(len(segments), 5)
        self.assertEqual(segments[0]["time_ms"], 32)
        self.assertTrue(all(segment["time_ms"] % 32 == 0 for segment in segments))
        self.assertLessEqual(abs(segments[1]["time_ms"] - 40), 16)
        self.assertEqual(segments[-1]["center"], (0.0, 0.1))
        self.assertEqual(segments[-1]["size"][:2], (0.005, 0.005))

    def test_export_postprocessor_adds_only_contact_geometry_to_bundle(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            trace = root / "trace.jsonl"
            trace.write_text(
                "\n".join([
                    json.dumps({
                        "kind": "header", "robot": "A",
                        "board_translation": [0, 0, 0],
                        "board_rotation_matrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                        "board_size": 0.2, "ink_color": [1, 0, 0],
                        "ink_width": 0.005,
                    }),
                    json.dumps({"time_ms": 32, "touching": True, "point": [0, 0]}),
                    json.dumps({"time_ms": 64, "touching": True, "point": [0.01, 0]}),
                    json.dumps({"time_ms": 96, "touching": False}),
                ]) + "\n",
                encoding="utf-8",
            )
            scene = root / "scene.w3d"
            scene.write_text(
                '<?xml version="1.0"?><X3D><Scene><WorldInfo id="n1"/>'
                '</Scene></X3D>',
                encoding="utf-8",
            )
            animation = root / "animation.json"
            animation.write_text(json.dumps({
                "basicTimeStep": 32,
                "frames": [{"time": 0, "updates": []}, {"time": 64, "updates": []}],
            }), encoding="utf-8")

            count = add_marks_to_files(scene, animation, [trace])
            scene_text = scene.read_text(encoding="utf-8")
            animation_data = json.loads(animation.read_text(encoding="utf-8"))
            marker_ids = {
                int(value[1:])
                for value in re.findall(r"\bid=['\"](n\d+)['\"]", scene_text)
                if int(value[1:]) > 1
            }
            updates = [
                update
                for frame in animation_data["frames"]
                for update in frame["updates"]
                if update.get("id") in marker_ids
            ]
            self.assertGreater(count, 1)
            self.assertIn("PEN_MARKS_OVERLAY_START", scene_text)
            self.assertTrue(updates)
            self.assertTrue(all(type(update["id"]) is int for update in updates))
            self.assertTrue(all("translation" in update for update in updates))
            frame_zero = next(
                frame for frame in animation_data["frames"] if frame["time"] == 0
            )
            initial_updates = [
                update for update in frame_zero["updates"]
                if update.get("id") in {item["id"] for item in updates}
            ]
            self.assertEqual(len(initial_updates), len({u["id"] for u in updates}))
            self.assertTrue(all(
                float(update["translation"].split()[2]) < -0.01
                for update in initial_updates
            ))
            visible_updates = [
                update for update in updates
                if float(update["translation"].split()[2]) > 0
            ]
            self.assertEqual(
                {update["id"] for update in visible_updates},
                {update["id"] for update in initial_updates},
            )
            self.assertNotIn("Pen {", scene_text)

            first_update_count = len(updates)
            add_marks_to_files(scene, animation, [trace])
            animation_data = json.loads(animation.read_text(encoding="utf-8"))
            updates = [
                update
                for frame in animation_data["frames"]
                for update in frame["updates"]
                if update.get("id") in marker_ids
            ]
            self.assertEqual(len(updates), first_update_count)


if __name__ == "__main__":
    unittest.main()

import csv
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "controllers" / "ur5e_controller"))
from controllers.ur5e_controller.experiment import summarize_results as sr  # noqa: E402
from controllers.ur5e_controller.experiment.turn_test import VISION_LOG_FIELDS  # noqa: E402


def write_run(results, run_id, lighting, rows, gray=120):
    folder = Path(results) / run_id
    folder.mkdir(parents=True)
    with (folder / "vision_log.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=VISION_LOG_FIELDS)
        w.writeheader()
        for row in rows:
            w.writerow({"run_id": run_id, "lighting": lighting, **row})
    cv2.imwrite(str(folder / "move0_A.png"), np.full((48, 64, 3), gray, np.uint8))
    cv2.imwrite(str(folder / "end_B.png"), np.full((48, 64, 3), 200, np.uint8))


def look(found=True, center=0.2, size_err=-0.4, true_size=0.21, seen="...|.X.|...",
         logged="...|.X.|...", edge=500):
    return {"robot": "A", "move": 0, "try": 0, "found": found, "edge_strength": edge,
            "true_size": true_size, "center_err_mm": center if found else "",
            "size_err_mm": size_err if found else "", "yaw_err_deg": 0.0,
            "seen": seen, "logged": logged, "marks_ok": seen == logged}


class SummarizeResultsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        write_run(self.dir, "S01", "level_1.00", [look(), look(center=0.4)])
        write_run(self.dir, "S03", "level_1.00", [look(true_size=0.31, size_err=-0.62)])
        write_run(self.dir, "L04", "red", [look(seen="XXX|XXX|XXX"), look(found=False)], gray=60)
        with (self.dir / "results.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["id", "completed", "marks_complete"])
            w.writerow(["L04", "yes", "all"])

    def tearDown(self):
        self.tmp.cleanup()

    def test_experiments_are_kept_apart(self):
        size_rows, light_rows = sr.experiment_tables(sr.collect(self.dir))
        self.assertEqual([r["id"] for r in size_rows], ["S01", "S03"])
        # Lighting: the normal-light baseline S01 first, then the L runs.
        self.assertEqual([r["id"] for r in light_rows], ["S01 (baseline)", "L04"])
        self.assertEqual(list(size_rows[0]), sr.BOARD_SIZE_COLUMNS)
        self.assertEqual(list(light_rows[0]), sr.LIGHTING_COLUMNS)

    def test_metrics(self):
        runs = sr.collect(self.dir)
        s01, s03, l04 = runs["S01"], runs["S03"], runs["L04"]
        self.assertEqual(s01["looks"], 2)
        self.assertEqual(s01["center_err_mean_mm"], 0.3)
        self.assertEqual(s01["center_err_max_mm"], 0.4)
        self.assertEqual(s01["position"], "center")          # from the template
        self.assertAlmostEqual(s03["size_err_pct"], 0.2)     # 0.62 mm of 310 mm
        self.assertEqual(l04["found_pct"], 50.0)
        self.assertEqual(l04["misread_cells"], 8)            # all X but one X logged
        self.assertEqual(l04["marks_ok_pct"], 50.0)          # one wrong look, one right
        self.assertEqual(l04["image_gray"], 60.0)
        self.assertEqual(l04["completed"], "yes")             # the runner's note
        self.assertEqual(l04["lighting_condition"], "red")

    def test_main_writes_tables_and_sheets(self):
        sr.main(self.dir)
        for name in ("summary_board_size.csv", "summary_lighting.csv",
                     "sheet_board_size.png", "sheet_lighting.png"):
            self.assertTrue((self.dir / name).exists(), name)


if __name__ == "__main__":
    unittest.main()

"""Summarize the experiment runs (docs/EXPERIMENTS_RUNBOOK.md), one table
and one contact sheet per experiment.

Input: output/results/<ID>/ for each game (vision_log.csv, the wrist-camera
frames move*_A.png / move*_B.png, end_A.png / end_B.png or screenshot.png)
and, if present, output/results/results.csv (the runner's notes; the
template docs/experiment_results_template.csv gives every ID's settings).

Experiment 1, board size x position (IDs S..): per game, how well the
camera found the board (found rate, centre / size / yaw error, size error as
a % of the board) and the runner's drawing notes (S1-S6 in SPEC 6).

Experiment 2, lighting (IDs L.., plus S01 as the normal-light baseline):
per game, the image brightness (mean gray of the wrist frames), edge
strength, found rate, mark reading (correct looks, misread cells) and the
runner's notes (H1-H9 in SPEC 6).

    .venv/bin/python -m controllers.ur5e_controller.experiment.summarize_results [results_dir]

writes summary_board_size.csv, summary_lighting.csv, sheet_board_size.png
and sheet_lighting.png into the results folder and prints both tables.
"""

import csv
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
RESULTS_DIR = ROOT / "output" / "results"
TEMPLATE = ROOT / "docs" / "experiment_results_template.csv"
BASELINE_ID = "S01"          # 0.21 m, centre, normal light: also the lighting baseline

NOTE_COLUMNS = ["completed", "winner", "move_log_result", "marks_drawn", "marks_complete", "marks_in_cells",
                "perception_errors", "arm_problem", "notes"]

BOARD_SIZE_COLUMNS = [
    "id", "board_size_m", "position", "looks", "found_pct",
    "center_err_mean_mm", "center_err_max_mm", "size_err_mean_mm", "size_err_pct",
    "yaw_err_mean_deg", "marks_ok_pct",
    "completed", "winner", "move_log_result", "marks_drawn", "marks_complete", "marks_in_cells",
    "arm_problem", "notes",
]
LIGHTING_COLUMNS = [
    "id", "lighting_condition", "image_gray", "edge_strength_mean", "looks", "found_pct",
    "center_err_mean_mm", "marks_ok_pct", "misread_cells",
    "completed", "winner", "move_log_result", "marks_complete", "perception_errors", "notes",
]


# --------------------------------------------------------------------------
def _float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _mean(values):
    values = [v for v in values if v is not None]
    return round(float(np.mean(values)), 2) if values else ""


def _max(values):
    values = [v for v in values if v is not None]
    return round(float(np.max(values)), 2) if values else ""


def _pct(flags):
    flags = [f for f in flags if f is not None]
    return round(100.0 * sum(flags) / len(flags), 1) if flags else ""


def _bool(value):
    return {"true": True, "false": False}.get(str(value).strip().lower())


def _misread(seen, logged):
    """Cells that differ between two board strings like 'X..|.O.|...'."""
    if not seen or not logged or len(seen) != len(logged):
        return None
    return sum(a != b for a, b in zip(seen, logged) if a != "|")


def read_sheet(path):
    """{id: row} from a results / template CSV ({} if missing)."""
    if not Path(path).exists():
        return {}
    with Path(path).open(newline="", encoding="utf-8-sig") as f:
        return {row["id"]: row for row in csv.DictReader(f) if row.get("id")}


def frames(folder):
    return sorted(Path(folder).glob("move*_[AB]*.png"))


def end_image(folder):
    """The end-of-game 3D view: the later of end_A / end_B, else screenshot.png."""
    shots = [p for p in (Path(folder) / "end_A.png", Path(folder) / "end_B.png") if p.exists()]
    if shots:
        return max(shots, key=lambda p: p.stat().st_mtime)
    manual = Path(folder) / "screenshot.png"
    return manual if manual.exists() else None


def image_gray(folder):
    """Mean gray level (0-255) of the run's wrist-camera frames."""
    values = []
    for path in frames(folder):
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is not None:
            values.append(float(img.mean()))
    return round(float(np.mean(values)), 1) if values else ""


# --------------------------------------------------------------------------
def workspace_map(folder, run_id, center_xy, size):
    """Save <folder>/workspace.png: this run's board in both arms' shared
    workspace (experiment/workspace.py; its map is computed once if missing)."""
    from controllers.ur5e_controller.experiment import workspace
    path = Path(folder) / "workspace.png"
    if path.exists() or center_xy is None or not size:
        return path if path.exists() else None
    if not (workspace.OUT_DIR / "workspace.npz").exists():
        workspace.compute()
    workspace.draw(workspace.load(), path, [(center_xy, size)],
                   title=f"{run_id}: {size:.2f} m board at ({center_xy[0]:+.3f}, {center_xy[1]:.3f})")
    return path


def summarize_run(folder):
    """Metrics of one game folder from its vision_log.csv and frames."""
    rows = []
    log = Path(folder) / "vision_log.csv"
    if log.exists():
        with log.open(newline="") as f:
            rows = list(csv.DictReader(f))
    run_id = next((r.get("run_id") for r in rows if r.get("run_id")), "") or Path(folder).name
    found = [_bool(r.get("found")) for r in rows]
    sizes = [_float(r.get("true_size")) for r in rows]
    size_err = [_float(r.get("size_err_mm")) for r in rows]
    size_pct = [abs(e) / (1000 * s) * 100 for e, s in zip(size_err, sizes)
                if e is not None and s]
    yaw = [_float(r.get("yaw_err_deg")) for r in rows]
    xs = [_float(r.get("true_x")) for r in rows if _float(r.get("true_x")) is not None]
    ys = [_float(r.get("true_y")) for r in rows if _float(r.get("true_y")) is not None]
    true_size = next((s for s in sizes if s), "")
    center_xy = (float(np.median(xs)), float(np.median(ys))) if xs and ys else None
    workspace_map(folder, run_id, center_xy, true_size)
    return {
        "id": run_id,
        "folder": str(folder),
        "lighting_logged": next((r.get("lighting") for r in rows if r.get("lighting")), ""),
        "true_size": true_size,
        "looks": len(rows),
        "found_n": sum(1 for f in found if f),
        "marks_checked": sum(1 for r in rows if r.get("marks_ok")),
        "marks_ok_n": sum(1 for r in rows if _bool(r.get("marks_ok"))),
        "center_xy": center_xy,
        "found_pct": _pct(found),
        "center_err_mean_mm": _mean(_float(r.get("center_err_mm")) for r in rows),
        "center_err_max_mm": _max(_float(r.get("center_err_mm")) for r in rows),
        "size_err_mean_mm": _mean(abs(e) for e in size_err if e is not None),
        "size_err_pct": _mean(size_pct),
        "yaw_err_mean_deg": _mean(abs(y) for y in yaw if y is not None),
        "edge_strength_mean": _mean(_float(r.get("edge_strength")) for r in rows),
        "marks_ok_pct": _pct(_bool(r.get("marks_ok")) for r in rows if r.get("marks_ok")),
        "misread_cells": sum(m for m in (_misread(r.get("seen"), r.get("logged")) for r in rows)
                             if m is not None) if rows else "",
        "image_gray": image_gray(folder),
    }


def collect(results_dir=RESULTS_DIR, template=TEMPLATE):
    """All runs, each merged with its template settings and the runner's notes."""
    settings = read_sheet(template)
    notes = read_sheet(Path(results_dir) / "results.csv")
    runs = {}
    for folder in sorted(p for p in Path(results_dir).iterdir() if p.is_dir()):
        run = summarize_run(folder)
        base = dict(settings.get(run["id"], {}))
        base.update({k: v for k, v in notes.get(run["id"], {}).items() if v})
        merged = {**base, **run}
        merged["lighting_condition"] = (merged.get("lighting_condition")
                                        or run["lighting_logged"])
        merged["board_size_m"] = merged.get("board_size_m") or run["true_size"]
        runs[run["id"]] = merged
    return runs


def experiment_tables(runs):
    """(board-size rows, lighting rows): the two experiments kept apart.
    The lighting table starts with the normal-light baseline S01."""
    size_rows = [runs[k] for k in sorted(runs) if k.startswith("S")]
    light_rows = [runs[k] for k in sorted(runs) if k.startswith("L")]
    if BASELINE_ID in runs:
        baseline = dict(runs[BASELINE_ID])
        baseline["id"] = f"{BASELINE_ID} (baseline)"
        light_rows = [baseline] + light_rows
    return ([{c: r.get(c, "") for c in BOARD_SIZE_COLUMNS} for r in size_rows],
            [{c: r.get(c, "") for c in LIGHTING_COLUMNS} for r in light_rows])


def write_csv(path, rows, columns):
    with Path(path).open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns)
        w.writeheader()
        w.writerows(rows)


def markdown(rows, columns):
    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for r in rows:
        lines.append("| " + " | ".join(str(r.get(c, "")) for c in columns) + " |")
    return "\n".join(lines)


# --------------------------------------------------------------------------
def _tile(path, height):
    img = cv2.imread(str(path)) if path else None
    if img is None:
        img = np.full((height, height * 4 // 3, 3), 60, np.uint8)
        cv2.putText(img, "no image", (10, height // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (255, 255, 255), 2)
    return cv2.resize(img, (int(img.shape[1] * height / img.shape[0]), height))


def contact_sheet(runs, ids, labels, path, height=240):
    """One row per run: label | end-of-game 3D view | last wrist frame of A |
    the board in the shared workspace."""
    lines = []
    for run_id, label in zip(ids, labels):
        folder = runs[run_id]["folder"]
        a_frames = [p for p in frames(folder) if "_A" in p.name]
        ws_map = Path(folder) / "workspace.png"
        tiles = [_tile(end_image(folder), height), _tile(a_frames[-1] if a_frames else None, height),
                 _tile(ws_map if ws_map.exists() else None, height)]
        text = np.full((height, 260, 3), 255, np.uint8)
        for k, line in enumerate(label.split("\n")):
            cv2.putText(text, line, (10, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 0), 2)
        lines.append(np.hstack([text] + tiles))
    if not lines:
        return False
    width = max(l.shape[1] for l in lines)
    lines = [np.pad(l, ((0, 4), (0, width - l.shape[1]), (0, 0)), constant_values=255)
             for l in lines]
    cv2.imwrite(str(path), np.vstack(lines))
    return True


# --------------------------------------------------------------------------
# RESULTS.md: one section per run, for the report
POSITIONS = {
    "center": "midway between the two robots (and their cameras)",
    "corner": "corner of the largest rectangle inside the shared workspace, on A's (red) side, to A's left",
    "left": "as far left as the board fits inside the shared workspace",
    "tip_center": "centre on the left tip of the shared workspace (out of bounds)",
    "tip_quarter": "a quarter of the board's width past the left tip (out of bounds)",
    "front_A_quarter": "in front of A, a quarter of the board's depth past the workspace edge (out of bounds)",
}
LIGHTS = {
    "level_1.00": "normal light (baseline)",
    "level_0.00": "main light off; only the background light remains",
    "level_8.00": "8 times the normal light",
    "cool": "bluish light, colour (0.4, 0.6, 1.0)",
    "warm": "orange light, colour (1.0, 0.6, 0.3)",
    "red": "pure red light",
    "green": "pure green light",
    "blue": "pure blue light",
    "angle_60_shadows": "light 60 degrees from straight down, with shadows",
    "shadows": "light straight down, with shadows (the arm's shadow falls on the board)",
}


def _rel(path, base):
    return Path(path).relative_to(base).as_posix() if path else None


def _images(run, base):
    """Markdown for the run's pictures: position map, end of game, A's last view."""
    folder = Path(run["folder"])
    a_frames = [p for p in frames(folder) if "_A" in p.name]
    pics = [("Board position in the shared workspace", folder / "workspace.png"),
            ("End of the game (3D view)", end_image(folder)),
            ("A's wrist camera, last look", a_frames[-1] if a_frames else None)]
    lines = []
    for caption, path in pics:
        if path and Path(path).exists():
            lines.append(f"**{caption}**\n\n<img src=\"{_rel(path, base)}\" width=\"60%\">\n")
    return "\n".join(lines)


def _result_lines(run):
    lines = []
    if run.get("looks"):
        lines.append(f"- Camera found the board in {run['found_n']}/{run['looks']} looks.")
        if run.get("center_err_mean_mm") != "":
            lines.append(f"- Board estimate: centre error {run['center_err_mean_mm']} mm on average "
                         f"(max {run['center_err_max_mm']} mm); size error {run['size_err_mean_mm']} mm "
                         f"({run['size_err_pct']} % of the board).")
        if run.get("marks_checked"):
            lines.append(f"- Marks read correctly in {run['marks_ok_n']}/{run['marks_checked']} looks"
                         + (f"; {run['misread_cells']} misread cell(s) in total." if run.get("misread_cells") else "."))
        if run.get("edge_strength_mean") != "":
            lines.append(f"- Image brightness (mean gray) {run['image_gray']}; edge strength {run['edge_strength_mean']}.")
    game = [f"{k.replace('_', ' ')}: {run[k]}" for k in ("completed", "winner", "move_log_result", "marks_complete")
            if run.get(k)]
    if game:
        lines.append("- Game: " + "; ".join(game) + ".")
    if run.get("notes"):
        lines.append(f"- Observed: {run['notes']}")
    return "\n".join(lines)


def _section(run, base, heading):
    x, y = run["center_xy"] if run.get("center_xy") else ("?", "?")
    pos = run.get("position", "")
    light = run.get("lighting_condition", "")
    table = ["| | |", "|---|---|",
             f"| Board size | {run.get('board_size_m')} m |",
             f"| Position | `{pos}`: {POSITIONS.get(pos, '')} |" if pos else "",
             f"| Board centre (world x, y) | ({x:+.3f}, {y:.3f}) m |" if run.get("center_xy") else "",
             f"| Lighting | `{light}`: {LIGHTS.get(light, '')} |"]
    return "\n".join([f"### {heading}", "", *[t for t in table if t], "",
                      "**Result**", "", _result_lines(run), "", _images(run, base)])


def write_report(runs, results_dir):
    """RESULTS.md next to the run folders: the two experiments, one section per run."""
    base = Path(results_dir)
    out = ["# Experiment results", "",
           "Generated by `experiment/summarize_results.py` from the run folders and "
           "`results.csv` (the runner's notes). Design and hypotheses: SPEC.md section 6.", ""]
    size_ids = [k for k in sorted(runs) if k.startswith("S")]
    light_ids = [k for k in sorted(runs) if k.startswith("L")]
    out += ["## Experiment 1: board size and position", "",
            "Three board sizes (0.31 m, the largest the wrist camera sees whole; 0.21 m; 0.10 m), "
            "each at two positions. All with normal light and `trust_camera` (the robots play from "
            "the board the camera sees).", ""]
    out += [_section(runs[k], base, f"{k}: {runs[k].get('board_size_m')} m board, "
                     f"{runs[k].get('position', '')}") for k in size_ids] or ["(no runs yet)"]
    out += ["", "## Experiment 2: lighting", "",
            "A 0.21 m board midway between the robots under different light. "
            f"{BASELINE_ID} is the normal-light baseline.", ""]
    out += [_section(runs[k], base, f"{k}: {runs[k].get('lighting_condition', '')}")
            for k in light_ids] or ["(no runs yet)"]
    (base / "RESULTS.md").write_text("\n\n".join(out).replace("\n\n\n\n", "\n\n") + "\n")


def main(results_dir=RESULTS_DIR):
    results_dir = Path(results_dir)
    runs = collect(results_dir)
    size_rows, light_rows = experiment_tables(runs)

    print("## Experiment 1: board size x position\n")
    print(markdown(size_rows, BOARD_SIZE_COLUMNS) if size_rows else "(no S runs)")
    print("\n## Experiment 2: lighting\n")
    print(markdown(light_rows, LIGHTING_COLUMNS) if light_rows else "(no L runs)")

    write_csv(results_dir / "summary_board_size.csv", size_rows, BOARD_SIZE_COLUMNS)
    write_csv(results_dir / "summary_lighting.csv", light_rows, LIGHTING_COLUMNS)
    contact_sheet(runs, [r["id"] for r in size_rows],
                  [f"{r['id']}\n{r['board_size_m']} m\n{r['position']}" for r in size_rows],
                  results_dir / "sheet_board_size.png")
    light_ids = [r["id"].split()[0] for r in light_rows]
    contact_sheet(runs, light_ids,
                  [f"{r['id']}\n{r['lighting_condition']}" for r in light_rows],
                  results_dir / "sheet_lighting.png")
    write_report(runs, results_dir)
    print(f"\nwrote summary_*.csv, sheet_*.png and RESULTS.md in {results_dir}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else RESULTS_DIR)

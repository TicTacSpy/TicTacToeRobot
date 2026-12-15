"""Build the experiment results for the itch.io page: one HTML page to open
in a browser, copy (Cmd+A, Cmd+C) and paste into the itch.io description
editor, and one numbered JPG per picture to upload where the page says.

Each run gets ONE picture: its board in the shared workspace, the end of
the game (3D view) and A's last wrist-camera look, side by side.

    .venv/bin/python -m controllers.ur5e_controller.experiment.itch_page [results_dir]

reads the run folders and results.csv (as summarize_results.py does) and
writes experiments/itch/itch_page.html and experiments/itch/NN_*.jpg.
"""

import html
import re
import sys
from pathlib import Path

import cv2
import numpy as np

from controllers.ur5e_controller.experiment import summarize_results as sr
from controllers.ur5e_controller.experiment import workspace

ROOT = Path(__file__).resolve().parents[3]
OUT_DIR = ROOT / "experiments" / "itch"
WIDTH = 1200            # px, uploaded pictures
JPG_QUALITY = 85

POSITION_TEXT = {
    "center": "centre (midway between the robots)",
    "corner": "corner (A's side of the shared workspace, to A's left)",
}

EXP1_INTRO = (
    "Our first experiment resized the board and moved it. It tested whether the robots' "
    "perception could correctly assess the size and location of the board and its free "
    "spaces, and it tested our inverse kinematics at different locations. Each robot can "
    "only draw where its pen reaches straight down; the board must lie where both reach "
    "(the purple area below). We used three sizes: 0.31 m (the largest board the wrist "
    "camera sees whole), 0.21 m and 0.10 m. Each was put in the centre between the robots "
    "and in a corner of the shared area, on the red robot's (A's) side. The robots played "
    "from what their cameras saw."
)
EXP1_FINDINGS = [
    "<b>Location matters more than size.</b> In the centre, every board size was drawn well. "
    "In the corner, the blue robot (B) failed to draw in the cells farthest from it, at the edge "
    "of its reach: one broken O at 0.21 m and 0.31 m, and almost no blue ink at 0.10 m, where the "
    "whole board lies near B's limit.",
    "<b>The camera located the board within a millimetre</b> in every look (centre error below "
    "0.8 mm). The size estimate was best for the 0.21 m board (0.1-0.2 % error) and worse for the "
    "smallest and largest boards (about 0.7-1 %), because the pixel correction was calibrated on "
    "a 0.24 m board.",
    "<b>Reading the marks:</b> the camera misread one cell, the O that B drew as a single dot at "
    "0.21 m in the corner. On the 0.10 m board even a dot fills enough of a cell to count as an O, "
    "so a correct reading does not mean the mark was drawn well.",
]

# Public wording per run (results.csv notes are written for us, not for readers).
RESULT_TEXT = {
    "S01": "Both robots drew all their marks cleanly.",
    "S02": ("The blue robot's (B's) Os got fainter toward the corner of the board farthest from B: "
            "the centre O was only half drawn and the O in the bottom-left cell (as seen by A) was a "
            "single dot. The camera missed that dot once and saw the cell as empty; because the robots "
            "play from what the camera sees, this misreading went into the game."),
    "S03": ("Both robots drew all their marks cleanly. The camera estimated the board 1-3 mm too "
            "small in every look."),
    "S04": ("As in S02, B's O in the cell farthest from B (bottom left, as seen by A) came out as "
            "broken dashes, while its Os near B were complete. The camera still read every board "
            "correctly."),
    "S05": "The marks were crowded on the small board but clear, and every reading was correct.",
    "S06": ("B's marks were almost not drawn at all: both of its Os were a single blue dot, while A's "
            "Xs were complete. The camera still counted the dots as Os, because on a 0.10 m board a "
            "dot covers more than 2 % of a cell. The whole board lies near the edge of B's reach."),
}
BLUE_MARKS = {"S06": "almost none (dots)"}


# --------------------------------------------------------------------------
def _fit_height(img, height):
    return cv2.resize(img, (int(img.shape[1] * height / img.shape[0]), height),
                      interpolation=cv2.INTER_AREA)


def _labelled(img, caption, height=420):
    img = _fit_height(img, height)
    bar = np.full((44, img.shape[1], 3), 255, np.uint8)
    cv2.putText(bar, caption, (8, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (40, 40, 40), 2)
    return np.vstack([img, bar])


def panel(run, title, path):
    """One JPG for a run: title, then position map | end of game | A's last look."""
    folder = Path(run["folder"])
    a_frames = [p for p in sr.frames(folder) if "_A" in p.name]
    parts = [("Board position", folder / "workspace.png"),
             ("End of the game", sr.end_image(folder)),
             ("A's camera, last look", a_frames[-1] if a_frames else None)]
    tiles = []
    for caption, src in parts:
        img = cv2.imread(str(src)) if src and Path(src).exists() else None
        if img is not None:
            tiles.append(_labelled(img, caption))
    gap = np.full((tiles[0].shape[0], 12, 3), 255, np.uint8)
    row = tiles[0]
    for t in tiles[1:]:
        row = np.hstack([row, gap, t])
    head = np.full((64, row.shape[1], 3), 255, np.uint8)
    cv2.putText(head, title, (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 0), 3)
    out = np.vstack([head, row])
    out = cv2.resize(out, (WIDTH, int(out.shape[0] * WIDTH / out.shape[1])),
                     interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(path), out, [cv2.IMWRITE_JPEG_QUALITY, JPG_QUALITY])


def overview(runs, ids, path):
    """The shared workspace with every run's board outlined."""
    tmp = path.with_suffix(".png")
    boards = [(runs[k]["center_xy"], float(runs[k]["board_size_m"])) for k in ids
              if runs[k].get("center_xy")]
    workspace.draw(workspace.load(), tmp, boards,
                   title="Shared workspace (purple) and the six boards")
    img = cv2.imread(str(tmp))
    tmp.unlink()
    img = cv2.resize(img, (WIDTH, int(img.shape[0] * WIDTH / img.shape[1])),
                     interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, JPG_QUALITY])


# --------------------------------------------------------------------------
def _clean_note(note):
    """The runner's note without the 'Runner:' prefix."""
    note = re.sub(r"^\s*Runner:\s*", "", note or "").strip()
    if re.match(r"^(normal, )?no problems seen", note, re.IGNORECASE):
        return "Both robots drew all their marks cleanly."
    return note


def run_text(run):
    """Two or three sentences on one run."""
    out = [f"The camera found the board in {run['found_n']} of {run['looks']} looks "
           f"(centre error {run['center_err_mean_mm']} mm on average) and read the marks "
           f"correctly in {run['marks_ok_n']} of {run['marks_checked']}."]
    note = RESULT_TEXT.get(run["id"]) or _clean_note(run.get("notes"))
    if note:
        out.append(note)
    return " ".join(out)


def placeholder(name):
    return (f'<p style="border:2px dashed #c00;padding:8px;color:#c00;font-weight:bold">'
            f'[ Upload picture here: {html.escape(name)} ]</p>')


def build(results_dir=sr.RESULTS_DIR, out_dir=OUT_DIR):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    runs = sr.collect(results_dir)
    size_ids = [k for k in sorted(runs) if k.startswith("S")]

    pics = []
    body = ["<h2>Experiment 1: Board size and position</h2>",
            f"<p>{html.escape(EXP1_INTRO)}</p>"]
    name = f"{len(pics) + 1:02d}_exp1_overview.jpg"
    overview(runs, size_ids, out_dir / name)
    pics.append(name)
    body.append(placeholder(name))
    body.append("<p><i>Seen from above. Red: where robot A (red marks, X) can draw; blue: where "
                "robot B (blue marks, O) can draw; purple: where both can; black squares: the pen "
                "holders; green: the six boards we tested.</i></p>")

    # summary table
    body.append("<table border=\"1\" cellpadding=\"4\" cellspacing=\"0\">"
                "<tr><th>Run</th><th>Board</th><th>Position</th><th>Board found</th>"
                "<th>Marks read correctly</th><th>Blue robot's marks</th></tr>")
    for k in size_ids:
        r = runs[k]
        drawn = BLUE_MARKS.get(k) or {"some_broken": "partly broken", "all": "complete",
                                      "none": "none drawn"}.get(r.get("marks_complete", ""), "complete")
        body.append(f"<tr><td>{k}</td><td>{float(r['board_size_m']):.2f} m</td>"
                    f"<td>{r.get('position', '')}</td><td>{r['found_n']}/{r['looks']}</td>"
                    f"<td>{r['marks_ok_n']}/{r['marks_checked']}</td><td>{drawn}</td></tr>")
    body.append("</table>")

    for k in size_ids:
        r = runs[k]
        x, y = r["center_xy"]
        size = float(r["board_size_m"])
        body.append(f"<h3>{k}: {size:.2f} m board, {r.get('position', '')}</h3>")
        body.append(f"<p><b>Setup:</b> {size:.2f} m board (cells {size / 3 * 100:.1f} cm), "
                    f"{html.escape(POSITION_TEXT.get(r.get('position', ''), r.get('position', '')))}, "
                    f"centre at x = {x:+.3f} m, y = {y:.3f} m; normal light.</p>")
        body.append(f"<p><b>Result:</b> {html.escape(run_text(r))}</p>")
        name = f"{len(pics) + 1:02d}_exp1_{k}.jpg"
        panel(r, f"{k}: {size:.2f} m board, {r.get('position', '')}", out_dir / name)
        pics.append(name)
        body.append(placeholder(name))

    body.append("<h3>What we found</h3><ul>")
    body += [f"<li>{f}</li>" for f in EXP1_FINDINGS]
    body.append("</ul>")

    page = ("<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
            "<title>TicTacToe Robot: experiment results</title></head>"
            "<body style=\"font-family:sans-serif;max-width:900px;margin:auto\">"
            "<p style=\"background:#ffd;padding:8px\"><i>How to use: select everything below the "
            "line (Cmd+A selects this note too; delete it after pasting), copy, and paste into the "
            "itch.io description. Then replace each red box with the picture of the same name "
            "(insert image in the itch.io editor).</i></p><hr>"
            + "\n".join(body) + "</body></html>")
    (out_dir / "itch_page.html").write_text(page, encoding="utf-8")
    return out_dir, pics


if __name__ == "__main__":
    out, pics = build(sys.argv[1] if len(sys.argv) > 1 else sr.RESULTS_DIR)
    print(f"wrote {out / 'itch_page.html'} and {len(pics)} pictures:")
    for p in pics:
        print(f"  {p}  ({(out / p).stat().st_size // 1024} KB)")

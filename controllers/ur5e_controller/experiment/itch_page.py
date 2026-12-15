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

EXP2_INTRO = (
    "Our second experiment changed the lighting. It tested the robots' ability to perceive the "
    "board and the state of the game, in particular to tell the red and blue marks apart, under "
    "different light. Every run used the 0.21 m board in the centre, and run S01 from experiment 1 "
    "(normal light) is the baseline. We changed one thing per run: the main light switched off, "
    "the main light eight times brighter, a bluish light, a pure red light, and shadows switched "
    "on. A dim light from the sky stays on in every run. As before, the robots played from what "
    "their cameras saw."
)
LIGHT_TEXT = {
    "level_1.00": "normal light",
    "level_0.00": "main light off",
    "level_8.00": "main light 8x brighter",
    "cool": "bluish light",
    "red": "pure red light",
    "shadows": "shadows on (light straight down)",
}
GAME_SHORT = {
    "S01": "normal",
    "L01": "normal",
    "L02": "normal",
    "L03": "normal (red won in 5 moves)",
    "L04": "false win for red at once; no marks drawn",
    "L05": "normal; one look missed the board",
}
EXP2_RESULT_TEXT = {
    "L01": ("With the main light off, the camera image was about half as bright as normal (mean "
            "gray 63 instead of 140); the dim sky light kept it from going black. The board's "
            "outline was weaker but still clear, and every mark was read correctly."),
    "L02": ("With the main light eight times stronger, the image was heavily over-exposed: about "
            "three quarters of the pixels were pure white, and the white board blended into the "
            "bright table. The black grid lines stayed dark, so the board was still found every "
            "time, and the paler red and blue marks were still read correctly."),
    "L03": ("Under bluish light the white board looked light blue. We expected the blue Os to "
            "blend into it, but they stayed a much deeper blue than the board, and every mark was "
            "read correctly. The red robot won after five moves (top row)."),
    "L04": ("Under pure red light the white board looked pink, and the camera's test for red ink "
            "(a strongly coloured red pixel) matched the whole board. On its very first look, "
            "robot A read the empty board as nine Xs. Because the robots play from what the camera "
            "sees, the game ended at once with a false win for red, and neither robot drew a single "
            "mark. The board itself was still located to within half a millimetre: the failure is "
            "in telling the ink from the board, not in finding the board."),
    "L05": ("With shadows on, the arm's shadow fell across the lower-right corner of the board in "
            "every look and cut through the board's outline. Once (robot B, before move 3) the "
            "camera did not find the board at all; a second look did. The board size was "
            "underestimated by 1.5 mm on average, about four times the error in normal light. The "
            "red X and blue O inside the shadow were darker but still read correctly. (We first "
            "tried light at 60 degrees from vertical, but then the shadows fell beside the board, "
            "so we used light from straight above.)"),
}
# The camera picture that shows a run best, when it is not B's last look.
KEY_FRAME = {"L05": ("move3_B_try1.png", "B's camera, board not found")}
A_CAPTION = {"L04": "A's camera: empty board read as 9 Xs"}
EXP2_FINDINGS = [
    "<b>The colour of the light mattered most.</b> Red light made the whole white board look like "
    "red ink, and the game ended with a false win before anything was drawn. Bluish light did not "
    "cause the matching problem for the blue marks, because the blue ink stayed far more strongly "
    "coloured than the tinted board.",
    "<b>Shadows came second.</b> A shadow edge across the board's outline made the camera miss "
    "the board once and quadrupled the size error, although the marks in the shadow were still "
    "read.",
    "<b>Brightness alone did little.</b> From the main light off to eight times brighter, the "
    "board was found and every mark read, because black lines on a white board keep their contrast "
    "when everything gets darker or brighter. Our darkest run was not fully dark: the sky light "
    "stays on.",
    "<b>Light never changed the drawing.</b> The pen's ink depends only on where the pen touches "
    "the board, so every robot drew normally; drawing problems came from the board's position "
    "(experiment 1), not from the light.",
]


# --------------------------------------------------------------------------
def _fit_height(img, height):
    return cv2.resize(img, (int(img.shape[1] * height / img.shape[0]), height),
                      interpolation=cv2.INTER_AREA)


def _labelled(img, caption, height=420):
    img = _fit_height(img, height)
    bar = np.full((44, img.shape[1], 3), 255, np.uint8)
    cv2.putText(bar, caption, (8, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (40, 40, 40), 2)
    return np.vstack([img, bar])


def _last(folder, robot):
    shots = [p for p in sr.frames(folder) if f"_{robot}" in p.name and "_try" not in p.name]
    return shots[-1] if shots else None


def panel(run, title, path, parts=None):
    """One JPG for a run: title, then the pictures side by side (by default
    position map | end of game | A's last look)."""
    folder = Path(run["folder"])
    if parts is None:
        parts = [("Board position", folder / "workspace.png"),
                 ("End of the game", sr.end_image(folder)),
                 ("A's camera, last look", _last(folder, "A"))]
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


def light_grid(runs, ids, path, cols=3):
    """A's first look (the empty board) under every light, in a grid."""
    tiles = []
    for k in ids:
        first = sorted(Path(runs[k]["folder"]).glob("move0_A*.png"))
        img = cv2.imread(str(first[0])) if first else None
        if img is not None:
            light = LIGHT_TEXT.get(runs[k]["lighting_condition"], runs[k]["lighting_condition"])
            tiles.append(_labelled(img, f"{k}: {light}", height=360))
    blank = np.full_like(tiles[0], 255)
    tiles += [blank] * (-len(tiles) % cols)
    gap_v = np.full((tiles[0].shape[0], 12, 3), 255, np.uint8)
    rows = []
    for i in range(0, len(tiles), cols):
        row = tiles[i]
        for t in tiles[i + 1:i + cols]:
            row = np.hstack([row, gap_v, t])
        rows.append(row)
    gap_h = np.full((12, rows[0].shape[1], 3), 255, np.uint8)
    out = rows[0]
    for r in rows[1:]:
        out = np.vstack([out, gap_h, r])
    out = cv2.resize(out, (WIDTH, int(out.shape[0] * WIDTH / out.shape[1])),
                     interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(path), out, [cv2.IMWRITE_JPEG_QUALITY, JPG_QUALITY])


# --------------------------------------------------------------------------
def _clean_note(note):
    """The runner's note without the 'Runner:' prefix."""
    note = re.sub(r"^\s*Runner:\s*", "", note or "").strip()
    if re.match(r"^(normal, )?no problems seen", note, re.IGNORECASE):
        return "Both robots drew all their marks cleanly."
    return note


def run_text(run, texts=RESULT_TEXT):
    """Two or three sentences on one run."""
    out = [f"The camera found the board in {run['found_n']} of {run['looks']} looks "
           f"(centre error {run['center_err_mean_mm']} mm on average) and read the marks "
           f"correctly in {run['marks_ok_n']} of {run['marks_checked']}."]
    note = texts.get(run["id"]) or _clean_note(run.get("notes"))
    if note:
        out.append(note)
    return " ".join(out)


def placeholder(name):
    return (f'<p style="border:2px dashed #c00;padding:8px;color:#c00;font-weight:bold">'
            f'[ Upload picture here: {html.escape(name)} ]</p>')


def exp2_section(runs, ids, out_dir, pics):
    """Experiment 2 (lighting): intro, light grid, table, one part per run, findings.
    `ids` starts with the baseline S01 when it exists. Appends picture names to `pics`."""
    body = ["<h2>Experiment 2: Lighting</h2>", f"<p>{html.escape(EXP2_INTRO)}</p>"]
    name = f"{len(pics) + 1:02d}_exp2_overview.jpg"
    light_grid(runs, ids, out_dir / name)
    pics.append(name)
    body.append(placeholder(name))
    body.append("<p><i>Robot A's first look at the empty board under each light, as its wrist "
                "camera saw it. The dark shape on the right is A's gripper holding its pen.</i></p>")

    body.append("<table border=\"1\" cellpadding=\"4\" cellspacing=\"0\">"
                "<tr><th>Run</th><th>Light</th><th>Image brightness (0-255)</th>"
                "<th>Board found</th><th>Marks read correctly</th><th>Game</th></tr>")
    for k in ids:
        r = runs[k]
        light = LIGHT_TEXT.get(r["lighting_condition"], r["lighting_condition"])
        run_name = f"{k} (baseline)" if k.startswith("S") else k
        body.append(f"<tr><td>{run_name}</td><td>{html.escape(light)}</td>"
                    f"<td>{r['image_gray']:.0f}</td><td>{r['found_n']}/{r['looks']}</td>"
                    f"<td>{r['marks_ok_n']}/{r['marks_checked']}</td>"
                    f"<td>{html.escape(GAME_SHORT.get(k, ''))}</td></tr>")
    body.append("</table>")

    for k in [k for k in ids if k.startswith("L")]:
        r = runs[k]
        folder = Path(r["folder"])
        light = LIGHT_TEXT.get(r["lighting_condition"], r["lighting_condition"])
        body.append(f"<h3>{k}: {html.escape(light)}</h3>")
        body.append(f"<p><b>Setup:</b> {float(r['board_size_m']):.2f} m board in the centre; "
                    f"{html.escape(light)}.</p>")
        body.append(f"<p><b>Result:</b> {html.escape(run_text(r, EXP2_RESULT_TEXT))}</p>")
        third = KEY_FRAME.get(k)
        third = ((third[1], folder / third[0]) if third
                 else ("B's camera, last look", _last(folder, "B")))
        parts = [("End of the game", sr.end_image(folder)),
                 (A_CAPTION.get(k, "A's camera, last look"), _last(folder, "A")), third]
        name = f"{len(pics) + 1:02d}_exp2_{k}.jpg"
        panel(r, f"{k}: {light}", out_dir / name, parts)
        pics.append(name)
        body.append(placeholder(name))

    body.append("<h3>What we found</h3><ul>")
    body += [f"<li>{f}</li>" for f in EXP2_FINDINGS]
    body.append("</ul>")
    return body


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

    light_ids = [k for k in sorted(runs) if k.startswith("L")]
    if light_ids:
        body += exp2_section(runs, ["S01"] + light_ids if "S01" in runs else light_ids,
                             out_dir, pics)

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

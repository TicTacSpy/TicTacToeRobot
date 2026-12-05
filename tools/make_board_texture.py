"""Generate the tic-tac-toe board texture: white with a black 3x3 grid.

The grid includes the outer border, so perception can find the board as the
largest square contour (SPEC V3). The texture is stretched over the whole
board Plane, so one image works for every board size; cell (r, c) spans
exactly one third of the board in each direction.

Usage (from the repo root):
    .venv/bin/python3 tools/make_board_texture.py
    .venv/bin/python3 tools/make_board_texture.py --px 1024 --line-mm 3 --board-mm 240
"""

import argparse
from pathlib import Path

import cv2
import numpy as np

DEFAULT_OUT = Path(__file__).resolve().parent.parent / "worlds" / "textures" / "board_grid.png"


def make_board(px, line_px):
    img = np.full((px, px, 3), 255, np.uint8)
    for k in range(4):                      # lines at 0, 1/3, 2/3, 1 of the board
        center = round(k * px / 3)
        # Inner lines are centred on the third; the two border lines are drawn
        # fully inside the image so they are not cut in half at the edge.
        lo = min(max(center - line_px // 2, 0), px - line_px)
        hi = lo + line_px
        img[lo:hi, :] = 0                   # horizontal line
        img[:, lo:hi] = 0                   # vertical line
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--px", type=int, default=1024,
                    help="texture resolution (square); the Pen paints into these pixels")
    ap.add_argument("--line-mm", type=float, default=3.0,
                    help="grid line width in mm, on a board of --board-mm")
    ap.add_argument("--board-mm", type=float, default=240.0,
                    help="board side used to convert --line-mm to pixels")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()

    line_px = max(1, round(args.line_mm / args.board_mm * args.px))
    img = make_board(args.px, line_px)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(args.out), img)
    print(f"wrote {args.out} ({args.px}x{args.px}, line {line_px} px "
          f"= {args.line_mm} mm on a {args.board_mm:.0f} mm board)")


if __name__ == "__main__":
    main()

# TicTacToeRobot
A pair of Webots robots playing tic tac toe.

## Exporting the board animation

Use Webots' **Share... > Record and export animation** workflow. The HTML
animation export includes the board's `board_grid.png` texture along with its
`.w3d`, `.json`, and `.css` companion files. Keep the complete export together;
moving or sharing only the `.html` file can leave the board texture unavailable.

If the texture does not appear when opening the HTML file directly, serve the
export directory over HTTP instead. From that directory, run:

```powershell
python -m http.server 8000
```

Then open `http://localhost:8000/<animation-name>.html` in a browser. Webots'
HTML animation export does not record changes made by the `Pen` device, so
runtime pen marks are not preserved in the exported animation. The controller
records actual pen/board contact points in `output/pen_trace_A.jsonl` and
`output/pen_trace_B.jsonl`. To add those marks only to an HTML export, run the
simulation with the updated controller, export the animation, extract the
export ZIP, then run:

```powershell
python tools\add_animation_pen_marks.py "C:\path\to\export\index.html"
```

The script creates a neighboring `*_with_marks` folder containing a copy of
the export with timed 3D mark geometry added to its `.w3d` and `.json` files.
The Webots world and live simulation are unchanged. Re-exporting alone does
not include the custom marks; run the script again on each new export.

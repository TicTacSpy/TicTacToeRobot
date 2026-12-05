# P1 World & Systems — handoff notes for P2 / P3

2026-12-05 · Runyu Zhang

## Status

All P1 MVP tasks are done and merged into `dev` (PR #6): two arms take turns drawing red and blue marks in the right cells of a textured board. Only W6 (a controllable light for Experiment 2) is left.

| Task | Status | What you get |
| --- | --- | --- |
| W1 Board | Done | `TicTacToeBoard` PROTO with a 3x3 grid texture and one `size` field |
| W2 Pen | Done | Red pen on A, drawing verified, tip calibrated to ~1 mm |
| W3 Robot B | Done | `UR5e_B` with a blue pen, same controller as A |
| W4 Frames | Done | `frames.py`: world/base transforms and cell centres, 12 unit tests |
| W5 Turns | Done | Emitter/Receiver on channel 1, `turns.py`, a working turn-taking test |
| W6 Light | Open | Crate and cubes removed; controllable light not added yet |
| W7 .gitignore | Done | venv, caches, per-machine `runtime.ini`, Webots UI files ignored |

The current world runs both arms in `turn_test` mode: A draws in (2,0), B in (0,0), A (1,1), B (2,2), A (0,2), then B sends `OVER draw` and both stop (about 40 s of sim time).

## Setup after pulling dev

Each machine needs its own `runtime.ini`, because it holds an absolute Python path and is not committed.

1. `git pull` on `dev`. Webots UI files (`worlds/.*.wbproj`, `worlds/.*.jpg`) are no longer tracked, so git deletes your local copies; Webots regenerates them on the next open.
2. Create the venv from the repo root: `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt` (numpy, scipy, opencv-python).
3. Create `controllers/ur5e_controller/runtime.ini` with these two lines:
   ```
   [python]
   COMMAND = /absolute/path/to/TicTacToeRobot/.venv/bin/python3
   ```
4. In Webots, open `worlds/TicTacToeRobot.wbt`, or use File > Reload World if it is already open. Do not save in Webots before reloading: it overwrites the file with the old in-memory copy.
5. Optional: run the unit tests with `.venv/bin/python3 -m unittest discover tests -v` (19 tests, no Webots needed).

When it works, the console shows `Starting controller: .../.venv/bin/python3` and every line starts with `[UR5e_A]` or `[UR5e_B]`.

## World layout

The two arms face each other across a 0.24 m board centred at world (-0.1, 2.75, 0.701); the table top is at z = 0.70.

| Object | Name / DEF | Pose (world) | Notes |
| --- | --- | --- | --- |
| Arm A (X) | `UR5e_A` | (0, 2.2, 0.7), yaw +90 deg | Red pen, `supervisor TRUE` |
| Arm B (O) | `UR5e_B` | (0, 3.3, 0.7), yaw -90 deg | Blue pen, `supervisor TRUE`; shoulder pan starts at +0.75 rad so it begins off to the side |
| Board | `DEF BOARD TicTacToeBoard` | centre (-0.1, 2.75, 0.701) | `size 0.24` m, cells 0.08 m; white with a black 3x3 grid and outer border, 3 mm lines |
| Pen | device `"pen"` | in toolSlot | Tilted 20 deg toward the camera; tip ~0.178 m from the flange |
| Wrist camera | device `"wrist_camera"` | toolSlot (-0.05, 0, 0) | 640x480, 60 deg FOV, looks along the tool axis |
| Radio | devices `"emitter"`, `"receiver"` | in toolSlot | Channel 1, infinite range |

The HW4 crate and cubes are gone. There are no Light nodes yet: all lighting comes from the `TexturedBackground` (image-based lighting).

## Board cell convention

Use one convention everywhere: `board[r][c]` from perception, `(r, c)` from game logic, and `DONE A r c` messages. Seen from above with A at the bottom and B at the top, it reads like a matrix:

| UR5e_B side (world +y) | col 0 (world -x) | col 1 | col 2 (world +x) |
| --- | --- | --- | --- |
| row 0, nearest B | (0,0) | (0,1) | (0,2) |
| row 1 | (1,0) | (1,1) | (1,2) |
| row 2, nearest A | (2,0) | (2,1) | (2,2) |

Arm A sits below row 2. Each arm's camera sees this grid from its own side, so B's image is rotated 180 deg: convert through world coordinates with `frames.py`, never by image up/down/left/right. The same convention is drawn at the top of `controllers/ur5e_controller/frames.py`.

## Controller structure

Both arms run the same `ur5e_controller.py`; the robot's `controllerArgs` picks a behaviour object, and `robot.getName()` says which arm it is.

| `controllerArgs` | Behaviour | File |
| --- | --- | --- |
| `["pen_test"]` | Draws one 10 cm line in the row nearest the arm | `pen_test.py` |
| `["turn_test"]` (current world) | Arms take turns drawing dashes in cells | `turn_test.py` |
| none | HW4 pick-and-place | `your_code_here.py` |

A behaviour object needs `getRobotCommand(tt, current_q, img)` returning 6 joint angles plus the gripper flag, as before. The controller also uses these optional attributes:

- `pen_down` (bool): the controller calls `pen.write()` when it changes.
- `measured_q`: set by the controller every step to the real joint angles from the sensors (the commanded angles run a few mm ahead).
- `calibrate(tip_offset, board_centre)`: called once after the first step with the pen tip offset and the board centre in this arm's base frame.
- `tip_from_flange(q)`: if present, the controller prints the FK tip next to the Supervisor tip at every pen down/up.

Startup order: first step, read real joint angles, sync `frames` from the Supervisor (base pose, board pose and size), calibrate the pen, then the main loop. To add the real game (M4), add a branch such as `elif MODE == "game":` next to `turn_test` and set both arms' `controllerArgs` to `["game"]`. `TurnTest` is a working template: it builds a `TurnLink`, reuses `PenTest` motion, and sends `DONE` from `_on_finished()`.

## frames.py and turns.py

Both modules live in `controllers/ur5e_controller/` and have unit tests in `tests/`.

**frames.py** (robot names `"UR5e_A"` / `"UR5e_B"`, or `"A"` / `"B"`):

| Function | Returns |
| --- | --- |
| `world_to_base(p, name)` | World point in that arm's base frame (the frame FK/IK use) |
| `base_to_world(p, name)` | Base-frame point in world coordinates |
| `cell_center_world(r, c)` | Centre of cell (r, c) on the board surface, world frame |
| `cell_center_base(r, c, name)` | Same, in that arm's base frame: what IK needs |
| `cell_size()` | Current board size / 3 (0.08 m at 0.24 m) |
| `board()` / `set_board(center, size, yaw or rotation)` | Current board pose and size; the controller sets them from the Supervisor at startup |
| `board_corners_world()` | The 4 outer corners: (0,0), (0,2), (2,2), (2,0) corners |

Board centre is (0.55, 0.10, 0.001) in A's base frame and (0.55, -0.10, 0.001) in B's; both match the Supervisor.

**turns.py**: `link = TurnLink(robot, "A" or "B", timestep)`, then every step `link.poll()`.

| Member | Meaning |
| --- | --- |
| `link.my_turn` | True when this arm should move; A starts with True |
| `link.send_done(r, c)` | Sends `DONE A <row> <col>` (or `DONE B ...`) and hands the turn over |
| `link.send_over(result)` | Sends `OVER X`, `OVER O` or `OVER draw` and ends the game for both |
| `link.poll()` | Reads queued messages, returns `("DONE", who, r, c)` / `("OVER", result)` tuples, flips `my_turn` |
| `link.moves`, `link.game_over`, `link.result` | Every move seen so far, in order; end-of-game state |

An arm never receives its own messages. Unknown or malformed messages are logged and ignored.

## Drawing: what M2/M3 can reuse

`PenTest` in `pen_test.py` already draws reliably: a mark is a list of pen-tip waypoints, and it handles IK, trajectories, settling and pen up/down. Measured pen-tip error against the Supervisor is about 1 mm (x +0.8 to +1.2 mm, z -0.3 mm) on both arms, the same at every pose.

- **Waypoints**: `self.waypoints` is a list of `(tip_position_in_base_frame, pen_down)`. Each segment runs IK to `tip - R @ tip_offset` and reuses `getIkTrajectory`-style cubic joint interpolation at 0.5 rad/s.
- **Strokes**: space waypoints about 1 cm apart. Joint-space interpolation between far points bends the path, so the pen can lift or dig in.
- **Heights**: drawing height = board surface + 3 mm (`PEN_GAP`); pen-up = 4 cm higher (`LIFT`). The pen's `maxDistance` is 1 cm, so ink only lands within 1 cm.
- **Settle**: before every pen down or pen up, `PenTest` waits until the measured joints are within 1e-3 rad of the goal (2 s timeout). Without it the tip was 6.7 mm too high at pen down.
- **Orientation**: the flange z axis is kept vertical with the heading of the HW4 bird-eye pose (`BIRD_EYE_Q`); the pen itself is tilted 20 deg in the gripper.
- **Pen tip offset**: measured at startup with the Supervisor and passed to `calibrate()`; currently (0.014, 0.0006, -0.1775) m in the FK flange frame, length 0.178 m. No constant needs editing if the pen mount changes.
- **Home**: `turn_test.HOME_TIP` = tip at (0.30, 0, 0.25) in the arm's base frame, 13 cm short of the board, so the idle arm stays clear. In the offline run the two arms never came closer than 17 cm (joint origins and tips).
- **Subclassing**: override `_build_waypoints()` for the first plan, set `self.waypoints`, `idx = 0`, `goal_q = None`, `done = False` to start a new mark, and override `_on_finished()` to act when it is done. `TurnTest` does exactly this.

The HW4 starting `current_q` is no longer hard-coded: the controller reads the real joint angles after the first step.

## Camera and perception notes

Each arm perceives with its own wrist camera; the team decided not to add an overhead camera for now. From A's HW4 bird-eye pose (`BIRD_EYE_Q` in `pen_test.py`) the camera sees the whole board.

- **Intrinsics**: 640x480, horizontal FOV 1.0472 rad (60 deg), so f is about 554 px. The image the controller passes to `getRobotCommand` is BGR (converted from Webots' BGRA).
- **Camera pose**: toolSlot (-0.05, 0, 0), looking along the tool axis (straight down when the flange is vertical). FK of the arm gives the camera pose, and FK is accurate to about 1 mm.
- **Pen tip in the image**: the tilted pen tip is always at the same pixels, right of centre near the middle row (about x = 430 of 640), whatever the arm does. In the bird-eye view it covers a little of the right border, inside cell (1,2) from A's view. Mask that fixed region, or pick a viewing pose that keeps the board left of it.
- **Ink**: A draws pure red (`inkColor 1 0 0`), B pure blue (`0 0 1`), opacity 1, line width 5 mm. Ink is lit by the scene, not emissive, so the old HW4 BGR thresholds will not hold; use HSV (red wraps around H = 0).
- **Grid**: black 3 mm lines including a full outer border, so the board is the largest square contour (V3). The texture fills the whole board, so each cell is exactly size / 3.
- **B's view is rotated 180 deg**: map image cells to `(r, c)` through world coordinates and `frames.py`.
- **Cell centres in the world**: with the board pose known, `frames.cell_center_world(r, c)` gives them directly (SPEC D6 option A).

## Experiment hooks

Experiment 1 (board size) is ready to script; Experiment 2 (lighting) waits for W6.

- **Board size**: both arms are Supervisors, so a script can call `robot.getFromDef("BOARD").getField("size").setSFFloat(0.30)`. The PROTO resizes the visible board and its bounding box together, so ink still lands on every cell. Changing `size` regenerates the board, which also clears all ink.
- **Keeping frames in sync**: the controller reads the board pose and size into `frames` once at startup (`sync_frames_from_supervisor()` in `ur5e_controller.py`). If a script resizes or moves the board mid-run, call that function again, or `frames.set_board(...)`, before computing cells.
- **Ground truth**: `frames.cell_center_world(r, c)` plus the Supervisor pen-tip position give drawing error in mm; the controller already prints the tip at every pen down/up.
- **Lighting**: not controllable yet. The scene is lit only by the `TexturedBackground`; W6 will add a light whose level a script can set. Frames tuned now may look different once a light is added.
- **Texture**: `tools/make_board_texture.py` regenerates the grid (resolution and line width are arguments).

## Gotchas

- **Add to toolSlot only at the end.** The `hidden position_N_...` lines at the top of each UR5e node are indexed by Solid order. Pens, cameras, emitters and receivers are Solids; inserting one before the gripper made Webots crash on load (segfault in `restoreHiddenKinematicParameters`).
- **Use PBRAppearance for anything visible.** The world has no Light nodes, and the background's lighting only lights PBR materials; a classic `Appearance` + `Material` renders black.
- **Reload, don't save.** After editing the `.wbt` or a PROTO outside Webots, use File > Reload World. Saving in Webots first overwrites the edit; saving also strips `#` comments from the `.wbt`.
- **Logs are prefixed automatically.** The controller wraps `print()`, so every module's output starts with `[UR5e_A]` or `[UR5e_B]`. Keep using plain `print`.
- **Commanded vs real joints.** `current_q` in `getRobotCommand` is the last command, not the sensor reading; use `measured_q` when the real pose matters.
- **Starting poses differ on purpose.** B's shoulder pan starts at +0.75 rad; copying A's start pose puts both grippers 10 cm apart over the board.

## Open items for the team

- [ ] Confirm the cell convention above (row 0 nearest B, col 0 on world -x) for perception and game logic.
- [ ] Pick the viewing pose for GO_TO_VIEW for each arm (P2 + P3); B needs its own, mirrored across the board.
- [ ] Decide how perception handles the fixed pen-tip pixels: mask them or choose a view that avoids them (P2).
- [ ] W6: add a controllable light for Experiment 2 (P1, next).
- [ ] Add a `game` mode to the controller for the M4 state machine (P3).

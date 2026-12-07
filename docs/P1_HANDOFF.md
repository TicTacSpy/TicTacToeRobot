# P1 World & Systems — handoff notes for P2 / P3

2026-12-06 · Runyu Zhang (updated after W8, branch `feat/p1-pen-box`)

## Status

All P1 tasks are done, including the W8 stretch goal: each arm picks its pen out of a holder, the two arms take turns drawing red and blue marks in the right cells of a textured board, and at the end the winner raises its arm and both put their pens back. The scene light can be changed from code, and both arms have a tested viewing pose that sees all 9 cells upright in the wrist camera.

| Task | Status | What you get |
| --- | --- | --- |
| W1 Board | Done | `TicTacToeBoard` PROTO with a 3x3 grid texture and one `size` field |
| W2 Pen | Done | Red pen on A, drawing verified, tip calibrated to ~1 mm |
| W3 Robot B | Done | `UR5e_B` with a blue pen, same controller as A |
| W4 Frames | Done | `frames.py`: world/base transforms, cell centres, board heading |
| W5 Turns | Done | Emitter/Receiver on channel 1, `turns.py`, a working turn-taking test |
| W6 Light | Done | `DEF LIGHT DirectionalLight` + `lighting.py` (brightness, colour, direction, shadows), `light_test` mode |
| W7 .gitignore | Done | venv, caches, per-machine `runtime.ini`, Webots UI files, `output/` ignored |
| W8 Pen pickup | Done | Pen holders + physical pens; pickup at startup, winner raises its arm, pens put back at the end (`pen_pickup.py`, checked in Webots) |

The checked-in world runs both arms in `turn_test` mode (a scripted game that ends in a draw). `["turn_test", "x_wins"]` plays a 5-move game that A wins, to see the winner's raised arm. Edit `controllers/ur5e_controller/test_world_parameters.json` to set the board size and light condition; those settings apply to every controller mode. For a lighting run, set both robots' `controllerArgs` to `["light_test"]`; A captures `output/light_test/<condition>.png` during its second turn, then the game continues to an X win. Supported conditions are `level_0.25`, `level_0.50`, `level_1.00`, `level_1.50`, `level_2.00`, `shadows`, `warm`, `cool`, and `oblique`.

## Setup after pulling dev

Each machine needs its own `runtime.ini`, because it holds an absolute Python path and is not committed.

1. `git pull` on `dev`. Webots UI files (`worlds/.*.wbproj`, `worlds/.*.jpg`) are not tracked; Webots regenerates them on the next open.
2. Create the venv from the repo root: `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt` (numpy, scipy, opencv-python).
3. Create `controllers/ur5e_controller/runtime.ini` with these two lines:
   ```
   [python]
   COMMAND = /absolute/path/to/TicTacToeRobot/.venv/bin/python3
   ```
4. In Webots, open `worlds/TicTacToeRobot.wbt`, or use File > Reload World if it is already open. Do not save in Webots before reloading: it overwrites the file with the old in-memory copy.
5. Optional: run the unit tests with `.venv/bin/python3 -m unittest discover tests -v` (49 tests, no Webots needed).

When it works, the console shows `Starting controller: .../.venv/bin/python3` and every line starts with `[UR5e_A]` or `[UR5e_B]`.

## World layout

The two arms face each other across a 0.24 m board centred at world (-0.1, 2.75, 0.701); the table top is at z = 0.70.

| Object | Name / DEF | Pose (world) | Notes |
| --- | --- | --- | --- |
| Arm A (X) | `UR5e_A` | (0, 2.2, 0.7), yaw +90 deg | Red pen, `supervisor TRUE` |
| Arm B (O) | `UR5e_B` | (0, 3.3, 0.7), yaw -90 deg | Blue pen, `supervisor TRUE`; shoulder pan starts at +0.75 rad so it begins off to the side |
| Board | `DEF BOARD TicTacToeBoard` | centre (-0.1, 2.75, 0.701) | `size 0.24` m, cells 0.08 m; white with a black 3x3 grid and outer border, 3 mm lines |
| Table | `Table` | centre (0, 2.75), 1.4 m along world y | Centred on the board; both bases stand 15 cm inside the edge (B used to hang off it) |
| Light | `DEF LIGHT DirectionalLight` | direction (0, 0, -1) | `intensity 3`, no shadows; the variable of Experiment 2 |
| Background | `DEF BACKGROUND TexturedBackground` | — | `luminosity 0.3`, **fixed** (see Gotchas) |
| Pen holders | `DEF PEN_HOLDER_A` / `PEN_HOLDER_B` (`PenHolder` PROTO) | (0.30, 2.60, 0.70) / (-0.30, 3.05, 0.70) | Base frame (0.40, -0.30) for A and (0.25, -0.30) for B: matching lateral pickup side; B clears the 0.5 m board edge. Static cup, 10 mm floor, 14 mm inside |
| Pens | `DEF PEN_A` (red) / `PEN_B` (blue) (`PhysicalPen` PROTO) | standing in the holders | Each pen is its own small `Robot` with a `Pen` device (a Pen only draws for the robot it belongs to), ink always on (controller `pen_ink`), 20 g, `contactMaterial "pen"` (friction 1.5 with the gripper pads, set in `WorldInfo`). Origin = tip. **No pen in the toolSlot any more** |
| Wrist camera | device `"wrist_camera"` | toolSlot (-0.05, 0, 0) | 640x480, 60 deg FOV, looks along the tool axis |
| Radio | devices `"emitter"`, `"receiver"` | in toolSlot | Channel 1, infinite range |

The HW4 crate and cubes are gone.

## Board cell convention

Use one convention everywhere: `board[r][c]` from perception, `(r, c)` from game logic, and sequenced `DONE A move r c` messages. Seen from above with A at the bottom and B at the top, it reads like a matrix:

| UR5e_B side (world +y) | col 0 (world -x) | col 1 | col 2 (world +x) |
| --- | --- | --- | --- |
| row 0, nearest B | (0,0) | (0,1) | (0,2) |
| row 1 | (1,0) | (1,1) | (1,2) |
| row 2, nearest A | (2,0) | (2,1) | (2,2) |

Arm A sits below row 2. **A's wrist-camera image at the viewing pose shows the board exactly like this table** (row 0 at the top, col 0 on the left; checked in Webots with dashes in (0,1), (2,1) and (1,0)). B sees the board from the other side, so **its image is the same board rotated 180 deg** (row 2 at the top, col 2 on the left; checked in Webots with `view_test`): image cell (i, j) is board cell (2-i, 2-j). When in doubt, convert through world coordinates with `frames.py`. The same convention is drawn at the top of `controllers/ur5e_controller/frames.py`.

## Controller structure

Both arms run the same `ur5e_controller.py`; the robot's `controllerArgs` picks a behaviour object, and `robot.getName()` says which arm it is.

| `controllerArgs` | Behaviour | File |
| --- | --- | --- |
| `["pen_test"]` | Draws one 10 cm line in the row nearest the arm | `experiment/pen_test.py` |
| `["turn_test"]` | Arms take turns drawing X / O marks (scripted cells) until a win or a full board | `experiment/turn_test.py` |
| `["turn_test", "x_wins"]` | The same, with a 5-move script that A wins with row 2 | |
| `["grasp_test"]` | A, then B: pick up the pen, shake it, draw a dash; prints how far the pen moved in the hand | `experiment/grasp_test.py` |
| `["light_test"]` | Plays a short X-win game under the configured light; A photographs the board and resumes | `experiment/light_test.py` |
| `["view_test"]` | A and B each draw a dash, then each photographs the board from its view pose (`view_A.png`, `view_B.png`) | `view_test.py` |
| none | HW4 pick-and-place | `your_code_here.py` |

**Every drawing mode picks up its pen first.** `ur5e_controller` wraps `pen_test`, `turn_test`, `light_test` and `view_test` in `PickupFirst(PenPickup(...), behaviour)` from `robotics_functions/pen_pickup.py`. The behaviours themselves are unchanged:
1. Pickup, both arms at once: open → HOME → above the pen → lower slowly → close, wait 1 s → lift → HOME.
2. Measure the pen tip in the hand with the Supervisor and call `behaviour.calibrate(tip_offset, board_centre)`. Each grasp differs by a few mm (A ≈ (1.2, -0.2, -205.4) mm, B ≈ (-0.2, -0.1, -208.9) mm), so it is measured every time.
3. Hand every later step to the behaviour.
4. When `behaviour.state == "OVER"` (and it has a `link`): the winner (`MARKS[me] == link.result`) raises its arm straight up, gripper and pen pointing at the sky (in joint angles: the pose is singular for IK), holds 1.5 s and comes back. Then both arms measure the pen again (it can slide ~4 mm while pointing up), lower it into the holder until the tip is 3 mm above where it was picked up, open, and go home. In Webots the pen ended up within 0.5 mm of its start.

A behaviour object needs `getRobotCommand(tt, current_q, img)` returning 6 joint angles plus the gripper flag, as before. The controller also uses these optional attributes:

- `pen_down` (bool): only used if a world still has a Pen in the toolSlot. With the picked-up pens the ink is always on and only lands within 1 cm of the board, so lowering to `PEN_GAP` is "pen down".
- `measured_q`: set by the controller every step to the real joint angles from the sensors (the commanded angles run a few mm ahead).
- `calibrate(tip_offset, board_centre)`: called by `PickupFirst` after the pickup, with the tip offset measured in the hand and the board centre in this arm's base frame.
- `align_to_board(board_yaw)`: called at startup (before the pickup); turns the drawing/viewing heading to the board edges.
- `tip_from_flange(q)`: if present, the controller prints the FK tip next to the Supervisor tip at every pen down/up.

Startup order: first step, read real joint angles, sync `frames` from the Supervisor (base pose, board pose and size), pass the board centre, align the heading to the board, then the main loop, which starts with the pickup. To add the real game (M4), add a branch such as `elif MODE == "game":` next to `turn_test`, add `"game"` to the list of modes wrapped in `PickupFirst`, and set both arms' `controllerArgs` to `["game"]`. End the game by setting `state = "OVER"` with the result in `link.result` (`send_over` does that), and the raise / put-back happen automatically. `TurnTest` and `LightTest` are working templates: they build a `TurnLink`, reuse `PenTest` motion, and act in `_on_finished()`.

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
| `board_yaw_base(name)` | Angle of the board's x edge in that arm's base frame (A: -90 deg, B: +90 deg) |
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

`PenTest` in `pen_test.py` already draws reliably: a mark is a list of pen-tip waypoints, and it handles IK, trajectories, settling and pen up/down. Measured pen-tip error against the Supervisor is about 1 mm (x +0.7 to +1.1 mm, z -0.3 mm) on both arms, the same at every pose.

- **Waypoints**: `self.waypoints` is a list of `(tip_position_in_base_frame, pen_down)`. Each segment runs IK to `tip - R @ tip_offset` and reuses `getIkTrajectory`-style cubic joint interpolation at 0.5 rad/s.
- **Strokes**: space waypoints about 1 cm apart. Joint-space interpolation between far points bends the path, so the pen can lift or dig in.
- **Heights**: drawing height = board surface + 3 mm (`PEN_GAP`); pen-up = 4 cm higher (`LIFT`). The pen's `maxDistance` is 1 cm, so ink only lands within 1 cm.
- **Settle**: before a pen down/up transition, `PenTest` waits until the measured joints are within 1e-3 rad of the goal. If they have not settled after 2 s, it warns and keeps holding the target; it never changes pen state while the arm is lagging. Without settling at pen-down, the tip was 6.7 mm too high.
- **Orientation**: the flange z axis is kept vertical and its heading is aligned with the board edges (`align_to_board`, about 6 deg from the old HW4 bird-eye heading); the held pen hangs straight along the tool axis.
- **Pen tip offset**: measured in the hand after every pickup with the Supervisor and passed to `calibrate()`; about (0, 0, -0.205) m in the FK flange frame, a few mm different per grasp. No constant needs editing.
- **Home**: `TurnTest._home_tip()` keeps the pen tip 13 cm outside the current board footprint; this uses the accepted camera estimate, or the configured nominal size if detection is rejected. The nominal 0.24 m-board target is (0.30, 0, 0.25) in the arm's base frame. In the offline runs the two arms never came closer than 14.3 cm (joint origins and tips) during the scripted X / O game; it was 17 cm with the earlier short dashes, so the bigger marks bring them closer. Watch for it in Webots.
- **Subclassing**: override `_build_waypoints()` for the first plan, set `self.waypoints`, `idx = 0`, `goal_q = None`, `done = False` to start a new mark, and override `_on_finished()` to act when it is done. `TurnTest` and `LightTest` do exactly this.

## Camera and perception notes

Each arm perceives with its own wrist camera; the team decided not to add an overhead camera for now.

- **Intrinsics**: 640x480, horizontal FOV 1.0472 rad (60 deg), so f is about 554 px. The image the controller passes to `getRobotCommand` is BGR (converted from Webots' BGRA).
- **Camera pose**: toolSlot (-0.05, 0, 0), looking along the tool axis (straight down when the flange is vertical). FK of the arm gives the camera pose, and FK is accurate to about 1 mm. At the aligned heading, image right = the arm's base -y and image up = base +x.
- **The gripper fingers always cover the right ~quarter of the image** (x > ~495 px). They are fixed to the camera, so moving the arm never clears them: keep the board left of them. The held pen hangs straight down between the fingers, so **its tip is hidden behind them** (before W8 a tilted pen showed its tip at about (445, 240); `light_test` still masks that box, which is now harmless).
- **Viewing pose (tested for A and B)**: `LightTest._view_tip()` in `light_test.py`. Pen tip 25 cm above the board centre, shifted 8 cm toward image-right (`VIEW_SHIFT`), heading aligned with the board. These were tuned with the old fixed pen (`VIEW_TIP_OFFSET`); `_view_tip()` corrects for the held pen's offset, so the camera ends up in the same place and the pixel numbers below still hold. All 9 cells are visible and upright, clear of the gripper, for both arms. Reuse it for GO_TO_VIEW.
- **Scale validation**: the camera-derived full-board size must be within 25% of `test_world_parameters.json`'s configured size. Implausible detections are retried, then drawing falls back to the configured nominal board instead of using a cell or scene contour as the board.
- **Where the cells are in the image at that pose** (measured in Webots, the same for A and B within 1 px): vertical grid lines at x = 109, 212, 316, 417 px, horizontal lines at y = 86, 189, 293, 395 px; cells are about 103 px. For B, flip the cell indices: image cell (i, j) is board (2-i, 2-j). At this fixed pose you can cut cells along these lines (V2) without a perspective warp. If the board size changes (Experiment 1), the lines move: detect the grid (V3) or project `frames.board_corners_world()`.
- **Ink**: A draws pure red (`inkColor 1 0 0`), B pure blue (`0 0 1`), opacity 1, line width 5 mm (about 6 px at the viewing pose; a 3 cm dash is about 385 px). Ink is lit by the scene, not emissive, so the old HW4 BGR thresholds will not hold; use HSV (red wraps around H = 0).
- **Grid**: black 3 mm lines including a full outer border, so the board is the largest square contour (V3). The texture fills the whole board, so each cell is exactly size / 3.
- **Retake test frames**: the scene is brighter than before W6 (mean gray 149 at level 1, was 114) and the viewing pose changed. Use the frames in `output/light_test/`, which every `light_test` run regenerates.

## Experiment hooks

**Experiment 1 (board size)**

- **Board size**: both arms are Supervisors, so a script can call `robot.getFromDef("BOARD").getField("size").setSFFloat(0.30)`. The PROTO resizes the visible board and its bounding box together, so ink still lands on every cell. Changing `size` regenerates the board, which also clears all ink.
- **Keeping frames in sync**: the controller reads the board pose and size into `frames` once at startup (`sync_frames_from_supervisor()` in `ur5e_controller.py`). If a script resizes or moves the board mid-run, call that function again, or `frames.set_board(...)`, before computing cells.
- **Ground truth**: `frames.cell_center_world(r, c)` plus the Supervisor pen-tip position give drawing error in mm; the controller already prints the tip at every pen down/up.

**Experiment 2 (lighting)**: `lighting.py`. Use it from one arm only; the light is shared by every camera.

```python
from lighting import Lighting
light = Lighting(robot)                 # robot is the controller's Supervisor
light.set_level(0.5)                    # light intensity x 0.5 of the world value
light.set_light(color=[0.4, 0.6, 1.0])  # also: direction=[x, y, z], castShadows=True, on=False
light.get()                             # current values, for the CSV row
light.reset()                           # back to the world file
```

Which changes keep the ink (all tested in Webots, including drawing again afterwards):

| Change | Ink |
| --- | --- |
| Light `intensity` (`set_level`), `color`, `direction`, `castShadows` | Kept |
| Background `luminosity` while the simulation runs (`texture` is expected to behave the same) | **Wiped, and no new ink until Reload World** |
| Board `size` | Wiped (new board; start a new game) |

What each condition does to a simple HSV red/blue pixel count (A's viewing pose, 2 dashes on the board; normal is about 384 red / 387 blue px on the board):

| Condition | Mean gray | Red / blue on the board | Whole frame | Effect |
| --- | --- | --- | --- | --- |
| Level 0.25 / 0.5 | 85 / 111 | normal | **48735 / 35272 red** | The brown table counts as red in dim light |
| Level 1 | 149 | normal | normal | Reference |
| Level 1.5 / 2 | 169 / 182 | normal | normal | 28 % of the frame saturated (white board) |
| Warm light (1, 0.6, 0.3) | 124 | normal | **119421 red** | The table turns orange-red |
| Cool light (0.4, 0.6, 1) | 112 | **2590 blue** | 5106 blue | **The empty white board turns light blue: false O pixels** |
| Light from 37 deg | 133 | normal | normal | Small change |
| Shadows on | 149 | normal | normal | No visible shadow: the light points straight down, so the shadow is hidden under the gripper. Combine with a slanted direction to see one |

So brightness alone hardly affects the ink on the board; light colour and everything outside the board do. Crop to the board before thresholding.

- **Texture**: `tools/make_board_texture.py` regenerates the grid (resolution and line width are arguments).

## Gotchas

- **Never change the background luminosity while drawing.** A Supervisor write to `TexturedBackground.luminosity` regenerates the background, wipes every Pen mark, and the board takes no new ink until File > Reload World (Reset Simulation is not enough). Vary the `DirectionalLight` instead; `lighting.py` does this by default.
- **Check ink with your eyes or the camera.** Correct pen down/up logs do not prove that ink landed: the bug above produced perfect logs and no lines.
- **Saved images go to `repo/output/light_test/`.** After the files moved into `experiment/`, `OUT_DIR` pointed at `controllers/output/`; fixed on `feat/p1-pen-box`.
- **Add to toolSlot only at the end.** The `hidden position_N_...` lines at the top of each UR5e node are indexed by Solid order. Pens, cameras, emitters and receivers are Solids; inserting one before the gripper made Webots crash on load (segfault in `restoreHiddenKinematicParameters`).
- **Use PBRAppearance for anything visible.** The background's image-based light only lights PBR materials, and a light's `ambientIntensity` does not apply to PBR; a classic `Appearance` + `Material` stays dark.
- **Reload, don't save.** After editing the `.wbt` or a PROTO outside Webots, use File > Reload World. Saving in Webots first overwrites the edit; saving also strips `#` comments from the `.wbt`.
- **Logs are prefixed automatically.** The controller wraps `print()`, so every module's output starts with `[UR5e_A]` or `[UR5e_B]`. Keep using plain `print`.
- **Commanded vs real joints.** `current_q` in `getRobotCommand` is the last command, not the sensor reading; use `measured_q` when the real pose matters.
- **Starting poses differ on purpose.** B's shoulder pan starts at +0.75 rad; copying A's start pose puts both grippers 10 cm apart over the board.

## Open items for the team

- [ ] Confirm the cell convention above (row 0 nearest B, col 0 on world -x) for perception and game logic.
- [ ] Choose the Experiment 2 conditions (P2): brightness alone barely changes detection on the board; light colour and dim light are where simple thresholds fail.
- [ ] Add a `game` mode to the controller for the M4 state machine (P3), reusing `_view_tip()` for GO_TO_VIEW.
- [x] W8 pen pickup: done on `feat/p1-pen-box` (not merged into `dev` yet). It changes how every drawing mode starts (pickup first), so a new `game` mode should be wrapped in `PickupFirst` too.

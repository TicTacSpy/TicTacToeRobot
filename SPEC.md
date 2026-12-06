# TicTacToeRobot — Project Spec & Build Plan

CS 580 Final Project · Team: Riley Howardsmith, Emma Zhang, Runyu Zhang

---

## 1. Goal

Two UR5e arms in Webots play a full game of tic-tac-toe on a shared board.
Robot **A** draws **X** in red, robot **B** draws **O** in blue. They take turns until one wins or the board is full.

On every turn, the active robot:
1. Moves its own wrist camera to a viewpoint above the board and takes a picture (**perception**). There is no shared overhead camera (§4.3).
2. Works out the board state and picks a free cell (**game logic**).
3. Draws its mark in that cell with a pen (**kinematics + trajectory generation**).
4. Signals the other robot that its turn is done.

### Deadlines

| Deliverable | Due | Points | What it needs from this build |
|---|---|---|---|
| Lightning presentation slides | **Mon 12/7, 5pm** | 5 | **A video of a full game** plus **results from both experiments** |
| In-class presentation (2–3 min) | Tue 12/8 | — | Going over time loses 1 pt |
| Final report (3 pages, IEEE) or website, plus a zip of the Webots project | Tue 12/15, 5pm | 15 | Method, implementation, experiments, results, future work |

> The handout gives 12/15 in Section 2 and 12/16 in Section 5. We plan for **12/15**.

**This build (Fri + Sat) must produce:** a working two-robot game, a demo video, and CSV results for both experiments.
Slides are made on Sunday.

---

## 2. Current State of the Repo

*Updated 2026-12-05, after the P1 work was merged into `dev`.*

| Proposal promise | Status | Where |
|---|---|---|
| Two UR5e arms | ✅ A and B face each other across the board; both run the same controller | [worlds/TicTacToeRobot.wbt](worlds/TicTacToeRobot.wbt) |
| Board + drawing X / O | 🟡 Board with a 3×3 grid and a `size` field ✅. The Pen draws lines with ≤ 1.2 mm error ✅. X / O stroke shapes are not done yet (M2) | [protos/TicTacToeBoard.proto](protos/TicTacToeBoard.proto), [pen_test.py](controllers/ur5e_controller/pen_test.py) |
| Red/blue pens in holders | 🟡 A red pen (A) and a blue pen (B) are fixed in the grippers from the start. There are no holders and no pickup (W8, stretch) | world, `toolSlot` |
| Inverse kinematics (Newton-Raphson) | ✅ Done: Jacobian pseudo-inverse, iterative | [inverse_kinematics.py](controllers/ur5e_controller/inverse_kinematics.py) |
| Forward kinematics | ✅ Done. Matches the Supervisor to about 1 mm | [kinematic_helpers.py](controllers/ur5e_controller/kinematic_helpers.py) |
| Trajectory generation | ✅ Cubic joint-space interpolation, 0.5 rad/s limit | [trajectory_generation.py](controllers/ur5e_controller/trajectory_generation.py) |
| Coordinate frames | ✅ world ↔ base for A and B, plus cell centers for any board size | [frames.py](controllers/ur5e_controller/frames.py), [tests/test_frames.py](tests/test_frames.py) |
| Perception (thresholding) | 🟡 Unchanged: BGR color mask + visual servoing to a blob; no board detection | [computer_vision.py](controllers/ur5e_controller/computer_vision.py) |
| RRT path planning | ❌ Not started | |
| Game logic / turn taking | 🟡 Turn-taking ✅ (radio messages; `turn_test` plays a whole scripted game). Game logic not started (M1) | [turns.py](controllers/ur5e_controller/turns.py), [turn_test.py](controllers/ur5e_controller/turn_test.py) |
| Experiments (board size, lighting) | 🟡 Hooks ready: board size is read from the Supervisor at startup; the light's brightness, colour, direction and shadows can be set from code (W6 ✅). Experiment scripts not written yet (E1, E2) | `sync_frames_from_supervisor()` in [ur5e_controller.py](controllers/ur5e_controller/ur5e_controller.py), [lighting.py](controllers/ur5e_controller/lighting.py), [light_test.py](controllers/ur5e_controller/light_test.py) |

The controller picks a behaviour from the robot's `controllerArgs`. Shared test-world settings are read independently from [test_world_parameters.json](controllers/ur5e_controller/test_world_parameters.json):
- `pen_test` draws one test line.
- `turn_test` plays a scripted game of short dashes, with real turn-taking.
- `light_test` runs a short X-win game under the configured lighting condition. A photographs the board during its second turn, then returns home and resumes play.
- No argument runs the HW4 pick-and-place state machine in [your_code_here.py](controllers/ur5e_controller/your_code_here.py). It will be **replaced** by the `game` mode (M4).

Useful facts about the world:
- Robot A base: translation `(0, 2.2, 0.7)`, rotated +90° about z. Robot B base: `(0, 3.3, 0.7)`, rotated −90°. The table top is at z ≈ 0.70; the table is centred on the board and both bases stand 15 cm inside its edge.
- Wrist camera: 640×480, FOV 1.0472 rad (60°), so the focal length is f ≈ 320 / tan(30°) ≈ **554 px**.
- Both robots have `supervisor TRUE`, so the Supervisor API can read ground truth for experiments.
- Lighting: a `DEF LIGHT DirectionalLight` pointing straight down (`intensity 3`) plus the `DEF BACKGROUND TexturedBackground` image-based light at a fixed `luminosity 0.3`. Only `PBRAppearance` materials are lit by the background; a classic `Material` stays dark.
- ⚠️ Changing the background `luminosity` while the simulation runs wipes all Pen ink, and the board takes no new ink until Reload World. Vary the `DirectionalLight` instead (§6).

---

## 3. Known Difficulties & Mitigations

| # | Difficulty | Why it matters | Mitigation |
|---|---|---|---|
| D1 | **Drawing in Webots requires a `Pen` device**, and ink only shows on objects that have a **texture** (`ImageTexture`) | A plain `Material` plane (like the current board) will not show any ink | Build the board as a `Solid` with an `ImageTexture` (white board with a black grid). Mount the `Pen` in the gripper `toolSlot`. Test this **first**. Check `Pen` fields: `inkColor`, `leadSize`, `maxDistance`, and which axis it paints along |
| D2 | **Current color thresholds only work on emissive objects** | Cubes use `emissiveColor`, so a narrow BGR range `[0,0,110]–[10,10,255]` works. Pen ink is lit by the scene, so these thresholds break, especially in the lighting experiment | Switch to **HSV** thresholds (red wraps around H=0, so use two ranges) and use a pixel-ratio threshold per cell |
| D3 | **Robot B's base frame** | FK/IK work in the robot's base frame. B sits across the table, rotated 180° relative to A | One `world_to_base(p, robot_name)` helper. Both robots run the **same controller** and branch on `robot.getName()` |
| D4 | **Turn-taking between two controller processes** | Each Webots robot runs its own process, so they share no memory | `Emitter`/`Receiver` on a shared channel. Sequenced message: `"DONE <A\|B> <move> <row> <col>"` |
| D5 | **Simulation speed** | `joint_limit = 0.5 rad/s` → 0.008 rad/tick. A game can have up to 9 moves, each with several strokes, which takes minutes of sim time | Raise `joint_limit` for the demo if the motion stays stable. Speed up the video in editing |
| D6 | **Pixel → world mapping** | Drawing needs cell centers in world coordinates, not pixels | **Option A (MVP):** the board pose is known (fixed in the world), so cell centers are computed directly and the camera only decides occupancy. **Option B:** pinhole projection using f ≈ 554 px, known camera height and a downward-looking camera. **Option C:** reuse the existing visual-servo loop to center the camera over the cell, then apply the camera→pen offset |
| D7 | **Pen contact height** | Too high → no ink. Too low → the arm pushes into the table and IK/physics misbehave | Set `maxDistance` to a few mm. Calibrate a `PEN_DOWN_Z` once and a `PEN_UP_Z` about 3–5 cm higher. Mark the pen tip with its own TCP offset |
| D8 | **Picking up a pen from a holder** | Grasping thin objects is hard in sim. The gripper/pen contact can slip | **Stretch goal.** MVP: the pen is attached at startup. Write it up as a simplification |
| D9 | **RRT** | Promised in the proposal, but the table has almost no obstacles and joint-space collision checking takes a lot of work | **Stretch goal.** Cartesian-space RRT around simple box/sphere obstacles (pen holder, the other arm's area), then IK at each waypoint. The rubric only needs ≥2 course topics; kinematics + perception already cover that |
| D10 | `__pycache__/` is committed | Noisy diffs and merge conflicts | Add a `.gitignore` and `git rm -r --cached` the pycache folders |

---

## 4. System Design

### 4.1 World layout (built)

| Object | Position (world) | Notes |
|---|---|---|
| Robot A (X, red) | `(0, 2.2, 0.7)`, rot z +90°, `name "UR5e_A"` | Moves first |
| Robot B (O, blue) | `(0, 3.3, 0.7)`, rot z −90°, `name "UR5e_B"` | Copy of A that faces A across the board |
| Board | `DEF BOARD TicTacToeBoard`, center `(-0.1, 2.75, 0.701)`, `size 0.24` | Cell = size / 3 = 8 cm. The board center is `(0.55, ±0.10)` in each robot's base frame (UR5e reach ≈ 0.85 m). Changing `size` regenerates the node, which also clears the ink |
| Table | centre `(0, 2.75)`, 1.4 m along world y, top at z = 0.70 | Centred on the board, so both robot bases stand 15 cm inside the edge |
| Light | `DEF LIGHT DirectionalLight`, direction `(0, 0, −1)`, `intensity 3`, no shadows | The variable of Experiment 2. Set from code with `lighting.py` (§6) |
| Background | `DEF BACKGROUND TexturedBackground`, `luminosity 0.3` | Fixed: never change it while drawing (it wipes the ink) |
| Pen holders (stretch) | — | Only needed for D8 / W8 |

The crate and the two cubes from HW4 have been removed.

### 4.2 Robot design

Both arms are the same `UR5e` PROTO and run the same controller (`ur5e_controller.py`). The code branches on `robot.getName()`. Everything is mounted in the wrist `toolSlot`, in this fixed order:

| # | Device | Details |
|---|---|---|
| 1 | Robotiq 2F-85 gripper | Closed on the pen (for looks only; the pen has no physics) |
| 2 | Wrist camera `wrist_camera` | At toolSlot `(-0.05, 0, 0)`, looking along the tool axis (toolSlot +y = flange −z). See §4.3 |
| 3 | `Pen` `pen` | A: red ink, B: blue ink. Tilted 20° toward the camera so the tip is in view. `maxDistance 0.01` (ink only within 1 cm), `leadSize 0.005` (5 mm line). Writes along its own −z axis |
| 4 | `Emitter` `emitter` | Radio, channel 1 |
| 5 | `Receiver` `receiver` | Radio, channel 1 |

> ⚠️ New Solid devices must be added **at the end** of `toolSlot`. The PROTO's hidden joint parameters are numbered by Solid order, so inserting one earlier crashes Webots on load.

**Heading.** The flange z axis is kept vertical, and its heading is aligned with the board edges at startup (`PenTest.align_to_board`, using `frames.board_yaw_base`). This keeps the wrist camera square to the board (§4.3) and follows the board if it is rotated.

**Pen tip (TCP).** The tilted pen tip sits off the flange axis. The controller measures it at startup with the Supervisor as `tip_offset = R06ᵀ(tip − p06)` ≈ `(0.014, 0.0006, −0.1775)` m in the flange frame (length 0.178 m). All drawing targets are **pen-tip** targets. IK solves for the flange at `tip − R·tip_offset`, with the pen kept vertical.

**Pen up / down.**
- Drawing height: the tip is 3 mm above the board (`PEN_GAP`, below `maxDistance`).
- Travel height: 4 cm above the board (`LIFT`).
- The controller calls `pen.write(True/False)` only after the joints are within 1e-3 rad of the goal (settle), so tracking lag does not leave stray ink.

**Sharing the table (no collisions).**
- Only the robot whose turn it is leaves home. The other one holds still at **HOME**.
- HOME is the pen tip at `(0.30, 0, 0.25)` in the robot's own base frame: 13 cm back from the near edge of the board and 25 cm up.
- In the offline simulation of the scripted game, the two arms never came closer than 17.4 cm, even while one was drawing in the row nearest the other.
- Any new pose (X / O strokes) must keep the idle arm's HOME clear. Test with both arms running. With A at the view pose (§4.3) and B at HOME, the arms stay at least 23.8 cm apart (offline simulation).

### 4.3 Camera design

**Decision (2026-12-04): each arm uses only its own wrist camera (eye-in-hand). There is no shared overhead camera.**

Why:
- It keeps the proposal's "move to a viewpoint and perceive" step.
- It needs no extra referee robot. In Webots a Camera must belong to a Robot.
- It keeps the module interfaces and the team split unchanged.

A fixed overhead camera is still the backup if wrist-camera perception is too unreliable. Adding it is a quick world change (P1).

**What the wrist camera sees**
- 640×480, FOV 60°, f ≈ 554 px. Each robot's controller opens its own preview window (`Wrist Camera UR5e_A` / `UR5e_B`).
- The camera is fixed to the hand, so its pose is known from FK of the joint angles. FK is accurate to about 1 mm, so at a known pose it acts as a calibrated pinhole camera.
- **The gripper fingers always cover the right ~quarter of the image** (x > ~495 px), and **the pen tip is always at about (445, 240)**. Both are fixed to the hand with the camera, so moving the arm never removes them. The view pose keeps the board to the left of them.
- At the aligned heading, image right = the robot's base −y and image up = base +x. **A's image therefore shows the board exactly in the §4.4 layout** (row 0 at the top, col 0 on the left; checked in Webots). B looks from the opposite side, so its image is **rotated 180°**: image cell (i, j) = board (2−i, 2−j) (checked in Webots with `view_test`). `perceive_board` must always return the board in the shared convention, using the robot name to undo the rotation.

**The camera has two jobs in a turn**

| Use | When | Priority | How |
|---|---|---|---|
| **VIEW**: read the board | Start of every turn, before choosing a move | 🔴 MVP | Move to a fixed view pose above the board, grab one frame, and run `perceive_board(img, robot)` → 3×3 of `'X'`/`'O'`/`None`. Cells are classified by red / blue ink pixel ratio (HSV, V1/V2) |
| **ALIGN**: check before drawing | Hovering over the target cell with the pen up, before pen down | 🟢 Stretch | The camera sees the pen tip and the cell together. Correct the pixel error, then put the pen down (visual servoing, D6 option C, reuses HW4 code). This catches a wrong position *before* ink is laid, not after |

**View pose (tested for A and B in Webots; reuse it for GO_TO_VIEW).** Implemented as `LightTest._view_tip()` in [light_test.py](controllers/ur5e_controller/light_test.py):
- Pen tip 25 cm above the board centre (`VIEW_HEIGHT`), so the camera is about 0.43 m above the board.
- Shifted 8 cm toward image-right (`VIEW_SHIFT`), which moves the board about 104 px left in the image, clear of the gripper and the pen tip.
- Heading aligned with the board, so the board is upright in the image.
- The grid lines are at **x = 109, 212, 316, 417 px** and **y = 86, 189, 293, 395 px** (cells ≈ 103 px), **the same for A and B within 1 px**. At this fixed pose V2 can cut cells along these lines without a perspective warp; for B, flip the indices.

**Pixel → world.** For the MVP the board pose is known: `frames.py` reads the board center and size from the Supervisor at startup, so cell centers come from `frames.cell_center_base()` and the camera only decides occupancy (D6 option A). Projecting `frames.board_corners_world()` through the camera pose also gives where each cell should appear in the image. For Experiment 1 (different board sizes), grid detection (V3) or this projection keeps the 3×3 split right.

### 4.4 Board cell convention (agreed)

One convention for everyone: P2's `board[r][c]`, P3's `(r, c)` and the `DONE` messages. It is the top view seen from A's side:

```
            UR5e_B (O, blue)
       | 0,0 | 0,1 | 0,2 |   row 0: nearest B (world +y)
       | 1,0 | 1,1 | 1,2 |
       | 2,0 | 2,1 | 2,2 |   row 2: nearest A (world −y)
     col 0 (world −x)  →  col 2 (world +x)
            UR5e_A (X, red)
```

Cell (r, c) center = board center + R_board·((c − 1)·cell, (1 − r)·cell, 0), with cell = size / 3. This is implemented in `frames.cell_center_world(r, c)` and `frames.cell_center_base(r, c, robot)`, and the frame conversion handles B's 180° view.

### 4.5 One turn, step by step

Both robots start by moving to HOME. A moves first. Then, every turn:

| # | Active robot (its turn) | Other robot |
|---|---|---|
| 1 | Receives the opponent's `DONE` (A skips this on move 1) | Already at HOME, holding still |
| 2 | **GO_TO_VIEW**: moves from HOME to the view pose | Holding at HOME, polling the radio |
| 3 | **PERCEIVE**: grabs a wrist-camera frame → `perceive_board` → 3×3 board. Cross-checks it against the move log from the `DONE` messages. If they disagree, it logs a perception error and uses the message log so the game can go on | |
| 4 | **CHOOSE_MOVE**: `game_logic.choose_move(board, mark)` → (r, c) (minimax) | |
| 5 | **DRAW**: `drawing.mark_strokes` around `frames.cell_center_base(r, c, me)`. For each stroke: pen-up approach → settle → pen down → trace → pen up. (Stretch: ALIGN before the first pen down) | |
| 6 | **RETURN_HOME** | |
| 7 | **SIGNAL**: sends `DONE <me> r c`. If this move won or filled the board, it also sends `OVER <X\|O\|draw>` and stops | Receives `DONE` → its turn starts at step 2. On `OVER` it stops |

```
WAIT_TURN ──(my turn)──► GO_TO_VIEW ──► PERCEIVE ──► CHOOSE_MOVE
     ▲                                                   │
     │                                                   ▼
SIGNAL_DONE ◄── RETURN_HOME ◄── DRAW (per stroke: approach → pen down → trace → pen up)
     │
     └──(winner or full board, or OVER received)──► GAME_OVER
```

- Each robot keeps its own copy of the board from perception; the `DONE` messages are the cross-check.
- `turn_test` already runs this loop without steps 2–4 (scripted cells and X / O strokes). The `game` mode can reuse it: subclass `PenTest`, override `_build_waypoints` / `_on_finished`, and add the VIEW / PERCEIVE / CHOOSE states.

### 4.6 Message format (Emitter/Receiver, channel 1)

```
DONE <A|B> <move> <row> <col>  # turn finished; move starts at 0 per sender
OVER <X|O|draw>            # game over
```

- Use `turns.TurnLink`: `my_turn`, `send_done(r, c)`, `send_over(result)`, `poll()`, `moves`, `game_over`, `result`.
- A robot never receives its own messages. Move numbers reject duplicate or stale handoffs; out-of-turn messages are ignored.
- The robot that makes the last move sends `DONE` first, then `OVER`, so the other side can log the final move.

### 4.7 Modules (all in `controllers/ur5e_controller/`)

| File | Owner | Responsibility | Interface |
|---|---|---|---|
| `game_logic.py` *(new)* | P3 | Board state, winner check, move choice | `winner(board) -> 'X'\|'O'\|'draw'\|None`, `choose_move(board, mark) -> (r, c)` using minimax. A uses minimax; B uses minimax or random so games don't always tie |
| `board_perception.py` *(new)* | P2 | Turns a camera image into board state | `perceive_board(img_bgr, robot) -> board[3][3]` with entries `'X'`/`'O'`/`None`, in the §4.4 convention, with the pen-tip pixels masked. Optional: `detect_grid(img) -> 4 corners in pixels` |
| `drawing.py` *(new)* | P3 | Strokes for each mark | `mark_strokes(center_xy, mark, size) -> list[list[(x, y)]]`. X = 2 diagonal strokes; O = one closed 16-point polygon. Pen-tip targets in the base frame |
| `frames.py` ✅ | P1 | Coordinate transforms | `world_to_base(p, name)`, `base_to_world(p, name)`, `set_board(...)`, `cell_size()`, `cell_center_world(r, c)`, `cell_center_base(r, c, name)`, `board_yaw_base(name)`, `board_corners_world()` |
| `turns.py` ✅ | P1 | Turn-taking over the radio | `TurnLink` (§4.6) |
| `pen_test.py` / `turn_test.py` ✅ | P1 | Drawing base class (IK to pen-tip targets, settle, pen up/down, heading aligned to the board) and the scripted two-robot game | `PenTest`, `TurnTest(PenTest)` |
| `lighting.py` ✅ | P1 | Scene lighting for Experiment 2 | `Lighting(robot)`: `set_level(k)`, `set_light(direction=, color=, castShadows=, on=)`, `get()`, `reset()` |
| `light_test.py` ✅ | P1 | One lighting condition per run: view pose, frame, red/blue pixel counts | `LightTest(TurnTest)`, `_view_tip()`, `ink_pixels(img)` |
| `world_parameters.py` / `test_world_parameters.json` | P1 | Shared board size and light condition, applied for every controller mode | `load_test_world_parameters()` |
| `view_test.py` ✅ | P1 | View-pose test: A and B each photograph the board from the view pose | `ViewTest(LightTest)` |
| `your_code_here.py` → `game` mode | P1 + P3 | New turn-based state machine (§4.5) | Keeps the `getRobotCommand(tt, current_q, img)` signature |
| `ur5e_controller.py` ✅ | P1 | Device setup (Pen, Emitter, Receiver, camera), Supervisor sync of base and board poses, pen-tip calibration, mode switch from `controllerArgs` | |
| `experiments/` *(new)* | P2 | Scripts and CSV output | See §6 |

---

## 5. Task List

**Legend:** 🔴 MVP (must have) · 🟡 Should have · 🟢 Stretch

### P1 — World & Systems
| ID | Task | Pri | Done when |
|---|---|---|---|
| W1 | Textured board `Solid` (white + black 3×3 grid), parameterized size | 🔴 | Visible in the scene and in the wrist camera |
| W2 | Add a `Pen` to robot A's toolSlot and test drawing a line on the board | 🔴 | A red line appears on the board. **Do this first (D1)** |
| W3 | Add robot B (copy of A, rotated, with a blue Pen, `name "UR5e_B"`) | 🔴 | Both arms move independently with the shared controller |
| W4 | `frames.py`: world ↔ base for A and B; `cell_center_world` | 🔴 | Round-trip test passes; FK of a known pose matches the Supervisor position |
| W5 | Emitter/Receiver devices and turn-taking | 🔴 | A finishes → B starts, and back again |
| W6 | Remove crate and cubes; add a controllable light | 🟡 | The light's intensity can be changed from the experiment script |
| W7 | `.gitignore` for `__pycache__/` | 🟡 | Clean `git status` |
| W8 | Pen holders + pen pickup | 🟢 | A grasps the pen and draws with it |

### P2 — Perception & Experiments
| ID | Task | Pri | Done when |
|---|---|---|---|
| V1 | HSV thresholds for red ink and blue ink; tune them on saved camera frames | 🔴 | Masks are clean on test frames |
| V2 | `perceive_board`: crop the board (known pose / fixed view), split into 3×3, classify each cell by red/blue pixel ratio | 🔴 | Correct 3×3 on all test frames |
| V3 | Detect the grid from the image (largest quad contour → perspective warp → 3×3) | 🟡 | Works when the board size or position changes. Needed to make Experiment 1 meaningful |
| V4 | Pixel → world for cell centers (pinhole, D6 option B) | 🟡 | Error < 1 cm against the Supervisor ground truth |
| E1 | Experiment 1 script: board size | 🔴 | CSV written (see §6) |
| E2 | Experiment 2 script: lighting | 🔴 | CSV written |
| E3 | Plots for the slides | 🔴 | 2 figures |

### P3 — Motion & Game
| ID | Task | Pri | Done when |
|---|---|---|---|
| M1 | `game_logic.py`: winner check + minimax, with unit tests | 🔴 | Tests pass; minimax never loses |
| M2 | `drawing.py`: X and O strokes in world coordinates | 🔴 | Plotting the strokes looks right |
| M3 | DRAW state: waypoints → IK → trajectory, with pen up/down heights (D7) | 🔴 | A draws a clean X in any requested cell |
| M4 | New state machine in `your_code_here.py` (§4.3) | 🔴 | One robot plays all its moves on a fixed board |
| M5 | Integrate with B (frames + turn-taking) | 🔴 | **A full game runs start to finish** |
| M6 | Speed tuning (`joint_limit`, fewer O points) | 🟡 | One move takes < ~20 s of sim time |
| M7 | Cartesian RRT around obstacles | 🟢 | The path avoids the pen holder or the other arm's zone |

---

## 6. Experiments

Both experiments run **automatically** (Supervisor sets the condition → robots play or perceive → results are appended to a CSV), so they are repeatable.

### Experiment 1 — Board size
- **Hypothesis:** cell detection and drawing accuracy stay high across board sizes within the reachable workspace and fall off at the edges.
- **Variable:** board side length, e.g. 0.18 / 0.24 / 0.30 m (3 levels). Add more if time allows.
- **Trials:** about 5 per level, each with a random board state or a few moves.
- **Metrics:** (a) cell-state classification accuracy (perception vs. the true board); (b) drawing error: distance in mm between the mark's center and the cell center, from the Supervisor/FK.
- **Output:** `experiments/board_size.csv`: `size, trial, cells_correct, draw_err_mm`

### Experiment 2 — Lighting
- **Hypothesis:** HSV thresholds hold up across lighting levels; the original BGR thresholds do not.
- **Variable:** light intensity, e.g. 0.3 / 0.6 / 1.0 / 1.5 (4 levels). Optional: a slightly warm or cold light color.
- **Trials:** a fixed set of pre-drawn board states × each level.
- **Metric:** cell classification accuracy, **HSV vs. BGR**. This doubles as a "compare two implementations" result.
- **Output:** `experiments/lighting.csv`: `intensity, method, trial, cells_correct`

**Notes from W6 (`light_test`, 2026-12-05).** Set conditions with `lighting.py` from one robot only. `set_level(k)` scales the light intensity (k = 1 is `intensity 3`); `set_light()` changes colour, direction and shadows. All of these keep the ink. Do **not** change the background `luminosity`: it wipes the ink. Measured with a simple HSV red/blue count at A's view pose (two dashes, normal ≈ 384 red / 387 blue px on the board):
- Brightness 0.25×–2× (mean gray 85–182, 28 % saturated from 1.5×): the counts **on the board** do not change; in dim light the brown table counts as red in the **whole frame** (48,735 px at 0.25×).
- Cool light (0.4, 0.6, 1): the empty white board turns light blue, **≈ 2,600 false blue px on the board**. Warm light (1, 0.6, 0.3): the table turns red (119,421 px in the whole frame).
- Light from 37° and shadows changed little (the straight-down light hides the arm's shadow under the gripper).
- So brightness alone may give "everything works"; light colour, and anything outside the board, are where simple thresholds fail. Crop to the board before thresholding.

---

## 7. Schedule

**Strategy:** Friday night builds the foundations in parallel. Saturday morning integrates them into a full game. Saturday afternoon runs the experiments and records the videos.
Target: **done by Sat ~17:00**, with Saturday evening as buffer.

### Friday (today) — evening

| Time | P1 World & Systems | P2 Perception | P3 Motion & Game |
|---|---|---|---|
| 18:00–18:30 | **Kickoff (all):** confirm the §4.1 layout, the §4.2 interfaces and the message format; create branches | ← | ← |
| 18:30–20:00 | W2 Pen test, **then** W1 textured board | V1: grab frames from the wrist camera, tune HSV | M1 game logic + tests |
| 20:00–20:30 | Break | ← | ← |
| 20:30–22:00 | W3 robot B, W4 `frames.py` | V2 `perceive_board` (fixed crop) | M2 strokes, start M3 |
| 22:00–22:30 | **Sync and merge to `main`:** demo each piece; list blockers | ← | ← |

✅ **Friday exit criteria:** the Pen draws on the board · two arms exist · `perceive_board` works on saved frames · minimax passes its tests.

### Saturday

| Time | Focus | Who |
|---|---|---|
| 9:00–9:15 | Stand-up: fix Friday's blockers first | All |
| 9:15–11:30 | M3/M4: A draws an X in any cell; W5 turn-taking. In parallel: P2 hands over `perceive_board` and starts on V3 | P1 + P3 · P2 |
| 11:30–12:30 | M5: **first full A-vs-B game** | All |
| **12:30 checkpoint** | **Does a full game run?** If yes → go on. If no → apply the cut list (§8) now | |
| 12:30–13:15 | Lunch | |
| 13:15–15:00 | E1 + E2 scripts and runs · M6 speed tuning · W6 light | P2 · P3 · P1 |
| 15:00–16:00 | **Record videos**: a full game (Webots *File → Make Movie*), plus short experiment clips | P1 |
| 15:00–16:00 | Plots (E3), results table | P2 |
| **16:00 decision** | Stretch goals only if everything above is done: W8 pen pickup **or** M7 RRT (pick one) | |
| 16:00–17:00 | Stretch goal **or** buffer · README · `.gitignore` · clean up `main` | All |
| 17:00–21:00 | **Buffer** for anything that slipped | |

### Sunday
Slides (5–6 slides: motivation → system diagram → video → Exp 1 → Exp 2 → takeaway); rehearse with a timer under 2:30; **submit before Mon 5pm**.

---

## 8. Cut List (apply in this order if behind)

1. Drop pen pickup (W8) → the pen is attached at startup.
2. Drop RRT (M7) → explain it in the report as future work.
3. Drop grid detection (V3) → the board pose is known; vision only classifies cells. Experiment 1 then measures drawing accuracy + classification only.
4. Shrink the experiments to 3 levels × 3 trials.
5. Last resort: B reads the board state from the Supervisor instead of the camera (A still uses vision).

---

## 9. Definition of Done (for the slides)

- [ ] A full A-vs-B game runs from start to finish without anyone stepping in
- [ ] Demo video recorded (≤ 60 s after speed-up)
- [ ] `board_size.csv` and `lighting.csv` written, with one plot each
- [ ] All code merged to `main` through PRs; `main` opens and runs in Webots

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

*Updated 2026-12-06, after W8 (pen pickup) on `feat/p1-pen-box`.*

| Proposal promise | Status | Where |
|---|---|---|
| Two UR5e arms | ✅ A and B face each other across the board; both run the same controller | [worlds/TicTacToeRobot.wbt](worlds/TicTacToeRobot.wbt) |
| Board + drawing X / O | 🟡 Board with a 3×3 grid and a `size` field ✅. The Pen draws lines with ≤ 1.2 mm error ✅. X / O stroke shapes are not done yet (M2) | [protos/TicTacToeBoard.proto](protos/TicTacToeBoard.proto), [pen_test.py](controllers/ur5e_controller/pen_test.py) |
| Red/blue pens in holders | ✅ Each arm picks up its own pen (A red, B blue) from its holder at startup and puts it back when the game is over; the winner first raises its arm (W8, checked in Webots) | [pen_pickup.py](controllers/ur5e_controller/robotics_functions/pen_pickup.py), [PenHolder.proto](protos/PenHolder.proto), [PhysicalPen.proto](protos/PhysicalPen.proto) |
| Inverse kinematics (Newton-Raphson) | ✅ Done: Jacobian pseudo-inverse, iterative | [inverse_kinematics.py](controllers/ur5e_controller/inverse_kinematics.py) |
| Forward kinematics | ✅ Done. Matches the Supervisor to about 1 mm | [kinematic_helpers.py](controllers/ur5e_controller/kinematic_helpers.py) |
| Trajectory generation | ✅ Cubic joint-space interpolation, 0.5 rad/s limit | [trajectory_generation.py](controllers/ur5e_controller/trajectory_generation.py) |
| Coordinate frames | ✅ world ↔ base for A and B, plus cell centers for any board size | [frames.py](controllers/ur5e_controller/frames.py), [tests/test_frames.py](tests/test_frames.py) |
| Perception (thresholding) | 🟡 Unchanged: BGR color mask + visual servoing to a blob; no board detection | [computer_vision.py](controllers/ur5e_controller/computer_vision.py) |
| RRT path planning | ❌ Not started | |
| Game logic / turn taking | 🟡 Turn-taking ✅ (radio messages; `turn_test` plays a whole scripted game). Game logic not started (M1) | [turns.py](controllers/ur5e_controller/turns.py), [turn_test.py](controllers/ur5e_controller/turn_test.py) |
| Experiments (board size, lighting) | 🟡 Hooks ready: board size is read from the Supervisor at startup; the light's brightness, colour, direction and shadows can be set from code (W6 ✅). Experiment scripts not written yet (E1, E2) | `sync_frames_from_supervisor()` in [ur5e_controller.py](controllers/ur5e_controller/ur5e_controller.py), [lighting.py](controllers/ur5e_controller/lighting.py), [light_test.py](controllers/ur5e_controller/light_test.py) |

The controller picks a behaviour from the robot's `controllerArgs`. Shared test-world settings are read independently from [test_world_parameters.json](controllers/ur5e_controller/test_world_parameters.json):
- Every drawing mode below (`pen_test`, `turn_test`, `light_test`, `view_test`) first picks up the pen (§4.2).
- `pen_test` draws one test line.
- `turn_test` plays a scripted game of X / O marks, with real turn-taking. The default script ends in a draw; `["turn_test", "x_wins"]` plays a 5-move game that A wins with row 2, to show the end-of-game behaviour.
- `grasp_test` checks the grasp: each arm picks up its pen, shakes it, draws a dash and reports how far the pen moved in the hand.
- `light_test` runs a short X-win game under the configured lighting condition. A photographs the board during its second turn, then returns home and resumes play.
- No argument runs the HW4 pick-and-place state machine in [your_code_here.py](controllers/ur5e_controller/your_code_here.py). It will be **replaced** by the `game` mode (M4).

Useful facts about the world:
- Robot A base: translation `(0, 2.2, 0.7)`, rotated +90° about z. Robot B base: `(0, 3.3, 0.7)`, rotated −90°. The table top is at z ≈ 0.70; the table is centred on the board and both bases stand 15 cm inside its edge.
- Wrist camera: 640×480, FOV 1.0472 rad (60°), so the focal length is f ≈ 320 / tan(30°) ≈ **554 px**.
- Both robots have `supervisor TRUE`, so the Supervisor API can read ground truth for experiments.
- Lighting: a `DEF LIGHT DirectionalLight` pointing straight down (`intensity 3`) plus the `DEF BACKGROUND TexturedBackground` image-based light at a fixed `luminosity 0.3`. Only `PBRAppearance` materials are lit by the background; a classic `Material` stays dark.
- Pens: `DEF PEN_A` (red) and `DEF PEN_B` (blue) are `PhysicalPen` robots standing in `DEF PEN_HOLDER_A` / `PEN_HOLDER_B`. There is no pen in the grippers' `toolSlot` any more.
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
| D8 | **Picking up a pen from a holder** | Grasping thin objects is hard in sim. The gripper/pen contact can slip | **Done (W8).** The pen is its own small robot with physics (a Pen device can only belong to a robot), held by friction. Measured in Webots: it moves ≈ 1–2 mm in the hand after the grasp and ≈ 4 mm while pointing up; it is re-measured with the Supervisor after the pickup and before the put-back |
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
| Pen holders | `DEF PEN_HOLDER_A PenHolder` at `(0.30, 2.60, 0.70)`, `DEF PEN_HOLDER_B` at `(-0.30, 3.05, 0.70)` | Base frame `(0.40, -0.30)` for A and `(0.25, -0.30)` for B, matching the lateral pickup side. B is beyond the 0.5 m board edge. Static cup, 10 mm floor, 14 mm inside, 40 mm high |
| Pens | `DEF PEN_A PhysicalPen` (red), `DEF PEN_B` (blue), standing in the holders | Each pen is a small `Robot` with a `Pen` device (ink always on, controller `pen_ink`), physics (20 g) and `contactMaterial "pen"`. `WorldInfo` sets its friction with the gripper pads to 1.5 |

The crate and the two cubes from HW4 have been removed.

### 4.2 Robot design

Both arms are the same `UR5e` PROTO and run the same controller (`ur5e_controller.py`). The code branches on `robot.getName()`. Everything is mounted in the wrist `toolSlot`, in this fixed order:

| # | Device | Details |
|---|---|---|
| 1 | Robotiq 2F-85 gripper | Holds the picked-up pen by friction. Grasp point between the finger pads: toolSlot `(0, 0.14, 0)` = flange `(0, 0, −0.14)` |
| 2 | Wrist camera `wrist_camera` | At toolSlot `(-0.05, 0, 0)`, looking along the tool axis (toolSlot +y = flange −z). See §4.3 |
| 3 | `Emitter` `emitter` | Radio, channel 1 |
| 4 | `Receiver` `receiver` | Radio, channel 1 |

The pens are not in the `toolSlot` (until W8 a pen was fixed there, tilted 20°). A `Pen` device only draws for the robot it belongs to, so each pen is its own small robot (`PhysicalPen`: `maxDistance 0.01`, `leadSize 0.005`, writes along its own −z axis, ink always on).

> ⚠️ New Solid devices must be added **at the end** of `toolSlot`. The PROTO's hidden joint parameters are numbered by Solid order, so inserting one earlier crashes Webots on load.

**Heading.** The flange z axis is kept vertical, and its heading is aligned with the board edges at startup (`PenTest.align_to_board`, using `frames.board_yaw_base`). This keeps the wrist camera square to the board (§4.3) and follows the board if it is rotated.

**Pen pickup and put-back** ([pen_pickup.py](controllers/ur5e_controller/robotics_functions/pen_pickup.py)). `ur5e_controller` wraps every drawing mode in `PickupFirst(PenPickup(...), behaviour)`, so the modes themselves are unchanged:
1. **Pickup** (both arms at the same time, at startup): open the gripper → HOME → above the pen → lower slowly until the grasp point is 6.5 cm above the tip → close and wait 1 s → lift out of the holder → HOME.
2. **Measure**: the Supervisor gives the pen tip in the flange frame, which becomes the behaviour's `tip_offset`. Each grasp differs by a few mm (e.g. A `(1.2, −0.2, −205.4)` mm, B `(−0.2, −0.1, −208.9)` mm), so it is measured every time.
3. The behaviour runs (turn-taking, drawing, …).
4. **End of game** (the behaviour reaches `OVER`): the **winner** raises its arm straight up with the gripper and pen pointing at the sky (joint angles, since this pose is singular for IK), holds it for 1.5 s and comes back. Then **both arms put their pens back**: HOME → measure the tip again (the pen can slide ≈ 4 mm while pointing up) → above the holder → lower until the tip is 3 mm above where it was picked up → open → lift → HOME. In Webots the pen ended up within 0.5 mm of where it started.

**Pen tip (TCP).** All drawing targets are **pen-tip** targets. IK solves for the flange at `tip − R·tip_offset`, with the pen kept vertical. The held pen hangs straight along the tool axis, about 0.205 m below the flange.

**Pen up / down.**
- Drawing height: the tip is 3 mm above the board (`PEN_GAP`, below `maxDistance`).
- Travel height: 4 cm above the board (`LIFT`).
- The pen's ink is always on: it only leaves ink within 1 cm of the board, so lowering to `PEN_GAP` puts the pen down and lifting by `LIFT` takes it up. Moves settle within 1e-3 rad before the pen goes down or up.

**Sharing the table (no collisions).**
- Only the robot whose turn it is leaves home. The other one holds still at **HOME**.
- HOME is the pen tip at `(0.30, 0, 0.25)` in the robot's own base frame: 13 cm back from the near edge of the board and 25 cm up.
- In the offline simulation of the scripted game, the two arms never came closer than 14.3 cm (joint centres, not the arm surfaces), even while one was drawing in the row nearest the other. It was 17.4 cm with the earlier short dashes; the bigger X / O marks bring the arms closer. The simultaneous pickup and the end of the game stay further apart (≥ 27 cm).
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
- **The gripper fingers always cover the right ~quarter of the image** (x > ~495 px). They are fixed to the hand with the camera, so moving the arm never removes them. The view pose keeps the board to the left of them.
- The held pen hangs straight down between the fingers, so its tip is **hidden behind the fingers** and not in the image. (Before W8 the pen was tilted so its tip showed at about (445, 240); `light_test` still masks that box, which is now harmless.)
- At the aligned heading, image right = the robot's base −y and image up = base +x. **A's image therefore shows the board exactly in the §4.4 layout** (row 0 at the top, col 0 on the left; checked in Webots). B looks from the opposite side, so its image is **rotated 180°**: image cell (i, j) = board (2−i, 2−j) (checked in Webots with `view_test`). `perceive_board` must always return the board in the shared convention, using the robot name to undo the rotation.

**The camera has two jobs in a turn**

| Use | When | Priority | How |
|---|---|---|---|
| **VIEW**: read the board | Start of every turn, before choosing a move | 🔴 MVP | Move to a fixed view pose above the board, grab one frame, and run `perceive_board(img, robot)` → 3×3 of `'X'`/`'O'`/`None`. Cells are classified by red / blue ink pixel ratio (HSV, V1/V2) |
| **ALIGN**: check before drawing | Hovering over the target cell with the pen up, before pen down | 🟢 Stretch | The camera sees the pen tip and the cell together. Correct the pixel error, then put the pen down (visual servoing, D6 option C, reuses HW4 code). This catches a wrong position *before* ink is laid, not after |

**View pose (tested for A and B in Webots; reuse it for GO_TO_VIEW).** Implemented as `LightTest._view_tip()` in [light_test.py](controllers/ur5e_controller/experiment/light_test.py):
- Pen tip 25 cm above the board centre (`VIEW_HEIGHT`), so the camera is about 0.43 m above the board. These numbers were tuned with the old fixed pen (`VIEW_TIP_OFFSET`); `_view_tip()` shifts the target by the difference to the held pen's `tip_offset`, so the **camera ends up in the same place** with any pen and the pixel numbers below still hold.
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

Both robots first pick up their pens and move to HOME (§4.2). A moves first. Then, every turn:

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
                                                     │
              winner: RAISE_ARM ──► both: PUT_PEN_BACK ◄─┘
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
| `robotics_functions/pen_pickup.py` ✅ | P1 | Pen pickup, tip measurement, winner's raised arm, put-back (W8) | `PenPickup(robot_name, supervisor)`, `PickupFirst(pickup, behaviour)` |
| `grasp_test.py` ✅ | P1 | Grasp check: pickup, fast shake, dash, Supervisor report of the pen in the hand | `GraspTest(PenPickup)` |
| `ur5e_controller.py` ✅ | P1 | Device setup (Emitter, Receiver, camera), Supervisor sync of base and board poses, mode switch from `controllerArgs`, wraps the drawing modes in `PickupFirst` | |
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

### Experiment 1 — Board size and position
- **Setup:** `experiment/workspace.py` maps, offline, where both arms can draw (IK on a 1 cm grid, pen straight down). The shared area is a lens, x −0.72..+0.72, y 2.39..3.11; its largest axis-aligned rectangle is x −0.44..+0.44, y 2.51..2.99.
- **Variables:** board size 0.31 m (the largest the camera sees whole from the usual view pose; the view pose is not raised), 0.21 m (2/3) and 0.10 m (1/3); six positions each: `center` (midway between the arms), `corner` (rectangle corner on A's side, A's left), `left` (as far left as the board fits), and three out of bounds on purpose: `tip_center` (centre on the lens's left tip), `tip_quarter` (1/4 of the width past it) and `front_A_quarter` (1/4 of the depth past the lens toward A). 18 games. Set with `board_size_m` and `board_center_xy` in `test_world_parameters.json`.
- **Hypotheses**
  - **S1** Inside the shared area (`center`, `corner`, `left`), both arms find the board and draw all 9 cells at every size (offline IK reaches every point).
  - **S2** The board-size error in mm grows with the board, but the relative error stays about the same (a fixed pixel error is more mm on a bigger board).
  - **S3** At 0.31 m, the board sits about 27 px from the image limits, so the board is sometimes not found or needs a retry.
  - **S4** At 0.10 m, the board is found, but the marks (~2.3 cm) run into the grid lines. The mark reader skips a 15 % margin per cell, so some marks may be missed.
  - **S5** Out of bounds (`tip_center`, `tip_quarter`, `front_A_quarter`), cells outside the shared area are not drawn or are drawn in the wrong place. A failed IK is not detected, so the arm may also move strangely or hit something.
  - **S6** At `tip_center`, the game may already fail at the look: the view pose may be out of reach, or the camera may not see the whole board (it is farthest from B).
- **Metrics:** `vision_log.csv` (board found, centre / size error, marks correct), stroke completeness from the end-of-game screenshot, pen gap from the console.

### Experiment 2 — Lighting
The game uses light in two places: **finding the board** (grayscale, Canny with fixed thresholds 50 / 150, then contours: needs *brightness contrast*) and **reading the marks** (HSV, S > 100 and V > 50, red / blue hue: needs *colour*). **Drawing** never uses the camera; light can only affect it through a wrong board estimate.

**Hypotheses**
- **H1** Dim light: the board is lost first, below about 20 % image brightness (edge strength scales with brightness; fixed Canny thresholds).
- **H2** Dim light: marks are missed when the ink's V drops below 50. Whether H1 or H2 fails first is measured.
- **H3** Bright light: the table washes out toward white, the board's outline is lost and only a cell (or the Hough grid) is found.
- **H4** Bright light: the ink loses saturation (S < 100), so marks are missed.
- **H5** Warm and cool light do not change the result.
- **H6** Pure-colour light: the board is still found (grayscale), but marks are misread: red light → every cell X, blue → every cell O, green → no marks.
- **H7** Pure blue light may also lose the board (blue weighs 0.11 in grayscale, so the image is effectively dark).
- **H8** Shadows: cells in shadow are misread, and a hard shadow edge can cut the board's outline.
- **H9** Oblique light behaves like dimming (light on the table ∝ cos of the angle).
- **H10** Uneven light (a spotlight) and fog do not matter much (Canny is local).
- **H11** Light does not change drawing quality (pen gap, complete strokes); drawing goes wrong only when the board is lost **and** is not where the robots expect it.

**Conditions** (0.24 m board, one full `turn_test` game each; `lighting_condition` in `test_world_parameters.json`):
1. Brightness: `level` 0.00 / 0.25 / 1.00 / 4.00 / 8.00, then one more level between the last that works and the first that fails (H1–H4). `level_0.00` still has the background light.
2. Colour: warm, cool, red, green, blue (H5–H7).
3. Direction and shadows: light 30° / 60° / 75° from vertical, and 60° with shadows (H8, H9).
4. Uneven light and fog: one oblique SpotLight; Fog with 3 m and 1 m visibility (H10).
5. Drawing: one failing condition from each of 1–3, with the board moved 3 cm from where the robots are told it is (H11).
About 20 games.

**Metrics.** These come from `vision_log.csv` (one row per look, with a `lighting` column):
- board found;
- centre / size / yaw error;
- `edge_strength`;
- marks correct, and which cells are wrong (`seen` vs `logged`).

Measured offline from the saved wrist-camera frames:
- board and table gray level, so results can be plotted against real image brightness (the light level is not the image brightness, because the background light stays on);
- HSV vs BGR thresholds on the same frames.

The game also saves an end-of-game 3D screenshot (`exportImage`) for stroke quality and the slides. Each hypothesis has a prediction that can fail; a wrong prediction is a result too (e.g. if `level_0.25` still works because of the background light).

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

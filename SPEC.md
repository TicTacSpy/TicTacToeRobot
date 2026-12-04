# TicTacToeRobot — Project Spec & Build Plan

CS 580 Final Project · Team: Riley Howardsmith, Emma Zhang, Runyu Zhang

---

## 1. Goal

Two UR5e arms in Webots play a full game of tic-tac-toe on a shared board.
Robot **A** draws **X** in red, robot **B** draws **O** in blue. They take turns until one wins or the board is full.

On every turn, the active robot:
1. Moves to an overhead viewpoint and takes a picture of the board (**perception**).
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

| Proposal promise | Status | Where |
|---|---|---|
| Two UR5e arms | ❌ One arm only | [worlds/TicTacToeRobot.wbt](worlds/TicTacToeRobot.wbt) |
| Board + drawing X / O | ❌ No board (just a grey `Plane`), no drawing | `Transform` at (-0.1, 2.75, 0.7) |
| Red/blue pens in holders | ❌ Only red/blue cubes and a crate (homework leftovers) | |
| Inverse kinematics (Newton-Raphson) | ✅ Done: Jacobian pseudo-inverse, iterative | [inverse_kinematics.py](controllers/ur5e_controller/inverse_kinematics.py) |
| Forward kinematics | ✅ Done | [kinematic_helpers.py](controllers/ur5e_controller/kinematic_helpers.py) |
| Trajectory generation | ✅ Cubic joint-space interpolation, 0.5 rad/s limit | [trajectory_generation.py](controllers/ur5e_controller/trajectory_generation.py) |
| Perception (thresholding) | 🟡 BGR color mask + visual servoing to a blob; no board detection | [computer_vision.py](controllers/ur5e_controller/computer_vision.py) |
| RRT path planning | ❌ Not started | |
| Game logic / turn taking | ❌ Not started | |
| Experiments (board size, lighting) | ❌ Not started | |

The state machine in [your_code_here.py](controllers/ur5e_controller/your_code_here.py) is still the pick-and-place homework (`box_held`, crate, etc.).
It will be **replaced**. Its helpers (`setSegment`, `isPositionEquivalent`, `getIkTrajectory`) are reused.

Useful facts about the existing world:
- Robot A base: translation `(0, 2.2, 0.7)`, rotated +90° about z. The table top is at z ≈ 0.70.
- Wrist camera: 640×480, FOV 1.0472 rad (60°), so the focal length is f ≈ 320 / tan(30°) ≈ **554 px**.
- The robot node already has `supervisor TRUE`, so the Supervisor API can read ground truth for experiments.
- The world has no explicit light node; lighting currently comes from `TexturedBackground`.

---

## 3. Known Difficulties & Mitigations

| # | Difficulty | Why it matters | Mitigation |
|---|---|---|---|
| D1 | **Drawing in Webots requires a `Pen` device**, and ink only shows on objects that have a **texture** (`ImageTexture`) | A plain `Material` plane (like the current board) will not show any ink | Build the board as a `Solid` with an `ImageTexture` (white board with a black grid). Mount the `Pen` in the gripper `toolSlot`. Test this **first**. Check `Pen` fields: `inkColor`, `leadSize`, `maxDistance`, and which axis it paints along |
| D2 | **Current color thresholds only work on emissive objects** | Cubes use `emissiveColor`, so a narrow BGR range `[0,0,110]–[10,10,255]` works. Pen ink is lit by the scene, so these thresholds break, especially in the lighting experiment | Switch to **HSV** thresholds (red wraps around H=0, so use two ranges) and use a pixel-ratio threshold per cell |
| D3 | **Robot B's base frame** | FK/IK work in the robot's base frame. B sits across the table, rotated 180° relative to A | One `world_to_base(p, robot_name)` helper. Both robots run the **same controller** and branch on `robot.getName()` |
| D4 | **Turn-taking between two controller processes** | Each Webots robot runs its own process, so they share no memory | `Emitter`/`Receiver` on a shared channel. Message: `"DONE <A\|B> <row> <col>"` |
| D5 | **Simulation speed** | `joint_limit = 0.5 rad/s` → 0.008 rad/tick. A game can have up to 9 moves, each with several strokes, which takes minutes of sim time | Raise `joint_limit` for the demo if the motion stays stable. Speed up the video in editing |
| D6 | **Pixel → world mapping** | Drawing needs cell centers in world coordinates, not pixels | **Option A (MVP):** the board pose is known (fixed in the world), so cell centers are computed directly and the camera only decides occupancy. **Option B:** pinhole projection using f ≈ 554 px, known camera height and a downward-looking camera. **Option C:** reuse the existing visual-servo loop to center the camera over the cell, then apply the camera→pen offset |
| D7 | **Pen contact height** | Too high → no ink. Too low → the arm pushes into the table and IK/physics misbehave | Set `maxDistance` to a few mm. Calibrate a `PEN_DOWN_Z` once and a `PEN_UP_Z` about 3–5 cm higher. Mark the pen tip with its own TCP offset |
| D8 | **Picking up a pen from a holder** | Grasping thin objects is hard in sim. The gripper/pen contact can slip | **Stretch goal.** MVP: the pen is attached at startup. Write it up as a simplification |
| D9 | **RRT** | Promised in the proposal, but the table has almost no obstacles and joint-space collision checking takes a lot of work | **Stretch goal.** Cartesian-space RRT around simple box/sphere obstacles (pen holder, the other arm's area), then IK at each waypoint. The rubric only needs ≥2 course topics; kinematics + perception already cover that |
| D10 | `__pycache__/` is committed | Noisy diffs and merge conflicts | Add a `.gitignore` and `git rm -r --cached` the pycache folders |

---

## 4. System Design

### 4.1 World layout (proposed — confirm at kickoff)

| Object | Position (world) | Notes |
|---|---|---|
| Robot A (X, red) | `(0, 2.2, 0.7)`, rot z +90° | Existing |
| Robot B (O, blue) | `(0, 3.3, 0.7)`, rot z −90° | New; faces A across the board |
| Board | center `(-0.1, 2.75, 0.701)`, ~0.24 × 0.24 m | Textured `Solid`; cell size ≈ 8 cm. Both bases are ~0.56 m away (UR5e reach ≈ 0.85 m) |
| Pen holders (stretch) | Beside each robot | Only needed for D8 |
| Light | `DirectionalLight` or `TexturedBackgroundLight` | Its intensity is the variable in Experiment 2 |

Remove the crate and the two cubes.

### 4.2 Modules (all in `controllers/ur5e_controller/`)

| File | Owner | Responsibility | Interface |
|---|---|---|---|
| `game_logic.py` *(new)* | P3 | Board state, winner check, move choice | `winner(board) -> 'X'\|'O'\|'draw'\|None`, `choose_move(board, mark) -> (r, c)` using minimax. A uses minimax; B uses minimax or random so games don't always tie |
| `board_perception.py` *(new)* | P2 | Turns a camera image into board state | `perceive_board(img_bgr) -> board[3][3]` with entries `'X'`/`'O'`/`None`. Optional: `detect_grid(img) -> 4 corners in pixels` |
| `drawing.py` *(new)* | P3 | Strokes for each mark | `mark_strokes(center_xy, mark, size) -> list[list[(x, y)]]`. X = 2 diagonal strokes; O = one closed 16-point polygon |
| `frames.py` *(new)* | P1 | Coordinate transforms | `world_to_base(p, name)`, `base_to_world(p, name)`, `cell_center_world(r, c)` |
| `your_code_here.py` | P1 + P3 | New turn-based state machine (below) | Keeps the `getRobotCommand(tt, current_q, img)` signature |
| `ur5e_controller.py` | P1 | Device setup: add `Pen`, `Emitter`, `Receiver`; pass the robot name in | |
| `experiments/` *(new)* | P2 | Scripts and CSV output | See §6 |

### 4.3 State machine (per robot)

```
WAIT_TURN ──(my turn)──► GO_TO_VIEW ──► PERCEIVE ──► CHOOSE_MOVE
     ▲                                                   │
     │                                                   ▼
SIGNAL_DONE ◄── RETURN_HOME ◄── DRAW (stroke loop: approach → pen down → trace → pen up)
     │
     └──(winner or full board)──► GAME_OVER
```

- A moves first. Each robot keeps its own copy of the board from perception, and the `DONE` messages are a cross-check.
- `DRAW` reuses `getIkTrajectory` between waypoints. For each stroke: pen-up approach, pen-down at the start point, trace the points, pen-up.

### 4.4 Message format (Emitter/Receiver, channel 1)

```
DONE <A|B> <row> <col>     # turn finished
OVER <X|O|draw>            # game over
```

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

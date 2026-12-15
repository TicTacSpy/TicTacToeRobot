# Experiments runbook: how to run and record them

This is a step-by-step guide for running the two experiments in Webots and sending the results back in one format. SPEC.md §6 has the design and the hypotheses: S1–S6 for board size, H1–H11 for lighting.

- **Experiment 1, board size × position:** 6 games, `S01`–`S06` (3 sizes × 2 positions).
- **Experiment 2, lighting:** 5 games, `L01`–`L05`.

Each condition is **one full game**: about 2 minutes of game plus 2–3 minutes of recording, so about **45–55 minutes** for all 11 games (two people: about 25 minutes each). Fast mode (⏩) shortens the game part.

This is a reduced set: SPEC §6 lists more conditions (out-of-bounds positions, more light levels and colours) that are not run this time.

---

## 1. Setup (once)

1. Pull the branch with the experiment code:
   ```
   git fetch origin
   git switch exp/lighting      # or dev, once exp/lighting is merged
   git pull
   ```
2. Open `worlds/TicTacToeRobot.wbt` in Webots. Both robots' `controllerArgs` must be `["turn_test"]`, which is the default in the world file.
3. Create the results folder (`output/` is not tracked by git):
   ```
   mkdir -p output/results
   ```
4. Copy the results sheet and fill it in as you go:
   ```
   cp docs/experiment_results_template.csv output/results/results.csv
   ```
   Every condition already has a row with its ID and settings. You only fill in the observation columns (section 4).

## 2. Each game, step by step

1. **Set the condition.** Open `controllers/ur5e_controller/experiment/test_world_parameters.json` and paste the JSON for the condition (section 3), for example:
   ```json
   {"trust_camera": true, "run_id": "S01", "board_size_m": 0.21, "board_center_xy": [0.0, 2.75], "lighting_condition": "level_1.00"}
   ```
   `run_id` is written on every row of `vision_log.csv`, so the summary knows which condition a game was.
   `"trust_camera": true` makes the robots **play from the board the camera sees**. Each move is chosen from it, and the game ends when the camera's board shows a win or a full board. This is what the experiments test: if the camera misreads the board, the game really goes differently. Don't turn it off.
2. **Clear the last game's output.** `vision_log.csv` keeps appending, so start each game with an empty folder:
   ```
   rm -rf output/game
   ```
3. **Reload the world:** File → **Reload World** (⇧⌘R / Ctrl+Shift+R). When Webots asks, **do not save** the world. Reloading also resets the 3D view to the fixed viewpoint, so all screenshots are taken from the same angle.
4. **Check the start.** The console should print
   `[world_params] run_id=…, board_size_m=…, board_center_xy=[…], trust_camera=True, lighting_condition=…`
   with your values, and the board should be in the expected place.
5. **Run** ▶ (real time) or ⏩ (fast). Don't move the 3D view.
6. **Wait for the end:** `[turn_test] game over: …` appears, the winner raises its arm, and both pens are put back. If nothing has moved for about 1 minute (the arm is stuck), stop and write `stuck` in `arm_problem`.
7. **Check the end screenshot.** When each arm has put its pen back, the game saves the 3D view by itself as `output/game/end_A.png` / `end_B.png`. The console prints `[experiment] end of game: 3D view saved to …`. Open the later one and check it shows the board. If it is black (this can happen in fast mode) or missing, pause ⏸, take one by hand with File → **Take Screenshot…**, and save it as `screenshot.png`.
8. **Save the console:** click in the Webots console, select all, copy, and paste it into a text file named `console.txt`.
9. **Move the game's output into the condition's folder** (use the condition ID):
   ```
   mv output/game output/results/S01
   mv ~/Desktop/console.txt output/results/S01/    # wherever you saved it
   ```
   The folder then holds `vision_log.csv`, the wrist-camera frames `move*_A.png` / `move*_B.png`, `end_A.png` / `end_B.png` and `console.txt`.
10. **Fill in the condition's row** in `output/results/results.csv` (section 4).

**When you have finished all games**, put the parameters file back and don't commit it:
```
git checkout -- controllers/ur5e_controller/experiment/test_world_parameters.json
```

## 3. Conditions

### Experiment 1: board size × position (normal light `level_1.00`)

Sizes:
- 0.31 m: the largest board the wrist camera sees whole.
- 0.21 m: 2/3 of that.
- 0.10 m: 1/3 of that.

Positions:
- `center`: midway between the two robots.
- `corner`: the corner of the largest rectangle inside both arms' shared workspace, on A's (red) side, to A's left.

The workspace and the boards are drawn in `output/experiments/workspace.png`. To make it, run `.venv/bin/python -m controllers.ur5e_controller.experiment.workspace`.

| ID | size (m) | position | JSON | tests (SPEC §6) |
|---|---|---|---|---|
| S01 | 0.21 | center | `{"trust_camera": true, "run_id": "S01", "board_size_m": 0.21, "board_center_xy": [0.0, 2.75], "lighting_condition": "level_1.00"}` | S1; also the **baseline** for the lighting games |
| S02 | 0.21 | corner | `{"trust_camera": true, "run_id": "S02", "board_size_m": 0.21, "board_center_xy": [-0.335, 2.615], "lighting_condition": "level_1.00"}` | S1 |
| S03 | 0.31 | center | `{"trust_camera": true, "run_id": "S03", "board_size_m": 0.31, "board_center_xy": [0.0, 2.75], "lighting_condition": "level_1.00"}` | S1, S2, S3 |
| S04 | 0.31 | corner | `{"trust_camera": true, "run_id": "S04", "board_size_m": 0.31, "board_center_xy": [-0.285, 2.665], "lighting_condition": "level_1.00"}` | S1, S3 |
| S05 | 0.10 | center | `{"trust_camera": true, "run_id": "S05", "board_size_m": 0.1, "board_center_xy": [0.0, 2.75], "lighting_condition": "level_1.00"}` | S2, S4 |
| S06 | 0.10 | corner | `{"trust_camera": true, "run_id": "S06", "board_size_m": 0.1, "board_center_xy": [-0.39, 2.56], "lighting_condition": "level_1.00"}` | S4 |

Run `S01` first. It is the easiest condition, and it checks that the board really moves to `board_center_xy`.

### Experiment 2: lighting (board 0.21 m at the centre, the same as S01)

Every lighting game uses this JSON with the condition's `run_id` and `lighting_condition`:
```json
{"trust_camera": true, "run_id": "<ID>", "board_size_m": 0.21, "board_center_xy": [0.0, 2.75], "lighting_condition": "<condition>"}
```
The normal-light baseline is **S01**; don't run it again.

| ID | `lighting_condition` | what changes | tests (SPEC §6) |
|---|---|---|---|
| L01 | `level_0.00` | main light off; only the background light remains | H1, H2 (too dark) |
| L02 | `level_8.00` | 8× the normal light | H3, H4 (too bright) |
| L03 | `cool` | bluish light | H5 |
| L04 | `red` | pure red light | H6 |
| L05 | `shadows` | light straight down (as normal), with shadows on: the arm's shadow falls on the board. (60° with shadows was tried first: the shadows fell beside the board, so it was replaced.) | H8 |

## 4. What to record in `results.csv`

One row per condition. The ID and settings columns are already filled in. Fill in:

| column | values | how to tell |
|---|---|---|
| `date` | e.g. 2026-12-15 | |
| `runner` | your name | |
| `completed` | yes / no | `yes` if `game over` appeared and both pens are back in their holders |
| `winner` | X / O / draw / none | the result the robots announced, from `[turn_test] game over: X (…)`; `none` if the game did not finish |
| `move_log_result` | X / O / draw / not over | the result of the moves actually drawn, from `… \| move log says: …` on the same line. It differs from `winner` when the camera misread the board |
| `marks_drawn` | number | marks (X or O) you can see on the paper in the screenshot |
| `marks_complete` | all / some_broken / none | `some_broken` if any X or O has gaps or missing strokes |
| `marks_in_cells` | yes / no | `no` if any mark crosses into another cell or is off the board |
| `board_not_found` | number | console lines with `BOARD NOT FOUND` |
| `look_retries` | number | console lines with `no board found, looking again` |
| `size_rejected` | number | console lines with `rejected implausible board size` |
| `perception_errors` | number | console lines with `PERCEPTION ERROR` (the camera read the marks wrong) |
| `arm_problem` | none / stuck / strange_motion / collision | anything odd about the arms |
| `minutes` | number | roughly how long the game took |
| `notes` | free text | anything else, e.g. "B's pen fell", "board partly off the image" |

To count console lines, search `console.txt`, e.g. `grep -c "PERCEPTION ERROR" output/results/L04/console.txt`.

## 5. What to send back

Zip the whole `output/results/` folder:
```
cd output && zip -r results_<your-name>.zip results && cd ..
```
The zip has `results.csv` and one folder per condition (`vision_log.csv`, wrist-camera frames, `screenshot.png`, `console.txt`). If you only ran part of the conditions, that's fine: leave the other rows empty.

## 6. Summary (after the games)

Run this from the repo (on the runner's machine, or ours after unzipping):
```
.venv/bin/python -m controllers.ur5e_controller.experiment.summarize_results
```
It keeps the two experiments apart and writes four files into `output/results/`:

| Experiment | Table | Contact sheet |
|---|---|---|
| 1. board size × position (S01–S06) | `summary_board_size.csv` | `sheet_board_size.png` |
| 2. lighting (S01 as the normal-light baseline, then L01–L05) | `summary_lighting.csv` | `sheet_lighting.png` |

In each contact sheet, every row is one game: its label, the end-of-game 3D view, and A's last wrist-camera frame.

**Experiment 1 table:**
- found rate;
- centre error, mean and max;
- size error, in mm and as a % of the board;
- yaw error;
- marks read correctly;
- from `results.csv`: completed, marks drawn / complete / in cells, arm problems.

**Experiment 2 table:**
- image brightness (mean gray of the wrist frames);
- edge strength;
- found rate;
- centre error;
- marks read correctly and misread cells;
- from `results.csv`: completed, broken marks, perception errors.

## 7. Notes
- **Never save the world** when Webots asks. The experiment changes the board and the light through the Supervisor at startup, and saving would store those values in the world file.
- Some conditions may fail: the 0.10 m board (`S05`, `S06`) and extreme light (`L01`, `L02`, `L04`). That is a result too. Record what happens; don't try to fix it.
- If Webots crashes or a robot is stuck, note it in `notes`. You may rerun the condition once and say so in `notes`.
- Don't commit `test_world_parameters.json` or anything in `output/`.

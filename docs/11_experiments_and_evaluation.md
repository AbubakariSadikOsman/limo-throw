# 11. Experiments and evaluation

Goal from the proposal: compare predicted and actual landing positions and
measure accuracy across target distances.

## Step 1: Calibrate the arm (do this first)

You need three numbers for `params.yaml`.

### 1a. Maximum joint speed (`qd_max_deg_s`, `deg_s_at_100pct`)

Slow, safe test with the arm clear of obstacles:

```python
import time
from pymycobot import MyCobot280
arm = MyCobot280("/dev/rfcomm0", 115200)
for speed in (20, 40, 60, 80, 100):
    arm.send_angles([0, 0, 0, 0, 0, 0], 50); time.sleep(3)
    a0 = arm.get_angles()
    t0 = time.time()
    arm.send_angles([60, 0, 0, 0, 0, 0], speed)      # only joint 1 moves
    while arm.is_moving():
        time.sleep(0.01)
    dt = time.time() - t0
    print(speed, "% ->", 60 / dt, "deg/s average over 60 deg")
```

Repeat for joints 2-4 (smaller moves where needed). The average over the move
under-estimates peak speed; record it as a lower bound and use the largest
value as `deg_s_at_100pct`. For `qd_max_deg_s` use a value you have seen safely.
Record the table in the report.

### 1b. Release latency (`release_latency_s`)

Film the gripper in slow motion (phone 120/240 fps) while sending the open
command, or compare the timestamp of the command with the frame where the
fingers start to open. Repeat 10 times; use the mean and report the standard
deviation (this is your timing jitter, important over Bluetooth).

### 1c. Object release behaviour

Check that the object leaves the gripper cleanly (no dragging on a finger).
Different colours of identical objects should behave the same; verify.

## Step 2: Measure the geometry

Measure and record: the release point in the base frame, the box centres, and
the height of the box opening relative to the base (`box_top_z`). Errors here
translate directly into landing error: 1 cm in `h` or `d` is about 1 cm of
landing error.

## Step 3: Experiment protocol

For each box distance (at least three distances):

1. Choose 10 trials per distance (more is better).
2. Same object, same grasp position for the first block; then vary colour and pick position.
3. Command the throw via `throw_target`. Do not hand-tune between trials of the same block.
4. Record where the object first lands relative to the box centre (`landed_x_cm` along the throw direction, `landed_y_cm` sideways) and whether it ended inside the box (`hit`).
5. Log the planner's prediction (`predicted_distance_cm`) from the node log or `projectile.landing_distance`.
6. Record in the CSV: `data/throw_log_template.csv`.

Landing position tips: stick a tape measure along the throw line; film from above
or from the side; mark first contact with a light dusting of flour or
a sheet of paper under a thin layer of powder.

## Step 4: Analyse

```bash
python3 scripts/analyze_results.py data/my_runs.csv
```

Output per distance: number of trials, hit rate, mean landing offsets, radial RMS
error and mean prediction error (actual − predicted distance). Figure:
`docs/figures/fig_results.png`.

## Metrics to report

| Metric | Definition |
|--------|------------|
| Hit rate | trials ending inside the box / total |
| Radial landing error (RMS) | √mean(dx² + dy²), cm |
| Systematic error | mean dx, dy: shows bias that calibration can remove |
| Random error | standard deviation of dx, dy: timing jitter, release scatter |
| Prediction error | actual distance − model distance, per target distance |

## Step 5: Reduce error (in this order)

1. **Remove bias:** if the mean prediction error is consistent, fit a correction `d_actual ≈ a · d_pred + b` and apply it inside `plan_throw` (or scale the speed). This is a simple version of the "residual physics" idea in TossingBot (Zeng et al. 2019): physics gives the prior, measured data corrects it.
2. **Reduce timing jitter:** use USB instead of Bluetooth; compare the spread of `landed_x` for both (a nice experiment for the report).
3. **Add drag/spin:** only if residuals correlate with distance or object shape.
4. **Tune release pose:** a release pose with higher tip-speed gain (docs/08) lowers needed joint speed and hence variability.

## Ablation ideas

- Bluetooth vs. USB timing spread.
- Fixed angle (45°) vs. minimum-speed angle.
- Prediction with and without the calibration correction.
- Light vs. heavier object (torque limit effects).

Next: [12_troubleshooting.md](12_troubleshooting.md)

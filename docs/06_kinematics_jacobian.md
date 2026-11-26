# 06. Kinematics and Jacobian

Code: `src/cobot_throw/cobot_throw/kinematics.py`. Reference: Siciliano et al.,
*Robotics: Modelling, Planning and Control*, chapters 2 and 3.

## Forward kinematics

Standard (distal) Denavit-Hartenberg convention. For joint `i`:

```
T_i = Rz(θ_i + offset_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)
T_0^6 = T_1 T_2 T_3 T_4 T_5 T_6        (tool pose in the base frame)
```

Starting DH table (mm and rad) used in the code:

| i | α_i | a_i | d_i | θ offset |
|---|-----|-----|-----|----------|
| 1 | π/2 | 0 | 131.22 | 0 |
| 2 | 0 | −110.4 | 0 | −π/2 |
| 3 | 0 | −96.0 | 0 | 0 |
| 4 | π/2 | 0 | 63.4 | −π/2 |
| 5 | −π/2 | 0 | 75.05 | π/2 |
| 6 | 0 | 0 | 45.6 | 0 |

**These are starting values from commonly published tables, not guaranteed for
your unit.** Verify them in Step 1 below and note the result in your report.

## Step 1: Verify the model against the real arm

With the arm connected (docs 03-04):

```bash
python3 scripts/verify_dh.py --port /dev/rfcomm0 --poses 8
```

Move the arm by hand (or with myStudio) to 8 different poses; the script
compares `fk(q)` with the controller's own `get_coords()`.

- Small, random errors (a few mm): model is good.
- Constant offset: adjust the base height `d1` or set `TOOL_OFFSET` for your gripper tip.
- Large, pose-dependent errors: fix a link length or offset in `DH_*`, or the
  frame/axis convention differs from the one assumed.

Use `--free` only if you can support the arm, since it releases the servos.

## Jacobian and velocity analysis

The geometric Jacobian maps joint velocities to tool velocity:

```
[ v ]   [ Jv ]
[ ω ] = [ Jw ] q̇ ,    column j:  Jv_j = z_{j-1} × (p_e − p_{j-1}),   Jw_j = z_{j-1}
```

`kinematics.jacobian(q)` returns the 6×6 matrix. The tests check it against
finite differences of `fk`.

For throwing only the linear part matters: the object leaves with the tool tip
velocity `v = Jv(q_release) q̇`. Because the arm has 6 joints and the throw
needs only 3 velocity components, there are infinitely many `q̇`; the planner
picks the one that minimises the PEAK joint speed (docs/08).

Near singularities (arm fully stretched, wrist aligned) `Jv` loses rank and a
given tip velocity needs huge joint velocity. The planner rejects such poses.

## Inverse kinematics

`kinematics.ik(T_target, q0, pos_only=False)` uses damped least squares:

```
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
```

- `pos_only=True` solves only for position (3 equations), leaving orientation and
  redundancy free. The throw planner uses this for the release point.
- Joint limits are enforced by clipping. Check them with
  `arm.get_joint_min_angle(i)` / `get_joint_max_angle(i)` and edit
  `JOINT_LIMITS_DEG`.
- IK is local: the answer depends on the start `q0`. The planner tries many start
  configurations and keeps the best (docs/08).

## What to put in the report

1. DH table, and how you verified it (RMS error from `verify_dh.py`).
2. Reachable workspace plot (sample random joint angles within limits, plot `fk` positions).
3. Jacobian singularities and manipulability near the release pose.
4. A comparison of your IK result with MoveIt's for the same target (docs/09).

Next: [07_dynamics_trajectory.md](07_dynamics_trajectory.md)

# 08. Projectile motion and throw planning

Code: `projectile.py`, `throw_planner.py`.

## Projectile equations (no drag)

Release at height `h` above the box opening, horizontal distance `d` to the
box centre, release angle `θ` above horizontal, speed `v`:

```
x(t) = v cosθ · t
y(t) = h + v sinθ · t − ½ g t²
landing (y = 0):   v² = g d² / ( 2 cos²θ · (h + d tanθ) )
flight time:       t_f = ( v sinθ + √(v² sin²θ + 2 g h) ) / g
```

Functions: `required_speed`, `flight_time`, `landing_distance`,
`best_angle` (angle that minimises `v`, which also minimises joint speeds),
`velocity_vector` (release velocity in the base frame given the azimuth).

![projectile paths](figures/fig_projectile.png)

Ideal projectile ignores air drag and spin. For small, heavy-ish objects over
20-40 cm this is a good start; the residual between prediction and landing is
exactly what you measure in docs/11 (and what TossingBot learns as "residual
physics", Zeng et al. 2019).

## Planning pipeline (`plan_throw`)

1. **Geometry:** from release point and box centre get `d`, azimuth and `h`.
2. **Angle and speed:** `best_angle` → `θ`, `v`. Optionally fix `θ` with `fixed_theta_deg`.
3. **Release velocity vector:** `v_vec = [v cosθ cosφ, v cosθ sinφ, v sinθ]`.
4. **Release pose:** multi-start IK finds several joint solutions for the release point (kept 5° away from joint limits). For each, `minimax_qd` finds the joint velocities that produce `v_vec` while minimising the peak joint speed. The solution with the lowest peak joint speed wins.
5. **Feasibility:** if the peak joint speed at release exceeds `qd_max`, the plan is rejected with the maximum achievable release speed reported.
6. **Wind-up trajectory:** shortest quintic from the start pose to `(q_r, q̇_r)` that respects `qd_max` over the whole motion.
7. **Torque check:** `inverse_dynamics` along the trajectory → `tau_peak`.

## Feasibility: what the model says

![feasibility](figures/fig_feasibility.png)

With the default release point (x=12 cm, z=20 cm above the box opening) and an
assumed joint limit of 300 deg/s, the model says the arm can throw about 18 cm
beyond the release point; farther needs more tip speed than the joints can
give. At 150 deg/s, essentially nothing is reachable. So **the two numbers
that decide your project are the real maximum joint speed and the release
geometry.** Measure the first (docs/11); choose the second to help you:

- Higher release point above the box: needs less speed for the same distance.
- Release point closer to the arm's maximum extension in the throw direction: larger tip-speed gain per joint speed.
- Lighter objects: less torque; the speed limit is usually the servo speed, not torque.
- Box distances scaled to what is feasible (state this assumption in the report).

## Running the planner

Offline:

```bash
python3 scripts/simulate_throw.py --qd-max-deg 300 --release 0.12 0 0.20 --box-top-z 0.0
```

In ROS 2 (driver running):

```bash
ros2 run cobot_throw throw_node --ros-args --params-file ~/ws/src/cobot_throw/config/params.yaml
ros2 topic pub --once /throw_target std_msgs/msg/Float32MultiArray "{data: [0.30, 0.0]}"
```

`throw_node` publishes `throw_macro` = release joint angles (deg), speed %,
release delay. Release delay = planned wind-up time − `release_latency_s`.
Set `release_latency_s` from your gripper calibration (docs/11).

## Using the planner on the real robot, step by step

1. Fix `release_xyz` and `box_top_z` for your layout; measure them.
2. Calibrate `deg_s_at_100pct` and `release_latency_s` (docs/11).
3. Dry-run (`dry_run:=true`), check the log line (`v=… theta=… speed=…%`).
4. Throw at the closest box with a soft object at low speed limit; look at where it lands.
5. Record results; compare with `predicted_distance_cm` (`landing_distance`).

Next: [09_simulation_gazebo_moveit.md](09_simulation_gazebo_moveit.md)

# 09. Simulation: offline first, then Gazebo and MoveIt

The project plan is "model and simulate first, then run on the robot". Do it in
three layers, each one catching different mistakes.

## Layer 1: Offline Python simulation (already working)

```bash
python3 scripts/simulate_throw.py --qd-max-deg 300
```

Produces `docs/figures/fig_projectile.png`, `fig_joint_trajectory.png` and
`fig_feasibility.png`. Use it to choose release geometry and box distances
before touching hardware. Change `--release`, `--box-top-z`, `--distances`.

## Layer 2: RViz with the official model (kinematics check)

1. Get the myCobot 280 description from Elephant Robotics' ROS 2 repository
   (search GitHub for `elephantrobotics mycobot_ros2`; the package names and
   branches change between releases, so follow its README for Humble).
2. Clone it into the same workspace and build:
   ```bash
   cd ~/ws/src && git clone <repo-url-from-README>
   cd ~/ws && rosdep install --from-paths src -y --ignore-src
   colcon build --symlink-install && source install/setup.bash
   ```
3. Launch the display launch file from that package (its README names it) and
   move the joints with the joint-state GUI.
4. Compare: for the same joint angles, the RViz end-effector position vs.
   `kinematics.fk(q)`. They should agree within a few mm. Differences show
   where your DH table needs fixing (docs/06).
5. Pull masses and inertias from the URDF `<inertial>` tags into
   `dynamics.LINK_MASSES` (and use them to replace the isotropic inertia).

## Layer 3: MoveIt 2 and Gazebo

Use MoveIt for collision-free pick-and-place (approach, grasp, lift), and your
own planner for the throw itself. MoveIt does not know about ballistic release.

1. Launch the MoveIt config from the official package (README).
2. In RViz, plan from the home pose to a pre-grasp pose above an object, then
   to the grasp pose. Note the joint solutions it returns.
3. Compare with `kinematics.ik` for the same Cartesian target: this is a good
   IK validation figure.
4. For Gazebo: spawn the arm with the URDF and `ros2_control` (check the
   package for a `gazebo` launch file). Simulated joint speed limits in the
   URDF are usually generous, so Gazebo will accept throws the real arm cannot
   do. Edit the URDF `<limit velocity=...>` to your measured limit before trusting it.
5. Simulate the throw: publish the same `joint_cmd`/`throw_macro` flow; add a
   small sphere with the object's mass and release it by detaching or by
   opening the gripper joint at the planned time.

## Suggested simulation experiments for the report

| Experiment | Output |
|-----------|--------|
| FK and IK accuracy vs. official model | Error table |
| Jacobian-based tip speed vs. numerical differentiation of FK | Plot |
| Throw distance prediction vs. Gazebo landing | Scatter plot |
| Effect of release height, angle and payload on needed joint speed and torque | Parametric plots |
| Effect of release timing error (±10, ±20, ±50 ms) on landing distance | Sensitivity plot |

The last one is cheap: `landing_distance` with a shifted release time moves the
object along the arm's tip path; at about 1 m/s a 20 ms error is about 2 cm at
the release point. It tells you whether Bluetooth jitter matters.

Next: [10_vision_colour_sorting.md](10_vision_colour_sorting.md)

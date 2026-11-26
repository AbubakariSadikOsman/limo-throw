# LIMO Cobot Throwing: kinematic and dynamic modelling (Python 3 + ROS 2)

A stationary AgileX LIMO Cobot (myCobot 280, 6-DOF) picks up identical coloured
objects and throws each into the box of its colour at a different distance.
This project contains the maths, code, simulation scripts and step-by-step
guides to get from an empty laptop to measured throwing accuracy.

## Read the docs in this order

| # | File | What you do |
|---|------|-------------|
| 1 | [docs/01_hardware_and_safety.md](docs/01_hardware_and_safety.md) | Check equipment, set up the safe workspace |
| 2 | [docs/02_laptop_setup.md](docs/02_laptop_setup.md) | Ubuntu 22.04, ROS 2 Humble, VS Code, build the package |
| 3 | [docs/03_bluetooth_pairing.md](docs/03_bluetooth_pairing.md) | Pair the arm, create `/dev/rfcomm0` |
| 4 | [docs/04_connection_test.md](docs/04_connection_test.md) | Read-only test with pymycobot |
| 5 | [docs/05_ros2_driver.md](docs/05_ros2_driver.md) | Run the ROS 2 driver node (dry-run first) |
| 6 | [docs/06_kinematics_jacobian.md](docs/06_kinematics_jacobian.md) | FK, IK, Jacobian; verify the DH model on the real arm |
| 7 | [docs/07_dynamics_trajectory.md](docs/07_dynamics_trajectory.md) | Lagrangian model, quintic trajectories |
| 8 | [docs/08_projectile_throw_planning.md](docs/08_projectile_throw_planning.md) | Projectile maths to release pose and joint velocities |
| 9 | [docs/09_simulation_gazebo_moveit.md](docs/09_simulation_gazebo_moveit.md) | Offline simulation, then Gazebo and MoveIt |
| 10 | [docs/10_vision_colour_sorting.md](docs/10_vision_colour_sorting.md) | RGB-D colour detection and hand-eye calibration |
| 11 | [docs/11_experiments_and_evaluation.md](docs/11_experiments_and_evaluation.md) | Calibrate, run trials, analyse accuracy |
| 12 | [docs/12_troubleshooting.md](docs/12_troubleshooting.md) | Symptom to fix table |
| 13 | [docs/13_five_week_plan.md](docs/13_five_week_plan.md) | Suggested schedule and report outline |

## Layout

```
limo_throw/
  docs/                 step-by-step guides + figures/
  scripts/              setup, Bluetooth, connection test, DH check, simulation, analysis
  src/cobot_throw/      ROS 2 (ament_python) package
    cobot_throw/        kinematics, dynamics, trajectory, projectile, throw_planner,
                        driver_node, throw_node, vision_node
    config/params.yaml  node parameters (MEASURE/CALIBRATE values marked)
    launch/             throw_system.launch.py
    test/               pytest unit tests
  data/                 throw_log_template.csv
```

## Quick start (after docs 1-3)

```bash
cd ~/limo_throw
python3 -m pytest src/cobot_throw/test -q            # model unit tests (no robot needed)
python3 scripts/simulate_throw.py --qd-max-deg 300    # figures in docs/figures/
mkdir -p ~/ws/src && ln -s ~/limo_throw/src/cobot_throw ~/ws/src/
cd ~/ws && colcon build --symlink-install && source install/setup.bash
ros2 launch cobot_throw throw_system.launch.py dry_run:=true     # no hardware
python3 scripts/test_connection.py --port /dev/rfcomm0           # hardware, read-only
```

## What has and has not been tested

Tested here (pure Python, no hardware): unit tests for FK/Jacobian (against
finite differences), IK round trips, mass matrix symmetry/positive definiteness,
gravity vs. potential-energy gradient, dynamics round trip, projectile
round trip, quintic boundary conditions, and end-to-end throw planning.

NOT tested (needs your hardware): Bluetooth pairing, pymycobot calls on your
arm and firmware, the ROS 2 nodes under a real ROS 2 install, the camera node,
Gazebo/MoveIt. Treat these files as a working starting point and expect to fix
small things (topic names, port, firmware) as you go.

Placeholders you MUST replace with your own numbers: DH parameters
(`kinematics.py`, verify with `scripts/verify_dh.py`), link masses
(`dynamics.py`), joint speed limits and the speed-percent mapping
(`config/params.yaml`).

## Key finding from the model (read before planning distances)

The myCobot 280 is small (about 0.28 m reach). Throwing an object 20 cm needs
about 0.9 m/s at release, 30 cm about 1.3 m/s. With the model's best release
pose, a tip speed of 1 m/s needs roughly 300 deg/s on the fastest joint
(`docs/figures/fig_feasibility.png`). If your servos cannot reach that, use
boxes closer to the robot or a lower release-to-box height difference. Measure
the real maximum joint speed first (docs/11).

## References

1. Zeng et al. (2019) TossingBot: Learning to throw arbitrary objects with residual physics. RSS. https://doi.org/10.15607/RSS.2019.XV.004
2. Siciliano, Sciavicco, Villani, Oriolo (2009) Robotics: Modelling, Planning and Control. Springer. https://doi.org/10.1007/978-1-84628-642-1

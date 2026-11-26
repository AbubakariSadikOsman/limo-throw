# 05. ROS 2 driver node

`cobot_throw/driver_node.py` owns the serial port. Everything else talks to it
through ROS 2 topics, so only one process ever touches the arm.

```
 throw_node ──throw_macro──►┐
 your scripts ─joint_cmd───►├── driver_node ──pymycobot──► /dev/rfcomm0 ──► arm
 your scripts ─gripper_cmd─►┘        │
                                     └──joint_states──► MoveIt / RViz / throw_node
```

| Topic | Type | Direction | Meaning |
|-------|------|-----------|---------|
| `joint_states` | `sensor_msgs/JointState` | out | six angles in radians, 10 Hz |
| `joint_cmd` | `sensor_msgs/JointState` | in | six target angles (rad), sent at `default_speed` |
| `gripper_cmd` | `std_msgs/Float32` | in | 0 = open, 1 = close |
| `throw_macro` | `std_msgs/Float32MultiArray` | in | `[q1..q6 deg, speed %, release_delay_s]` |

## Step 1: Dry run (no hardware)

```bash
source ~/ws/install/setup.bash
ros2 launch cobot_throw throw_system.launch.py dry_run:=true
```

In another terminal:

```bash
ros2 topic echo /joint_states --once
ros2 topic pub --once /joint_cmd sensor_msgs/msg/JointState \
  "{position: [0.2, -0.3, 0.3, 0.0, 0.0, 0.0]}"
ros2 topic echo /joint_states --once        # shows the commanded pose
```

## Step 2: Real arm, read-only first

Edit `src/cobot_throw/config/params.yaml`: `port: /dev/rfcomm0`, `dry_run: false`. Then:

```bash
ros2 run cobot_throw driver_node --ros-args --params-file ~/ws/src/cobot_throw/config/params.yaml
ros2 topic echo /joint_states
```

Move the arm by hand (or with myStudio) and confirm the angles change correctly.
Joint names default to `joint1..joint6`; if you load the official URDF later,
set `joint_names` to match it.

## Step 3: First commanded motion

```bash
ros2 topic pub --once /joint_cmd sensor_msgs/msg/JointState \
  "{position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

`default_speed: 30` keeps it slow. `max_speed: 60` caps every command
(including `throw_macro`) until you raise it deliberately.

## Step 4: Gripper

```bash
ros2 topic pub --once /gripper_cmd std_msgs/msg/Float32 "{data: 1.0}"   # close
ros2 topic pub --once /gripper_cmd std_msgs/msg/Float32 "{data: 0.0}"   # open
```

The code uses `set_gripper_state(flag, speed)` with flag 0 = open and 1 = close.
The exact gripper API depends on which gripper you have (adaptive, electric
parallel...) and your pymycobot version. Check the pymycobot docs for your
model and adjust `_gripper()` in `driver_node.py` if needed.

## Design notes

- One lock protects the serial port (the timer, callbacks and the release timer run in different threads).
- If `get_angles()` returns nothing in a cycle, that cycle is skipped silently; check the log if the topic goes quiet.
- The driver sends `send_angles` and returns immediately. It does not wait for the motion to finish. Use `is_moving()` if you need blocking behaviour.

Next: [06_kinematics_jacobian.md](06_kinematics_jacobian.md)

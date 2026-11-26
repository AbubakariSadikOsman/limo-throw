# 12. Troubleshooting

## Bluetooth and serial

| Symptom | Likely cause | Fix |
|---------|--------------|-----|
| Arm never appears in `scan on` | Not in Bluetooth mode; firmware has no Bluetooth | Docs 03 step 0-1; use USB meanwhile |
| `pair` fails or asks for a PIN repeatedly | Wrong PIN or stale pairing | `bluetoothctl remove <MAC>`, retry; PIN `1234` / `0000` |
| `rfcomm bind` OK, but `get_angles()` empty | Port opens but nothing answers | Right firmware, close other apps, correct baud (115200) |
| `Permission denied: /dev/rfcomm0` | Not in `dialout` | Log out/in or `sudo chmod 666 /dev/rfcomm0` |
| `Device or resource busy` | Another process holds the port | `fuser -v /dev/rfcomm0`; close myStudio/phone app/other nodes |
| Connection drops after a while | Weak link or sleep | Stay within 1-2 m; disable Bluetooth power saving; fall back to USB |
| Everything works on USB, nothing on Bluetooth | Firmware | Docs 03 step 0 |

## pymycobot

| Symptom | Fix |
|---------|-----|
| `ImportError: MyCobot280` | `python3 -m pip install --user --upgrade pymycobot` |
| `get_angles()` returns `-1` | Retry after 1-2 s; wake the arm (display on); do not poll faster than ~10 Hz |
| Python version errors | Try Python 3.9 in a clean environment (Elephant Robotics suggestion) |
| Gripper does not respond | Gripper API differs per model; check pymycobot docs for your gripper; adapt `_gripper()` |
| Arm ignores `send_angles` | Servos not powered (`arm.power_on()`), angles outside limits |

## ROS 2

| Symptom | Fix |
|---------|-----|
| `Package 'cobot_throw' not found` | `source ~/ws/install/setup.bash` |
| `ModuleNotFoundError: pymycobot` in a node | The node uses system Python: install with `python3 -m pip install --user pymycobot` (not into a venv) |
| `ros2 run` cannot find executable | `colcon build` again; check `entry_points` in `setup.py` |
| `/joint_states` silent | Port issue (see above) or `get_angles()` empty; read the node log |
| `throw_node`: "release point unreachable" | Release point outside workspace; lower `x`, or raise `z` slightly; verify DH |
| `throw_node`: "needs … deg/s at a joint" | Throw too hard for your joint limit: closer box, higher release point, or measure actual limit |

## Model and throw

| Symptom | Fix |
|---------|-----|
| FK differs from controller by cm | DH table wrong for your unit: `scripts/verify_dh.py`, docs/06 |
| Predicted distance systematically off | Release latency, joint speed mapping, drag: docs/11 step 5 |
| Large scatter in landing x | Release timing jitter (Bluetooth), object slipping, loose grip |
| Object drops early or late | `release_latency_s` wrong; calibrate with slow-motion video |
| Lateral error | Azimuth: base frame orientation or box position measurement wrong |
| Arm shakes during fast throw | Reduce speed % or increase wind-up time; check mounting stability |

## Camera

| Symptom | Fix |
|---------|-----|
| No images | Camera driver not running; `ros2 topic list` |
| Wrong colours | Lighting; retune HSV ranges; avoid glossy objects |
| No `xyz_cam` | Depth not aligned or topic not remapped; check `depth_image` |
| Position offset | Redo hand-eye calibration (docs/10 step 4) |

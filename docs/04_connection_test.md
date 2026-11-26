# 04. Connection test (read-only)

This test sends NO motion commands. It only opens the port and reads the six
joint angles.

## Step 1: Run it

```bash
python3 scripts/test_connection.py --port /dev/rfcomm0 --baud 115200
```

Expected output:

```
[INFO] pymycobot <version>; opening /dev/rfcomm0 @ 115200
[INFO] attempt 1/3
[PASS] joint angles (deg): [0.12, -0.5, ...six numbers...]
[INFO] coords (mm, deg): [x, y, z, rx, ry, rz]
```

## Step 2: Use the right class

Use the model-specific `MyCobot280` class (`from pymycobot import MyCobot280`).
The generic `MyCobot` class has not been maintained since pymycobot 3.6.0.
If you hit version trouble, Elephant Robotics recommends trying Python 3.9 in a
clean environment.

## Step 3: A first, tiny motion (only after the read test passes)

Clear the workspace and keep a hand near the power switch.

```python
from pymycobot import MyCobot280
import time
arm = MyCobot280("/dev/rfcomm0", 115200)
print(arm.get_angles())
arm.send_angles([0, 0, 0, 0, 0, 0], 20)   # speed 20% = slow
time.sleep(5)
print(arm.get_angles())
```

The arm should go to its zero pose slowly. Write down how long it took: you
will use this in the calibration (docs/11).

## If it fails

| Symptom | Likely cause | Fix |
|---------|--------------|-----|
| `Permission denied: /dev/rfcomm0` | Not in `dialout` | Log out/in; or `sudo chmod 666 /dev/rfcomm0` for a quick test |
| `No such file or directory` | rfcomm not bound | Re-run `scripts/bluetooth_bind.sh` |
| `get_angles()` returns `-1`, `None` or `[]` | Port busy, wrong firmware, wrong baud, or arm not in the right mode | Close myStudio / phone app; confirm firmware; try 115200 |
| Hangs at open | Arm not connected over Bluetooth | `bluetoothctl info <MAC>` should say `Connected: yes` after binding |
| Works over USB but not Bluetooth | Firmware does not expose Bluetooth serial | See docs/03 step 0 |

More in [12_troubleshooting.md](12_troubleshooting.md).

Next: [05_ros2_driver.md](05_ros2_driver.md)

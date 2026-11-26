# 10. Vision: colour sorting and object position

Code: `vision_node.py` (OpenCV, HSV thresholds, depth lookup).

## Step 1: Find the camera topics

The LIMO's depth camera publishes colour and depth images through its own
driver; topic names vary. Start the camera driver, then:

```bash
ros2 topic list | grep -i -E "color|depth|image|camera_info"
```

Run the node with remaps to your names:

```bash
ros2 run cobot_throw vision_node --ros-args \
  -r color_image:=/camera/color/image_raw \
  -r depth_image:=/camera/depth/image_raw \
  -r camera_info:=/camera/color/camera_info
ros2 topic echo /detected_object
```

Output: `{"color": "red", "u": 312, "v": 241, "xyz_cam": [x, y, z]}` (metres, camera frame).

## Step 2: Tune colours

Open `vision_node.py` and edit `DEFAULT_RANGES` (OpenCV HSV, hue 0-179).
Method: save a frame of each object under your real lighting, convert to HSV
(`cv2.cvtColor`), and read the H, S, V of the object pixels. Red wraps around
hue 0, hence two ranges. Use matte objects and constant lighting; shiny
objects break thresholding.

## Step 3: Pixel to metres

`xyz_cam = ((u − cx) z / fx, (v − cy) z / fy, z)`, using intrinsics from
`camera_info` (the node updates them automatically if that topic is
available). The depth image must be aligned to the colour image; if not, use
the camera driver's "align depth to colour" option.

## Step 4: Camera frame to robot base frame (hand-eye calibration)

You need a fixed transform `T_base_cam`. Simple method for a camera that does
not move relative to the arm base:

1. Place a marker (small coloured ball) at 6-10 positions on the table.
2. For each, record the camera `xyz_cam` and the arm tip position `xyz_base` when the gripper touches it (use `kinematics.fk(q)` of the touching pose or `get_coords()`).
3. Solve for the rigid transform (rotation R, translation t) with the Kabsch/Umeyama method:

```python
import numpy as np
def rigid_fit(P_cam, P_base):          # (n,3) each
    c1, c2 = P_cam.mean(0), P_base.mean(0)
    H = (P_cam - c1).T @ (P_base - c2)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1; R = Vt.T @ U.T
    t = c2 - R @ c1
    return R, t
```

4. `xyz_base = R @ xyz_cam + t`. Check the residual (should be below about 5 mm).

If the camera is on the LIMO's mobile base and the base is stationary, this
transform is constant; recalibrate if you move the base.

## Step 5: Colour to target box

Define the mapping in one place, with your measured box positions (metres,
base frame):

```python
BOXES = {            # fill in from your measurements
    "red":   (0.30, 0.00),
    "green": (0.20, 0.10),
    "blue":  (0.20, -0.10),
}
```

Then the sorting loop is: detect → colour and position → pick (docs/05 joint/gripper
commands, or MoveIt) → move to the release pose → publish
`throw_target = BOXES[colour]`. Write this as a small coordinator node once
single throws work (docs/11).

## Checks before trusting the vision

- Colour confusion: the 3 colours detected correctly in 20 frames each.
- Position error: compare `xyz_base` with the measured table position (tape measure); aim for under 5 mm.
- Latency: the object must be at rest when the pick starts.

Next: [11_experiments_and_evaluation.md](11_experiments_and_evaluation.md)

# 01. Hardware and safety

## Equipment checklist

| Item | Notes |
|------|-------|
| LIMO Cobot (AgileX) + myCobot 280 arm | Base stays stationary; place on a heavy, flat table and clamp or weigh it down |
| Gripper / end effector | Must release reliably and quickly; note its open/close time (you will calibrate it) |
| RGB-D camera | The LIMO's onboard depth camera, or a separate one |
| Coloured objects | Identical size, mass, shape. Weigh them. Payload limit 250 g, but lighter is better for throwing |
| Target boxes | One per colour, measured distances from the arm base, opening height recorded |
| Laptop | Ubuntu 22.04 recommended (ROS 2 Humble) |
| Tape measure, marker, phone camera | For landing positions; slow-motion video helps |

## Workspace layout

```
          top view (not to scale)
  [ box C ]      [ box B ]      [ box A ]
      ^              ^              ^
       \             |             /
        \            |            /
         +-----------+-----------+
                     |
                 [ myCobot ]   <- base frame: x forward, z up
                 (LIMO stationary)
```

Measure every box centre as `(x, y)` in metres from the arm base axis (base
frame, x forward). Write the numbers down: they feed `throw_target`.

## Safety rules

1. Keep everyone outside the arm's reach and throw path during motion.
2. Start every new motion at low speed (`default_speed: 30`, `max_speed: 60` in `params.yaml`) and raise it step by step.
3. Put a barrier (cardboard wall, shield) around the throw path so objects cannot hit people or the camera.
4. Know how to cut power: keep your hand near the arm's power switch/cable during first runs.
5. Never release the servos while the arm is extended without supporting it; it will drop.
6. Use soft, light objects first (foam or ping-pong balls) before the real objects.
7. Do not exceed the payload (250 g including the gripper's own effect on the load).

## Before you continue

- [ ] Arm powers on and its display works
- [ ] You know where the power switch is
- [ ] Boxes and objects are labelled by colour
- [ ] Barrier built

Next: [02_laptop_setup.md](02_laptop_setup.md)

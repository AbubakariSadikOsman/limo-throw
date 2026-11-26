# 02. Laptop setup (Ubuntu 22.04, ROS 2 Humble, VS Code)

You will develop on your laptop and talk to the arm over Bluetooth. The LIMO's
own computer is not required for the arm control in this plan.

## Step 1: Run the setup script

```bash
cd ~/limo_throw
bash scripts/setup_ubuntu.sh
```

It installs ROS 2 Humble, MoveIt 2, Gazebo ROS packages, `colcon`, BlueZ, OpenCV
and `pymycobot` (into your user site-packages, so ROS 2's system Python sees it).

**Log out and back in** afterwards: this activates the `dialout` group needed to open serial ports.

If you are not on Ubuntu 22.04: use Ubuntu 22.04 in a dual boot or VM with
Bluetooth passthrough, or the ROS 2 docker image with `--privileged` and
`/dev` mapped. Windows/WSL does not give you Bluetooth serial easily.

## Step 2: Check the install

```bash
source /opt/ros/humble/setup.bash
ros2 --help | head -3
python3 -c "import pymycobot, numpy, cv2; print('ok')"
python3 --version          # 3.10 on Ubuntu 22.04
```

## Step 3: Run the model tests (no robot needed)

```bash
cd ~/limo_throw/src/cobot_throw
python3 -m pytest test -q          # expect: 11 passed
```

## Step 4: Build the ROS 2 package

```bash
mkdir -p ~/ws/src
ln -s ~/limo_throw/src/cobot_throw ~/ws/src/cobot_throw
cd ~/ws
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep cobot_throw
```

Add `source ~/ws/install/setup.bash` to `~/.bashrc`.

## Step 5: VS Code

Install VS Code, then these extensions:

| Extension | Why |
|-----------|-----|
| Python + Pylance | Editing, linting, test explorer |
| ROS (Microsoft) | ROS 2 package discovery and launch helpers |
| C/C++ | Only if you add C++ nodes |
| Remote - SSH | Only if you later run code on the LIMO's computer |

Open the workspace with `code ~/limo_throw`. In the Python extension select
`/usr/bin/python3` (the interpreter ROS 2 uses), not a venv.

## Step 6: Offline simulation smoke test

```bash
python3 scripts/simulate_throw.py --qd-max-deg 300
```

Figures appear in `docs/figures/`. If this runs, your Python model setup is fine.

Next: [03_bluetooth_pairing.md](03_bluetooth_pairing.md)

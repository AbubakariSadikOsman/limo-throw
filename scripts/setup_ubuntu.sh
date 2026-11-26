#!/usr/bin/env bash
# One-shot setup for Ubuntu 22.04 + ROS 2 Humble on your LAPTOP (not the LIMO).
# Read docs/02_laptop_setup.md first. Run:  bash scripts/setup_ubuntu.sh
set -euo pipefail

if ! grep -q "22.04" /etc/os-release; then
  echo "This script targets Ubuntu 22.04 (ROS 2 Humble). Detected:"; grep PRETTY /etc/os-release
  echo "On another release, follow docs/02_laptop_setup.md manually."; exit 1
fi

sudo apt update
sudo apt install -y software-properties-common curl git python3-pip python3-venv \
  bluez bluez-tools rfkill python3-colcon-common-extensions python3-rosdep python3-vcstool

if [ ! -f /opt/ros/humble/setup.bash ]; then
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt update
fi

sudo apt install -y ros-humble-desktop ros-humble-moveit ros-humble-gazebo-ros-pkgs \
  ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-cv-bridge \
  python3-numpy python3-matplotlib python3-opencv python3-pytest

# pymycobot installs into the SYSTEM python (ROS 2 uses it); --user keeps it out of /usr
python3 -m pip install --user --upgrade pymycobot

sudo usermod -aG dialout "$USER"
grep -q "/opt/ros/humble/setup.bash" ~/.bashrc || echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc

echo
echo "Done. LOG OUT AND BACK IN (dialout group), then continue with docs/03_bluetooth_pairing.md"

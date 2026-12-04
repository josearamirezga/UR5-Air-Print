#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
sudo apt-get update
sudo apt-get install -y ros-jazzy-ur-simulation-gz ros-jazzy-ur-robot-driver ros-jazzy-moveit \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control python3-colcon-common-extensions \
  nlohmann-json3-dev libeigen3-dev python3-tk python3-venv python3-scipy \
  python3-yaml python3-matplotlib python3-reportlab python3-pil xvfb xauth
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
.venv/bin/pip install 'mujoco==3.3.7'
colcon build --symlink-install --parallel-workers 2
bash tools/install_menu.bash

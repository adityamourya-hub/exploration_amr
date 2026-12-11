#!/usr/bin/env bash
# Project 1 dependencies on top of the base workstation (00_common_workstation/setup).
set -euo pipefail
cd "$(dirname "$0")/../robot_ws"
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
                    ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard python3-scipy
# explore_lite has no binary release: build it from source inside this workspace
[ -d src/m-explore-ros2 ] || git clone https://github.com/robo-friends/m-explore-ros2.git src/m-explore-ros2
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
echo "Built. Next: bash scripts/start_workstation.sh"

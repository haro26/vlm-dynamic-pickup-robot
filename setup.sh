#!/usr/bin/env bash
# 팀 시뮬 환경 한 번에 설치 (전제: Ubuntu 24.04 + ROS 2 Jazzy desktop)
WS=~/rosbot_ws
REPO_DIR="$(cd "$(dirname "$0")" && pwd)"
export HUSARION_ROS_BUILD_TYPE=simulation
source /opt/ros/jazzy/setup.bash
set -e
sudo apt update
sudo apt install -y python3-vcstool python3-rosdep python3-colcon-common-extensions
mkdir -p "$WS/src" && cd "$WS"
vcs import src < "$REPO_DIR/team.repos"
sudo rosdep init 2>/dev/null || true
rosdep update --rosdistro jazzy
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build --symlink-install
LINE="source $WS/install/setup.bash"
grep -qxF "$LINE" ~/.bashrc || echo "$LINE" >> ~/.bashrc
echo "설치 끝! 새 터미널에서: ros2 launch rosbot_gazebo simulation.yaml robot_model:=rosbot_xl configuration:=manipulation"

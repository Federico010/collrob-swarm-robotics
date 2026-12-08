#!/bin/bash
# Installs the apt packages (ROS 2 Humble apt repository already set up), builds the package and runs the tests.
set -e
cd "$(dirname "$0")"
sudo apt-get update
grep -v '^#' apt-packages.txt | awk '{print $1}' | grep . | xargs sudo apt-get install -y
pip3 install --user -r requirements.txt
source /opt/ros/humble/setup.bash
cd collrob && colcon build && source install/setup.bash
python3 -m pytest -q test
echo "done: cd collrob && source install/setup.bash && ros2 launch collrob swarm.launch.py   (HEADLESS=1 without a display)"

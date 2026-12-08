#!/bin/bash

# Configures ROS 2 environment on the device
echo "Configuring ROS 2 environment..."

# 1. ROS base
source /opt/ros/humble/setup.bash

# 2. Build the workspace
colcon build

# 3. CollRob workspace
source ./install/setup.bash

echo "ROS 2 environment configured successfully!"
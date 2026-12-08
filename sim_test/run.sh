#!/bin/bash
# Runs one launch file headless for a fixed time and logs every robot's ground-truth pose (10 Hz of sim time).
#   ./sim_test/run.sh gazebo.launch.py 180 ca room_sim          # collision avoidance; also wall / cleaning .launch.py
#   NUM_ROBOTS=20 SEED=7 ./sim_test/run.sh swarm.launch.py 600 swarm swarm_world
# Needs ROS 2 Humble with ros_gz (Gazebo Fortress) and this package built (colcon build in the workspace root).
# Then: python3 sim_test/analyze.py out/<tag>.csv room | python3 sim_test/swarm_metrics.py out/<tag>.csv
set -e
L=$1; DUR=$2; TAG=$3; W=$4
HERE=$(cd "$(dirname "$0")" && pwd); OUT=${OUT:-$HERE/out}; mkdir -p "$OUT"
export HEADLESS=1 ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
ros2 launch collrob "$L" > "$OUT/$TAG.launch.log" 2>&1 &
ros2 run ros_gz_bridge parameter_bridge /world/$W/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V \
  /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock --ros-args -r /world/$W/dynamic_pose/info:=/poses > "$OUT/$TAG.bridge.log" 2>&1 &
python3 "$HERE/pose_logger.py" /poses "$OUT/$TAG.csv" robot > "$OUT/$TAG.logger.log" 2>&1 &
sleep "$DUR"
pkill -INT -f "ros2 launch collrob $L" || true; sleep 3
pkill -f "[p]ose_logger.py|[p]arameter_bridge|[i]gn gazebo" || true
echo "poses in $OUT/$TAG.csv"

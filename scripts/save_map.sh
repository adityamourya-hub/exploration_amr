#!/usr/bin/env bash
# Save the current SLAM map by hand (the exploration monitor also does this automatically).
#   bash scripts/save_map.sh my_map
source /opt/ros/jazzy/setup.bash
NAME=${1:-manual_map}; OUT=~/maps; mkdir -p $OUT
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$OUT/$NAME'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT/$NAME'}"
ls -la $OUT/$NAME.*

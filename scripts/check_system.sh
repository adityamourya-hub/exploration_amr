#!/usr/bin/env bash
# Health check for a running Project 1 bringup: the same checks you would do by hand.
source /opt/ros/jazzy/setup.bash
pass() { printf "  \033[32mPASS\033[0m %s\n" "$1"; }
fail() { printf "  \033[31mFAIL\033[0m %s\n" "$1"; }
has_topic() { ros2 topic list | grep -qx "$1" && pass "topic $1" || fail "topic $1 missing"; }
has_node()  { ros2 node list  | grep -q  "$1" && pass "node $1"  || fail "node $1 missing"; }

echo "== topics"
for t in /clock /scan /odom /tf /map /global_costmap/costmap /local_costmap/costmap /plan /cmd_vel /exploration/status; do has_topic $t; done
echo "== nodes"
for n in slam_toolbox controller_server planner_server bt_navigator explore_node exploration_monitor; do has_node $n; done
echo "== data actually flowing"
timeout 5 ros2 topic hz /scan 2>/dev/null | grep -m1 "average rate" | sed 's/^/  \/scan /' || fail "/scan silent"
echo "== TF chain map -> odom -> base_footprint -> lidar_link"
timeout 5 ros2 run tf2_ros tf2_echo map lidar_link 2>/dev/null | grep -m1 -A1 "Translation" >/dev/null \
  && pass "map -> lidar_link resolves" || fail "TF chain broken (is slam_toolbox publishing map->odom?)"
echo "== Nav2 lifecycle"
for n in controller_server planner_server bt_navigator; do
  s=$(timeout 5 ros2 lifecycle get /$n 2>/dev/null); [[ "$s" == active* ]] && pass "$n active" || fail "$n: ${s:-no response}"
done

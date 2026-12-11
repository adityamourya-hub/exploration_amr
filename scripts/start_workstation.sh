#!/usr/bin/env bash
# Opens the Project 1 terminal layout in tmux. Gazebo and RViz2 open as their own windows.
#   window "sim"    : the full bringup (Gazebo, SLAM, Nav2, explore_lite, monitor, RViz2)
#   window "watch"  : exploration progress | scan rate | TF check
#   window "shell"  : free terminal for ros2 topic / node / param commands
set -e
WS="$(cd "$(dirname "$0")/../robot_ws" && pwd)"
S=amr_explore
SRC="source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash"
tmux has-session -t $S 2>/dev/null && exec tmux attach -t $S

tmux new-session -d -s $S -n sim
tmux send-keys -t $S:sim "$SRC && ros2 launch amr_exploration exploration.launch.py" C-m

tmux new-window -t $S -n watch
tmux send-keys -t $S:watch "$SRC && sleep 20 && ros2 topic echo /exploration/status --field data" C-m
tmux split-window -h -t $S:watch
tmux send-keys -t $S:watch.1 "$SRC && sleep 15 && ros2 topic hz /scan" C-m
tmux split-window -v -t $S:watch.1
tmux send-keys -t $S:watch.2 "$SRC && sleep 25 && ros2 run tf2_ros tf2_echo map base_footprint" C-m

tmux new-window -t $S -n shell
tmux send-keys -t $S:shell "$SRC && cd $WS && clear && echo 'try: bash ../scripts/check_system.sh'" C-m
tmux select-window -t $S:sim
exec tmux attach -t $S

#!/bin/bash
# Stops everything launch-sim-aufdeckung.sh started: tmux session, Gazebo, PX4 and the ROS nodes.
# Safe to run when nothing is running.
# A recording is stopped first, with Ctrl+C (SIGINT), and given time to close: a bag that is killed
# hard can lose its last messages or its index.
if pkill -INT -f "ros2 bag record" 2>/dev/null; then
    echo "closing the recording..."
    for _ in $(seq 1 40); do pgrep -f "ros2 bag record" >/dev/null || break; sleep 0.5; done
    pgrep -f "ros2 bag record" >/dev/null && echo "WARNING: recording did not close in 20 s" || echo "recording closed"
fi
tmux kill-session -t aufdeckung-sim 2>/dev/null && echo "tmux session closed"
pkill -f "gz sim" 2>/dev/null && echo "Gazebo stopped"
pkill -x px4 2>/dev/null && echo "PX4 stopped"
pkill -f "lib/aufdeckung_ros/mission|lib/aufdeckung_ros/l2_emulator|lib/point_lio/pointlio_mapping|lib/px4_to_ros2/px4|ros_gz_bridge/parameter_bridge|ros2 launch aufdeckung_ros|static_transform_publisher|rviz2" 2>/dev/null && echo "ROS nodes stopped"
sleep 1
pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -x px4 2>/dev/null
echo "simulation stopped"

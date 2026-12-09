#!/bin/bash
# Stops everything launch-sim-aufdeckung.sh started: tmux session, Gazebo, PX4 and the ROS nodes.
# Safe to run when nothing is running.
# A recording is stopped first, with Ctrl+C (SIGINT), and given time to close: a bag that is killed
# hard can lose its last messages or its index.
# It is waited for before anything else stops: closing the tmux session would kill it mid-write.
if pkill -INT -f "ros2 bag record" 2>/dev/null; then
    echo "closing the recording..."
    for i in $(seq 1 240); do
        pgrep -f "ros2 bag record" >/dev/null || break
        [ $((i % 20)) = 0 ] && echo "  still closing ($((i / 2)) s)"
        sleep 0.5
    done
    if pgrep -f "ros2 bag record" >/dev/null; then
        echo "WARNING: the recording did not close in 120 s; it is stopped now and may be incomplete"
    else
        echo "recording closed"
    fi
fi
tmux kill-session -t aufdeckung-sim 2>/dev/null && echo "tmux session closed"
pkill -f "gz sim" 2>/dev/null && echo "Gazebo stopped"
pkill -x px4 2>/dev/null && echo "PX4 stopped"
pkill -x arducopter 2>/dev/null && echo "ArduCopter SITL stopped"
pkill -f "lib/aufdeckung_ros/mission|lib/aufdeckung_ros/l2_emulator|lib/point_lio/pointlio_mapping|lib/px4_to_ros2/px4|lib/ardupilot_to_ros2/ardupilot|ros_gz_bridge/parameter_bridge|ros2 launch aufdeckung_ros|static_transform_publisher|rviz2" 2>/dev/null && echo "ROS nodes stopped"
sleep 1
pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -x px4 2>/dev/null
pkill -9 -x arducopter 2>/dev/null
echo "simulation stopped"

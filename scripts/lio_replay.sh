#!/bin/bash
# Re-run Point-LIO on the L2 data of a recorded flight, with other settings, without Gazebo.
# Every experiment gets exactly the same sensor data, so differences come from the settings alone.
#
#   ./scripts/lio_replay.sh NAME TAG [launch_arg:=value ...]
#   ./scripts/lio_replay.sh flight9 base                              # settings as in the flight
#   ./scripts/lio_replay.sh flight9 input use_imu_as_input:=true      # IMU drives the prediction
#   ./scripts/lio_replay.sh flight9 blind03 blind:=0.3                # see points from 0.3 m
#
# Launch arguments: see src/aufdeckung_ros/launch/l2_lio_sim.launch.py. The simulation must be
# stopped (./scripts/stop-sim.sh): its topics would mix in. Takes as long as the flight.
# Point-LIO's output goes into bags/NAME_lio_TAG (its log next to it); compare with the truth:
#   python3 scripts/l2_truth_check.py bags/NAME --lio bags/NAME_lio_TAG
cd "$(dirname "$0")/.." || exit 1
if [ $# -lt 2 ]; then
    sed -n '2,13p' "$0"; exit 2
fi
NAME=$1 TAG=$2
shift 2
OUT="bags/${NAME}_lio_${TAG}"
[ -f "bags/$NAME/metadata.yaml" ] || { echo "no recording bags/$NAME"; exit 2; }
[ -e "$OUT" ] && { echo "$OUT exists: pick another TAG or delete it"; exit 2; }
pgrep -f "gz sim|pointlio_mapping" >/dev/null && { echo "stop the simulation first (./scripts/stop-sim.sh)"; exit 2; }
source install/setup.bash

echo "Point-LIO with: ${*:-the settings of the flight}  (log: $OUT.log)"
ros2 launch aufdeckung_ros l2_lio_sim.launch.py emulator:=false "$@" > "$OUT.log" 2>&1 &
LAUNCH=$!
sleep 5
ros2 bag record -o "$OUT" /aft_mapped_to_init /cloud_registered > /dev/null 2>&1 &
RECORD=$!
sleep 2
ros2 bag play "bags/$NAME" --topics /clock /unilidar/cloud /unilidar/imu
sleep 3
kill -INT $RECORD; wait $RECORD
kill -INT $LAUNCH; wait $LAUNCH
pkill -f "lib/point_lio/pointlio_mapping|static_transform_publisher" 2>/dev/null
echo "done: $OUT"
echo "compare: python3 scripts/l2_truth_check.py bags/$NAME --lio $OUT"

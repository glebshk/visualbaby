#!/bin/bash
# Re-run Point-LIO on the L2 data of a recorded flight, with other settings, without Gazebo.
# Every experiment gets exactly the same sensor data, so differences come from the settings alone.
#
#   ./scripts/lio_replay.sh NAME TAG [launch_arg:=value ...]
#   ./scripts/lio_replay.sh flight9 base                              # settings as in the flight
#   ./scripts/lio_replay.sh flight9 input use_imu_as_input:=true      # IMU drives the prediction
#   RATE=2 ./scripts/lio_replay.sh flight9 base                       # play twice as fast
#   ./scripts/lio_replay.sh flight9 gyro lio_set:=mapping.gyr_cov_input=0.0001   # any Point-LIO setting
#   (several settings and experiments at once, with a table: scripts/lio_experiments.sh)
#
# Launch arguments: see src/aufdeckung_ros/launch/l2_lio_sim.launch.py. The simulation must be
# stopped (./scripts/stop-sim.sh): its topics would mix in. Takes as long as the flight (divided by
# RATE); it prints its progress and at the end whether Point-LIO kept up with every scan.
# Point-LIO's output goes into bags/NAME_lio_TAG (its log next to it); compare with the truth:
#   python3 scripts/l2_truth_check.py bags/NAME --lio bags/NAME_lio_TAG
cd "$(dirname "$0")/.." || exit 1
if [ $# -lt 2 ]; then
    sed -n '2,16p' "$0"; exit 2
fi
NAME=$1 TAG=$2 RATE=${RATE:-1}
shift 2
OUT="bags/${NAME}_lio_${TAG}"
[ -f "bags/$NAME/metadata.yaml" ] || { echo "no recording bags/$NAME"; exit 2; }
[ -e "$OUT" ] && { echo "$OUT exists: pick another TAG or delete it"; exit 2; }
pgrep -f "gz sim|pointlio_mapping" >/dev/null && { echo "stop the simulation first (./scripts/stop-sim.sh)"; exit 2; }
source install/setup.bash
# A script starts programs with & ignoring SIGINT; start() undoes that, so they stop cleanly on
# SIGINT (the recorder then writes its index) as when started from a terminal.
start() {
    python3 -c 'import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])' "$@" &
}
PIDS=()
stop_all() {  # newest first: player, recorder, Point-LIO
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; wait "$p" 2>/dev/null; done
    pkill -f "lib/point_lio/pointlio_mapping|static_transform_publisher" 2>/dev/null
}
trap 'echo "interrupted"; stop_all; exit 130' INT TERM

info() {  # info BAG duration | info BAG TOPIC: length in s, or number of messages, of a recording
    python3 -c 'import sys, yaml
i = yaml.safe_load(open(sys.argv[1] + "/metadata.yaml"))["rosbag2_bagfile_information"]
if sys.argv[2] == "duration":
    print(int(i["duration"]["nanoseconds"] / 1e9))
else:
    print(sum(t["message_count"] for t in i["topics_with_message_count"] if t["topic_metadata"]["name"] == sys.argv[2]))
' "$1" "$2"
}
DUR=$(info "bags/$NAME" duration)
# A recording of the real L2 (Pi) has no /clock: the player then publishes one from the recording's
# time, so Point-LIO (use_sim_time) runs on the recording's time as with a simulated flight.
CLOCK=()
[ "$(info "bags/$NAME" /clock)" = 0 ] && CLOCK=(--clock 200)

# ROS 2 silently ignores a setting the node does not declare (a typo, or one this Point-LIO version
# lacks): refuse instead, as the run would look like a valid result.
BIN="$(ros2 pkg prefix point_lio 2>/dev/null)/lib/point_lio/pointlio_mapping"
for a in "$@"; do
    case "$a" in lio_set:=*)
        for kv in $(echo "${a#lio_set:=}" | tr ',' ' '); do
            if ! grep -q -a -F "${kv%%=*}" "$BIN" 2>/dev/null; then
                echo "Point-LIO ($BIN) has no setting ${kv%%=*}: a typo, or not in this Point-LIO version"
                exit 2
            fi
        done ;;
    esac
done

echo "Point-LIO with: ${*:-the settings of the flight}  (log: $OUT.log)"
start ros2 launch aufdeckung_ros l2_lio_sim.launch.py emulator:=false "$@" > "$OUT.log" 2>&1
LAUNCH=$!
PIDS=($LAUNCH)
for _ in $(seq 20); do pgrep -f "lib/point_lio/pointlio_mapping" >/dev/null && break; sleep 0.5; done
if ! pgrep -f "lib/point_lio/pointlio_mapping" >/dev/null; then
    echo "Point-LIO did not start; the end of its log:"; tail -20 "$OUT.log"; kill -INT $LAUNCH; exit 1
fi
sleep 3
start ros2 bag record -o "$OUT" /aft_mapped_to_init /cloud_registered > "$OUT.record.log" 2>&1
RECORD=$!
PIDS=($RECORD "${PIDS[@]}")
sleep 2
echo "playing ${DUR} s of $NAME at ${RATE}x (bag player's log: $OUT.play.log)"
start ros2 bag play "bags/$NAME" --rate "$RATE" "${CLOCK[@]}" --topics /clock /unilidar/cloud /unilidar/imu \
    < /dev/null > "$OUT.play.log" 2>&1
PLAY=$!
PIDS=($PLAY "${PIDS[@]}")
START=$SECONDS NEXT=$((SECONDS + 30)) DIED=0
LIO_PID=$(pgrep -f "lib/point_lio/pointlio_mapping" | head -1)
cpu_ticks() { awk '{ print $14 + $15 }' "/proc/$LIO_PID/stat" 2>/dev/null; }
CPU0=$(cpu_ticks)
while kill -0 $PLAY 2>/dev/null; do
    sleep 2
    if ! pgrep -f "lib/point_lio/pointlio_mapping" >/dev/null; then
        echo "Point-LIO stopped; the end of its log:"; tail -20 "$OUT.log"
        DIED=1
        break
    fi
    if [ $SECONDS -ge $NEXT ]; then
        echo "  $(awk -v s=$((SECONDS - START)) -v r="$RATE" 'BEGIN { printf "%d", s * r }') of ${DUR} s played," \
             "Point-LIO's output so far $(du -sh "$OUT" 2>/dev/null | cut -f1)"
        NEXT=$((NEXT + 30))
    fi
done
sleep 5
CPU1=$(cpu_ticks) WALL=$((SECONDS - START))
MEM_KB=$(awk '/VmHWM/ { print $2 }' "/proc/$LIO_PID/status" 2>/dev/null)
stop_all
if [ -n "$CPU0" ] && [ -n "$CPU1" ] && [ "$WALL" -gt 0 ]; then
    awk -v c=$((CPU1 - CPU0)) -v hz="$(getconf CLK_TCK)" -v w="$WALL" -v r="$RATE" -v m="${MEM_KB:-0}" \
        'BEGIN { p = 100 * c / hz / w; printf "Point-LIO load on this computer (%d cores): %.0f %% of one core at %sx speed, so about %.0f %% at real time; peak memory %.0f MB\n", '"$(nproc)"', p, r, p / r, m / 1024 }'
fi
if [ $DIED = 1 ]; then
    echo "Point-LIO stopped early: $OUT is incomplete"; exit 1
fi

N_IN=$(info "bags/$NAME" /unilidar/cloud)
N_OUT=$(info "$OUT" /cloud_registered)
echo "done: $OUT. Point-LIO processed $N_OUT of the $N_IN scans"
if [ "${N_OUT:-0}" -lt $((N_IN * 98 / 100)) ]; then
    echo "WARNING: it missed more than 2 % of the scans (fell behind?): run again with a lower RATE"
fi
echo "compare: python3 scripts/l2_truth_check.py bags/$NAME --lio $OUT"

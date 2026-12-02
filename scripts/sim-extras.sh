#!/bin/bash
# Optional parts of the simulation session (tmux window "l2"), switched by the options of
# launch-sim-aufdeckung.sh: --l2, --record NAME, --rviz. Each part prints why it is off otherwise.
cd "$(dirname "$0")/.." || exit 1
case "$1" in
    lio)
        if [ "$AUFDECKUNG_L2" = 1 ]; then
            exec ros2 launch aufdeckung_ros l2_lio_sim.launch.py
        fi
        echo "L2 twin and Point-LIO are off (start with --l2)" ;;
    record)
        if [ -n "$AUFDECKUNG_RECORD" ]; then
            mkdir -p bags
            # The arena goes next to the bag, so the reports later use the right one.
            cp "$AUFDECKUNG_SCENARIO" "bags/${AUFDECKUNG_RECORD}_scenario.yaml"
            echo "recording into bags/$AUFDECKUNG_RECORD (stop with ./scripts/stop-sim.sh)"
            exec ros2 bag record -o "bags/$AUFDECKUNG_RECORD" --compression-mode file --compression-format zstd \
                /clock /tf /tf_static \
                /unilidar/cloud /unilidar/imu /aft_mapped_to_init /cloud_registered /path \
                /lidar/points /drone/out/pos/ned /drone/out/attitude /drone/out/heading /drone/out/health \
                /drone/out/armed /drone/out/flightmode /drone/in/offboard/pos/ned \
                /aufdeckung/phase /aufdeckung/route /aufdeckung/height_map /rosout
        fi
        echo "not recording (start with --record NAME)" ;;
    rviz)
        if [ "$AUFDECKUNG_RVIZ" = 1 ]; then
            exec rviz2 -d simulation/l2_lio.rviz --ros-args -p use_sim_time:=true
        fi
        echo "RViz is off (start with --rviz)" ;;
    *)
        echo "usage: $0 lio|record|rviz"; exit 2 ;;
esac

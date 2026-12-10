#!/bin/bash
# Optional parts of the simulation session (tmux window "l2"), switched by the options of
# launch-sim-aufdeckung.sh: --l2, --record NAME, --rviz, --yolo WEIGHTS. Each part prints why it is
# off otherwise.
# "replay NAME" shows the map of a recorded flight in RViz, without the simulation.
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
            decoys=${AUFDECKUNG_SCENARIO%.yaml}_decoys.yaml
            [ -f "$decoys" ] && cp "$decoys" "bags/${AUFDECKUNG_RECORD}_decoys.yaml"
            # Uncompressed: the database grows message by message and closes at once. File compression
            # compressed the whole bag only at the end (flight 8: about 1.5 GB), which a stop could cut
            # off and leave unreadable. With --l2 the old lidar is not recorded (about a third less).
            old_lidar=/lidar/points
            [ "$AUFDECKUNG_L2" = 1 ] && old_lidar=
            echo "recording into bags/$AUFDECKUNG_RECORD, about 3 MB/s (stop with ./scripts/stop-sim.sh)"
            exec ros2 bag record -o "bags/$AUFDECKUNG_RECORD" \
                /clock /tf /tf_static \
                /unilidar/cloud /unilidar/imu /aft_mapped_to_init /cloud_registered /path \
                $old_lidar /drone/truth/odom /drone/out/pos/ned /drone/out/attitude /drone/out/heading /drone/out/health \
                /drone/out/armed /drone/out/flightmode /drone/in/offboard/pos/ned \
                /aufdeckung/phase /aufdeckung/route /aufdeckung/height_map /rosout \
                /camera/front/camera_info /camera/front/boxes /camera/front/detections
        fi
        echo "not recording (start with --record NAME)" ;;
    detector)
        if [ -n "$AUFDECKUNG_YOLO" ]; then
            exec ros2 run aufdeckung_ros doll_detector --ros-args -p weights:="$AUFDECKUNG_YOLO" \
                -p use_sim_time:=true
        fi
        echo "YOLO detector is off (start with --yolo WEIGHTS)" ;;
    rviz)
        if [ "$AUFDECKUNG_RVIZ" = 1 ]; then
            exec rviz2 -d simulation/l2_lio.rviz --ros-args -p use_sim_time:=true
        fi
        echo "RViz is off (start with --rviz)" ;;
    replay)
        # The map of a recorded flight again, without the simulation: ./scripts/sim-extras.sh replay flight8
        if [ -z "$2" ] || [ ! -f "bags/$2/metadata.yaml" ]; then
            echo "usage: $0 replay NAME   (a recording in bags/NAME)"; exit 2
        fi
        rviz2 -d simulation/l2_lio.rviz &
        sleep 3
        echo "replaying bags/$2 at 4x: Point-LIO's scans and path"
        ros2 bag play "bags/$2" --topics /cloud_registered /path --rate 4
        echo "replay done; the map stays in RViz until you close it"
        wait ;;
    *)
        echo "usage: $0 lio|record|detector|rviz|replay NAME"; exit 2 ;;
esac

#!/bin/bash
# Full SITL run: random arena -> Gazebo -> drone -> PX4 -> ROS bridges -> mission node (tmux).
#   ./scripts/launch-sim-aufdeckung.sh [preset] [seed] [mode] [--l2] [--rviz] [--record NAME]
# mode: explore (default, map from the lidar), prior (layout known, lidar keeps mapping),
#       plan-only (layout known, lidar mapping off: tests the mission itself)
# Presets: sparse urban_ring dense_urban center_tower street mixed structures
# Options (after the three positional arguments; tmux window "l2"):
#   --l2           also run the Unitree L2 twin and Point-LIO (aufdeckung_ros l2_lio_sim.launch.py)
#   --rviz         open RViz with Point-LIO's map, path and the mission route (simulation/l2_lio.rviz)
#   --record NAME  record the flight into bags/NAME (stop with ./scripts/stop-sim.sh, which closes it)
#   --ardupilot    fly the camera drone with ArduCopter SITL (scripts/setup-ardupilot.sh) instead of
#                  PX4's x500; it has no lidar, so use the modes prior or plan-only
#   --dolls        place the doll model (simulation/doll) on the targets instead of coloured boxes
#   --decoys N     also place N decoys (people, toy dog, teddy, action figure; aufdeckung.scenario.decoys),
#                  loaded from Gazebo Fuel on the first start (needs internet once)
#   --yolo WEIGHTS run the YOLO detector on the camera drone's images (aufdeckung_ros doll_detector,
#                  needs pip install ultralytics); its boxes go to /camera/front/detections
# Example: ./scripts/launch-sim-aufdeckung.sh dense_urban 3 plan-only --l2 --rviz --record flight7
set -e
# An old Gazebo or PX4 still running publishes on the same topics: PX4 then reports sensor
# timestamp errors and TIMEOUTs. Start from a clean slate.
"$(dirname "$0")/stop-sim.sh" >/dev/null
export AUFDECKUNG_PRESET=${1:-mixed}
export AUFDECKUNG_SEED=${2:-0}
AUFDECKUNG_MODE=${3:-explore}
shift $(( $# < 3 ? $# : 3 ))
export AUFDECKUNG_L2=0 AUFDECKUNG_RVIZ=0 AUFDECKUNG_RECORD="" AUFDECKUNG_DRONE=x500 AUFDECKUNG_TARGETS=box AUFDECKUNG_YOLO="" AUFDECKUNG_DECOYS=0
while [ $# -gt 0 ]; do
    case "$1" in
        --l2) AUFDECKUNG_L2=1 ;;
        --rviz) AUFDECKUNG_RVIZ=1 ;;
        --record) AUFDECKUNG_RECORD=${2:?--record needs a name, e.g. --record flight7}; shift ;;
        --ardupilot) AUFDECKUNG_DRONE=kameradrohne ;;
        --dolls) AUFDECKUNG_TARGETS=doll ;;
        --decoys) AUFDECKUNG_DECOYS=${2:?--decoys needs a number, e.g. --decoys 10}; shift ;;
        --yolo) AUFDECKUNG_YOLO=$(realpath "${2:?--yolo needs the weights file, e.g. --yolo models/baby_detector_v3.pt}"); shift ;;
        *) echo "unknown option '$1' (--l2, --rviz, --record NAME, --ardupilot, --dolls, --decoys N, --yolo WEIGHTS)"; exit 2 ;;
    esac
    shift
done
# ArduPilot's Gazebo plugin steps SITL once per physics step: 1 ms. PX4 keeps 4 ms.
if [ "$AUFDECKUNG_DRONE" = kameradrohne ]; then
    STEP_MS=1 AUTOPILOT=ardupilot
    [ "$AUFDECKUNG_MODE" = explore ] && { echo "the camera drone has no lidar: use mode prior or plan-only"; exit 2; }
else
    STEP_MS=4 AUTOPILOT=px4
fi
# Gazebo opens a window. Without access to the X server its GUI aborts ("Authorization required ...
# could not connect to display") and takes the simulation server with it: nothing spawns and the
# mission waits forever. The access is lost at every reboot of the host; the dev container grants
# it in initializeCommand, which runs only when VS Code starts the container, not when Docker does.
if command -v xdpyinfo >/dev/null && ! xdpyinfo >/dev/null 2>&1; then
    echo "cannot open windows on DISPLAY=${DISPLAY:-<unset>}: Gazebo's GUI would abort."
    echo "Allow it on the host (a terminal outside the container), once after each reboot:"
    echo "    xhost +local:root"
    exit 2
fi
if [ -n "$AUFDECKUNG_RECORD" ] && [ -e "bags/$AUFDECKUNG_RECORD" ]; then
    echo "bags/$AUFDECKUNG_RECORD already exists: choose another name (ros2 bag would refuse it)"; exit 2
fi
export AUFDECKUNG_REPO=$PWD
export AUFDECKUNG_WORLD_NAME=aufdeckung
python3 -m aufdeckung generate --preset "$AUFDECKUNG_PRESET" --seed "$AUFDECKUNG_SEED" --sdf --plot \
    --world-name "$AUFDECKUNG_WORLD_NAME" --out-dir simulation/worlds --physics-step-ms "$STEP_MS" \
    --targets "$AUFDECKUNG_TARGETS" --decoys "$AUFDECKUNG_DECOYS"
export AUFDECKUNG_SCENARIO=$PWD/simulation/worlds/${AUFDECKUNG_PRESET}_${AUFDECKUNG_SEED}.yaml
export AUFDECKUNG_WORLD=$PWD/simulation/worlds/${AUFDECKUNG_PRESET}_${AUFDECKUNG_SEED}.sdf
case "$AUFDECKUNG_MODE" in
    explore) export AUFDECKUNG_LAUNCH_ARGS="" ;;
    prior) export AUFDECKUNG_LAUNCH_ARGS="prior_scenario:=$AUFDECKUNG_SCENARIO" ;;
    plan-only) export AUFDECKUNG_LAUNCH_ARGS="prior_scenario:=$AUFDECKUNG_SCENARIO use_lidar:=false" ;;
    *) echo "unknown mode '$AUFDECKUNG_MODE' (explore, prior, plan-only)"; exit 2 ;;
esac
export AUFDECKUNG_LAUNCH_ARGS="$AUFDECKUNG_LAUNCH_ARGS autopilot:=$AUTOPILOT"
if [ "$AUTOPILOT" = ardupilot ]; then
    # Its camera (AR0234, 45 deg down ahead) and no lidar: aufdeckung/configs/kameradrohne.yaml
    export AUFDECKUNG_LAUNCH_ARGS="$AUFDECKUNG_LAUNCH_ARGS config_file:=$PWD/aufdeckung/configs/kameradrohne.yaml"
fi
echo "mode:     $AUFDECKUNG_MODE, drone: $AUFDECKUNG_DRONE ($AUTOPILOT)"
echo "L2 twin + Point-LIO: $([ "$AUFDECKUNG_L2" = 1 ] && echo on || echo off), RViz: $([ "$AUFDECKUNG_RVIZ" = 1 ] && echo on || echo off), recording: ${AUFDECKUNG_RECORD:-off}"
echo "targets:  $AUFDECKUNG_TARGETS, decoys: $AUFDECKUNG_DECOYS, YOLO detector: ${AUFDECKUNG_YOLO:-off}"
read -r START_X START_Y < <(python3 -c "import yaml,sys; s=yaml.safe_load(open('$AUFDECKUNG_SCENARIO'))['start']; print(s[0], s[1])")
export START_X START_Y
tmuxinator start aufdeckung-sim -p tmux/aufdeckung-sim.yml

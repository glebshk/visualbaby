#!/bin/bash
# Start ArduCopter SITL (built by scripts/setup-ardupilot.sh) for the drone spawned in Gazebo.
#   ./scripts/launch-sitl-ardupilot.sh <world.sdf>
# The drone's ArduPilotPlugin exchanges sensor data and motor outputs with SITL over UDP 9002; the
# ROS bridge (ardupilot_to_ros2) connects to MAVLink on tcp:127.0.0.1:5760.
# SITL's home is the world origin (its spherical_coordinates): Gazebo reports the drone's position
# from there, so GPS shows the start pad where it is in the world. Parameters start fresh each run
# (-w): copter defaults plus simulation/ardupilot/kameradrohne.parm.
set -e
WORLD=${1:?usage: $0 <world.sdf>}
REPO=$(cd "$(dirname "$0")/.." && pwd)
AP_DIR=${ARDUPILOT_DIR:-/sim/ardupilot}
BIN=$AP_DIR/build/sitl/bin/arducopter
[ -x "$BIN" ] || { echo "no ArduCopter SITL at $BIN: run ./scripts/setup-ardupilot.sh"; exit 1; }
HOME_LOC=$(python3 - "$WORLD" <<'EOF'
import sys
import xml.etree.ElementTree as ET
sph = ET.parse(sys.argv[1]).find("world/spherical_coordinates")
print(",".join(sph.findtext(k) for k in ("latitude_deg", "longitude_deg", "elevation")) + ",0")
EOF
)
RUN=${ARDUPILOT_RUN_DIR:-/tmp/ardupilot-sitl}
mkdir -p "$RUN" && cd "$RUN"
echo "ArduCopter SITL, home $HOME_LOC, waiting for Gazebo on UDP 9002 (run dir $RUN)"
exec "$BIN" --model JSON --speedup 1 -w -I0 --home "$HOME_LOC" \
    --defaults "$AP_DIR/Tools/autotest/default_params/copter.parm,$REPO/simulation/ardupilot/kameradrohne.parm"

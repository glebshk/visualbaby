#!/bin/bash
# Spawn the aufdeckung drone at the scenario start pad (cage ENU, metres).
#   ./scripts/spawn-x500-aufdeckung.sh [x] [y]
# Waits until the Gazebo world accepts new entities (a first start can take a minute,
# e.g. under WSL while shaders compile), retries, and exits non-zero if it never works,
# so the autopilot is not started against a world without a drone.
# AUFDECKUNG_DRONE=kameradrohne spawns the ArduPilot camera drone instead of PX4's x500.
X=${1:-0.0}
Y=${2:--18.0}
WORLD=${AUFDECKUNG_WORLD_NAME:-aufdeckung}
case "${AUFDECKUNG_DRONE:-x500}" in
    x500) MODEL=x500_aufdeckung NAME=x500 ;;
    kameradrohne) MODEL=kameradrohne NAME=kameradrohne ;;
    *) echo "unknown AUFDECKUNG_DRONE '$AUFDECKUNG_DRONE' (x500, kameradrohne)"; exit 2 ;;
esac
SDF="$(cd "$(dirname "$0")/.." && pwd)/simulation/$MODEL/model.sdf"
TRIES=${SPAWN_TRIES:-90}

has_drone() { gz model --list 2>/dev/null | grep -qw "$NAME"; }

for i in $(seq 1 "$TRIES"); do
    if has_drone; then
        echo "$NAME is in world '$WORLD'"
        exit 0
    fi
    if gz service -l 2>/dev/null | grep -qx "/world/$WORLD/create"; then
        OUT=$(gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
            --timeout 5000 --req "sdf_filename: \"$SDF\", name: \"$NAME\", pose: {position: {x: $X, y: $Y, z: 0.25}}" 2>&1)
        if echo "$OUT" | grep -q "data: true"; then
            echo "$NAME spawned at ($X, $Y) in world '$WORLD'"
            exit 0
        fi
        echo "spawn attempt $i/$TRIES failed: ${OUT:-no reply}"
    else
        echo "waiting for Gazebo world '$WORLD' ($i/$TRIES)..."
    fi
    sleep 2
done
echo "ERROR: could not spawn $NAME into world '$WORLD'. Is Gazebo running with that world?"
exit 1

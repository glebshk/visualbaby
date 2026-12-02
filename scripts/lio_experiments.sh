#!/bin/bash
# Point-LIO experiments on one recorded flight: replay each setting, compare each with the truth,
# and print one table of the results.
#
#   ./scripts/lio_experiments.sh NAME                       # the standard set below
#   ./scripts/lio_experiments.sh NAME TAG "ARGS" [TAG "ARGS" ...]   # your own set
#
# Standard set (ARGS are launch arguments of l2_lio_sim.launch.py, space-separated):
#   base          the drone's settings (as the flight's own Point-LIO)
#   input         use_imu_as_input:=true: the IMU drives the prediction
#   spread        plane fits only on neighbourhoods at least 4 cm wide across (not points on one
#                 ring); needs the patched Point-LIO: ./scripts/patch-point-lio.sh
#   input_spread  both
# Replays run at RATE times real speed (default 2; RATE=1 if one reports missed scans). Each takes
# the flight's length / RATE plus about a minute. A replay that exists is reused. Results:
# out/NAME_TAG.txt and out/NAME_TAG.png; out/NAME_flight.* is the flight's own Point-LIO.
cd "$(dirname "$0")/.." || exit 1
if [ $# -lt 1 ]; then
    sed -n '2,16p' "$0"; exit 2
fi
NAME=$1
shift
[ -f "bags/$NAME/metadata.yaml" ] || { echo "no recording bags/$NAME"; exit 2; }
if [ $# -eq 0 ]; then
    set -- base "" \
        input "use_imu_as_input:=true" \
        spread "lio_set:=mapping.plane_min_spread=0.04" \
        input_spread "use_imu_as_input:=true lio_set:=mapping.plane_min_spread=0.04"
fi
export RATE=${RATE:-2}
mkdir -p out
trap 'echo "stopped"; exit 130' INT

echo "== flight: the flight's own Point-LIO (full check, out/${NAME}_flight.txt)"
python3 scripts/l2_truth_check.py "bags/$NAME" --plot "out/${NAME}_flight.png" > "out/${NAME}_flight.txt" 2>&1 \
    || echo "   comparison failed: out/${NAME}_flight.txt"
TAGS=(flight)
while [ $# -ge 2 ]; do
    TAG=$1 ARGS=$2
    shift 2
    echo "== $TAG: ${ARGS:-the settings of the drone}"
    if [ -e "bags/${NAME}_lio_$TAG" ]; then
        echo "   reusing bags/${NAME}_lio_$TAG"
    else
        # shellcheck disable=SC2086  # ARGS: several launch arguments
        ./scripts/lio_replay.sh "$NAME" "$TAG" $ARGS || { echo "   replay failed"; continue; }
    fi
    python3 scripts/l2_truth_check.py "bags/$NAME" --lio "bags/${NAME}_lio_$TAG" --quick \
        --plot "out/${NAME}_$TAG.png" > "out/${NAME}_$TAG.txt" 2>&1 || echo "   comparison failed: out/${NAME}_$TAG.txt"
    TAGS+=("$TAG")
done

echo
echo "== $NAME: Point-LIO against the truth (m and deg; smaller is better)"
python3 - "$NAME" "${TAGS[@]}" <<'EOF'
import sys
name, tags = sys.argv[1], sys.argv[2:]
cols = [("climb_height_err", "climb: height"), ("climb_down_err", "down"),
        ("flight_down_med", "flight median: down"), ("flight_heading_med", "heading"),
        ("flight_horiz_med", "horiz"), ("flight_height_med", "height"),
        ("end_horiz", "landed: horiz"), ("end_height", "height"), ("map_ground_tilt", "map: ground tilt")]
print(f"{'run':14s}" + "".join(f"{label:>{max(8, len(label) + 2)}s}" for _, label in cols))
for tag in tags:
    vals = {}
    try:
        for line in open(f"out/{name}_{tag}.txt"):
            if line.startswith("summary:"):
                vals = dict(kv.split("=") for kv in line.split()[1:])
    except OSError:
        pass
    row = "".join(f"{vals.get(key, '-'):>{max(8, len(label) + 2)}s}" for key, label in cols)
    print(f"{tag:14s}{row}")
print("climb: when the first climb ends; flight median: take-off to landing; landed: the last pose.")
print("Truth: the true-pose map's ground is level (see out/" + name + "_flight.txt, section 3).")
EOF

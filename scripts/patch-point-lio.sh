#!/bin/bash
# Apply this repository's Point-LIO changes (patches/point_lio_ros2/*.patch) to a checkout of
# dfloreaa/point_lio_ros2 (tested on a8e2d0d) and rebuild it. Safe to run again.
#
#   ./scripts/patch-point-lio.sh                 # src/third_party/point_lio_ros2, as in simulation
#   ./scripts/patch-point-lio.sh PATH            # another checkout, e.g. on the drone
#
# plane-min-spread.patch: mapping.plane_min_spread (m, default 0 = off, as unpatched). Point-LIO
# fits a plane through each point's 5 nearest map points; when those lie on a line (e.g. on one
# ring of a ring-scanning lidar's map) the plane can tilt any way and pulls the pose wrong. With
# 0.04, such neighbourhoods are not used.
cd "$(dirname "$0")/.." || exit 1
DIR=${1:-src/third_party/point_lio_ros2}
[ -f "$DIR/package.xml" ] || { echo "no Point-LIO checkout at $DIR (pass its path)"; exit 2; }
for p in patches/point_lio_ros2/*.patch; do
    if git -C "$DIR" apply --reverse --check "$PWD/$p" 2>/dev/null; then
        echo "already applied: $p"
    elif git -C "$DIR" apply --check "$PWD/$p"; then
        git -C "$DIR" apply "$PWD/$p" && echo "applied: $p"
    else
        echo "does not apply: $p (another Point-LIO version?)"; exit 1
    fi
done
WS=$(cd "$DIR" && pwd)  # the colcon workspace: the folder above the "src" that holds the checkout
while [ "$WS" != / ] && [ "$(basename "$WS")" != src ]; do WS=$(dirname "$WS"); done
[ "$WS" = / ] && { echo "$DIR is not inside a workspace's src folder: build point_lio yourself"; exit 1; }
WS=$(dirname "$WS")
echo "building point_lio in $WS"
(cd "$WS" && colcon build --symlink-install --packages-select point_lio) || exit 1
echo "done: Point-LIO knows mapping.plane_min_spread (default 0 = off)"

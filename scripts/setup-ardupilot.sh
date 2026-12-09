#!/bin/bash
# Build ArduCopter SITL (Copter-4.7.3, the camera drone's version) and ArduPilot's Gazebo plugin.
# Run inside the dev container. First run about 10 min; afterwards it only checks.
# Both live under /sim next to PX4: a new container needs this script again.
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
AP_DIR=${ARDUPILOT_DIR:-/sim/ardupilot}
GZ_DIR=${ARDUPILOT_GAZEBO_DIR:-/sim/ardupilot_gazebo}
AP_TAG=Copter-4.7.3
GZ_COMMIT=f116b03552d05c8d0b0bed5ed67033a1183121d1   # ardupilot_gazebo main of 2026-10-29
export PIP_ROOT_USER_ACTION=ignore PIP_DISABLE_PIP_VERSION_CHECK=1

dpkg -s rapidjson-dev >/dev/null 2>&1 || { apt-get update -qq && apt-get install -y -qq rapidjson-dev; }
# ArduPilot's build generates code with empy 3 (empy 4 breaks it).
python3 -m pip install -q empy==3.3.4 pexpect future

if [ ! -d "$AP_DIR/.git" ]; then
    git clone --depth 1 --branch "$AP_TAG" https://github.com/ArduPilot/ardupilot.git "$AP_DIR"
fi
cd "$AP_DIR"
git submodule update --init --recursive --depth 1
# 4.7.3 reads the simulator's rangefinders (JSON rng_1..6) from the wrong received-field bits:
# rng_1 only arrives when the simulator also sends "attitude", which ardupilot_gazebo does not.
# ArduPilot master has this fix; apply it until a release does.
PATCH=$REPO/simulation/ardupilot/sim_json_rangefinder.patch
if git apply --check "$PATCH" 2>/dev/null; then
    git apply "$PATCH"
    echo "applied $(basename "$PATCH")"
fi
[ -f build/sitl/ap_config.h ] || ./waf configure --board sitl
./waf copter

if [ ! -d "$GZ_DIR/.git" ]; then
    git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$GZ_DIR"
fi
cd "$GZ_DIR"
git checkout -q "$GZ_COMMIT"
GZ_VERSION=harmonic cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
cmake --build build -j"$(nproc)" --target ArduPilotPlugin

echo "ArduCopter SITL: $AP_DIR/build/sitl/bin/arducopter ($AP_TAG)"
echo "Gazebo plugin:   $GZ_DIR/build/libArduPilotPlugin.so"

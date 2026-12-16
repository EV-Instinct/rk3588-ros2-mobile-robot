#!/usr/bin/env bash
# Use a disposable workspace. No dependency on the vehicle filesystem.
set -eo pipefail
pkg=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/foxy/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
work=$(mktemp -d)
mkdir -p "$work/src"
ln -s "$pkg" "$work/src/instinct_mapping"
cd "$work"
colcon build --packages-select instinct_mapping --cmake-args -DBUILD_TESTING=ON
source "$work/install/setup.bash"
export ROS_DOMAIN_ID=0
cd build/instinct_mapping
ctest --output-on-failure
./core_checks
./trajectory > "$work/trajectory.csv"
diff -u <(tr -d "\r" < "$pkg/docs/trajectory.csv") "$work/trajectory.csv"
cd "$pkg"
python3 -m unittest discover -s tests -v
python3 tests/ros_smoke.py

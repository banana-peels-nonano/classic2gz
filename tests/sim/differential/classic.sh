#!/usr/bin/env bash
# Runs the Classic test worlds in real Gazebo Classic and records what ROS sees.
#
#   bash tests/sim/differential/classic.sh RESULTS_DIR
#
# Needs Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic 11:
#   sudo apt install ros-humble-gazebo-ros-pkgs xvfb
# Writes classic_straight.json, classic_turn.json, classic_sensors.json and classic_versions.txt.
# Then run new.sh on a machine with the new Gazebo, and compare.py on both sets of results.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
sim_dir=$(cd "$here/.." && pwd)
results=$(mkdir -p "$1" && cd "$1" && pwd)
work=$(mktemp -d)

set +u; . /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=$(( 100 + $$ % 100 )) ROS_LOCALHOST_ONLY=1
# Classic renders the camera through X; without a display, use a virtual one.
if [ -z "${DISPLAY:-}" ]; then
  Xvfb :93 -screen 0 1024x768x24 > "$work/xvfb.log" 2>&1 &
  xvfb=$!
  export DISPLAY=:93
  trap 'kill "$xvfb" 2>/dev/null' EXIT
  sleep 1
fi
# Classic publishes /clock at 10 Hz by default, which would put the 4.5 s drive command on a 0.1 s grid.
printf 'gazebo:\n  ros__parameters:\n    publish_rate: 200.0\n' > "$work/clock.yaml"

stop() {  # gzserver does not always exit on SIGTERM: ask, wait up to 10 s, then force
  kill -INT "$1" 2>/dev/null || true
  for _ in $(seq 10); do kill -0 "$1" 2>/dev/null || break; sleep 1; done
  kill -9 "$1" 2>/dev/null || true
  pkill -9 -x gzserver 2>/dev/null || true
  sleep 1
}

run() {  # run SCENARIO WORLD KIND [DRIVE]
  local scenario=$1 world=$2 kind=$3 drive=${4:-}
  gzserver --verbose -s libgazebo_ros_init.so "$sim_dir/$world" --ros-args --params-file "$work/clock.yaml" \
    > "$work/gz_$scenario.log" 2>&1 &
  local server=$!
  sleep 8
  python3 "$here/measure.py" "$kind" ${drive:+"$drive"} > "$results/classic_$scenario.json"
  stop "$server"
  echo "measured $scenario in Gazebo Classic"
}

run straight classic_diff_drive.sdf drive straight
run turn classic_diff_drive.sdf drive turn
run sensors classic_sensors.sdf sensors

{  # each line on its own: a closed pipe must not end the script under pipefail
  gzserver --version 2>&1 | grep -i "version" || true
  dpkg-query -W -f='${Package} ${Version}\n' ros-humble-gazebo-ros ros-humble-gazebo-plugins 2>/dev/null || true
} > "$results/classic_versions.txt"
cat "$results/classic_versions.txt"

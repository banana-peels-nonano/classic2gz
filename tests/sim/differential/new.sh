#!/usr/bin/env bash
# Migrates copies of the Classic test worlds, runs them in the new Gazebo with ros_gz_bridge, and records
# what ROS sees, with the same measuring script that classic.sh uses.
#
#   bash tests/sim/differential/new.sh RESULTS_DIR
#
# Needs the new Gazebo, ROS 2 with ros_gz_bridge (Jazzy: sudo apt install ros-jazzy-ros-gz) and classic2gz.
# Writes new_straight.json, new_turn.json, new_sensors.json, report_drive.txt, report_sensors.txt and
# new_versions.txt.
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
results=$(mkdir -p "$1" && cd "$1" && pwd)
. "$here/../common.sh"
find_ros_bridge
if [ -z "$bridge_exe" ] || [ -z "$ros_python" ]; then
  echo "ros_gz_bridge or rclpy not found (bridge: '${bridge_exe:-none}', python with rclpy: '${ros_python:-none}')"
  exit 2
fi

migrated() {  # migrated KIND WORLD -> path of a migrated copy; the report goes to RESULTS_DIR
  cp "$sim_dir/$2" "$work/$1.sdf"
  classic2gz migrate "$work/$1.sdf" > "$results/report_$1.txt" 2>&1
  classic2gz migrate "$work/$1.sdf" --write > /dev/null 2>&1 || { echo "migrate failed on $2"; exit 1; }
  echo "$work/$1.sdf"
}

run() {  # run SCENARIO WORLD_FILE KIND [DRIVE] [gz sim arguments...]
  local scenario=$1 world=$2 kind=$3 drive=$4; shift 4
  start_sim "$scenario" "$world" "$@"
  start_bridge "$scenario" "${world%.sdf}.bridge.yaml"
  "$ros_python" "$here/measure.py" "$kind" ${drive:+"$drive"} > "$results/new_$scenario.json"
  stop_sim
  echo "measured $scenario in the new Gazebo"
}

drive=$(migrated drive classic_diff_drive.sdf)
run straight "$drive" drive straight
run turn "$drive" drive turn

sensors=$(migrated sensors classic_sensors.sdf)
add_world_systems "$sensors" physics commands scene imu sensors  # what the report lists under "Needed in other files"
run sensors "$sensors" sensors "" --headless-rendering

{
  gz sim --versions 2>/dev/null | sed -n '1s/^/gz sim /p' || true
  classic2gz --version 2>/dev/null || true
  dpkg-query -W -f='${Package} ${Version}\n' "ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge" 2>/dev/null || true
} > "$results/new_versions.txt"
cat "$results/new_versions.txt"
rm -rf "$work"

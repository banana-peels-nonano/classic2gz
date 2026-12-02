#!/usr/bin/env bash
# Control experiment: gz-sim's DiffDrive reads
# <odom_publish_frequency> and ignores <odom_publisher_frequency>, the spelling used in the public
# TurtleBot3 migration (ROBOTIS-GIT/turtlebot3_simulations, branch jazzy).
#
# Runs the same robot twice at a requested 20 Hz, once with each spelling, and counts odometry
# messages. Nothing here tests classic2gz itself.
#
# Usage: bash tests/sim/frequency_control.sh
set -uo pipefail
. "$(dirname "$0")/common.sh"
echo "gz sim: $(gz sim --version | head -1)"

cp "$sim_dir/classic_diff_drive.sdf" "$work/right.sdf"
classic2gz migrate "$work/right.sdf" --write > /dev/null || { echo "migrate failed"; exit 1; }
sed 's/odom_publish_frequency/odom_publisher_frequency/g' "$work/right.sdf" > "$work/wrong.sdf"
grep -q "odom_publisher_frequency" "$work/wrong.sdf" || { echo "could not build the control file"; exit 1; }

for variant in right wrong; do
  start_sim "$variant" "$work/$variant.sdf"
  count=$(count_messages /odom 4 '^header')
  stop_sim
  tag=$(grep -o 'odom_publish[a-z_]*frequency' "$work/$variant.sdf" | head -1)
  echo "<$tag>20: $count odometry messages in 4 s = $(python3 -c "print(round($count / 4, 1))") Hz"
done
echo
echo "Reading: about 20 Hz for odom_publish_frequency and about 50 Hz for odom_publisher_frequency"
echo "means the second spelling is ignored and the plugin's default applies."

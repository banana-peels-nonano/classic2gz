#!/usr/bin/env bash
# Simulator smoke test for `classic2gz migrate`. Needs the new Gazebo (`gz`) on PATH,
# which on ROS 2 Jazzy means: source /opt/ros/jazzy/setup.bash
#
# It migrates a copy of classic_diff_drive.sdf, runs it headless in gz sim, and checks
# what only a simulator can show: the plugins load, the promised topics exist, the
# odometry carries the Classic frame names and rate, and the robot moves when told to.
#
# Usage: tests/sim/smoke.sh        (exit code 0 = every check passed)
set -uo pipefail

here=$(cd "$(dirname "$0")" && pwd)
work=$(mktemp -d)
failures=0
check() {  # check "description" command...
  local what=$1; shift
  if "$@" >/dev/null 2>&1; then echo "PASS  $what"; else echo "FAIL  $what"; failures=$((failures + 1)); fi
}

command -v gz >/dev/null || { echo "gz not found on PATH; source your ROS 2 setup first"; exit 2; }
command -v classic2gz >/dev/null || { echo "classic2gz not found; activate the virtual environment"; exit 2; }
echo "gz sim: $(gz sim --version | head -1)"

cp "$here/classic_diff_drive.sdf" "$work/world.sdf"
classic2gz migrate "$work/world.sdf" --write > "$work/report.txt" || { echo "FAIL  migrate exited $?"; cat "$work/report.txt"; exit 1; }
echo "PASS  migrate rewrote the file"

gz sim -s -r "$work/world.sdf" > "$work/gz.log" 2>&1 &
server=$!
trap 'kill $server 2>/dev/null; wait $server 2>/dev/null; echo "work directory: $work"' EXIT
sleep 6

check "gz sim is still running" kill -0 "$server"
check "no plugin failed to load" bash -c "! grep -Ei 'failed to load|error while loading|unable to find' '$work/gz.log'"

gz topic -l > "$work/topics.txt" 2>&1
for topic in /odom /tf /joint_states; do
  check "gz topic $topic exists" grep -qx "$topic" "$work/topics.txt"
done

timeout 15 gz topic -e -t /odom -n 1 > "$work/odom_before.txt" 2>&1
check "odometry frame_id is 'odom'" grep -q 'value: "odom"' "$work/odom_before.txt"
check "odometry child_frame_id is 'base_footprint'" grep -q 'value: "base_footprint"' "$work/odom_before.txt"

# Rate: <update_rate>20 became <odom_publish_frequency>20. If the name were wrong the
# plugin would fall back to its default of 50 Hz. Count messages over 4 seconds.
timeout 4 gz topic -e -t /odom > "$work/odom_stream.txt" 2>&1
count=$(grep -c '^header' "$work/odom_stream.txt")
echo "      odometry messages in 4 s: $count (expected about 80 at 20 Hz; about 200 would mean 50 Hz)"
check "odometry rate is about 20 Hz, not the 50 Hz default" test "$count" -ge 50 -a "$count" -le 120

# Drive forward. The command is repeated because a single message can beat discovery.
for _ in 1 2 3 4 5 6; do
  gz topic -t /cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.3}' >/dev/null 2>&1
  sleep 0.5
done
sleep 2
timeout 15 gz topic -e -t /odom -n 1 > "$work/odom_after.txt" 2>&1
x=$(python3 - "$work/odom_after.txt" <<'PY'
import re, sys
text = open(sys.argv[1]).read()
match = re.search(r"position\s*\{[^}]*?\bx:\s*([-+0-9.eE]+)", text)
print(match.group(1) if match else "0")
PY
)
echo "      odometry x after driving: $x m"
check "the robot moved forward on /cmd_vel" python3 -c "import sys; sys.exit(0 if float('$x') > 0.2 else 1)"

timeout 15 gz topic -e -t /joint_states -n 1 > "$work/joints.txt" 2>&1
check "joint states name the wheel joints" grep -q 'left_wheel_joint' "$work/joints.txt"

echo
if [ "$failures" -eq 0 ]; then echo "ALL CHECKS PASSED"; else echo "$failures CHECK(S) FAILED; see $work"; fi
exit "$failures"

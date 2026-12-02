#!/usr/bin/env bash
# Simulator smoke test for `classic2gz migrate`. Needs the new Gazebo; uses ROS 2 and ros_gz_bridge
# when they are installed.
#
# It migrates copies of the Classic test world, runs them headless in gz sim, and checks what only a
# running system can show:
#   Part 1  Gazebo side: plugins load, topics exist, frames and rates are the Classic ones, the robot
#           drives at the commanded speed, and odometry agrees with the simulator's ground truth.
#   Part 2  ROS side: the generated bridge file is accepted by ros_gz_bridge, and a ROS node sees the
#           topics, types, frames, rates and acceleration limit the Classic robot had.
#   Part 3  The same robot with a namespace on its plugins.
#   Part 4  An IMU, two lidars and a camera: from Gazebo and from ROS. Lidars and cameras are rendered;
#           where rendering is unavailable that part is reported as skipped, with the simulator's reason.
#
# Usage: bash tests/sim/smoke.sh       (exit code = number of failed checks)
set -uo pipefail
. "$(dirname "$0")/common.sh"
echo "gz sim: $(gz sim --version | head -1)"

# ------------------------------------------------------------------ 1. Gazebo side
echo; echo "Part 1: Gazebo side"
cp "$sim_dir/classic_diff_drive.sdf" "$work/drive.sdf"
check "migrate rewrites the world" classic2gz migrate "$work/drive.sdf" --write
start_sim drive "$work/drive.sdf"
check "gz sim is still running" kill -0 "$server"
check "the simulator log reports no missing plugin or engine" no_load_errors drive
show_errors drive
gz topic -l > "$work/topics_drive.txt" 2>&1
for topic in /cmd_vel /odom /tf /joint_states; do
  check "gz topic $topic exists" grep -qx "$topic" "$work/topics_drive.txt"
done
echo_one /odom "$work/odom_before.txt"
check "odometry frame_id is 'odom'" grep -q 'value: "odom"' "$work/odom_before.txt"
check "odometry child_frame_id is 'base_footprint'" grep -q 'value: "base_footprint"' "$work/odom_before.txt"

count=$(count_messages /odom 4 '^header')
echo "      odometry messages in 4 s: $count (about 80 at 20 Hz; about 200 would mean the 50 Hz default)"
check "odometry rate is about 20 Hz" between "$count" 50 120
count=$(count_messages /joint_states 4 '^header')
echo "      joint state messages in 4 s: $count (about 40 at 10 Hz; thousands would mean every step)"
check "joint state rate is about 10 Hz (gz-sim 8.14 or later)" between "$count" 25 60

for _ in 1 2 3 4 5 6; do  # repeated: a single message can beat discovery
  gz topic -t /cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.3}' >/dev/null 2>&1
  sleep 0.5
done
sleep 2
echo_one /odom "$work/odom_moving.txt"
speed=$(field "$work/odom_moving.txt" 'twist\s*\{\s*linear\s*\{[^}]*?\bx:\s*([-+0-9.eE]+)')
echo "      odometry forward speed while driving: $speed m/s (commanded 0.3)"
check "the robot drives at the commanded speed" between "$speed" 0.27 0.33
for _ in 1 2 3 4; do
  gz topic -t /cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.0}' >/dev/null 2>&1
  sleep 0.5
done
sleep 2
echo_one /odom "$work/odom_after.txt"
echo_one /world/smoke/dynamic_pose/info "$work/truth.txt"
x_odom=$(field "$work/odom_after.txt" 'pose\s*\{\s*position\s*\{[^}]*?\bx:\s*([-+0-9.eE]+)')
x_true=$(field "$work/truth.txt" 'name:\s*"bot"\s*id:\s*\d+\s*position\s*\{[^}]*?\bx:\s*([-+0-9.eE]+)')
echo "      distance driven: odometry $x_odom m, simulator ground truth $x_true m"
check "the robot moved forward" between "$x_odom" 0.5 100
# A wheel radius wrong by a factor of two would show up here as a factor of two.
check "odometry agrees with ground truth within 5 %" python3 -c \
  "import sys; o, t = float('$x_odom'), float('$x_true'); sys.exit(0 if t > 0.5 and abs(o - t) <= 0.05 * t else 1)"
echo_one /joint_states "$work/joints.txt"
check "joint states name the wheel joints" grep -q 'left_wheel_joint' "$work/joints.txt"
stop_sim

# ------------------------------------------------------------------ 2. ROS side
echo; echo "Part 2: ROS side, through ros_gz_bridge with the generated bridge file"
find_ros_bridge
if [ -z "$bridge_exe" ] || [ -z "$ros_python" ]; then
  echo "SKIP  ros_gz_bridge or rclpy was not found (bridge: '${bridge_exe:-none}', python with rclpy: '${ros_python:-none}')."
  echo "      On ROS 2 Jazzy: sudo apt install ros-jazzy-ros-gz-bridge"
  skipped=$((skipped + 2))
  finish
fi
start_sim ros "$work/drive.sdf"
start_bridge ros "$work/drive.bridge.yaml"
check "ros_gz_bridge accepts the generated file and keeps running" kill -0 "$bridge"
"$ros_python" "$sim_dir/ros_probe.py" | tee "$work/probe.txt" | grep -v '^ROS_ODOM'
failures=$((failures + PIPESTATUS[0]))
echo_one /world/smoke/dynamic_pose/info "$work/truth_ros.txt"
x_ros=$(sed -n 's/^ROS_ODOM_X=//p' "$work/probe.txt")
x_true=$(field "$work/truth_ros.txt" 'name:\s*"bot"\s*id:\s*\d+\s*position\s*\{[^}]*?\bx:\s*([-+0-9.eE]+)')
echo "      distance driven: ROS odometry ${x_ros:-none} m, simulator ground truth $x_true m"
check "ROS odometry agrees with ground truth within 5 %" python3 -c \
  "import sys; o, t = float('${x_ros:-0}'), float('$x_true'); sys.exit(0 if t > 0.5 and abs(o - t) <= 0.05 * t else 1)"
stop_sim

# ------------------------------------------------------------------ 3. namespaced plugins
echo; echo "Part 3: the same robot with <ros><namespace>tb3</namespace></ros> on both plugins"
sed 's|\(\s*\)<update_rate>|\1<ros><namespace>tb3</namespace></ros>\n\1<update_rate>|' "$sim_dir/classic_diff_drive.sdf" > "$work/spaced.sdf"
check "the test input has a namespace on both plugins" test "$(grep -c '<namespace>tb3</namespace>' "$work/spaced.sdf")" -eq 2
check "migrate rewrites the namespaced world" classic2gz migrate "$work/spaced.sdf" --write
start_sim spaced "$work/spaced.sdf"
gz topic -l > "$work/topics_spaced.txt" 2>&1
for topic in /tb3/cmd_vel /tb3/odom /tb3/joint_states /tf; do
  check "gz topic $topic exists" grep -qx "$topic" "$work/topics_spaced.txt"
done
check "nothing is left on the un-namespaced /cmd_vel" bash -c "! grep -qx /cmd_vel '$work/topics_spaced.txt'"
start_bridge spaced "$work/spaced.bridge.yaml"
check "ros_gz_bridge accepts the namespaced bridge file" kill -0 "$bridge"
"$ros_python" "$sim_dir/ros_probe.py" --namespace tb3 | grep -v '^ROS_ODOM'
failures=$((failures + PIPESTATUS[0]))
stop_sim

# ------------------------------------------------------------------ 4. sensors
echo; echo "Part 4: IMU, lidars and camera"
cp "$sim_dir/classic_sensors.sdf" "$work/sensors.sdf"
check "migrate rewrites the sensor world" classic2gz migrate "$work/sensors.sdf" --write
check "the report names the world systems the sensors need" \
  bash -c "classic2gz migrate '$sim_dir/classic_sensors.sdf' | grep -q 'gz-sim-imu-system' && classic2gz migrate '$sim_dir/classic_sensors.sdf' | grep -q 'gz-sim-sensors-system'"
add_world_systems "$work/sensors.sdf" physics commands scene imu sensors
start_sim sensors "$work/sensors.sdf" --headless-rendering
sleep 6   # rendering sensors take longer to come up
check "gz sim is still running" kill -0 "$server"
gz topic -l > "$work/topics_sensors.txt" 2>&1
check "gz topic /imu exists" grep -qx /imu "$work/topics_sensors.txt"
rendered=imu
if grep -qx /scan "$work/topics_sensors.txt"; then
  rendered=imu,rendered
  for topic in /scan /cloud/out/points /front/image_raw /front/camera_info; do
    check "gz topic $topic exists" grep -qx "$topic" "$work/topics_sensors.txt"
  done
else
  echo "SKIP  lidar and camera: the rendering sensors did not start. The simulator says:"
  sed 's/\x1b\[[0-9;]*m//g' "$work/gz_sensors.log" | grep -E 'Err|ogre|render|EGL' | head -n 5 | sed 's/^/      /'
  skipped=$((skipped + 1))
fi
start_bridge sensors "$work/sensors.bridge.yaml"
check "ros_gz_bridge accepts the sensor bridge file" kill -0 "$bridge"
"$ros_python" "$sim_dir/ros_sensor_probe.py" --parts "$rendered"
failures=$((failures + $?))
finish

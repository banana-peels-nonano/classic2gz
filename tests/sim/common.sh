# Shared by the scripts in tests/sim. Source it; do not run it.
#
# Finds `gz` and `classic2gz` without relying on how the caller's shell was set up. (Activating a
# virtual environment a second time restores the PATH saved at its first activation, which silently
# drops whatever a ROS setup file added in between. That cost one failed run in November 2026.)

sim_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_dir=$(cd "$sim_dir/../.." && pwd)
work=$(mktemp -d)
failures=0
skipped=0
server=""
bridge=""

if ! command -v gz >/dev/null 2>&1 || [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  for setup in "/opt/ros/${ROS_DISTRO:-none}/setup.bash" /opt/ros/*/setup.bash; do
    if [ -f "$setup" ]; then
      set +u; . "$setup"; set -u   # ROS setup files read unset variables
      echo "sourced $setup"
      break
    fi
  done
fi
if ! command -v classic2gz >/dev/null 2>&1 && [ -x "$repo_dir/.venv/bin/classic2gz" ]; then
  PATH="$repo_dir/.venv/bin:$PATH"
fi
command -v gz >/dev/null 2>&1 || { echo "gz not found, and no ROS setup file under /opt/ros provided it"; exit 2; }
command -v classic2gz >/dev/null 2>&1 || { echo "classic2gz not found; install it or activate its virtual environment"; exit 2; }

# Private gz-transport partition and ROS domain: nothing else running on this machine can interfere.
export GZ_PARTITION="classic2gz_smoke_$$"
# Everything in this test runs on this machine, so gz-transport is pinned to loopback. Left to choose an
# interface itself, it can pick one on which its discovery traffic never arrives (a firewall, or a Wi-Fi
# network that drops it): the simulator then runs, but no other process sees its topics. Seen on 2 Dec 2026.
export GZ_IP="${GZ_IP:-127.0.0.1}"
export ROS_DOMAIN_ID=$(( 100 + $$ % 100 ))
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

check() {  # check "description" command...
  local what=$1; shift
  if "$@" >/dev/null 2>&1; then echo "PASS  $what"; else echo "FAIL  $what"; failures=$((failures + 1)); fi
}

start_sim() {  # start_sim NAME WORLD [extra gz sim arguments]
  local name=$1 world=$2; shift 2
  gz sim -s -r "$@" "$world" > "$work/gz_$name.log" 2>&1 &
  server=$!
  sleep 6
}

stop_sim() {  # gz sim does not always exit on SIGTERM, and an unbounded wait would hang the test: ask, then force
  [ -n "$bridge" ] && kill "$bridge" 2>/dev/null
  [ -n "$server" ] && kill "$server" 2>/dev/null
  pkill -f "$work/" 2>/dev/null   # the simulation server is a child of the `gz` launcher
  local _
  for _ in $(seq 10); do pgrep -f "$work/" >/dev/null || break; sleep 1; done
  pkill -9 -f "$work/" 2>/dev/null
  wait 2>/dev/null
  server=""; bridge=""
  sleep 1
}

no_load_errors() {  # no_load_errors NAME: nothing in the simulator log says a plugin or an engine is missing
  ! grep -Eiq "failed to (load|find)|error while loading|unable to find|couldn.t find shared library" "$work/gz_$1.log"
}

show_errors() {  # show_errors NAME: the simulator's own error lines, colour codes removed
  sed 's/\x1b\[[0-9;]*m//g' "$work/gz_$1.log" | grep -F '[Err]' | cut -c1-200 | sed 's/^/      simulator: /' | head -n 6
}

echo_one() {  # echo_one TOPIC FILE
  timeout 15 gz topic -e -t "$1" -n 1 > "$2" 2>&1
}

count_messages() {  # count_messages TOPIC SECONDS PATTERN -> number of messages
  timeout "$2" gz topic -e -t "$1" > "$work/stream.txt" 2>&1
  grep -c "$3" "$work/stream.txt"
}

field() {  # field FILE REGEX -> first capture group, or 0 (protobuf text omits zero-valued fields)
  python3 - "$1" "$2" <<'PY'
import re, sys
match = re.search(sys.argv[2], open(sys.argv[1]).read(), re.DOTALL)
print(match.group(1) if match else "0")
PY
}

between() {  # between VALUE LOW HIGH
  python3 -c "import sys; v, lo, hi = map(float, sys.argv[1:]); sys.exit(0 if lo <= v <= hi else 1)" "$1" "$2" "$3"
}

add_world_systems() {  # add_world_systems WORLD system...: what the migration report says the world needs
  python3 - "$@" <<'PY'
import sys
systems = {
    "physics": '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
    "commands": '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
    "scene": '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
    "imu": '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
    "sensors": '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
               "<render_engine>ogre2</render_engine></plugin>",
}
path, wanted = sys.argv[1], sys.argv[2:]
text = open(path).read()
marker = '<world name="smoke">'
assert marker in text, "world element not found"
open(path, "w").write(text.replace(marker, marker + "".join(f"\n    {systems[name]}" for name in wanted), 1))
PY
}

find_ros_bridge() {  # sets bridge_exe and ros_python, or leaves them empty
  bridge_exe=""; ros_python=""
  local prefix candidate
  local prefixes=${AMENT_PREFIX_PATH:-}
  for prefix in ${prefixes//:/ }; do
    if [ -x "$prefix/lib/ros_gz_bridge/parameter_bridge" ]; then bridge_exe="$prefix/lib/ros_gz_bridge/parameter_bridge"; break; fi
  done
  # rclpy is built for the system Python and needs its packages (PyYAML, numpy). The python3 of a virtual
  # environment usually has neither, so the system interpreters are tried as well.
  for candidate in python3 /usr/bin/python3 /usr/bin/python3.12 /usr/bin/python3.10; do
    if command -v "$candidate" >/dev/null 2>&1 && "$candidate" -c "import rclpy, nav_msgs.msg, tf2_msgs.msg" >/dev/null 2>&1; then
      ros_python=$candidate; break
    fi
  done
}

start_bridge() {  # start_bridge NAME CONFIG
  "$bridge_exe" --ros-args -p config_file:="$2" > "$work/bridge_$1.log" 2>&1 &
  bridge=$!
  sleep 3
}

finish() {
  stop_sim
  echo
  if [ "$failures" -eq 0 ] && [ "$skipped" -eq 0 ]; then
    echo "ALL CHECKS PASSED"
  elif [ "$failures" -eq 0 ]; then
    echo "ALL CHECKS THAT RAN PASSED; $skipped part(s) were skipped, see above"
  else
    echo "$failures check(s) FAILED; logs are in $work"
  fi
  exit "$failures"
}
trap 'stop_sim' EXIT

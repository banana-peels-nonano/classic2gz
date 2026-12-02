"""ROS-side half of the smoke test: what a ROS 2 node sees of the migrated robot through ros_gz_bridge.

Listens on the bridged topics, drives the robot with a velocity command, and prints PASS/FAIL lines.
Exit code = number of failed checks. Needs a sourced ROS 2 (rclpy).
"""

import argparse
import itertools
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

parser = argparse.ArgumentParser()
parser.add_argument("--namespace", default="", help="namespace the Classic plugins were given, if any")
parser.add_argument("--speed", type=float, default=0.3)
parser.add_argument("--acceleration", type=float, default=1.0, help="the Classic max_wheel_acceleration")
parser.add_argument("--odom-rate", type=float, default=20.0)
parser.add_argument("--joint-rate", type=float, default=10.0)
args = parser.parse_args()

rclpy.init()
node = Node("classic2gz_smoke", namespace=args.namespace or None)
odometry, transforms, joints = [], [], []


def stamp(message) -> float:
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


node.create_subscription(Odometry, "odom", odometry.append, 100)
node.create_subscription(TFMessage, "/tf", lambda m: transforms.extend(m.transforms), 100)
node.create_subscription(JointState, "joint_states", joints.append, 100)
command = node.create_publisher(Twist, "cmd_vel", 10)

DURATION, DRIVE_FROM, DRIVE_UNTIL = 9.0, 1.5, 6.0
start = time.time()
while (elapsed := time.time() - start) < DURATION:
    rclpy.spin_once(node, timeout_sec=0.02)
    twist = Twist()
    if DRIVE_FROM <= elapsed <= DRIVE_UNTIL:
        twist.linear.x = args.speed
    command.publish(twist)

failures = 0


def check(what: str, passed: bool, detail: str = "") -> None:
    global failures
    failures += not passed
    print(f"{'PASS' if passed else 'FAIL'}  ROS: {what}" + (f"   [{detail}]" if detail and not passed else ""))


def rate(messages) -> float:
    span = stamp(messages[-1]) - stamp(messages[0]) if len(messages) > 2 else 0.0
    return (len(messages) - 1) / span if span > 0 else 0.0


prefix = "/" + args.namespace.strip("/") + "/" if args.namespace.strip("/") else "/"
known = dict(node.get_topic_names_and_types())
for name, kind in ((f"{prefix}cmd_vel", "geometry_msgs/msg/Twist"), (f"{prefix}odom", "nav_msgs/msg/Odometry"),
                   (f"{prefix}joint_states", "sensor_msgs/msg/JointState"), ("/tf", "tf2_msgs/msg/TFMessage"),
                   ("/clock", "rosgraph_msgs/msg/Clock")):
    check(f"topic {name} carries {kind}", kind in known.get(name, []), str(known.get(name)))

check("odometry arrives", len(odometry) > 10, f"{len(odometry)} messages")
if len(odometry) > 10:
    frames = {(m.header.frame_id, m.child_frame_id) for m in odometry}
    check("odometry frames are odom -> base_footprint", frames == {("odom", "base_footprint")}, str(frames))
    measured = rate(odometry)
    print(f"      ROS: odometry rate {measured:.1f} Hz in simulation time (Classic update_rate was {args.odom_rate:g})")
    check("odometry rate matches the Classic update_rate", abs(measured - args.odom_rate) <= 0.15 * args.odom_rate)
    speeds = [m.twist.twist.linear.x for m in odometry]
    print(f"      ROS: top speed {max(speeds):.3f} m/s (commanded {args.speed:g} on {prefix}cmd_vel)")
    check("the robot obeys a ROS velocity command", abs(max(speeds) - args.speed) <= 0.1 * args.speed)
    slopes = [(b.twist.twist.linear.x - a.twist.twist.linear.x) / (stamp(b) - stamp(a))
              for a, b in itertools.pairwise(odometry) if stamp(b) > stamp(a)]
    print(f"      ROS: acceleration between {min(slopes):.2f} and {max(slopes):.2f} m/s2 (Classic limit {args.acceleration:g})")
    check("speeding up respects the Classic acceleration limit",
          0.8 * args.acceleration <= max(slopes) <= 1.1 * args.acceleration)
    check("braking respects it too", -1.1 * args.acceleration <= min(slopes) <= -0.8 * args.acceleration)
    last = odometry[-1].pose.pose
    check("the robot covered ground", last.position.x > 0.5, f"x = {last.position.x:.3f}")
    print(f"ROS_ODOM_X={last.position.x:.4f}")
    print(f"ROS_ODOM_YAW={2 * math.atan2(last.orientation.z, last.orientation.w):.4f}")

pairs = {(t.header.frame_id, t.child_frame_id) for t in transforms}
check("/tf carries odom -> base_footprint", ("odom", "base_footprint") in pairs, str(pairs))
check("joint states arrive", len(joints) > 5, f"{len(joints)} messages")
if len(joints) > 5:
    names = set(joints[-1].name)
    check("joint states name both wheel joints", {"left_wheel_joint", "right_wheel_joint"} <= names, str(names))
    measured = rate(joints)
    print(f"      ROS: joint state rate {measured:.1f} Hz in simulation time (Classic update_rate was {args.joint_rate:g})")
    check("joint state rate matches the Classic update_rate (gz-sim 8.14 or later)",
          abs(measured - args.joint_rate) <= 0.15 * args.joint_rate)
    check("the wheels turned", abs(joints[-1].position[joints[-1].name.index("left_wheel_joint")]) > 1.0)

node.destroy_node()
rclpy.shutdown()
sys.exit(failures)

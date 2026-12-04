"""Measure what a ROS 2 node sees of a test world, the same way in Gazebo Classic and in the new Gazebo.

    python3 measure.py drive straight|turn     # tests/sim/classic_diff_drive.sdf
    python3 measure.py sensors                 # tests/sim/classic_sensors.sdf

Prints one JSON object. Runs unchanged on ROS 2 Humble (Classic) and Jazzy (new Gazebo through
ros_gz_bridge). Times are simulation time, so a simulator that runs slower than real time is measured
over the same simulated interval as one that does not.
"""
import json
import math
import sys
import time
from itertools import pairwise

import rclpy
import rclpy.parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage

world = sys.argv[1]
scenario = sys.argv[2] if len(sys.argv) > 2 else ""
DRIVE_FROM, DRIVE_TO, DURATION = 2.0, 6.5, 11.0 if world == "drive" else 8.0  # seconds of simulation time

rclpy.init()
node = Node("measure", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
got = {k: [] for k in ("odom", "tf", "js", "imu", "scan", "cloud", "image", "info")}


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


if world == "drive":
    node.create_subscription(Odometry, "odom", got["odom"].append, 100)
    node.create_subscription(TFMessage, "/tf", got["tf"].append, 100)
    node.create_subscription(JointState, "joint_states", got["js"].append, 100)
    command = node.create_publisher(Twist, "cmd_vel", 10)
else:
    sensor_qos = qos_profile_sensor_data
    node.create_subscription(Imu, "imu", got["imu"].append, sensor_qos)
    node.create_subscription(LaserScan, "scan", got["scan"].append, sensor_qos)
    node.create_subscription(PointCloud2, "cloud/out", got["cloud"].append, sensor_qos)
    node.create_subscription(Image, "front/image_raw", got["image"].append, sensor_qos)
    node.create_subscription(CameraInfo, "front/camera_info", got["info"].append, sensor_qos)


def sim_now():
    return node.get_clock().now().nanoseconds * 1e-9


give_up = time.time() + 90  # wall clock: a simulator that never publishes /clock must not hang the test
while sim_now() == 0 and time.time() < give_up:
    rclpy.spin_once(node, timeout_sec=0.05)
start = sim_now()
while (t := sim_now() - start) < DURATION and time.time() < give_up:
    rclpy.spin_once(node, timeout_sec=0.01)
    if world == "drive":
        twist = Twist()
        if DRIVE_FROM <= t <= DRIVE_TO:
            if scenario == "straight":
                twist.linear.x = 0.3
            else:
                twist.angular.z = 0.5
        command.publish(twist)

IGNORED = ("parameter", "rosout", "/gazebo", "_action", "describe", "/performance_metrics")
out = {"topics": sorted(f"{name} {','.join(types)}" for name, types in node.get_topic_names_and_types()
                        if not any(part in name for part in IGNORED))}


def rate(messages):
    """Publishing rate from the median gap between timestamps. Counting messages instead would read a
    message dropped by this subscriber (sensor data is best-effort) as a slower publisher."""
    gaps = sorted(b - a for a, b in pairwise(map(stamp, messages)) if b > a)
    return round(1 / gaps[len(gaps) // 2], 2) if gaps else None


def settled(messages, value):
    """Median of a value while the command holds, from 1 s after it starts until it ends."""
    window = [value(m) for m in messages if start + DRIVE_FROM + 1.0 <= stamp(m) <= start + DRIVE_TO]
    return sorted(window)[len(window) // 2] if window else float("nan")


def steps(messages, value):
    """Change per second between consecutive messages."""
    return [(value(b) - value(a)) / (stamp(b) - stamp(a)) for a, b in pairwise(messages) if stamp(b) > stamp(a)]


if world == "drive":
    odom = got["odom"]
    if odom:
        def vx(m):
            return m.twist.twist.linear.x

        def wz(m):
            return m.twist.twist.angular.z

        last = odom[-1].pose.pose
        final_yaw = 2 * math.atan2(last.orientation.z, last.orientation.w)
        vx_integral = sum(vx(a) * (stamp(b) - stamp(a)) for a, b in pairwise(odom))
        wz_integral = sum(wz(a) * (stamp(b) - stamp(a)) for a, b in pairwise(odom))

        def heading(m):
            return 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)

        # Forward speed is in the robot's frame; turned into the odom frame step by step, it must add up to
        # the position (a robot turning on the spot jitters forward and back while its heading changes).
        x0, y0 = odom[0].pose.pose.position.x, odom[0].pose.pose.position.y
        dx = sum(vx(a) * math.cos(heading(a)) * (stamp(b) - stamp(a)) for a, b in pairwise(odom))
        dy = sum(vx(a) * math.sin(heading(a)) * (stamp(b) - stamp(a)) for a, b in pairwise(odom))
        out.update({
            "odom_frames": sorted({(m.header.frame_id, m.child_frame_id) for m in odom}),
            "odom_rate": rate(odom),
            # Settled values, not peaks: how far Classic overshoots for a moment depends on where the command
            # lands in its physics step (0.5001 or 0.5107 rad/s on identical runs), which no migration controls.
            "cruise_vx": round(settled(odom, vx), 4),
            "cruise_wz": round(settled(odom, wz), 4),
            "accel_range": [round(min(steps(odom, vx)), 3), round(max(steps(odom, vx)), 3)],
            # The steepest change of turn rate between two messages: at most the turning limit (written by
            # migrate), about 10 rad/s^2 at 20 Hz without one.
            "steepest_spin_step": round(max(abs(v) for v in steps(odom, wz)), 2),
            # Totals depend on how long this script's command took to reach the simulator (on a busy machine
            # Classic once got the stop command one 20 Hz period late: 15 mm further), so they are reported,
            # not compared. What is compared: the pose agrees with the velocities the same messages report.
            "final_xy": [round(last.position.x, 4), round(last.position.y, 4)],
            "final_yaw": round(final_yaw, 4),
            "vx_integral": round(vx_integral, 4),
            "wz_integral": round(wz_integral, 4),
            "odom_drift": round(math.hypot(last.position.x - x0 - dx, last.position.y - y0 - dy), 4),
            "heading_drift": round(math.atan2(math.sin(final_yaw - wz_integral), math.cos(final_yaw - wz_integral)), 4),
            "pose_covariance_diag": [odom[-1].pose.covariance[i] for i in (0, 7, 35)],
            "twist_covariance_diag": [odom[-1].twist.covariance[i] for i in (0, 7, 35)],
        })
    out["tf_pairs"] = sorted({(t.header.frame_id, t.child_frame_id) for m in got["tf"] for t in m.transforms})
    joints = got["js"]
    if joints:
        out["js_names"] = list(joints[-1].name)
        out["js_rate"] = rate(joints)
        out["js_fields"] = [len(joints[-1].position), len(joints[-1].velocity), len(joints[-1].effort)]
else:
    if got["imu"]:
        m = got["imu"][-1]
        out["imu"] = {"frame": m.header.frame_id, "acc_z": round(m.linear_acceleration.z, 3), "rate": rate(got["imu"]),
                      "q": [round(v, 4) for v in (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)]}
    if got["scan"]:
        m = got["scan"][-1]
        out["scan"] = {"frame": m.header.frame_id, "n": len(m.ranges), "angle_min": round(m.angle_min, 4),
                       "angle_max": round(m.angle_max, 4), "range_min": round(m.range_min, 4),
                       "range_max": round(m.range_max, 4), "r30": round(m.ranges[30], 4),
                       "intensities": len(m.intensities), "rate": rate(got["scan"])}
    if got["cloud"]:
        m = got["cloud"][-1]
        out["cloud"] = {"frame": m.header.frame_id, "width": m.width, "height": m.height, "dense": m.is_dense,
                        "fields": [f.name for f in m.fields], "point_step": m.point_step}
    if got["image"]:
        m = got["image"][-1]
        out["image"] = {"frame": m.header.frame_id, "size": [m.width, m.height], "encoding": m.encoding,
                        "rate": rate(got["image"])}
    if got["info"]:
        m = got["info"][-1]
        out["camera_info"] = {"frame": m.header.frame_id, "k": [round(v, 3) for v in m.k], "d_len": len(m.d),
                              "model": m.distortion_model}
node.destroy_node()
rclpy.shutdown()
print(json.dumps(out))

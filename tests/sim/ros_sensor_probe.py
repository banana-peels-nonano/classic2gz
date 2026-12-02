"""ROS-side check of the migrated sensors in tests/sim/classic_sensors.sdf, through ros_gz_bridge.

Listens for a while and prints PASS/FAIL lines; exit code = number of failed checks. Expected values
are worked out from the test world, not copied from a run:
  - the rig is yawed by 0.5 rad, so a world-referenced IMU orientation has z = sin(0.25) = 0.247;
    an orientation relative to the starting pose would have z = 0;
  - an IMU at rest measures gravity as +9.8 m/s^2 on z (both Gazebo versions subtract gravity);
  - the wall's near face is at x = 2.9 m. Scan sample 30 points 0.5116 rad right of the sensor's
    heading, i.e. 0.0116 rad off the world x axis: range 2.9 / cos(0.0116) = 2.900 m.
Needs a sourced ROS 2 (rclpy). Usage: python3 ros_sensor_probe.py --parts imu,rendered
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2

parser = argparse.ArgumentParser()
parser.add_argument("--parts", default="imu,rendered")
parser.add_argument("--seconds", type=float, default=8.0)
args = parser.parse_args()
parts = set(args.parts.split(","))

rclpy.init()
node = Node("classic2gz_sensor_probe")
got: dict[str, list] = {"imu": [], "scan": [], "cloud": [], "image": [], "info": []}
node.create_subscription(Imu, "imu", got["imu"].append, qos_profile_sensor_data)
node.create_subscription(LaserScan, "scan", got["scan"].append, qos_profile_sensor_data)
node.create_subscription(PointCloud2, "cloud/out", got["cloud"].append, qos_profile_sensor_data)
node.create_subscription(Image, "front/image_raw", got["image"].append, qos_profile_sensor_data)
node.create_subscription(CameraInfo, "front/camera_info", got["info"].append, qos_profile_sensor_data)
start = time.time()
while time.time() - start < args.seconds:
    rclpy.spin_once(node, timeout_sec=0.05)

failures = 0


def check(what: str, passed: bool, detail: str = "") -> None:
    global failures
    failures += not passed
    print(f"{'PASS' if passed else 'FAIL'}  ROS: {what}" + (f"   [{detail}]" if detail and not passed else ""))


def stamp(message) -> float:
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def rate(messages) -> float:
    span = stamp(messages[-1]) - stamp(messages[0]) if len(messages) > 2 else 0.0
    return (len(messages) - 1) / span if span > 0 else 0.0


if "imu" in parts:
    check("IMU data arrives on /imu", len(got["imu"]) > 10, f"{len(got['imu'])} messages")
    if got["imu"]:
        last = got["imu"][-1]
        check("IMU frame is the parent link 'base_link'", last.header.frame_id == "base_link", last.header.frame_id)
        print(f"      ROS: IMU orientation z {last.orientation.z:.4f} (0.2474 = world reference; 0 = relative to start)")
        check("IMU orientation is world-referenced, as in Classic", abs(last.orientation.z - math.sin(0.25)) < 0.01)
        print(f"      ROS: IMU linear acceleration z {last.linear_acceleration.z:.3f} m/s2")
        check("IMU at rest measures +9.8 m/s2 on z", abs(last.linear_acceleration.z - 9.8) < 0.3)
        measured = rate(got["imu"])
        print(f"      ROS: IMU rate {measured:.1f} Hz in simulation time (sensor update_rate 50)")
        check("IMU rate is the sensor's update_rate", abs(measured - 50) < 5)

if "rendered" in parts:
    check("laser scans arrive on /scan", len(got["scan"]) > 2, f"{len(got['scan'])} messages")
    if got["scan"]:
        scan = got["scan"][-1]
        check("scan frame is <frame_name> 'laser'", scan.header.frame_id == "laser", scan.header.frame_id)
        check("scan has the 90 samples the sensor defines", len(scan.ranges) == 90, str(len(scan.ranges)))
        expected = 2.9 / math.cos(abs(-1.57 + 30 * scan.angle_increment + 0.5))
        print(f"      ROS: scan sample 30 reads {scan.ranges[30]:.3f} m (wall by geometry: {expected:.3f} m)")
        check("the scan sees the wall where geometry puts it", abs(scan.ranges[30] - expected) < 0.03)
    check("point clouds arrive on /cloud/out", len(got["cloud"]) > 2, f"{len(got['cloud'])} messages")
    if got["cloud"]:
        cloud = got["cloud"][-1]
        names = [field.name for field in cloud.fields]
        print(f"      ROS: cloud {cloud.width} x {cloud.height}, is_dense {cloud.is_dense}, fields {names}")
        check("cloud frame is the parent link 'base_link'", cloud.header.frame_id == "base_link", cloud.header.frame_id)
        check("cloud keeps every ray (30 x 1), as the review note says", (cloud.width, cloud.height) == (30, 1))
        check("cloud keeps rays that hit nothing (is_dense false), as the review note says", not cloud.is_dense)
        check("cloud has x, y, z, intensity and ring, as the review note says",
              {"x", "y", "z", "intensity", "ring"} <= set(names), str(names))
    check("images arrive on /front/image_raw", len(got["image"]) > 2, f"{len(got['image'])} messages")
    if got["image"]:
        image = got["image"][-1]
        check("image is the 64 x 48 the sensor defines", (image.width, image.height) == (64, 48))
        check("image frame is the parent link 'base_link'", image.header.frame_id == "base_link", image.header.frame_id)
    check("camera info arrives on /front/camera_info", len(got["info"]) > 2, f"{len(got['info'])} messages")
    if got["info"]:
        info = got["info"][-1]
        print(f"      ROS: camera_info principal point ({info.k[2]:g}, {info.k[5]:g}); Classic reported (32.5, 24.5)")
        check("camera_info principal point is (32, 24), as the info note says", (info.k[2], info.k[5]) == (32.0, 24.0))
        focal = 64 / (2 * math.tan(0.5))
        check("camera_info focal length matches the field of view", abs(info.k[0] - focal) < 0.01, str(info.k[0]))

node.destroy_node()
rclpy.shutdown()
sys.exit(failures)

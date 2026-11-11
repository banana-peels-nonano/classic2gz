"""What classic2gz knows about Gazebo Classic and its replacements.

This file is data, kept apart from the scanning logic so that every mapping can
be reviewed, and challenged, in one place. Each entry cites the page it was
taken from. If a claim here is wrong, this is the only file to fix.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from classic2gz.findings import Effort

# Sources -----------------------------------------------------------------
GUIDE = "https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/"
COMPARISON = "https://gazebosim.org/docs/harmonic/comparison/"
PLUGIN_PORTING = "https://gazebosim.org/api/sim/8/migrationplugins.html"
GZ_ROS2_CONTROL = "https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html"
MATERIALS = "https://discourse.openrobotics.org/t/migration-support-for-models-with-material-scripts/48782"
ROS_GZ = "https://github.com/gazebosim/ros_gz"


# Model plugins -----------------------------------------------------------
@dataclass(frozen=True)
class LossyParam:
    """A plugin parameter that cannot be carried over one-to-one."""

    tag: str
    note: str
    only_if: tuple[str, ...] = ()  # report only when the value is one of these
    unless: tuple[str, ...] = ()  # do not report when the value is one of these

    def applies(self, value: str) -> bool:
        value = value.strip().lower()
        if self.only_if and value not in self.only_if:
            return False
        return value not in self.unless


@dataclass(frozen=True)
class PluginRule:
    code: str
    effort: Effort
    action: str
    doc: str
    lossy: tuple[LossyParam, ...] = ()


def plugin_key(filename: str) -> str:
    """'libgazebo_ros_diff_drive.so' and 'gazebo_ros_diff_drive' are the same plugin."""
    name = filename.strip().rsplit("/", 1)[-1]
    return name.removeprefix("lib").removesuffix(".so")


PLUGINS: dict[str, PluginRule] = {
    "gazebo_ros_diff_drive": PluginRule(
        code="plugin.diff_drive",
        effort=Effort.AUTO,
        action="becomes gz-sim-diff-drive-system (gz::sim::systems::DiffDrive); "
        "cmd_vel, odom and tf need ros_gz_bridge entries",
        doc=GUIDE,
        lossy=(
            LossyParam(
                "max_wheel_torque",
                "no plugin parameter in the new Gazebo; set <effort> in each wheel joint's <limit> instead",
            ),
            LossyParam(
                "max_wheel_acceleration",
                "no exact equivalent; <max_linear_acceleration> limits the whole vehicle, not each wheel",
            ),
            LossyParam(
                "publish_odom",
                "cannot be switched off in the plugin; leave the odom topic out of the bridge instead",
                only_if=("false", "0"),
            ),
            LossyParam(
                "publish_odom_tf",
                "cannot be switched off in the plugin; leave the tf topic out of the bridge instead",
                only_if=("false", "0"),
            ),
            LossyParam(
                "publish_wheel_tf",
                "no equivalent found; wheel transforms come from joint states and robot_state_publisher",
                only_if=("true", "1"),
            ),
        ),
    ),
    "gazebo_ros_joint_state_publisher": PluginRule(
        code="plugin.joint_state_publisher",
        effort=Effort.AUTO,
        action="becomes gz-sim-joint-state-publisher-system (gz::sim::systems::JointStatePublisher); "
        "joint_states needs a ros_gz_bridge entry",
        doc=GUIDE,
        lossy=(LossyParam("update_rate", "not supported by the new plugin; it will be dropped"),),
    ),
    "gazebo_ros_imu_sensor": PluginRule(
        code="plugin.imu_sensor",
        effort=Effort.AUTO,
        action="plugin is removed and the sensor gets a <topic>; the world must load gz-sim-imu-system; "
        "the topic needs a ros_gz_bridge entry",
        doc=GUIDE,
    ),
    "gazebo_ros_ray_sensor": PluginRule(
        code="plugin.ray_sensor",
        effort=Effort.AUTO,
        action="plugin is removed; sensor type 'ray' becomes 'gpu_lidar', <ray> becomes <lidar>, "
        "frame_name becomes <gz_frame_id>; the world must load gz-sim-sensors-system",
        doc=GUIDE,
        lossy=(
            LossyParam(
                "output_type",
                "only the sensor_msgs/LaserScan mapping is automated; other output types need a different bridge entry",
                unless=("sensor_msgs/laserscan", "sensor_msgs/msg/laserscan"),
            ),
        ),
    ),
    "gazebo_ros_camera": PluginRule(
        code="plugin.camera",
        effort=Effort.AUTO,
        action="plugin is removed; the sensor gets <topic> and <gz_frame_id>, the camera gets "
        "<camera_info_topic>; images go through ros_gz_image, camera_info through ros_gz_bridge",
        doc=GUIDE,
        lossy=(LossyParam("hack_baseline", "no equivalent found; it will be dropped"),),
    ),
    "gazebo_ros2_control": PluginRule(
        code="plugin.ros2_control",
        effort=Effort.ASSISTED,
        action='replace with filename="gz_ros2_control-system" '
        'name="gz_ros2_control::GazeboSimROS2ControlPlugin"; keep <parameters>',
        doc=GZ_ROS2_CONTROL,
    ),
}

# <ros2_control><hardware><plugin>TEXT</plugin> values (element text, not a filename).
HARDWARE_PLUGINS: dict[str, str] = {
    "gazebo_ros2_control/GazeboSystem": "gz_ros2_control/GazeboSimSystem",
}

# Markers that a <plugin> already targets the new Gazebo (or Ignition) and is not our concern.
_MODERN_FILENAME = re.compile(r"(^|/)(lib)?(gz|ign|ignition)[-_]", re.IGNORECASE)
_MODERN_NAME = re.compile(r"^(gz|ignition)::|^gz_ros2_control::|^ign_ros2_control::")


def is_modern_plugin(filename: str, name: str) -> bool:
    """Heuristic. The new Gazebo requires ``name`` to be the plugin's C++ class
    (``my_pkg::MyPlugin``); Gazebo Classic treats it as a free-form instance label.
    A namespaced name is therefore taken as evidence of an already-ported plugin."""
    name = name.strip()
    return bool(_MODERN_FILENAME.search(filename.strip()) or _MODERN_NAME.search(name) or "::" in name)


# Sensor types ------------------------------------------------------------
# Only 'ray' is listed: it is the one type the official guide states is unsupported.
SENSOR_TYPES: dict[str, tuple[Effort, str, str]] = {
    "ray": (Effort.AUTO, "sensor type 'ray' is not supported; becomes 'gpu_lidar' with <lidar> instead of <ray>", GUIDE),
}


# package.xml dependencies -------------------------------------------------
DEPENDENCIES: dict[str, tuple[Effort, str, str]] = {
    "gazebo_ros_pkgs": (Effort.ASSISTED, "replace with ros_gz_sim, ros_gz_bridge and, for cameras, ros_gz_image", GUIDE),
    "gazebo_ros": (Effort.ASSISTED, "replace with ros_gz_sim", GUIDE),
    "gazebo_plugins": (Effort.ASSISTED, "remove; plugins ship with gz-sim, topics are exposed through ros_gz_bridge", GUIDE),
    "gazebo_ros2_control": (Effort.ASSISTED, "replace with gz_ros2_control", GZ_ROS2_CONTROL),
    "gazebo_msgs": (Effort.MANUAL, "no drop-in replacement; see ros_gz_interfaces, whose messages and services differ", ROS_GZ),
    "gazebo_dev": (Effort.MANUAL, "build dependency on the Gazebo Classic C++ API; the code using it must be ported", PLUGIN_PORTING),
    "gazebo": (Effort.MANUAL, "dependency on Gazebo Classic itself; anything using its API must be ported", PLUGIN_PORTING),
}


# Line-based rules for launch files, CMake and C++ --------------------------
@dataclass(frozen=True)
class TextRule:
    code: str
    pattern: re.Pattern
    effort: Effort
    found: str
    action: str
    doc: str


LAUNCH_RULES: tuple[TextRule, ...] = (
    TextRule(
        "launch.gazebo_ros_package",
        re.compile(r"""['"]gazebo_ros['"]"""),
        Effort.ASSISTED,
        "uses the gazebo_ros package",
        "use ros_gz_sim instead",
        GUIDE,
    ),
    TextRule(
        "launch.classic_launch_file",
        re.compile(r"\b(gzserver|gzclient|gazebo)\.launch\.py\b"),
        Effort.ASSISTED,
        "includes a Gazebo Classic launch file",
        "include ros_gz_sim's gz_sim.launch.py; pass gz_args ('-r -s <world>' for the server, '-g' for the GUI)",
        GUIDE,
    ),
    TextRule(
        "launch.spawn_entity",
        re.compile(r"\bspawn_entity\.py\b"),
        Effort.ASSISTED,
        "spawns with gazebo_ros spawn_entity.py",
        "use package 'ros_gz_sim', executable 'create'",
        GUIDE,
    ),
    TextRule(
        "launch.entity_argument",
        re.compile(r"""['"]-entity['"]"""),
        Effort.ASSISTED,
        "spawner argument -entity",
        "rename to -name",
        GUIDE,
    ),
    TextRule(
        "env.resource_path",
        re.compile(r"\bGAZEBO_(MODEL|RESOURCE)_PATH\b"),
        Effort.ASSISTED,
        "Gazebo Classic resource path variable",
        "use GZ_SIM_RESOURCE_PATH",
        GUIDE,
    ),
    TextRule(
        "env.plugin_path",
        re.compile(r"\bGAZEBO_PLUGIN_PATH\b"),
        Effort.ASSISTED,
        "Gazebo Classic plugin path variable",
        "use GZ_SIM_SYSTEM_PLUGIN_PATH",
        PLUGIN_PORTING,
    ),
    TextRule(
        "launch.gazebo_msgs",
        re.compile(r"\bgazebo_msgs\b"),
        Effort.MANUAL,
        "uses gazebo_msgs",
        "no drop-in replacement; see ros_gz_interfaces, whose messages and services differ",
        ROS_GZ,
    ),
)

CMAKE_RULES: tuple[TextRule, ...] = (
    TextRule(
        "cmake.gazebo_ros",
        re.compile(r"find_package\(\s*gazebo_(ros_pkgs|ros2_control|ros|plugins)\b", re.IGNORECASE),
        Effort.ASSISTED,
        "find_package for a gazebo_ros package",
        "remove it; add find_package for ros_gz or gz_ros2_control packages only if C++ code links against them",
        GUIDE,
    ),
    TextRule(
        "cmake.classic_api",
        re.compile(r"find_package\(\s*(gazebo|gazebo_dev|gazebo_msgs)\b(?!_)", re.IGNORECASE),
        Effort.MANUAL,
        "builds against Gazebo Classic",
        "C++ plugins must be ported to gz-sim systems",
        PLUGIN_PORTING,
    ),
)

CPP_RULES: tuple[TextRule, ...] = (
    TextRule(
        "cpp.classic_api",
        re.compile(r"#\s*include\s*[<\"](gazebo|gazebo_ros)/"),
        Effort.MANUAL,
        "includes Gazebo Classic headers",
        "this code must be ported to the gz-sim system API",
        PLUGIN_PORTING,
    ),
)

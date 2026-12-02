"""What classic2gz knows about Gazebo Classic and its replacements.

This file is data, kept apart from the scanning logic so that every mapping can
be reviewed, and challenged, in one place. Each entry cites the page it was
taken from. If a claim here is wrong, this is the only file to fix.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from classic2gz.findings import Label

# Sources -----------------------------------------------------------------
GUIDE = "https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/"
COMPARISON = "https://gazebosim.org/docs/harmonic/comparison/"
GZ_IMU = "https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/imu/Imu.cc"
PLUGIN_PORTING = "https://gazebosim.org/api/sim/8/migrationplugins.html"
# Plugin sources, read at these commits. They outrank the guide where the two disagree.
CLASSIC_DIFF_DRIVE = "https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_diff_drive.cpp"
CLASSIC_JOINT_STATES = (
    "https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_joint_state_publisher.cpp"
)
GZ_DIFF_DRIVE = "https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/diff_drive/DiffDrive.hh"
GZ_JOINT_STATES = "https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/joint_state_publisher/JointStatePublisher.hh"
ROS_GZ_BRIDGE = "https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md"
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

    @property
    def conditional(self) -> bool:
        return bool(self.only_if or self.unless)

    def applies(self, value: str) -> bool:
        """A value that is a xacro expression cannot be compared, so it always applies."""
        if "${" in value or "$(" in value:
            return True
        value = value.strip().lower()
        if self.only_if and value not in self.only_if:
            return False
        return value not in self.unless


@dataclass(frozen=True)
class PluginRule:
    code: str
    label: Label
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
        label=Label.AUTO,
        action="becomes gz-sim-diff-drive-system (gz::sim::systems::DiffDrive); "
        "cmd_vel, odom and tf need ros_gz_bridge entries",
        doc=GUIDE,
        # Notes below were checked against both plugins' sources; see transforms.py for the references.
        lossy=(
            LossyParam(
                "max_wheel_torque",
                "no plugin parameter in the new Gazebo; set <effort> in each wheel joint's <limit> instead",
            ),
            LossyParam(
                "max_wheel_acceleration",
                "becomes <max_linear_acceleration> and <min_linear_acceleration> with the same value: "
                "equivalent when driving straight, not while turning",
                unless=("0", "0.0"),
            ),
            LossyParam(
                "publish_wheel_tf",
                "no equivalent; wheel transforms come from joint states and robot_state_publisher",
                only_if=("true", "1"),
            ),
            LossyParam(
                "odometry_source",
                "Classic published ground-truth odometry (source 1, also its default); the new plugin "
                "integrates wheel motion, so odometry will drift where it did not before",
                only_if=("1",),
            ),
            LossyParam("covariance_x", "no equivalent; the new plugin publishes no covariance"),
            LossyParam("covariance_y", "no equivalent; the new plugin publishes no covariance"),
            LossyParam("covariance_yaw", "no equivalent; the new plugin publishes no covariance"),
        ),
    ),
    "gazebo_ros_joint_state_publisher": PluginRule(
        code="plugin.joint_state_publisher",
        label=Label.AUTO,
        action="becomes gz-sim-joint-state-publisher-system (gz::sim::systems::JointStatePublisher); "
        "joint_states needs a ros_gz_bridge entry",
        doc=GUIDE,
        lossy=(
            LossyParam(
                "update_rate",
                "kept, but only gz-sim 8.14 and later honour it; earlier versions publish every simulation step",
            ),
        ),
    ),
    "gazebo_ros_imu_sensor": PluginRule(
        code="plugin.imu_sensor",
        label=Label.AUTO,
        action="plugin is removed; the sensor gets <topic>, <gz_frame_id> and a world orientation reference; "
        "the world must load gz-sim-imu-system; the topic needs a ros_gz_bridge entry",
        doc=GUIDE,
    ),
    "gazebo_ros_ray_sensor": PluginRule(
        code="plugin.ray_sensor",
        label=Label.AUTO,
        action="plugin is removed; sensor type 'ray' becomes 'gpu_lidar', <ray> becomes <lidar>, "
        "frame_name becomes <gz_frame_id>; the world must load gz-sim-sensors-system",
        doc=GUIDE,
        lossy=(
            LossyParam("min_intensity", "no equivalent: Classic raised point-cloud intensities below it to it; "
                       "the new sensor reports them unchanged", unless=("0", "0.0")),
        ),
    ),
    "gazebo_ros_camera": PluginRule(
        code="plugin.camera",
        label=Label.AUTO,
        action="plugin is removed; the sensor gets <topic> and <gz_frame_id>, and <camera_info_topic> where "
        "needed; images and camera_info go through ros_gz_bridge",
        doc=GUIDE,
        lossy=(
            *(LossyParam(tag, "a camera_info override; the new camera computes camera_info from the sensor's "
                         "<lens> and <distortion>, so it is dropped")
              for tag in ("cx", "cy", "focal_length", "border_crop", "hack_baseline", "rectification_matrix",
                          "P_fx", "P_cx", "P_fy", "P_cy", "Tx", "Ty")),
            LossyParam("triggered", "triggered capture is not carried over; the new camera captures continuously "
                       "unless the sensor is configured as triggered", only_if=("true", "1")),
        ),
    ),
    "gazebo_ros2_control": PluginRule(
        code="plugin.ros2_control",
        label=Label.ASSISTED,
        action='replace with filename="gz_ros2_control-system" '
        'name="gz_ros2_control::GazeboSimROS2ControlPlugin"; keep <parameters>',
        doc=GZ_ROS2_CONTROL,
    ),
}

# <ros2_control><hardware><plugin>TEXT</plugin> values (element text, not a filename).
HARDWARE_PLUGINS: dict[str, str] = {
    "gazebo_ros2_control/GazeboSystem": "gz_ros2_control/GazeboSimSystem",
}

# Plugins that can only belong to the new Gazebo (or Ignition) ---------------
# These prefixes are the official library and namespace families. Nothing else
# about a plugin's spelling is treated as evidence; see evidence.py.
OFFICIAL_MODERN_LIBRARIES = ("gz-sim-", "ignition-gazebo-", "gz_ros2_control", "ign_ros2_control")
OFFICIAL_MODERN_CLASSES = ("gz::sim::systems::", "ignition::gazebo::systems::", "gz_ros2_control::", "ign_ros2_control::")


def is_official_modern_plugin(filename: str, name: str) -> bool:
    return plugin_key(filename).startswith(OFFICIAL_MODERN_LIBRARIES) or name.strip().startswith(
        OFFICIAL_MODERN_CLASSES
    )


# Plugins that ship inside Gazebo Classic itself ------------------------------
# Library names from gazebo-classic, branch gazebo11, commit b22c6e1, plugins/CMakeLists.txt.
# classic2gz has no mapping for any of them yet.
CLASSIC_SOURCE = "https://github.com/gazebosim/gazebo-classic/blob/gazebo11/plugins/CMakeLists.txt"
CLASSIC_BUILTIN_PLUGINS = frozenset(
    ["ActorPlugin", "ActuatorPlugin", "AmbientOcclusionVisualPlugin", "ArduCopterPlugin", "ArrangePlugin", "AttachLightPlugin", "BlinkVisualPlugin", "BreakableJointPlugin", "BuoyancyPlugin", "CameraPlugin", "CartDemoPlugin", "CessnaPlugin", "ContactPlugin", "ContainPlugin", "DepthCameraPlugin", "DiffDrivePlugin", "FiducialCameraPlugin", "FlashLightPlugin", "FollowerPlugin", "ForceTorquePlugin", "GimbalSmall2dPlugin", "GpuRayPlugin", "HarnessPlugin", "HeightmapLODPlugin", "ImuSensorPlugin", "InitialVelocityPlugin", "JointControlPlugin", "JointTrajectoryPlugin", "KeysToCmdVelPlugin", "KeysToJointsPlugin", "LedPlugin", "LensFlareSensorPlugin", "LiftDragPlugin", "LinearBatteryConsumerPlugin", "LinearBatteryPlugin", "LinkPlot3DPlugin", "MisalignmentPlugin", "ModelPropShop", "MudPlugin", "PlaneDemoPlugin", "PressurePlugin", "RayPlugin", "RaySensorNoisePlugin", "ReflectancePlugin", "RubblePlugin", "ShaderParamVisualPlugin", "SimpleTrackedVehiclePlugin", "SkidSteerDrivePlugin", "SonarPlugin", "SphereAtlasDemoPlugin", "StaticMapPlugin", "StopWorldPlugin", "TouchPlugin", "VariableGearboxPlugin", "VehiclePlugin", "WheelSlipPlugin", "WheelTrackedVehiclePlugin", "WindPlugin", "ElevatorPlugin", "RandomVelocityPlugin", "TransporterPlugin", "HydraPlugin", "HydraDemoPlugin", "JoyPlugin", "CessnaGUIPlugin", "KeyboardGUIPlugin", "LookAtDemoPlugin", "TimerGUIPlugin", "GravityCompensationPlugin", "TrackedVehiclePlugin"]
)


# Sensor types ------------------------------------------------------------
# Only 'ray' is listed: it is the one type the official guide states is unsupported.
SENSOR_TYPES: dict[str, tuple[Label, str, str]] = {
    "ray": (Label.ASSISTED, ("sensor type 'ray' is not supported; it becomes 'gpu_lidar' with <lidar> instead of "
                             "<ray>, which sees visual shapes where Classic's rays hit collision shapes. migrate changes "
                             "it together with a gazebo_ros_ray_sensor plugin; without one, by hand"), GUIDE),
}


# package.xml dependencies -------------------------------------------------
DEPENDENCIES: dict[str, tuple[Label, str, str]] = {
    "gazebo_ros_pkgs": (Label.ASSISTED, "replace with ros_gz_sim, ros_gz_bridge and, for cameras, ros_gz_image", GUIDE),
    "gazebo_ros": (Label.ASSISTED, "replace with ros_gz_sim", GUIDE),
    "gazebo_plugins": (Label.ASSISTED, "remove; plugins ship with gz-sim, topics are exposed through ros_gz_bridge", GUIDE),
    "gazebo_ros2_control": (Label.ASSISTED, "replace with gz_ros2_control", GZ_ROS2_CONTROL),
    "gazebo_msgs": (Label.MANUAL, "no drop-in replacement; see ros_gz_interfaces, whose messages and services differ", ROS_GZ),
    "gazebo_dev": (Label.MANUAL, "build dependency on the Gazebo Classic C++ API; the code using it must be ported", PLUGIN_PORTING),
    "gazebo": (Label.MANUAL, "dependency on Gazebo Classic itself; anything using its API must be ported", PLUGIN_PORTING),
}


# Line-based rules for Python and launch files, CMake and C++ ---------------
@dataclass(frozen=True)
class TextRule:
    code: str
    pattern: re.Pattern
    label: Label
    found: str
    action: str
    doc: str


SCRIPT_RULES: tuple[TextRule, ...] = (
    TextRule(
        "launch.gazebo_ros_package",
        re.compile(r"""['"]gazebo_ros['"]"""),
        Label.ASSISTED,
        "uses the gazebo_ros package",
        "use ros_gz_sim instead",
        GUIDE,
    ),
    TextRule(
        "launch.classic_launch_file",
        re.compile(r"\b(gzserver|gzclient|gazebo)\.launch\.py\b"),
        Label.ASSISTED,
        "includes a Gazebo Classic launch file",
        "include ros_gz_sim's gz_sim.launch.py; pass gz_args ('-r -s <world>' for the server, '-g' for the GUI)",
        GUIDE,
    ),
    TextRule(
        "launch.spawn_entity",
        re.compile(r"\bspawn_entity\.py\b"),
        Label.ASSISTED,
        "spawns with gazebo_ros spawn_entity.py",
        "use package 'ros_gz_sim', executable 'create'",
        GUIDE,
    ),
    TextRule(
        "launch.entity_argument",
        re.compile(r"""['"]-entity['"]"""),
        Label.ASSISTED,
        "spawner argument -entity",
        "rename to -name",
        GUIDE,
    ),
    TextRule(
        "launch.robot_namespace_argument",
        re.compile(r"""['"]-robot_namespace['"]"""),
        Label.ASSISTED,
        "spawner argument -robot_namespace",
        "Classic wrote this namespace into every plugin of the model while spawning it; ros_gz_sim's create does "
        "not. Put it into the plugins' <ros><namespace> before running migrate, or into the migrated topic names "
        "and the bridge file",
        GUIDE,
    ),
    TextRule(
        "env.resource_path",
        re.compile(r"\bGAZEBO_(MODEL|RESOURCE)_PATH\b"),
        Label.ASSISTED,
        "Gazebo Classic resource path variable",
        "use GZ_SIM_RESOURCE_PATH",
        GUIDE,
    ),
    TextRule(
        "env.plugin_path",
        re.compile(r"\bGAZEBO_PLUGIN_PATH\b"),
        Label.ASSISTED,
        "Gazebo Classic plugin path variable",
        "use GZ_SIM_SYSTEM_PLUGIN_PATH",
        PLUGIN_PORTING,
    ),
    TextRule(
        "api.gazebo_msgs",
        re.compile(r"\bgazebo_msgs\b"),
        Label.MANUAL,
        "uses gazebo_msgs",
        "no drop-in replacement; see ros_gz_interfaces, whose messages and services differ",
        ROS_GZ,
    ),
)

CMAKE_RULES: tuple[TextRule, ...] = (
    TextRule(
        "cmake.gazebo_ros",
        re.compile(r"find_package\(\s*gazebo_(ros_pkgs|ros2_control|ros|plugins)\b", re.IGNORECASE),
        Label.ASSISTED,
        "find_package for a gazebo_ros package",
        "remove it; add find_package for ros_gz or gz_ros2_control packages only if C++ code links against them",
        GUIDE,
    ),
    TextRule(
        "cmake.classic_api",
        re.compile(r"find_package\(\s*(gazebo|gazebo_dev|gazebo_msgs)\b(?!_)", re.IGNORECASE),
        Label.MANUAL,
        "builds against Gazebo Classic",
        "C++ plugins must be ported to gz-sim systems",
        PLUGIN_PORTING,
    ),
)

CPP_RULES: tuple[TextRule, ...] = (
    TextRule(
        "cpp.classic_api",
        re.compile(r"#\s*include\s*[<\"](gazebo|gazebo_ros)/"),
        Label.MANUAL,
        "includes Gazebo Classic headers",
        "this code must be ported to the gz-sim system API",
        PLUGIN_PORTING,
    ),
    TextRule(
        "api.gazebo_msgs",
        re.compile(r"#\s*include\s*[<\"]gazebo_msgs/"),
        Label.MANUAL,
        "uses gazebo_msgs",
        "no drop-in replacement; see ros_gz_interfaces, whose messages and services differ",
        ROS_GZ,
    ),
)

# Screening ------------------------------------------------------------------
# Files with no dedicated scanner (shell scripts, Dockerfiles, CI and YAML
# configuration, templates...) are searched for these markers only. A hit is
# reported as unresolved: the file mentions Gazebo Classic, and classic2gz
# cannot say what the mention means.
SCREEN_MARKERS = re.compile(
    r"gazebo[_-]ros|libgazebo_|gazebo_msgs|gazebo_plugins|GAZEBO_(?:MODEL|RESOURCE|PLUGIN)_PATH"
    r"|\bgzserver\b|\bgzclient\b|spawn_entity\.py|\bgazebo11\b|gazebo-classic"
)

# Root elements that identify a .xml file as a robot or world description.
MODEL_ROOTS = frozenset({"robot", "sdf", "world", "model", "gazebo"})

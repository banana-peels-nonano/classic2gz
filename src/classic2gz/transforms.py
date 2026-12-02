"""How each supported Gazebo Classic plugin becomes its new-Gazebo counterpart.

Every rule here was written from the plugins' own sources, not from examples:

  Classic   gazebo_ros_pkgs, branch ros2, commit 5946757
            gazebo_plugins/src/gazebo_ros_diff_drive.cpp
            gazebo_plugins/src/gazebo_ros_joint_state_publisher.cpp
  New       gz-sim, branch gz-sim8 (Harmonic), commit fe05174
            src/systems/diff_drive/DiffDrive.{hh,cc}
            src/systems/joint_state_publisher/JointStatePublisher.{hh,cc}
            src/systems/imu/Imu.cc, src/SdfEntityCreator.cc (sensor types)
            gz-math, branch gz-math7, commit 2392712, src/SpeedLimiter.cc
            gz-sensors, branch gz-sensors8, commit 6d74c1f
            src/Sensor.cc, ImuSensor.cc, GpuLidarSensor.cc, CameraSensor.cc
  Classic sensor plugins, same gazebo_ros_pkgs commit:
            gazebo_plugins/src/gazebo_ros_imu_sensor.cpp, gazebo_ros_ray_sensor.cpp,
            gazebo_ros_camera.cpp, gazebo_ros/src/utils.cpp (SensorFrameID),
            gazebo_ros/include/gazebo_ros/conversions/sensor_msgs.hpp

Two principles:

* Preserve behaviour, not spelling. Where the two plugins have different
  defaults, the Classic default is written out explicitly.
* Say what could not be preserved. Anything approximated or dropped gets a
  ``review`` note; nothing lossy happens silently.

And one rule about ignorance: a plugin that contains something this module
does not understand (xacro elements, entity references, wildcard remappings)
is not rewritten at all. ``blocker`` decides that, for ``scan`` and
``migrate`` alike.
"""

from __future__ import annotations

from dataclasses import dataclass
from decimal import Decimal, InvalidOperation

from lxml import etree

from classic2gz import knowledge as kb
from classic2gz import xmlio
from classic2gz.bridge import GZ_TO_ROS, ROS_TO_GZ, BridgeEntry
from classic2gz.rosnames import NodeNames, wildcard_rule
from classic2gz.source import Edit, SourceMap

CHANGED = "changed"  # rewritten with the same meaning
REVIEW = "review"  # approximated, dropped or uncertain: a human should look
SKIPPED = "skipped"  # recognised but deliberately not rewritten
INFO = "info"  # nothing changed; worth knowing
REQUIRED = "required"  # something another file must provide; migrate does not edit that file


@dataclass(frozen=True)
class Note:
    line: int
    level: str
    code: str
    text: str
    doc: str = ""


class PluginEdit:
    """Collects the edits, notes and bridge entries for one <plugin> element."""

    def __init__(self, plugin, source: SourceMap, code: str):
        self.plugin = plugin
        self.source = source
        self.code = code
        self.line = source.line_of(source.start_tag(plugin).start)
        self.edits: list[Edit] = []
        self.notes: list[Note] = []
        self.bridge: list[BridgeEntry] = []
        self._new_lines: list[tuple[str, str]] = []
        self._attributes: dict[str, str] = {}
        self._handled: set = set()
        self._ros = None
        self._new_reads = NEW_READS.get(kb.plugin_key(plugin.get("filename") or ""), frozenset())

    @property
    def scope(self):
        """The element this edit may change. The engine verifies that nothing outside it did."""
        return self.plugin

    # Reading -----------------------------------------------------------------
    def children(self, tag: str) -> list:
        return [child for child in self.plugin if child.tag == tag]

    def first(self, tag: str):
        found = self.children(tag)
        return found[0] if found else None

    def line_of(self, element) -> int:
        return self.source.line_of(self.source.start_tag(element).start)

    # Recording ---------------------------------------------------------------
    def note(self, element, level: str, what: str, text: str, doc: str = "") -> None:
        line = self.line_of(element) if element is not None else self.line
        self.notes.append(Note(line, level, f"{self.code}.{what}", text, doc))

    def retarget(self, filename: str, name: str) -> None:
        self._attributes = {"filename": filename, "name": name}

    def keep(self, *tags: str) -> None:
        for tag in tags:
            self._handled.update(self.children(tag))

    def rename(self, element, new_tag: str) -> None:
        self._handled.add(element)
        self.edits.extend(self.source.rename(element, new_tag))

    def set_text(self, element, value: str) -> None:
        self.edits.append(self.source.set_text(element, _escape(value)))

    def drop(self, element) -> None:
        self._handled.add(element)
        self.edits.append(self.source.delete(element))

    def replace_ros_block(self, element) -> None:
        """The <ros> block goes away; the new topic lines take its place."""
        self._handled.add(element)
        self._ros = element

    def bridge_topic(self, topic: str, ros_type: str, gz_type: str, direction: str, comment: str,
                     gz_topic: str | None = None) -> None:
        """One bridge entry. The gz topic carries the ROS topic's name unless the sensor dictates another."""
        self.bridge.append(BridgeEntry(topic, gz_topic or topic, ros_type, gz_type, direction, comment))
        if xmlio.has_substitution(topic) and not any(n.code.endswith(".bridge_expression") for n in self.notes):
            self.note(None, REVIEW, "bridge_expression",
                      f"topic '{topic}' contains a xacro expression. xacro evaluates it in the model file, but "
                      "nothing evaluates the bridge file, and the bridge stops at start-up on a name it cannot "
                      "use. Write the evaluated name into the bridge file by hand, without a doubled slash")

    def add(self, tag: str, value: str) -> None:
        """A new parameter, placed where the <ros> block was or else at the end of the plugin."""
        self._new_lines.append((tag, value))

    def add_after(self, element, tag: str, value: str) -> None:
        """A new parameter on its own line directly below an existing one."""
        source = self.source
        span = source.whole_lines(element)
        line = f"{source.indent(element)}<{tag}>{_escape(value)}</{tag}>"
        if span != source.span(element):
            ends_with_newline = source.text[span.start:span.end].endswith("\n")
            self.edits.append(Edit(span.end, span.end, line + source.newline if ends_with_newline
                                   else source.newline + line))
        else:
            self.edits.append(Edit(span.end, span.end, f"<{tag}>{_escape(value)}</{tag}>"))

    def append_inside(self, element, lines: list[tuple[int, str]]) -> None:
        """New lines at the end of ``element``'s body. Each is (extra depth, text)."""
        source = self.source
        indent = source.indent(element)
        first_child = next((c for c in element if isinstance(c.tag, str)), None)
        child_indent = (source.indent(first_child) if first_child is not None else "") or indent + "  "
        unit = child_indent[len(indent):] if child_indent.startswith(indent) and len(child_indent) > len(indent) else "  "
        block = "".join(f"{child_indent}{unit * depth}{text}{source.newline}" for depth, text in lines)
        if source.is_empty_tag(element):
            span = source.start_tag(element)
            opened = source.text[span.start:span.end][:-2].rstrip() + ">"
            name = source.text[span.start + 1:span.end].split()[0].rstrip("/>")
            self.edits.append(Edit(span.start, span.end, f"{opened}{source.newline}{block}{indent}</{name}>"))
            return
        end_tag = source.end_tag(element)
        line_start = source.text.rfind("\n", 0, end_tag.start) + 1
        if source.text[line_start:end_tag.start].strip() == "":
            self.edits.append(Edit(line_start, line_start, block))
        else:
            self.edits.append(Edit(end_tag.start, end_tag.start, f"{source.newline}{block}{indent}"))

    # Finishing ---------------------------------------------------------------
    def finish(self) -> None:
        for child in self.plugin:
            if not isinstance(child.tag, str) or child in self._handled:
                continue
            if child.tag in self._new_reads:
                # Harmless in Classic, which ignored it. Left in place it would now be read, and where the
                # migration adds the same element, the plugin would take whichever comes first in the file.
                self.edits.append(self.source.delete(child))
                self.note(child, REVIEW, "stale_parameter",
                          f"<{child.tag}>{xmlio.text_of(child)}</{child.tag}> removed: the Classic plugin ignored it, "
                          "but the new plugin reads an element of that name and would have used this value")
            else:
                self.note(child, INFO, "unknown_parameter",
                          f"<{child.tag}> left in place: neither the Classic plugin nor its replacement reads it")
        source = self.source
        indent = source.indent(self.plugin)
        first_child = next((c for c in self.plugin if isinstance(c.tag, str)), None)
        child_indent = (source.indent(first_child) if first_child is not None else "") or indent + "  "
        block = "".join(
            f"{child_indent}<{tag}>{_escape(value)}</{tag}>{source.newline}" for tag, value in self._new_lines
        )
        tag_edit = source.set_attributes(self.plugin, self._attributes)

        if source.is_empty_tag(self.plugin):
            # <plugin .../> has to grow a body to hold the new parameters.
            opened = tag_edit.text[:-2].rstrip() + ">"
            self.edits.append(Edit(tag_edit.start, tag_edit.end, f"{opened}{source.newline}{block}{indent}</plugin>"))
            return
        self.edits.append(tag_edit)
        if self._ros is not None:
            span = source.whole_lines(self._ros)
            whole = span != source.span(self._ros)
            self.edits.append(Edit(span.start, span.end, block if whole else block.strip()))
        elif block:
            end_tag = source.end_tag(self.plugin)
            line_start = source.text.rfind("\n", 0, end_tag.start) + 1
            if source.text[line_start:end_tag.start].strip() == "":
                self.edits.append(Edit(line_start, line_start, block))
            else:
                self.edits.append(Edit(end_tag.start, end_tag.start, f"{source.newline}{block}{indent}"))


# ROS names ------------------------------------------------------------------
class RosNames:
    """Topic names as the Classic plugin's ROS node resolved them (see rosnames.py).

    The same string is used for the gz topic and for the ROS topic, so every
    bridge entry is one-to-one.
    """

    def __init__(self, edit: PluginEdit):
        self.edit = edit
        ros = edit.first("ros")
        namespace, arguments, remappings = None, [], []
        if ros is not None:
            edit.replace_ros_block(ros)
            for child in ros:
                if not isinstance(child.tag, str):
                    continue
                if child.tag == "namespace" and namespace is None:
                    namespace = xmlio.text_of(child)
                elif child.tag == "argument":
                    arguments.append(xmlio.text_of(child))
                elif child.tag == "remapping":
                    remappings.append(xmlio.text_of(child))
                else:
                    edit.note(child, REVIEW, "ros_setting",
                              f"<ros><{child.tag}> is not carried over; the new plugin is not a ROS node. "
                              "Quality-of-service settings and parameters belong on the bridge")
        self._ros = ros
        # gazebo_ros names the node after the plugin.
        self.names = NodeNames.build(edit.plugin.get("name", ""), namespace, arguments, remappings)
        for text in self.names.not_understood:
            edit.note(ros, REVIEW, "ros_setting",
                      f"<ros> argument '{text}' is not a remapping rule that ROS accepts; it is not carried over")
        if not self.names.in_root:
            edit.note(ros, CHANGED, "namespace",
                      f"namespace '{self.names.namespace}' is now part of each topic name, "
                      "since the new plugin has no ROS node")

    def resolve(self, name: str) -> str:
        return self.names.resolve(name)

    def same(self, stated: str, actual: str) -> bool:
        """Whether a name as someone wrote it denotes the topic that was actually in use."""
        return self.names.expand(stated) == self.names.expand(actual)

    def report_unused(self) -> None:
        """Remappings that never matched a topic of this plugin: they did nothing in Classic either."""
        for rule in self.names.unused_rules():
            self.edit.note(self._ros, INFO, "remapping_unused",
                           f"remapping '{rule.text}' is dropped: it had no effect in Classic either, because this "
                           f"plugin has no topic that resolves to '{self.names.expand(rule.match)}'")


# Values ---------------------------------------------------------------------
def _escape(value: str) -> str:
    return value.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def _expression(value: str) -> str | None:
    """The inside of a value that is exactly one ${...}; None for anything else."""
    value = value.strip()
    if value.startswith("${") and value.endswith("}") and value.count("${") == 1 and "$(" not in value:
        return value[2:-1].strip()
    return None


def _number(value: str) -> Decimal | None:
    try:
        number = Decimal(value.strip())
    except InvalidOperation:
        return None
    return number if number.is_finite() else None


def _plain(number: Decimal) -> str:
    """Fixed-point text that keeps the precision the author wrote: 1.0 stays 1.0."""
    return format(number if number != 0 else abs(number), "f")


def halve(value: str) -> str | None:
    number = _number(value)
    if number is not None:
        return _plain(number / 2)
    inner = _expression(value)
    return f"${{({inner}) / 2}}" if inner is not None else None


def negate(value: str) -> str | None:
    number = _number(value)
    if number is not None:
        return _plain(-number)
    inner = _expression(value)
    return f"${{-({inner})}}" if inner is not None else None


def _spin_limit(acceleration: str, separation: str) -> str | None:
    """2 x acceleration / separation, as a number or a xacro expression; None when it cannot be written."""
    a, s = _number(acceleration), _number(separation)
    if a is not None and s is not None:
        return _plain(round(2 * a / s, 6)) if a > 0 and s > 0 else None
    a_text = acceleration.strip() if a is not None else _expression(acceleration)
    s_text = separation.strip() if s is not None else _expression(separation)
    if a_text is None or s_text is None:
        return None
    return f"${{2 * ({a_text}) / ({s_text})}}"


def _flag(edit: PluginEdit, tag: str) -> bool | None:
    """An SDF boolean as Classic read it: absent means false. None when it is a xacro expression."""
    element = edit.first(tag)
    if element is None:
        return False
    edit.drop(element)
    value = xmlio.text_of(element)
    if xmlio.has_substitution(value):
        return None
    return value.lower() in ("true", "1")


def _one(edit: PluginEdit, tag: str):
    """The first <tag>; any further ones are removed, because the new plugin reads only one."""
    found = edit.children(tag)
    if not found:
        return None
    for extra in found[1:]:
        edit.drop(extra)
        same = xmlio.text_of(extra) == xmlio.text_of(found[0])
        edit.note(extra, CHANGED if same else REVIEW, tag,
                  f"extra <{tag}> removed: the new plugin uses one value for all wheel pairs"
                  + ("" if same else f"; '{xmlio.text_of(found[0])}' is kept and '{xmlio.text_of(extra)}' is lost"))
    return found[0]


# Diff drive -----------------------------------------------------------------
def diff_drive(edit: PluginEdit) -> None:
    names = RosNames(edit)
    edit.retarget("gz-sim-diff-drive-system", "gz::sim::systems::DiffDrive")
    edit.keep("left_joint", "right_joint")

    for element in edit.children("num_wheel_pairs"):
        edit.drop(element)
        edit.note(element, CHANGED, "num_wheel_pairs", "removed: the new plugin drives every listed joint")

    separation = _one(edit, "wheel_separation")
    if separation is not None:
        edit.keep("wheel_separation")
    else:
        edit.add("wheel_separation", "0.34")
        edit.note(None, CHANGED, "wheel_separation",
                  "Classic's default of 0.34 m written out; the new plugin's default is 1.0 m", kb.CLASSIC_DIFF_DRIVE)

    diameter = _one(edit, "wheel_diameter")
    if diameter is None:
        edit.add("wheel_radius", "0.075")
        edit.note(None, CHANGED, "wheel_radius",
                  "Classic's default diameter of 0.15 m written out as a 0.075 m radius; the new default is 0.2 m",
                  kb.CLASSIC_DIFF_DRIVE)
    else:
        radius = halve(xmlio.text_of(diameter))
        if radius is None:
            edit.keep("wheel_diameter")
            edit.note(diameter, REVIEW, "wheel_radius",
                      f"could not halve '{xmlio.text_of(diameter)}'; replace <wheel_diameter> with <wheel_radius> by hand")
        else:
            edit.rename(diameter, "wheel_radius")
            edit.set_text(diameter, radius)
            edit.note(diameter, CHANGED, "wheel_radius", f"<wheel_diameter> became <wheel_radius>{radius}</wheel_radius>")

    rate = edit.first("update_rate")
    if rate is not None:
        edit.rename(rate, "odom_publish_frequency")
        edit.note(rate, CHANGED, "odom_publish_frequency",
                  "<update_rate> became <odom_publish_frequency>, the name the plugin reads", kb.GZ_DIFF_DRIVE)
    else:
        edit.add("odom_publish_frequency", "100")
        edit.note(None, CHANGED, "odom_publish_frequency",
                  "Classic's default rate of 100 Hz written out; the new plugin's default is 50 Hz", kb.CLASSIC_DIFF_DRIVE)

    torque = edit.children("max_wheel_torque")
    for element in torque:
        edit.drop(element)
    edit.note(torque[0] if torque else None, REVIEW, "max_wheel_torque",
              (f"<max_wheel_torque> removed (was {xmlio.text_of(torque[0])})" if torque
               else "Classic limited each wheel to 5 N·m, its default, although the file does not say so")
              + ". The new plugin has no torque setting and drives the wheels as hard as their joints allow, "
              "so a heavy robot now accelerates harder than it did. To keep a limit, set <limit><effort> on "
              "each wheel joint; the new plugin respects it", kb.CLASSIC_DIFF_DRIVE)

    acceleration = edit.first("max_wheel_acceleration")
    if acceleration is not None:
        value = xmlio.text_of(acceleration)
        number = _number(value)
        if number is not None and number == 0:
            edit.drop(acceleration)
            edit.note(acceleration, CHANGED, "max_wheel_acceleration", "removed: 0 meant no limit in Classic too")
        else:
            # Classic limited each wheel's rim speed. Spinning on the spot at angular acceleration a moves each
            # rim at a * separation / 2, so 2 x limit / separation reproduces Classic exactly there; driving
            # straight it changes nothing. On an arc the two limits add up, so one wheel can reach twice
            # Classic's limit; without an angular limit nothing bounds it at all.
            # Measured on 2 Dec 2026 against Classic 11.10.2: a 0.3 m robot with a 1.0 limit reached
            # 0.333 rad/s one 0.05 s step into a turn, which is 6.67 rad/s^2 = 2 x 1.0 / 0.3.
            edit.rename(acceleration, "max_linear_acceleration")
            lower = negate(value)
            spin = _spin_limit(value, xmlio.text_of(separation) if separation is not None else "0.34")
            spin_lower = negate(spin) if spin is not None else None
            added = [("min_linear_acceleration", lower)] if lower is not None else []
            if spin is not None and spin_lower is not None:
                added += [("max_angular_acceleration", spin), ("min_angular_acceleration", spin_lower)]
            for tag, text in added:  # all go below the renamed line, in this order
                edit.add_after(acceleration, tag, text)
            parts = ["became <max_linear_acceleration> with the same value"]
            parts.append(f" and <min_linear_acceleration>{lower}</min_linear_acceleration>" if lower is not None
                         else "; add <min_linear_acceleration> by hand, since braking is otherwise unlimited")
            if spin is not None and spin_lower is not None:
                parts.append(f". Classic limited each wheel's rim speed, so turning was limited too: "
                             f"<max_angular_acceleration>{spin}</max_angular_acceleration> and its negative were "
                             "written (2 x limit / wheel separation). That matches Classic when driving straight or "
                             "turning on the spot; on an arc one wheel can accelerate up to twice as hard as Classic "
                             "allowed")
            else:
                parts.append(". Classic limited each wheel's rim speed; this limits the vehicle's forward speed, "
                             "which is the same when driving straight. Turning is no longer limited at all: add "
                             "<max_angular_acceleration> and <min_angular_acceleration> if that matters "
                             "(2 x limit / wheel separation matches Classic when turning on the spot)")
            if number is None:
                parts.append(". The value is an expression: if it evaluates to 0, which meant no limit in Classic, "
                             "delete the acceleration lines, because the new plugin treats 0 as a limit and the "
                             "robot will not move")
            edit.note(acceleration, REVIEW, "max_wheel_acceleration", "".join(parts), kb.CLASSIC_DIFF_DRIVE)

    publishes_odom = _flag(edit, "publish_odom")
    publishes_tf = _flag(edit, "publish_odom_tf")
    wheel_tf = edit.first("publish_wheel_tf")
    if _flag(edit, "publish_wheel_tf") is not False:
        edit.note(wheel_tf, REVIEW, "publish_wheel_tf",
                  "removed: the new plugin publishes no wheel transforms. They normally come from "
                  "joint states through robot_state_publisher")

    source = edit.first("odometry_source")
    source_value = xmlio.text_of(source) if source is not None else "1"
    if source is not None:
        edit.drop(source)
    if source_value != "0" and (publishes_odom is not False or publishes_tf is not False):
        edit.note(source, REVIEW, "odometry_source",
                  ("<odometry_source> is a xacro expression. If it evaluates to 0 nothing changes. Otherwise "
                   if xmlio.has_substitution(source_value) else "")
                  + "Classic was publishing ground truth (odometry_source 1, also its default): the model's exact "
                  "pose in the world, starting at the pose it was spawned at. The new plugin integrates wheel "
                  "rotation instead: odometry starts at zero and drifts when wheels slip. "
                  "gz-sim-odometry-publisher-system is the ground-truth alternative", kb.CLASSIC_DIFF_DRIVE)

    covariance = [e for tag in ("covariance_x", "covariance_y", "covariance_yaw") for e in edit.children(tag)]
    for element in covariance:
        edit.drop(element)
    if covariance:
        edit.note(covariance[0], REVIEW, "covariance",
                  "covariance settings removed: the new plugin publishes odometry without covariance, "
                  "and the bridge fills it with zeros")
    elif publishes_odom is not False:
        edit.note(None, INFO, "covariance",
                  "odometry covariance is now all zeros; Classic filled in 0.00001 for x and y and 0.001 for yaw. "
                  "A filter that weighs odometry by its covariance may need those set on its own side")

    cmd_vel = names.resolve("cmd_vel")
    odom = names.resolve("odom")
    tf = names.resolve("/tf")  # tf2 broadcasts on /tf whatever the node's namespace
    for tag, actual in (("command_topic", cmd_vel), ("odometry_topic", odom)):
        for element in edit.children(tag):
            edit.drop(element)
            stated = xmlio.text_of(element)
            same = names.same(stated, actual)
            edit.note(element, INFO if same else REVIEW, tag,
                      f"<{tag}> removed: the ROS 2 Classic plugin never read it. "
                      f"The robot has been using '{actual}', and that is what is kept"
                      + ("" if same else f" (the file said '{stated}')"),
                      kb.CLASSIC_DIFF_DRIVE)

    edit.add("topic", cmd_vel)
    edit.bridge_topic(cmd_vel, "geometry_msgs/msg/Twist", "gz.msgs.Twist", ROS_TO_GZ,
                                   "velocity commands for the diff drive")
    if publishes_odom is not False or publishes_tf is not False:
        for old, new, default in (("odometry_frame", "frame_id", "odom"),
                                  ("robot_base_frame", "child_frame_id", "base_footprint")):
            element = edit.first(old)
            if element is not None:
                edit.rename(element, new)
            else:
                edit.add(new, default)
                edit.note(None, CHANGED, new,
                          f"Classic's default <{old}> '{default}' written out as <{new}>; "
                          "the new plugin would prefix it with the model name", kb.GZ_DIFF_DRIVE)
    else:
        for old in ("odometry_frame", "robot_base_frame"):
            for element in edit.children(old):
                edit.drop(element)
    if publishes_odom is not False:
        edit.add("odom_topic", odom)
        edit.bridge_topic(odom, "nav_msgs/msg/Odometry", "gz.msgs.Odometry", GZ_TO_ROS,
                                       "odometry from the diff drive" + _unsure(publishes_odom, "publish_odom"))
    else:
        edit.note(None, INFO, "publish_odom",
                  "odometry is not bridged, because Classic was not publishing it (publish_odom was false or absent)")
    if publishes_tf is not False:
        edit.add("tf_topic", tf)
        edit.bridge_topic(tf, "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V", GZ_TO_ROS,
                                       "odom -> base transform from the diff drive"
                                       + _unsure(publishes_tf, "publish_odom_tf"))
    for flag, tag in ((publishes_odom, "publish_odom"), (publishes_tf, "publish_odom_tf")):
        if flag is None:
            edit.note(edit.first(tag), REVIEW, tag,
                      f"<{tag}> was a xacro expression; the bridge entry is included. Remove it if the value is false")
    names.report_unused()
    edit.finish()


def _unsure(flag: bool | None, tag: str) -> str:
    return f"; {tag} was a xacro expression, remove this entry if it is false" if flag is None else ""


# Joint state publisher --------------------------------------------------------
def joint_state_publisher(edit: PluginEdit) -> None:
    names = RosNames(edit)
    edit.retarget("gz-sim-joint-state-publisher-system", "gz::sim::systems::JointStatePublisher")
    edit.keep("joint_name")
    if not edit.children("joint_name"):
        edit.note(None, REVIEW, "joint_name",
                  "no <joint_name>: the Classic plugin refused to load without one, the new plugin publishes every joint")

    rate = edit.first("update_rate")
    if rate is not None:
        edit.keep("update_rate")
        edit.note(rate, INFO, "update_rate",
                  "<update_rate> kept. gz-sim 8.14 and later honour it; earlier versions publish every simulation step",
                  kb.GZ_JOINT_STATES)
    else:
        edit.add("update_rate", "100")
        edit.note(None, CHANGED, "update_rate",
                  "Classic's default rate of 100 Hz written out; the new plugin otherwise publishes every "
                  "simulation step (and before gz-sim 8.14 it does so regardless)", kb.GZ_JOINT_STATES)

    topic = names.resolve("joint_states")
    edit.add("topic", topic)
    edit.bridge_topic(topic, "sensor_msgs/msg/JointState", "gz.msgs.Model", GZ_TO_ROS,
                                   "joint states")
    edit.note(None, INFO, "effort",
              "messages now carry effort (the joint force) as well as position and velocity; Classic left "
              "effort empty", kb.GZ_JOINT_STATES)
    names.report_unused()
    edit.finish()


# Sensor plugins --------------------------------------------------------------
# In Classic a sensor published to ROS through a plugin inside <sensor>. In the
# new Gazebo the sensor publishes by itself: the plugin goes away, and the
# sensor gains a <topic> and a <gz_frame_id>. Without <gz_frame_id> the new
# sensor stamps its own name (gz-sensors Sensor.cc), whereas Classic stamped
# <frame_name> or else the parent link (gazebo_ros utils.cpp, SensorFrameID).
WORLD_SYSTEMS = {
    "imu": 'the world must load <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>; '
           "without it the IMU publishes nothing",
    "rendering": 'the world must load <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"> '
                 "with <render_engine>ogre2</render_engine>; lidars and cameras are rendered and publish nothing "
                 "without it",
}
WORLD_SYSTEMS_NOTE = (". A world that lists any system plugin gets only the systems it lists, so it also needs "
                      "the physics, user-commands and scene-broadcaster systems it relied on by default")


class SensorEdit(PluginEdit):
    """Removes a sensor plugin and configures its enclosing <sensor> instead."""

    def __init__(self, plugin, source: SourceMap, code: str):
        super().__init__(plugin, source, code)
        self.sensor = enclosing_sensor(plugin)
        self._lines: list[tuple[int, str]] = []

    @property
    def scope(self):
        return self.sensor

    def put(self, text: str, depth: int = 0) -> None:
        """A line to put in the sensor where the plugin used to be."""
        self._lines.append((depth, text))

    def consume(self, *tags: str) -> None:
        """Mark parameters as dealt with; the plugin is removed whole."""
        for tag in tags:
            self._handled.update(self.children(tag))

    def set_or_add(self, tag: str, value: str) -> None:
        """Set a direct child of the sensor, reusing the element if the file already has one."""
        found = [child for child in self.sensor if child.tag == tag]
        for extra in found[1:]:
            self.edits.append(self.source.delete(extra))
        if found and not self.source.is_empty_tag(found[0]):
            old = xmlio.text_of(found[0])
            self.set_text(found[0], value)
            if old != value:
                self.note(found[0], REVIEW, f"stale_{tag}",
                          f"the sensor already had <{tag}>{old}</{tag}>. Classic did not use it for ROS; it is "
                          f"now '{value}', the name the ROS plugin used")
        else:
            if found:
                self.edits.append(self.source.delete(found[0]))
            self.put(f"<{tag}>{_escape(value)}</{tag}>")

    def frame(self) -> str | None:
        """The frame id Classic stamped: <frame_name>, else the sensor's parent link."""
        explicit = self.first("frame_name")
        if explicit is not None and xmlio.text_of(explicit):
            return xmlio.text_of(explicit)
        if explicit is not None:
            # gazebo_ros SensorFrameID returns <frame_name> whenever the element exists, empty or not.
            self.note(explicit, REVIEW, "frame",
                      "<frame_name> is empty, so Classic stamped an empty frame id. The link the sensor is in is "
                      "written as <gz_frame_id> instead")
        parent = self.sensor.getparent()
        while parent is not None:
            if parent.tag == "link" and parent.get("name"):
                return parent.get("name")  # SDF: the sensor sits in its link
            if parent.tag == "gazebo" and parent.get("reference"):
                return self._urdf_frame(parent.get("reference"))
            parent = parent.getparent()
        self.note(None, REVIEW, "frame", "could not work out which frame Classic stamped; add <gz_frame_id> by hand")
        return None

    def _urdf_frame(self, link: str) -> str:
        """For a URDF sensor: Classic stamped the link the sensor ended up on after fixed-joint lumping."""
        root = self.plugin.getroottree().getroot()
        defined = any(e.get("name") == link for e in root.iter("link"))
        lumped = _lumped_parent(root, link)
        if lumped is not None:
            self.note(None, REVIEW, "frame",
                      f"no <frame_name>. Classic stamped '{lumped}', not '{link}': '{link}' hangs off '{lumped}' "
                      f"by fixed joints, and Gazebo merges such links into their parent. '{link}' is written as "
                      f"<gz_frame_id> because it is where the sensor is; write '{lumped}' instead if something "
                      "relies on the old frame")
        elif not defined:
            self.note(None, REVIEW, "frame",
                      f"no <frame_name>. Classic stamped the link the sensor ended up on: '{link}', unless '{link}' "
                      "is attached by a fixed joint defined in another file, in which case Gazebo merged it into "
                      f"its parent and Classic stamped that. '{link}' is written as <gz_frame_id>")
        return link

    def require(self, system: str) -> None:
        self.note(None, REQUIRED, f"world_{system}", WORLD_SYSTEMS[system] + WORLD_SYSTEMS_NOTE, kb.GUIDE)

    def finish(self) -> None:
        for child in self.plugin:
            if isinstance(child.tag, str) and child not in self._handled:
                self.note(child, INFO, "unknown_parameter",
                          f"<{child.tag}> removed with the plugin: the Classic plugin did not read it")
        source = self.source
        indent = source.indent(self.plugin)
        sensor_indent = source.indent(self.sensor)
        unit = (indent[len(sensor_indent):] if indent.startswith(sensor_indent) and len(indent) > len(sensor_indent)
                else "  ")
        span = source.whole_lines(self.plugin)
        if span != source.span(self.plugin):
            block = "".join(f"{indent}{unit * depth}{text}{source.newline}" for depth, text in self._lines)
        else:
            block = "".join(text for _, text in self._lines)
        self.edits.append(Edit(span.start, span.end, block))


def enclosing_sensor(plugin):
    parent = plugin.getparent()
    while parent is not None and parent.tag != "sensor":
        parent = parent.getparent()
    return parent


def _lumped_parent(root, link: str) -> str | None:
    """The link a URDF link is merged into by fixed-joint lumping, if the joints are in this file."""
    fixed = {}
    preserved = set()
    for gazebo in root.iter("gazebo"):
        for tag in ("preserveFixedJoint", "disableFixedJointLumping"):
            flag = gazebo.find(tag)
            if flag is not None and xmlio.text_of(flag).lower() in ("true", "1") and gazebo.get("reference"):
                preserved.add(gazebo.get("reference"))
    for joint in root.iter("joint"):
        parent, child = joint.find("parent"), joint.find("child")
        if joint.get("type") == "fixed" and parent is not None and child is not None \
                and joint.get("name") not in preserved:
            fixed[child.get("link")] = parent.get("link")
    current, seen = link, set()
    while current in fixed and current not in seen:
        seen.add(current)
        current = fixed[current]
    if current == link or current is None or xmlio.has_substitution(current):
        return None
    return current


def _sensor_names(edit: SensorEdit) -> RosNames:
    names = RosNames(edit)
    edit._ros = None  # the whole plugin is removed; there is no <ros> block to replace
    return names


def imu_sensor(edit: SensorEdit) -> None:
    names = _sensor_names(edit)
    edit.consume("frame_name", "initial_orientation_as_reference")
    topic = names.resolve("~/out")
    edit.set_or_add("topic", topic)
    frame = edit.frame()
    if frame:
        edit.set_or_add("gz_frame_id", frame)
    edit.note(None, CHANGED, "plugin", f"plugin removed; the sensor now publishes on '{topic}', frame '{frame}'")

    as_reference = edit.first("initial_orientation_as_reference")
    value = xmlio.text_of(as_reference) if as_reference is not None else "false"
    relative_to_start = value.lower() in ("true", "1")
    imu = edit.sensor.find("imu")
    if relative_to_start:
        edit.note(as_reference, INFO, "orientation",
                  "orientation stays relative to the starting orientation, which is also the new Gazebo's default")
    elif imu is not None and imu.find("orientation_reference_frame") is not None:
        edit.note(None, REVIEW, "orientation",
                  "the sensor already has <orientation_reference_frame>; it is left as it is. Classic reported "
                  "orientation relative to the world, so check that it says ENU", kb.GZ_IMU)
    else:
        reference = [(0, "<orientation_reference_frame>"), (1, "<localization>ENU</localization>"),
                     (0, "</orientation_reference_frame>")]
        if imu is None:
            edit.put("<imu>")
            for depth, text in reference:
                edit.put(text, depth + 1)
            edit.put("</imu>")
        else:
            edit.append_inside(imu, reference)
        edit.note(None, REVIEW, "orientation",
                  "Classic reported orientation relative to the world (REP 145). The new Gazebo reports it relative "
                  "to the sensor's starting orientation unless told otherwise, so <orientation_reference_frame> "
                  "with ENU localization was added to keep the world reference. If the world sets "
                  "<spherical_coordinates> with a heading, the new Gazebo turns the reference by that heading; "
                  "Classic did not"
                  + (f". <initial_orientation_as_reference> is the expression '{value}': if it evaluates to true, "
                     "delete the added block" if xmlio.has_substitution(value) else ""), kb.GZ_IMU)
    edit.bridge_topic(topic, "sensor_msgs/msg/Imu", "gz.msgs.IMU", GZ_TO_ROS, "IMU data")
    edit.require("imu")
    names.report_unused()
    edit.finish()


# Exactly the strings Classic compared against (gazebo_ros_ray_sensor.cpp, Load). Anything else was
# rejected there and the plugin published nothing.
RAY_OUTPUTS = {"sensor_msgs/LaserScan": "scan", "sensor_msgs/PointCloud2": "cloud"}
RAY_UNSUPPORTED = {"sensor_msgs/PointCloud", "sensor_msgs/Range"}


def ray_sensor(edit: SensorEdit) -> None:
    names = _sensor_names(edit)
    edit.consume("frame_name", "output_type", "radiation_type", "min_intensity")
    output = edit.first("output_type")
    kind = RAY_OUTPUTS[xmlio.text_of(output)] if output is not None else "cloud"
    topic = names.resolve("~/out")

    was = edit.sensor.get("type")
    edit.edits.append(edit.source.set_attributes(edit.sensor, {"type": "gpu_lidar"}))
    for ray in [child for child in edit.sensor if child.tag == "ray"]:
        edit.edits.extend(edit.source.rename(ray, "lidar"))
    edit.note(None, REVIEW if was == "ray" else CHANGED, "gpu_lidar",
              f'sensor type "{was}" became "gpu_lidar" and <ray> became <lidar>'
              + ("; the new Gazebo has no CPU lidar, so the rays are now rendered: Classic's rays hit collision "
                 "shapes, the robot's own included, while gpu_lidar sees visual shapes, so readings change wherever "
                 "the two differ" if was == "ray" else ""),
              kb.GUIDE)
    edit.set_or_add("topic", topic)
    frame = edit.frame()
    if frame:
        edit.set_or_add("gz_frame_id", frame)

    if kind == "scan":
        edit.bridge_topic(topic, "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", GZ_TO_ROS, "laser scan")
    else:
        edit.bridge_topic(topic, "sensor_msgs/msg/PointCloud2", "gz.msgs.PointCloudPacked", GZ_TO_ROS,
                          "point cloud; the sensor publishes it on its topic plus /points", gz_topic=f"{topic}/points")
        edit.note(output, REVIEW, "point_cloud",
                  f"Classic published a PointCloud2 on '{topic}'"
                  + (" (its default when <output_type> is absent)" if output is None else "")
                  + ": one row, only the rays that hit something, fields x, y, z, intensity. The new sensor "
                  f"publishes on '{topic}/points', which the bridge maps back to '{topic}', a cloud with one row per "
                  "vertical sample that keeps rays that hit nothing (is_dense false) and adds a 'ring' field. "
                  "Code that assumes the old layout needs a look")

    intensity = edit.first("min_intensity")
    if intensity is not None:
        number = _number(xmlio.text_of(intensity))
        if kind == "scan":
            edit.note(intensity, INFO, "min_intensity",
                      "<min_intensity> removed: Classic applied it only to point clouds, not to LaserScan")
        elif number is None or number > 0:
            edit.note(intensity, REVIEW, "min_intensity",
                      f"<min_intensity>{xmlio.text_of(intensity)}</min_intensity> removed: Classic raised every "
                      "intensity below it to that value; the new sensor reports intensities unchanged")
    radiation = edit.first("radiation_type")
    if radiation is not None:
        edit.note(radiation, INFO, "radiation_type",
                  "<radiation_type> removed: Classic used it only for Range output")
    edit.require("rendering")
    names.report_unused()
    edit.finish()


# What the ROS 2 Classic camera plugin read to override camera_info (gazebo_ros_camera.cpp, Load).
CAMERA_INFO_OVERRIDES = ("cx", "cy", "focal_length", "border_crop", "hack_baseline", "rectification_matrix",
                         "P_fx", "P_cx", "P_fy", "P_cy", "Tx", "Ty")


def camera(edit: SensorEdit) -> None:
    names = _sensor_names(edit)
    edit.consume("frame_name", "camera_name", "triggered", *CAMERA_INFO_OVERRIDES)
    name_element = edit.first("camera_name")
    camera_name = xmlio.text_of(name_element) if name_element is not None else edit.sensor.get("name", "")
    image = names.resolve(f"{camera_name}/image_raw")
    info = names.resolve(f"{camera_name}/camera_info")
    edit.set_or_add("topic", image)
    frame = edit.frame()
    if frame:
        edit.set_or_add("gz_frame_id", frame)

    # The new camera derives its camera_info topic from the image topic (gz-sensors CameraSensor.cc,
    # AdvertiseInfo). It is written out only when that derivation would give another name.
    derived = "/" + "/".join(part for part in image.split("/")[:-1] if part) + "/camera_info"
    body = edit.sensor.find("camera")
    existing = body.find("camera_info_topic") if body is not None else None
    if existing is not None and not edit.source.is_empty_tag(existing):
        if xmlio.text_of(existing) != info:
            edit.set_text(existing, info)
    elif derived.replace("//", "/") != "/" + info.lstrip("/"):
        line = f"<camera_info_topic>{_escape(info)}</camera_info_topic>"
        if body is not None:
            edit.append_inside(body, [(0, line)])
        else:
            edit.put("<camera>")
            edit.put(line, 1)
            edit.put("</camera>")
    edit.note(None, CHANGED, "plugin",
              f"plugin removed; the sensor now publishes images on '{image}' and camera info on '{info}', "
              f"frame '{frame}'")

    overrides = [element for tag in CAMERA_INFO_OVERRIDES for element in edit.children(tag)]
    if overrides:
        edit.note(overrides[0], REVIEW, "camera_info",
                  "camera_info values given to the plugin ("
                  + ", ".join(sorted({element.tag for element in overrides}))
                  + ") were removed. Classic reported them without changing the rendered image; the new camera "
                  "computes camera_info from the sensor's <lens> and <distortion>")
    else:
        edit.note(None, INFO, "camera_info",
                  "camera_info's principal point moves by half a pixel: Classic reported ((width+1)/2, "
                  "(height+1)/2), the new camera reports (width/2, height/2)")
    triggered = edit.first("triggered")
    if triggered is not None and xmlio.text_of(triggered).lower() not in ("false", "0"):
        edit.note(triggered, REVIEW, "triggered",
                  "<triggered> removed: Classic captured only on request; the new camera captures continuously "
                  "unless the sensor itself is configured as triggered", kb.COMPARISON)
    edit.bridge_topic(image, "sensor_msgs/msg/Image", "gz.msgs.Image", GZ_TO_ROS,
                      "camera images, raw only; Classic also offered image_transport's compressed topics, "
                      "which ros_gz_image's image_bridge provides")
    edit.bridge_topic(info, "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo", GZ_TO_ROS, "camera calibration")
    edit.require("rendering")
    names.report_unused()
    edit.finish()


SENSOR_TYPES = {
    "gazebo_ros_imu_sensor": ("imu",),
    "gazebo_ros_ray_sensor": ("ray", "gpu_ray"),
    "gazebo_ros_camera": ("camera",),
}


# What each plugin reads -------------------------------------------------------
# Elements the new plugin reads (gz-sim, branch gz-sim8, commit fe05174: every Get<>, HasElement and
# FindElement in DiffDrive.cc and JointStatePublisher.cc). One of these left over in a Classic plugin
# would start to mean something after the rewrite; PluginEdit.finish removes any that the rewrite
# did not place or keep itself.
_LIMITS = frozenset(f"{bound}_{kind}{quantity}" for bound in ("min", "max") for kind in ("", "linear_", "angular_")
                    for quantity in ("velocity", "acceleration", "jerk"))
NEW_READS = {
    "gazebo_ros_diff_drive": _LIMITS | {"left_joint", "right_joint", "wheel_separation", "wheel_radius",
                                        "odom_publish_frequency", "topic", "enable_topic", "odom_topic", "tf_topic",
                                        "frame_id", "child_frame_id"},
    "gazebo_ros_joint_state_publisher": frozenset({"joint_name", "topic", "update_rate"}),
}
# Elements whose value the rewrite depends on: what the Classic plugin read, plus the two topic
# elements the ROS 1 plugin read and people still write.
VALUE_TAGS = {
    "gazebo_ros_diff_drive": frozenset({
        "num_wheel_pairs", "left_joint", "right_joint", "wheel_separation", "wheel_diameter", "max_wheel_torque",
        "max_wheel_acceleration", "update_rate", "odometry_frame", "robot_base_frame", "odometry_source",
        "publish_odom", "publish_wheel_tf", "publish_odom_tf", "covariance_x", "covariance_y", "covariance_yaw",
        "command_topic", "odometry_topic"}),
    "gazebo_ros_joint_state_publisher": frozenset({"update_rate", "joint_name"}),
    "gazebo_ros_imu_sensor": frozenset({"frame_name", "initial_orientation_as_reference"}),
    "gazebo_ros_ray_sensor": frozenset({"frame_name", "output_type", "min_intensity", "radiation_type"}),
    "gazebo_ros_camera": frozenset({"frame_name", "camera_name", "triggered", *CAMERA_INFO_OVERRIDES}),
}
# Children of <sensor> that a sensor rewrite reads or sets.
_SENSOR_VALUE_TAGS = frozenset({"topic", "gz_frame_id"})
_ROS_VALUE_TAGS = frozenset({"namespace", "remapping", "argument"})


def blocker(plugin) -> str | None:
    """Why `migrate` will not rewrite this plugin, or None if it will.

    `scan` asks the same question before it calls a plugin ``auto``, so the two
    commands cannot disagree about what is automatic. Everything here can be
    decided from the element alone.
    """
    key = kb.plugin_key(plugin.get("filename") or "")
    if key not in TRANSFORMS:
        return "migrate has no rewrite for this plugin yet"
    if xmlio.in_conditional(plugin):
        return ("it is inside an xacro:if or xacro:unless block and is left untouched, so that a Classic branch "
                "kept on purpose is not destroyed. Migrate it by hand, or remove the condition and run again")
    for node in plugin.iterdescendants():
        if isinstance(node, etree._Entity):
            return (f"it uses the entity reference {node.text}, which classic2gz does not expand; "
                    "its parameters cannot be read reliably")
        if isinstance(node.tag, str) and "xacro" in (etree.QName(node).namespace or ""):
            return (f"it contains <xacro:{xmlio.local_name(node)}>, so its parameters are only known "
                    "once xacro has run; classic2gz reads the file without evaluating it")
    ros = plugin.find("ros")
    values = [child for child in plugin if isinstance(child.tag, str) and child.tag in VALUE_TAGS[key]]
    if ros is not None:
        values += [child for child in ros if isinstance(child.tag, str) and child.tag in _ROS_VALUE_TAGS]
    for element in values:
        if len(element):  # comments, processing instructions or elements inside the value
            return f"the value of <{element.tag}> contains markup (a comment or an element) instead of plain text"
    if ros is not None:
        rule = wildcard_rule([xmlio.text_of(e) for e in ros.findall("argument")],
                             [xmlio.text_of(e) for e in ros.findall("remapping")])
        if rule is not None:
            return f"the remapping rule '{rule}' uses wildcards, which classic2gz does not model"
    if key in SENSOR_TYPES:
        return _sensor_blocker(plugin, key)
    return None


def _sensor_blocker(plugin, key: str) -> str | None:
    sensor = enclosing_sensor(plugin)
    if sensor is None:
        return "it is not inside a <sensor>"
    sensor_type = sensor.get("type", "")
    if xmlio.has_substitution(sensor_type):
        return f'its sensor type "{sensor_type}" is a xacro expression'
    if sensor_type not in SENSOR_TYPES[key]:
        return (f'it is attached to a sensor of type "{sensor_type}"; only '
                + " and ".join(f'"{t}"' for t in SENSOR_TYPES[key]) + " are rewritten")
    others = [p for p in sensor.iter("plugin") if p is not plugin and kb.plugin_key(p.get("filename") or "") in SENSOR_TYPES]
    if others:
        return "its sensor holds another ROS sensor plugin; a sensor with two is left for a person to sort out"
    for node in sensor.iterdescendants():
        if isinstance(node, etree._Entity):
            return f"its sensor uses the entity reference {node.text}, which classic2gz does not expand"
        if isinstance(node.tag, str) and "xacro" in (etree.QName(node).namespace or ""):
            return (f"its sensor contains <xacro:{xmlio.local_name(node)}>, so what the sensor holds is only known "
                    "once xacro has run")
    for element in sensor:
        if isinstance(element.tag, str) and element.tag in _SENSOR_VALUE_TAGS and len(element):
            return f"the sensor's <{element.tag}> contains markup instead of plain text"
    if key == "gazebo_ros_ray_sensor":
        output = plugin.find("output_type")
        if output is not None:
            value = xmlio.text_of(output)
            if xmlio.has_substitution(value):
                return f"its <output_type> '{value}' is a xacro expression"
            if value in RAY_UNSUPPORTED:
                return f"its <output_type> {value} has no counterpart in the new Gazebo's lidar"
            if value not in RAY_OUTPUTS:
                return (f"Classic rejected its <output_type> '{value}' (it accepts sensor_msgs/LaserScan and "
                        "sensor_msgs/PointCloud2, spelled exactly so), so the plugin published nothing")
    if key == "gazebo_ros_camera":
        name = plugin.find("camera_name")
        if name is None and not sensor.get("name"):
            return "neither <camera_name> nor the sensor's name is set, so the Classic topic names are unknown"
    return None


TRANSFORMS = {
    "gazebo_ros_diff_drive": ("plugin.diff_drive", PluginEdit, diff_drive),
    "gazebo_ros_joint_state_publisher": ("plugin.joint_state_publisher", PluginEdit, joint_state_publisher),
    "gazebo_ros_imu_sensor": ("plugin.imu_sensor", SensorEdit, imu_sensor),
    "gazebo_ros_ray_sensor": ("plugin.ray_sensor", SensorEdit, ray_sensor),
    "gazebo_ros_camera": ("plugin.camera", SensorEdit, camera),
}

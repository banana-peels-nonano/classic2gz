"""`classic2gz migrate`: the drive plugins, the engine's guarantees, and the command line. Sensors: test_sensors.py."""

import difflib
import re
import stat
from pathlib import Path

import pytest
from conftest import urdf

import classic2gz.migrate as engine
from classic2gz import xmlio
from classic2gz.bridge import BridgeEntry, render
from classic2gz.cli import default_bridge_path, main
from classic2gz.migrate import MigrationRefused, migrate_file, migrate_text
from classic2gz.report import render_migration
from classic2gz.scan import scan_path
from classic2gz.transforms import halve, negate

TURTLEBOT3 = Path(__file__).parent / "fixtures" / "third_party" / "turtlebot3_waffle_classic.sdf"

MINIMAL = urdf(
    "  <gazebo>\n"
    '    <plugin name="dd" filename="libgazebo_ros_diff_drive.so">\n'
    "      <left_joint>l</left_joint>\n"
    "      <right_joint>r</right_joint>\n"
    "    </plugin>\n"
    '    <plugin name="js" filename="libgazebo_ros_joint_state_publisher.so"/>\n'
    "  </gazebo>"
)

TORQUE = "plugin.diff_drive.max_wheel_torque"  # always present: Classic had a limit even when the file set none


def diff_drive(parameters: str, wrapper: str = "{}") -> str:
    plugin = f'<gazebo><plugin name="dd" filename="libgazebo_ros_diff_drive.so">{parameters}</plugin></gazebo>'
    return urdf(wrapper.format(plugin))


def parameters(text: str, library: str) -> dict:
    """Child tags of the plugin with the given filename, as {tag: [values]}."""
    root = xmlio.parse_text(text)
    plugin = next(p for p in root.iter("plugin") if p.get("filename") == library)
    found: dict[str, list[str]] = {}
    for child in plugin:
        if isinstance(child.tag, str):
            found.setdefault(child.tag, []).append(xmlio.text_of(child))
    return found


def topics(result) -> set:
    return {(e.ros_topic, e.ros_type, e.gz_type, e.direction) for e in result.bridge}


def sensors(text: str) -> dict:
    """{sensor name: (type, topic, gz_frame_id)} for every sensor in the document."""
    root = xmlio.parse_text(text)
    return {
        s.get("name"): (s.get("type"), xmlio.text_of(s.find("topic")) or None, xmlio.text_of(s.find("gz_frame_id")) or None)
        for s in root.iter("sensor")
    }


def codes(result, level=None) -> list:
    return sorted(n.code for n in result.notes if level is None or n.level == level)


# The reference case: a real robot ---------------------------------------------
def test_turtlebot3_waffle_is_migrated_as_the_plugin_sources_require():
    result = migrate_file(TURTLEBOT3)
    assert result.plugins_rewritten == 5

    # Deliberate differences from ROBOTIS's own hand migration (their jazzy branch), each
    # backed by the plugin source: <odom_publish_frequency> is the name gz-sim reads (theirs,
    # <odom_publisher_frequency>, is ignored); braking is limited as Classic limited it;
    # cmd_vel stays a Twist as Classic subscribed to it.
    assert parameters(result.migrated, "gz-sim-diff-drive-system") == {
        "topic": ["cmd_vel"],
        "odom_topic": ["odom"],
        "tf_topic": ["/tf"],
        "odom_publish_frequency": ["30"],
        "left_joint": ["wheel_left_joint"],
        "right_joint": ["wheel_right_joint"],
        "wheel_separation": ["0.287"],
        "wheel_radius": ["0.033"],
        "max_linear_acceleration": ["1.0"],
        "min_linear_acceleration": ["-1.0"],
        "max_angular_acceleration": ["6.968641"],  # 2 x 1.0 / 0.287: Classic's wheel limit while turning
        "min_angular_acceleration": ["-6.968641"],
        "frame_id": ["odom"],
        "child_frame_id": ["base_footprint"],
    }
    assert parameters(result.migrated, "gz-sim-joint-state-publisher-system") == {
        "topic": ["joint_states"],
        "update_rate": ["30"],
        "joint_name": ["wheel_left_joint", "wheel_right_joint"],
    }
    # Sensors: topics as Classic's plugin nodes named them (~/out remapped to imu and scan; the camera's
    # topics under its sensor name), frames from <frame_name> or else the link the sensor is in.
    assert sensors(result.migrated) == {
        "tb3_imu": ("imu", "imu", "imu_link"),
        "hls_lfcd_lds": ("gpu_lidar", "scan", "base_scan"),
        "camera": ("camera", "camera/image_raw", "camera_rgb_frame"),
    }
    root = xmlio.parse_text(result.migrated)
    assert not [p.get("filename") for p in root.iter("plugin") if "gazebo_ros" in p.get("filename", "")]
    assert root.find(".//sensor[@name='hls_lfcd_lds']/lidar") is not None
    assert root.find(".//sensor[@name='hls_lfcd_lds']/ray") is None
    assert xmlio.text_of(root.find(".//sensor[@name='tb3_imu']/imu/orientation_reference_frame/localization")) == "ENU"
    assert root.find(".//sensor[@name='camera']/camera/camera_info_topic") is None  # derived name already right
    assert topics(result) == {
        ("cmd_vel", "geometry_msgs/msg/Twist", "gz.msgs.Twist", "ROS_TO_GZ"),
        ("odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry", "GZ_TO_ROS"),
        ("/tf", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V", "GZ_TO_ROS"),
        ("joint_states", "sensor_msgs/msg/JointState", "gz.msgs.Model", "GZ_TO_ROS"),
        ("imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
        ("scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS"),
        ("camera/image_raw", "sensor_msgs/msg/Image", "gz.msgs.Image", "GZ_TO_ROS"),
        ("camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo", "GZ_TO_ROS"),
    }
    assert codes(result, "review") == [
        "plugin.diff_drive.max_wheel_acceleration",
        "plugin.diff_drive.max_wheel_torque",
        "plugin.diff_drive.odometry_source",
        "plugin.imu_sensor.orientation",
        "plugin.ray_sensor.gpu_lidar",
    ]
    # One requirement per world system, however many sensors need it.
    assert sorted(n.text.split(";")[0] for n in result.notes if n.level == "required") == [
        'the world must load <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        ('the world must load <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"> '
         "with <render_engine>ogre2</render_engine>"),
    ]


def test_only_lines_inside_the_rewritten_elements_change():
    result = migrate_file(TURTLEBOT3)
    before = result.original.splitlines()
    allowed = set()
    pattern = r"<plugin[^>]*libgazebo_ros_(?:diff_drive|joint_state_publisher).*?</plugin>|<sensor.*?</sensor>"
    for match in re.finditer(pattern, result.original, re.DOTALL):
        first = result.original.count("\n", 0, match.start())
        allowed.update(range(first, first + match.group(0).count("\n") + 1))
    matcher = difflib.SequenceMatcher(None, before, result.migrated.splitlines(), autojunk=False)
    touched = {line for tag, i1, i2, _, _ in matcher.get_opcodes() if tag != "equal" for line in range(i1, max(i2, i1 + 1))}
    assert touched and touched <= allowed
    assert len(before) == 536 and len(touched) <= 60  # the other 470-odd lines are byte-identical


def test_migrating_twice_changes_nothing_more():
    once = migrate_file(TURTLEBOT3)
    twice = migrate_text(once.migrated)
    assert not twice.changed and twice.plugins_rewritten == 0 and twice.bridge == []


def test_the_migrated_robot_scans_clean(tmp_path):
    (tmp_path / "model.sdf").write_text(migrate_file(TURTLEBOT3).migrated)
    result = scan_path(tmp_path)
    assert result.items == [] and result.status.value == "clean"


# Behaviour is preserved, not spelling ----------------------------------------------
def test_classic_defaults_are_written_out_because_the_new_defaults_differ():
    result = migrate_text(MINIMAL)
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert drive == {
        "left_joint": ["l"],
        "right_joint": ["r"],
        "wheel_separation": ["0.34"],
        "wheel_radius": ["0.075"],
        "odom_publish_frequency": ["100"],
        "topic": ["cmd_vel"],
    }
    assert parameters(result.migrated, "gz-sim-joint-state-publisher-system") == {
        "update_rate": ["100"],
        "topic": ["joint_states"],
    }


def test_the_report_says_joint_states_now_carry_effort():
    # Measured on 2 Dec 2026: Classic 11.10.2 with gazebo_ros 3.9.0 sent an empty effort array,
    # gz-sim 8 through ros_gz_bridge sent one value per joint.
    result = migrate_text(MINIMAL)
    assert any(code.endswith("joint_state_publisher.effort") for code in codes(result, "info"))


def test_odometry_is_not_bridged_when_classic_was_not_publishing_it():
    result = migrate_text(MINIMAL)  # publish_odom and publish_odom_tf default to false in Classic
    assert {entry.ros_topic for entry in result.bridge} == {"cmd_vel", "joint_states"}
    assert "plugin.diff_drive.publish_odom" in codes(result, "info")
    assert "plugin.diff_drive.odometry_source" not in codes(result)  # nothing published, nothing to warn about


def test_a_self_closing_plugin_grows_a_body_with_matching_indentation():
    migrated = migrate_text(MINIMAL).migrated
    assert (
        '    <plugin name="gz::sim::systems::JointStatePublisher" filename="gz-sim-joint-state-publisher-system">\n'
        "      <update_rate>100</update_rate>\n"
        "      <topic>joint_states</topic>\n"
        "    </plugin>\n"
    ) in migrated


def test_namespace_and_remappings_resolve_as_the_ros_node_would_have():
    result = migrate_text(diff_drive(
        "<ros><namespace>/bot</namespace><remapping>cmd_vel:=cmd_demo</remapping>"
        "<remapping>/tf:=tf</remapping><remapping>odom:=/global_odom</remapping></ros>"
        "<publish_odom>true</publish_odom><publish_odom_tf>1</publish_odom_tf><odometry_source>0</odometry_source>"
    ))
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert (drive["topic"], drive["odom_topic"], drive["tf_topic"]) == (["/bot/cmd_demo"], ["/global_odom"], ["/bot/tf"])
    assert {e.ros_topic for e in result.bridge} == {"/bot/cmd_demo", "/global_odom", "/bot/tf"}
    assert all(e.ros_topic == e.gz_topic for e in result.bridge)
    assert "ros" not in drive
    assert codes(result, "review") == [TORQUE]  # encoder odometry: nothing else is lossy


def test_tf_is_absolute_even_without_a_namespace_as_tf2_publishes_it():
    result = migrate_text(diff_drive("<publish_odom_tf>true</publish_odom_tf>"))
    assert parameters(result.migrated, "gz-sim-diff-drive-system")["tf_topic"] == ["/tf"]


def test_qos_settings_are_reported_not_silently_dropped():
    result = migrate_text(diff_drive("<ros><qos><topic name='odom'/></qos></ros>"))
    assert "plugin.diff_drive.ros_setting" in codes(result, "review")


def test_parameters_the_classic_plugin_never_read_are_called_out():
    result = migrate_text(diff_drive("<command_topic>my_cmd</command_topic><odometry_topic>odom</odometry_topic>"))
    notes = {n.code: n for n in result.notes}
    assert notes["plugin.diff_drive.command_topic"].level == "review"  # the file claimed a topic that was never used
    assert "'cmd_vel'" in notes["plugin.diff_drive.command_topic"].text
    assert notes["plugin.diff_drive.odometry_topic"].level == "info"  # same as the real one
    assert parameters(result.migrated, "gz-sim-diff-drive-system")["topic"] == ["cmd_vel"]


def test_unknown_parameters_are_left_alone_and_mentioned():
    result = migrate_text(diff_drive("<legacy_mode>false</legacy_mode>"))
    assert parameters(result.migrated, "gz-sim-diff-drive-system")["legacy_mode"] == ["false"]
    assert "plugin.diff_drive.unknown_parameter" in codes(result, "info")


def test_several_wheel_pairs_keep_every_joint_and_one_geometry():
    result = migrate_text(diff_drive(
        "<num_wheel_pairs>2</num_wheel_pairs><left_joint>fl</left_joint><left_joint>rl</left_joint>"
        "<right_joint>fr</right_joint><right_joint>rr</right_joint>"
        "<wheel_separation>0.5</wheel_separation><wheel_separation>0.6</wheel_separation>"
        "<wheel_diameter>0.2</wheel_diameter><wheel_diameter>0.2</wheel_diameter>"
    ))
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert drive["left_joint"] == ["fl", "rl"] and drive["right_joint"] == ["fr", "rr"]
    assert drive["wheel_separation"] == ["0.5"] and drive["wheel_radius"] == ["0.1"]
    assert "num_wheel_pairs" not in drive
    levels = {n.code: n.level for n in result.notes}
    assert levels["plugin.diff_drive.wheel_separation"] == "review"  # 0.6 was lost
    assert levels["plugin.diff_drive.wheel_diameter"] == "changed"  # a duplicate of the same value


def test_an_acceleration_limit_of_zero_means_none_in_both():
    result = migrate_text(diff_drive("<max_wheel_acceleration>0.0</max_wheel_acceleration>"))
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert "max_linear_acceleration" not in drive and "min_linear_acceleration" not in drive
    assert codes(result, "review") == [TORQUE]


def test_turning_is_limited_as_classic_limited_each_wheel():
    # Measured on 2 Dec 2026 in Classic 11.10.2: separation 0.3, limit 1.0, a turn command reached
    # 0.333 rad/s after one 0.05 s step: 6.67 rad/s^2, which is 2 x 1.0 / 0.3.
    result = migrate_text(diff_drive("<wheel_separation>0.3</wheel_separation>"
                                     "<max_wheel_acceleration>1.0</max_wheel_acceleration>"))
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert drive["max_angular_acceleration"] == ["6.666667"] and drive["min_angular_acceleration"] == ["-6.666667"]
    assert re.findall(r"<(\w+_acceleration)>", result.migrated) == [
        "max_linear_acceleration", "min_linear_acceleration", "max_angular_acceleration", "min_angular_acceleration"]
    note = next(n for n in result.notes if n.code.endswith("max_wheel_acceleration"))
    assert "6.666667" in note.text and "add <max_angular_acceleration>" not in note.text


def test_a_turning_limit_that_cannot_be_computed_is_left_for_a_human():
    for parameters_ in ("<wheel_separation>$(arg s)</wheel_separation><max_wheel_acceleration>1</max_wheel_acceleration>",
                        "<wheel_separation>0</wheel_separation><max_wheel_acceleration>1</max_wheel_acceleration>"):
        result = migrate_text(diff_drive(parameters_))
        drive = parameters(result.migrated, "gz-sim-diff-drive-system")
        assert "max_angular_acceleration" not in drive and drive["max_linear_acceleration"] == ["1"]
        note = next(n for n in result.notes if n.code.endswith("max_wheel_acceleration"))
        assert "add <max_angular_acceleration>" in note.text


def test_classic_plugins_migrate_cannot_rewrite_are_named_not_passed_over():
    # Seen on linorobot2 and the gazebo_ros2_control demos (Dec 2026): files holding only an unsupported
    # Classic plugin were reported as "NOTHING TO DO", which reads as "this file is done".
    plugins = (
        '<gazebo><plugin name="c" filename="libgazebo_ros2_control.so"/></gazebo>'
        '<gazebo><plugin name="p" filename="libgazebo_ros_planar_move.so"/></gazebo>'
        '<gazebo><plugin name="x" filename="${plugin_lib}"/></gazebo>'
        '<gazebo><plugin name="m" filename="libmy_own_plugin.so"/></gazebo>'
    )
    result = migrate_text(urdf(plugins))
    assert not result.changed
    assert codes(result, "skipped") == ["plugin.dynamic", "plugin.ros2_control", "plugin.unmapped"]  # not the custom one
    report = render_migration(result, written=False, bridge_path="x.bridge.yaml")
    assert "NOTHING REWRITTEN: 3 plugin(s) here need porting by hand" in report and "NOTHING TO DO" not in report


def test_an_unsupported_plugin_is_listed_next_to_rewritten_ones():
    result = migrate_text(diff_drive("", wrapper='{}<gazebo><plugin name="p" filename="libgazebo_ros_p3d.so"/></gazebo>'))
    assert result.plugins_rewritten == 1
    assert "plugin.unmapped" in codes(result, "skipped")


def test_a_file_without_classic_plugins_has_nothing_to_do():
    result = migrate_text(urdf('<gazebo><plugin name="m" filename="libmy_own_plugin.so"/></gazebo>'))
    assert not result.notes
    assert "NOTHING TO DO" in render_migration(result, written=False, bridge_path="x.bridge.yaml")


def test_covariance_and_wheel_tf_are_removed_with_a_review_note():
    result = migrate_text(diff_drive(
        "<publish_odom>true</publish_odom><publish_wheel_tf>true</publish_wheel_tf>"
        "<covariance_x>0.1</covariance_x><covariance_yaw>0.1</covariance_yaw>"
    ))
    assert codes(result, "review") == [
        "plugin.diff_drive.covariance",
        TORQUE,
        "plugin.diff_drive.odometry_source",  # absent means ground truth in Classic
        "plugin.diff_drive.publish_wheel_tf",
    ]
    assert not {"covariance_x", "publish_wheel_tf", "publish_odom"} & set(parameters(result.migrated, "gz-sim-diff-drive-system"))


# xacro ------------------------------------------------------------------------------
def test_xacro_expressions_are_transformed_symbolically():
    result = migrate_text(diff_drive(
        "<wheel_diameter>${wheel_d}</wheel_diameter><max_wheel_acceleration>${accel * 2}</max_wheel_acceleration>"
        "<ros><namespace>${ns}</namespace></ros><publish_odom>${publish}</publish_odom>"
    ))
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert drive["wheel_radius"] == ["${(wheel_d) / 2}"]
    assert drive["max_linear_acceleration"] == ["${accel * 2}"]
    assert drive["min_linear_acceleration"] == ["${-(accel * 2)}"]
    assert drive["max_angular_acceleration"] == ["${2 * (accel * 2) / (0.34)}"]  # Classic's default separation
    assert drive["min_angular_acceleration"] == ["${-(2 * (accel * 2) / (0.34))}"]
    assert drive["topic"] == ["${ns}/cmd_vel"]  # valid whether ns turns out to be "", "tb3" or "/tb3"
    assert "plugin.diff_drive.publish_odom" in codes(result, "review")  # could not be evaluated: bridged, flagged
    assert codes(result, "review").count("plugin.diff_drive.bridge_expression") == 1  # the YAML needs a hand edit
    assert any("remove this entry if it is false" in e.comment for e in result.bridge)


def test_a_value_that_cannot_be_halved_is_left_for_a_human():
    result = migrate_text(diff_drive("<wheel_diameter>$(arg d)</wheel_diameter>"))
    drive = parameters(result.migrated, "gz-sim-diff-drive-system")
    assert drive["wheel_diameter"] == ["$(arg d)"] and "wheel_radius" not in drive
    assert "plugin.diff_drive.wheel_radius" in codes(result, "review")


def test_a_plugin_inside_a_conditional_is_never_rewritten():
    text = diff_drive("<left_joint>l</left_joint>", wrapper='<xacro:if value="${{classic}}">{}</xacro:if>')
    result = migrate_text(text)
    assert not result.changed and result.bridge == []
    assert [(n.level, n.code) for n in result.notes] == [("skipped", "plugin.diff_drive")]


def test_a_plugin_inside_a_macro_is_rewritten():
    text = diff_drive("<left_joint>${side}</left_joint>", wrapper='<xacro:macro name="base" params="side">{}</xacro:macro>')
    assert migrate_text(text).plugins_rewritten == 1


def test_dynamic_and_unsupported_plugins_are_untouched():
    text = urdf(
        '<gazebo><plugin name="a" filename="${lib}"/><plugin name="b" filename="libgazebo_ros_imu_sensor.so"/>'
        '<plugin name="c" filename="libgazebo_ros_planar_move.so"/></gazebo>'
    )
    assert not migrate_text(text).changed


# The text outside what must change -------------------------------------------------------
def test_comments_quotes_attribute_order_and_untouched_parameters_survive():
    text = urdf(
        "  <gazebo>\n"
        "    <!-- drive -->\n"
        "    <plugin filename='libgazebo_ros_diff_drive.so'   name='dd' >\n"
        "      <!-- left then right -->\n"
        "      <left_joint>l</left_joint>   <!-- trailing -->\n"
        "      <right_joint >r</right_joint>\n"
        "      <update_rate>50</update_rate>\n"
        "    </plugin>\n"
        "  </gazebo>"
    )
    migrated = migrate_text(text).migrated
    assert '    <plugin filename="gz-sim-diff-drive-system"   name="gz::sim::systems::DiffDrive" >\n' in migrated
    for kept in ("    <!-- drive -->\n", "      <!-- left then right -->\n",
                 "      <left_joint>l</left_joint>   <!-- trailing -->\n", "      <right_joint >r</right_joint>\n",
                 "      <odom_publish_frequency>50</odom_publish_frequency>\n"):
        assert kept in migrated


def test_windows_line_endings_are_kept():
    result = migrate_text(MINIMAL.replace("\n", "\r\n"))
    assert result.changed and "\n" not in result.migrated.replace("\r\n", "")


def test_special_characters_in_values_stay_escaped():
    result = migrate_text(diff_drive("<ros><namespace>a&amp;b</namespace></ros>"))
    assert "<topic>/a&amp;b/cmd_vel</topic>" in result.migrated
    assert parameters(result.migrated, "gz-sim-diff-drive-system")["topic"] == ["/a&b/cmd_vel"]


# The engine distrusts itself ------------------------------------------------------------------
def test_malformed_and_undecodable_files_are_refused(tmp_path):
    with pytest.raises(MigrationRefused, match="not well-formed"):
        migrate_text("<robot><plugin></robot>")
    (tmp_path / "latin.urdf").write_bytes("<robot><!-- caf\xe9 --></robot>".encode("latin-1"))
    with pytest.raises(MigrationRefused, match="UTF-8"):
        migrate_file(tmp_path / "latin.urdf")


def test_an_edit_outside_the_plugin_is_caught_before_anything_is_returned(monkeypatch):
    code, edit_class, real = engine.TRANSFORMS["gazebo_ros_diff_drive"]

    def sloppy(edit):
        real(edit)
        link = edit.plugin.getroottree().getroot().find("link")
        edit.edits.extend(edit.source.rename(link, "lnk"))  # a bug: touches an element it does not own

    monkeypatch.setitem(engine.TRANSFORMS, "gazebo_ros_diff_drive", (code, edit_class, sloppy))
    with pytest.raises(MigrationRefused, match="outside the rewritten elements"):
        migrate_text(urdf('<link name="base"/>' + diff_drive("")[diff_drive("").index("<gazebo>"):].replace("</robot>", "")))


def test_a_transform_that_breaks_the_xml_is_caught(monkeypatch):
    code, edit_class, real = engine.TRANSFORMS["gazebo_ros_diff_drive"]

    def broken(edit):
        real(edit)
        edit.edits.append(engine.Edit(0, 0, "<oops>"))

    monkeypatch.setitem(engine.TRANSFORMS, "gazebo_ros_diff_drive", (code, edit_class, broken))
    with pytest.raises(MigrationRefused, match="internal consistency check failed"):
        migrate_text(diff_drive(""))


# Small pieces ---------------------------------------------------------------------------------
@pytest.mark.parametrize("value,expected", [
    ("0.066", "0.033"), ("0.15", "0.075"), ("1", "0.5"), (" 0.30 ", "0.15"), ("6.6e-2", "0.033"),
    ("${d}", "${(d) / 2}"), ("${a + b}", "${(a + b) / 2}"),
    ("$(arg d)", None), ("${a}${b}", None), ("big", None), ("nan", None), ("", None),
])
def test_halve(value, expected):
    assert halve(value) == expected


@pytest.mark.parametrize("value,expected", [("1.0", "-1.0"), ("-2", "2"), ("0", "0"), ("${a}", "${-(a)}"), ("x", None)])
def test_negate(value, expected):
    assert negate(value) == expected


def test_bridge_file_has_the_clock_once_and_no_duplicates():
    entry = BridgeEntry('a"b', "t", "pkg/msg/T", "gz.msgs.T", "GZ_TO_ROS", "why")
    text = render([entry, entry], "robot.urdf")
    assert text.count("- ros_topic_name:") == 2 and text.count('"/clock"') == 2
    assert 'ros_topic_name: "a\\"b"' in text and "# why" in text


@pytest.mark.parametrize("name,expected", [
    ("robot.urdf.xacro", "robot.bridge.yaml"), ("model.sdf", "model.bridge.yaml"), ("bot.gazebo.xacro", "bot.bridge.yaml"),
    ("plain", "plain.bridge.yaml"),
])
def test_default_bridge_path(name, expected):
    assert default_bridge_path(Path("/x") / name) == Path("/x") / expected


# Command line -----------------------------------------------------------------------------------
@pytest.fixture
def model(tmp_path):
    path = tmp_path / "robot.urdf.xacro"
    path.write_text(MINIMAL)
    return path


def test_preview_is_the_default_and_writes_nothing(model, capsys):
    assert main(["migrate", str(model)]) == 1
    out = capsys.readouterr().out
    assert model.read_text() == MINIMAL and not (model.parent / "robot.bridge.yaml").exists()
    for expected in ("PREVIEW, nothing was written", "Diff", "+      <topic>cmd_vel</topic>", "Bridge configuration",
                     'ros_topic_name: "joint_states"'):
        assert expected in out


def test_write_rewrites_in_place_keeps_the_mode_and_writes_the_bridge(model, capsys):
    model.chmod(0o640)
    assert main(["migrate", str(model), "--write"]) == 0
    assert "gz-sim-diff-drive-system" in model.read_text()
    assert stat.S_IMODE(model.stat().st_mode) == 0o640
    bridge = model.parent / "robot.bridge.yaml"
    assert bridge.read_text().count("- ros_topic_name:") == 3  # clock, cmd_vel, joint_states
    assert not list(model.parent.glob(".*.tmp"))
    assert "written to" in capsys.readouterr().out
    assert main(["migrate", str(model), "--write"]) == 0  # second run: nothing to do
    assert "NOTHING TO DO" in capsys.readouterr().out


def test_an_existing_different_bridge_file_stops_everything(model, capsys):
    bridge = model.parent / "robot.bridge.yaml"
    bridge.write_text("# mine\n")
    assert main(["migrate", str(model), "--write"]) == 2
    assert model.read_text() == MINIMAL and bridge.read_text() == "# mine\n"
    assert "already exists" in capsys.readouterr().err
    assert main(["migrate", str(model), "--write", "--force"]) == 0
    assert "cmd_vel" in bridge.read_text()


def test_bridge_path_can_be_chosen(model):
    target = model.parent / "config" / "bridge.yaml"
    target.parent.mkdir()
    assert main(["migrate", str(model), "--write", "--bridge", str(target)]) == 0
    assert target.exists() and not (model.parent / "robot.bridge.yaml").exists()


# Several files of one robot ----------------------------------------------------------------------
# Real robots split their description over files (linorobot2: drive, IMU, laser and camera each in their
# own xacro). Migrated one by one, each got its own bridge file with its own clock entry.
JOINTS_ONLY = urdf('<gazebo><plugin name="js" filename="libgazebo_ros_joint_state_publisher.so"/></gazebo>')
DRIVE_ONLY = diff_drive("<left_joint>l</left_joint><right_joint>r</right_joint>")


def robot_files(tmp_path, *texts):
    paths = []
    for i, text in enumerate(texts):
        path = tmp_path / f"part{i}.urdf.xacro"
        path.write_text(text)
        paths.append(path)
    return paths


def test_several_files_share_one_bridge_file(tmp_path, capsys):
    drive, joints = robot_files(tmp_path, DRIVE_ONLY, JOINTS_ONLY)
    bridge = tmp_path / "robot.bridge.yaml"
    assert main(["migrate", str(drive), str(joints), "--bridge", str(bridge), "--write"]) == 0
    assert "gz-sim-diff-drive-system" in drive.read_text() and "gz-sim-joint-state-publisher-system" in joints.read_text()
    text = bridge.read_text()
    assert text.count("- ros_topic_name:") == 3 and text.count('ros_topic_name: "/clock"') == 1
    assert "part0.urdf.xacro, part1.urdf.xacro" in text  # where the entries came from
    assert not list(tmp_path.glob("part*.bridge.yaml"))
    assert "3 entries from 2 changed file(s), written to" in capsys.readouterr().out


def test_several_files_need_an_explicit_bridge_path(tmp_path, capsys):
    drive, joints = robot_files(tmp_path, DRIVE_ONLY, JOINTS_ONLY)
    assert main(["migrate", str(drive), str(joints), "--write"]) == 2
    assert "--bridge" in capsys.readouterr().err
    assert drive.read_text() == DRIVE_ONLY and joints.read_text() == JOINTS_ONLY


def test_one_refused_file_stops_every_file(tmp_path, capsys):
    drive, broken = robot_files(tmp_path, DRIVE_ONLY, "<robot><plugin></robot>")
    bridge = tmp_path / "robot.bridge.yaml"
    assert main(["migrate", str(drive), str(broken), "--bridge", str(bridge), "--write"]) == 3
    assert drive.read_text() == DRIVE_ONLY and not bridge.exists()
    assert "no file was changed" in capsys.readouterr().err


def test_the_same_file_twice_is_a_usage_error(tmp_path):
    (drive,) = robot_files(tmp_path, DRIVE_ONLY)
    assert main(["migrate", str(drive), str(tmp_path / "." / drive.name), "--bridge", str(tmp_path / "b.yaml")]) == 2


def test_the_bridge_file_may_not_be_one_of_the_models(tmp_path):
    drive, joints = robot_files(tmp_path, DRIVE_ONLY, JOINTS_ONLY)
    assert main(["migrate", str(drive), str(joints), "--bridge", str(joints), "--write"]) == 2
    assert joints.read_text() == JOINTS_ONLY


def test_clashing_entries_in_a_shared_bridge_file_are_flagged():
    from classic2gz.report import render_shared_bridge
    entries = [BridgeEntry("odom", "odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry", "GZ_TO_ROS"),
               BridgeEntry("odom", "model/odom", "nav_msgs/msg/Odometry", "gz.msgs.Odometry", "GZ_TO_ROS"),
               BridgeEntry("${t}", "${t}", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
               BridgeEntry("${t}", "${t}", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS")]
    text = render_shared_bridge(entries, written=False, bridge_path="b.yaml", bridge_text="", files=2)
    assert "REVIEW: 2 different entries bridge ROS topic odom" in text
    assert "${t}" not in text.split("Bridge configuration")[0]  # unevaluated names are flagged elsewhere


def test_refusal_and_usage_errors_have_their_own_exit_codes(tmp_path, capsys):
    broken = tmp_path / "broken.urdf"
    broken.write_text("<robot><plugin></robot>")
    assert main(["migrate", str(broken), "--write"]) == 3
    assert broken.read_text() == "<robot><plugin></robot>"
    assert "was not changed" in capsys.readouterr().err
    assert main(["migrate", str(tmp_path / "missing.urdf")]) == 2
    assert main(["migrate", str(tmp_path)]) == 2  # a directory


def test_a_file_with_nothing_to_migrate_exits_zero(tmp_path, capsys):
    path = tmp_path / "robot.urdf"
    path.write_text(urdf('<link name="l"/>'))
    assert main(["migrate", str(path)]) == 0
    assert "NOTHING TO DO" in capsys.readouterr().out

"""`classic2gz migrate` for the three sensor plugins: IMU, ray (lidar) and camera.

Expectations come from the plugin sources named in transforms.py: what the Classic plugin read and
published, and what the new sensor reads. tests/sim/smoke.sh checks the result in a running simulator.
"""

import random
import re

import pytest
from conftest import urdf
from test_migrate import codes, sensors

from classic2gz import xmlio
from classic2gz.migrate import migrate_text
from classic2gz.scan import scan_path


def sdf(sensor: str, link: str = "sensor_link") -> str:
    """An SDF model with one link holding the given sensor."""
    return f'<sdf version="1.6">\n  <model name="m">\n    <link name="{link}">\n{sensor}\n    </link>\n  </model>\n</sdf>\n'


def imu(plugin_body: str = "", sensor_extra: str = "", name: str = "imu_plugin") -> str:
    return sdf(f'      <sensor name="imu" type="imu">\n        <always_on>true</always_on>\n{sensor_extra}'
               f'        <plugin name="{name}" filename="libgazebo_ros_imu_sensor.so">{plugin_body}</plugin>\n'
               "      </sensor>")


def lidar(plugin_body: str = "", sensor_type: str = "ray", sensor_extra: str = "") -> str:
    return sdf(f'      <sensor name="lds" type="{sensor_type}">\n        <ray>\n          <range><min>0.1</min><max>10</max></range>\n'
               f'        </ray>\n{sensor_extra}        <plugin name="scan_plugin" filename="libgazebo_ros_ray_sensor.so">'
               f"{plugin_body}</plugin>\n      </sensor>")


def camera(plugin_body: str = "", sensor_type: str = "camera", name: str = "front") -> str:
    return sdf(f'      <sensor name="{name}" type="{sensor_type}">\n        <camera>\n          <horizontal_fov>1.0</horizontal_fov>\n'
               "        </camera>\n"
               f'        <plugin name="camera_plugin" filename="libgazebo_ros_camera.so">{plugin_body}</plugin>\n'
               "      </sensor>")


def notes(result, code_suffix: str) -> list:
    return [n for n in result.notes if n.code.endswith(code_suffix)]


def bridge(result) -> list:
    return [(e.ros_topic, e.gz_topic, e.ros_type, e.gz_type, e.direction) for e in result.bridge]


def skipped(result) -> list[str]:
    return [n.text for n in result.notes if n.level == "skipped"]


# IMU ----------------------------------------------------------------------------------------------
def test_imu_publishes_where_classic_did_and_keeps_the_world_reference():
    result = migrate_text(imu())
    # ~/out of a node named after the plugin; frame: the parent link (gazebo_ros utils.cpp, SensorFrameID).
    assert sensors(result.migrated) == {"imu": ("imu", "imu_plugin/out", "sensor_link")}
    root = xmlio.parse_text(result.migrated)
    assert root.find(".//plugin") is None
    assert xmlio.text_of(root.find(".//sensor/imu/orientation_reference_frame/localization")) == "ENU"
    assert bridge(result) == [("imu_plugin/out", "imu_plugin/out", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS")]
    assert "plugin.imu_sensor.orientation" in codes(result, "review")
    assert "plugin.imu_sensor.world_imu" in codes(result, "required")


def test_imu_names_follow_rcl_rules():
    remapped = migrate_text(imu("<ros><namespace>tb3</namespace><remapping>~/out:=imu</remapping></ros>"
                                "<frame_name>imu_frame</frame_name>"))
    assert sensors(remapped.migrated)["imu"] == ("imu", "/tb3/imu", "imu_frame")
    # A rule written for another name never matched ~/out in Classic: the default stays, the rule is reported.
    unmatched = migrate_text(imu("<ros><remapping>out:=imu</remapping></ros>"))
    assert sensors(unmatched.migrated)["imu"][1] == "imu_plugin/out"
    assert "plugin.imu_sensor.remapping_unused" in codes(unmatched, "info")
    argued = migrate_text(imu("<ros><argument>~/out:=data</argument></ros>"))
    assert sensors(argued.migrated)["imu"][1] == "data"


def test_imu_with_its_own_imu_block_gets_the_reference_inside_it():
    result = migrate_text(imu(sensor_extra="        <imu>\n          <angular_velocity/>\n        </imu>\n"))
    root = xmlio.parse_text(result.migrated)
    assert len(root.findall(".//sensor/imu")) == 1
    assert root.find(".//sensor/imu/angular_velocity") is not None
    assert root.find(".//sensor/imu/orientation_reference_frame") is not None
    empty = migrate_text(imu(sensor_extra="        <imu/>\n"))
    assert xmlio.parse_text(empty.migrated).find(".//sensor/imu/orientation_reference_frame/localization") is not None


@pytest.mark.parametrize("value", ["true", "1", "True"])
def test_imu_that_used_its_start_as_reference_gets_no_world_reference(value):
    result = migrate_text(imu(f"<initial_orientation_as_reference>{value}</initial_orientation_as_reference>"))
    assert xmlio.parse_text(result.migrated).find(".//orientation_reference_frame") is None
    assert "plugin.imu_sensor.orientation" in codes(result, "info")


def test_an_existing_orientation_reference_is_left_and_flagged():
    extra = "        <imu><orientation_reference_frame><localization>NED</localization></orientation_reference_frame></imu>\n"
    result = migrate_text(imu(sensor_extra=extra))
    root = xmlio.parse_text(result.migrated)
    assert [xmlio.text_of(e) for e in root.iter("localization")] == ["NED"]
    assert "plugin.imu_sensor.orientation" in codes(result, "review")


def test_an_orientation_flag_given_as_expression_is_flagged():
    text = imu("<initial_orientation_as_reference>${start}</initial_orientation_as_reference>")
    note = notes(migrate_text(text), "orientation")[0]
    assert note.level == "review" and "${start}" in note.text and "delete the added block" in note.text


# Lidar --------------------------------------------------------------------------------------------
def test_laser_scan_lidar():
    result = migrate_text(lidar("<ros><remapping>~/out:=scan</remapping></ros>"
                                "<output_type>sensor_msgs/LaserScan</output_type><frame_name>laser</frame_name>"))
    assert sensors(result.migrated) == {"lds": ("gpu_lidar", "scan", "laser")}
    root = xmlio.parse_text(result.migrated)
    assert root.find(".//sensor/lidar/range/max") is not None and root.find(".//sensor/ray") is None
    assert bridge(result) == [("scan", "scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS")]
    assert "plugin.ray_sensor.gpu_lidar" in codes(result, "review")  # CPU rays became rendered rays
    assert "plugin.ray_sensor.world_rendering" in codes(result, "required")


def test_point_cloud_is_classics_default_and_comes_from_the_points_topic():
    result = migrate_text(lidar())
    assert sensors(result.migrated)["lds"][1] == "scan_plugin/out"
    assert bridge(result) == [("scan_plugin/out", "scan_plugin/out/points", "sensor_msgs/msg/PointCloud2",
                               "gz.msgs.PointCloudPacked", "GZ_TO_ROS")]
    layout = notes(result, "point_cloud")[0]
    assert layout.level == "review" and "is_dense false" in layout.text and "ring" in layout.text


def test_gpu_ray_needs_only_a_new_type_name():
    result = migrate_text(lidar(sensor_type="gpu_ray"))
    assert sensors(result.migrated)["lds"][0] == "gpu_lidar"
    assert notes(result, "gpu_lidar")[0].level == "changed"


@pytest.mark.parametrize("output, reason", [
    ("sensor_msgs/PointCloud", "no counterpart"),
    ("sensor_msgs/Range", "no counterpart"),
    ("sensor_msgs/laserscan", "Classic rejected"),  # Classic compared case-sensitively
    ("sensor_msgs/msg/LaserScan", "Classic rejected"),  # and knew only the ROS 1 style names
    ("${output}", "expression"),
])
def test_output_types_classic_did_not_publish_or_we_cannot_map_are_left_alone(output, reason):
    text = lidar(f"<output_type>{output}</output_type>")
    result = migrate_text(text)
    assert not result.changed and result.migrated == text
    assert len(skipped(result)) == 1 and reason in skipped(result)[0]


def test_intensity_and_radiation_settings_are_reported_by_what_they_did():
    cloud = migrate_text(lidar("<min_intensity>100</min_intensity>"))
    assert notes(cloud, "min_intensity")[0].level == "review"
    scan = migrate_text(lidar("<output_type>sensor_msgs/LaserScan</output_type><min_intensity>100</min_intensity>"
                              "<radiation_type>infrared</radiation_type>"))
    assert notes(scan, "min_intensity")[0].level == "info"  # Classic applied it to clouds only
    assert notes(scan, "radiation_type")[0].level == "info"  # and radiation_type to Range only
    zero = migrate_text(lidar("<min_intensity>0</min_intensity>"))
    assert notes(zero, "min_intensity") == []


def test_a_stale_topic_on_the_sensor_is_replaced_and_said_so():
    result = migrate_text(lidar("<output_type>sensor_msgs/LaserScan</output_type>",
                                sensor_extra="        <topic>gazebo/scan</topic>\n"))
    root = xmlio.parse_text(result.migrated)
    assert [xmlio.text_of(t) for t in root.iter("topic")] == ["scan_plugin/out"]
    assert "plugin.ray_sensor.stale_topic" in codes(result, "review")


# Camera -------------------------------------------------------------------------------------------
def test_camera_topics_come_from_the_sensor_name_unless_camera_name_is_set():
    default = migrate_text(camera())
    assert sensors(default.migrated)["front"][1] == "front/image_raw"
    assert [b[0] for b in bridge(default)] == ["front/image_raw", "front/camera_info"]
    named = migrate_text(camera("<ros><namespace>robot</namespace></ros><camera_name>cam</camera_name>"))
    assert sensors(named.migrated)["front"][1] == "/robot/cam/image_raw"
    assert [b[0] for b in bridge(named)] == ["/robot/cam/image_raw", "/robot/cam/camera_info"]


def test_camera_info_topic_is_written_only_when_the_derived_one_would_differ():
    plain = migrate_text(camera())
    assert xmlio.parse_text(plain.migrated).find(".//camera_info_topic") is None
    # The image is remapped but camera_info is not: the derived name would follow the image, so say it.
    remapped = migrate_text(camera("<ros><remapping>front/image_raw:=rgb/image</remapping></ros>"))
    root = xmlio.parse_text(remapped.migrated)
    assert xmlio.text_of(root.find(".//sensor/topic")) == "rgb/image"
    assert xmlio.text_of(root.find(".//sensor/camera/camera_info_topic")) == "front/camera_info"


def test_camera_info_topic_is_written_even_when_the_sensor_has_no_camera_element():
    text = sdf('<sensor name="front" type="camera"><plugin name="c" filename="libgazebo_ros_camera.so">'
               "<ros><remapping>front/image_raw:=img</remapping></ros></plugin></sensor>")
    root = xmlio.parse_text(migrate_text(text).migrated)
    assert xmlio.text_of(root.find(".//sensor/camera/camera_info_topic")) == "front/camera_info"


def test_an_empty_frame_name_is_reported_because_classic_stamped_an_empty_frame():
    result = migrate_text(imu("<frame_name></frame_name>"))
    assert sensors(result.migrated)["imu"][2] == "sensor_link"
    assert "empty frame id" in notes(result, ".frame")[0].text


def test_camera_info_overrides_are_flagged_with_the_tags_classic_actually_read():
    result = migrate_text(camera("<hack_baseline>0.07</hack_baseline><P_fx>500</P_fx><Tx>1</Tx>"))
    note = notes(result, "camera_info")[0]
    assert note.level == "review" and all(tag in note.text for tag in ("hack_baseline", "P_fx", "Tx"))
    # ROS 1 only: the ROS 2 Classic plugin never read these, so they are not reported as overrides.
    ros1 = migrate_text(camera("<distortion_k1>0.1</distortion_k1>"))
    assert notes(ros1, "camera_info")[0].level == "info"
    assert "plugin.camera.unknown_parameter" in codes(ros1, "info")


def test_camera_without_overrides_states_the_half_pixel_shift():
    note = notes(migrate_text(camera()), "camera_info")[0]
    assert note.level == "info" and "(width+1)/2" in note.text and "width/2" in note.text


def test_triggered_camera_is_flagged():
    assert notes(migrate_text(camera("<triggered>true</triggered>")), "triggered")[0].level == "review"
    assert notes(migrate_text(camera("<triggered>false</triggered>")), "triggered") == []


@pytest.mark.parametrize("sensor_type", ["depth", "multicamera", "wideanglecamera"])
def test_cameras_other_than_plain_ones_are_left_alone(sensor_type):
    text = camera(sensor_type=sensor_type)
    result = migrate_text(text)
    assert not result.changed and "only \"camera\" are rewritten" in skipped(result)[0]


# Frames -------------------------------------------------------------------------------------------
def urdf_imu(joints: str, reference: str = "imu_link", extra: str = "") -> str:
    return urdf(f'<link name="base_link"/><link name="mount"/><link name="imu_link"/>{joints}{extra}'
                f'<gazebo reference="{reference}"><sensor name="imu" type="imu">'
                '<plugin name="p" filename="libgazebo_ros_imu_sensor.so"/></sensor></gazebo>')


FIXED = ('<joint name="j1" type="fixed"><parent link="base_link"/><child link="mount"/></joint>'
         '<joint name="j2" type="fixed"><parent link="mount"/><child link="imu_link"/></joint>')


def test_urdf_sensor_on_a_lumped_link_names_the_frame_classic_stamped():
    result = migrate_text(urdf_imu(FIXED))
    assert sensors(result.migrated)["imu"][2] == "imu_link"
    note = notes(result, ".frame")[0]
    assert note.level == "review" and "Classic stamped 'base_link'" in note.text


def test_preserved_fixed_joints_are_not_lumped():
    # With j2 preserved, imu_link stays a link of its own, so Classic stamped imu_link: nothing to say.
    preserved = urdf_imu(FIXED, extra='<gazebo reference="j2"><preserveFixedJoint>true</preserveFixedJoint></gazebo>')
    assert notes(migrate_text(preserved), ".frame") == []
    revolute = urdf_imu('<joint name="j" type="revolute"><parent link="base_link"/><child link="imu_link"/></joint>')
    assert notes(migrate_text(revolute), ".frame") == []  # nothing lumped, nothing to say


def test_urdf_sensor_on_a_link_defined_elsewhere_says_what_it_cannot_know():
    result = migrate_text(urdf_imu("", reference="camera_link"))
    note = notes(result, ".frame")[0]
    assert note.level == "review" and "another file" in note.text
    assert sensors(result.migrated)["imu"][2] == "camera_link"


# What is not rewritten ----------------------------------------------------------------------------
@pytest.mark.parametrize("text, reason", [
    (urdf('<gazebo><plugin name="i" filename="libgazebo_ros_imu_sensor.so"/></gazebo>'), "not inside a <sensor>"),
    (sdf('<sensor name="s" type="${t}"><plugin name="i" filename="libgazebo_ros_imu_sensor.so"/></sensor>'),
     "xacro expression"),
    (sdf('<sensor name="s" type="imu"><plugin name="a" filename="libgazebo_ros_imu_sensor.so"/>'
         '<plugin name="b" filename="libgazebo_ros_camera.so"/></sensor>'), "another ROS sensor plugin"),
    (urdf('<gazebo reference="l"><sensor name="s" type="imu"><xacro:insert_block name="noise"/>'
          '<plugin name="i" filename="libgazebo_ros_imu_sensor.so"/></sensor></gazebo>'), "xacro:insert_block"),
    (sdf('<sensor type="camera"><plugin name="c" filename="libgazebo_ros_camera.so"/></sensor>'), "topic names are unknown"),
    (sdf('<sensor name="s" type="imu"><topic>a<!-- b --></topic>'
         '<plugin name="i" filename="libgazebo_ros_imu_sensor.so"/></sensor>'), "markup"),
])
def test_sensors_classic2gz_cannot_read_are_left_alone(text, reason):
    result = migrate_text(text)
    assert not result.changed and result.migrated == text
    assert len(skipped(result)) >= 1 and reason in skipped(result)[0]


@pytest.mark.parametrize("text", [imu(), lidar(), camera(), camera(sensor_type="depth"),
                                  lidar("<output_type>sensor_msgs/Range</output_type>")],
                         ids=["imu", "lidar", "camera", "depth", "range"])
def test_scan_calls_auto_exactly_what_migrate_rewrites(tree, text):
    root = tree({"model.sdf": text})
    auto = [f for f in scan_path(root).items if f.label.value == "auto"]
    assert len(auto) == migrate_text(text).plugins_rewritten


def test_migrated_sensors_scan_clean_and_migrate_is_idempotent(tree):
    for text in (imu(), lidar(), camera()):
        once = migrate_text(text)
        assert not migrate_text(once.migrated).changed
        root = tree({"model.sdf": once.migrated})
        assert scan_path(root).items == []


def test_a_one_line_sensor_and_a_self_closing_plugin_are_handled():
    text = ('<sdf version="1.6"><model name="m"><link name="l"><sensor name="s" type="imu">'
            '<plugin name="p" filename="libgazebo_ros_imu_sensor.so"/></sensor></link></model></sdf>')
    result = migrate_text(text)
    assert sensors(result.migrated)["s"] == ("imu", "p/out", "l")
    assert result.migrated.count("\n") == text.count("\n")


# Formatting must not matter -----------------------------------------------------------------------
def _sensor_variant(rng, plain: bool):
    kind = rng.choice(["imu", "ray", "camera"])
    body = []
    if rng.random() < 0.5:
        ros = [rng.choice(["<namespace>tb3</namespace>", "<namespace></namespace>", "<remapping>~/out:=data</remapping>",
                           "<argument>~/out:=data2</argument>", "<remapping>front/image_raw:=img</remapping>"])]
        body.append("<ros>" + "".join(ros) + "</ros>")
    extra = {"imu": ["<frame_name>f</frame_name>", "<initial_orientation_as_reference>false</initial_orientation_as_reference>"],
             "ray": ["<frame_name>f</frame_name>", "<output_type>sensor_msgs/LaserScan</output_type>", "<min_intensity>5</min_intensity>"],
             "camera": ["<camera_name>cam</camera_name>", "<frame_name>f</frame_name>", "<hack_baseline>0.1</hack_baseline>"]}[kind]
    body += [e for e in extra if rng.random() < 0.5]
    if not plain:
        rng.shuffle(body)
        for _ in range(rng.randrange(2)):
            body.insert(rng.randrange(len(body) + 1), "<!-- a comment -->")
    newline = "\n" if plain or rng.random() < 0.7 else "\r\n"
    ind = "  " if plain else rng.choice(["  ", "    ", "\t"])
    sensor_type = {"imu": "imu", "ray": "ray", "camera": "camera"}[kind]
    library = {"imu": "libgazebo_ros_imu_sensor.so", "ray": "libgazebo_ros_ray_sensor.so", "camera": "libgazebo_ros_camera.so"}[kind]
    inner = {"imu": "", "ray": f"{ind*4}<ray><range><min>0.1</min><max>5</max></range></ray>{newline}",
             "camera": f"{ind*4}<camera><horizontal_fov>1</horizontal_fov></camera>{newline}"}[kind]
    one_line = not plain and rng.random() < 0.2
    if one_line:
        plugin = f'<plugin name="p" filename="{library}">' + "".join(body) + "</plugin>"
    else:
        plugin = (f'<plugin name="p" filename="{library}">{newline}' + "".join(f"{ind*5}{b}{newline}" for b in body)
                  + f"{ind*4}</plugin>")
    before = f"<?xml version='1.0'?>{newline}<sdf version='1.6'>{newline}{ind}<model name='m'>{newline}{ind*2}<link name='l'>{newline}"
    sensor = f'{ind*3}<sensor name="s" type="{sensor_type}">{newline}{inner}{ind*4}{plugin}{newline}{ind*3}</sensor>'
    after = f"{newline}{ind*2}</link>{newline}{ind}</model>{newline}</sdf>{newline}"
    return before, sensor, after


def _meaning(text):
    sensor = xmlio.parse_text(text).find(".//sensor")
    def walk(element):
        return (element.tag, sorted(element.attrib.items()), xmlio.text_of(element) if not len(element) else "",
                sorted(walk(c) for c in element if isinstance(c.tag, str)))
    return walk(sensor)


def test_the_same_sensor_formatted_differently_migrates_to_the_same_meaning():
    rng = random.Random(20261202)
    for _ in range(600):
        state = rng.getstate()
        expected = migrate_text("".join(_sensor_variant(rng, plain=True)))
        rng.setstate(state)
        before, sensor, after = _sensor_variant(rng, plain=False)
        text = before + sensor + after
        result = migrate_text(text)
        assert result.migrated.startswith(before) and result.migrated.endswith(after), text
        assert _meaning(result.migrated) == _meaning(expected.migrated), text
        assert sorted((n.level, n.code) for n in result.notes) == sorted((n.level, n.code) for n in expected.notes), text
        assert [e.key for e in result.bridge] == [e.key for e in expected.bridge], text
        if "\r\n" in text:
            assert len(re.findall(r"(?<!\r)\n", result.migrated)) == 0, text
        assert not migrate_text(result.migrated).changed, text

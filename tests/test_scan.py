"""What `classic2gz scan` reports for the two hand-written fixture packages."""

import json
from pathlib import Path

import pytest

from classic2gz.cli import main
from classic2gz.findings import Label, Status
from classic2gz.knowledge import CLASSIC_BUILTIN_PLUGINS, PLUGINS, plugin_key
from classic2gz.scan import scan_path

FIXTURES = Path(__file__).parent / "fixtures"
CLASSIC = FIXTURES / "classic_pkg"
MODERN = FIXTURES / "modern_pkg"

# The complete expected output for the classic fixture: (file, code, label).
# Exact comparison, so a new false positive and a lost detection both fail.
EXPECTED_CLASSIC = {
    ("CMakeLists.txt", "cmake.gazebo_ros", "assisted"),
    ("CMakeLists.txt", "cmake.classic_api", "manual"),
    ("launch/sim.launch.py", "launch.gazebo_ros_package", "assisted"),
    ("launch/sim.launch.py", "launch.classic_launch_file", "assisted"),
    ("launch/sim.launch.py", "launch.spawn_entity", "assisted"),
    ("launch/sim.launch.py", "launch.entity_argument", "assisted"),
    ("launch/sim.launch.py", "env.resource_path", "assisted"),
    ("package.xml", "package.dependency", "assisted"),
    ("package.xml", "package.dependency", "manual"),
    ("package.xml", "package.export", "assisted"),
    ("src/plugin.cpp", "cpp.classic_api", "manual"),
    ("urdf/robot.urdf.xacro", "material.script", "assisted"),
    ("urdf/robot.urdf.xacro", "plugin.diff_drive", "auto"),
    ("urdf/robot.urdf.xacro", "plugin.diff_drive.namespace", "assisted"),
    ("urdf/robot.urdf.xacro", "plugin.diff_drive.max_wheel_torque", "assisted"),
    ("urdf/robot.urdf.xacro", "plugin.diff_drive.publish_wheel_tf", "assisted"),
    ("urdf/robot.urdf.xacro", "plugin.joint_state_publisher", "auto"),
    ("urdf/robot.urdf.xacro", "plugin.unmapped", "manual"),  # planar_move, and p3d inside xacro:if
    ("urdf/robot.urdf.xacro", "plugin.custom", "manual"),  # Classic by source evidence
    ("urdf/robot.urdf.xacro", "plugin.classic_builtin", "manual"),  # libMudPlugin.so
    ("urdf/robot.urdf.xacro", "plugin.unverified", "unresolved"),  # no source: not guessed
    ("urdf/robot.urdf.xacro", "plugin.dynamic", "unresolved"),  # filename is a xacro expression
    ("urdf/robot.urdf.xacro", "plugin.ros2_control", "assisted"),
    ("urdf/robot.urdf.xacro", "ros2_control.hardware", "assisted"),
    ("urdf/robot.urdf.xacro", "plugin.ray_sensor", "auto"),  # LaserScan and PointCloud2 are both rewritten
    ("urdf/robot.urdf.xacro", "sensor.ray", "assisted"),  # the lidar without a ROS plugin: migrate leaves it
    ("urdf/robot.urdf.xacro", "plugin.camera", "auto"),  # type="camera"
    ("urdf/robot.urdf.xacro", "plugin.camera", "assisted"),  # type="depth": not rewritten
    ("urdf/wheel.xacro", "plugin.unmapped", "manual"),  # inside a macro body
    ("urdf/wheel.xacro", "xacro.unevaluated", "unresolved"),  # sensor type="${sensor_type}"
}


def triples(result):
    return {(f.path, f.code, f.label.value) for f in result.items}


def test_classic_package_reports_exactly_the_expected_items():
    result = scan_path(CLASSIC)
    assert triples(result) == EXPECTED_CLASSIC
    assert result.status is Status.FINDINGS
    assert not result.complete  # three items could not be decided
    assert result.counts() == {"auto": 5, "assisted": 18, "manual": 8, "unresolved": 3, "ignored": 0}


def test_counts_of_repeated_findings():
    by_code = {}
    for f in scan_path(CLASSIC).items:
        by_code[f.code] = by_code.get(f.code, 0) + 1
    assert by_code["launch.gazebo_ros_package"] == 2  # share directory + spawner node
    assert by_code["package.dependency"] == 3
    assert by_code["plugin.ray_sensor"] == 2
    assert by_code["sensor.ray"] == 1  # only the sensor without a ray plugin
    assert "plugin.ray_sensor.output_type" not in by_code  # both output types are rewritten now
    assert by_code["cpp.classic_api"] == 1  # reported once per file
    assert by_code["cmake.gazebo_ros"] == 1  # the commented-out line is ignored
    assert by_code["plugin.unmapped"] == 3


def test_line_numbers_point_at_the_element():
    finding = next(f for f in scan_path(CLASSIC).items if f.code == "plugin.diff_drive")
    lines = (CLASSIC / "urdf/robot.urdf.xacro").read_text().splitlines()
    assert "libgazebo_ros_diff_drive.so" in lines[finding.line - 1]


def test_modern_package_is_clean_and_complete():
    result = scan_path(MODERN)
    assert result.items == []
    assert result.status is Status.CLEAN
    assert result.complete
    assert result.scope.files_analysed == 5
    # The ported custom plugin was accepted on evidence, and the report says which.
    (accepted,) = result.scope.modern_plugins
    assert accepted["plugin"] == "libmy_ported.so"
    assert accepted["basis"].startswith("src/my_ported.cc:")


def test_single_file_can_be_scanned():
    result = scan_path(CLASSIC / "package.xml")
    assert {f.path for f in result.items} == {"package.xml"}


def test_external_entities_are_not_expanded(tmp_path):
    secret = tmp_path / "secret.txt"
    secret.write_text("libgazebo_ros_diff_drive.so")
    (tmp_path / "evil.urdf").write_text(
        f'<?xml version="1.0"?>\n<!DOCTYPE robot [<!ENTITY x SYSTEM "file://{secret}">]>\n'
        '<robot name="r"><gazebo><plugin name="p" filename="&x;"/></gazebo></robot>'
    )
    result = scan_path(tmp_path / "evil.urdf")
    assert "plugin.diff_drive" not in {f.code for f in result.items}


def test_missing_path_raises():
    with pytest.raises(FileNotFoundError):
        scan_path(Path("does/not/exist"))


@pytest.mark.parametrize(
    "filename",
    ["libgazebo_ros_diff_drive.so", "gazebo_ros_diff_drive", "/opt/ros/lib/libgazebo_ros_diff_drive.so"],
)
def test_plugin_key_normalises_filenames(filename):
    assert plugin_key(filename) == "gazebo_ros_diff_drive"


def test_every_plugin_rule_cites_a_source():
    for key, rule in PLUGINS.items():
        assert rule.doc.startswith("https://"), key
        assert rule.action, key
        assert rule.label in (Label.AUTO, Label.ASSISTED, Label.MANUAL)
    assert "MudPlugin" in CLASSIC_BUILTIN_PLUGINS and len(CLASSIC_BUILTIN_PLUGINS) == 70


# CLI -----------------------------------------------------------------------
def test_cli_json_is_valid_and_complete(capsys):
    main(["scan", str(CLASSIC), "--format", "json"])
    payload = json.loads(capsys.readouterr().out)
    assert payload["tool"] == "classic2gz"
    assert payload["schema_version"] == 1
    assert payload["status"] == "findings" and payload["complete"] is False
    listed = len(payload["findings"]) + len(payload["unresolved"]) + len(payload["ignored"])
    assert sum(payload["summary"].values()) == listed
    assert set(payload["findings"][0]) == {"path", "line", "code", "label", "found", "action", "doc", "context"}
    assert payload["scope"]["xacro_evaluated"] is False


def test_cli_text_report_has_every_section(capsys):
    main(["scan", str(CLASSIC), "--ignore", "material"])
    out = capsys.readouterr().out
    for heading in ("Result: FINDINGS", "Findings", "Unresolved", "Ignored", "Scope", "Summary:"):
        assert heading in out

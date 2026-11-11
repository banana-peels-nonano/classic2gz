"""Tests for `classic2gz scan`. Fixtures are hand-written; see tests/fixtures/."""

import json
import shutil
from pathlib import Path

import pytest

from classic2gz.cli import main
from classic2gz.findings import Effort
from classic2gz.knowledge import PLUGINS, is_modern_plugin, plugin_key
from classic2gz.scan import scan_path

FIXTURES = Path(__file__).parent / "fixtures"
CLASSIC = FIXTURES / "classic_pkg"
MODERN = FIXTURES / "modern_pkg"

# The complete expected output for the classic fixture: (file, code, effort).
# Exact comparison, so a new false positive or a lost detection both fail.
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
    ("urdf/robot.urdf.xacro", "plugin.unmapped", "manual"),
    ("urdf/robot.urdf.xacro", "plugin.custom", "manual"),
    ("urdf/robot.urdf.xacro", "plugin.dynamic", "manual"),
    ("urdf/robot.urdf.xacro", "plugin.ros2_control", "assisted"),
    ("urdf/robot.urdf.xacro", "ros2_control.hardware", "assisted"),
    ("urdf/robot.urdf.xacro", "plugin.ray_sensor", "auto"),
    ("urdf/robot.urdf.xacro", "plugin.ray_sensor.output_type", "assisted"),
    ("urdf/robot.urdf.xacro", "sensor.ray", "auto"),
    ("urdf/robot.urdf.xacro", "plugin.camera", "auto"),  # type="camera"
    ("urdf/robot.urdf.xacro", "plugin.camera", "assisted"),  # type="depth": not promised
}


def triples(result):
    return {(f.path, f.code, f.effort.value) for f in result.findings}


def test_classic_package_reports_exactly_the_expected_findings():
    result = scan_path(CLASSIC)
    assert triples(result) == EXPECTED_CLASSIC
    assert result.skipped == []


def test_counts_of_repeated_findings():
    by_code = {}
    for f in scan_path(CLASSIC).findings:
        by_code[f.code] = by_code.get(f.code, 0) + 1
    assert by_code["launch.gazebo_ros_package"] == 2  # share directory + spawner node
    assert by_code["package.dependency"] == 3
    assert by_code["plugin.ray_sensor"] == 2
    assert by_code["sensor.ray"] == 1  # only the sensor without a ray plugin
    assert by_code["plugin.ray_sensor.output_type"] == 1  # PointCloud2 only, not LaserScan
    assert by_code["cpp.classic_api"] == 1  # reported once per file
    assert by_code["cmake.gazebo_ros"] == 1  # the commented-out line is ignored


def test_line_numbers_point_at_the_element():
    finding = next(f for f in scan_path(CLASSIC).findings if f.code == "plugin.diff_drive")
    lines = (CLASSIC / "urdf/robot.urdf.xacro").read_text().splitlines()
    assert "libgazebo_ros_diff_drive.so" in lines[finding.line - 1]


def test_modern_package_is_clean():
    result = scan_path(MODERN)
    assert result.findings == []
    assert result.clean
    assert result.files_scanned == 3


def test_single_file_can_be_scanned():
    result = scan_path(CLASSIC / "package.xml")
    assert {f.path for f in result.findings} == {"package.xml"}


def test_ignore_drops_a_code_and_everything_below_it():
    result = scan_path(CLASSIC, ignore=("plugin.diff_drive", "material"))
    codes = {f.code for f in result.findings}
    assert not any(c.startswith("plugin.diff_drive") for c in codes)
    assert "material.script" not in codes
    assert "plugin.joint_state_publisher" in codes


def test_build_and_install_directories_are_not_scanned(tmp_path):
    shutil.copytree(CLASSIC, tmp_path / "ws" / "src" / "classic_pkg")
    shutil.copytree(CLASSIC, tmp_path / "ws" / "install" / "classic_pkg")
    shutil.copytree(CLASSIC, tmp_path / "ws" / "build" / "classic_pkg")
    result = scan_path(tmp_path / "ws")
    assert {f.path.split("/")[0] for f in result.findings} == {"src"}


def test_malformed_xml_is_reported_as_skipped_not_crashed(tmp_path):
    (tmp_path / "broken.urdf").write_text("<robot><link></robot>")
    result = scan_path(tmp_path)
    assert result.findings == []
    assert [path for path, _ in result.skipped] == ["broken.urdf"]
    assert not result.clean


def test_external_entities_are_not_expanded(tmp_path):
    secret = tmp_path / "secret.txt"
    secret.write_text("libgazebo_ros_diff_drive.so")
    (tmp_path / "evil.urdf").write_text(
        f'<?xml version="1.0"?>\n<!DOCTYPE robot [<!ENTITY x SYSTEM "file://{secret}">]>\n'
        '<robot name="r"><gazebo><plugin name="p" filename="&x;"/></gazebo></robot>'
    )
    result = scan_path(tmp_path / "evil.urdf")
    assert "plugin.diff_drive" not in {f.code for f in result.findings}


def test_missing_path_raises():
    with pytest.raises(FileNotFoundError):
        scan_path(Path("does/not/exist"))


@pytest.mark.parametrize(
    "filename",
    ["libgazebo_ros_diff_drive.so", "gazebo_ros_diff_drive", "/opt/ros/lib/libgazebo_ros_diff_drive.so"],
)
def test_plugin_key_normalises_filenames(filename):
    assert plugin_key(filename) == "gazebo_ros_diff_drive"


@pytest.mark.parametrize(
    "filename,name,expected",
    [
        ("gz-sim-diff-drive-system", "gz::sim::systems::DiffDrive", True),
        ("libignition-gazebo-sensors-system.so", "ignition::gazebo::systems::Sensors", True),
        ("libgz_ros2_control-system.so", "gz_ros2_control::GazeboSimROS2ControlPlugin", True),
        ("libobstacle1.so", "turtlebot3_gazebo::Obstacle1Plugin", True),
        ("libobstacle1.so", "obstacle1", False),
        ("libgazebo_ros_diff_drive.so", "diff_drive", False),
    ],
)
def test_modern_plugin_heuristic(filename, name, expected):
    assert is_modern_plugin(filename, name) is expected


def test_every_plugin_rule_cites_a_source():
    for key, rule in PLUGINS.items():
        assert rule.doc.startswith("https://"), key
        assert rule.action, key
        assert isinstance(rule.effort, Effort)


# CLI -----------------------------------------------------------------------
def test_cli_exit_codes(capsys):
    assert main(["scan", str(CLASSIC)]) == 1
    assert main(["scan", str(MODERN)]) == 0
    assert main(["scan", str(CLASSIC), "--exit-zero"]) == 0
    assert main(["scan", "does/not/exist"]) == 2
    assert "path not found" in capsys.readouterr().err


def test_cli_json_is_valid_and_complete(capsys):
    main(["scan", str(CLASSIC), "--format", "json"])
    payload = json.loads(capsys.readouterr().out)
    assert payload["tool"] == "classic2gz"
    assert sum(payload["summary"].values()) == len(payload["findings"])
    assert set(payload["findings"][0]) == {"path", "line", "code", "effort", "found", "action", "doc"}


def test_cli_text_report_mentions_summary_and_blind_spots(capsys):
    main(["scan", str(CLASSIC)])
    out = capsys.readouterr().out
    assert "Summary:" in out
    assert "Not checked:" in out


def test_cli_ignore_flag(capsys):
    main(["scan", str(CLASSIC), "--format", "json", "--ignore", "plugin", "--ignore", "sensor"])
    codes = {f["code"] for f in json.loads(capsys.readouterr().out)["findings"]}
    assert not any(c.startswith(("plugin", "sensor")) for c in codes)

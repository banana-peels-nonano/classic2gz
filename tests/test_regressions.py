"""Regression tests for six defects found in the first version of the scanner.

Each section states the defect, then pins the corrected behaviour.
"""

import json
import os
import stat
from pathlib import Path

import pytest
from conftest import urdf

from classic2gz import cli
from classic2gz.cli import main
from classic2gz.findings import Status
from classic2gz.scan import scan_path

CLASSIC_SOURCE = "#include <gazebo/gazebo.hh>\nGZ_REGISTER_MODEL_PLUGIN(Thing)\n"
MODERN_SOURCE = "#include <gz/sim/System.hh>\nGZ_ADD_PLUGIN(\n  Thing,\n  gz::sim::System)\n"
DIFF_DRIVE = '<gazebo><plugin name="dd" filename="libgazebo_ros_diff_drive.so"/></gazebo>'


def codes(result):
    return sorted(f.code for f in result.items)


# 1. A namespaced plugin name used to hide the plugin ---------------------------
#    The first version skipped any custom plugin whose name contained "::".
def test_classic_plugin_with_namespaced_name_is_reported(tree):
    root = tree({
        "CMakeLists.txt": "add_library(thing SHARED src/thing.cc)\n",
        "src/thing.cc": CLASSIC_SOURCE,
        "robot.urdf": urdf('<gazebo><plugin name="my_pkg::Thing" filename="libthing.so"/></gazebo>'),
    })
    result = scan_path(root)
    finding = next(f for f in result.items if f.code == "plugin.custom")
    assert finding.label.value == "manual"
    assert "src/thing.cc" in finding.context  # the evidence is cited


def test_source_evidence_follows_headers_inside_the_tree(tree):
    # As in turtlebot3_simulations (humble): the registration macro lives in the header.
    root = tree({
        "CMakeLists.txt": "add_library(thing SHARED src/thing.cpp)\n",
        "src/thing.cpp": '#include "my_pkg/thing.hpp"\n',
        "include/my_pkg/thing.hpp": CLASSIC_SOURCE,
        "robot.urdf": urdf('<gazebo><plugin name="t" filename="libthing.so"/></gazebo>'),
    })
    finding = next(f for f in scan_path(root).items if f.code == "plugin.custom")
    assert "include/my_pkg/thing.hpp" in finding.context


def test_modern_plugin_without_namespace_is_accepted_on_evidence(tree):
    root = tree({
        "CMakeLists.txt": "add_library(thing SHARED\n  src/thing.cc)\n",
        "src/thing.cc": MODERN_SOURCE,
        "robot.urdf": urdf('<gazebo><plugin name="Thing" filename="libthing.so"/></gazebo>'),
    })
    result = scan_path(root)
    assert result.items == [] and result.status is Status.CLEAN
    assert result.scope.modern_plugins[0]["basis"].startswith("src/thing.cc:")


def test_modern_plugin_is_accepted_by_registered_class_when_cmake_is_opaque(tree):
    root = tree({
        "CMakeLists.txt": "add_library(${PROJECT_NAME} SHARED ${SOURCES})\n",
        "src/whatever.cc": MODERN_SOURCE.replace("Thing", "ns::Thing"),
        "robot.urdf": urdf('<gazebo><plugin name="ns::Thing" filename="libunrelated.so"/></gazebo>'),
    })
    assert scan_path(root).status is Status.CLEAN


@pytest.mark.parametrize("name", ["my_pkg::Thing", "thing"])
def test_custom_plugin_without_source_is_unresolved_whatever_its_name(tree, name):
    root = tree({"robot.urdf": urdf(f'<gazebo><plugin name="{name}" filename="libthing.so"/></gazebo>')})
    result = scan_path(root)
    assert codes(result) == ["plugin.unverified"]
    assert result.status is Status.INCOMPLETE and not result.complete


def test_hints_are_shown_but_do_not_decide(tree):
    root = tree({
        "robot.urdf": urdf(
            '<gazebo><plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive"/>'
            '<plugin name="a::B" filename="libthing.so"/></gazebo>'
        )
    })
    (item,) = scan_path(root).items
    assert item.code == "plugin.unverified"
    assert "hints, not proof" in item.context and "new-Gazebo plugins" in item.context


def test_conflicting_source_evidence_is_unresolved(tree):
    root = tree({
        "CMakeLists.txt": "add_library(thing SHARED a.cc b.cc)\n",
        "a.cc": CLASSIC_SOURCE,
        "b.cc": MODERN_SOURCE,
        "robot.urdf": urdf('<gazebo><plugin name="x" filename="libthing.so"/></gazebo>'),
    })
    item = next(f for f in scan_path(root).items if f.path == "robot.urdf")
    assert item.code == "plugin.unverified" and "both plugin APIs" in item.action


def test_declared_modern_plugin_is_accepted_and_recorded(tree):
    root = tree({"robot.urdf": urdf('<gazebo><plugin name="x" filename="libthing.so"/></gazebo>')})
    result = scan_path(root, modern_plugins=("libthing.so", "libtypo.so"))
    assert result.status is Status.CLEAN
    bases = {entry["plugin"]: entry["basis"] for entry in result.scope.modern_plugins}
    assert bases["libthing.so"] == "declared with --modern-plugin (not verified)"
    assert bases["typo"] == "declared with --modern-plugin but not found"


def test_only_official_families_are_recognised_by_spelling(tree):
    root = tree({
        "robot.urdf": urdf(
            "<gazebo>"
            '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>'
            '<plugin filename="libignition-gazebo-sensors-system.so" name="ignition::gazebo::systems::Sensors"/>'
            '<plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin"/>'
            '<plugin filename="libgz_looks_modern.so" name="whatever"/>'  # a "gz" prefix proves nothing
            "</gazebo>"
        )
    })
    result = scan_path(root)
    assert [(f.code, f.found) for f in result.items] == [
        ("plugin.unverified", 'libgz_looks_modern.so (name="whatever")')
    ]


def test_gazebo_classic_builtin_plugin_is_classic(tree):
    root = tree({"w.world": '<sdf version="1.6"><world name="w"><plugin name="x" filename="libWindPlugin.so"/></world></sdf>'})
    (item,) = scan_path(root).items
    assert (item.code, item.label.value) == ("plugin.classic_builtin", "manual")


# 2. Ignored findings used to vanish ---------------------------------------------
def test_ignored_items_stay_in_the_result(tree):
    root = tree({"robot.urdf": urdf(DIFF_DRIVE + '<gazebo reference="l"><material>Gazebo/Red</material></gazebo>')})
    result = scan_path(root, ignore=("material", "plugin.nonexistent"))
    assert [f.code for f in result.ignored] == ["material.script"]
    assert result.ignored[0].ignored_by == "material"
    assert [f.code for f in result.findings] == ["plugin.diff_drive"]
    assert result.counts()["ignored"] == 1 and result.counts()["assisted"] == 0
    assert result.unused_ignores == ["plugin.nonexistent"]


def test_ignore_matches_a_code_and_everything_below_it_only(tree):
    root = tree({"robot.urdf": urdf(
        '<gazebo><plugin name="dd" filename="libgazebo_ros_diff_drive.so">'
        "<max_wheel_torque>1</max_wheel_torque></plugin>"
        '<plugin name="js" filename="libgazebo_ros_joint_state_publisher.so"/></gazebo>'
    )})
    result = scan_path(root, ignore=("plugin.diff_drive",))
    assert sorted(f.code for f in result.ignored) == ["plugin.diff_drive", "plugin.diff_drive.max_wheel_torque"]
    assert [f.code for f in result.findings] == ["plugin.joint_state_publisher"]


def test_ignoring_everything_is_clean_but_still_listed(tree, capsys):
    root = tree({"robot.urdf": urdf(DIFF_DRIVE)})
    assert main(["scan", str(root), "--ignore", "plugin"]) == 0
    out = capsys.readouterr().out
    assert "Ignored (matched --ignore" in out and "libgazebo_ros_diff_drive.so" in out
    assert "ignored by: --ignore plugin" in out
    main(["scan", str(root), "--ignore", "plugin", "--format", "json"])
    payload = json.loads(capsys.readouterr().out)
    assert payload["findings"] == [] and payload["ignored"][0]["ignored_by"] == "plugin"


# 3. Unsupported scopes used to look clean -----------------------------------------
#    The first version printed "No Gazebo Classic usage found" and exited 0 for a path
#    in which it had inspected nothing.
@pytest.mark.parametrize("files", [{}, {"README.md": "uses gazebo_ros"}, {"mesh.stl": "solid"}])
def test_nothing_inspected_is_incomplete_not_clean(tree, files, capsys):
    root = tree(files)
    result = scan_path(root)
    assert result.scope.files_inspected == 0
    assert result.status is Status.INCOMPLETE
    assert main(["scan", str(root)]) == 3
    assert "No file under this path could be inspected" in capsys.readouterr().out


def test_unsupported_single_file_is_incomplete(tree):
    root = tree({"notes.md": "gazebo_ros"})
    assert main(["scan", str(root / "notes.md")]) == 3


def test_unsupported_file_mentioning_classic_is_unresolved(tree):
    root = tree({
        "Dockerfile": "FROM ros:humble\nRUN apt-get install -y ros-humble-gazebo-ros-pkgs\nRUN echo gzserver\n",
        "run.sh": "#!/bin/sh\necho hello\n",
        "robot.urdf": urdf(""),
    })
    result = scan_path(root)
    (item,) = result.items
    assert (item.path, item.line, item.code, item.label.value) == ("Dockerfile", 2, "scope.unsupported_file", "unresolved")
    assert "1 more line" in item.found
    assert result.scope.files_screened == 2 and result.scope.files_analysed == 1
    assert result.status is Status.INCOMPLETE


def test_python_outside_a_launch_directory_is_analysed(tree):
    root = tree({"scripts/reset.py": "from gazebo_msgs.srv import SetEntityState\n"})
    (item,) = scan_path(root).items
    assert (item.code, item.label.value) == ("api.gazebo_msgs", "manual")


def test_xml_file_is_a_model_only_if_its_root_says_so(tree):
    root = tree({
        "robot.xml": f'<robot name="r">{DIFF_DRIVE}</robot>',
        "plugins.xml": '<library path="x"><class name="a" type="b" base_class_type="c"/></library>',
    })
    result = scan_path(root)
    assert [(f.path, f.code) for f in result.items] == [("robot.xml", "plugin.diff_drive")]
    assert result.scope.files_analysed == 1 and result.scope.files_screened == 1


def test_every_file_is_accounted_for(tree):
    root = tree({"robot.urdf": urdf(""), "a.stl": "solid", "b.png": "x", "README.md": "x", "cfg.yaml": "a: 1\n"})
    (root / "blob.bin").write_bytes(b"\x00\x01\x02")
    scope = scan_path(root).scope
    assert scope.files_analysed == 1 and scope.files_screened == 1
    assert scope.not_inspected == {"asset": 2, "documentation": 1, "binary": 1}


def test_directories_named_build_are_scanned_unless_a_tool_marked_them(tree):
    root = tree({
        "build/robot.urdf": urdf(DIFF_DRIVE),  # a source directory that happens to be called build
        "install/COLCON_IGNORE": "",
        "install/robot.urdf": urdf(DIFF_DRIVE),  # a real colcon output directory
        ".venv/pyvenv.cfg": "",
        ".venv/x.urdf": urdf(DIFF_DRIVE),
    })
    result = scan_path(root)
    assert [f.path for f in result.items] == ["build/robot.urdf"]
    assert dict(result.scope.excluded_dirs) == {
        ".venv": "Python virtual environment",
        "install": "contains COLCON_IGNORE",
    }


def test_excluded_directories_are_listed_in_the_report(tree, capsys):
    root = tree({"log/COLCON_IGNORE": "", "robot.urdf": urdf("")})
    main(["scan", str(root)])
    assert "directory not entered: log (contains COLCON_IGNORE)" in capsys.readouterr().out


# 4. Traversal errors used to be swallowed ------------------------------------------
#    os.walk() ignores unreadable directories by default.
def test_unreadable_directory_is_reported(tree, monkeypatch):
    root = tree({"ok/robot.urdf": urdf(""), "locked/robot.urdf": urdf(DIFF_DRIVE)})
    real_scandir = os.scandir

    def scandir(path):
        if os.path.basename(path) == "locked":
            raise PermissionError(13, "Permission denied")
        return real_scandir(path)

    monkeypatch.setattr(os, "scandir", scandir)
    result = scan_path(root)
    (item,) = result.items
    assert (item.path, item.code, item.label.value) == ("locked", "scan.unreadable_directory", "unresolved")
    assert "Permission denied" in item.found
    assert result.status is Status.INCOMPLETE


@pytest.mark.skipif(not hasattr(os, "geteuid") or os.geteuid() == 0, reason="needs an unprivileged POSIX user")
def test_real_permission_errors_are_reported(tree):
    root = tree({"locked/robot.urdf": urdf(DIFF_DRIVE), "secret.urdf": urdf(DIFF_DRIVE), "ok.urdf": urdf("")})
    (root / "locked").chmod(0)
    (root / "secret.urdf").chmod(0)
    try:
        result = scan_path(root)
    finally:
        (root / "locked").chmod(stat.S_IRWXU)
    assert codes(result) == ["scan.unreadable_directory", "scan.unreadable_file"]
    assert result.status is Status.INCOMPLETE


def test_symlinked_directory_and_broken_link_are_reported(tree, tmp_path_factory):
    outside = tmp_path_factory.mktemp("outside")
    (outside / "robot.urdf").write_text(urdf(DIFF_DRIVE))
    root = tree({"robot.urdf": urdf("")})
    (root / "linked").symlink_to(outside, target_is_directory=True)
    (root / "dangling.urdf").symlink_to(root / "missing.urdf")
    result = scan_path(root)
    assert codes(result) == ["scan.broken_symlink", "scan.symlink_directory"]
    assert result.status is Status.INCOMPLETE


def test_symlink_loop_terminates(tree):
    root = tree({"a/robot.urdf": urdf("")})
    (root / "a" / "loop").symlink_to(root, target_is_directory=True)
    assert codes(scan_path(root)) == ["scan.symlink_directory"]


@pytest.mark.skipif(not hasattr(os, "mkfifo"), reason="needs POSIX FIFOs")
def test_special_files_are_never_opened(tree):
    root = tree({"robot.urdf": urdf("")})
    os.mkfifo(root / "pipe.urdf")  # opening this for reading would block forever
    result = scan_path(root)
    assert result.scope.not_inspected == {"not a regular file": 1}
    assert result.status is Status.CLEAN


def test_malformed_and_undecodable_files_are_unresolved(tree):
    root = tree({"broken.urdf": "<robot><link></robot>", "ok.urdf": urdf("")})
    (root / "latin.launch.py").write_bytes("# caf\xe9\n".encode("latin-1"))
    result = scan_path(root)
    assert [(f.path, f.code) for f in result.items] == [
        ("broken.urdf", "scan.unparsed"),
        ("latin.launch.py", "scan.unreadable_file"),
    ]
    assert result.status is Status.INCOMPLETE


def test_oversized_file_is_reported_not_read(tree, monkeypatch):
    import classic2gz.scan as scan_module

    monkeypatch.setattr(scan_module, "MAX_BYTES", 10)
    root = tree({"robot.urdf": urdf(DIFF_DRIVE)})
    assert codes(scan_path(root)) == ["scan.too_large"]


# 5. Exit codes used to merge three different situations -------------------------------
def test_exit_codes(tree, capsys, monkeypatch):
    findings = tree({"f/robot.urdf": urdf(DIFF_DRIVE)}) / "f"
    clean = tree({"c/robot.urdf": urdf("")}) / "c"
    incomplete = tree({"i/robot.urdf": "<robot>"}) / "i"
    both = tree({"b/robot.urdf": urdf(DIFF_DRIVE), "b/bad.urdf": "<robot>"}) / "b"

    assert main(["scan", str(clean)]) == 0
    assert main(["scan", str(findings)]) == 1
    assert main(["scan", str(incomplete)]) == 3
    assert main(["scan", str(both)]) == 1  # findings win; the report and JSON still say incomplete
    assert main(["scan", str(clean / "nope")]) == 2
    with pytest.raises(SystemExit) as bad_arguments:
        main(["scan", "--format", "yaml"])
    assert bad_arguments.value.code == 2
    capsys.readouterr()

    main(["scan", str(both), "--format", "json"])
    payload = json.loads(capsys.readouterr().out)
    assert payload["status"] == "findings" and payload["complete"] is False

    def explode(*args, **kwargs):
        raise RuntimeError("boom")

    monkeypatch.setattr(cli, "scan_path", explode)
    assert main(["scan", str(clean)]) == 4
    captured = capsys.readouterr()
    assert captured.out == "" and "internal error: RuntimeError: boom" in captured.err
    assert main(["scan", str(clean), "--exit-zero"]) == 4  # --exit-zero never hides a crash


def test_exit_zero_covers_findings_and_incomplete_but_not_usage_errors(tree):
    root = tree({"robot.urdf": urdf(DIFF_DRIVE), "bad.urdf": "<robot>"})
    assert main(["scan", str(root), "--exit-zero"]) == 0
    assert main(["scan", str(root / "nope"), "--exit-zero"]) == 2


def test_closed_pipe_keeps_the_scan_exit_code(tree, monkeypatch):
    root = tree({"robot.urdf": urdf(DIFF_DRIVE)})

    class ClosedPipe:
        def write(self, text):
            raise BrokenPipeError

        def flush(self):
            pass

    monkeypatch.setattr(cli.sys, "stdout", ClosedPipe())
    assert main(["scan", str(root)]) == 1


# 6. The xacro limitation was described wrongly -----------------------------------------
#    The first version said plugins inside macros and conditionals "may not be detected".
#    They are detected. What is not done is evaluation.
def test_plugins_inside_macros_and_conditionals_are_found_and_marked(tree):
    root = tree({"robot.xacro": urdf(
        '<xacro:macro name="base"><gazebo><plugin name="a" filename="libgazebo_ros_diff_drive.so"/></gazebo></xacro:macro>'
        '<xacro:unless value="${use_gz}"><gazebo><plugin name="b" filename="libgazebo_ros_joint_state_publisher.so"/></gazebo></xacro:unless>'
    )})
    by_code = {f.code: f.context for f in scan_path(root).items}
    assert 'inside xacro:macro "base"' in by_code["plugin.diff_drive"]
    assert '<xacro:unless value="${use_gz}">' in by_code["plugin.joint_state_publisher"]


def test_values_that_need_evaluation_are_unresolved_not_guessed(tree):
    root = tree({"robot.xacro": urdf(
        '<gazebo><plugin name="p" filename="${plugin_lib}"/></gazebo>'
        '<gazebo reference="l"><sensor name="s" type="$(arg sensor_type)"/><material>${colour}</material></gazebo>'
        "<ros2_control><hardware><plugin>${hardware}</plugin></hardware></ros2_control>"
        '<xacro:element xacro:name="${tag}"/>'
    )})
    result = scan_path(root)
    assert codes(result) == ["plugin.dynamic", "xacro.dynamic_element", "xacro.unevaluated", "xacro.unevaluated", "xacro.unevaluated"]
    assert all(f.label.value == "unresolved" for f in result.items)


def test_value_dependent_parameter_with_expression_is_reported_with_a_caveat(tree):
    root = tree({"robot.xacro": urdf(
        '<gazebo><plugin name="dd" filename="libgazebo_ros_diff_drive.so">'
        "<publish_wheel_tf>${wheel_tf}</publish_wheel_tf><odometry_source>0</odometry_source></plugin></gazebo>"
    )})
    items = {f.code: f for f in scan_path(root).items}
    assert "not evaluated" in items["plugin.diff_drive.publish_wheel_tf"].context
    assert "plugin.diff_drive.odometry_source" not in items  # a literal 0 (encoder) is fine


def test_includes_outside_the_path_are_listed_not_followed(tree):
    root = tree({
        "urdf/robot.xacro": urdf(
            '<xacro:include filename="$(find other)/x.xacro"/>'
            '<xacro:include filename="part.xacro"/>'
            '<xacro:include filename="../../elsewhere.xacro"/>'
        ),
        "urdf/part.xacro": urdf(""),
    })
    targets = [target for _, _, target in scan_path(root).scope.includes_not_followed]
    assert targets == ["$(find other)/x.xacro", "../../elsewhere.xacro"]


def test_find_is_resolved_for_packages_inside_the_path(tree):
    root = tree({
        "desc/package.xml": '<package format="3"><name>my_desc</name></package>',
        "desc/urdf/part.xacro": urdf(""),
        "robot.xacro": urdf(
            '<xacro:include filename="$(find my_desc)/urdf/part.xacro"/>'
            '<xacro:include filename="$(find my_desc)/urdf/missing.xacro"/>'
        ),
    })
    targets = [target for _, _, target in scan_path(root).scope.includes_not_followed]
    assert targets == ["$(find my_desc)/urdf/missing.xacro"]


def test_find_is_resolved_when_the_path_is_relative(tree, monkeypatch):
    # Seen on linorobot2 (Dec 2026): `classic2gz scan .` listed 40 includes of its own packages
    # as "outside this path"; with an absolute path it listed none.
    root = tree({
        "ws/desc/package.xml": '<package format="3"><name>my_desc</name></package>',
        "ws/desc/urdf/mech/base.xacro": urdf(""),
        "ws/desc/urdf/robots/robot.xacro": urdf('<xacro:include filename="$(find my_desc)/urdf/mech/base.xacro"/>'),
    })
    monkeypatch.chdir(root / "ws")
    assert scan_path(Path(".")).scope.includes_not_followed == []
    monkeypatch.chdir(root)
    assert scan_path(Path("ws")).scope.includes_not_followed == []


def test_undeclared_xacro_prefix_is_unparsed_not_silently_empty(tree):
    root = tree({"robot.xacro": '<robot name="r"><xacro:include filename="a"/></robot>'})
    assert codes(scan_path(root)) == ["scan.unparsed"]


def test_xml_comments_in_launch_files_are_not_findings(tree):
    root = tree({"sim.launch.xml": (
        "<launch>\n<!-- old:\n<node pkg=\"gazebo_ros\" exec=\"spawn_entity.py\"/>\n-->\n"
        '<node pkg="gazebo_ros" exec="spawn_entity.py"/>\n</launch>\n'
    )})
    assert [(f.line, f.code) for f in scan_path(root).items] == [
        (5, "launch.gazebo_ros_package"),
        (5, "launch.spawn_entity"),
    ]


def test_conditional_dependency_carries_its_condition(tree):
    root = tree({"package.xml": (
        '<package format="3"><name>p</name>'
        '<exec_depend condition="$ROS_DISTRO == humble">gazebo_ros</exec_depend></package>'
    )})
    (item,) = scan_path(root).items
    assert item.context == 'only when condition="$ROS_DISTRO == humble"'

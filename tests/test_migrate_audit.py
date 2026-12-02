"""Regression tests for defects found by testing `migrate` against rcl, the simulator and hostile inputs.

Each test is named after the defect it pins down. Those marked "seen in the simulator" were first
observed as wrong behaviour of a running Gazebo Sim 8.15 with ros_gz_bridge, not merely as wrong text.
"""

import os
import random
import re
import stat
from pathlib import Path

import pytest
from conftest import urdf
from test_migrate import TORQUE, codes, diff_drive, parameters

from classic2gz import xmlio
from classic2gz.bridge import render
from classic2gz.cli import main
from classic2gz.migrate import migrate_text
from classic2gz.scan import scan_path
from classic2gz.transforms import NEW_READS, TRANSFORMS, VALUE_TAGS, blocker

DIFF_DRIVE = "gz-sim-diff-drive-system"
JOINT_STATES = "gz-sim-joint-state-publisher-system"
SIM_WORLD = Path(__file__).parent / "sim" / "classic_diff_drive.sdf"


def joint_states(parameters_xml: str) -> str:
    return urdf(f'<gazebo><plugin name="js" filename="libgazebo_ros_joint_state_publisher.so">{parameters_xml}</plugin></gazebo>')


def skipped(result) -> list[str]:
    return [note.text for note in result.notes if note.level == "skipped"]


# A stale new-Gazebo parameter (seen in the simulator: the robot listened on the stale topic) -----
def test_a_parameter_classic_ignored_but_the_new_plugin_reads_is_removed():
    result = migrate_text(diff_drive(
        "<topic>stale</topic><frame_id>stale_frame</frame_id><wheel_radius>9</wheel_radius>"
        "<max_linear_velocity>0.1</max_linear_velocity><publish_odom>true</publish_odom>"
    ))
    drive = parameters(result.migrated, DIFF_DRIVE)
    assert drive["topic"] == ["cmd_vel"] and drive["frame_id"] == ["odom"] and drive["wheel_radius"] == ["0.075"]
    assert "max_linear_velocity" not in drive  # Classic had no speed limit, so the migrated robot has none
    assert codes(result, "review").count("plugin.diff_drive.stale_parameter") == 4
    assert "stale" not in result.migrated


def test_the_same_holds_for_the_joint_state_publisher():
    result = migrate_text(joint_states("<topic>stale</topic><joint_name>a</joint_name>"))
    assert parameters(result.migrated, JOINT_STATES)["topic"] == ["joint_states"]
    assert "plugin.joint_state_publisher.stale_parameter" in codes(result, "review")


def test_no_note_claims_that_neither_plugin_reads_something_the_new_one_does():
    result = migrate_text(diff_drive("<enable_topic>e</enable_topic><something_else>1</something_else>"))
    untouched = [note for note in result.notes if note.code.endswith("unknown_parameter")]
    assert [note.text.split(">")[0] for note in untouched] == ["<something_else"]


def test_every_parameter_the_rewrite_places_is_one_the_new_plugin_reads():
    """The table of names read by the new plugins guards the test above; it must cover our own output."""
    result = migrate_text(SIM_WORLD.read_text())
    assert set(parameters(result.migrated, DIFF_DRIVE)) <= NEW_READS["gazebo_ros_diff_drive"]
    assert set(parameters(result.migrated, JOINT_STATES)) <= NEW_READS["gazebo_ros_joint_state_publisher"]
    assert set(TRANSFORMS) == set(VALUE_TAGS) and set(NEW_READS) <= set(TRANSFORMS)


# ROS name resolution (details in test_rosnames.py) ------------------------------------------------
def test_argument_remappings_are_honoured():
    result = migrate_text(diff_drive(
        "<ros><argument>cmd_vel:=cmd_nav</argument><argument>--ros-args</argument><argument>-r</argument>"
        "<argument>odom:=odom_raw</argument></ros><publish_odom>true</publish_odom>"
    ))
    drive = parameters(result.migrated, DIFF_DRIVE)
    assert (drive["topic"], drive["odom_topic"]) == (["cmd_nav"], ["odom_raw"])
    assert "plugin.diff_drive.ros_setting" not in codes(result)


def test_a_remapping_that_never_matched_is_dropped_and_said_so():
    result = migrate_text(diff_drive("<ros><remapping>~/cmd_vel:=wrong</remapping></ros>"))
    assert parameters(result.migrated, DIFF_DRIVE)["topic"] == ["cmd_vel"]
    assert "plugin.diff_drive.remapping_unused" in codes(result, "info")


def test_an_absolute_remapping_does_not_apply_inside_a_namespace():
    result = migrate_text(diff_drive("<ros><namespace>tb3</namespace><remapping>/cmd_vel:=elsewhere</remapping></ros>"))
    assert parameters(result.migrated, DIFF_DRIVE)["topic"] == ["/tb3/cmd_vel"]


def test_a_private_target_expands_to_the_plugin_name():
    result = migrate_text(diff_drive("<ros><remapping>cmd_vel:=~/cmd</remapping></ros>"))
    assert parameters(result.migrated, DIFF_DRIVE)["topic"] == ["dd/cmd"]
    assert "~" not in result.migrated


def test_the_turtlebot3_joint_state_remapping_is_recognised_as_ineffective():
    """ROBOTIS's Classic models remap ~/out on a plugin that has no such topic; the topic stays joint_states."""
    result = migrate_text(joint_states("<ros><remapping>~/out:=joint_states</remapping></ros><joint_name>a</joint_name>"))
    assert parameters(result.migrated, JOINT_STATES)["topic"] == ["joint_states"]
    assert "plugin.joint_state_publisher.remapping_unused" in codes(result, "info")


# Namespace expressions (seen in the simulator: the bridge aborted on "//cmd_vel") -----------------
def test_a_namespace_expression_never_produces_a_doubled_slash():
    result = migrate_text(diff_drive("<ros><namespace>$(arg ns)</namespace></ros><publish_odom>true</publish_odom>"))
    drive = parameters(result.migrated, DIFF_DRIVE)
    assert (drive["topic"], drive["odom_topic"]) == (["$(arg ns)/cmd_vel"], ["$(arg ns)/odom"])
    for value in ("", "tb3", "/tb3"):
        assert "//" not in drive["topic"][0].replace("$(arg ns)", value)


def test_bridge_entries_that_need_editing_are_marked_in_the_file_itself():
    result = migrate_text(diff_drive("<ros><namespace>${ns}</namespace></ros>"))
    yaml = render(result.bridge, "robot.urdf.xacro")
    marked = [block for block in yaml.split("\n\n") if "${ns}" in block]
    assert marked and all("EDIT BEFORE USE" in block for block in marked)
    assert "EDIT BEFORE USE" not in render(migrate_text(diff_drive("")).bridge, "robot.urdf")
    assert "plugin.diff_drive.bridge_expression" in codes(result, "review")


# Things inside a plugin that classic2gz cannot read ------------------------------------------------
@pytest.mark.parametrize("body, reason", [
    ('<xacro:if value="${tf}"><publish_odom_tf>true</publish_odom_tf></xacro:if>', "xacro:if"),
    ('<xacro:insert_block name="params"/>', "xacro:insert_block"),
    ('<xacro:wheel_params side="left"/>', "xacro:wheel_params"),
    ("<wheel_diameter>0.2<!-- metres --></wheel_diameter>", "markup"),
    ("<ros><remapping>cmd_vel:=a<!-- b --></remapping></ros>", "markup"),
    ("<ros><remapping>/**/cmd_vel:=x</remapping></ros>", "wildcards"),
])
def test_a_plugin_with_content_that_cannot_be_read_is_not_rewritten(body, reason):
    text = diff_drive(body)
    result = migrate_text(text)
    assert not result.changed and result.bridge == []
    assert len(skipped(result)) == 1 and reason in skipped(result)[0]


def test_entity_references_block_the_rewrite():
    text = ('<?xml version="1.0"?>\n<!DOCTYPE robot [<!ENTITY topic "cmd_nav">]>\n<robot name="r"><gazebo>'
            '<plugin name="dd" filename="libgazebo_ros_diff_drive.so"><ros><remapping>cmd_vel:=&topic;</remapping></ros>'
            "</plugin></gazebo></robot>\n")
    result = migrate_text(text)
    assert not result.changed and "entity reference" in skipped(result)[0]


def test_markup_in_parameters_nobody_reads_does_not_block():
    result = migrate_text(diff_drive("<pid><p>1</p><!-- tuning --></pid><!-- between parameters -->"))
    assert result.changed and "<!-- between parameters -->" in result.migrated and "<p>1</p>" in result.migrated


# Defaults and notes --------------------------------------------------------------------------------
def test_the_classic_torque_limit_is_reported_even_when_the_file_does_not_set_it():
    """Seen in the simulator: a 50 kg robot reached full speed at 6 m/s2 or more, against 2 m/s2 with a 5 N.m limit."""
    absent = next(n for n in migrate_text(diff_drive("")).notes if n.code == TORQUE)
    assert absent.level == "review" and "5 N·m" in absent.text and "<limit><effort>" in absent.text
    present = next(n for n in migrate_text(diff_drive("<max_wheel_torque>20</max_wheel_torque>")).notes if n.code == TORQUE)
    assert "was 20" in present.text


def test_an_acceleration_expression_warns_about_zero():
    """Seen in the simulator: <max_linear_acceleration>0 holds the robot still, while 0 meant no limit in Classic."""
    note = next(n for n in migrate_text(diff_drive("<max_wheel_acceleration>${a}</max_wheel_acceleration>")).notes
                if n.code.endswith("max_wheel_acceleration"))
    assert "evaluates to 0" in note.text and "will not move" in note.text
    literal = next(n for n in migrate_text(diff_drive("<max_wheel_acceleration>1.0</max_wheel_acceleration>")).notes
                   if n.code.endswith("max_wheel_acceleration"))
    assert "evaluates to 0" not in literal.text and "max_angular_acceleration" in literal.text


def test_ground_truth_odometry_note_says_where_odometry_now_starts():
    note = next(n for n in migrate_text(diff_drive("<publish_odom>true</publish_odom>")).notes
                if n.code.endswith("odometry_source"))
    assert "starts at zero" in note.text and "spawned" in note.text


def test_lost_covariance_defaults_are_mentioned():
    result = migrate_text(diff_drive("<publish_odom>true</publish_odom>"))
    assert "plugin.diff_drive.covariance" in codes(result, "info")
    assert "plugin.diff_drive.covariance" not in codes(migrate_text(diff_drive("")), "info")  # nothing was published


# scan and migrate must agree -----------------------------------------------------------------------
CONDITIONAL = urdf('<xacro:if value="${classic}"><gazebo><plugin name="dd" filename="libgazebo_ros_diff_drive.so"/>'
                   "</gazebo></xacro:if>")
SENSOR = urdf('<gazebo reference="l"><sensor name="s" type="depth"><plugin name="i" filename="libgazebo_ros_camera.so"/>'
              "</sensor></gazebo>")


@pytest.mark.parametrize("text", [
    CONDITIONAL, SENSOR, diff_drive(""), diff_drive('<xacro:insert_block name="p"/>'),
    joint_states("<joint_name>a</joint_name>"), SIM_WORLD.read_text(),
], ids=["conditional", "sensor", "plain", "xacro-inside", "joint-states", "sim-world"])
def test_scan_calls_auto_exactly_what_migrate_rewrites(tree, text):
    root = tree({"robot.urdf.xacro": text})
    auto = [f for f in scan_path(root).items if f.label.value == "auto"]
    assert len(auto) == migrate_text(text).plugins_rewritten


def test_a_blocked_plugin_is_assisted_and_the_reason_is_in_the_report(tree):
    root = tree({"robot.urdf.xacro": CONDITIONAL})
    finding = next(f for f in scan_path(root).items if f.code == "plugin.diff_drive")
    assert finding.label.value == "assisted" and "Not rewritten by migrate" in finding.action


def test_plugins_without_a_rewrite_are_not_called_auto(tree):
    root = tree({"robot.urdf.xacro": SENSOR})
    finding = next(f for f in scan_path(root).items if f.code == "plugin.camera")
    assert finding.label.value == "assisted" and blocker(xmlio.parse_text(SENSOR).find(".//plugin")) is not None


# The command line: both files or neither -----------------------------------------------------------
def test_an_unwritable_bridge_path_leaves_the_model_untouched(tmp_path, capsys):
    """Before: the model was rewritten, the bridge file was lost, and the message said nothing had been produced."""
    model = tmp_path / "robot.sdf"
    model.write_text(SIM_WORLD.read_text())
    assert main(["migrate", str(model), "--write", "--bridge", str(tmp_path / "missing" / "b.yaml")]) == 2
    assert "nothing was written" in capsys.readouterr().err
    assert model.read_text() == SIM_WORLD.read_text()
    assert sorted(p.name for p in tmp_path.iterdir()) == ["robot.sdf"]


def test_the_bridge_file_cannot_be_the_model_or_a_directory(tmp_path, capsys):
    model = tmp_path / "robot.sdf"
    model.write_text(SIM_WORLD.read_text())
    assert main(["migrate", str(model), "--write", "--bridge", str(model), "--force"]) == 2
    assert "same file" in capsys.readouterr().err
    (tmp_path / "robot.bridge.yaml").mkdir()
    assert main(["migrate", str(model), "--write"]) == 2
    assert "is a directory" in capsys.readouterr().err
    assert model.read_text() == SIM_WORLD.read_text()


@pytest.mark.skipif(not hasattr(os, "symlink"), reason="needs symbolic links")
def test_a_symlinked_model_is_rewritten_where_it_lives_and_stays_a_link(tmp_path):
    real = tmp_path / "real" / "robot.sdf"
    real.parent.mkdir()
    real.write_text(SIM_WORLD.read_text())
    link = tmp_path / "robot.sdf"
    link.symlink_to(real)
    assert main(["migrate", str(link), "--write"]) == 0
    assert link.is_symlink() and DIFF_DRIVE in real.read_text()
    assert (tmp_path / "robot.bridge.yaml").is_file()


@pytest.mark.skipif(not hasattr(os, "geteuid") or os.geteuid() == 0, reason="permissions do not bind root")
def test_a_read_only_directory_is_a_clean_refusal(tmp_path, capsys):
    model = tmp_path / "robot.sdf"
    model.write_text(SIM_WORLD.read_text())
    tmp_path.chmod(stat.S_IRUSR | stat.S_IXUSR)
    try:
        assert main(["migrate", str(model), "--write"]) == 3
    finally:
        tmp_path.chmod(stat.S_IRWXU)
    assert "Nothing was changed" in capsys.readouterr().err
    assert model.read_text() == SIM_WORLD.read_text()
    assert sorted(p.name for p in tmp_path.iterdir()) == ["robot.sdf"]


def test_a_failure_while_writing_the_second_file_leaves_no_half_result(tmp_path, capsys, monkeypatch):
    from classic2gz import cli

    model = tmp_path / "robot.sdf"
    model.write_text(SIM_WORLD.read_text())
    real_stage = cli._stage

    def failing_stage(path, text):
        if path.name == "robot.sdf":
            raise OSError(28, "No space left on device", str(path))
        return real_stage(path, text)

    monkeypatch.setattr(cli, "_stage", failing_stage)
    assert main(["migrate", str(model), "--write"]) == 3
    assert "Nothing was changed" in capsys.readouterr().err
    assert sorted(p.name for p in tmp_path.iterdir()) == ["robot.sdf"]  # no bridge file, no temporary file


# The engine: formatting must not matter ------------------------------------------------------------
_DD = [("update_rate", ["30", "0"]), ("num_wheel_pairs", ["2"]), ("left_joint", ["l"]), ("left_joint", ["l2"]),
       ("right_joint", ["r"]), ("wheel_separation", ["0.16", "0.3"]), ("wheel_separation", ["0.4"]),
       ("wheel_diameter", ["0.066", "1"]), ("max_wheel_torque", ["20"]), ("max_wheel_acceleration", ["1.0", "0"]),
       ("command_topic", ["cmd_vel", "other"]), ("publish_odom", ["true", "false"]), ("publish_odom_tf", ["true", "0"]),
       ("publish_wheel_tf", ["true"]), ("odometry_frame", ["odom_x"]), ("robot_base_frame", ["base_link"]),
       ("odometry_source", ["0", "1"]), ("covariance_x", ["0.0001"]), ("topic", ["stale"]), ("unknown_thing", ["x"])]
_JS = [("update_rate", ["30"]), ("joint_name", ["a"]), ("joint_name", ["b"]), ("topic", ["stale"])]
_ROS = [("namespace", ["/tb3", "tb3", ""]), ("remapping", ["cmd_vel:=cmd_nav", "/tf:=tf", "joint_states:=js"]),
        ("argument", ["odom:=o2", "~/x:=y"])]


def _render(rng, library, parameters_, ros, plain):
    newline = "\n" if plain or rng.random() < 0.7 else "\r\n"
    indent = "  " if plain else rng.choice(["  ", "    ", "\t", ""])
    quote = '"' if plain or rng.random() < 0.7 else "'"
    attributes = [f"name={quote}plug{quote}", f"filename={quote}{library}{quote}"]
    if not plain and rng.random() < 0.3:
        attributes.reverse()

    def element(tag, value):
        if value == "" and not plain and rng.random() < 0.5:
            return f"<{tag}/>"
        pad = "" if plain else rng.choice(["", "", " "])
        return f"<{tag}>{pad}{value}{pad}</{tag}>"

    body = [element(tag, value) for tag, value in parameters_]
    one_line = not plain and rng.random() < 0.15
    if ros is not None:
        if one_line or (not plain and rng.random() < 0.3):
            block = "<ros>" + "".join(element(tag, value) for tag, value in ros) + "</ros>"
        else:
            block = "<ros>" + newline + "".join(f"{indent * 4}{element(t, v)}{newline}" for t, v in ros) + f"{indent * 3}</ros>"
        body.insert(0 if plain else rng.randrange(len(body) + 1), block)
    if not plain:
        for _ in range(rng.randrange(3)):
            body.insert(rng.randrange(len(body) + 1), "<!-- <namespace>/commented</namespace> -->")
    head = f"<plugin {attributes[0]} {attributes[1]}"
    if not body and not plain and rng.random() < 0.5:
        plugin = head + "/>"
    elif one_line:
        plugin = head + ">" + "".join(body) + "</plugin>"
    else:
        plugin = head + ">" + newline + "".join(
            f"{newline if not plain and rng.random() < 0.15 else ''}{indent * 3}{line}{'' if plain else rng.choice(['', ' ', chr(9)])}{newline}"
            for line in body) + f"{indent * 2}</plugin>"
    before = f"<?xml version='1.0'?>{newline}<!-- top -->{newline}<robot name='r'>{newline}{indent}<gazebo>{newline}{indent * 2}"
    after = f"{newline}{indent}</gazebo>{newline}{indent}<link name='a'/>{newline}</robot>{newline}<!-- tail -->{newline}"
    return before, plugin, after


def _meaning(text):
    plugin = xmlio.parse_text(text).find(".//plugin")
    by_tag: dict[str, list[str]] = {}
    for child in plugin:
        if isinstance(child.tag, str):
            by_tag.setdefault(child.tag, []).append(xmlio.text_of(child))  # order matters among same-named elements only
    return plugin.get("name"), plugin.get("filename"), sorted(by_tag.items())


def test_the_same_plugin_formatted_differently_migrates_to_the_same_meaning():
    """1,500 random layouts. For each: same parameters, notes and bridge entries as the plain layout;
    not one character changed outside the plugin; line endings kept; a second run changes nothing."""
    rng = random.Random(20261114)
    for _ in range(1500):
        library, pool = rng.choice([("libgazebo_ros_diff_drive.so", _DD), ("libgazebo_ros_joint_state_publisher.so", _JS)])
        chosen = [(tag, rng.choice(values)) for tag, values in pool if rng.random() < 0.5]
        rng.shuffle(chosen)
        ros = [(tag, rng.choice(values)) for tag, values in _ROS if rng.random() < 0.4] if rng.random() < 0.6 else None
        expected = migrate_text("".join(_render(rng, library, chosen, ros, plain=True)))
        before, plugin, after = _render(rng, library, chosen, ros, plain=False)
        text = before + plugin + after
        result = migrate_text(text)
        assert result.migrated.startswith(before) and result.migrated.endswith(after), text
        assert _meaning(result.migrated) == _meaning(expected.migrated), text
        assert sorted((n.level, n.code) for n in result.notes) == sorted((n.level, n.code) for n in expected.notes), text
        assert [entry.key for entry in result.bridge] == [entry.key for entry in expected.bridge], text
        if "\r\n" in text:
            assert len(re.findall(r"(?<!\r)\n", result.migrated)) <= len(re.findall(r"(?<!\r)\n", text)), text
        else:
            assert "\r" not in result.migrated, text
        assert not migrate_text(result.migrated).changed, text


def test_a_change_outside_the_plugin_that_xml_comparison_cannot_see_is_still_refused(monkeypatch):
    """Quote style is invisible to canonical XML; the character-exact check exists for changes like this."""
    import classic2gz.migrate as engine
    from classic2gz.migrate import MigrationRefused

    tidy = engine._tidy
    monkeypatch.setattr(engine, "_tidy", lambda text, rewritten: tidy(text, rewritten).replace('name="r"', "name='r'"))
    with pytest.raises(MigrationRefused, match="text outside the rewritten elements changed"):
        migrate_text(diff_drive(""))


def test_if_the_last_step_fails_it_is_the_model_that_is_still_classic(tmp_path, capsys, monkeypatch):
    """The bridge file is put in place first, so a failure can never leave a migrated model without one."""
    from classic2gz import cli

    model = tmp_path / "robot.sdf"
    model.write_text(SIM_WORLD.read_text())
    real_replace = os.replace

    def failing_replace(source, destination):
        if Path(destination).name == "robot.sdf":
            raise OSError(5, "Input/output error", str(destination))
        return real_replace(source, destination)

    monkeypatch.setattr(cli.os, "replace", failing_replace)
    assert main(["migrate", str(model), "--write"]) == 3
    error = capsys.readouterr().err
    assert "robot.bridge.yaml had already been written" in error
    assert model.read_text() == SIM_WORLD.read_text()
    assert sorted(p.name for p in tmp_path.iterdir()) == ["robot.bridge.yaml", "robot.sdf"]
    monkeypatch.undo()
    assert main(["migrate", str(model), "--write"]) == 0  # the next run completes without --force


def test_scan_reports_a_namespace_that_classic_applied_at_spawn_time(tree):
    """`spawn_entity.py -robot_namespace ns` renamed the plugins' topics without a trace in the model file."""
    root = tree({"launch/spawn.launch.py":
                 "Node(package='gazebo_ros', executable='spawn_entity.py',\n"
                 "     arguments=['-entity', name, '-robot_namespace', namespace])\n"})
    finding = next(f for f in scan_path(root).items if f.code == "launch.robot_namespace_argument")
    assert finding.label.value == "assisted" and finding.line == 2 and "<ros><namespace>" in finding.action

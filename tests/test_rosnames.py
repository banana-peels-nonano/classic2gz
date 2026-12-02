"""Topic names must come out as the Classic plugin's ROS node resolved them.

The expected values in fixtures/rcl_names.json were not written by hand: they were recorded from rcl
itself by tests/sim/ros_names_oracle.py. Where ROS is installed, the last test asks rcl again, live.
"""

import json
import os
import random
import subprocess
import sys
from pathlib import Path

import pytest

from classic2gz.rosnames import NodeNames, wildcard_rule

HERE = Path(__file__).parent
RECORDED = json.loads((HERE / "fixtures" / "rcl_names.json").read_text())["cases"]
ORACLE = HERE / "sim" / "ros_names_oracle.py"


def fully_qualified(case: dict) -> dict:
    names = NodeNames.build(case["node"], case["namespace"], case["arguments"], case["remappings"])
    return {topic: "/" + names.resolve(topic).lstrip("/") for topic in case["topics"]}


@pytest.mark.parametrize("case", RECORDED, ids=lambda c: f"{c['namespace']!r} {c['arguments']} {c['remappings']}")
def test_resolution_matches_what_rcl_recorded(case):
    assert "error" not in case["resolved"]
    assert fully_qualified(case) == case["resolved"]


def test_the_recorded_table_covers_the_forms_that_were_once_wrong():
    """Each of these was resolved incorrectly before the audit of November 2026."""
    by_key = {(c["namespace"], tuple(c["arguments"]), tuple(c["remappings"])): c["resolved"] for c in RECORDED}
    assert by_key[("", (), ("~/cmd_vel:=cmd_nav",))]["cmd_vel"] == "/cmd_vel"  # a private rule does not match
    assert by_key[("/tb3", (), ("/cmd_vel:=cmd_nav",))]["cmd_vel"] == "/tb3/cmd_vel"  # nor an absolute one here
    assert by_key[("", (), ("cmd_vel:=~/priv",))]["cmd_vel"] == "/dd/priv"  # ~ expands to the node's name
    assert by_key[("", ("cmd_vel:=bare",), ())]["cmd_vel"] == "/bare"  # <argument> rules do apply
    assert by_key[("/tb3", (), ("tf:=tf2",))]["/tf"] == "/tf"  # a relative rule cannot reach /tf from a namespace


def test_a_relative_name_in_the_root_namespace_stays_relative():
    names = NodeNames.build("dd", None, [], ["odom:=odom_raw", "cmd_vel:=/fixed"])
    assert names.resolve("odom") == "odom_raw"  # the bridge can still be namespaced from a launch file
    assert names.resolve("joint_states") == "joint_states"
    assert names.resolve("cmd_vel") == "/fixed"  # what the author wrote as absolute stays absolute
    assert names.resolve("/tf") == "/tf"


def test_a_namespace_expression_is_kept_as_text_without_an_added_slash():
    names = NodeNames.build("dd", "$(arg ns)", [], ["cmd_vel:=cmd_nav"])
    # "$(arg ns)/x" is valid for "", "tb3" and "/tb3" alike; "/$(arg ns)/x" would double the slash for two of them.
    assert names.resolve("cmd_vel") == "$(arg ns)/cmd_nav"
    assert names.resolve("odom") == "$(arg ns)/odom"
    assert names.resolve("/tf") == "/tf"


def test_rules_that_never_matched_are_reported_as_unused():
    names = NodeNames.build("js", "", [], ["~/out:=joint_states", "joint_states:=js2"])
    assert names.resolve("joint_states") == "js2"
    assert [rule.text for rule in names.unused_rules()] == ["~/out:=joint_states"]


def test_what_is_not_a_rule_is_reported_not_guessed():
    names = NodeNames.build("dd", "", ["stray", "--ros-args", "-p", "use_sim_time:=true"], ["no_separator", "odom:=~"])
    assert names.not_understood == ["stray", "no_separator", "odom:=~"]
    assert names.resolve("odom") == "odom" and names.rules == []  # the parameter was not taken for a remapping


def test_wildcard_rules_are_detected():
    assert wildcard_rule([], ["/**/cmd_vel:=x"]) == "/**/cmd_vel:=x"
    assert wildcard_rule(["*:=\\1"], []) == "*:=\\1"
    assert wildcard_rule(["--ros-args"], ["cmd_vel:=a"]) is None


def _random_cases(count: int, seed: int) -> list[dict]:
    rng = random.Random(seed)
    left = ["cmd_vel", "/cmd_vel", "~/cmd_vel", "odom", "/odom", "tf", "/tf", "~/out", "out", "joint_states",
            "/tb3/cmd_vel", "dd/out", "/dd/out", "/tb3/dd/out", "~", "rostopic://cmd_vel", "rosservice://cmd_vel",
            "dd:cmd_vel", "zz:odom", "dd:~/out"]
    right = ["a", "/a", "~/a", "a/b", "/a/b", "cmd_vel", "/tf", "tf", "~"]
    special = ["__ns:=/over", "__ns:=/x/y", "__node:=nn", "__name:=mm"]

    def rule() -> str:
        return f"{rng.choice(left)}:={rng.choice(right)}"

    cases = []
    for _ in range(count):
        arguments: list[str] = []
        for _ in range(rng.randrange(3)):
            arguments += rng.choice([[rule()], ["--ros-args", "-r", rule()], ["--ros-args", "-p", "use_sim_time:=true"],
                                     ["--ros-args", "--remap", rule(), "--", rule()], [rng.choice(special)],
                                     ["--ros-args", "--log-level", "debug", "-r", rule()]])
        remappings = [rule() if rng.random() < 0.85 else rng.choice(special) for _ in range(rng.randrange(4))]
        cases.append({"node": "dd", "namespace": rng.choice(["", "/", "/tb3", "tb3", "/a/b"]), "arguments": arguments,
                      "remappings": remappings, "topics": ["cmd_vel", "odom", "/tf", "joint_states", "~/out"]})
    return cases


def test_resolution_matches_a_live_rcl_on_random_cases():
    """Runs only where ROS 2 is installed and sourced; in a subprocess, so a broken ROS cannot break pytest."""
    cases = _random_cases(400, seed=20261114)
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE="OFF", ROS_LOG_DIR=os.environ.get("ROS_LOG_DIR", "/tmp"))
    # rclpy is built for the system Python and needs its packages (PyYAML, numpy); the interpreter of a
    # virtual environment usually lacks them. So the system interpreters are tried as well.
    interpreters = [sys.executable, "/usr/bin/python3", "/usr/bin/python3.12", "/usr/bin/python3.10"]
    answers = None
    for interpreter in interpreters:
        try:
            done = subprocess.run([interpreter, str(ORACLE)], input=json.dumps(cases), capture_output=True, text=True,
                                  timeout=120, env=env, check=False)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if done.returncode == 0:
            answers = json.loads(done.stdout)
            break
    if answers is None:
        pytest.skip("rclpy is not available here; the recorded table above still applies")
    compared = 0
    for case, answer in zip(cases, answers, strict=True):
        if "error" in answer:
            continue  # rcl refused to build a node from these arguments; Classic would not have started either
        assert fully_qualified(case) == answer, case
        compared += 1
    assert compared > 200

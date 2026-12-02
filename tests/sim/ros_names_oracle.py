"""Ask rcl itself how a gazebo_ros plugin node resolves topic names. Needs a sourced ROS 2.

classic2gz reimplements this resolution in src/classic2gz/rosnames.py, because a Classic plugin's
topics were named by a ROS node that no longer exists after migration. This script is the reference
it is checked against.

Input (stdin):  JSON list of {"node", "namespace", "arguments": [...], "remappings": [...], "topics": [...]}
Output:         JSON list of {topic: fully qualified name}, or {"error": ...} where rcl rejects the case

The node is built the way gazebo_ros::Node::Get builds it (gazebo_ros_pkgs, branch ros2, commit
5946757, gazebo_ros/src/node.cpp): <argument> values verbatim, then "--ros-args -r RULE" for each
<remapping>; an empty namespace becomes "/", and a missing leading slash is added.

Regenerate the recorded table with:
    python3 tests/sim/ros_names_oracle.py --record > tests/fixtures/rcl_names.json
"""

import json
import sys


def recorded_cases() -> list[dict]:
    topics = ["cmd_vel", "odom", "/tf", "joint_states", "~/out"]
    rules = [[], ["cmd_vel:=cmd_nav"], ["/cmd_vel:=cmd_nav"], ["~/cmd_vel:=cmd_nav"], ["cmd_vel:=/abs"],
             ["cmd_vel:=~/priv"], ["/tf:=tf"], ["tf:=tf2"], ["dd:cmd_vel:=mine"], ["other:cmd_vel:=theirs"],
             ["cmd_vel:=a", "cmd_vel:=b"], ["__ns:=/over"], ["__node:=renamed", "cmd_vel:=~/c"],
             ["dd:cmd_vel:=mine", "__node:=renamed"], ["~/out:=scan"], ["rostopic://odom:=o2"],
             ["rosservice://odom:=o3"]]
    cases = [{"node": "dd", "namespace": namespace, "arguments": [], "remappings": remappings, "topics": topics}
             for namespace in ("", "/", "/tb3", "tb3", "/a/b") for remappings in rules]
    for arguments in (["cmd_vel:=bare"], ["--ros-args", "-r", "cmd_vel:=flagged"],
                      ["--ros-args", "--remap", "odom:=o2", "-p", "cmd_vel:=1"], ["-r", "cmd_vel:=noflag"],
                      ["--ros-args", "-r", "cmd_vel:=x", "--", "odom:=y"], ["--ros-args", "--log-level", "debug"]):
        cases.append({"node": "dd", "namespace": "", "arguments": arguments, "remappings": [], "topics": topics})
    cases.append({"node": "dd", "namespace": "/tb3", "arguments": ["cmd_vel:=first"],
                  "remappings": ["cmd_vel:=second"], "topics": topics})
    return cases


def resolve(cases: list[dict]) -> list[dict]:
    import rclpy
    from rclpy.node import Node

    rclpy.init()
    answers = []
    for case in cases:
        arguments = list(case.get("arguments", []))
        if case.get("remappings"):
            arguments.append("--ros-args")
            for rule in case["remappings"]:
                arguments += ["-r", rule]
        namespace = case.get("namespace") or "/"
        if not namespace.startswith("/"):
            namespace = "/" + namespace
        try:
            node = Node(case["node"], namespace=namespace, cli_args=arguments, use_global_arguments=False)
            answers.append({topic: node.resolve_topic_name(topic) for topic in case["topics"]})
            node.destroy_node()
        except Exception as exc:  # noqa: BLE001 - rcl rejects some rules outright, with several exception types
            answers.append({"error": type(exc).__name__})
    rclpy.shutdown()
    return answers


if __name__ == "__main__":
    if "--record" in sys.argv:
        cases = recorded_cases()
        import os
        json.dump({"source": f"rcl through rclpy, ROS 2 {os.environ.get('ROS_DISTRO', '(distribution not set)')}",
                   "cases": [dict(case, resolved=answer) for case, answer in zip(cases, resolve(cases))]},
                  sys.stdout, indent=1)
        sys.stdout.write("\n")
    else:
        json.dump(resolve(json.load(sys.stdin)), sys.stdout)

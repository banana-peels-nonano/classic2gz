"""Topic names as a Gazebo Classic plugin's ROS node resolved them.

A gazebo_ros plugin was a ROS node: named after the plugin, placed in the
namespace given by ``<ros><namespace>``, and started with the arguments from
``<ros><argument>`` followed by ``--ros-args -r RULE`` for every
``<ros><remapping>`` (gazebo_ros_pkgs, branch ros2, commit 5946757,
gazebo_ros/src/node.cpp, Node::Get). What a topic was finally called is
therefore decided by rcl's rules, and this module reproduces the part of them
that matters here:

* a name is first expanded: ``/x`` stays, ``x`` becomes ``<namespace>/x``,
  ``~/x`` becomes ``<namespace>/<node>/x``;
* a remapping rule applies only if its left side, expanded the same way,
  equals the expanded name. So ``~/cmd_vel:=x`` does not touch ``cmd_vel``,
  and ``/cmd_vel:=x`` touches it only in the root namespace;
* the first rule that matches wins; its right side is expanded too;
* ``__ns:=`` and ``__node:=`` replace the namespace and the node's name;
* ``node:from:=to`` applies to the node of that name only.

tests/test_rosnames.py holds a table of answers recorded from rcl itself
(ROS 2 Jazzy), and tests/sim/ros_names_oracle.py recomputes it wherever ROS
is installed.

Wildcard rules (``*``, ``**``) are not modelled; ``wildcard_rule`` finds
them so that the caller can decline to rewrite the plugin.
"""

from __future__ import annotations

from dataclasses import dataclass, field

# rcl flags that take a value. The value must not be mistaken for a remapping rule.
_FLAGS_WITH_VALUE = {"-p", "--param", "--params-file", "--log-level", "--log-config-file", "-e", "--enclave"}
_REMAP_FLAGS = {"-r", "--remap"}


def has_substitution(value: str) -> bool:
    return "${" in value or "$(" in value


@dataclass
class Rule:
    match: str
    replacement: str
    text: str  # as written, for messages
    used: bool = False


@dataclass
class NodeNames:
    """The naming context of one plugin node."""

    node: str = ""
    namespace: str = "/"  # "/" or "/a/b"; when it is a xacro expression, the text as written
    rules: list[Rule] = field(default_factory=list)
    not_understood: list[str] = field(default_factory=list)  # arguments that are neither flags nor rules

    @classmethod
    def build(cls, node: str, namespace: str | None, arguments: list[str], remappings: list[str]) -> NodeNames:
        names = cls(node=node, namespace=_namespace(namespace))
        candidates: list[str] = []
        in_ros_args = False
        skip_next = False
        for argument in (a.strip() for a in arguments):
            if skip_next:
                skip_next = False
            elif argument == "--ros-args":
                in_ros_args = True
            elif argument == "--":
                in_ros_args = False
            elif in_ros_args and argument in _FLAGS_WITH_VALUE:
                skip_next = True
            elif argument in _REMAP_FLAGS:
                continue  # the rule follows as its own argument
            elif ":=" in argument:
                # Inside --ros-args this follows -r. Outside, rcl still reads a bare rule
                # (deprecated form; rcl, branch humble, commit b50489a, src/rcl/arguments.c).
                candidates.append(argument)
            elif argument and not argument.startswith("-"):
                names.not_understood.append(argument)
        candidates.extend(r.strip() for r in remappings if ":=" in r)
        names.not_understood.extend(r.strip() for r in remappings if ":=" not in r and r.strip())

        parsed: list[tuple[str | None, str, str, str]] = []  # (node prefix, match, replacement, text)
        for text in candidates:
            match, replacement = (part.strip() for part in text.split(":=", 1))
            if match.startswith("rosservice://"):
                continue  # services only
            match = match.removeprefix("rostopic://")
            prefix = None
            if ":" in match:  # node:from:=to
                prefix, match = match.split(":", 1)
            if not match or not replacement or replacement == "~":
                names.not_understood.append(text)  # rcl rejects these; the rule never applied
                continue
            parsed.append((prefix, match, replacement, text))

        # The node's own name and namespace are settled first: a rule addressed to one node
        # ("node:from:=to") is compared with the name the node ends up with.
        for prefix, match, replacement, text in parsed:
            if prefix is not None:
                continue
            if match == "__ns" and not any(r.match == "__ns" for r in names.rules):
                names.namespace = _namespace(replacement)
                names.rules.append(Rule("__ns", replacement, text, used=True))
            elif match in ("__node", "__name") and not any(r.match == "__node" for r in names.rules):
                names.node = replacement
                names.rules.append(Rule("__node", replacement, text, used=True))
        for prefix, match, replacement, text in parsed:
            if match in ("__ns", "__node", "__name") or (prefix is not None and prefix != names.node):
                continue
            names.rules.append(Rule(match, replacement, text))
        return names

    # Expansion ---------------------------------------------------------------
    @property
    def namespace_is_expression(self) -> bool:
        return has_substitution(self.namespace)

    @property
    def in_root(self) -> bool:
        return self.namespace == "/"

    def expand(self, name: str) -> str:
        """The fully qualified form of a name, as rcl_expand_topic_name computes it."""
        name = name.strip()
        if name.startswith("/"):
            return name
        if self.namespace_is_expression:
            # The value is unknown. "<expression>/name" stays valid whether it turns out to be
            # "", "ns" or "/ns"; a leading slash added here would double up for "" and "/ns".
            prefix = self.namespace.rstrip("/")
        else:
            prefix = "" if self.in_root else self.namespace
        if name == "~":
            return f"{prefix}/{self.node}"
        if name.startswith("~/"):
            return f"{prefix}/{self.node}/{name[2:]}"
        return f"{prefix}/{name}"

    def resolve(self, name: str) -> str:
        """The name to write down for a topic the plugin created as ``name``.

        Fully qualified, except in one case: a relative name in the root
        namespace stays relative. Gazebo treats ``cmd_vel`` and ``/cmd_vel``
        alike, and in the bridge file a relative ROS name lets the whole
        bridge be put in a namespace from a launch file.
        """
        expanded = self.expand(name)
        written_absolute = name.strip().startswith("/")
        for rule in self.rules:
            if rule.match in ("__ns", "__node"):
                continue
            if self.expand(rule.match) == expanded:
                rule.used = True
                expanded = self.expand(rule.replacement)
                written_absolute = rule.replacement.startswith("/")
                break
        if self.in_root and not written_absolute and expanded.startswith("/"):
            return expanded[1:]
        return expanded

    def unused_rules(self) -> list[Rule]:
        return [rule for rule in self.rules if not rule.used]


def wildcard_rule(arguments: list[str], remappings: list[str]) -> str | None:
    """The first remapping rule that uses wildcards or back-references, which are not modelled."""
    for text in [*arguments, *remappings]:
        if ":=" in text and ("*" in text or "\\" in text):
            return text.strip()
    return None


def _namespace(text: str | None) -> str:
    """As gazebo_ros does it: empty means the root, and a missing leading slash is added."""
    text = (text or "").strip()
    if has_substitution(text):
        return text
    text = "/" + text.strip("/")
    return text

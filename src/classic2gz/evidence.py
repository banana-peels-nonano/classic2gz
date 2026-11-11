"""Source-level evidence about which Gazebo a custom plugin is built for.

A ``<plugin filename="libfoo.so">`` element does not say which simulator it
targets, and nothing about its spelling is reliable. What is reliable is the
plugin's own source, when it is inside the scanned tree: the two simulators
use different headers and different registration macros.

This module only gathers that evidence. The decision is made in ``scan.py``.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

CLASSIC = "classic"
MODERN = "modern"

# Gazebo Classic: GZ_REGISTER_MODEL_PLUGIN(Class) and friends, headers under <gazebo/...>.
_CLASSIC_MARKERS = (
    re.compile(r"\bGZ_REGISTER_(?:MODEL|WORLD|SENSOR|SYSTEM|VISUAL|GUI)_PLUGIN\s*\("),
    re.compile(r"#\s*include\s*[<\"]gazebo/"),
)
# New Gazebo and Ignition: GZ_ADD_PLUGIN(ns::Class, ...), headers under <gz/sim/...> or <ignition/gazebo/...>.
_MODERN_REGISTRATION = re.compile(r"\b(?:GZ|IGNITION)_ADD_PLUGIN\s*\(\s*([A-Za-z_][\w:]*)")
_MODERN_ALIAS = re.compile(r"\b(?:GZ|IGNITION)_ADD_PLUGIN_ALIAS\s*\(\s*[\w:]+\s*,\s*\"([^\"]+)\"")
_MODERN_MARKERS = (
    _MODERN_REGISTRATION,
    re.compile(r"#\s*include\s*[<\"](?:gz/(?:sim|plugin)|ignition/(?:gazebo|plugin))\b"),
)
_LOCAL_INCLUDE = re.compile(r"#\s*include\s*[<\"]([^<>\"]+)[>\"]")
_ADD_LIBRARY = re.compile(r"\badd_library\s*\(\s*([A-Za-z0-9_.+\-]+)\s+([^)]*)\)", re.IGNORECASE)
_SOURCE_TOKEN = re.compile(r"[^\s\"()]+\.(?:cpp|cc|cxx|c)\b", re.IGNORECASE)


@dataclass(frozen=True)
class Basis:
    """One piece of evidence: which simulator, and the file and line that show it."""

    flavour: str
    path: str
    line: int

    def describe(self) -> str:
        which = "Gazebo Classic" if self.flavour == CLASSIC else "new Gazebo"
        return f"{self.path}:{self.line} uses the {which} plugin API"


@dataclass
class SourceIndex:
    file_evidence: dict[Path, list[Basis]] = field(default_factory=dict)  # per C++ file
    includes: dict[Path, list[str]] = field(default_factory=dict)  # per C++ file: what it #includes
    modern_classes: dict[str, Basis] = field(default_factory=dict)  # registered class or alias -> where
    targets: dict[str, list[Path]] = field(default_factory=dict)  # CMake library target -> its sources

    def for_plugin(self, library_key: str, name: str) -> list[Basis]:
        """All evidence for a plugin element; may be empty, may disagree."""
        found: list[Basis] = []
        for source in self.targets.get(library_key, ()):
            for path in self._with_headers(source):
                found.extend(self.file_evidence.get(path, ()))
        registered = self.modern_classes.get(name.strip().removeprefix("::"))
        if registered is not None:
            found.append(registered)
        return found

    def _with_headers(self, source: Path) -> list[Path]:
        """The source plus every header of the scanned tree it includes, directly or not.

        The registration macro is often in a header. An include such as
        "my_pkg/thing.hpp" is matched to any scanned file whose path ends with it.
        """
        seen: list[Path] = []
        pending = [source]
        while pending:
            current = pending.pop()
            if current in seen:
                continue
            seen.append(current)
            for include in self.includes.get(current, ()):
                suffix = "/" + include.lstrip("./")
                pending.extend(path for path in self.includes if path.as_posix().endswith(suffix))
        return seen


def add_cpp(index: SourceIndex, path: Path, rel: str, text: str) -> None:
    # Blank out comment lines but keep the line count, so reported line numbers stay right.
    lines = ["" if line.lstrip().startswith(("//", "*", "/*")) else line for line in text.splitlines()]
    code = "\n".join(lines)

    def line_of(match: re.Match) -> int:
        return code.count("\n", 0, match.start()) + 1

    # Registrations are matched on the whole text: the macro and its class are often on separate lines.
    for match in _MODERN_REGISTRATION.finditer(code):
        index.modern_classes.setdefault(match.group(1).removeprefix("::"), Basis(MODERN, rel, line_of(match)))
    for match in _MODERN_ALIAS.finditer(code):
        index.modern_classes.setdefault(match.group(1), Basis(MODERN, rel, line_of(match)))

    index.includes[path.resolve()] = _LOCAL_INCLUDE.findall(code)

    evidence: list[Basis] = []
    for flavour, markers in ((CLASSIC, _CLASSIC_MARKERS), (MODERN, _MODERN_MARKERS)):
        matches = [m for m in (marker.search(code) for marker in markers) if m]
        if matches:
            evidence.append(Basis(flavour, rel, min(line_of(m) for m in matches)))
    if evidence:
        index.file_evidence[path.resolve()] = evidence


def add_cmake(index: SourceIndex, path: Path, text: str) -> None:
    uncommented = "\n".join(line.split("#", 1)[0] for line in text.splitlines())
    for target, body in _ADD_LIBRARY.findall(uncommented):
        sources = [(path.parent / token).resolve() for token in _SOURCE_TOKEN.findall(body) if "$" not in token]
        if sources:
            index.targets.setdefault(target, []).extend(sources)

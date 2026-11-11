"""Find every Gazebo Classic usage under a path. Read-only."""

from __future__ import annotations

import os
from pathlib import Path

from lxml import etree

from classic2gz import knowledge as kb
from classic2gz import xmlio
from classic2gz.findings import Effort, Finding, ScanResult

MODEL_SUFFIXES = (".urdf", ".xacro", ".sdf", ".world", ".gazebo")
CPP_SUFFIXES = (".cpp", ".cc", ".cxx", ".hpp", ".hh", ".h")
LAUNCH_ENDINGS = (".launch.py", ".launch.xml", ".launch.yaml", ".launch.yml", ".launch")
SKIP_DIRS = frozenset(
    {".git", ".hg", ".svn", "build", "install", "log", "__pycache__", ".venv", "venv", "node_modules"}
)


def scan_path(root: Path, ignore: tuple[str, ...] = ()) -> ScanResult:
    """Scan a file or a directory tree. Raises FileNotFoundError if ``root`` is missing.

    ``ignore`` drops findings whose code equals an entry or sits below it:
    "plugin.diff_drive" also drops "plugin.diff_drive.max_wheel_torque".
    """
    root = Path(root)
    if not root.exists():
        raise FileNotFoundError(root)
    result = ScanResult(root=str(root))
    base = root if root.is_dir() else root.parent
    for path in _candidate_files(root):
        scanner = _scanner_for(path)
        if scanner is None:
            continue
        rel = path.relative_to(base).as_posix()
        result.files_scanned += 1
        try:
            result.findings.extend(scanner(path, rel))
        except etree.XMLSyntaxError as exc:
            result.skipped.append((rel, f"not well-formed XML: {exc.msg}"))
        except (OSError, UnicodeDecodeError) as exc:
            result.skipped.append((rel, f"unreadable: {exc}"))
    if ignore:
        result.findings = [f for f in result.findings if not _ignored(f.code, ignore)]
    result.findings.sort(key=lambda f: (f.path, f.line, f.code))
    return result


def _ignored(code: str, ignore: tuple[str, ...]) -> bool:
    return any(code == entry or code.startswith(entry + ".") for entry in ignore)


def _candidate_files(root: Path):
    if root.is_file():
        yield root
        return
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
        for name in sorted(filenames):
            yield Path(dirpath) / name


def _scanner_for(path: Path):
    name = path.name
    if name == "package.xml":
        return _scan_package_xml
    if name == "CMakeLists.txt":
        return lambda p, rel: _scan_lines(p, rel, kb.CMAKE_RULES, comment="#")
    if name.endswith(LAUNCH_ENDINGS) or (path.suffix == ".py" and path.parent.name == "launch"):
        return lambda p, rel: _scan_lines(p, rel, kb.LAUNCH_RULES, comment="#")
    if path.suffix in MODEL_SUFFIXES:
        return _scan_model
    if path.suffix in CPP_SUFFIXES:
        return lambda p, rel: _scan_lines(p, rel, kb.CPP_RULES, comment="//", once_per_file=True)
    return None


# Model files: URDF, xacro, SDF, world --------------------------------------
def _scan_model(path: Path, rel: str) -> list[Finding]:
    root = xmlio.parse(path).getroot()
    findings: list[Finding] = []
    ray_sensors_with_plugin = set()

    for plugin in xmlio.elements(root, "plugin"):
        filename = plugin.get("filename")
        line = plugin.sourceline or 0
        if filename is None:
            findings.extend(_hardware_plugin(plugin, rel))
            continue
        name = plugin.get("name", "")
        if "${" in filename or "$(" in filename:
            findings.append(
                Finding(rel, line, "plugin.dynamic", Effort.MANUAL, f"plugin filename is computed: {filename}",
                        "classic2gz does not evaluate xacro; check this plugin by hand")
            )
            continue
        key = kb.plugin_key(filename)
        rule = kb.PLUGINS.get(key)
        if rule is not None:
            sensor = _enclosing(plugin, "sensor")
            sensor_type = sensor.get("type", "") if sensor is not None else ""
            if key == "gazebo_ros_camera" and sensor_type != "camera":
                # The official guide only covers plain cameras. Do not promise more.
                findings.append(
                    Finding(rel, line, rule.code, Effort.ASSISTED, f"{filename} on <sensor type=\"{sensor_type}\">",
                            "only type=\"camera\" sensors are automated; depth, multi and wide-angle cameras "
                            "need a different sensor type and bridge entries, see the feature comparison",
                            kb.COMPARISON)
                )
                continue
            findings.append(Finding(rel, line, rule.code, rule.effort, filename, rule.action, rule.doc))
            findings.extend(_plugin_details(plugin, rule, rel))
            if key == "gazebo_ros_ray_sensor":
                ray_sensors_with_plugin.add(_enclosing(plugin, "sensor"))
        elif key.startswith("gazebo_"):
            findings.append(
                Finding(rel, line, "plugin.unmapped", Effort.MANUAL, filename,
                        "classic2gz has no mapping for this Gazebo Classic plugin; check the feature comparison",
                        kb.COMPARISON)
            )
        elif not kb.is_modern_plugin(filename, name):
            findings.append(
                Finding(rel, line, "plugin.custom", Effort.MANUAL, filename,
                        "custom plugin; if it was built against Gazebo Classic it must be ported",
                        kb.PLUGIN_PORTING)
            )

    for sensor in xmlio.elements(root, "sensor"):
        info = kb.SENSOR_TYPES.get(sensor.get("type", ""))
        if info and sensor not in ray_sensors_with_plugin:
            effort, action, doc = info
            findings.append(
                Finding(rel, sensor.sourceline or 0, f"sensor.{sensor.get('type')}", effort,
                        f"<sensor type=\"{sensor.get('type')}\">", action, doc)
            )

    findings.extend(_material_scripts(root, rel))
    return findings


def _plugin_details(plugin, rule: kb.PluginRule, rel: str) -> list[Finding]:
    out = []
    for lossy in rule.lossy:
        for child in plugin.iterfind(lossy.tag):
            value = xmlio.text_of(child)
            if lossy.applies(value):
                out.append(
                    Finding(rel, child.sourceline or 0, f"{rule.code}.{lossy.tag}", Effort.ASSISTED,
                            f"<{lossy.tag}>{value}</{lossy.tag}>", lossy.note, rule.doc)
                )
    namespace = plugin.find("ros/namespace")
    if namespace is not None and xmlio.text_of(namespace):
        out.append(
            Finding(rel, namespace.sourceline or 0, f"{rule.code}.namespace", Effort.ASSISTED,
                    f"<namespace>{xmlio.text_of(namespace)}</namespace>",
                    "the new plugins take no ROS namespace; apply it to the ros_gz_bridge node or topic names",
                    kb.GUIDE)
        )
    return out


def _hardware_plugin(plugin, rel: str) -> list[Finding]:
    value = xmlio.text_of(plugin)
    replacement = kb.HARDWARE_PLUGINS.get(value)
    if replacement is None:
        return []
    return [
        Finding(rel, plugin.sourceline or 0, "ros2_control.hardware", Effort.ASSISTED, value,
                f"replace with {replacement}", kb.GZ_ROS2_CONTROL)
    ]


def _material_scripts(root, rel: str) -> list[Finding]:
    """One finding per file: Gazebo/<Name> script materials, as used in URDF <gazebo> and SDF."""
    hits = []
    for tag in ("material", "name"):
        for element in xmlio.elements(root, tag):
            if tag == "name" and (element.getparent() is None or element.getparent().tag != "script"):
                continue
            if xmlio.text_of(element).startswith("Gazebo/"):
                hits.append(element)
    if not hits:
        return []
    first = min(hits, key=lambda e: e.sourceline or 0)
    names = sorted({xmlio.text_of(e) for e in hits})
    return [
        Finding(rel, first.sourceline or 0, "material.script", Effort.ASSISTED,
                f"{len(hits)} Gazebo/* script material(s): {', '.join(names)}",
                "Harmonic translates the stock Gazebo/* names only; check colours, "
                "and replace custom scripts with <ambient>/<diffuse> values",
                kb.MATERIALS)
    ]


def _enclosing(element, tag: str):
    parent = element.getparent()
    while parent is not None and parent.tag != tag:
        parent = parent.getparent()
    return parent


# package.xml ----------------------------------------------------------------
def _scan_package_xml(path: Path, rel: str) -> list[Finding]:
    root = xmlio.parse(path).getroot()
    findings = []
    for element in root.iter():
        if not isinstance(element.tag, str):
            continue
        if element.tag.endswith("depend"):
            info = kb.DEPENDENCIES.get(xmlio.text_of(element))
            if info:
                effort, action, doc = info
                findings.append(
                    Finding(rel, element.sourceline or 0, "package.dependency", effort,
                            f"<{element.tag}>{xmlio.text_of(element)}</{element.tag}>", action, doc)
                )
        elif element.tag == "gazebo_ros" and element.getparent() is not None and element.getparent().tag == "export":
            findings.append(
                Finding(rel, element.sourceline or 0, "package.export", Effort.ASSISTED,
                        "<export><gazebo_ros .../> path export",
                        "not read by the new Gazebo; set GZ_SIM_RESOURCE_PATH from a launch file instead",
                        kb.GUIDE)
            )
    return findings


# Line-oriented files ----------------------------------------------------------
def _scan_lines(path: Path, rel: str, rules, comment: str, once_per_file: bool = False) -> list[Finding]:
    findings = []
    seen = set()
    text = path.read_text(encoding="utf-8")
    for number, line in enumerate(text.splitlines(), start=1):
        if line.lstrip().startswith(comment):
            continue
        for rule in rules:
            if once_per_file and rule.code in seen:
                continue
            if rule.pattern.search(line):
                seen.add(rule.code)
                findings.append(Finding(rel, number, rule.code, rule.effort, rule.found, rule.action, rule.doc))
    return findings

"""Find every Gazebo Classic usage under a path. Read-only.

Three rules shape this module:

1. Decide from evidence, never from spelling. Where there is no evidence the
   item is reported as ``unresolved``, not guessed either way.
2. Account for every file: analysed, screened, or listed as not inspected.
3. Nothing is dropped. Ignored items stay in the result, marked.
"""

from __future__ import annotations

import os
import re
from dataclasses import replace
from pathlib import Path

from lxml import etree

from classic2gz import evidence as ev
from classic2gz import knowledge as kb
from classic2gz import xmlio
from classic2gz.findings import Finding, Label, ScanResult
from classic2gz.transforms import TRANSFORMS, blocker
from classic2gz.walk import Kind, classify, walk

MAX_BYTES = 5 * 1024 * 1024  # larger files are reported, not read
_XML_COMMENT = re.compile(r"<!--.*?-->", re.DOTALL)
_FIND = re.compile(r"\$\(find(?:-pkg-share)?\s+([A-Za-z0-9_]+)\)")


class _Problem(Exception):
    """A file that could not be inspected. Becomes an ``unresolved`` item."""

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def scan_path(root: Path, ignore: tuple[str, ...] = (), modern_plugins: tuple[str, ...] = ()) -> ScanResult:
    """Scan a file or a directory tree. Raises FileNotFoundError if ``root`` is missing.

    ``ignore``: codes to mark as ignored. An entry matches its own code and
    everything below it: "plugin.diff_drive" also matches
    "plugin.diff_drive.max_wheel_torque". Ignored items stay in the result.

    ``modern_plugins``: custom plugin libraries the caller declares to be built
    for the new Gazebo already, for when their source is not in the tree.
    """
    root = Path(root)
    if not os.path.lexists(root):
        raise FileNotFoundError(root)
    base = root if root.is_dir() else root.parent
    result = ScanResult(root=str(root))
    scope = result.scope
    declared = {kb.plugin_key(name) for name in modern_plugins}

    def rel(path: Path) -> str:
        try:
            return path.relative_to(base).as_posix() or "."
        except ValueError:
            return path.as_posix()

    walked = walk(root)
    scope.excluded_dirs = [(rel(path), reason) for path, reason in walked.excluded]
    for _ in range(walked.special_files):
        scope.skip("not a regular file")
    for code, path, message in walked.problems:
        result.items.append(_unresolved(rel(path), 0, code, message, "could not be inspected; check it by hand"))

    kinds = {path: classify(path) for path in walked.files}
    packages = _package_directories(kinds)
    texts: dict[Path, str] = {}
    index = ev.SourceIndex()
    for path, kind in kinds.items():  # first pass: gather source evidence for custom plugins
        if kind in (Kind.CPP, Kind.CMAKE):
            try:
                texts[path] = _read(path)
            except _Problem:
                continue  # reported in the second pass
            if kind is Kind.CPP:
                ev.add_cpp(index, path, rel(path), texts[path])
            else:
                ev.add_cmake(index, path, texts[path])

    for path, kind in kinds.items():
        name = rel(path)
        try:
            if kind is Kind.ASSET or kind is Kind.DOC:
                scope.skip(kind.value)
                continue
            if kind is Kind.PACKAGE:
                items = _scan_package_xml(path, name)
            elif kind is Kind.MODEL:
                items = _scan_model(_parse(path), name, index, declared, result, base, packages)
            elif kind is Kind.XML:
                items = _scan_unknown_xml(path, name, index, declared, result, base, packages)
                if items is None:
                    continue  # screened and counted inside
            elif kind is Kind.SCREEN:
                text = _read(path, binary_ok=True)
                if text is None:
                    scope.skip("binary")
                    continue
                result.items.extend(_screen(text, name))
                scope.files_screened += 1
                continue
            else:
                text = texts[path] if path in texts else _read(path)
                if kind is Kind.CMAKE:
                    items = _scan_lines(text, name, kb.CMAKE_RULES, comment="#")
                elif kind is Kind.CPP:
                    items = _scan_lines(text, name, kb.CPP_RULES, comment="//", once_per_file=True)
                else:
                    if path.suffix.lower() != ".py" and not path.name.lower().endswith((".yaml", ".yml")):
                        text = _blank_xml_comments(text)
                    items = _scan_lines(text, name, kb.SCRIPT_RULES, comment="#")
            result.items.extend(items)
            scope.files_analysed += 1
        except _Problem as problem:
            result.items.append(
                _unresolved(name, 0, problem.code, problem.message, "could not be inspected; check it by hand")
            )

    _apply_declarations_audit(declared, scope)
    _apply_ignores(result, ignore)
    result.items.sort(key=lambda f: (f.path, f.line, f.code, f.found))
    return result


def _apply_ignores(result: ScanResult, ignore: tuple[str, ...]) -> None:
    used = set()
    marked = []
    for item in result.items:
        match = next((entry for entry in ignore if item.code == entry or item.code.startswith(entry + ".")), "")
        if match:
            used.add(match)
            item = replace(item, ignored_by=match)
        marked.append(item)
    result.items = marked
    result.unused_ignores = [entry for entry in ignore if entry not in used]


def _apply_declarations_audit(declared: set[str], scope) -> None:
    """A --modern-plugin name that matched nothing is worth knowing about: it may be a typo."""
    matched = {entry["key"] for entry in scope.modern_plugins if entry["basis"].startswith("declared")}
    for key in sorted(declared - matched):
        scope.modern_plugins.append(
            {"path": "", "line": 0, "plugin": key, "key": key, "basis": "declared with --modern-plugin but not found"}
        )


def _unresolved(path: str, line: int, code: str, found: str, action: str, doc: str = "", context: str = "") -> Finding:
    return Finding(path, line, code, Label.UNRESOLVED, found, action, doc, context)


# Reading --------------------------------------------------------------------
def _read(path: Path, binary_ok: bool = False) -> str | None:
    """Return the file's text. With ``binary_ok``, return None for binary content instead of failing."""
    try:
        size = path.stat().st_size
        if size > MAX_BYTES:
            raise _Problem("scan.too_large", f"file is {size // (1024 * 1024)} MB; the limit is {MAX_BYTES // (1024 * 1024)} MB")
        data = path.read_bytes()
    except OSError as exc:
        raise _Problem("scan.unreadable_file", exc.strerror or exc.__class__.__name__) from exc
    if binary_ok and b"\x00" in data[:8192]:
        return None
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError as exc:
        if binary_ok:
            return None
        raise _Problem("scan.unreadable_file", "not valid UTF-8 text") from exc


def _parse(path: Path) -> etree._Element:
    try:
        if path.stat().st_size > MAX_BYTES:
            raise _Problem("scan.too_large", f"file is larger than {MAX_BYTES // (1024 * 1024)} MB")
        return xmlio.parse(path).getroot()
    except etree.XMLSyntaxError as exc:
        raise _Problem("scan.unparsed", f"not well-formed XML: {exc.msg}") from exc
    except OSError as exc:
        raise _Problem("scan.unreadable_file", exc.strerror or exc.__class__.__name__) from exc


# Model files: URDF, xacro, SDF, world --------------------------------------
def _scan_unknown_xml(path, rel, index, declared, result, base, packages):
    """A .xml file is a model if its root element says so; otherwise it is only screened."""
    try:
        root = _parse(path)
    except _Problem as problem:
        if problem.code != "scan.unparsed":
            raise
        root = None
    if root is not None and (
        xmlio.local_name(root) in kb.MODEL_ROOTS or any("xacro" in (uri or "") for uri in root.nsmap.values())
    ):
        return _scan_model(root, rel, index, declared, result, base, packages)
    text = _read(path, binary_ok=True)
    if text is None:
        result.scope.skip("binary")
    else:
        result.items.extend(_screen(_blank_xml_comments(text), rel))
        result.scope.files_screened += 1
    return None


def _scan_model(root, rel, index: ev.SourceIndex, declared: set[str], result: ScanResult, base: Path, packages):
    findings: list[Finding] = []
    plugins = list(root.iter("plugin"))
    families = {_family(p) for p in plugins}
    ray_sensors_with_plugin = set()

    for plugin in plugins:
        filename = plugin.get("filename")
        line = plugin.sourceline or 0
        context = xmlio.xacro_context(plugin)
        if filename is None:
            findings.extend(_hardware_plugin(plugin, rel, context))
            continue
        name = plugin.get("name", "")
        if xmlio.has_substitution(filename):
            findings.append(
                _unresolved(rel, line, "plugin.dynamic", f'filename="{filename}"',
                            "the filename is a xacro expression, which classic2gz does not evaluate; check this plugin by hand",
                            context=context)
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
                    Finding(rel, line, rule.code, Label.ASSISTED, f'{filename} on <sensor type="{sensor_type}">',
                            'only type="camera" sensors are automated; depth, multi and wide-angle cameras '
                            "need a different sensor type and bridge entries, see the feature comparison",
                            kb.COMPARISON, context)
                )
                continue
            label, action = rule.label, rule.action
            if label is Label.AUTO:
                # 'auto' is a promise that `migrate` rewrites this very plugin. Ask the rewriter.
                reason = blocker(plugin)
                if reason is not None:
                    label, action = Label.ASSISTED, f"{rule.action}. Not rewritten by migrate: {reason}"
            findings.append(Finding(rel, line, rule.code, label, filename, action, rule.doc, context))
            findings.extend(_plugin_details(plugin, rule, rel, context))
            if key == "gazebo_ros_ray_sensor":
                ray_sensors_with_plugin.add(sensor)
        elif key.startswith("gazebo_ros"):
            findings.append(
                Finding(rel, line, "plugin.unmapped", Label.MANUAL, filename,
                        "a gazebo_ros_pkgs plugin for which classic2gz has no mapping; check the feature comparison",
                        kb.COMPARISON, context)
            )
        elif kb.is_official_modern_plugin(filename, name):
            continue
        else:
            findings.extend(_custom_plugin(plugin, key, rel, context, index, declared, families, result))

    for sensor in root.iter("sensor"):
        sensor_type = sensor.get("type", "")
        context = xmlio.xacro_context(sensor)
        if xmlio.has_substitution(sensor_type):
            findings.append(
                _unresolved(rel, sensor.sourceline or 0, "xacro.unevaluated", f'<sensor type="{sensor_type}">',
                            "the sensor type is a xacro expression; if it can be 'ray' it must become 'gpu_lidar'",
                            kb.GUIDE, context)
            )
            continue
        info = kb.SENSOR_TYPES.get(sensor_type)
        if info and sensor not in ray_sensors_with_plugin:
            label, action, doc = info
            if label is Label.AUTO and "gazebo_ros_ray_sensor" not in TRANSFORMS:
                label, action = Label.ASSISTED, f"{action}. Not rewritten by migrate yet"
            findings.append(
                Finding(rel, sensor.sourceline or 0, f"sensor.{sensor_type}", label,
                        f'<sensor type="{sensor_type}">', action, doc, context)
            )

    findings.extend(_material_scripts(root, rel))
    findings.extend(_xacro_blind_spots(root, rel, result, base, packages))
    return findings


def _family(plugin) -> str:
    filename = plugin.get("filename") or ""
    key = kb.plugin_key(filename)
    if key in kb.PLUGINS or key.startswith("gazebo_ros") or key in kb.CLASSIC_BUILTIN_PLUGINS:
        return ev.CLASSIC
    if filename and kb.is_official_modern_plugin(filename, plugin.get("name", "")):
        return ev.MODERN
    return ""


def _custom_plugin(plugin, key, rel, context, index, declared, families, result) -> list[Finding]:
    """Classify a plugin that is in none of the tables.

    Order: an explicit declaration, then source evidence from the scanned tree,
    then the list of plugins that ship with Gazebo Classic. If none of these
    settles it, the plugin is reported as unresolved, with whatever weak hints
    exist shown as context. Hints never decide.
    """
    filename = plugin.get("filename")
    name = plugin.get("name", "")
    line = plugin.sourceline or 0

    def accept(basis: str) -> list[Finding]:
        result.scope.modern_plugins.append({"path": rel, "line": line, "plugin": filename, "key": key, "basis": basis})
        return []

    if key in declared:
        return accept("declared with --modern-plugin (not verified)")

    bases = index.for_plugin(key, name)
    flavours = {basis.flavour for basis in bases}
    if flavours == {ev.MODERN}:
        return accept(bases[0].describe())
    if flavours == {ev.CLASSIC}:
        return [
            Finding(rel, line, "plugin.custom", Label.MANUAL, filename,
                    "custom plugin built against Gazebo Classic; it must be ported to a gz-sim system",
                    kb.PLUGIN_PORTING, _join(context, bases[0].describe()))
        ]
    if len(flavours) == 2:
        return [
            _unresolved(rel, line, "plugin.unverified", filename,
                        "its sources show both plugin APIs; check which one this file loads",
                        kb.PLUGIN_PORTING, _join(context, "; ".join(b.describe() for b in bases)))
        ]
    if key in kb.CLASSIC_BUILTIN_PLUGINS:
        return [
            Finding(rel, line, "plugin.classic_builtin", Label.MANUAL, filename,
                    "this plugin ships with Gazebo Classic and classic2gz has no mapping for it; "
                    "check the feature comparison for a gz-sim system",
                    kb.COMPARISON, _join(context, f"listed in {kb.CLASSIC_SOURCE}"))
        ]

    hints = []
    if "::" in name:
        hints.append("its name looks like a C++ class, which the new Gazebo requires and Classic does not forbid")
    if ev.CLASSIC in families:
        hints.append("the same file loads Gazebo Classic plugins")
    if ev.MODERN in families:
        hints.append("the same file loads new-Gazebo plugins")
    hint = ("hints, not proof: " + "; ".join(hints)) if hints else "no source for it was found under the scanned path"
    return [
        _unresolved(rel, line, "plugin.unverified", f'{filename} (name="{name}")',
                    "custom plugin; classic2gz cannot tell which Gazebo it was built for. Port it if it uses the "
                    f"Classic API, or declare it with --modern-plugin {key}",
                    kb.PLUGIN_PORTING, _join(context, hint))
    ]


def _plugin_details(plugin, rule: kb.PluginRule, rel: str, context: str) -> list[Finding]:
    out = []
    for lossy in rule.lossy:
        for child in plugin.iterfind(lossy.tag):
            value = xmlio.text_of(child)
            if not lossy.applies(value):
                continue
            note = context
            if lossy.conditional and xmlio.has_substitution(value):
                note = _join(context, "the value is a xacro expression and was not evaluated; this may not apply")
            out.append(
                Finding(rel, child.sourceline or 0, f"{rule.code}.{lossy.tag}", Label.ASSISTED,
                        f"<{lossy.tag}>{value}</{lossy.tag}>", lossy.note, rule.doc, note)
            )
    namespace = plugin.find("ros/namespace")
    if namespace is not None and xmlio.text_of(namespace):
        out.append(
            Finding(rel, namespace.sourceline or 0, f"{rule.code}.namespace", Label.ASSISTED,
                    f"<namespace>{xmlio.text_of(namespace)}</namespace>",
                    "the new plugins take no ROS namespace; apply it to the ros_gz_bridge node or topic names",
                    kb.GUIDE, context)
        )
    return out


def _hardware_plugin(plugin, rel: str, context: str) -> list[Finding]:
    """<ros2_control><hardware><plugin>NAME</plugin>: a plugin named by text, not by filename."""
    parent = plugin.getparent()
    if parent is None or parent.tag != "hardware":
        return []
    value = xmlio.text_of(plugin)
    line = plugin.sourceline or 0
    if xmlio.has_substitution(value):
        return [
            _unresolved(rel, line, "xacro.unevaluated", f"<plugin>{value}</plugin>",
                        "the ros2_control hardware plugin is a xacro expression; if it can be "
                        "gazebo_ros2_control/GazeboSystem it must become gz_ros2_control/GazeboSimSystem",
                        kb.GZ_ROS2_CONTROL, context)
        ]
    replacement = kb.HARDWARE_PLUGINS.get(value)
    if replacement is None:
        return []
    return [
        Finding(rel, line, "ros2_control.hardware", Label.ASSISTED, value,
                f"replace with {replacement}", kb.GZ_ROS2_CONTROL, context)
    ]


def _material_scripts(root, rel: str) -> list[Finding]:
    """Gazebo/<Name> script materials, as used in URDF <gazebo> blocks and in SDF. One finding per file."""
    hits, unevaluated = [], []
    for element in root.iter("material", "name"):
        parent = element.getparent()
        parent_tag = parent.tag if parent is not None else ""
        if element.tag == "name" and parent_tag != "script":
            continue
        text = xmlio.text_of(element)
        if text.startswith("Gazebo/"):
            hits.append(element)
        elif element.tag == "material" and parent_tag == "gazebo" and xmlio.has_substitution(text):
            unevaluated.append(element)
    out = []
    if hits:
        first = min(hits, key=lambda e: e.sourceline or 0)
        names = sorted({xmlio.text_of(e) for e in hits})
        out.append(
            Finding(rel, first.sourceline or 0, "material.script", Label.ASSISTED,
                    f"{len(hits)} Gazebo/* script material(s): {', '.join(names)}",
                    "Harmonic translates the stock Gazebo/* names only; check colours, "
                    "and replace custom scripts with <ambient>/<diffuse> values",
                    kb.MATERIALS)
        )
    for element in unevaluated:
        out.append(
            _unresolved(rel, element.sourceline or 0, "xacro.unevaluated",
                        f"<material>{xmlio.text_of(element)}</material>",
                        "the material is a xacro expression; if it can be a Gazebo/* script material, check its colour",
                        kb.MATERIALS, xmlio.xacro_context(element))
        )
    return out


def _xacro_blind_spots(root, rel: str, result: ScanResult, base: Path, packages) -> list[Finding]:
    """What reading xacro as plain XML cannot see: generated elements and files included from elsewhere."""
    out = []
    for element in root.iter():
        if xmlio.is_xacro(element, "element"):
            out.append(
                _unresolved(rel, element.sourceline or 0, "xacro.dynamic_element",
                            f'<xacro:element xacro:name="{_xacro_name(element)}">',
                            "the element is generated by xacro and was not inspected; check it by hand",
                            context=xmlio.xacro_context(element))
            )
        elif xmlio.is_xacro(element, "include"):
            target = element.get("filename", "")
            if not _include_is_inside(target, base / rel, base, packages):
                result.scope.includes_not_followed.append((rel, element.sourceline or 0, target))
    return out


def _xacro_name(element) -> str:
    for key, value in element.attrib.items():
        if etree.QName(key).localname == "name":
            return value
    return ""


def _include_is_inside(target: str, source: Path, base: Path, packages: dict[str, Path]) -> bool:
    """True when an include points at a file under the scan root, which is scanned in its own right."""
    match = _FIND.match(target)
    if match and match.group(1) in packages:
        # $(find pkg) can be resolved without ROS when pkg's package.xml is under the scan root.
        target = str(packages[match.group(1)]) + target[match.end():]
    if not target or xmlio.has_substitution(target):
        return False
    resolved = (source.parent / target).resolve()
    try:
        resolved.relative_to(base.resolve())
    except ValueError:
        return False
    return resolved.is_file()


def _package_directories(kinds) -> dict[str, Path]:
    """ROS package name -> directory, for every package.xml under the scan root."""
    packages = {}
    for path, kind in kinds.items():
        if kind is Kind.PACKAGE:
            try:
                name = xmlio.text_of(_parse(path).find("name"))
            except _Problem:
                continue  # reported when the file itself is scanned
            if name:
                packages[name] = path.parent
    return packages


def _enclosing(element, tag: str):
    parent = element.getparent()
    while parent is not None and parent.tag != tag:
        parent = parent.getparent()
    return parent


def _join(*notes: str) -> str:
    return "; ".join(note for note in notes if note)


# package.xml ----------------------------------------------------------------
def _scan_package_xml(path: Path, rel: str) -> list[Finding]:
    root = _parse(path)
    findings = []
    for element in root.iter():
        if not isinstance(element.tag, str):
            continue
        if element.tag.endswith("depend"):
            info = kb.DEPENDENCIES.get(xmlio.text_of(element))
            if info:
                label, action, doc = info
                condition = element.get("condition", "")
                findings.append(
                    Finding(rel, element.sourceline or 0, "package.dependency", label,
                            f"<{element.tag}>{xmlio.text_of(element)}</{element.tag}>", action, doc,
                            f'only when condition="{condition}"' if condition else "")
                )
        elif element.tag == "gazebo_ros" and element.getparent() is not None and element.getparent().tag == "export":
            findings.append(
                Finding(rel, element.sourceline or 0, "package.export", Label.ASSISTED,
                        "<export><gazebo_ros .../> path export",
                        "not read by the new Gazebo; set GZ_SIM_RESOURCE_PATH from a launch file instead",
                        kb.GUIDE)
            )
    return findings


# Line-oriented files ----------------------------------------------------------
def _blank_xml_comments(text: str) -> str:
    """Remove XML comments but keep every newline, so line numbers stay right."""
    return _XML_COMMENT.sub(lambda m: "\n" * m.group(0).count("\n"), text)


def _scan_lines(text: str, rel: str, rules, comment: str, once_per_file: bool = False) -> list[Finding]:
    findings = []
    seen = set()
    for number, line in enumerate(text.splitlines(), start=1):
        stripped = line.strip()
        if stripped.startswith(comment):
            continue
        for rule in rules:
            if once_per_file and rule.code in seen:
                continue
            if rule.pattern.search(line):
                seen.add(rule.code)
                findings.append(
                    Finding(rel, number, rule.code, rule.label, f"{rule.found}: {_clip(stripped)}", rule.action, rule.doc)
                )
    return findings


def _screen(text: str, rel: str) -> list[Finding]:
    """No scanner exists for this file type. Report whether it mentions Gazebo Classic at all."""
    hits = [(number, line.strip()) for number, line in enumerate(text.splitlines(), start=1)
            if kb.SCREEN_MARKERS.search(line)]
    if not hits:
        return []
    number, line = hits[0]
    more = f" (and {len(hits) - 1} more line(s))" if len(hits) > 1 else ""
    return [
        _unresolved(rel, number, "scope.unsupported_file", f"{_clip(line)}{more}",
                    "this file type is not analysed, but it mentions Gazebo Classic; check it by hand")
    ]


def _clip(text: str, limit: int = 100) -> str:
    return text if len(text) <= limit else text[: limit - 3] + "..."

"""Turn a ScanResult into text for people or JSON for tools."""

from __future__ import annotations

import difflib
import json
from itertools import groupby

from classic2gz import __version__
from classic2gz.bridge import complete
from classic2gz.bridge import render as render_bridge
from classic2gz.findings import Finding, ScanResult, Status
from classic2gz.migrate import MigrationResult
from classic2gz.rosnames import has_substitution
from classic2gz.transforms import CHANGED, INFO, REQUIRED, REVIEW, SKIPPED

SCHEMA_VERSION = 1

_HEADLINES = {
    Status.CLEAN: "CLEAN: no Gazebo Classic usage found, and everything in scope was inspected",
    Status.FINDINGS: "FINDINGS: Gazebo Classic usage found",
    Status.INCOMPLETE: "INCOMPLETE: no Gazebo Classic usage confirmed, but the inspection has gaps",
}


def render_text(result: ScanResult) -> str:
    scope = result.scope
    counts = result.counts()
    lines = [f"classic2gz scan: {result.root}", f"Result: {_HEADLINES[result.status]}"]
    if result.status is Status.FINDINGS and not result.complete:
        lines.append("        The inspection also has gaps; see Unresolved.")
    if scope.files_inspected == 0:
        lines.append("        No file under this path could be inspected, so nothing can be said about it.")
    lines.append("")

    _section(lines, "Findings", result.findings)
    _section(lines, "Unresolved (classic2gz could not decide; each needs a human look)", result.unresolved)
    _section(lines, "Ignored (matched --ignore; shown for the record, not counted in the result)", result.ignored,
             show_rule=True)

    lines.append("Scope")
    lines.append(
        f"  {scope.files_analysed} file(s) analysed, {scope.files_screened} screened for Classic markers only"
        + _not_inspected(scope.not_inspected)
    )
    for path, reason in scope.excluded_dirs:
        lines.append(f"  directory not entered: {path} ({reason})")
    for entry in scope.modern_plugins:
        where = f"{entry['path']}:{entry['line']}" if entry["path"] else "not found"
        lines.append(f"  custom plugin accepted as new-Gazebo: {entry['plugin']} at {where} [{entry['basis']}]")
    if scope.includes_not_followed:
        lines.append(f"  {len(scope.includes_not_followed)} xacro include(s) point outside this path and were not followed:")
        for path, line, target in scope.includes_not_followed[:10]:
            lines.append(f"    {path}:{line} -> {target}")
        if len(scope.includes_not_followed) > 10:
            lines.append(f"    ... and {len(scope.includes_not_followed) - 10} more (all are in the JSON output)")
    for entry in result.unused_ignores:
        lines.append(f"  --ignore {entry} matched nothing")
    lines.append("  xacro is read as XML and never evaluated: content inside macros and xacro:if/unless is")
    lines.append("  reported whether or not it is active, and ${...} values are not resolved.")
    lines.append("")

    lines.append(
        f"Summary: {counts['auto']} auto, {counts['assisted']} assisted, {counts['manual']} manual, "
        f"{counts['unresolved']} unresolved, {counts['ignored']} ignored"
    )
    if counts["auto"]:
        lines.append("  'auto' marks what `classic2gz migrate FILE` rewrites.")
    docs = sorted({f.doc for f in result.items if f.doc})
    if docs:
        lines.append("References:")
        lines.extend(f"  {doc}" for doc in docs)
    return "\n".join(lines) + "\n"


def _section(lines: list[str], title: str, items: list[Finding], show_rule: bool = False) -> None:
    if not items:
        return
    lines.append(title)
    for path, group in groupby(items, key=lambda f: f.path):
        lines.append(f"  {path}")
        for f in group:
            where = f"{f.line:>5}" if f.line else "    -"
            lines.append(f"  {where}  {f.label.value:<10}  {f.code}")
            lines.append(f"           found: {f.found}")
            lines.append(f"           do:    {f.action}")
            if f.context:
                lines.append(f"           note:  {f.context}")
            if show_rule:
                lines.append(f"           ignored by: --ignore {f.ignored_by}")
    lines.append("")


def _not_inspected(reasons: dict[str, int]) -> str:
    if not reasons:
        return ""
    parts = ", ".join(f"{count} {reason}" for reason, count in sorted(reasons.items()))
    return f", {sum(reasons.values())} not inspected ({parts})"


def render_json(result: ScanResult) -> str:
    scope = result.scope
    payload = {
        "tool": "classic2gz",
        "version": __version__,
        "schema_version": SCHEMA_VERSION,
        "root": result.root,
        "status": result.status.value,
        "complete": result.complete,
        "summary": result.counts(),
        "findings": [f.to_dict() for f in result.findings],
        "unresolved": [f.to_dict() for f in result.unresolved],
        "ignored": [f.to_dict() for f in result.ignored],
        "scope": {
            "files_analysed": scope.files_analysed,
            "files_screened": scope.files_screened,
            "not_inspected": dict(sorted(scope.not_inspected.items())),
            "excluded_directories": [{"path": p, "reason": r} for p, r in scope.excluded_dirs],
            "modern_plugins": [
                {"path": e["path"], "line": e["line"], "plugin": e["plugin"], "basis": e["basis"]}
                for e in scope.modern_plugins
            ],
            "includes_not_followed": [
                {"path": p, "line": line, "target": t} for p, line, t in scope.includes_not_followed
            ],
            "xacro_evaluated": False,
        },
        "unused_ignores": result.unused_ignores,
    }
    return json.dumps(payload, indent=2) + "\n"


# migrate ---------------------------------------------------------------------
_NOTE_SECTIONS = (
    (REVIEW, "Review (approximated, removed or uncertain; each needs a human look)"),
    (REQUIRED, "Needed in other files (migrate does not edit them; without these the rewritten parts stay silent)"),
    (SKIPPED, "Skipped (recognised, deliberately not rewritten)"),
    (CHANGED, "Changed (same meaning, new spelling)"),
    (INFO, "For information"),
)


def render_migration(result: MigrationResult, written: bool, bridge_path: str, bridge: bool = True) -> str:
    """The migration report. With ``written`` false it is a preview and includes the diff. With ``bridge``
    false the bridge file is left to render_shared_bridge (several files, one bridge file)."""
    lines = [f"classic2gz migrate: {result.path}"]
    skipped = sum(1 for note in result.notes if note.level == SKIPPED)
    if not result.changed and skipped:
        lines.append(f"Result: NOTHING REWRITTEN: {skipped} plugin(s) here need porting by hand; see Skipped below")
    elif not result.changed:
        lines.append("Result: NOTHING TO DO: no plugin that migrate supports was found")
    else:
        state = "written" if written else "PREVIEW, nothing was written (use --write to apply)"
        lines.append(f"Result: {result.plugins_rewritten} plugin(s) rewritten; {state}")
    lines.append("        Line numbers below refer to the file as it was before migration.")
    lines.append("")
    for level, title in _NOTE_SECTIONS:
        notes = [note for note in result.notes if note.level == level]
        if not notes:
            continue
        lines.append(title)
        for note in notes:
            lines.append(f"  {note.line:>5}  {note.code}")
            lines.append(f"         {note.text}")
            if note.doc:
                lines.append(f"         source: {note.doc}")
        lines.append("")
    if not result.changed:
        if skipped:
            lines.append("Run `classic2gz scan` on the package to list everything that remains.")
        return "\n".join(lines) + "\n"

    if bridge:
        lines.append(f"Bridge: {len(complete(result.bridge))} entries, "
                     f"{'written to' if written else 'would be written to'} {bridge_path}")
    lines.append("Not done by migrate: the world file's system plugins, launch files, package.xml.")
    lines.append("Run `classic2gz scan` on the package to list what remains.")
    if not written:
        diff = difflib.unified_diff(
            result.original.splitlines(keepends=True),
            result.migrated.splitlines(keepends=True),
            f"{result.path} (before)",
            f"{result.path} (after)",
        )
        lines += ["", "Diff", "".join(diff).rstrip("\n")]
        if bridge:
            lines += ["", f"Bridge configuration ({bridge_path})", render_bridge(result.bridge, result.path).rstrip("\n")]
    return "\n".join(lines) + "\n"


def render_shared_bridge(entries, written: bool, bridge_path: str, bridge_text: str, files: int) -> str:
    """The bridge part of a report on several files: one file, one clock, duplicates removed."""
    unique = complete(entries)
    lines = ["", "Shared bridge file"]
    if not files:
        lines.append("  Not written: no file was changed.")
        return "\n".join(lines) + "\n"
    lines.append(f"  {len(unique)} entries from {files} changed file(s), "
                 f"{'written to' if written else 'would be written to'} {bridge_path}")
    by_topic: dict[tuple[str, str], set] = {}
    for entry in unique:
        if has_substitution(entry.ros_topic):
            continue  # unevaluated xacro: the same text may hold different names; marked EDIT BEFORE USE already
        by_topic.setdefault((entry.ros_topic, entry.direction), set()).add(entry.key)
    for (topic, direction), keys in sorted(by_topic.items()):
        if len(keys) > 1:
            lines.append(f"  REVIEW: {len(keys)} different entries bridge ROS topic {topic} ({direction}); "
                         "keep the one that matches the robot you run")
    if not written:
        lines += ["", f"Bridge configuration ({bridge_path})", bridge_text.rstrip("\n")]
    return "\n".join(lines) + "\n"

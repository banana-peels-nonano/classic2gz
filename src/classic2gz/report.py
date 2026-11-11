"""Turn a ScanResult into text for people or JSON for tools."""

from __future__ import annotations

import json
from itertools import groupby

from classic2gz import __version__
from classic2gz.findings import ScanResult


def render_text(result: ScanResult) -> str:
    lines = [f"classic2gz scan: {result.root}", f"{result.files_scanned} file(s) examined", ""]
    if result.clean:
        lines.append("No Gazebo Classic usage found.")
        return "\n".join(lines) + "\n"

    for path, group in groupby(result.findings, key=lambda f: f.path):
        lines.append(path)
        for f in group:
            lines.append(f"  {f.line:>5}  {f.effort.value:<8}  {f.code}")
            lines.append(f"         found: {f.found}")
            lines.append(f"         do:    {f.action}")
        lines.append("")

    if result.skipped:
        lines.append("Skipped (could not be checked):")
        for path, reason in result.skipped:
            lines.append(f"  {path}: {reason}")
        lines.append("")

    counts = result.counts()
    lines.append(
        f"Summary: {counts['auto']} auto, {counts['assisted']} assisted, {counts['manual']} manual"
        + (f", {len(result.skipped)} skipped" if result.skipped else "")
    )
    docs = sorted({f.doc for f in result.findings if f.doc})
    if docs:
        lines.append("References:")
        lines.extend(f"  {doc}" for doc in docs)
    lines.append("")
    lines.append("Not checked: plugins generated inside xacro macros or conditionals, and files outside this path.")
    return "\n".join(lines) + "\n"


def render_json(result: ScanResult) -> str:
    payload = {
        "tool": "classic2gz",
        "version": __version__,
        "root": result.root,
        "files_scanned": result.files_scanned,
        "summary": result.counts(),
        "findings": [f.to_dict() for f in result.findings],
        "skipped": [{"path": p, "reason": r} for p, r in result.skipped],
    }
    return json.dumps(payload, indent=2) + "\n"

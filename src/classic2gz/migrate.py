"""Rewrite the supported Gazebo Classic plugins in one model file.

The engine is deliberately distrustful of itself. After producing the new
text it checks, on every run, that:

1. the result is well-formed XML;
2. it contains the same number of <plugin> elements as before;
3. with the rewritten plugins removed from both versions, the two documents
   are identical.

If any check fails, MigrationRefused is raised and nothing is returned for
writing. Point 3 is the guarantee that matters: nothing outside the plugins
that were meant to change has changed.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

from lxml import etree

from classic2gz import knowledge as kb
from classic2gz import xmlio
from classic2gz.bridge import BridgeEntry
from classic2gz.source import Edit, SourceMap, SourceMapError, apply_edits
from classic2gz.transforms import SKIPPED, TRANSFORMS, Note, PluginEdit

MAX_BYTES = 5 * 1024 * 1024


class MigrationRefused(Exception):
    """The file cannot be migrated safely. It has not been changed."""


@dataclass
class MigrationResult:
    path: str
    original: str
    migrated: str
    plugins_rewritten: int = 0
    notes: list[Note] = field(default_factory=list)
    bridge: list[BridgeEntry] = field(default_factory=list)

    @property
    def changed(self) -> bool:
        return self.migrated != self.original


def migrate_file(path: Path) -> MigrationResult:
    try:
        if path.stat().st_size > MAX_BYTES:
            raise MigrationRefused(f"file is larger than {MAX_BYTES // (1024 * 1024)} MB")
        text = path.read_bytes().decode("utf-8")
    except UnicodeDecodeError as exc:
        raise MigrationRefused("not valid UTF-8 text") from exc
    except OSError as exc:
        raise MigrationRefused(exc.strerror or exc.__class__.__name__) from exc
    return migrate_text(text, str(path))


def migrate_text(text: str, label: str = "<text>") -> MigrationResult:
    try:
        root = xmlio.parse_text(text)
        source = SourceMap(text, root)
    except etree.XMLSyntaxError as exc:
        raise MigrationRefused(f"not well-formed XML: {exc.msg}") from exc
    except SourceMapError as exc:
        raise MigrationRefused(f"could not map the text onto its structure ({exc})") from exc

    result = MigrationResult(path=label, original=text, migrated=text)
    edits: list[Edit] = []
    rewritten: list[int] = []
    for index, plugin in enumerate(root.iter("plugin")):
        filename = plugin.get("filename")
        if filename is None or xmlio.has_substitution(filename):
            continue  # scan reports these; they are never rewritten
        entry = TRANSFORMS.get(kb.plugin_key(filename))
        if entry is None:
            continue
        code, transform = entry
        line = source.line_of(source.start_tag(plugin).start)
        if xmlio.in_conditional(plugin):
            result.notes.append(
                Note(line, SKIPPED, code,
                     f"{filename} is inside an xacro:if or xacro:unless block and was left untouched, "
                     "so that a Classic branch kept on purpose is not destroyed. "
                     "Migrate it by hand, or remove the condition and run again")
            )
            continue
        edit = PluginEdit(plugin, source, code)
        transform(edit)
        edits.extend(edit.edits)
        result.notes.extend(edit.notes)
        result.bridge.extend(edit.bridge)
        rewritten.append(index)

    if not rewritten:
        result.bridge = []
        return result
    try:
        result.migrated = _tidy(apply_edits(text, edits), rewritten)
    except (SourceMapError, etree.XMLSyntaxError) as exc:
        raise MigrationRefused(f"internal consistency check failed ({exc})") from exc
    _verify(text, result.migrated, rewritten)
    result.plugins_rewritten = len(rewritten)
    result.notes.sort(key=lambda note: (note.line, note.code))
    return result


_BLANK_RUN = re.compile(r"(?:[ \t]*\r?\n){2,}")


def _tidy(text: str, rewritten: list[int]) -> str:
    """Removing parameters leaves runs of blank lines inside a rewritten plugin; reduce each to one."""
    root = xmlio.parse_text(text)
    source = SourceMap(text, root)
    plugins = list(root.iter("plugin"))
    edits = []
    for index in rewritten:
        span = source.span(plugins[index])
        body = text[span.start:span.end]
        tidied = _BLANK_RUN.sub(lambda match: source.newline * 2 if match.start() else match.group(0), body)
        edits.append(Edit(span.start, span.end, tidied))
    return apply_edits(text, edits)


def _verify(before: str, after: str, rewritten: list[int]) -> None:
    try:
        new_root = xmlio.parse_text(after)
    except etree.XMLSyntaxError as exc:
        raise MigrationRefused(f"internal consistency check failed: the result is not well-formed XML ({exc.msg})") from exc
    old_root = xmlio.parse_text(before)
    old_plugins = list(old_root.iter("plugin"))
    new_plugins = list(new_root.iter("plugin"))
    if len(old_plugins) != len(new_plugins):
        raise MigrationRefused("internal consistency check failed: the number of <plugin> elements changed")
    for index in rewritten:
        _detach(old_plugins[index])
        _detach(new_plugins[index])
    if _canonical(old_root) != _canonical(new_root):
        raise MigrationRefused("internal consistency check failed: something outside the rewritten plugins changed")


def _detach(element) -> None:
    """Remove an element but keep the text that follows it."""
    parent = element.getparent()
    previous = element.getprevious()
    tail = element.tail or ""
    if previous is not None:
        previous.tail = (previous.tail or "") + tail
    else:
        parent.text = (parent.text or "") + tail
    parent.remove(element)


def _canonical(root) -> bytes:
    return etree.tostring(root, method="c14n")

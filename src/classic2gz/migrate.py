"""Rewrite the supported Gazebo Classic plugins in one model file.

The engine is deliberately distrustful of itself. After producing the new
text it checks, on every run, that:

1. the result is well-formed XML;
2. every rewritten scope is still there, at the same place, with the same
   tag. A scope is the element an edit may change: the <plugin> itself for a
   plugin that stays a plugin, the enclosing <sensor> for a sensor plugin,
   which is removed and replaced by settings on its sensor;
3. every character outside the rewritten scopes is exactly as it was;
4. with the rewritten scopes removed from both versions, the two documents
   are identical as XML.

If any check fails, MigrationRefused is raised and nothing is returned for
writing. Points 3 and 4 are the guarantee that matters: nothing outside the
elements that were meant to change has changed. Point 3 is the stricter one
(it also covers comments, quoting and the XML declaration); point 4 checks
the same thing by an independent route.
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
from classic2gz.transforms import REQUIRED, SKIPPED, TRANSFORMS, Note, blocker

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
    scopes: list[tuple[int, ...]] = []
    for plugin in list(root.iter("plugin")):
        filename = plugin.get("filename")
        if filename is None:
            continue  # <ros2_control> hardware plugins name a class in their text; scan reports them
        line = source.line_of(source.start_tag(plugin).start)
        if xmlio.has_substitution(filename):
            result.notes.append(Note(line, SKIPPED, "plugin.dynamic",
                                     f'filename="{filename}" is a xacro expression, which migrate does not evaluate; '
                                     "if it names a Gazebo Classic plugin, migrate it by hand"))
            continue
        entry = TRANSFORMS.get(kb.plugin_key(filename))
        if entry is None:
            unsupported = _unsupported(filename, line)
            if unsupported is not None:
                result.notes.append(unsupported)
            continue
        code, edit_class, transform = entry
        reason = blocker(plugin)
        if reason is not None:
            result.notes.append(Note(line, SKIPPED, code, f"{filename} was not rewritten: {reason}"))
            continue
        edit = edit_class(plugin, source, code)
        address = _address(edit.scope)
        if any(_nested(address, other) for other in scopes):
            raise MigrationRefused(f"internal consistency check failed: line {line} lies inside another rewrite")
        transform(edit)
        edits.extend(edit.edits)
        result.notes.extend(edit.notes)
        result.bridge.extend(edit.bridge)
        scopes.append(address)

    if not scopes:
        result.bridge = []
        return result
    scopes.sort()  # document order
    try:
        result.migrated = _tidy(apply_edits(text, edits), scopes)
    except (SourceMapError, etree.XMLSyntaxError) as exc:
        raise MigrationRefused(f"internal consistency check failed ({exc})") from exc
    _verify(text, result.migrated, scopes)
    result.plugins_rewritten = len(scopes)
    result.notes = _unique(result.notes)
    result.notes.sort(key=lambda note: (note.line, note.code))
    return result


def _unsupported(filename: str, line: int) -> Note | None:
    """A note for a Gazebo Classic plugin that migrate does not rewrite, classified as scan classifies it.
    A plugin that is neither in the knowledge base nor from gazebo_ros_pkgs could be anything; scan weighs
    the evidence for those."""
    key = kb.plugin_key(filename)
    rule = kb.PLUGINS.get(key)
    if rule is not None:
        return Note(line, SKIPPED, rule.code,
                    f"{filename}: migrate does not rewrite this plugin. By hand: {rule.action}", rule.doc)
    if key.startswith("gazebo_ros"):
        return Note(line, SKIPPED, "plugin.unmapped",
                    f"{filename}: a Gazebo Classic plugin that classic2gz has no mapping for; check the feature "
                    "comparison and port it by hand", kb.COMPARISON)
    return None


def _address(element) -> tuple[int, ...]:
    """Where an element sits: the index among its parent's element children, for each ancestor."""
    path = []
    while element.getparent() is not None:
        parent = element.getparent()
        path.append([child for child in parent if isinstance(child.tag, str)].index(element))
        element = parent
    return tuple(reversed(path))


def _resolve(root, address: tuple[int, ...]):
    element = root
    for index in address:
        children = [child for child in element if isinstance(child.tag, str)]
        if index >= len(children):
            return None
        element = children[index]
    return element


def _nested(a: tuple[int, ...], b: tuple[int, ...]) -> bool:
    shorter = min(len(a), len(b))
    return a[:shorter] == b[:shorter]


def _unique(notes: list[Note]) -> list[Note]:
    """A requirement on the world file is stated once, however many sensors need it."""
    seen, kept = set(), []
    for note in notes:
        key = (note.level, note.text) if note.level == REQUIRED else id(note)
        if key not in seen:
            seen.add(key)
            kept.append(note)
    return kept


_BLANK_RUN = re.compile(r"(?:[ \t]*\r?\n){2,}")


def _tidy(text: str, scopes: list[tuple[int, ...]]) -> str:
    """Removing parameters leaves runs of blank lines inside a rewritten scope; reduce each to one."""
    root = xmlio.parse_text(text)
    source = SourceMap(text, root)
    edits = []
    for address in scopes:
        element = _resolve(root, address)
        if element is None:
            raise SourceMapError("a rewritten element disappeared")
        span = source.span(element)
        body = text[span.start:span.end]
        tidied = _BLANK_RUN.sub(lambda match: source.newline * 2 if match.start() else match.group(0), body)
        edits.append(Edit(span.start, span.end, tidied))
    return apply_edits(text, edits)


def _verify(before: str, after: str, scopes: list[tuple[int, ...]]) -> None:
    try:
        new_root = xmlio.parse_text(after)
    except etree.XMLSyntaxError as exc:
        raise MigrationRefused(f"internal consistency check failed: the result is not well-formed XML ({exc.msg})") from exc
    old_root = xmlio.parse_text(before)
    old_scopes = [_resolve(old_root, address) for address in scopes]
    new_scopes = [_resolve(new_root, address) for address in scopes]
    for old, new in zip(old_scopes, new_scopes, strict=True):
        if old is None or new is None or old.tag != new.tag:
            raise MigrationRefused("internal consistency check failed: a rewritten element moved or disappeared")
    try:
        untouched_before = _outside(before, old_root, old_scopes)
        untouched_after = _outside(after, new_root, new_scopes)
    except SourceMapError as exc:
        raise MigrationRefused(f"internal consistency check failed ({exc})") from exc
    if untouched_before != untouched_after:
        raise MigrationRefused("internal consistency check failed: text outside the rewritten elements changed")
    for old, new in zip(old_scopes, new_scopes, strict=True):
        _detach(old)
        _detach(new)
    if _canonical(old_root) != _canonical(new_root):
        raise MigrationRefused("internal consistency check failed: something outside the rewritten elements changed")


def _outside(text: str, root, elements: list) -> list[str]:
    """The pieces of the text that lie before, between and after the given elements."""
    source = SourceMap(text, root)
    pieces, position = [], 0
    for element in elements:
        span = source.span(element)
        if span.start < position:
            raise SourceMapError("rewritten elements overlap")
        pieces.append(text[position:span.start])
        position = span.end
    pieces.append(text[position:])
    return pieces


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

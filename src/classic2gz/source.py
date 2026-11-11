"""Edit XML as text, guided by its parsed structure.

`migrate` must change the lines it has to change and nothing else: no
reformatting, no reordered attributes, no lost comments. Re-serialising a
parsed tree cannot promise that, so edits are made on the original text.

lxml says *what* an element is but not *where* it is beyond a line number.
`SourceMap` finds every tag's exact character span with a small tokenizer and
then checks its view against lxml's, element by element. If the two disagree
in any way, it raises: the file is left alone rather than edited on a guess.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from itertools import pairwise

from lxml import etree

_TOKEN = re.compile(
    r"""
      <!--.*?-->                                   # comment
    | <!\[CDATA\[.*?\]\]>                          # CDATA section
    | <\?.*?\?>                                    # processing instruction, XML declaration
    | <!DOCTYPE(?:[^\[>]|\[.*?\])*>                # document type, with optional internal subset
    | </(?P<close>[^\s>]+)\s*>                     # end tag
    | <(?P<open>[^\s/>!?][^\s/>]*)                 # start tag or empty-element tag
        (?:[^>"']|"[^"]*"|'[^']*')*?
        (?P<empty>/?)>
    """,
    re.DOTALL | re.VERBOSE,
)


class SourceMapError(Exception):
    """The text could not be matched to the parsed tree. Nothing may be edited."""


@dataclass(frozen=True)
class Span:
    start: int
    end: int


@dataclass(frozen=True)
class _Located:
    name: str  # as written, prefix included
    start_tag: Span
    end_tag: Span | None  # None for an empty-element tag such as <a/>


@dataclass(frozen=True)
class Edit:
    start: int
    end: int
    text: str


class SourceMap:
    def __init__(self, text: str, root: etree._Element):
        self.text = text
        self.newline = "\r\n" if "\r\n" in text else "\n"
        located = _locate(text)
        elements = [element for element in root.iter() if isinstance(element.tag, str)]
        if len(located) != len(elements):
            raise SourceMapError(f"tokenizer found {len(located)} elements, parser found {len(elements)}")
        self._by_element: dict[etree._Element, _Located] = {}
        for element, where in zip(elements, located):
            if where.name.rsplit(":", 1)[-1] != etree.QName(element).localname:
                raise SourceMapError(f"element order differs at <{where.name}>")
            self._by_element[element] = where

    # Where things are --------------------------------------------------------
    def start_tag(self, element) -> Span:
        return self._by_element[element].start_tag

    def end_tag(self, element) -> Span | None:
        return self._by_element[element].end_tag

    def is_empty_tag(self, element) -> bool:
        return self._by_element[element].end_tag is None

    def span(self, element) -> Span:
        where = self._by_element[element]
        return Span(where.start_tag.start, (where.end_tag or where.start_tag).end)

    def line_of(self, position: int) -> int:
        return self.text.count("\n", 0, position) + 1

    def indent(self, element) -> str:
        """The whitespace before the element on its line; '' if other text precedes it."""
        start = self.span(element).start
        line_start = self.text.rfind("\n", 0, start) + 1
        before = self.text[line_start:start]
        return before if before.strip() == "" else ""

    def whole_lines(self, element) -> Span:
        """The element's span widened to full lines, when it has those lines to itself."""
        span = self.span(element)
        line_start = self.text.rfind("\n", 0, span.start) + 1
        line_end = self.text.find("\n", span.end)
        line_end = len(self.text) if line_end == -1 else line_end + 1
        alone = self.text[line_start:span.start].strip() == "" and self.text[span.end:line_end].strip() == ""
        return Span(line_start, line_end) if alone else span

    # Edits -------------------------------------------------------------------
    def rename(self, element, new_name: str) -> list[Edit]:
        where = self._by_element[element]
        edits = [Edit(where.start_tag.start + 1, where.start_tag.start + 1 + len(where.name), new_name)]
        if where.end_tag is not None:
            edits.append(Edit(where.end_tag.start + 2, where.end_tag.start + 2 + len(where.name), new_name))
        return edits

    def set_text(self, element, new_text: str) -> Edit:
        where = self._by_element[element]
        if where.end_tag is None:
            raise SourceMapError(f"<{where.name}/> has no text to replace")
        return Edit(where.start_tag.end, where.end_tag.start, new_text)

    def delete(self, element) -> Edit:
        span = self.whole_lines(element)
        return Edit(span.start, span.end, "")

    def set_attributes(self, element, values: dict[str, str]) -> Edit:
        """Replace attribute values inside the start tag, keeping order, quoting and spacing."""
        span = self.start_tag(element)
        tag = self.text[span.start:span.end]
        for name, value in values.items():
            pattern = re.compile(r"(\s" + re.escape(name) + r"\s*=\s*)(\"[^\"]*\"|'[^']*')")
            replacement = '"' + value.replace("&", "&amp;").replace('"', "&quot;").replace("<", "&lt;") + '"'
            tag, count = pattern.subn(lambda m, r=replacement: m.group(1) + r, tag, count=1)
            if count == 0:
                close = len(tag) - (2 if tag.endswith("/>") else 1)
                tag = tag[:close].rstrip() + f" {name}={replacement}" + tag[close:]
        return Edit(span.start, span.end, tag)


def apply_edits(text: str, edits: list[Edit]) -> str:
    """Apply non-overlapping edits. Raises SourceMapError if any two overlap."""
    ordered = sorted(edits, key=lambda e: (e.start, e.end))
    for first, second in pairwise(ordered):
        if second.start < first.end:
            raise SourceMapError(f"overlapping edits at offsets {first.start}-{first.end} and {second.start}-{second.end}")
    pieces = []
    cursor = 0
    for edit in ordered:
        pieces.append(text[cursor:edit.start])
        pieces.append(edit.text)
        cursor = edit.end
    pieces.append(text[cursor:])
    return "".join(pieces)


def _locate(text: str) -> list[_Located]:
    """Every element in document order, with the spans of its tags."""
    found: list[_Located | None] = []
    open_elements: list[tuple[int, str, Span]] = []  # (index into found, name, start tag)
    for match in _TOKEN.finditer(text):
        span = Span(match.start(), match.end())
        if match.group("open"):
            name = match.group("open")
            if match.group("empty"):
                found.append(_Located(name, span, None))
            else:
                open_elements.append((len(found), name, span))
                found.append(None)
        elif match.group("close"):
            if not open_elements or open_elements[-1][1] != match.group("close"):
                raise SourceMapError(f"unbalanced </{match.group('close')}> at offset {match.start()}")
            index, name, start_tag = open_elements.pop()
            found[index] = _Located(name, start_tag, span)
    if open_elements or any(entry is None for entry in found):
        raise SourceMapError("unclosed element")
    return found  # type: ignore[return-value]

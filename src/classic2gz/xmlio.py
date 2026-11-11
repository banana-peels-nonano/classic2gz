"""The single place where XML is parsed, so the safety settings cannot drift."""

from __future__ import annotations

from pathlib import Path

from lxml import etree


def _parser() -> etree.XMLParser:
    # Files come from arbitrary repositories. Never expand entities, load DTDs
    # or touch the network; keep comments because `migrate` must preserve them.
    return etree.XMLParser(
        resolve_entities=False,
        load_dtd=False,
        no_network=True,
        huge_tree=False,
        remove_comments=False,
    )


def parse(path: Path) -> etree._ElementTree:
    """Parse ``path``. Raises ``etree.XMLSyntaxError`` or ``OSError`` on failure."""
    return etree.parse(str(path), _parser())


def elements(root: etree._Element, tag: str):
    """Iterate real elements named ``tag`` (comments and processing instructions excluded)."""
    return root.iter(tag)


def text_of(element: etree._Element | None) -> str:
    if element is None or element.text is None:
        return ""
    return element.text.strip()

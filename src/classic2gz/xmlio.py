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


def parse_text(text: str) -> etree._Element:
    """Parse XML held in a string, with the same safety settings. Returns the root element."""
    return etree.fromstring(text.encode("utf-8"), _parser())


def text_of(element: etree._Element | None) -> str:
    if element is None or element.text is None:
        return ""
    return element.text.strip()


def local_name(element: etree._Element) -> str:
    """Tag without its namespace; '' for comments and processing instructions."""
    if not isinstance(element.tag, str):
        return ""
    return etree.QName(element).localname


# xacro ---------------------------------------------------------------------
# classic2gz reads xacro files as plain XML and never evaluates them. These
# helpers exist so that every consequence of that choice is handled explicitly.
def is_xacro(element: etree._Element, name: str) -> bool:
    """True for <xacro:NAME>, whatever prefix or xacro namespace URI the file uses."""
    if not isinstance(element.tag, str):
        return False
    qname = etree.QName(element)
    return qname.localname == name and "xacro" in (qname.namespace or "")


def has_substitution(value: str | None) -> bool:
    """True when a value depends on xacro evaluation: ${...} or $(...)."""
    return bool(value) and ("${" in value or "$(" in value)


def in_conditional(element: etree._Element) -> bool:
    """True when the element sits inside an xacro:if or xacro:unless block."""
    parent = element.getparent()
    while parent is not None:
        if is_xacro(parent, "if") or is_xacro(parent, "unless"):
            return True
        parent = parent.getparent()
    return False


def xacro_context(element: etree._Element) -> str:
    """Describe enclosing xacro constructs that make an element conditional."""
    notes = []
    parent = element.getparent()
    while parent is not None:
        for kind in ("if", "unless"):
            if is_xacro(parent, kind):
                notes.append(
                    f'inside <xacro:{kind} value="{parent.get("value", "")}">: '
                    "reported without evaluating the condition"
                )
        if is_xacro(parent, "macro"):
            notes.append(
                f'inside xacro:macro "{parent.get("name", "")}": reported once, however often the macro is used'
            )
        parent = parent.getparent()
    return "; ".join(notes)

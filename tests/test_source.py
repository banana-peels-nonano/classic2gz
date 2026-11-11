"""The text-editing layer: tag positions must agree with the parser, and edits must touch nothing else."""

import re
from pathlib import Path

import pytest

from classic2gz import xmlio
from classic2gz.source import Edit, SourceMap, SourceMapError, apply_edits

FIXTURES = Path(__file__).parent / "fixtures"

TRICKY = """<?xml version='1.0' encoding="UTF-8"?>
<!DOCTYPE robot [ <!ENTITY note "x"> ]>
<!-- a comment with <plugin filename="fake.so"/> and a stray > inside -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name='r'>
  <xacro:property name="p" value="a > b and 'quoted' /> still inside"/>
  <gazebo reference="l"><material>Gazebo/Red</material></gazebo>
  <text><![CDATA[ <not-an-element> ]]></text>
  <empty
     a="1"
     b='2' />
  <outer><inner/><inner>x</inner></outer>
</robot>
"""


def mapped(text):
    root = xmlio.parse_text(text)
    return root, SourceMap(text, root)


def test_every_fixture_file_maps_onto_its_parse_tree():
    files = [p for p in FIXTURES.rglob("*") if p.suffix in (".xacro", ".sdf", ".xml", ".urdf")]
    assert len(files) >= 6
    for path in files:
        text = path.read_text()
        root, source = mapped(text)
        for element in root.iter():
            if isinstance(element.tag, str):
                span = source.start_tag(element)
                assert text[span.start] == "<" and text[span.end - 1] == ">"


def test_comments_cdata_doctype_and_quoted_angle_brackets_do_not_confuse_the_tokenizer():
    root, source = mapped(TRICKY)
    spans = [source.start_tag(e) for e in root.iter() if isinstance(e.tag, str)]
    names = [re.match(r"<([^\s/>]+)", TRICKY[span.start:]).group(1) for span in spans]
    assert names == ["robot", "xacro:property", "gazebo", "material", "text", "empty", "outer", "inner", "inner"]
    prop = root[0]
    assert TRICKY[source.span(prop).end - 2:source.span(prop).end] == "/>"
    assert source.is_empty_tag(root.find("empty")) and not source.is_empty_tag(root.find("outer"))


def test_rename_set_text_and_delete_touch_only_their_target():
    root, source = mapped(TRICKY)
    material = root.find("gazebo/material")
    edits = [*source.rename(material, "colour"), source.set_text(material, "Blue"), source.delete(root.find("outer"))]
    result = apply_edits(TRICKY, edits)
    expected = TRICKY.replace("<material>Gazebo/Red</material>", "<colour>Blue</colour>").replace(
        "  <outer><inner/><inner>x</inner></outer>\n", ""
    )
    assert result == expected


def test_set_attributes_keeps_order_quotes_and_layout():
    root, source = mapped(TRICKY)
    empty = root.find("empty")
    result = apply_edits(TRICKY, [source.set_attributes(empty, {"b": "two", "c": 'a"<b'})])
    assert '<empty\n     a="1"\n     b="two" c="a&quot;&lt;b"/>' in result
    assert xmlio.parse_text(result).find("empty").get("c") == 'a"<b'


def test_delete_inline_element_leaves_its_neighbours_alone():
    root, source = mapped(TRICKY)
    inner = root.find("outer")[0]
    assert "<outer><inner>x</inner></outer>" in apply_edits(TRICKY, [source.delete(inner)])


def test_indent_and_line_numbers():
    root, source = mapped(TRICKY)
    assert source.indent(root.find("gazebo")) == "  "
    assert source.indent(root.find("gazebo/material")) == ""  # other text precedes it on the line
    assert source.line_of(source.start_tag(root.find("empty")).start) == 8


def test_crlf_files_are_recognised():
    text = TRICKY.replace("\n", "\r\n")
    _, source = mapped(text)
    assert source.newline == "\r\n"


def test_overlapping_edits_are_refused():
    with pytest.raises(SourceMapError):
        apply_edits("abcdef", [Edit(0, 3, "x"), Edit(2, 4, "y")])


def test_disagreement_with_the_parser_is_an_error_not_a_guess():
    other = xmlio.parse_text("<robot><a/><b/></robot>")
    with pytest.raises(SourceMapError):
        SourceMap("<robot><a/></robot>", other)
    with pytest.raises(SourceMapError):
        SourceMap("<robot><a/><c/></robot>", other)

"""Shared test helpers."""

from pathlib import Path

import pytest


@pytest.fixture
def tree(tmp_path):
    """Build a throwaway directory tree from a {relative path: content} mapping."""

    def build(files: dict[str, str]) -> Path:
        for relative, content in files.items():
            target = tmp_path / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(content)
        return tmp_path

    return build


def urdf(body: str) -> str:
    """Wrap XML in a minimal xacro-enabled <robot>."""
    return f'<?xml version="1.0"?>\n<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="r">\n{body}\n</robot>\n'

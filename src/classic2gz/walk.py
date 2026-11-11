"""Directory traversal: which files exist, which are skipped and why, what went wrong.

Nothing here decides whether a file contains Gazebo Classic usage. The job is
to make sure that every file under the root is either handed to a scanner or
accounted for, so a clean result can be audited.
"""

from __future__ import annotations

import os
import stat
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path


class Kind(Enum):
    PACKAGE = "package.xml"
    CMAKE = "cmake"
    SCRIPT = "python or launch file"
    MODEL = "model description"
    XML = "other xml"  # sniffed: a model if its root element says so, screened otherwise
    CPP = "c++"
    SCREEN = "other text"  # no dedicated scanner; searched for Classic markers
    ASSET = "asset"  # meshes, images, archives, recordings: not inspected
    DOC = "documentation"  # prose: not inspected


MODEL_SUFFIXES = (".urdf", ".xacro", ".sdf", ".world", ".gazebo")
CPP_SUFFIXES = (".cpp", ".cc", ".cxx", ".c", ".hpp", ".hh", ".hxx", ".h")
LAUNCH_ENDINGS = (".launch.xml", ".launch.yaml", ".launch.yml", ".launch")
DOC_SUFFIXES = (".md", ".rst", ".txt", ".adoc")
ASSET_SUFFIXES = (
    ".dae", ".stl", ".obj", ".mtl", ".ply", ".fbx", ".glb", ".gltf", ".blend", ".3ds",
    ".png", ".jpg", ".jpeg", ".gif", ".bmp", ".tga", ".tif", ".tiff", ".svg", ".ico", ".pgm", ".ppm",
    ".pdf", ".mp4", ".webm", ".ttf", ".otf", ".woff", ".woff2",
    ".zip", ".gz", ".tar", ".bz2", ".xz", ".7z",
    ".bag", ".db3", ".mcap", ".pcd", ".npy", ".npz", ".pt", ".onnx",
    ".so", ".a", ".o", ".pyc", ".whl",
)  # fmt: skip

# Directories that hold no project sources by construction.
TOOL_DIRS = frozenset(
    {".git", ".hg", ".svn", "__pycache__", "node_modules", ".pytest_cache", ".ruff_cache", ".mypy_cache", ".tox"}
)
# Files by which the ROS build tools themselves mark a directory as "not sources".
# colcon writes COLCON_IGNORE into its build, install and log directories.
IGNORE_MARKERS = ("COLCON_IGNORE", "AMENT_IGNORE", "CATKIN_IGNORE")


def classify(path: Path) -> Kind:
    name = path.name
    lower = name.lower()
    suffix = path.suffix.lower()
    if name == "package.xml":
        return Kind.PACKAGE
    if name == "CMakeLists.txt" or suffix == ".cmake":
        return Kind.CMAKE
    if suffix == ".py" or lower.endswith(LAUNCH_ENDINGS):
        return Kind.SCRIPT
    if suffix in MODEL_SUFFIXES:
        return Kind.MODEL
    if suffix == ".xml":
        return Kind.XML
    if suffix in CPP_SUFFIXES:
        return Kind.CPP
    if suffix in ASSET_SUFFIXES:
        return Kind.ASSET
    if suffix in DOC_SUFFIXES or name in {"LICENSE", "NOTICE", "AUTHORS", "CODEOWNERS"}:
        return Kind.DOC
    return Kind.SCREEN


def exclusion_reason(directory: str, name: str) -> str | None:
    """Why a directory is not descended into, or None if it must be scanned.

    A directory is never excluded for being called ``build``, ``install`` or
    ``log``: a source directory may carry those names. It is excluded only when
    a tool has marked it.
    """
    if name in TOOL_DIRS or name.endswith(".egg-info"):
        return "version-control or tool cache directory"
    for marker in IGNORE_MARKERS:
        if os.path.exists(os.path.join(directory, marker)):
            return f"contains {marker}"
    if os.path.exists(os.path.join(directory, "pyvenv.cfg")):
        return "Python virtual environment"
    return None


@dataclass
class Walked:
    files: list[Path] = field(default_factory=list)  # regular files, sorted
    excluded: list[tuple[Path, str]] = field(default_factory=list)  # (directory, reason)
    problems: list[tuple[str, Path, str]] = field(default_factory=list)  # (code, path, what happened)
    special_files: int = 0  # sockets, FIFOs, devices: never opened


def walk(root: Path) -> Walked:
    """List every regular file under ``root``. Never raises for problems below the root."""
    walked = Walked()
    if not root.is_dir():
        _consider_file(root, walked)
        return walked
    pending = [str(root)]
    while pending:
        directory = pending.pop()
        try:
            with os.scandir(directory) as entries:
                listing = sorted(entries, key=lambda entry: entry.name)
        except OSError as exc:
            walked.problems.append(("scan.unreadable_directory", Path(directory), _reason(exc)))
            continue
        for entry in listing:
            path = Path(entry.path)
            try:
                if entry.is_symlink():
                    if not os.path.exists(entry.path):
                        walked.problems.append(("scan.broken_symlink", path, "symbolic link whose target does not exist"))
                    elif entry.is_dir():
                        # Following could loop or leave the root; not following leaves content unseen.
                        walked.problems.append(
                            ("scan.symlink_directory", path, f"symbolic link to a directory ({os.readlink(entry.path)})")
                        )
                    else:
                        _consider_file(path, walked)
                elif entry.is_dir(follow_symlinks=False):
                    reason = exclusion_reason(entry.path, entry.name)
                    if reason:
                        walked.excluded.append((path, reason))
                    else:
                        pending.append(entry.path)
                else:
                    _consider_file(path, walked)
            except OSError as exc:
                walked.problems.append(("scan.unreadable_file", path, _reason(exc)))
    walked.files.sort()
    walked.excluded.sort()
    return walked


def _consider_file(path: Path, walked: Walked) -> None:
    try:
        mode = path.stat().st_mode
    except OSError as exc:
        walked.problems.append(("scan.unreadable_file", path, _reason(exc)))
        return
    if stat.S_ISREG(mode):
        walked.files.append(path)
    else:
        walked.special_files += 1  # opening a FIFO or device could block forever


def _reason(exc: OSError) -> str:
    return exc.strerror or exc.__class__.__name__

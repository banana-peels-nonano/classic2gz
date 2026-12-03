"""Command-line entry point.

Exit codes of ``scan``:

    0  clean       nothing found, and the inspection was complete
    1  findings    Gazebo Classic usage found (the inspection may also have gaps)
    2  usage       bad arguments or a path that does not exist; nothing was scanned
    3  incomplete  nothing found, but something could not be inspected or decided
    4  error       classic2gz itself failed; the result is not to be trusted

Exit codes of ``migrate``:

    0  nothing to do, or (with --write) the file was rewritten
    1  preview only: changes are available and were not written
    2  usage       bad arguments, a missing file, or a bridge file that would be overwritten
    3  refused     the file could not be migrated safely and was left untouched
    4  error       classic2gz itself failed; nothing was written
"""

from __future__ import annotations

import argparse
import os
import shutil
import sys
import tempfile
from pathlib import Path

from classic2gz import __version__
from classic2gz.bridge import render as render_bridge
from classic2gz.findings import Status
from classic2gz.migrate import MigrationRefused, migrate_file
from classic2gz.report import (
    render_json,
    render_migration,
    render_shared_bridge,
    render_text,
)
from classic2gz.scan import scan_path

EXIT_CLEAN = 0
EXIT_FINDINGS = 1
EXIT_USAGE = 2
EXIT_INCOMPLETE = 3
EXIT_ERROR = 4
EXIT_CHANGES_PENDING = 1
EXIT_REFUSED = 3

_MODEL_SUFFIXES = (".urdf", ".xacro", ".sdf", ".world", ".gazebo", ".xml")

_STATUS_EXIT = {Status.CLEAN: EXIT_CLEAN, Status.FINDINGS: EXIT_FINDINGS, Status.INCOMPLETE: EXIT_INCOMPLETE}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="classic2gz",
        description="Scan and migrate ROS 2 packages from Gazebo Classic to the new Gazebo.",
    )
    parser.add_argument("--version", action="version", version=f"classic2gz {__version__}")
    commands = parser.add_subparsers(dest="command", required=True)

    scan = commands.add_parser(
        "scan",
        help="list every Gazebo Classic usage under a path (read-only)",
        epilog="exit codes: 0 clean, 1 findings, 2 usage error, 3 incomplete inspection, 4 internal error",
    )
    scan.add_argument("path", nargs="?", default=".", help="file or directory to scan (default: current directory)")
    scan.add_argument("--format", choices=("text", "json"), default="text", help="output format (default: text)")
    scan.add_argument(
        "--ignore",
        action="append",
        default=[],
        metavar="CODE",
        help="stop counting items with this code or below it, e.g. material or plugin.unverified; "
        "they stay in the report under 'Ignored' (repeatable)",
    )
    scan.add_argument(
        "--modern-plugin",
        action="append",
        default=[],
        metavar="LIBRARY",
        help="declare a custom plugin library, e.g. libmy_plugin.so, as already built for the new Gazebo; "
        "the declaration is recorded in the report (repeatable)",
    )
    scan.add_argument(
        "--exit-zero",
        action="store_true",
        help="exit 0 for findings and incomplete inspections; usage and internal errors keep their codes",
    )

    migrate = commands.add_parser(
        "migrate",
        help="rewrite the supported Gazebo Classic plugins in model files (preview unless --write)",
        epilog="exit codes: 0 nothing to do or written, 1 preview with changes pending, 2 usage error, "
        "3 refused (no file changed), 4 internal error",
    )
    migrate.add_argument(
        "file", nargs="+",
        help="a URDF, xacro or SDF file; several files of one robot share one bridge file (needs --bridge)",
    )
    migrate.add_argument("--write", action="store_true", help="rewrite the files in place and write the bridge file")
    migrate.add_argument(
        "--bridge",
        metavar="PATH",
        help="where to write the ros_gz_bridge configuration (default for one file: next to it, NAME.bridge.yaml)",
    )
    migrate.add_argument("--force", action="store_true", help="overwrite an existing bridge file")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)  # argparse exits with 2 on bad arguments
    try:
        return _migrate(args) if args.command == "migrate" else _scan(args)
    except Exception as exc:
        if os.environ.get("CLASSIC2GZ_DEBUG"):
            raise
        print(
            f"classic2gz: internal error: {type(exc).__name__}: {exc}\n"
            "No result was produced. Set CLASSIC2GZ_DEBUG=1 for a traceback and please report it.",
            file=sys.stderr,
        )
        return EXIT_ERROR


def _scan(args) -> int:
    try:
        result = scan_path(Path(args.path), ignore=tuple(args.ignore), modern_plugins=tuple(args.modern_plugin))
    except FileNotFoundError:
        print(f"classic2gz: path not found: {args.path}", file=sys.stderr)
        return EXIT_USAGE
    code = EXIT_CLEAN if args.exit_zero else _STATUS_EXIT[result.status]
    try:
        sys.stdout.write(render_json(result) if args.format == "json" else render_text(result))
        sys.stdout.flush()
    except BrokenPipeError:
        # The reader went away (`classic2gz scan | head`). The scan itself finished, so its code stands.
        try:
            os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        except (OSError, ValueError, AttributeError):
            pass
    return code


def default_bridge_path(model: Path) -> Path:
    """robot.urdf.xacro -> robot.bridge.yaml, next to the model."""
    name = model.name
    while name.lower().endswith(_MODEL_SUFFIXES):
        name = name[: name.rfind(".")]
    return model.with_name(f"{name or model.name}.bridge.yaml")


def _migrate(args) -> int:
    models = [Path(name) for name in args.file]
    for model, name in zip(models, args.file):
        if not model.is_file():
            print(f"classic2gz: not a file: {name}", file=sys.stderr)
            return EXIT_USAGE
    if len({model.resolve() for model in models}) < len(models):
        print("classic2gz: the same file is named twice", file=sys.stderr)
        return EXIT_USAGE
    if len(models) > 1 and not args.bridge:
        print("classic2gz: several files share one bridge file; say where it goes with --bridge PATH", file=sys.stderr)
        return EXIT_USAGE
    bridge_path = Path(args.bridge) if args.bridge else default_bridge_path(models[0])

    results = []
    for model, name in zip(models, args.file):
        try:
            results.append(migrate_file(model))
        except MigrationRefused as refusal:
            unchanged = "no file was changed" if len(models) > 1 else "it was not changed"
            print(f"classic2gz: {name} cannot be migrated, so {unchanged}: {refusal}", file=sys.stderr)
            return EXIT_REFUSED

    entries = [entry for result in results for entry in result.bridge]
    bridge_text = render_bridge(entries, ", ".join(model.name for model in models))
    changed = [(model, result) for model, result in zip(models, results) if result.changed]
    write = args.write and bool(changed)
    if write:
        # A symlinked model is rewritten where it really lives, so the link stays a link.
        targets = [model.resolve() for model, _ in changed]
        problem = _bridge_problem(bridge_path, targets, bridge_text, args.force)
        if problem is not None:
            print(f"classic2gz: {problem}; nothing was written.", file=sys.stderr)
            return EXIT_USAGE
        try:
            # The bridge file first: should a later step fail, the models are still Classic
            # and the next run starts from the same place.
            _write_all([(bridge_path, bridge_text)]
                       + [(target, result.migrated) for target, (_, result) in zip(targets, changed)])
        except _WriteFailed as failure:
            print(f"classic2gz: {failure}", file=sys.stderr)
            return EXIT_REFUSED

    if len(results) == 1:
        report = render_migration(results[0], written=write, bridge_path=str(bridge_path))
    else:
        report = "\n".join(render_migration(result, written=write, bridge_path=str(bridge_path), bridge=False)
                           for result in results)
        report += render_shared_bridge(entries, written=write, bridge_path=str(bridge_path),
                                       bridge_text=bridge_text, files=len(changed))
    try:
        sys.stdout.write(report)
        sys.stdout.flush()
    except BrokenPipeError:
        try:
            os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        except (OSError, ValueError, AttributeError):
            pass
    if changed and not write:
        return EXIT_CHANGES_PENDING
    return EXIT_CLEAN


def _bridge_problem(bridge_path: Path, models: list[Path], bridge_text: str, force: bool) -> str | None:
    """Why the bridge file cannot be written, checked before anything is touched."""
    if bridge_path.is_dir():
        return f"{bridge_path} is a directory, not a place for the bridge file"
    if not bridge_path.parent.is_dir():
        return f"the directory {bridge_path.parent} for the bridge file does not exist"
    if bridge_path.exists():
        if bridge_path.resolve() in models:
            return "the bridge file and a model file are the same file"
        try:
            same = bridge_path.read_bytes() == bridge_text.encode("utf-8")
        except OSError as exc:
            return f"{bridge_path} cannot be read ({exc.strerror})"
        if not same and not force:
            return (f"{bridge_path} already exists and differs. Use --force to overwrite it or --bridge to "
                    "choose another path")
    return None


class _WriteFailed(Exception):
    pass


def _write_all(files: list[tuple[Path, str]]) -> None:
    """Write every file or none: all are staged as temporary files before the first one is replaced."""
    staged: list[tuple[str, Path]] = []
    for path, text in files:
        try:
            staged.append((_stage(path, text), path))
        except OSError as exc:
            for temporary, _ in staged:
                _discard(temporary)
            raise _WriteFailed(f"could not write {path} ({exc.strerror}). Nothing was changed.") from exc
    done: list[Path] = []
    for temporary, path in staged:
        try:
            os.replace(temporary, path)
            done.append(path)
        except OSError as exc:
            for other, _ in staged:
                _discard(other)
            already = f" {', '.join(str(p) for p in done)} had already been written." if done else " Nothing was changed."
            raise _WriteFailed(f"could not replace {path} ({exc.strerror}).{already}") from exc


def _stage(path: Path, text: str) -> str:
    """The new content in a temporary file next to its destination, with the destination's permissions."""
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp")
    try:
        with os.fdopen(handle, "w", encoding="utf-8", newline="") as stream:
            stream.write(text)
        if path.exists():
            shutil.copymode(path, temporary)
        else:
            umask = os.umask(0)
            os.umask(umask)
            os.chmod(temporary, 0o666 & ~umask)  # mkstemp creates 0600; a new file should follow the umask
    except BaseException:
        _discard(temporary)
        raise
    return temporary


def _discard(temporary: str) -> None:
    try:
        os.unlink(temporary)
    except OSError:
        pass

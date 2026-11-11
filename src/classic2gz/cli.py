"""Command-line entry point.

Exit codes of ``scan``:

    0  clean       nothing found, and the inspection was complete
    1  findings    Gazebo Classic usage found (the inspection may also have gaps)
    2  usage       bad arguments or a path that does not exist; nothing was scanned
    3  incomplete  nothing found, but something could not be inspected or decided
    4  error       classic2gz itself failed; the result is not to be trusted
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from classic2gz import __version__
from classic2gz.findings import Status
from classic2gz.report import render_json, render_text
from classic2gz.scan import scan_path

EXIT_CLEAN = 0
EXIT_FINDINGS = 1
EXIT_USAGE = 2
EXIT_INCOMPLETE = 3
EXIT_ERROR = 4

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
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)  # argparse exits with 2 on bad arguments
    try:
        return _scan(args)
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

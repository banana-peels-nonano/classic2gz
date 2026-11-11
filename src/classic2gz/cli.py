"""Command-line entry point."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from classic2gz import __version__
from classic2gz.report import render_json, render_text
from classic2gz.scan import scan_path

EXIT_CLEAN = 0
EXIT_FINDINGS = 1
EXIT_USAGE = 2


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="classic2gz",
        description="Scan and migrate ROS 2 packages from Gazebo Classic to the new Gazebo.",
    )
    parser.add_argument("--version", action="version", version=f"classic2gz {__version__}")
    commands = parser.add_subparsers(dest="command", required=True)

    scan = commands.add_parser("scan", help="list every Gazebo Classic usage under a path (read-only)")
    scan.add_argument("path", nargs="?", default=".", help="file or directory to scan (default: current directory)")
    scan.add_argument("--format", choices=("text", "json"), default="text", help="output format (default: text)")
    scan.add_argument(
        "--ignore",
        action="append",
        default=[],
        metavar="CODE",
        help="drop findings with this code or below it, e.g. material or plugin.custom (repeatable)",
    )
    scan.add_argument("--exit-zero", action="store_true", help="exit 0 even when findings exist")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "scan":
        return _scan(args)
    return EXIT_USAGE  # unreachable: argparse rejects unknown commands


def _scan(args) -> int:
    try:
        result = scan_path(Path(args.path), ignore=tuple(args.ignore))
    except FileNotFoundError:
        print(f"classic2gz: path not found: {args.path}", file=sys.stderr)
        return EXIT_USAGE
    sys.stdout.write(render_json(result) if args.format == "json" else render_text(result))
    if result.clean or args.exit_zero:
        return EXIT_CLEAN
    return EXIT_FINDINGS

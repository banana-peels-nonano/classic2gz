"""Data model shared by every command: what was found, where, and how hard it is to fix."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class Effort(str, Enum):
    """How much human work a finding needs. The order is least to most."""

    AUTO = "auto"  # `classic2gz migrate` rewrites it
    ASSISTED = "assisted"  # exact replacement is known; a human applies or reviews it
    MANUAL = "manual"  # no known mapping; needs porting by hand


@dataclass(frozen=True)
class Finding:
    path: str  # relative to the scan root, POSIX separators
    line: int  # 1-based; 0 when unknown
    code: str  # stable identifier, e.g. "plugin.diff_drive"
    effort: Effort
    found: str  # what is in the file
    action: str  # what to do about it
    doc: str = ""  # link to the source for the mapping

    def to_dict(self) -> dict:
        return {
            "path": self.path,
            "line": self.line,
            "code": self.code,
            "effort": self.effort.value,
            "found": self.found,
            "action": self.action,
            "doc": self.doc,
        }


@dataclass
class ScanResult:
    root: str
    files_scanned: int = 0
    findings: list[Finding] = field(default_factory=list)
    skipped: list[tuple[str, str]] = field(default_factory=list)  # (path, reason)

    def counts(self) -> dict[str, int]:
        counts = {effort.value: 0 for effort in Effort}
        for finding in self.findings:
            counts[finding.effort.value] += 1
        return counts

    @property
    def clean(self) -> bool:
        """True only when nothing was found and nothing had to be skipped."""
        return not self.findings and not self.skipped

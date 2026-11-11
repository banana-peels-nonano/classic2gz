"""Data model shared by every command: what was found, where, and what it means.

The scanner contract, in one place:

* An item is either Gazebo Classic usage (``auto``, ``assisted``, ``manual``)
  or something the scanner could not decide (``unresolved``).
* Ignoring an item never deletes it. It stays in the result, marked with the
  rule that ignored it, and stops counting toward the status.
* The status is ``findings`` if any Classic usage is active, otherwise
  ``incomplete`` if anything is unresolved or nothing was inspected at all,
  otherwise ``clean``. "Clean" is only ever claimed for a complete inspection.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class Label(str, Enum):
    AUTO = "auto"  # Classic usage; `classic2gz migrate` is designed to rewrite it
    ASSISTED = "assisted"  # Classic usage; exact replacement known, a human applies or reviews it
    MANUAL = "manual"  # Classic usage; no known mapping, needs porting by hand
    UNRESOLVED = "unresolved"  # the scanner could not decide; a human has to look


class Status(str, Enum):
    CLEAN = "clean"
    FINDINGS = "findings"
    INCOMPLETE = "incomplete"


@dataclass(frozen=True)
class Finding:
    path: str  # relative to the scan root, POSIX separators
    line: int  # 1-based; 0 when the item is about a whole file or directory
    code: str  # stable identifier, e.g. "plugin.diff_drive"
    label: Label
    found: str  # what is in the file
    action: str  # what to do about it
    doc: str = ""  # link to the source for the mapping
    context: str = ""  # why the item is conditional or uncertain, if it is
    ignored_by: str = ""  # the --ignore entry that matched, if any

    @property
    def is_classic(self) -> bool:
        return self.label is not Label.UNRESOLVED

    def to_dict(self) -> dict:
        data = {
            "path": self.path,
            "line": self.line,
            "code": self.code,
            "label": self.label.value,
            "found": self.found,
            "action": self.action,
            "doc": self.doc,
            "context": self.context,
        }
        if self.ignored_by:
            data["ignored_by"] = self.ignored_by
        return data


@dataclass
class Scope:
    """What the scan did and did not look at. Reported so that 'clean' can be audited."""

    files_analysed: int = 0  # parsed by a dedicated scanner
    files_screened: int = 0  # other text files, searched for Classic markers only
    not_inspected: dict[str, int] = field(default_factory=dict)  # reason -> file count
    excluded_dirs: list[tuple[str, str]] = field(default_factory=list)  # (path, reason)
    modern_plugins: list[dict] = field(default_factory=list)  # custom plugins accepted as new-Gazebo, with basis
    includes_not_followed: list[tuple[str, int, str]] = field(default_factory=list)  # (path, line, target)

    @property
    def files_inspected(self) -> int:
        return self.files_analysed + self.files_screened

    def skip(self, reason: str) -> None:
        self.not_inspected[reason] = self.not_inspected.get(reason, 0) + 1


@dataclass
class ScanResult:
    root: str
    items: list[Finding] = field(default_factory=list)  # everything, ignored items included
    scope: Scope = field(default_factory=Scope)
    unused_ignores: list[str] = field(default_factory=list)

    @property
    def findings(self) -> list[Finding]:
        return [i for i in self.items if i.is_classic and not i.ignored_by]

    @property
    def unresolved(self) -> list[Finding]:
        return [i for i in self.items if not i.is_classic and not i.ignored_by]

    @property
    def ignored(self) -> list[Finding]:
        return [i for i in self.items if i.ignored_by]

    @property
    def complete(self) -> bool:
        """True when every file in scope was inspected and every item could be decided."""
        return self.scope.files_inspected > 0 and not self.unresolved

    @property
    def status(self) -> Status:
        if self.findings:
            return Status.FINDINGS
        return Status.CLEAN if self.complete else Status.INCOMPLETE

    def counts(self) -> dict[str, int]:
        counts = {label.value: 0 for label in Label}
        for item in self.items:
            if not item.ignored_by:
                counts[item.label.value] += 1
        counts["ignored"] = len(self.ignored)
        return counts

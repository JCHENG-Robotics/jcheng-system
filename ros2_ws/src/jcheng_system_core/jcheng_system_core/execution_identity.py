"""Execution-id and uncertain-lease recovery primitives (D19).

The donor bug: RESS returned a uint64 ``sequence_id`` (2^63 =
9223372036854775808); the SQLite INTEGER column silently overflowed, the record
stayed ``submitting`` and the lease became ``uncertain``.

The portable rules:
- execution ids are canonical decimal TEXT in ``0..2^64-1``, never SQLite
  INTEGER;
- a failed registry update is an error, not swallowed;
- an ``uncertain`` lease is only recovered with the exact record/execution ids,
  terminal + measured + quiet evidence, joint delta <= 0.02 rad, and no other
  open execution under that lease.

Provenance: A16 D19; JCR_MMR_002-Agent PROJECT_STATUS 4.5.4-4.5.5; MVE phase1-d19.
Not wired to authority/storage yet; see docs/EXECUTION-IDENTITY.md.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

UINT64_MAX = 2**64 - 1
DEFAULT_MAX_JOINT_DELTA_RAD = 0.02


class ExecutionIdError(ValueError):
    """An execution id is not a canonical uint64 decimal string."""


@dataclass(frozen=True, order=True)
class ExecutionId:
    """A uint64 execution id stored and compared as canonical decimal text."""

    value: int

    def __post_init__(self) -> None:
        if isinstance(self.value, bool) or not isinstance(self.value, int):
            raise ExecutionIdError("execution id must be an integer")
        if not 0 <= self.value <= UINT64_MAX:
            raise ExecutionIdError(
                f"execution id {self.value} outside 0..2^64-1"
            )

    @classmethod
    def parse(cls, raw: Any) -> "ExecutionId":
        if isinstance(raw, bool):
            raise ExecutionIdError("bool is not an execution id")
        if isinstance(raw, int):
            return cls(raw)
        if not isinstance(raw, str):
            raise ExecutionIdError(f"unsupported execution id type {type(raw).__name__}")
        text = raw.strip()
        if not text or not text.isdigit():
            raise ExecutionIdError(f"execution id {raw!r} is not decimal text")
        return cls(int(text))

    def to_text(self) -> str:
        return str(self.value)

    def __str__(self) -> str:
        return self.to_text()


@dataclass(frozen=True)
class RecoveryEvidence:
    """Evidence for resolving one uncertain lease."""

    record_id: str
    execution_id: ExecutionId
    lease_state: str
    terminal: bool
    measured_completion: bool
    quiet: bool
    joint_delta_rad: float
    other_open_executions: int = 0
    evidence_sha256: str = ""


@dataclass(frozen=True)
class RecoveryAssessment:
    ok: bool
    reasons: tuple[str, ...]


def assess_uncertain_lease_recovery(
    evidence: RecoveryEvidence,
    *,
    max_joint_delta_rad: float = DEFAULT_MAX_JOINT_DELTA_RAD,
) -> RecoveryAssessment:
    """Return whether one uncertain lease may be resolved; never mutates state."""
    reasons: list[str] = []
    if not evidence.record_id:
        reasons.append("RECORD_ID_MISSING")
    if evidence.lease_state != "uncertain":
        reasons.append("LEASE_NOT_UNCERTAIN")
    if not evidence.terminal:
        reasons.append("NOT_TERMINAL")
    if not evidence.measured_completion:
        reasons.append("NOT_MEASURED_COMPLETION")
    if not evidence.quiet:
        reasons.append("NOT_QUIET")
    if (
        not math.isfinite(evidence.joint_delta_rad)
        or evidence.joint_delta_rad < 0.0
        or evidence.joint_delta_rad > max_joint_delta_rad
    ):
        reasons.append("JOINT_DELTA")
    if evidence.other_open_executions != 0:
        reasons.append("OTHER_OPEN_EXECUTIONS")
    if not (
        evidence.evidence_sha256.startswith("sha256:")
        and len(evidence.evidence_sha256) == 71
    ):
        reasons.append("EVIDENCE_MISSING")
    return RecoveryAssessment(ok=not reasons, reasons=tuple(reasons))

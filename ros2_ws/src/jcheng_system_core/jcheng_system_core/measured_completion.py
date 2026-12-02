"""Measured completion evidence for a streaming plan (R3e3d).

A plan reaching its final segment is not the same as the arm reaching the
target. This module ports the field-hardened completion rules from the
owner-authorized 3PI tree (ti5robot R3.6.6, 2026-11-10 field patch):

* ``src/control/whole_robot_control_scheduler.cpp`` — a COMPLETED verdict is
  only meaningful on a new, healthy measured sample; a frozen or stale sample
  must never accumulate dwell.
* ``src/control/whole_robot_control_motion.cpp`` — a target already inside the
  completion tolerance still needs motion evidence unless it is an exact no-op.

The policy is ROS-free and has no clock of its own. Every observation carries
both the measured sample stamp and the executor clock reading that delivered
it, so freshness and dwell stay in one clock domain.

Evidence is deliberately fail-closed: missing velocity, an unknown position
source, an incomplete validity mask, or an unavailable pre-dispatch reference
blocks completion instead of weakening the gate.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence


# The field policy defaults (3PI ``whole_robot.conf`` / manager defaults):
# 0.02 rad, 0.05 rad/s, 100 ms dwell, 200 ms arm feedback stale limit.
DEFAULT_TOLERANCE_RAD = 0.02
DEFAULT_VELOCITY_LIMIT_RAD_S = 0.05
DEFAULT_DWELL_S = 0.1
DEFAULT_MAX_SAMPLE_AGE_S = 0.2

# A target within this distance of the pre-dispatch pose is an exact no-op.
EXACT_NOOP_EPSILON_RAD = 1e-6
# Small non-zero motion that must be observed before an already-in-tolerance
# target may be declared reached.
MOTION_EVIDENCE_EPSILON_RAD = 5e-4

QUALITY_UNKNOWN = 0
QUALITY_MEASURED = 1
QUALITY_SIMULATED = 2

JOINT_WIDTH = 7
FULL_VALID_MASK = (1 << JOINT_WIDTH) - 1


class CompletionEvidence(str, Enum):
    """The strongest measured-completion claim for the latest observation."""

    NONE = "NONE"
    REACHED = "REACHED"
    NO_MOTION_REQUIRED = "NO_MOTION_REQUIRED"


@dataclass(frozen=True)
class MeasuredSample:
    """One measured sample delivered with an executor-clock reading."""

    position: tuple[float, ...]
    velocity: tuple[float, ...]
    stamp_ns: int
    now_ns: int
    quality: int = QUALITY_MEASURED
    valid_mask: int = FULL_VALID_MASK


@dataclass(frozen=True)
class MeasuredCompletionConfig:
    tolerance_rad: float = DEFAULT_TOLERANCE_RAD
    velocity_limit_rad_s: float = DEFAULT_VELOCITY_LIMIT_RAD_S
    dwell_s: float = DEFAULT_DWELL_S
    max_sample_age_s: float = DEFAULT_MAX_SAMPLE_AGE_S
    motion_evidence_epsilon_rad: float = MOTION_EVIDENCE_EPSILON_RAD
    exact_noop_epsilon_rad: float = EXACT_NOOP_EPSILON_RAD
    width: int = JOINT_WIDTH

    def __post_init__(self) -> None:
        if self.width <= 0:
            raise ValueError("width must be positive")
        for name in (
            "tolerance_rad",
            "velocity_limit_rad_s",
            "dwell_s",
            "max_sample_age_s",
            "motion_evidence_epsilon_rad",
            "exact_noop_epsilon_rad",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        if self.tolerance_rad <= 0.0:
            raise ValueError("tolerance_rad must be positive")
        if self.velocity_limit_rad_s <= 0.0:
            raise ValueError("velocity_limit_rad_s must be positive")
        if self.dwell_s <= 0.0:
            raise ValueError("dwell_s must be positive")
        if self.max_sample_age_s <= 0.0:
            raise ValueError("max_sample_age_s must be positive")
        if self.exact_noop_epsilon_rad >= self.motion_evidence_epsilon_rad:
            raise ValueError(
                "exact_noop_epsilon_rad must be smaller than "
                "motion_evidence_epsilon_rad"
            )


class MeasuredCompletionTracker:
    """Track one plan target against a stream of measured samples.

    ``start`` captures the pre-dispatch reference (or records that it was
    unavailable). ``observe`` returns the current evidence and updates dwell.
    A sample that fails any gate restarts dwell and never advances the
    "last sample" cursor, so a frozen stamp cannot satisfy the new-sample rule
    later.
    """

    def __init__(self, config: MeasuredCompletionConfig | None = None) -> None:
        self._config = config or MeasuredCompletionConfig()
        self._target: tuple[float, ...] = ()
        self._start: tuple[float, ...] | None = None
        self._start_valid = False
        self._requires_motion_evidence = True
        self._no_motion_required = False
        self._motion_evidence = False
        self._last_sample_ns = 0
        self._reached_since_ns = 0
        self._evidence = CompletionEvidence.NONE
        self._reason = "not_started"

    # -- lifecycle -------------------------------------------------------

    def start(
        self,
        target: Sequence[float],
        start_position: Sequence[float] | None = None,
    ) -> None:
        """Capture the target and the pre-dispatch measured reference."""

        target_tuple = tuple(float(value) for value in target)
        self._target = target_tuple
        self._start = None
        self._start_valid = False
        self._requires_motion_evidence = True
        self._no_motion_required = False
        self._motion_evidence = False
        self._last_sample_ns = 0
        self._reached_since_ns = 0
        self._evidence = CompletionEvidence.NONE

        if len(target_tuple) != self._config.width:
            self._reason = "target_width"
            return
        if any(not math.isfinite(value) for value in target_tuple):
            self._reason = "target_non_finite"
            return

        start_tuple = (
            None
            if start_position is None
            else tuple(float(value) for value in start_position)
        )
        if start_tuple is None or len(start_tuple) != self._config.width:
            # A missing or malformed start means "evidence required but
            # unavailable": completion stays blocked (fail closed).
            self._reason = "start_unavailable"
            return
        if any(not math.isfinite(value) for value in start_tuple):
            self._reason = "start_non_finite"
            return

        self._start = start_tuple
        self._start_valid = True
        deltas = [
            abs(target_tuple[index] - start_tuple[index])
            for index in range(self._config.width)
        ]
        within_tolerance = all(
            delta <= self._config.tolerance_rad for delta in deltas
        )
        exact_noop = all(
            delta <= self._config.exact_noop_epsilon_rad for delta in deltas
        )
        self._no_motion_required = within_tolerance and exact_noop
        # Outside tolerance the displacement itself proves motion. Inside
        # tolerance but not an exact no-op, only a measured move can prove the
        # command executed.
        self._requires_motion_evidence = within_tolerance and not exact_noop
        self._reason = "waiting_for_sample"

    def observe(self, sample: MeasuredSample) -> CompletionEvidence:
        """Consume one measured sample and return the current evidence."""

        if not self._target:
            self._reason = "not_started"
            self._evidence = CompletionEvidence.NONE
            return self._evidence
        if len(self._target) != self._config.width:
            self._reason = "target_width"
            self._evidence = CompletionEvidence.NONE
            return self._evidence

        config = self._config
        if not self._fresh_and_healthy(sample):
            self._reset_dwell()
            return self._evidence

        # A completion verdict is only meaningful on a new sample. A repeated
        # stamp is a frozen observation, not new evidence.
        if sample.stamp_ns <= self._last_sample_ns:
            self._reset_dwell()
            self._reason = "sample_not_new"
            self._evidence = CompletionEvidence.NONE
            return self._evidence

        for index in range(config.width):
            if (
                abs(sample.position[index] - self._target[index])
                > config.tolerance_rad
            ):
                self._reset_dwell()
                self._reason = "outside_tolerance"
                self._evidence = CompletionEvidence.NONE
                return self._evidence
            if abs(sample.velocity[index]) > config.velocity_limit_rad_s:
                self._reset_dwell()
                self._reason = "velocity_above_limit"
                self._evidence = CompletionEvidence.NONE
                return self._evidence

        # Only a sample that passed every gate advances the cursor.
        self._last_sample_ns = sample.stamp_ns

        if self._requires_motion_evidence and not self._motion_evidence:
            if not self._start_valid or self._start is None:
                self._reset_dwell()
                self._reason = "motion_evidence_unavailable"
                self._evidence = CompletionEvidence.NONE
                return self._evidence
            moved = any(
                abs(sample.position[index] - self._start[index])
                > config.motion_evidence_epsilon_rad
                for index in range(config.width)
            )
            if not moved:
                self._reset_dwell()
                self._reason = "motion_evidence_missing"
                self._evidence = CompletionEvidence.NONE
                return self._evidence
            self._motion_evidence = True

        if self._reached_since_ns == 0:
            self._reached_since_ns = sample.now_ns
        dwell_ns = int(config.dwell_s * 1_000_000_000)
        if sample.now_ns - self._reached_since_ns < dwell_ns:
            self._reason = "dwell"
            self._evidence = CompletionEvidence.NONE
            return self._evidence

        if self._no_motion_required:
            self._evidence = CompletionEvidence.NO_MOTION_REQUIRED
            self._reason = "no_motion_required"
        else:
            self._evidence = CompletionEvidence.REACHED
            self._reason = "reached"
        return self._evidence

    # -- accessors -------------------------------------------------------

    @property
    def evidence(self) -> CompletionEvidence:
        return self._evidence

    @property
    def reason(self) -> str:
        return self._reason

    @property
    def requires_motion_evidence(self) -> bool:
        return self._requires_motion_evidence

    @property
    def no_motion_required(self) -> bool:
        return self._no_motion_required

    # -- internals -------------------------------------------------------

    def _fresh_and_healthy(self, sample: MeasuredSample) -> bool:
        config = self._config
        if (
            len(sample.position) != config.width
            or len(sample.velocity) != config.width
        ):
            self._reason = "sample_width"
            self._evidence = CompletionEvidence.NONE
            return False
        if sample.quality not in (QUALITY_MEASURED, QUALITY_SIMULATED):
            self._reason = "sample_quality"
            self._evidence = CompletionEvidence.NONE
            return False
        if (sample.valid_mask & FULL_VALID_MASK) != FULL_VALID_MASK:
            self._reason = "sample_valid_mask"
            self._evidence = CompletionEvidence.NONE
            return False
        if sample.stamp_ns == 0 or sample.now_ns < sample.stamp_ns:
            self._reason = "sample_stamp"
            self._evidence = CompletionEvidence.NONE
            return False
        max_age_ns = int(config.max_sample_age_s * 1_000_000_000)
        if sample.now_ns - sample.stamp_ns > max_age_ns:
            self._reason = "sample_stale"
            self._evidence = CompletionEvidence.NONE
            return False
        for index in range(config.width):
            if not (
                math.isfinite(sample.position[index])
                and math.isfinite(sample.velocity[index])
            ):
                self._reason = "sample_non_finite"
                self._evidence = CompletionEvidence.NONE
                return False
        return True

    def _reset_dwell(self) -> None:
        self._reached_since_ns = 0

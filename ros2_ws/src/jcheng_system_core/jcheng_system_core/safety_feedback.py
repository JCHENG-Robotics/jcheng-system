"""RSH-05 — hardware safety feedback interface.

This module defines the *offline* contract between the software safety
supervisor and an independent hardware safety chain (physical E-stop, safety
relay, drive STO input, interlock). It models the feedback but does not talk to
any real device.

Hard rules encoded here:

* A software stop or latch is not proof of a physical stop.
* Missing, stale, invalid, unsupported or disconnected feedback is ``UNKNOWN``
  and must not authorize motion.
* Only an explicit, fresh ``RELEASED`` report from a trusted feedback source
  allows motion when the deployment requires hardware feedback.

A deployment that requires hardware feedback but has no trustworthy feedback
must fail closed. Mock/simulation leave ``require_hardware_safety_feedback``
off because they have no hardware chain at all.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class SafetyFeedbackState(str, Enum):
    RELEASED = "RELEASED"
    ACTIVE = "ACTIVE"          # physical E-stop pressed / safety circuit open
    UNKNOWN = "UNKNOWN"        # no trustworthy reading
    UNSUPPORTED = "UNSUPPORTED"  # the deployment has no such capability
    NOT_CONNECTED = "NOT_CONNECTED"


@dataclass(frozen=True)
class SafetyFeedback:
    state: SafetyFeedbackState
    stamp: float
    valid: bool = False
    source: str = ""

    def to_dict(self) -> dict[str, object]:
        return {
            "state": self.state.value,
            "stamp": self.stamp,
            "valid": self.valid,
            "source": self.source,
            # Never claim a physical stop from software evidence.
            "physical_stop_verified": False,
        }


UNKNOWN_FEEDBACK = SafetyFeedback(SafetyFeedbackState.UNKNOWN, 0.0, False, "")


class HardwareSafetyGate:
    """Fail-closed gate over hardware safety feedback."""

    def __init__(
        self,
        require: bool = True,
        timeout_s: float = 0.5,
        feedback: SafetyFeedback | None = None,
    ) -> None:
        if timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        self.require = bool(require)
        self.timeout_s = float(timeout_s)
        self._feedback = feedback or UNKNOWN_FEEDBACK

    def update(self, feedback: SafetyFeedback) -> None:
        self._feedback = feedback

    @property
    def feedback(self) -> SafetyFeedback:
        return self._feedback

    def evaluate(self, now: float) -> tuple[bool, str, str]:
        """Return ``(allowed, code, message)``. Deny is the default."""

        if not self.require:
            return True, "HARDWARE_SAFETY_NOT_REQUIRED", "backend does not require hardware safety feedback"
        fb = self._feedback
        if fb.state is SafetyFeedbackState.UNSUPPORTED:
            return False, "HARDWARE_SAFETY_UNSUPPORTED", "hardware safety feedback is unsupported"
        if fb.state is SafetyFeedbackState.NOT_CONNECTED:
            return False, "HARDWARE_SAFETY_NOT_CONNECTED", "hardware safety feedback is not connected"
        if fb.state is SafetyFeedbackState.UNKNOWN or not fb.valid:
            return False, "HARDWARE_SAFETY_UNKNOWN", "hardware safety feedback is unknown or invalid"
        if fb.state is SafetyFeedbackState.ACTIVE:
            return False, "HARDWARE_SAFETY_ACTIVE", "physical E-stop or safety circuit is active"
        if not math.isfinite(fb.stamp) or now - fb.stamp > self.timeout_s:
            return False, "HARDWARE_SAFETY_STALE", "hardware safety feedback is stale"
        return True, "HARDWARE_SAFETY_RELEASED", "hardware safety circuit reports released"

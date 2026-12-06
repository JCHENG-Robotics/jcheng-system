"""RSH-05 — hardware safety feedback interface (offline).

Invariants:
  RSH-INV-005  Unknown hardware safety feedback must not authorize motion.
  RSH-INV-015  Software E-stop is not proof of a physical stop.

This exercises the interface and the fail-closed gate only. It does not and
cannot verify a real safety circuit.
"""

from __future__ import annotations

from pathlib import Path

from jcheng_system_core.safety_feedback import (
    HardwareSafetyGate,
    SafetyFeedback,
    SafetyFeedbackState,
)
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock


def _gate(**kwargs) -> HardwareSafetyGate:
    return HardwareSafetyGate(**kwargs)


def test_unrequired_backend_allows_motion_without_feedback() -> None:
    allowed, code, _ = _gate(require=False).evaluate(0.0)
    assert allowed is True
    assert code == "HARDWARE_SAFETY_NOT_REQUIRED"


def test_required_backend_denies_every_non_released_state() -> None:
    for state in (
        SafetyFeedbackState.UNKNOWN,
        SafetyFeedbackState.UNSUPPORTED,
        SafetyFeedbackState.NOT_CONNECTED,
        SafetyFeedbackState.ACTIVE,
    ):
        gate = _gate(require=True, feedback=SafetyFeedback(state, 1.0, True))
        allowed, code, _ = gate.evaluate(1.0)
        assert allowed is False, state
        assert code.startswith("HARDWARE_SAFETY_")


def test_released_but_stale_feedback_is_denied() -> None:
    gate = _gate(
        require=True,
        timeout_s=0.5,
        feedback=SafetyFeedback(SafetyFeedbackState.RELEASED, 1.0, True),
    )
    assert gate.evaluate(1.4)[0] is True
    allowed, code, _ = gate.evaluate(2.0)
    assert allowed is False
    assert code == "HARDWARE_SAFETY_STALE"


def test_invalid_released_feedback_is_denied() -> None:
    gate = _gate(
        require=True,
        feedback=SafetyFeedback(SafetyFeedbackState.RELEASED, 1.0, valid=False),
    )
    assert gate.evaluate(1.0)[0] is False


def _stack(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def _require_gate(stack: MockStack) -> None:
    stack.safety.hardware_safety.require = True


def test_unknown_feedback_blocks_motion_before_publish(root: Path) -> None:
    stack = _stack(root)
    _require_gate(stack)
    lease = stack.lease()
    before = len(stack.hardware.commands)

    report = stack.arbiter.validate(stack.command(lease_id=lease.lease_id))

    assert not report.approved
    assert report.reason_code == "HARDWARE_SAFETY_UNKNOWN"
    assert len(stack.hardware.commands) == before


def test_released_fresh_feedback_allows_motion(root: Path) -> None:
    stack = _stack(root)
    _require_gate(stack)
    stack.safety.hardware_safety.update(
        SafetyFeedback(
            SafetyFeedbackState.RELEASED,
            stamp=stack.clock.now(),
            valid=True,
            source="fake_safety_adapter",
        )
    )
    lease = stack.lease()
    report = stack.arbiter.validate(stack.command(lease_id=lease.lease_id))
    assert report.approved, report.violations


def test_physical_stop_is_never_claimed_from_software_evidence() -> None:
    feedback = SafetyFeedback(SafetyFeedbackState.RELEASED, 1.0, True)
    assert feedback.to_dict()["physical_stop_verified"] is False

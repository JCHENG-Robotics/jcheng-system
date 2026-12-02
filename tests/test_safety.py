from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import pytest

from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock


def _armed(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def test_step_is_approved(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    report = stack.arbiter.validate(stack.command(lease_id=lease.lease_id))
    assert report.approved


def test_out_of_envelope_step_is_admitted(root: Path) -> None:
    # 2026-12-02 policy: the profile envelope is not a motion veto. piper_x
    # joint2 lower limit is 0.0, so a small negative target is just outside
    # it and still inside the step/start windows.
    stack = MockStack.build(root, clock=ManualClock(), robot="piper_x")
    stack.arm()
    lease = stack.lease()
    command = stack.command(
        lease_id=lease.lease_id,
        joint_names=["joint2"],
        target_positions=[-0.01],
    )
    report = stack.arbiter.validate(command)
    assert report.approved, report.violations


def test_non_finite_step_target_is_still_rejected(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    command = stack.command(
        lease_id=lease.lease_id,
        joint_names=["joint2"],
        target_positions=[float("nan")],
    )
    report = stack.arbiter.validate(command)
    assert not report.approved
    assert report.reason_code == ErrorCode.INVALID_COMMAND.value


def test_stale_state_latches(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    now = stack.clock.now()
    stack.safety.update_state(stack.hardware.state(now), now - 1.0)
    report = stack.arbiter.validate(stack.command(lease_id=lease.lease_id))
    assert report.reason_code == ErrorCode.STATE_STALE.value
    assert stack.safety.stop_latched


def test_wrong_profile_hash_rejects_arming(root: Path) -> None:
    stack = MockStack.build(root, clock=ManualClock())
    stack.sync_state()
    with pytest.raises(MotionRejected) as exc:
        stack.safety.arm(
            "operator",
            "checklist",
            stack.safety.limits.arm_confirm_phrase,
            stack.version,
            "sha256:" + "2" * 64,
        )
    assert exc.value.code == ErrorCode.PROFILE_HASH_MISMATCH.value
    assert stack.safety.state == "DISARMED"


def test_reset_does_not_require_a_phrase_by_default(root: Path) -> None:
    # Owner decision 2026-12-02: reset is accepted without the phrase.
    stack = _armed(root)
    stop = stack.arbiter.stop("operator", "reset drill")
    assert stop.accepted
    stack.sync_state()
    state = stack.safety.reset(
        "operator", "no phrase", "", stack.version, bus_ok=True
    )
    assert state.stop_latched is False
    assert state.state == "DISARMED"


def test_reset_phrase_guard_can_be_required(root: Path) -> None:
    stack = _armed(root)
    stack.safety.limits = replace(
        stack.safety.limits, require_reset_confirm_phrase=True
    )
    stack.arbiter.stop("operator", "reset drill")
    stack.sync_state()
    with pytest.raises(MotionRejected) as exc:
        stack.safety.reset(
            "operator", "wrong", "WRONG", stack.version, bus_ok=True
        )
    assert exc.value.code == ErrorCode.INVALID_COMMAND.value
    state = stack.safety.reset(
        "operator",
        "right",
        stack.safety.limits.reset_confirm_phrase,
        stack.version,
        bus_ok=True,
    )
    assert state.stop_latched is False

"""RSH-02 — measured-state trust boundary.

The confirmed gap was that ``MotionCommand.require_measured_state`` is
client-settable and validation honoured it, so a caller could skip the
bus-measured requirement. The requirement is now unconditional for every
kind except the open-loop base pulse.

Offline only: MockStack, no ROS, no device.
"""

from __future__ import annotations

from pathlib import Path

from jcheng_system_core.errors import ErrorCode
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock


def _armed(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def test_client_flag_cannot_skip_measured_state(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    stack.hardware.truth = "commanded"
    stack.sync_state()

    command = stack.command(
        lease_id=lease.lease_id, require_measured_state=False
    )
    report = stack.arbiter.validate(command)
    assert not report.approved
    assert report.reason_code == ErrorCode.STATE_STALE.value
    assert "measured state is required" in report.violations


def test_client_flag_is_irrelevant_when_truth_is_measured(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    command = stack.command(
        lease_id=lease.lease_id, require_measured_state=False
    )
    report = stack.arbiter.validate(command)
    assert report.approved, report.violations


def test_commanded_truth_is_rejected_at_execution_not_just_validation(
    root: Path,
) -> None:
    stack = _armed(root)
    lease = stack.lease()
    stack.hardware.truth = "commanded"
    stack.sync_state()
    before = len(stack.hardware.commands)

    result = stack.arbiter.execute(
        stack.command(lease_id=lease.lease_id, require_measured_state=False)
    )

    assert result.outcome == "REJECTED"
    assert len(stack.hardware.commands) == before, "no command may reach the bus"


def test_simulated_truth_is_not_accepted_as_measured(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    for truth in ("simulated", "replayed", "estimated", "desired"):
        stack.hardware.truth = truth
        stack.sync_state()
        report = stack.arbiter.validate(stack.command(lease_id=lease.lease_id))
        assert not report.approved, truth
        assert report.reason_code == ErrorCode.STATE_STALE.value

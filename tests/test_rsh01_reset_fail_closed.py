"""RSH-01 — fail-closed reset.

Invariants:
  RSH-INV-001  Unknown bus health must not clear a stop latch.
  RSH-INV-011  Reset must not implicitly authorize motion.

Offline only: MockStack / SafetySupervisor, no ROS, no device.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from jcheng_system_core.bus_health import bus_health, bus_health_ok
from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock


def _armed(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def _latched(root: Path, code: str = ErrorCode.SAFETY_STOP_LATCHED.value) -> MockStack:
    stack = _armed(root)
    stack.safety.latch(code, "injected stop for reset test")
    stack.sync_state()
    return stack


def _reset(stack: MockStack, bus_ok):
    return stack.safety.reset(
        operator_id="operator",
        reason="rsh-01",
        confirm_phrase=stack.safety.limits.reset_confirm_phrase,
        contract=stack.version,
        bus_ok=bus_ok,
    )


@pytest.mark.parametrize("bus_ok", [None, False])
def test_unknown_or_bad_bus_cannot_clear_a_latch(root: Path, bus_ok) -> None:
    stack = _latched(root)
    with pytest.raises(MotionRejected):
        _reset(stack, bus_ok)
    assert stack.safety.current_state().stop_latched is True


def test_positive_bus_confirmation_clears_a_latch(root: Path) -> None:
    stack = _latched(root)
    state = _reset(stack, True)
    assert state.stop_latched is False
    assert state.state == "DISARMED"


def test_protective_bus_latch_also_requires_a_bus_check(root: Path) -> None:
    # A bus-failure PROTECTIVE latch does not set unknown_latched. The old
    # implementation only consulted bus_ok for unknown outcomes, so this reset
    # went through without any bus read. It must now be refused.
    stack = _latched(root, ErrorCode.BUS_READ_FAILED.value)
    assert stack.safety.unknown_latched is False
    with pytest.raises(MotionRejected):
        _reset(stack, None)
    assert stack.safety.current_state().stop_latched is True


def test_reset_does_not_grant_motion_authority(root: Path) -> None:
    stack = _latched(root)
    _reset(stack, True)
    lease = stack.lease()
    # The supervisor is DISARMED after reset; a motion must still be refused.
    command = stack.command(lease_id=lease.lease_id)
    result = stack.arbiter.execute(command)
    assert result.outcome == "REJECTED"
    assert result.reason_code in {
        ErrorCode.SYSTEM_DISARMED.value,
        ErrorCode.SAFETY_STOP_LATCHED.value,
    }


def test_reset_bumps_generation_so_old_leases_stay_dead(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    before = stack.safety.current_state().safety_generation
    stack.arbiter.stop("operator", "stop for generation test")
    stack.sync_state()
    _reset(stack, True)
    assert stack.safety.current_state().safety_generation > before
    assert not stack.authority.check(lease.lease_id, "arm", holder="operator").ok


def test_bus_health_helper_is_fail_closed() -> None:
    class Healthy:
        def bus_health(self):
            return "healthy"

    class Unhealthy:
        def bus_health(self):
            return "unhealthy"

    class Unknown:
        def bus_health(self):
            return "unknown"

    class Raises:
        def bus_health(self):
            raise RuntimeError("probe blew up")

    class NoProbe:
        pass

    class FalseFlag:
        bus_failed = False

    assert bus_health_ok(Healthy()) is True
    for bridge in (Unhealthy(), Unknown(), Raises(), NoProbe(), None):
        assert bus_health_ok(bridge) is False
    # A bare `bus_failed=False` is weaker evidence than healthy, but is the
    # legacy contract for the in-process mock; it is not `unknown`.
    assert bus_health(FalseFlag()) == "healthy"
    assert bus_health(NoProbe()) == "unknown"


def test_mock_bus_failure_reaches_the_reset_path(root: Path) -> None:
    stack = _latched(root)
    stack.hardware.set_bus_failure(True)
    assert bus_health_ok(stack.hardware) is False
    with pytest.raises(MotionRejected):
        _reset(stack, bus_health_ok(stack.hardware))
    assert stack.safety.current_state().stop_latched is True

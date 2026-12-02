"""SYS-003/SYS-004: honest stop outcome and measured-hold envelope.

These tests are offline fault injection: no CAN socket, no robot, no motion
command is sent to hardware. The fake bridge records every hold/quick-stop
call so the stop result can be checked against what actually happened.
"""

from __future__ import annotations

from collections import deque
import math

from jcheng_system_core.errors import ErrorCode

from test_piper_executor import (  # noqa: F401 - shared fixtures
    FakePiperBridge,
    START_DEG,
    _setup,
)


class StopOutcomeBridge(FakePiperBridge):
    def __init__(self, profile, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(profile, **kwargs)
        self.fail_hold_pose = False
        self.fail_quick_stop = False
        self.hold_attempts = 0
        self.hold_results: deque[bool] | None = None
        self.quick_stop_attempts = 0

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        self.hold_attempts += 1
        if self.fail_hold_pose:
            raise RuntimeError("injected hold write failure")
        if self.hold_results is not None:
            ok = self.hold_results.popleft() if self.hold_results else False
            if not ok:
                raise RuntimeError("injected hold write failure")
        return super().hold_pose(joints_mdeg)

    def quick_stop(self) -> int:
        self.quick_stop_attempts += 1
        if self.fail_quick_stop:
            raise RuntimeError("injected quick stop failure")
        return super().quick_stop()


def _stack(*, joints: dict[str, float] | None = None) -> tuple:
    profile, contract, executor, bridge, lease = _setup(bridge=None)
    # Replace the default bridge with the outcome-recording bridge while
    # keeping the same profile/authority/executor construction.
    bridge2 = StopOutcomeBridge(profile)
    if joints:
        bridge2.joints = dict(joints)
    profile, contract, executor, bridge2, lease = _setup(bridge=bridge2)
    return profile, contract, executor, bridge2, lease


def test_normal_hold_reports_only_what_was_sent() -> None:
    profile, contract, executor, bridge, lease = _stack()
    result = executor.stop("operator", "normal stop")

    assert result.accepted is True
    assert result.message == "measured pose hold sent"
    assert result.physical_stop == "unverified"
    assert result.confirmation == "request_accepted"
    assert bridge.hold_attempts > 0
    assert bridge.quick_stop_attempts == 0


def test_all_hold_writes_failing_calls_fallback_and_reports_failure() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_hold_pose = True

    result = executor.stop("operator", "hold failure")

    assert result.accepted is True
    assert result.message == (
        "measured pose hold failed; vendor quick stop fallback sent"
    )
    assert result.physical_stop == "unverified"
    assert bridge.hold_attempts > 0
    assert bridge.quick_stop_attempts == 1
    codes = set(result.safety.violation_codes)
    assert ErrorCode.SAFETY_FAULT.value in codes
    assert ErrorCode.SAFETY_STOP_LATCHED.value in codes


def test_partial_hold_is_not_reported_as_success() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.hold_results = deque([True, False])

    result = executor.stop("operator", "partial hold")

    assert result.message.startswith("measured pose hold partially sent")
    assert result.message != "measured pose hold sent"
    assert result.physical_stop == "unverified"
    assert bridge.quick_stop_attempts == 0
    assert ErrorCode.SAFETY_FAULT.value in result.safety.violation_codes


def test_feedback_unavailable_quick_stop_success_is_stated_honestly() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_reads = True

    result = executor.stop("operator", "no feedback")

    assert result.message == (
        "feedback unavailable; vendor quick stop fallback sent"
    )
    assert bridge.quick_stop_attempts == 1
    assert result.physical_stop == "unverified"
    assert ErrorCode.SAFETY_FAULT.value not in result.safety.violation_codes


def test_feedback_and_quick_stop_failure_latches_fault() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_reads = True
    bridge.fail_quick_stop = True

    result = executor.stop("operator", "total output failure")

    assert result.message == (
        "feedback unavailable; vendor quick stop fallback failed"
    )
    assert result.accepted is True
    assert ErrorCode.SAFETY_FAULT.value in result.safety.violation_codes


def test_hold_and_quick_stop_failure_latches_fault() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_hold_pose = True
    bridge.fail_quick_stop = True

    result = executor.stop("operator", "hold and fallback failure")

    assert result.message == (
        "measured pose hold failed; vendor quick stop fallback failed"
    )
    assert ErrorCode.SAFETY_FAULT.value in result.safety.violation_codes


def test_out_of_envelope_measured_pose_is_blocked_without_writes() -> None:
    profile, contract, executor, bridge, lease = _stack()
    out_of_envelope = dict(START_DEG)
    out_of_envelope["joint2"] = -15.0
    out_of_envelope["joint5"] = 105.0
    bridge.joints = out_of_envelope

    result = executor.stop("operator", "out of envelope")

    assert result.accepted is True
    assert result.physical_stop == "unverified"
    assert result.message.startswith("measured pose hold blocked")
    assert "out of envelope" in result.message
    assert bridge.hold_attempts == 0
    assert bridge.quick_stop_attempts == 0
    codes = set(result.safety.violation_codes)
    assert ErrorCode.JOINT_LIMIT.value in codes
    assert ErrorCode.SAFETY_STOP_LATCHED.value in codes


def test_boundary_measured_pose_is_inside_the_envelope() -> None:
    profile, contract, executor, bridge, lease = _stack()
    at_limit = dict(START_DEG)
    at_limit["joint2"] = math.degrees(profile.joint("joint2").lower_rad)
    at_limit["joint5"] = math.degrees(profile.joint("joint5").upper_rad)
    bridge.joints = at_limit

    result = executor.stop("operator", "boundary hold")

    assert result.message == "measured pose hold sent"
    assert bridge.hold_attempts > 0


def test_non_finite_feedback_never_reaches_a_write() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.joints = dict(START_DEG)
    bridge.joints["joint2"] = float("nan")

    result = executor.stop("operator", "nan feedback")

    assert result.message.startswith("invalid feedback")
    assert bridge.hold_attempts == 0
    assert bridge.quick_stop_attempts == 1
    assert ErrorCode.STATE_STALE.value in result.safety.violation_codes
    assert result.physical_stop == "unverified"


def test_request_stop_returns_false_when_only_quick_stop_is_available() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_reads = True

    assert executor.request_stop() is False
    assert bridge.quick_stop_attempts == 1
    assert executor.safety.current_state().stop_latched is False


def test_generic_authority_stop_reports_arm_hold_failure() -> None:
    profile, contract, executor, bridge, lease = _stack()

    def fail_hold() -> int:
        raise RuntimeError("injected arm hold failure")

    bridge.hold = fail_hold  # type: ignore[method-assign]

    result = executor.authority.stop("operator", "generic stop")

    assert result.accepted is True
    assert "arm hold failed" in result.message
    assert "not an emergency stop" in result.message


def test_second_stop_after_a_failure_does_not_reuse_the_first_message() -> None:
    profile, contract, executor, bridge, lease = _stack()
    first = executor.stop("operator", "first")
    assert first.message == "measured pose hold sent"

    bridge.fail_hold_pose = True
    second = executor.stop("operator", "second")

    assert second.message == (
        "measured pose hold failed; vendor quick stop fallback sent"
    )
    assert second.physical_stop == "unverified"
    assert ErrorCode.SAFETY_FAULT.value in second.safety.violation_codes

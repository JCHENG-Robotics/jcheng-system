"""SYS-003: honest stop outcome reporting.

These tests are offline fault injection: no CAN socket, no robot, no motion
command is sent to hardware. The fake bridge records every hold/quick-stop
call so the stop result can be checked against what actually happened.
"""

from __future__ import annotations

from collections import deque
import threading
import time

import pytest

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
        self.read_count = 0
        self.fail_reads_after: int | None = None
        self.hold_ok = True
        self.zero_ok = True
        self.zero_calls = 0

    def read_state(self, timeout_s: float = 0.2):  # type: ignore[no-untyped-def]
        self.read_count += 1
        if self.fail_reads_after is not None and self.read_count > self.fail_reads_after:
            raise RuntimeError("injected feedback loss")
        return super().read_state(timeout_s)

    def hold(self) -> int:
        if not self.hold_ok:
            raise RuntimeError("injected arm hold failure")
        return super().hold()

    def zero_base(self) -> None:
        self.zero_calls += 1
        if not self.zero_ok:
            raise RuntimeError("injected base zero failure")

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


def test_all_hold_writes_failing_reports_failure_without_new_fallback() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_hold_pose = True

    result = executor.stop("operator", "hold failure")

    assert result.accepted is True
    assert result.message == "measured pose hold failed; no fallback attempted"
    assert result.physical_stop == "unverified"
    assert bridge.hold_attempts > 0
    assert bridge.quick_stop_attempts == 0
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


def test_hold_failure_does_not_call_vendor_quick_stop() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_hold_pose = True

    result = executor.stop("operator", "hold failure, no fallback")

    assert result.message == "measured pose hold failed; no fallback attempted"
    assert bridge.quick_stop_attempts == 0
    assert ErrorCode.SAFETY_FAULT.value in result.safety.violation_codes


def test_out_of_envelope_hold_characterizes_unvalidated_policy() -> None:
    """Characterize the current no-gate behavior, not a safety approval.

    SYS-004 remains under Stop Safety Policy Validation. This test only
    records what the current executor does; it must not be read as evidence
    that sending an out-of-envelope measured target is safe.
    """
    profile, contract, executor, bridge, lease = _stack()
    out_of_envelope = dict(START_DEG)
    out_of_envelope["joint2"] = -15.0
    out_of_envelope["joint5"] = 105.0
    bridge.joints = out_of_envelope
    expected = tuple(
        int(round(out_of_envelope[name] * 1000.0))
        for name in profile.joint_names
    )

    result = executor.stop("operator", "out of envelope")

    assert result.accepted is True
    assert result.physical_stop == "unverified"
    assert result.message == "measured pose hold sent"
    assert expected in bridge.sent
    assert bridge.hold_attempts > 0
    assert bridge.quick_stop_attempts == 0
    assert ErrorCode.JOINT_LIMIT.value not in result.safety.violation_codes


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


def test_feedback_loss_mid_window_is_not_a_complete_hold() -> None:
    profile, contract, executor, bridge, lease = _stack()
    bridge.fail_reads_after = 1

    outcome = executor._hold_at_measured(0.2)

    assert outcome.feedback_available is True
    assert outcome.feedback_lost is True
    assert outcome.window_complete is False
    assert outcome.hold_successes > 0
    message = executor._stop_message(outcome)
    assert "feedback lost" in message
    assert message != "measured pose hold sent"

    executor._latch_stop_failure(outcome)
    assert ErrorCode.SAFETY_FAULT.value in executor.safety.current_state().violation_codes


class BlockingOutputs(dict):
    """Block the first shared-output read so a second stop can overwrite it."""

    def __init__(self) -> None:
        super().__init__()
        self.get_calls = 0
        self.first_get = threading.Event()
        self.release = threading.Event()

    def get(self, key, default=None):  # type: ignore[no-untyped-def]
        self.get_calls += 1
        if self.get_calls == 1:
            self.first_get.set()
            if not self.release.wait(3.0):
                raise RuntimeError("test barrier timed out")
        return super().get(key, default)


def test_concurrent_authority_stop_results_are_isolated() -> None:
    profile, contract, executor, bridge, lease = _stack()
    authority = executor.authority
    shared = BlockingOutputs()
    authority.last_stop_outputs = shared  # type: ignore[assignment]

    first_results: list[object] = []
    first_thread = threading.Thread(
        target=lambda: first_results.append(
            authority.stop("first", "first stop")
        )
    )
    first_thread.start()
    # On the old implementation the first stop blocks on the shared read.
    # On the fixed implementation it does not touch the shared map at all.
    shared.first_get.wait(0.8)

    bridge.hold_ok = False
    bridge.zero_ok = False
    second = authority.stop("second", "second stop")
    shared.release.set()
    first_thread.join(3.0)
    assert not first_thread.is_alive()
    assert first_results
    first = first_results[0]

    assert "arm hold sent" in first.message
    assert "base zero sent" in first.message
    assert "arm hold failed" in second.message
    assert "base zero failed" in second.message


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

    assert second.message == "measured pose hold failed; no fallback attempted"
    assert second.physical_stop == "unverified"
    assert bridge.quick_stop_attempts == 0
    assert ErrorCode.SAFETY_FAULT.value in second.safety.violation_codes


class FakeMonotonic:
    def __init__(self) -> None:
        self.now = 100.0

    def monotonic(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds

    def advance(self, seconds: float) -> None:
        self.now += seconds


def _fake_time(monkeypatch):  # type: ignore[no-untyped-def]
    clock = FakeMonotonic()
    monkeypatch.setattr(time, "monotonic", clock.monotonic)
    monkeypatch.setattr(time, "sleep", clock.sleep)
    return clock


def _delayed_read(bridge, clock, delay_s: float):  # type: ignore[no-untyped-def]
    original = bridge.read_state
    first = True

    def delayed(timeout_s: float = 0.2):  # type: ignore[no-untyped-def]
        nonlocal first
        if first:
            first = False
            clock.advance(delay_s)
        return original(timeout_s)

    return delayed


def test_first_read_longer_than_window_keeps_full_window(
    monkeypatch,
) -> None:  # type: ignore[no-untyped-def]
    profile, contract, executor, bridge, lease = _stack()
    clock = _fake_time(monkeypatch)
    monkeypatch.setattr(bridge, "read_state", _delayed_read(bridge, clock, 0.8))

    outcome = executor._hold_at_measured(0.5)

    assert outcome.read_elapsed_s == pytest.approx(0.8)
    assert 0.5 <= outcome.elapsed_s <= 0.56
    assert 1.3 <= outcome.request_elapsed_s <= 1.36
    assert outcome.first_write_delay_s == pytest.approx(0.8)
    assert outcome.window_complete is True
    assert outcome.hold_attempts > 1


def test_first_read_shorter_than_window_keeps_full_window(
    monkeypatch,
) -> None:  # type: ignore[no-untyped-def]
    profile, contract, executor, bridge, lease = _stack()
    clock = _fake_time(monkeypatch)
    monkeypatch.setattr(bridge, "read_state", _delayed_read(bridge, clock, 0.2))

    outcome = executor._hold_at_measured(0.5)

    assert outcome.read_elapsed_s == pytest.approx(0.2)
    assert 0.5 <= outcome.elapsed_s <= 0.56
    assert 0.7 <= outcome.request_elapsed_s <= 0.76
    assert outcome.window_complete is True
    assert outcome.hold_attempts > 1


def test_normal_hold_window_completes(monkeypatch) -> None:  # type: ignore[no-untyped-def]
    profile, contract, executor, bridge, lease = _stack()
    _fake_time(monkeypatch)

    outcome = executor._hold_at_measured(0.5)

    assert outcome.read_elapsed_s == pytest.approx(0.0)
    assert 0.5 <= outcome.elapsed_s <= 0.56
    assert 0.5 <= outcome.request_elapsed_s <= 0.56
    assert outcome.window_complete is True
    assert outcome.hold_attempts >= 10


def test_feedback_loss_records_request_and_hold_clocks(
    monkeypatch,
) -> None:  # type: ignore[no-untyped-def]
    profile, contract, executor, bridge, lease = _stack()
    _fake_time(monkeypatch)
    bridge.fail_reads_after = 1

    outcome = executor._hold_at_measured(0.5)

    assert outcome.feedback_lost is True
    assert outcome.window_complete is False
    assert outcome.read_elapsed_s == pytest.approx(0.0)
    assert outcome.elapsed_s == pytest.approx(0.05)
    assert outcome.request_elapsed_s == pytest.approx(0.05)


def test_fixed_hold_pose_records_actual_elapsed(monkeypatch) -> None:  # type: ignore[no-untyped-def]
    profile, contract, executor, bridge, lease = _stack()
    clock = _fake_time(monkeypatch)

    def slow_sleep(seconds: float) -> None:
        clock.advance(0.07)

    monkeypatch.setattr(time, "sleep", slow_sleep)
    state = bridge.read_state()

    outcome = executor._hold_pose_from_state(state)

    assert outcome.expected_window_s == pytest.approx(0.15)
    assert outcome.elapsed_s == pytest.approx(0.21)
    assert outcome.request_elapsed_s == pytest.approx(0.21)
    assert outcome.window_complete is True

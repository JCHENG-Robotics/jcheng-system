"""R3e tests for the ROS-free streaming session."""

from __future__ import annotations

import pytest

from jcheng_system_core.measured_completion import (
    FULL_VALID_MASK,
    MeasuredCompletionConfig,
    QUALITY_MEASURED,
    QUALITY_UNKNOWN,
)
from jcheng_system_core.streaming_session import (
    ExecutionPlan,
    ExecutionReport,
    PlanSegment,
    StreamingOutcome,
    StreamingSession,
    rest_to_rest_segments,
)

MS = 1_000_000


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakePort:
    def __init__(self) -> None:
        self.plans: list[ExecutionPlan] = []
        self.holds: list[tuple[int, str]] = []

    def send_plan(self, plan: ExecutionPlan) -> bool:
        self.plans.append(plan)
        return True

    def send_hold(self, epoch: int, reason: str) -> bool:
        self.holds.append((epoch, reason))
        return True


def segment(q0: float = 0.0, q1: float = 0.1, t0_ms: int = 0, t1_ms: int = 10) -> PlanSegment:
    return PlanSegment(
        t0_ns=t0_ms * MS,
        t1_ns=t1_ms * MS,
        q0=(q0,) * 7,
        q1=(q1,) * 7,
    )


def report(
    *,
    plan_id: str = "l-1",
    epoch: int = 1,
    state: str = "EXECUTING",
    applied: int = 0,
    underrun: bool = False,
    completed: bool = False,
    hold_applied_epoch: int = 0,
    fault_code: int = 0,
    measured_q: tuple[float, ...] = (),
    measured_v: tuple[float, ...] = (),
    measured_stamp_ns: int = 0,
    measured_quality: int = 0,
    measured_valid_mask: int = 0,
    now_ns: int = 0,
) -> ExecutionReport:
    return ExecutionReport(
        plan_id=plan_id,
        epoch=epoch,
        state=state,
        applied_segment=applied,
        underrun=underrun,
        completed=completed,
        hold_applied_epoch=hold_applied_epoch,
        fault_code=fault_code,
        measured_q=measured_q,
        measured_v=measured_v,
        measured_stamp_ns=measured_stamp_ns,
        measured_quality=measured_quality,
        measured_valid_mask=measured_valid_mask,
        now_ns=now_ns,
    )


def session(port: FakePort | None = None, clock: FakeClock | None = None) -> tuple[StreamingSession, FakePort, FakeClock]:
    port = port or FakePort()
    clock = clock or FakeClock()
    return StreamingSession(port, clock, chain_id="l", plan_prefix="l"), port, clock


def test_plan_assigns_increasing_epochs_and_sends():
    s, port, _ = session()
    p1 = s.plan([segment()], start_time_ns=100 * MS)
    p2 = s.plan([segment(0.1, 0.2)], start_time_ns=200 * MS)

    assert p1.epoch == 1 and p2.epoch == 2
    assert p1.plan_id == "l-1" and p2.plan_id == "l-2"
    assert p1.chain_id == "l"
    assert port.plans == [p1, p2]
    assert s.active_plan == p2


def test_plan_rejects_empty_and_stopping():
    s, _, _ = session()
    with pytest.raises(ValueError):
        s.plan([], start_time_ns=0)

    s.plan([segment()], start_time_ns=0)
    s.hold()
    with pytest.raises(RuntimeError):
        s.plan([segment()], start_time_ns=0)


def test_hold_sends_new_epoch_and_waits_for_ack():
    s, port, _ = session()
    s.plan([segment()], start_time_ns=0)
    epoch = s.hold("LEASE")
    assert epoch == 2
    assert port.holds == [(2, "LEASE")]
    assert s.stopping
    assert s.terminal is None

    s.on_report(report(hold_applied_epoch=2, state="HOLD"))
    assert s.terminal is StreamingOutcome.ABORTED
    assert s.terminal_plan_id == "l-1"
    assert not s.stopping


def test_hold_ack_must_match_epoch():
    s, _, _ = session()
    s.plan([segment()], start_time_ns=0)
    s.hold()
    s.on_report(report(hold_applied_epoch=1, state="HOLD"))
    assert s.terminal is None
    assert s.stopping


def test_hold_without_ack_becomes_unknown():
    s, _, clock = session()
    s.plan([segment()], start_time_ns=0)
    s.hold()
    clock.advance(0.1)
    assert s.poll() is StreamingOutcome.UNKNOWN


def test_completed_report_finishes_once():
    s, _, _ = session()
    s.plan([segment()], start_time_ns=0)
    s.on_report(report(completed=True, state="IDLE"))
    assert s.terminal is StreamingOutcome.COMPLETED

    s.on_report(report(completed=False, state="FAULT", fault_code=9))
    assert s.terminal is StreamingOutcome.COMPLETED, "late reports must not overwrite"


def test_completed_for_another_plan_is_ignored():
    s, _, _ = session()
    s.plan([segment()], start_time_ns=0)
    s.on_report(report(plan_id="other", completed=True, state="IDLE"))
    assert s.terminal is None


def test_fault_beats_hold_ack():
    s, _, _ = session()
    s.plan([segment()], start_time_ns=0)
    s.hold()
    s.on_report(report(state="FAULT", fault_code=3, hold_applied_epoch=2))
    assert s.terminal is StreamingOutcome.FAULT


def test_underrun_is_unknown():
    s, _, _ = session()
    s.plan([segment()], start_time_ns=0)
    s.on_report(report(underrun=True, state="HOLD"))
    assert s.terminal is StreamingOutcome.UNKNOWN


def test_plan_after_terminal_is_rejected():
    s, _, _ = session()
    s.plan([segment()], start_time_ns=0)
    s.on_report(report(completed=True, state="IDLE"))
    with pytest.raises(RuntimeError):
        s.plan([segment()], start_time_ns=0)


def test_rest_to_rest_segments():
    segments = rest_to_rest_segments([(0, (0.0,) * 7), (10 * MS, (0.1,) * 7)])
    assert len(segments) == 1
    assert segments[0].v0 == () and segments[0].a0 == ()
    with pytest.raises(ValueError):
        rest_to_rest_segments([(0, (0.0,) * 7)])


# -- R3e3d measured completion ------------------------------------------------


def gated_session() -> tuple[StreamingSession, FakePort, FakeClock]:
    port = FakePort()
    clock = FakeClock()
    s = StreamingSession(
        port,
        clock,
        chain_id="l",
        plan_prefix="l",
        completion_config=MeasuredCompletionConfig(),
        completion_start=(0.0,) * 7,
        completion_timeout_s=0.5,
    )
    return s, port, clock


def measured(
    *,
    position: float,
    stamp_ms: int,
    now_ms: int | None = None,
    quality: int = QUALITY_MEASURED,
    velocity: float = 0.0,
    completed: bool = True,
    plan_id: str = "l-1",
) -> ExecutionReport:
    now_ms = stamp_ms if now_ms is None else now_ms
    return report(
        plan_id=plan_id,
        state="IDLE" if completed else "EXECUTING",
        completed=completed,
        measured_q=(position,) * 7,
        measured_v=(velocity,) * 7,
        measured_stamp_ns=stamp_ms * MS,
        measured_quality=quality,
        measured_valid_mask=FULL_VALID_MASK,
        now_ns=now_ms * MS,
    )


def test_measured_completion_blocks_unknown_quality():
    s, _, _ = gated_session()
    s.plan([segment(0.0, 0.1)], start_time_ns=0)
    s.on_report(measured(position=0.1, stamp_ms=1, quality=QUALITY_UNKNOWN))
    assert s.terminal is None
    assert s.completion_reason == "sample_quality"


def test_measured_completion_finishes_after_dwell():
    s, _, _ = gated_session()
    s.plan([segment(0.0, 0.1)], start_time_ns=0)
    s.on_report(measured(position=0.1, stamp_ms=1))
    assert s.terminal is None
    s.on_report(measured(position=0.1, stamp_ms=101))
    assert s.terminal is StreamingOutcome.COMPLETED


def test_measured_completion_timeout_is_unknown():
    s, _, _ = gated_session()
    s.plan([segment(0.0, 0.1)], start_time_ns=0)
    s.on_report(measured(position=0.1, stamp_ms=1, quality=QUALITY_UNKNOWN))
    s.on_report(
        measured(
            position=0.1,
            stamp_ms=1,
            now_ms=600,
            quality=QUALITY_UNKNOWN,
        )
    )
    assert s.terminal is StreamingOutcome.UNKNOWN


def test_measured_completion_frozen_stamp_never_completes():
    s, _, _ = gated_session()
    s.plan([segment(0.0, 0.1)], start_time_ns=0)
    for now_ms in (1, 50, 100, 150, 200, 300, 600):
        s.on_report(measured(position=0.1, stamp_ms=1, now_ms=now_ms))
    assert s.terminal is StreamingOutcome.UNKNOWN
    assert s.completion_reason in ("sample_not_new", "sample_stale")


def test_measured_completion_requires_motion_evidence_in_tolerance():
    s, _, _ = gated_session()
    s.plan([segment(0.0, 0.01)], start_time_ns=0)
    s.on_report(measured(position=0.0, stamp_ms=1))
    assert s.terminal is None
    assert s.completion_reason == "motion_evidence_missing"
    s.on_report(measured(position=0.011, stamp_ms=61))
    assert s.terminal is None
    s.on_report(measured(position=0.011, stamp_ms=161))
    assert s.terminal is StreamingOutcome.COMPLETED

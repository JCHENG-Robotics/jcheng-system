"""R3e3c: chain-scoped streaming submission, ROS-free (mock, no hardware)."""

from __future__ import annotations

import time

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.stack import MockStack
from jcheng_system_core.streaming import MockStreamingBridge
from jcheng_system_core.streaming_service import (
    StreamingPlanService,
    StreamingSubmission,
)
from jcheng_system_core.streaming_session import ExecutionReport, PlanSegment
from jcheng_system_core.timebase import ManualClock

OFFSETS = (0.01,) * 7


class RecordingPort:
    def __init__(self) -> None:
        self.plans = []
        self.holds = []

    def send_plan(self, plan) -> bool:
        self.plans.append(plan)
        return True

    def send_hold(self, epoch: int, reason: str) -> bool:
        self.holds.append((epoch, reason))
        return True


def _stack(root):
    clock = ManualClock()
    profile = RobotProfile.from_file(
        root / "configs" / "robots" / "ar5" / "profile.yaml"
    )
    bridge = MockStreamingBridge(profile, clock)
    stack = MockStack.build(root, clock=clock, hardware=bridge, robot="ar5")
    stack.arm()
    return stack, clock


def _service(stack, clock, port=None):
    port = port or RecordingPort()
    service = StreamingPlanService(
        stack,
        port,
        clock=clock.now,
        plan_prefix="test",
    )
    return service, port


def _lease(stack):
    return stack.lease(
        holder="stream",
        scope="arm",
        priority=100,
        ttl_ms=5000,
        deadman_required=True,
    )


def _submission(
    lease_id: str,
    *,
    chain: str = "left",
    intent: str = "intent-1",
    segments=None,
) -> StreamingSubmission:
    if segments is None:
        segments = (
            PlanSegment(
                t0_ns=0,
                t1_ns=50_000_000,
                q0=(0.0,) * 7,
                q1=OFFSETS,
            ),
        )
    return StreamingSubmission(
        lease_id=lease_id,
        holder="stream",
        intent_id=intent,
        source="pytest",
        chain_id=chain,
        start_time_ns=time.monotonic_ns() + 100_000_000,
        segments=tuple(segments),
    )


def _complete(service, stack, clock) -> None:
    session = service.active_session
    assert session is not None and session.active_plan is not None
    session.on_report(
        ExecutionReport(
            plan_id=session.active_plan.plan_id,
            epoch=session.active_plan.epoch,
            state="IDLE",
            applied_segment=1,
            completed=True,
            measured_q=tuple(stack.hardware.positions),
            measured_quality=1,
        )
    )
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "COMPLETED"


def test_ar5_left_chain_is_accepted(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)

    accepted, message = service.submit(_submission(lease.lease_id))

    assert accepted, message
    assert len(port.plans) == 1
    plan = port.plans[0]
    assert plan.chain_id == "left"
    assert len(plan.segments) == 1
    assert plan.segments[0].q1 == OFFSETS
    assert service.active_session is not None
    assert service.active_session.active_plan is not None


def test_completion_merges_chain_measurements_into_full_state(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, _port = _service(stack, clock)
    assert service.submit(_submission(lease.lease_id))[0]
    session = service.active_session
    assert session is not None and session.active_plan is not None

    session.on_report(
        ExecutionReport(
            plan_id=session.active_plan.plan_id,
            epoch=session.active_plan.epoch,
            state="IDLE",
            applied_segment=1,
            completed=True,
            measured_q=(0.1,) * 7,
            measured_quality=1,
        )
    )
    results = stack.arbiter.tick(clock.now())

    assert len(results) == 1
    assert results[0].outcome == "COMPLETED"
    assert len(results[0].measured_positions) == 14
    assert results[0].measured_positions[:7] == [0.1] * 7
    assert results[0].measured_positions[7:] == [0.0] * 7


def test_right_chain_is_accepted(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)

    accepted, message = service.submit(_submission(lease.lease_id, chain="right"))

    assert accepted, message
    assert port.plans[0].chain_id == "right"


def test_multi_chain_profile_requires_a_chain(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)

    accepted, message = service.submit(_submission(lease.lease_id, chain=""))

    assert not accepted
    assert "chain_id" in message
    assert port.plans == []


def test_unknown_chain_is_rejected(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)

    accepted, message = service.submit(_submission(lease.lease_id, chain="middle"))

    assert not accepted
    assert "unknown chain" in message
    assert port.plans == []


def test_non_seven_joint_profile_is_rejected(root) -> None:
    clock = ManualClock()
    profile = RobotProfile.from_file(
        root / "configs" / "robots" / "armpi_ultra" / "profile.yaml"
    )
    bridge = MockStreamingBridge(profile, clock)
    stack = MockStack.build(root, clock=clock, hardware=bridge)
    stack.arm()
    lease = _lease(stack)
    service, port = _service(stack, clock)

    accepted, message = service.submit(_submission(lease.lease_id, chain=""))

    assert not accepted
    assert "7" in message
    assert port.plans == []


def test_wrong_array_width_is_rejected(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)
    segment = PlanSegment(0, 50_000_000, (0.0,) * 6, (0.01,) * 6)

    accepted, message = service.submit(
        _submission(lease.lease_id, segments=(segment,))
    )

    assert not accepted
    assert "length 7" in message
    assert port.plans == []


def test_discontinuous_plan_is_rejected(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)
    segments = (
        PlanSegment(0, 50_000_000, (0.0,) * 7, (0.01,) * 7),
        PlanSegment(50_000_000, 100_000_000, (0.02,) * 7, (0.03,) * 7),
    )

    accepted, message = service.submit(
        _submission(lease.lease_id, segments=segments)
    )

    assert not accepted
    assert "discontinuity" in message
    assert port.plans == []


def test_invalid_lease_is_rejected_by_the_arbiter(root) -> None:
    stack, clock = _stack(root)
    service, port = _service(stack, clock)

    accepted, message = service.submit(_submission("missing-lease"))

    assert not accepted
    assert "REJECTED" in message
    assert port.plans == []


def test_duplicate_intent_is_rejected(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, _port = _service(stack, clock)
    assert service.submit(_submission(lease.lease_id))[0]

    accepted, message = service.submit(_submission(lease.lease_id))

    assert not accepted
    assert "already submitted" in message


def test_second_plan_uses_a_newer_epoch(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)
    assert service.submit(_submission(lease.lease_id))[0]
    first = port.plans[0].epoch
    _complete(service, stack, clock)

    assert service.submit(
        _submission(lease.lease_id, intent="intent-2", chain="right")
    )[0]
    second = port.plans[1].epoch

    assert second > first


def test_busy_second_submission_is_rejected(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)
    assert service.submit(_submission(lease.lease_id))[0]

    accepted, message = service.submit(
        _submission(lease.lease_id, intent="intent-2", chain="right")
    )

    assert not accepted
    assert "another streaming session" in message
    assert len(port.plans) == 1


def test_stop_without_ack_becomes_unknown(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, _port = _service(stack, clock)
    assert service.submit(_submission(lease.lease_id))[0]

    stack.arbiter.stop("operator", "pytest", clock.now())
    clock.advance(0.06)
    results = stack.arbiter.tick(clock.now())

    assert len(results) == 1
    assert results[0].outcome == "UNKNOWN"


def test_stop_holds_then_aborts_on_ack(root) -> None:
    stack, clock = _stack(root)
    lease = _lease(stack)
    service, port = _service(stack, clock)
    assert service.submit(_submission(lease.lease_id))[0]
    session = service.active_session
    assert session is not None

    stop = stack.arbiter.stop("operator", "pytest", clock.now())
    assert stop.accepted
    assert session.stopping
    assert port.holds and port.holds[0][1] == "SAFETY"

    session.on_report(
        ExecutionReport(
            plan_id=session.active_plan.plan_id,
            epoch=session.active_plan.epoch,
            state="HOLD",
            applied_segment=0,
            hold_applied_epoch=session.hold_epoch,
            measured_q=tuple(stack.hardware.positions),
            measured_quality=1,
        )
    )
    results = stack.arbiter.tick(clock.now())

    assert len(results) == 1
    assert results[0].outcome == "ABORTED"


def test_measured_completion_opt_in_requires_fresh_evidence(root) -> None:
    from jcheng_system_core.measured_completion import FULL_VALID_MASK

    stack, clock = _stack(root)
    lease = _lease(stack)
    port = RecordingPort()
    service = StreamingPlanService(
        stack,
        port,
        clock=clock.now,
        plan_prefix="test",
        require_measured_completion=True,
    )

    accepted, message = service.submit(_submission(lease.lease_id))
    assert accepted, message
    session = service.active_session
    assert session is not None and session.active_plan is not None
    plan = session.active_plan

    def measured(position: float, stamp_ms: int):
        return ExecutionReport(
            plan_id=plan.plan_id,
            epoch=plan.epoch,
            state="IDLE",
            applied_segment=1,
            completed=True,
            measured_q=(position,) * 7,
            measured_v=(0.0,) * 7,
            measured_stamp_ns=stamp_ms * 1_000_000,
            measured_quality=1,
            measured_valid_mask=FULL_VALID_MASK,
            now_ns=stamp_ms * 1_000_000,
        )

    # Inside tolerance but still at the start pose: not evidence yet.
    session.on_report(measured(0.0, 1))
    assert stack.arbiter.tick(clock.now()) == []

    # A real measured move unlocks the dwell.
    session.on_report(measured(0.011, 61))
    assert stack.arbiter.tick(clock.now()) == []

    session.on_report(measured(0.011, 161))
    results = stack.arbiter.tick(clock.now())
    assert [result.outcome for result in results] == ["COMPLETED"]


def test_out_of_envelope_segment_endpoint_is_clamped(root) -> None:
    # 2026-12-02 policy: a plan may start from a measured pose just outside
    # the chain envelope; the service clamps q0/q1 instead of rejecting it.
    stack, clock = _stack(root)
    service, port = _service(stack, clock)
    index = stack.profile.joint_order.index("left_joint_6")
    stack.hardware.positions[index] = 0.84  # left_joint_6 upper limit
    stack.sync_state()
    segments = (
        PlanSegment(
            t0_ns=0,
            t1_ns=50_000_000,
            q0=tuple(0.84 if item == index else 0.0 for item in range(7)),
            q1=tuple(0.841 if item == index else 0.0 for item in range(7)),
        ),
    )
    lease = _lease(stack)

    accepted, message = service.submit(
        _submission(lease.lease_id, segments=segments)
    )

    assert accepted, message
    assert port.plans
    assert port.plans[0].segments[0].q1[index] == 0.84

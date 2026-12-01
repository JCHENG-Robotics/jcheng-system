"""R3e3b: the arbiter's streaming slot (mock, no ROS, no hardware)."""

from __future__ import annotations

import uuid

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import ErrorCode
from jcheng_system_core.models import MotionCommand
from jcheng_system_core.stack import MockStack
from jcheng_system_core.streaming_session import (
    ExecutionReport,
    PlanSegment,
    StreamingOutcome,
    StreamingSession,
)
from jcheng_system_core.timebase import ManualClock

OFFSETS = (0.02, 0.02, -0.02, 0.02, -0.02)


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
        root / "configs" / "robots" / "armpi_ultra" / "profile.yaml"
    )
    from jcheng_system_core.streaming import MockStreamingBridge

    bridge = MockStreamingBridge(profile, clock)
    stack = MockStack.build(root, clock=clock, hardware=bridge)
    stack.arm()
    return stack, bridge, clock


def _lease(stack):
    return stack.lease(
        holder="teleop", scope="arm", priority=40, ttl_ms=5000, deadman_required=True
    )


def _command(stack, lease_id: str) -> MotionCommand:
    targets = [
        position + offset
        for position, offset in zip(stack.hardware.positions, OFFSETS)
    ]
    return MotionCommand(
        intent_id=f"stream-{uuid.uuid4().hex[:8]}",
        idempotency_key=f"stream-{uuid.uuid4().hex}",
        lease_id=lease_id,
        holder="teleop",
        source="test-stream",
        kind="JOINT_STEP",
        profile="pose",
        contract=stack.version,
        joint_names=list(stack.profile.joint_names),
        target_positions=targets,
        max_velocity_rad_s=0.5,
        duration_s=0.05,
        verify_bus=True,
        expected_profile_hash=stack.profile.profile_hash,
    )


def _segment(stack) -> PlanSegment:
    count = len(stack.profile.joint_names)
    return PlanSegment(
        t0_ns=0,
        t1_ns=50_000_000,
        q0=(0.0,) * count,
        q1=(0.01,) * count,
    )


def _session(port: RecordingPort, clock: ManualClock, base: int = 100) -> StreamingSession:
    return StreamingSession(
        port,
        clock.now,
        chain_id="l",
        plan_prefix="arb",
        initial_epoch=base,
    )


def _report(session: StreamingSession, stack, *, state="EXECUTING", **kwargs) -> ExecutionReport:
    plan = session.active_plan
    assert plan is not None
    return ExecutionReport(
        plan_id=plan.plan_id,
        epoch=plan.epoch,
        state=state,
        applied_segment=1,
        measured_q=tuple(stack.hardware.positions),
        measured_quality=1,
        **kwargs,
    )


def test_streaming_start_and_complete(root) -> None:
    stack, bridge, clock = _stack(root)
    lease = _lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    assert stack.arbiter.start_streaming(_command(stack, lease.lease_id), session, [_segment(stack)], 0, 0.0) is None
    assert len(port.plans) == 1
    assert bridge.frames == []

    session.on_report(_report(session, stack, state="IDLE", completed=True))
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "COMPLETED"
    assert results[0].bus_verified is True
    assert stack.arbiter._active is None
    assert stack.safety.stop_latched is False


def test_lease_revoke_holds_then_aborts(root) -> None:
    stack, _bridge, clock = _stack(root)
    lease = _lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    assert stack.arbiter.start_streaming(_command(stack, lease.lease_id), session, [_segment(stack)], 0, 0.0) is None

    stack.authority.revoke(lease.lease_id, "test", "revoked", stack.version)
    clock.advance(0.051)
    stack.sync_state()
    assert stack.arbiter.tick(clock.now()) == []
    assert port.holds and port.holds[0][1] == "LEASE"
    assert session.stopping is True

    session.on_report(
        _report(session, stack, state="HOLD", hold_applied_epoch=session.hold_epoch)
    )
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "ABORTED"
    assert results[0].reason_code == ErrorCode.LEASE_REVOKED.value
    assert stack.arbiter._active is None


def test_stop_waits_for_hold_ack(root) -> None:
    stack, _bridge, clock = _stack(root)
    lease = _lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    assert stack.arbiter.start_streaming(_command(stack, lease.lease_id), session, [_segment(stack)], 0, 0.0) is None

    stop = stack.arbiter.stop("operator", "test", 0.01)
    assert stop.confirmation == "request_accepted"
    assert session.stopping is True
    assert port.holds and port.holds[0][1] == "SAFETY"
    assert stack.arbiter.tick(clock.now()) == []

    session.on_report(
        _report(session, stack, state="HOLD", hold_applied_epoch=session.hold_epoch)
    )
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "ABORTED"
    assert results[0].reason_code == ErrorCode.SAFETY_STOP_LATCHED.value


def test_stop_without_ack_becomes_unknown(root) -> None:
    stack, _bridge, clock = _stack(root)
    lease = _lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    assert stack.arbiter.start_streaming(_command(stack, lease.lease_id), session, [_segment(stack)], 0, 0.0) is None

    stack.arbiter.stop("operator", "test", 0.01)
    clock.advance(0.1)
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "UNKNOWN"
    assert results[0].reason_code == ErrorCode.MOTION_OUTCOME_UNKNOWN.value
    assert stack.safety.stop_latched is True


def test_fault_report_latches_unknown(root) -> None:
    stack, _bridge, clock = _stack(root)
    lease = _lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    assert stack.arbiter.start_streaming(_command(stack, lease.lease_id), session, [_segment(stack)], 0, 0.0) is None

    session.on_report(_report(session, stack, state="FAULT", fault_code=1))
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "UNKNOWN"
    assert stack.safety.stop_latched is True


def test_streaming_busy_rejects_second_start(root) -> None:
    stack, _bridge, clock = _stack(root)
    lease = _lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    assert stack.arbiter.start_streaming(_command(stack, lease.lease_id), session, [_segment(stack)], 0, 0.0) is None

    other_port = RecordingPort()
    other = _session(other_port, clock, base=200)
    result = stack.arbiter.start_streaming(
        _command(stack, lease.lease_id), other, [_segment(stack)], 0, 0.0
    )
    assert result is not None
    assert result.outcome == "REJECTED"
    assert result.reason_code == ErrorCode.MOTION_BUSY.value
    assert other_port.plans == []

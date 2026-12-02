"""R4: generation-bound leases and classified stop semantics.

Offline only: MockStack/streaming session, no ROS and no hardware.
"""

from __future__ import annotations

import uuid
from pathlib import Path

import pytest

from jcheng_system_core.authority import LeaseManager
from jcheng_system_core.config import RobotProfile, load_contract
from jcheng_system_core.errors import ErrorCode
from jcheng_system_core.models import MotionCommand, StopKind
from jcheng_system_core.stack import MockStack
from jcheng_system_core.streaming import MockStreamingBridge
from jcheng_system_core.streaming_session import (
    ExecutionReport,
    PlanSegment,
    StreamingSession,
)
from jcheng_system_core.timebase import ManualClock

OFFSETS = (0.02, 0.02, -0.02, 0.02, -0.02)


def _armed(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def _legacy_manager() -> tuple[LeaseManager, object]:
    contract = load_contract(Path(__file__).resolve().parents[1] / "configs" / "contract.yaml")
    return LeaseManager(contract.version, ManualClock()), contract.version


def _acquire(manager: LeaseManager, contract) -> object:
    return manager.acquire(
        holder="alice",
        scope="arm",
        mode="exclusive",
        priority=50,
        ttl_ms=5000,
        deadman_required=True,
        contract=contract,
    )


def _stream_stack(root: Path):
    clock = ManualClock()
    profile = RobotProfile.from_file(
        root / "configs" / "robots" / "armpi_ultra" / "profile.yaml"
    )
    bridge = MockStreamingBridge(profile, clock)
    stack = MockStack.build(root, clock=clock, hardware=bridge)
    stack.arm()
    return stack, clock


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


def _stream_lease(stack: MockStack):
    return stack.lease(
        holder="teleop", scope="arm", priority=40, ttl_ms=5000, deadman_required=True
    )


def _stream_command(stack: MockStack, lease_id: str) -> MotionCommand:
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


def _segment(stack: MockStack) -> PlanSegment:
    count = len(stack.profile.joint_names)
    return PlanSegment(t0_ns=0, t1_ns=50_000_000, q0=(0.0,) * count, q1=(0.01,) * count)


def _session(port: RecordingPort, clock: ManualClock) -> StreamingSession:
    return StreamingSession(port, clock.now, chain_id="l", plan_prefix="r4")


def _report(session: StreamingSession, stack: MockStack, **kwargs) -> ExecutionReport:
    plan = session.active_plan
    assert plan is not None
    state = kwargs.pop("state", "EXECUTING")
    return ExecutionReport(
        plan_id=plan.plan_id,
        epoch=plan.epoch,
        state=state,
        applied_segment=1,
        measured_q=tuple(stack.hardware.positions),
        measured_quality=1,
        **kwargs,
    )


def test_lease_binds_the_initial_safety_generation(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    assert stack.safety.current_state().safety_generation == 1
    assert lease.generation == 1
    check = stack.authority.check(lease.lease_id, "full", holder="operator")
    assert check.ok, check


def test_stop_and_reset_invalidate_the_old_lease(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    stop = stack.arbiter.stop("operator", "stop drill")
    assert stop.stop_kind == StopKind.CONTROLLED.value
    assert stop.safety.stop_kind == StopKind.CONTROLLED.value
    generation_after_stop = stack.safety.current_state().safety_generation
    assert generation_after_stop > lease.generation

    stale = stack.authority.check(lease.lease_id, "full", holder="operator")
    assert not stale.ok
    assert stale.code == ErrorCode.LEASE_GENERATION_STALE.value

    stack.sync_state()
    stack.safety.reset(
        "operator",
        "clear the drill",
        stack.safety.limits.reset_confirm_phrase,
        stack.version,
        bus_ok=True,
    )
    assert stack.safety.current_state().safety_generation > generation_after_stop
    assert stack.safety.current_state().stop_kind == StopKind.NONE.value

    # Reset never revives the old lease.
    assert not stack.authority.check(
        lease.lease_id, "full", holder="operator"
    ).ok
    fresh = stack.lease()
    assert fresh.generation == stack.safety.current_state().safety_generation
    assert stack.authority.check(fresh.lease_id, "full", holder="operator").ok


def test_old_command_is_rejected_after_reset(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    command = stack.command(lease_id=lease.lease_id)
    stack.arbiter.stop("operator", "stop before execute")
    stack.sync_state()
    stack.safety.reset(
        "operator",
        "reset",
        stack.safety.limits.reset_confirm_phrase,
        stack.version,
        bus_ok=True,
    )
    stack.arm()

    result = stack.arbiter.execute(command)
    assert result.outcome == "REJECTED"
    assert result.reason_code == ErrorCode.LEASE_GENERATION_STALE.value


def test_legacy_manager_keeps_generation_zero_compatibility() -> None:
    manager, contract = _legacy_manager()
    lease = _acquire(manager, contract)
    assert lease.generation == 0
    assert manager.check(lease.lease_id, "arm", holder="alice").ok

    # Binding a source later makes the zero-generation lease stale: mixing a
    # legacy issuer with a generation-aware one fails closed.
    manager.set_generation_source(lambda: 1)
    check = manager.check(lease.lease_id, "arm", holder="alice")
    assert not check.ok
    assert check.code == ErrorCode.LEASE_GENERATION_STALE.value


def test_renew_preserves_the_bound_generation(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    renewed = stack.authority.renew(
        lease.lease_id, 10_000, stack.version, holder="operator"
    )
    assert renewed.generation == lease.generation


def test_stop_kinds_are_classified(root: Path) -> None:
    stack = _armed(root)
    assert stack.safety.current_state().stop_kind == StopKind.NONE.value

    stack.safety.note_stop(StopKind.HOLD)
    state = stack.safety.current_state()
    assert state.stop_kind == StopKind.HOLD.value
    assert state.stop_latched is False

    now = stack.clock.now()
    stack.safety.update_state(stack.hardware.state(now), now - 1.0)
    stack.safety.latch(ErrorCode.STATE_STALE, "measured state is stale")
    state = stack.safety.current_state()
    assert state.stop_latched is True
    assert state.stop_kind == StopKind.PROTECTIVE.value
    assert state.violation_codes == (ErrorCode.STATE_STALE.value,)

    stack.safety.latch(
        ErrorCode.SAFETY_STOP_LATCHED,
        "hardware e-stop",
        stop_kind=StopKind.EMERGENCY,
    )
    assert stack.safety.current_state().stop_kind == StopKind.EMERGENCY.value


def test_hold_and_cancel_do_not_latch_or_bump_generation(root: Path) -> None:
    stack = _armed(root)
    generation = stack.safety.current_state().safety_generation
    for kind in (StopKind.HOLD, StopKind.CANCEL):
        stack.safety.note_stop(kind)
        state = stack.safety.current_state()
        assert state.stop_latched is False
        assert state.stop_kind == kind.value
        assert state.safety_generation == generation

    with pytest.raises(ValueError):
        stack.safety.note_stop(StopKind.PROTECTIVE)


def test_state_and_lease_dicts_carry_the_new_fields(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    lease_dict = lease.to_dict(stack.clock)
    assert lease_dict["generation"] == lease.generation

    state = stack.safety.current_state()
    state_dict = state.to_dict(stack.clock)
    assert state_dict["safety_generation"] == state.safety_generation
    assert state_dict["stop_kind"] == StopKind.NONE.value


def test_streaming_generation_stale_quarantines_until_hold_ack(root: Path) -> None:
    stack, clock = _stream_stack(root)
    lease = _stream_lease(stack)
    stack.sync_state()
    port = RecordingPort()
    session = _session(port, clock)
    command = _stream_command(stack, lease.lease_id)
    assert (
        stack.arbiter.start_streaming(command, session, [_segment(stack)], 0, 0.0)
        is None
    )

    # Disarming bumps the generation without latching a stop: the active
    # plan's lease is now stale while the safety state is not STOP_LATCHED.
    stack.safety.disarm("operator", "authority reset")
    assert stack.safety.current_state().stop_latched is False
    assert stack.safety.current_state().safety_generation > lease.generation
    assert stack.arbiter.tick(clock.now()) == []
    assert port.holds and port.holds[0][1] == "LEASE"
    assert session.stopping is True

    # The slot stays quarantined: no new plan until the hold is acknowledged.
    blocked = stack.arbiter.start_streaming(
        _stream_command(stack, lease.lease_id),
        _session(RecordingPort(), clock),
        [_segment(stack)],
        0,
        0.0,
    )
    assert blocked is not None
    assert blocked.outcome == "REJECTED"
    assert blocked.reason_code == ErrorCode.MOTION_BUSY.value

    session.on_report(
        _report(
            session,
            stack,
            state="HOLD",
            hold_applied_epoch=session.hold_epoch,
        )
    )
    results = stack.arbiter.tick(clock.now())
    assert len(results) == 1
    assert results[0].outcome == "ABORTED"
    assert results[0].reason_code == ErrorCode.LEASE_GENERATION_STALE.value
    assert stack.arbiter._active is None

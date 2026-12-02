"""Regression: a rate-limited stream frame must terminate the stream.

HXM-20261202 F5-05: `MotionArbiter.stream()` returned REJECTED/RATE_LIMITED
without clearing the active motion, so `finish()` could still report COMPLETED
after a dropped frame. A rejected frame is terminal for the producer.
"""

from __future__ import annotations

import uuid

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import ErrorCode
from jcheng_system_core.models import MotionCommand
from jcheng_system_core.stack import MockStack
from jcheng_system_core.streaming import MockStreamingBridge
from jcheng_system_core.timebase import ManualClock


def _stack(root):
    clock = ManualClock()
    profile = RobotProfile.from_file(root / "configs" / "robots" / "armpi_ultra" / "profile.yaml")
    bridge = MockStreamingBridge(profile, clock)
    stack = MockStack.build(root, clock=clock, hardware=bridge)
    stack.arm()
    stack.arbiter.max_commands_per_second = 2
    return stack, bridge, clock


def _command(stack, lease_id: str) -> MotionCommand:
    offsets = [0.01] * len(stack.profile.joint_names)
    return MotionCommand(
        intent_id=f"rate-{uuid.uuid4().hex[:8]}",
        idempotency_key=f"rate-{uuid.uuid4().hex}",
        lease_id=lease_id,
        holder="teleop",
        source="rate-test",
        kind="JOINT_STEP",
        profile="pose",
        contract=stack.version,
        joint_names=list(stack.profile.joint_names),
        target_positions=[p + o for p, o in zip(stack.hardware.positions, offsets)],
        max_velocity_rad_s=0.5,
        duration_s=0.05,
        verify_bus=True,
        expected_profile_hash=stack.profile.profile_hash,
    )


def test_rate_limited_frame_is_terminal(root) -> None:
    stack, bridge, clock = _stack(root)
    lease = stack.lease(holder="teleop", scope="arm", priority=40, ttl_ms=5000, deadman_required=True)
    stack.sync_state()

    assert stack.arbiter.start(_command(stack, lease.lease_id), clock.now()) is None
    result = None
    for _ in range(4):
        clock.advance(0.02)
        stack.sync_state()
        result = stack.arbiter.stream(_command(stack, lease.lease_id), clock.now())
        if result is not None:
            break

    assert result is not None
    assert result.outcome == "ABORTED"
    assert result.reason_code == ErrorCode.RATE_LIMITED.value
    assert stack.arbiter._active is None
    assert stack.arbiter.finish(clock.now()) is None
    assert stack.safety.stop_latched is False
    # The old stream cannot be resumed or completed.
    assert stack.arbiter.stream(_command(stack, lease.lease_id), clock.now()) is not None

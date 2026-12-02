"""Offline tests for the non-blocking PiPER SERVO executor (Phase 2)."""

from __future__ import annotations

import json
import time
from pathlib import Path

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.gateway import GatewayApp
from jcheng_system_core.models import MotionCommand
from jcheng_system_core.timebase import ManualClock
from jcheng_vendor.piper_stack import PiperStack

from test_piper_executor import FakePiperBridge

ROOT = Path(__file__).resolve().parents[1]
TOKEN = "piper-servo-token"


def _headers() -> dict[str, str]:
    return {"authorization": f"Bearer {TOKEN}", "content-type": "application/json"}


def _stack(clock=None, bridge=None) -> tuple[PiperStack, FakePiperBridge, object]:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    bridge = bridge or FakePiperBridge(profile)
    stack = PiperStack.build(ROOT, bridge, clock=clock)
    if hasattr(clock, "advance"):
        # The measured stamp is projected into the consumer clock from an
        # absolute monotonic receipt time. A relative ManualClock starting at
        # 0 would project a negative stamp and the safety supervisor would
        # reject it as non-fresh before arm().
        clock.advance(1.0)
    stack.arm()
    lease = stack.lease()
    return stack, bridge, lease


def _measured(stack: PiperStack) -> list[float]:
    return list(stack.hardware.state().positions)


def _servo_command(
    stack: PiperStack,
    lease,
    target: list[float],
    key: str,
    *,
    duration_s: float = 0.1,
    source: str = "servo-test",
) -> MotionCommand:
    return MotionCommand.from_dict(
        {
            "intent_id": f"servo-{key}",
            "idempotency_key": f"servo-{key}",
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": source,
            "kind": "SERVO",
            "profile": "pose",
            "contract": stack.version.to_dict(),
            "joint_names": list(stack.profile.joint_names),
            "target_positions": list(target),
            "duration_s": duration_s,
            "max_velocity_rad_s": 0.5,
            "verify_bus": True,
            "require_measured_state": True,
        }
    )


def test_twenty_setpoints_enable_and_enter_can_once() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    reads_before = bridge.read_calls
    for index in range(20):
        target[0] += 0.005
        result = stack.arbiter.execute(
            _servo_command(stack, lease, target, f"first-loop-{index}"),
            clock.now(),
        )
        assert result.outcome == "COMPLETED", result.message
        clock.advance(0.1)

    assert bridge.enable_calls == 1
    assert bridge.mode_calls == 1
    assert bridge.read_calls - reads_before == 1
    assert len(bridge.sent) == 20
    assert not stack.safety.current_state().stop_latched


def test_ten_hz_loop_with_a_tick_between_setpoints() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    for index in range(20):
        target[0] += 0.005
        result = stack.arbiter.execute(
            _servo_command(stack, lease, target, f"ten-hz-{index}"),
            clock.now(),
        )
        assert result.outcome == "COMPLETED", result.message
        clock.advance(0.05)
        stack.arbiter.tick(clock.now())
        clock.advance(0.05)
        assert not stack.safety.current_state().stop_latched

    assert bridge.enable_calls == 1
    assert bridge.mode_calls == 1
    assert len(bridge.sent) == 20


def test_tick_latches_unknown_when_the_lease_deadman_expires() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.01
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "lease-loss"), clock.now()
    )
    assert result.outcome == "COMPLETED", result.message

    clock.advance(0.4)  # default deadman is 300 ms
    stack.arbiter.tick(clock.now())
    state = stack.safety.current_state()
    assert state.stop_latched is True
    assert "MOTION_OUTCOME_UNKNOWN" in state.violation_codes
    assert any("lease" in item for item in state.violations)
    assert bridge.hold_poses >= 1
    assert not stack.servo.active


def test_stop_covers_an_active_servo_session() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.01
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "stop-before"), clock.now()
    )
    assert result.outcome == "COMPLETED", result.message

    stop = stack.arbiter.stop("operator", "test stop", clock.now())
    assert stop.accepted is True
    assert stop.confirmation == "request_accepted"
    assert stack.safety.current_state().stop_latched is True
    assert bridge.hold_poses >= 1
    assert bridge.quick_stops == 0
    assert not stack.servo.active

    target[0] += 0.005
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "stop-after"), clock.now()
    )
    assert result.outcome == "REJECTED"
    assert result.reason_code == "SAFETY_STOP_LATCHED"


def test_tick_latches_a_ctrl_mode_change() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.01
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "ctrl-mode"), clock.now()
    )
    assert result.outcome == "COMPLETED", result.message

    bridge.ctrl_mode = 0x06
    stack.arbiter.tick(clock.now())
    state = stack.safety.current_state()
    assert state.stop_latched is True
    assert "SAFETY_FAULT" in state.violation_codes
    assert any("ctrl_mode" in item for item in state.violations)
    assert not stack.servo.active


def test_tick_latches_when_the_arm_deviates_from_the_last_setpoint() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.005
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "deviation-first"), clock.now()
    )
    assert result.outcome == "COMPLETED", result.message

    bridge.ignore_targets = True
    for index in range(3):
        target[0] += 0.05
        result = stack.arbiter.execute(
            _servo_command(stack, lease, target, f"deviation-{index}"),
            clock.now(),
        )
        assert result.outcome == "COMPLETED", result.message
        clock.advance(0.1)

    stack.arbiter.tick(clock.now())
    state = stack.safety.current_state()
    assert state.stop_latched is True
    assert "MOTION_OUTCOME_UNKNOWN" in state.violation_codes
    assert any("deviation" in item for item in state.violations)
    assert bridge.hold_poses >= 1


def test_servo_source_rate_limit_is_twenty_per_second() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    for index in range(20):
        target[0] += 0.002
        result = stack.arbiter.execute(
            _servo_command(stack, lease, target, f"rate-{index}"),
            clock.now(),
        )
        assert result.outcome == "COMPLETED", result.message
        clock.advance(0.02)

    target[0] += 0.002
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "rate-over"), clock.now()
    )
    assert result.outcome == "REJECTED"
    assert result.reason_code == "RATE_LIMITED"
    # A rejected setpoint does not end the stream; the client can retry later.
    assert stack.servo.active is True


def test_first_setpoint_outside_the_tick_window_is_rejected_before_enable() -> None:
    clock = ManualClock()
    stack, bridge, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.09  # above the 0.05 rad per-tick / 0.08 rad start window
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "too-far"), clock.now()
    )
    assert result.outcome == "REJECTED"
    assert result.reason_code == "STEP_LIMIT"
    assert bridge.enable_calls == 0
    assert bridge.mode_calls == 0
    assert not bridge.sent


def test_validate_accepts_a_streaming_setpoint_inside_the_tick_window() -> None:
    clock = ManualClock()
    stack, _, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.01
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "validate-first"), clock.now()
    )
    assert result.outcome == "COMPLETED", result.message

    target[0] += 0.01
    report = stack.arbiter.validate(
        _servo_command(stack, lease, target, "validate-next"), clock.now()
    )
    assert report.approved is True, report.violations


def test_gateway_servo_execute_is_non_blocking() -> None:
    stack, bridge, lease = _stack()
    app = GatewayApp(stack, TOKEN)
    target = _measured(stack)
    target[0] += 0.01
    status, payload = app.handle(
        "POST",
        "/v1/motion/execute",
        _headers(),
        json.dumps(
            _servo_command(stack, lease, target, "http-first").to_dict()
        ).encode(),
    )
    assert status == 200, payload
    assert payload["outcome"] == "COMPLETED", payload
    reads_after_first = bridge.read_calls

    started = time.monotonic()
    for index in range(10):
        target[0] += 0.005
        status, payload = app.handle(
            "POST",
            "/v1/motion/execute",
            _headers(),
            json.dumps(
                _servo_command(stack, lease, target, f"http-{index}").to_dict()
            ).encode(),
        )
        assert status == 200, payload
        assert payload["outcome"] == "COMPLETED", payload
        assert payload["bus_verified"] is False
    elapsed = time.monotonic() - started

    # A blocking executor would interpolate for at least one duration per
    # setpoint; these ten must be three CAN writes each and nothing else.
    assert elapsed < 0.5
    assert bridge.read_calls == reads_after_first
    assert bridge.enable_calls == 1
    assert bridge.mode_calls == 1
    assert len(bridge.sent) == 11


def test_dispatcher_rejects_a_trajectory_while_servo_is_active() -> None:
    clock = ManualClock()
    stack, _, lease = _stack(clock)
    target = _measured(stack)
    target[0] += 0.01
    result = stack.arbiter.execute(
        _servo_command(stack, lease, target, "busy-first"), clock.now()
    )
    assert result.outcome == "COMPLETED", result.message

    command = stack.command(lease.lease_id)
    result = stack.arbiter.execute(command, clock.now())
    assert result.outcome == "REJECTED"
    assert result.reason_code == "MOTION_BUSY"


def test_explicit_target_outside_the_envelope_is_clamped() -> None:
    # 2026-12-02 policy: an out-of-envelope setpoint is clamped for the
    # firmware, not rejected before the tick. The safety supervisor's per-tick
    # step cap remains the bound on the correction.
    stack, _, lease = _stack()
    base = _measured(stack)
    index = stack.profile.joint_order.index("joint2")
    joint = stack.profile.joint("joint2")
    target = list(base)
    target[index] = joint.lower_rad - 0.01
    command = _servo_command(stack, lease, target, "out-of-envelope")

    clamped = stack.servo._targets_from(base, command)

    assert clamped[index] == joint.lower_rad
    for name, value in zip(stack.profile.joint_names, clamped):
        item = stack.profile.joint(name)
        assert item.lower_rad <= value <= item.upper_rad

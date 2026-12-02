"""Measurement timestamp provenance tests for SYS-001 / TD-0001.

The valid window must come from the oldest required feedback receipt, not
from the time Safety happened to consume a cached state.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import time

import pytest

from jcheng_system_core.config import RobotProfile, load_contract
from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.safety import SafetyLimits, SafetySupervisor
from jcheng_system_core.timebase import ManualClock
from jcheng_vendor.piper_readonly import (
    ARM_STATUS_NORMAL,
    CTRL_MODE_CAN,
    JOINT_NAMES,
    PiperChannelState,
    PiperStatus,
)
from jcheng_vendor.piper_stack import PiperGatewayHardware

from test_piper_executor import _robot_state, _setup

ROOT = Path(__file__).resolve().parents[1]
PROFILE = RobotProfile.from_file(ROOT / "configs" / "robots" / "piper_x" / "profile.yaml")
CONTRACT = load_contract(ROOT / "configs" / "contract.yaml")
JOINTS = {
    "joint1": 0.0,
    "joint2": 0.0,
    "joint3": 0.0,
    "joint4": 34.577,
    "joint5": 1.937,
    "joint6": 13.447,
}


def _status() -> PiperStatus:
    return PiperStatus(
        ctrl_mode=CTRL_MODE_CAN,
        arm_status=ARM_STATUS_NORMAL,
        mode_feed=0x01,
        teach_status=0x00,
        motion_status=0x00,
        trajectory_num=0x00,
        err_code=0x0000,
    )


def _channel(now: float, *, joint_ages: dict[str, float] | None = None, status_age: float = 0.0) -> PiperChannelState:
    state = PiperChannelState(
        joints_deg=dict(JOINTS),
        status=_status(),
        frames=4,
    )
    state.status_at = now - status_age
    state.joint_seen_at = {
        name: now - (joint_ages or {}).get(name, 0.0)
        for name in JOINT_NAMES
    }
    state.last_frame_at = now
    return state


class _Bridge:
    def __init__(self, state: PiperChannelState) -> None:
        self.state = state

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        return self.state


def _hardware(state: PiperChannelState) -> PiperGatewayHardware:
    hardware = PiperGatewayHardware(_Bridge(state), PROFILE, ManualClock())
    hardware.read_state(0.0)
    return hardware


def _safety() -> tuple[ManualClock, SafetySupervisor]:
    clock = ManualClock()
    return clock, SafetySupervisor(PROFILE, CONTRACT.version, clock, SafetyLimits())


def _reset(safety: SafetySupervisor) -> None:
    safety.reset(
        operator_id="operator",
        reason="provenance",
        confirm_phrase=safety.limits.reset_confirm_phrase,
        contract=CONTRACT.version,
        bus_ok=True,
    )


def test_boundary_receipt_does_not_extend_valid_window() -> None:
    hardware = _hardware(_channel(0.0))
    robot = hardware.state(now=0.49, freshness_now=0.49)
    assert robot.fresh is True
    assert robot.stamp == pytest.approx(0.0)

    clock, safety = _safety()
    safety.update_state(robot, 0.49)
    assert safety._measured_state_ok(0.99) is False
    assert safety.current_state().last_valid_state_at == pytest.approx(0.0)


def test_repeated_cache_consumption_never_advances_measurement_time() -> None:
    hardware = _hardware(_channel(0.0))
    clock, safety = _safety()
    for consumed_at in (0.1, 0.2, 0.4):
        robot = hardware.state(now=consumed_at, freshness_now=consumed_at)
        assert robot.stamp == pytest.approx(0.0)
        safety.update_state(robot, consumed_at)
        assert safety.current_state().last_valid_state_at == pytest.approx(0.0)


def test_partial_field_update_cannot_mask_oldest_required_feedback() -> None:
    state = _channel(
        0.7,
        joint_ages={"joint1": 0.7},
        status_age=0.0,
    )
    hardware = _hardware(state)
    robot = hardware.state(now=0.7, freshness_now=0.7)
    assert robot.stamp == pytest.approx(0.0)
    assert robot.fresh is False

    clock, safety = _safety()
    safety.update_state(robot, 0.7)
    assert safety._measured_state_ok(0.7) is False


def test_historical_delayed_feedback_does_not_move_valid_window_backwards() -> None:
    clock, safety = _safety()
    current = replace(_robot_state(PROFILE, clock), stamp=0.5, fresh=True)
    safety.update_state(current, 0.5)
    assert safety.current_state().last_valid_state_at == pytest.approx(0.5)

    delayed = replace(current, stamp=0.1)
    safety.update_state(delayed, 0.6)
    assert safety.current_state().last_valid_state_at == pytest.approx(0.5)
    assert safety._measured_state_ok(0.6) is True


def test_fresh_complete_feedback_recovers_reset_and_arm() -> None:
    clock, safety = _safety()
    stale_robot = replace(_robot_state(PROFILE, clock), stamp=0.0, fresh=False)
    safety.update_state(stale_robot, 1.0)
    with pytest.raises(MotionRejected):
        _reset(safety)

    fresh_robot = replace(_robot_state(PROFILE, clock), stamp=1.0, fresh=True)
    safety.update_state(fresh_robot, 1.0)
    _reset(safety)
    safety.arm(
        operator_id="operator",
        checklist_hash="provenance",
        confirm_phrase=safety.limits.arm_confirm_phrase,
        contract=CONTRACT.version,
        profile_hash=PROFILE.profile_hash,
    )


def test_missing_invalid_and_future_timestamps_are_rejected() -> None:
    clock, safety = _safety()
    base = replace(_robot_state(PROFILE, clock), stamp=0.0, fresh=True)

    for bad_stamp in (float("nan"), 2.0, None):
        robot = replace(base, stamp=bad_stamp)
        safety.latch(ErrorCode.SAFETY_STOP_LATCHED, "provenance")
        safety.update_state(robot, 1.0)
        assert safety._measured_state_ok(1.0) is False
        assert safety.current_state().last_valid_state_at == pytest.approx(0.0)
        with pytest.raises(MotionRejected):
            _reset(safety)


def test_gateway_and_executor_use_the_same_measured_stamp() -> None:
    hardware = _hardware(_channel(0.0))
    gateway_robot = hardware.state(now=0.4, freshness_now=0.4)
    assert gateway_robot.stamp == pytest.approx(0.0)

    _, _, executor, _, _ = _setup()
    state = _channel(time.monotonic() - 0.2)
    robot = executor._robot_state(state, executor._now())
    assert robot.stamp == pytest.approx(executor._now() - 0.2, abs=0.02)
    assert robot.fresh is True


def test_expired_stamp_cannot_authorize_begin_motion_or_validate() -> None:
    clock, safety = _safety()
    fresh = replace(_robot_state(PROFILE, clock), stamp=0.0, fresh=True)
    safety.update_state(fresh, 0.0)
    safety.arm(
        operator_id="operator",
        checklist_hash="provenance",
        confirm_phrase=safety.limits.arm_confirm_phrase,
        contract=CONTRACT.version,
        profile_hash=PROFILE.profile_hash,
    )
    clock.advance(1.0)
    with pytest.raises(MotionRejected) as begin:
        safety.begin_motion()
    assert begin.value.code in {ErrorCode.STATE_STALE.value, ErrorCode.SYSTEM_DISARMED.value}

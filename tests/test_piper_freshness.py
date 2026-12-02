"""Deterministic feedback-freshness tests for the PiPER safety chain.

These tests intentionally use explicit timestamps instead of sleeping: the
feedback age is data, so the test can make a state arbitrarily old without a
wall-clock wait or a probability-based race.
"""

from __future__ import annotations

from pathlib import Path
import time

import pytest

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import MotionRejected
from jcheng_system_core.timebase import Clock
from jcheng_vendor.piper_bridge import PiperCanBridge
from jcheng_vendor.piper_readonly import (
    ARM_STATUS_NORMAL,
    CTRL_MODE_CAN,
    JOINT_NAMES,
    PiperChannelState,
    PiperStatus,
)
from jcheng_vendor.piper_stack import PiperGatewayHardware

from test_piper_bridge import FOLLOWER, FakeBus
from test_piper_executor import _command, _setup

ROOT = Path(__file__).resolve().parents[1]
PROFILE = RobotProfile.from_file(ROOT / "configs" / "robots" / "piper_x" / "profile.yaml")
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


def _state(
    now: float,
    *,
    joint_age_s: float = 0.0,
    status_age_s: float = 0.0,
) -> PiperChannelState:
    state = PiperChannelState(
        joints_deg=dict(JOINTS),
        status=_status(),
        gripper=None,
        frames=4,
    )
    # Set explicitly after construction so the same test can run against the
    # pre-fix dataclass (which had no timestamp fields) and the fixed one.
    state.status_at = now - status_age_s
    state.joint_seen_at = {name: now - joint_age_s for name in JOINT_NAMES}
    state.gripper_at = now
    state.last_frame_at = now
    return state


class _GatewayBridge:
    def __init__(self, state: PiperChannelState | None) -> None:
        self.state = state

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        assert self.state is not None
        return self.state


def _gateway(state: PiperChannelState) -> PiperGatewayHardware:
    return PiperGatewayHardware(_GatewayBridge(state), PROFILE, Clock())


def test_complete_cache_does_not_stay_fresh_when_bus_is_silent() -> None:
    hardware = _gateway(_state(time.monotonic(), joint_age_s=10.0, status_age_s=10.0))
    hardware.read_state(0.0)
    assert hardware.state().fresh is False


def test_joint_feedback_frozen_while_status_updates_is_stale() -> None:
    hardware = _gateway(_state(time.monotonic(), joint_age_s=10.0, status_age_s=0.0))
    hardware.read_state(0.0)
    assert hardware.state().fresh is False


def test_status_feedback_frozen_while_joints_update_is_stale() -> None:
    hardware = _gateway(_state(time.monotonic(), joint_age_s=0.0, status_age_s=10.0))
    hardware.read_state(0.0)
    assert hardware.state().fresh is False


def test_unrelated_can_frames_do_not_refresh_feedback_time() -> None:
    state = _state(time.monotonic(), joint_age_s=10.0, status_age_s=10.0)
    assert state.apply(0x1C0, bytes(8)) is False
    hardware = _gateway(state)
    hardware.read_state(0.0)
    assert hardware.state().fresh is False


def test_continuous_complete_feedback_is_fresh() -> None:
    hardware = _gateway(_state(time.monotonic()))
    hardware.read_state(0.0)
    assert hardware.state().fresh is True


def test_freshness_boundary_is_inclusive_and_over_age_is_stale() -> None:
    state = _state(100.0, joint_age_s=0.5, status_age_s=0.5)
    assert state.is_fresh(now=100.0, max_age_s=0.5) is True
    assert state.is_fresh(now=100.000001, max_age_s=0.5) is False
    with pytest.raises(ValueError):
        state.is_fresh(now=100.0, max_age_s=-0.001)


def test_gateway_and_executor_both_reject_stale_feedback() -> None:
    old = _state(time.monotonic(), joint_age_s=10.0, status_age_s=10.0)
    hardware = _gateway(old)
    hardware.read_state(0.0)
    assert hardware.state().fresh is False

    _, _, executor, bridge, _ = _setup()
    bridge.read_state = lambda timeout_s=0.2: old
    with pytest.raises(MotionRejected, match="stale"):
        executor._read()


def test_freshness_is_checked_before_motion_enable_writes() -> None:
    profile, contract, executor, bridge, lease = _setup()
    old = _state(time.monotonic(), joint_age_s=10.0, status_age_s=10.0)
    bridge.read_state = lambda timeout_s=0.2: old

    result = executor.execute(_command(profile, contract, lease))

    assert result.outcome == "UNKNOWN"
    assert bridge.enable_calls == 0
    assert bridge.mode_calls == 0
    assert bridge.sent == []


def test_executor_update_safety_latches_stale_feedback() -> None:
    _, _, executor, _, _ = _setup()
    executor._update_safety(
        _state(time.monotonic(), joint_age_s=10.0, status_age_s=10.0),
        executor._now(),
    )
    safety = executor.safety.current_state()
    assert safety.stop_latched is True
    assert "STATE_STALE" in safety.violation_codes


def test_first_connection_has_no_fresh_state() -> None:
    hardware = PiperGatewayHardware(_GatewayBridge(None), PROFILE, Clock())
    assert hardware.state().fresh is False


def test_feedback_recovers_after_new_complete_frames() -> None:
    state = _state(time.monotonic(), joint_age_s=10.0, status_age_s=10.0)
    bridge = _GatewayBridge(state)
    hardware = PiperGatewayHardware(bridge, PROFILE, Clock())
    hardware.read_state(0.0)
    assert hardware.state().fresh is False
    bridge.state = _state(time.monotonic())
    hardware.read_state(0.0)
    assert hardware.state().fresh is True


def test_returned_state_is_a_snapshot_not_the_mutable_cache() -> None:
    bus = FakeBus()
    bus.state = _state(time.monotonic())
    bridge = PiperCanBridge(FOLLOWER, bus=bus)
    snapshot = bridge.read_state(0.1)
    bus.state.joints_deg["joint1"] = 999.0
    assert snapshot.joints_deg["joint1"] != 999.0


def test_fake_clock_0_6_stale_state_latches_safety() -> None:
    hardware = _gateway(_state(0.0))
    hardware.read_state(0.0)
    assert hardware.state(now=0.0, freshness_now=0.0).fresh is True
    stale = hardware.state(now=0.6, freshness_now=0.6)
    assert stale.fresh is False

    _, _, executor, _, _ = _setup()
    executor.safety.update_state(stale, 0.6)
    safety = executor.safety.current_state()
    assert safety.stop_latched is True
    assert "STATE_STALE" in safety.violation_codes


def test_same_value_new_frame_refreshes_receipt_time() -> None:
    from jcheng_vendor.piper_readonly import CAN_ID_STATUS
    from test_piper_readonly import LEADER_STATUS

    state = _state(1.0)
    before = state.last_frame_at
    state.apply(CAN_ID_STATUS, LEADER_STATUS, now=1.1)
    assert state.last_frame_at == pytest.approx(1.1)
    assert state.status_at == pytest.approx(1.1)
    assert state.last_frame_at is not None and before is not None
    assert state.last_frame_at > before
    assert state.is_fresh(now=1.1, max_age_s=0.5) is True

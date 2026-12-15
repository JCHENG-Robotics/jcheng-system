"""Exercise the real PiPER executor with only the bundle's fake bridge."""

import math
import time

import pytest

from jcheng_vendor.piper_readonly import PiperGripper
from test_piper_executor import START_DEG, _setup, _step_command


def station(delta=0.5, *, ignore=False, tolerance=0.8):
    profile, contract, executor, bridge, lease = _setup(
        ignore_targets=ignore, tolerance_deg=tolerance
    )
    bridge.gripper = PiperGripper(angle_deg=0.0, effort=0, status_code=64)
    cmd = _step_command(
        profile, contract, lease, joint="joint6",
        target_rad=math.radians(START_DEG["joint6"] + delta), duration_s=0.5,
    )
    return executor, bridge, cmd


def assert_unverified(executor, bridge, command, result):
    assert result.outcome == "UNKNOWN", result
    assert result.reason_code == "MOTION_OUTCOME_UNKNOWN"
    assert not result.bus_verified
    assert executor.safety.current_state().stop_latched
    count = len(bridge.sent)
    assert executor.execute(command) == result
    assert len(bridge.sent) == count
    assert bridge.enable_calls == 1
    assert not bridge.gripper_sent


@pytest.mark.parametrize("delta,tolerance", [(0.5, 0.8), (-0.5, 0.8), (0.05, 0.1), (0.9, 1.0)])
def test_ignored_step_cannot_pass_on_settle_tolerance(delta, tolerance):
    executor, bridge, command = station(delta, ignore=True, tolerance=tolerance)
    result = executor.execute(command)
    assert_unverified(executor, bridge, command, result)
    assert "displacement" in result.message


@pytest.mark.parametrize("delta", [0.5, -0.5])
def test_verified_step_preserves_unrequested_joints_and_gripper(delta):
    executor, bridge, command = station(delta)
    result = executor.execute(command)
    assert result.outcome == "COMPLETED" and result.bus_verified
    assert not bridge.gripper_sent and bridge.enable_calls == 1
    assert all(frame[:5] == bridge.sent[0][:5] for frame in bridge.sent)
    assert bridge.sent[-1][5] - bridge.sent[0][5] == round(1000 * delta)


@pytest.mark.parametrize("bad", ["missing", "old", "future", "nonfinite", "fault", "invalid"])
def test_unverifiable_gripper_rejects_before_setup(bad):
    executor, bridge, command = station()
    read = bridge.read_state

    def invalid(timeout_s=0.2):
        state = read(timeout_s)
        if bad == "missing":
            state.gripper = None
        elif bad == "old":
            state.gripper_at = time.monotonic() - 10
        elif bad == "future":
            state.gripper_at = time.monotonic() + 10
        elif bad == "nonfinite":
            state.gripper_at = math.nan
        elif bad == "fault":
            state.gripper = PiperGripper(0, 0, 0x10)
        else:
            state.gripper = PiperGripper(math.nan, 0, 0)
        return state

    bridge.read_state = invalid
    result = executor.execute(command)
    assert result.outcome == "REJECTED" and not result.bus_verified
    assert bridge.enable_calls == bridge.mode_calls == 0
    assert not bridge.sent and not bridge.gripper_sent
    assert not executor.safety.active_motion


@pytest.mark.parametrize("delta", [0.0, 0.0001])
def test_zero_at_bus_resolution_rejected_without_enabling(delta):
    executor, bridge, command = station(delta)
    result = executor.execute(command)
    assert result.outcome == "REJECTED"
    assert bridge.enable_calls == 0 and not bridge.sent and not bridge.gripper_sent
    assert not executor.safety.active_motion


@pytest.mark.parametrize("fault", ["stall", "reverse", "overshoot", "drift", "gripper",
                                   "cached_gripper", "cached_joint", "cached_status"])
def test_changed_or_unconfirmed_feedback_prevents_success(fault):
    executor, bridge, command = station()
    read = bridge.read_state
    goal = round((START_DEG["joint6"] + 0.5) * 1000)
    prior = None

    def corrupted(timeout_s=0.2):
        nonlocal prior
        state = read(timeout_s)
        if not bridge.sent or bridge.sent[-1][5] != goal:
            prior = time.monotonic()
            return state
        if fault in ("stall", "reverse", "overshoot"):
            delta = {"stall": 0.39, "reverse": -0.1, "overshoot": 0.61}[fault]
            state.joints_deg["joint6"] = START_DEG["joint6"] + delta
        elif fault == "drift":
            state.joints_deg["joint1"] += 0.101
        elif fault == "gripper":
            state.gripper = PiperGripper(0.001, 0, 64)
        elif fault == "cached_gripper":
            state.gripper_at = prior
        elif fault == "cached_joint":
            state.joint_seen_at["joint3"] = prior
        else:
            state.status_at = prior
        return state

    bridge.read_state = corrupted
    result = executor.execute(command)
    assert_unverified(executor, bridge, command, result)


@pytest.mark.parametrize("delta,axis,change", [
    (0.5, "joint1", -0.215),  # unloaded reference changed before enabling
    (-0.5, "joint4", 0.101),
    (0.5, "joint6", -0.001),  # would silently become a larger step
    (0.05, "joint6", 0.04),   # already moved through most of the step
    (0.05, "joint6", 0.06),   # requested direction reversed
    (0.9, "joint1", 0.215),
])
def test_start_change_rejected_before_any_write(delta, axis, change):
    executor, bridge, cmd = station(delta)
    bridge.joints[axis] += change
    result = executor.execute(cmd)
    assert result.outcome == "REJECTED" and not result.bus_verified
    assert result.reason_code == "START_STATE"
    assert not bridge.sent and not bridge.gripper_sent
    assert not bridge.enable_calls and not bridge.mode_calls
    assert not bridge.quick_stops and not bridge.hold_poses
    assert not executor.active


def test_unchanged_anchor_rechecked_against_fresh_bus_sample():
    executor, bridge, cmd = station()
    bridge.joints["joint1"] += 0.025
    assert executor.execute(cmd).outcome == "COMPLETED"
    assert all(p[0] == round((START_DEG["joint1"] + 0.025) * 1000)
               for p in bridge.sent)


def test_start_reference_is_not_a_mutable_alias():
    executor, bridge, cmd = station()
    last = executor.safety.last_state
    read = bridge.read_state

    def changed(timeout_s=0.2):
        last.positions[0] -= math.radians(0.215)
        bridge.joints["joint1"] -= 0.215
        return read(timeout_s)

    bridge.read_state = changed
    assert executor.execute(cmd).outcome == "REJECTED"
    assert not bridge.enable_calls and not bridge.sent and not bridge.gripper_sent

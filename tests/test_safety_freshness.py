"""AQA-01: measured-state freshness must survive reset/arm/heartbeat paths."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import pytest

from jcheng_system_core.config import RobotProfile, load_contract
from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.models import RobotState
from jcheng_system_core.safety import SafetyLimits, SafetySupervisor
from jcheng_system_core.timebase import ManualClock

from test_piper_executor import _command, _robot_state, _setup

ROOT = Path(__file__).resolve().parents[1]


def _safety():
    profile = RobotProfile.from_file(ROOT / "configs" / "robots" / "piper_x" / "profile.yaml")
    contract = load_contract(ROOT / "configs" / "contract.yaml")
    clock = ManualClock()
    safety = SafetySupervisor(profile, contract.version, clock, SafetyLimits())
    return profile, contract, clock, safety


def _state(profile: RobotProfile, clock: ManualClock, *, fresh: bool) -> RobotState:
    return replace(_robot_state(profile, clock), fresh=fresh, stamp=clock.now())


def _arm(safety: SafetySupervisor, contract, profile: RobotProfile) -> None:
    safety.arm(
        operator_id="operator",
        checklist_hash="aqa-01",
        confirm_phrase=safety.limits.arm_confirm_phrase,
        contract=contract.version,
        profile_hash=profile.profile_hash,
    )


def _reset(safety: SafetySupervisor, contract) -> None:
    safety.reset(
        operator_id="operator",
        reason="aqa-01",
        confirm_phrase=safety.limits.reset_confirm_phrase,
        contract=contract.version,
        bus_ok=True,
    )


def test_stale_update_after_latch_is_rejected_by_reset() -> None:
    profile, contract, clock, safety = _safety()
    clock.advance(1.0)
    safety.update_state(_state(profile, clock, fresh=True), clock.now())
    safety.latch(ErrorCode.SAFETY_STOP_LATCHED, "test stop")
    clock.advance(0.1)
    stale_at = clock.now()
    safety.update_state(_state(profile, clock, fresh=False), stale_at)

    with pytest.raises(MotionRejected) as exc:
        _reset(safety, contract)

    assert exc.value.code == ErrorCode.STATE_STALE.value
    state = safety.current_state()
    assert state.stop_latched is True
    assert state.last_valid_state_at == pytest.approx(1.0)


def test_heartbeat_cannot_mask_a_stale_measurement() -> None:
    profile, contract, clock, safety = _safety()
    clock.advance(1.0)
    safety.update_state(_state(profile, clock, fresh=True), clock.now())
    safety.latch(ErrorCode.SAFETY_STOP_LATCHED, "test stop")
    clock.advance(0.1)
    safety.update_state(_state(profile, clock, fresh=False), clock.now())
    clock.advance(0.2)
    safety.heartbeat(clock.now())

    with pytest.raises(MotionRejected) as exc:
        _reset(safety, contract)

    assert exc.value.code == ErrorCode.STATE_STALE.value
    assert safety.current_state().last_valid_state_at == pytest.approx(1.0)


def test_stale_state_cannot_be_rearmed_after_a_reset_attempt() -> None:
    profile, contract, clock, safety = _safety()
    clock.advance(1.0)
    safety.update_state(_state(profile, clock, fresh=False), clock.now())

    with pytest.raises(MotionRejected):
        _reset(safety, contract)
    with pytest.raises(MotionRejected):
        _arm(safety, contract, profile)
    assert safety.current_state().stop_latched is True


def test_fresh_recovery_allows_reset_and_arm() -> None:
    profile, contract, clock, safety = _safety()
    clock.advance(1.0)
    safety.update_state(_state(profile, clock, fresh=True), clock.now())
    safety.latch(ErrorCode.SAFETY_STOP_LATCHED, "test stop")
    clock.advance(0.1)
    safety.update_state(_state(profile, clock, fresh=False), clock.now())
    with pytest.raises(MotionRejected):
        _reset(safety, contract)

    clock.advance(0.1)
    fresh_at = clock.now()
    safety.update_state(_state(profile, clock, fresh=True), fresh_at)
    _reset(safety, contract)
    _arm(safety, contract, profile)
    assert safety.current_state().last_valid_state_at == pytest.approx(fresh_at)


def test_heartbeat_alone_does_not_authorize_arm() -> None:
    profile, contract, clock, safety = _safety()
    safety.heartbeat(0.0)
    safety.heartbeat(0.1)

    with pytest.raises(MotionRejected) as exc:
        _arm(safety, contract, profile)
    assert exc.value.code == ErrorCode.STATE_STALE.value


def test_expired_feedback_does_not_authorize_validation() -> None:
    profile, contract, executor, bridge, lease = _setup()
    now = executor.safety.clock.now()
    executor.safety.update_state(
        _robot_state(profile, executor.safety.clock),
        now - 1.0,
    )

    report = executor.validate(_command(profile, contract, lease))

    assert report.approved is False
    assert report.reason_code == ErrorCode.STATE_STALE.value


def test_last_valid_timestamp_ignores_heartbeat_and_stale_updates() -> None:
    profile, _, clock, safety = _safety()
    clock.advance(1.0)
    safety.update_state(_state(profile, clock, fresh=True), clock.now())
    assert safety.current_state().last_valid_state_at == pytest.approx(1.0)

    clock.advance(1.0)
    safety.heartbeat(clock.now())
    assert safety.current_state().last_valid_state_at == pytest.approx(1.0)

    clock.advance(1.0)
    safety.update_state(_state(profile, clock, fresh=False), clock.now())
    assert safety.current_state().last_valid_state_at == pytest.approx(1.0)

    clock.advance(1.0)
    fresh_at = clock.now()
    safety.update_state(_state(profile, clock, fresh=True), fresh_at)
    assert safety.current_state().last_valid_state_at == pytest.approx(fresh_at)

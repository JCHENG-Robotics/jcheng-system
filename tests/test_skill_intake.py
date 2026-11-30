from __future__ import annotations

import math

import pytest

from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.models import ContractVersion
from jcheng_system_core.skill_intake import SkillIntake, SkillIntentSample
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock

MODEL = "sha256:" + "a" * 64
DIRECTION = (0.01, 0.01, -0.01, 0.01, -0.01, 0.01)
STEPS = 50
STEP_INTERVAL = 1.0 / 30.0


def _stack(root):
    stack = MockStack.build(root, robot="piper_x", clock=ManualClock())
    stack.arm()
    return stack


def _intake(stack, **overrides):
    fields = dict(
        stack=stack,
        deadman_s=0.5,
        step_period_s=0.1,
        max_velocity_rad_s=0.5,
        allowed_models=frozenset({MODEL}),
    )
    fields.update(overrides)
    return SkillIntake(**fields)


def _sample(stack, *, seq: int = 1, scale: float = 1.0, **overrides):
    positions = tuple(
        DIRECTION[index] * scale * (step + 1)
        for step in range(STEPS)
        for index in range(len(DIRECTION))
    )
    fields = dict(
        seq=seq,
        source="jcheng-learning",
        contract=stack.version,
        model_sha256=MODEL,
        profile_id="piper_x",
        profile_version="1.0.0",
        profile_hash=stack.profile.profile_hash,
        observation_stamp_s=0.0,
        observation_age_max_ms=250,
        chain_id="",
        joint_names=tuple(stack.profile.joint_names),
        steps=STEPS,
        positions=positions,
        gripper_positions=(0.05,) * STEPS,
        gripper_unit="m",
        step_interval_s=STEP_INTERVAL,
        max_velocity_rad_s=0.5,
        duration_s=STEPS * STEP_INTERVAL,
        require_measured_state=True,
    )
    fields.update(overrides)
    return SkillIntentSample(**fields)


def test_single_step_goes_through_the_arbiter(root):
    stack = _stack(root)
    stack.lease(
        holder="operator", scope="arm", priority=40, ttl_ms=5000,
        deadman_required=True,
    )
    intake = _intake(stack)
    intake.on_intent(_sample(stack), now=0.0)
    result = intake.tick(0.0)
    assert result is not None
    assert result.outcome == "COMPLETED"
    assert result.bus_verified is True
    assert stack.hardware.positions == pytest.approx(list(DIRECTION), abs=1e-6)


def test_no_lease_is_rejected(root):
    stack = _stack(root)
    intake = _intake(stack)
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(_sample(stack), now=0.0)
    assert exc.value.code == ErrorCode.NO_LEASE.value


def test_contract_mismatch_is_rejected(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    contract = ContractVersion(
        major=stack.version.major,
        minor=stack.version.minor,
        patch=stack.version.patch,
        contract_hash="sha256:" + "b" * 64,
    )
    intake = _intake(stack)
    with pytest.raises(MotionRejected):
        intake.on_intent(_sample(stack, contract=contract), now=0.0)


def test_model_must_be_admitted(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack, allowed_models=frozenset({"sha256:" + "b" * 64}))
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(_sample(stack), now=0.0)
    assert exc.value.code == ErrorCode.CAPABILITY_MISMATCH.value


def test_profile_hash_must_match(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(
            _sample(stack, profile_hash="sha256:" + "b" * 64), now=0.0
        )
    assert exc.value.code == ErrorCode.PROFILE_HASH_MISMATCH.value


def test_sequence_must_increase(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack, seq=2), now=0.0)
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(_sample(stack, seq=2), now=0.1)
    assert exc.value.code == ErrorCode.INVALID_COMMAND.value


def test_joint_names_must_match_the_profile(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    names = list(stack.profile.joint_names)
    names[0] = "wrist"
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(_sample(stack, joint_names=tuple(names)), now=0.0)
    assert exc.value.code == ErrorCode.INVALID_COMMAND.value


def test_non_finite_position_is_rejected(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    positions = list(_sample(stack).positions)
    positions[3] = math.nan
    intake = _intake(stack)
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(_sample(stack, positions=tuple(positions)), now=0.0)
    assert exc.value.code == ErrorCode.INVALID_COMMAND.value


def test_unmeasured_intent_is_rejected(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(
            _sample(stack, require_measured_state=False), now=0.0
        )
    assert exc.value.code == ErrorCode.INVALID_COMMAND.value


@pytest.mark.parametrize("age", [0, 501])
def test_observation_age_bound_is_enforced(root, age):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    with pytest.raises(MotionRejected) as exc:
        intake.on_intent(_sample(stack, observation_age_max_ms=age), now=0.0)
    assert exc.value.code == ErrorCode.INVALID_COMMAND.value


def test_deadman_timeout_aborts_without_latch(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack), now=0.0)
    assert intake.tick(0.0) is not None
    assert intake.tick(0.6) is None
    assert intake.active is False
    assert stack.safety.stop_latched is False


def test_explicit_stop_latches(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack), now=0.0)
    result = intake.stop("operator_stop", now=0.01)
    assert result.accepted is True
    assert stack.safety.stop_latched is True


def test_target_is_clamped_to_the_step_bound(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack, scale=10.0), now=0.0)
    result = intake.tick(0.0)
    assert result is not None and result.outcome == "COMPLETED"
    assert stack.hardware.positions == pytest.approx(
        [0.05 * value / 0.01 for value in DIRECTION], abs=1e-6
    )


def test_chunk_advances_with_the_step_period(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack), now=0.0)
    assert intake.tick(0.0) is not None
    assert intake.tick(0.1) is not None
    # 0.1 s / (1/30) s = step 3; the target row is 4 * DIRECTION.
    assert stack.hardware.positions == pytest.approx(
        [4 * value for value in DIRECTION], abs=1e-6
    )


def test_stale_state_stops_the_session(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack), now=0.0)
    stack.hardware.fresh = False
    assert intake.tick(0.0) is None
    assert intake.active is False
    assert intake.stop_reason == ErrorCode.STATE_STALE.value


def test_state_reports_the_latest_intent(root):
    stack = _stack(root)
    stack.lease(holder="operator", scope="arm", ttl_ms=5000)
    intake = _intake(stack)
    intake.on_intent(_sample(stack, seq=7), now=0.0)
    state = intake.state()
    assert state["active"] is True
    assert state["last_seq"] == 7
    assert state["latest"]["model_sha256"] == MODEL
    assert state["latest"]["steps"] == STEPS

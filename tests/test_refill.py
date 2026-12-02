"""R8a refill identity, horizon and replace-future tests (no ROS)."""

from __future__ import annotations

import pytest

from jcheng_system_core.refill import (
    ACCEPT,
    MOTION_STOPPING,
    MOTION_TERMINAL,
    REFILL_ACTIVE,
    REFILL_GENERATION_STALE,
    REFILL_HORIZON_EXPIRED,
    REFILL_HORIZON_TOO_LONG,
    REFILL_OBSERVATION_MISMATCH,
    REFILL_REPLACED,
    REFILL_TOO_LARGE,
    REPLACE_FUTURE,
    RefillChunk,
    RefillState,
)


def _chunk(**overrides) -> RefillChunk:
    values = {
        'observation_id': 'obs-1',
        'event_generation': 1,
        'observation_stamp_s': 10.0,
        'horizon_ms': 1000,
        'steps': 5,
        'step_interval_s': 0.02,
        'continuous_refill': False,
    }
    values.update(overrides)
    return RefillChunk(**values)


def test_first_chunk_is_accepted():
    state = RefillState()
    decision = state.on_chunk(_chunk(), now_s=10.1)

    assert decision.accepted is True
    assert decision.action == ACCEPT
    assert decision.accepted_steps == 5
    assert decision.replaced_steps == 0
    assert state.active is True
    assert state.future_steps == 5


def test_old_generation_is_rejected():
    state = RefillState()
    state.on_chunk(_chunk(event_generation=2, observation_id='obs-2'), now_s=10.1)

    decision = state.on_chunk(_chunk(event_generation=1), now_s=10.1)

    assert decision.accepted is False
    assert decision.reason_code == REFILL_GENERATION_STALE


def test_generation_must_not_reuse_the_previous_observation_id():
    state = RefillState()
    state.on_chunk(_chunk(event_generation=1, observation_id='obs-1'), now_s=10.1)

    decision = state.on_chunk(
        _chunk(event_generation=2, observation_id='obs-1'), now_s=10.1
    )

    assert decision.accepted is False
    assert decision.reason_code == REFILL_OBSERVATION_MISMATCH


def test_same_generation_with_a_different_observation_is_rejected():
    state = RefillState()
    state.on_chunk(_chunk(event_generation=1, observation_id='obs-1'), now_s=10.1)

    decision = state.on_chunk(
        _chunk(event_generation=1, observation_id='obs-2'), now_s=10.1
    )

    assert decision.accepted is False
    assert decision.reason_code == REFILL_OBSERVATION_MISMATCH


def test_horizon_is_measured_from_the_observation_stamp():
    state = RefillState()

    decision = state.on_chunk(_chunk(horizon_ms=100), now_s=10.2)

    assert decision.accepted is False
    assert decision.reason_code == REFILL_HORIZON_EXPIRED


def test_horizon_and_step_limits_are_rejected_not_clamped():
    state = RefillState(max_horizon_ms=500, max_steps_per_chunk=10)

    too_long = state.on_chunk(_chunk(horizon_ms=501), now_s=10.1)
    too_large = state.on_chunk(_chunk(steps=11), now_s=10.1)

    assert too_long.reason_code == REFILL_HORIZON_TOO_LONG
    assert too_large.reason_code == REFILL_TOO_LARGE
    assert state.active is False


def test_continuous_refill_replaces_only_the_future():
    state = RefillState()
    state.on_chunk(_chunk(steps=10), now_s=10.1)
    state.note_consumed(3)

    decision = state.on_chunk(
        _chunk(
            observation_id='obs-2',
            event_generation=2,
            steps=4,
            continuous_refill=True,
        ),
        now_s=10.1,
    )

    assert decision.accepted is True
    assert decision.action == REPLACE_FUTURE
    assert decision.reason_code == REFILL_REPLACED
    assert decision.replaced_steps == 7
    assert decision.accepted_steps == 4
    assert state.active_consumed_steps == 0
    assert state.future_steps == 4


def test_non_continuous_chunk_while_active_is_rejected():
    state = RefillState()
    state.on_chunk(_chunk(steps=10), now_s=10.1)
    state.note_consumed(3)

    decision = state.on_chunk(
        _chunk(observation_id='obs-2', event_generation=2, steps=4), now_s=10.1
    )

    assert decision.accepted is False
    assert decision.reason_code == REFILL_ACTIVE
    assert state.active_consumed_steps == 3


def test_a_new_chunk_is_accepted_after_the_active_one_is_consumed():
    state = RefillState()
    state.on_chunk(_chunk(steps=2), now_s=10.1)
    assert state.note_consumed(2) == 0
    assert state.active is False

    decision = state.on_chunk(
        _chunk(
            observation_id='obs-2',
            event_generation=2,
            steps=3,
            continuous_refill=False,
        ),
        now_s=10.1,
    )

    assert decision.accepted is True
    assert decision.action == ACCEPT
    assert decision.replaced_steps == 0


def test_terminal_and_stopping_sessions_reject_refills():
    state = RefillState()

    assert state.on_chunk(_chunk(), now_s=10.1, terminal=True).reason_code == MOTION_TERMINAL
    assert state.on_chunk(_chunk(), now_s=10.1, stopping=True).reason_code == MOTION_STOPPING


def test_snapshot_reports_the_cursor():
    state = RefillState()
    state.on_chunk(_chunk(steps=4), now_s=10.1)
    state.note_consumed(1)

    view = state.snapshot()
    assert view['active'] is True
    assert view['active_total_steps'] == 4
    assert view['active_consumed_steps'] == 1
    assert view['future_steps'] == 3


def test_invalid_chunk_fields_are_rejected_at_construction():
    with pytest.raises(ValueError):
        _chunk(observation_id='')
    with pytest.raises(ValueError):
        _chunk(steps=0)
    with pytest.raises(ValueError):
        _chunk(horizon_ms=0)
    with pytest.raises(ValueError):
        _chunk(event_generation=-1)


def test_accepts_a_learning_envelope_dict_shape():
    """R8b learning envelope -> R8a fields (ns -> s conversion at the seam)."""
    payload = {
        'schema': 'jcheng.learning.refill-envelope.v1',
        'observation_id': 'obs-learning-1',
        'event_generation': 4,
        'observation_stamp_ns': 10_000_000_000,
        'horizon_ms': 500,
        'steps': 3,
        'step_interval_ns': 20_000_000,
        'continuous_refill': True,
    }
    chunk = RefillChunk(
        observation_id=payload['observation_id'],
        event_generation=payload['event_generation'],
        observation_stamp_s=payload['observation_stamp_ns'] / 1e9,
        horizon_ms=payload['horizon_ms'],
        steps=payload['steps'],
        step_interval_s=payload['step_interval_ns'] / 1e9,
        continuous_refill=payload['continuous_refill'],
    )

    decision = RefillState().on_chunk(chunk, now_s=10.1)

    assert decision.accepted is True
    assert decision.accepted_steps == 3

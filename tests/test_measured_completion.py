"""Tests for the field-hardened measured completion policy (R3e3d).

The cases mirror the 3PI field rules:
* only a new, healthy measured sample may start/advance dwell;
* a frozen or stale sample never accumulates dwell;
* a target already inside tolerance needs motion evidence unless it is an
  exact no-op;
* missing velocity/source/validity blocks completion instead of weakening it.
"""

from __future__ import annotations

import pytest

from jcheng_system_core.measured_completion import (
    CompletionEvidence,
    FULL_VALID_MASK,
    MeasuredCompletionConfig,
    MeasuredCompletionTracker,
    MeasuredSample,
    QUALITY_MEASURED,
    QUALITY_SIMULATED,
    QUALITY_UNKNOWN,
)

MS = 1_000_000
DWELL_NS = 100 * MS


def sample(
    position: float,
    *,
    stamp_ms: int,
    now_ms: int | None = None,
    velocity: float = 0.0,
    quality: int = QUALITY_MEASURED,
    valid_mask: int = FULL_VALID_MASK,
) -> MeasuredSample:
    now_ms = stamp_ms if now_ms is None else now_ms
    return MeasuredSample(
        position=(position,) * 7,
        velocity=(velocity,) * 7,
        stamp_ns=stamp_ms * MS,
        now_ns=now_ms * MS,
        quality=quality,
        valid_mask=valid_mask,
    )


def tracker(
    target: float = 0.1,
    *,
    start: float | None = 0.0,
    config: MeasuredCompletionConfig | None = None,
) -> MeasuredCompletionTracker:
    tracker = MeasuredCompletionTracker(config)
    tracker.start(
        (target,) * 7,
        None if start is None else (start,) * 7,
    )
    return tracker


def test_exact_noop_completes_after_dwell_without_motion():
    t = tracker(target=0.0, start=0.0)
    assert t.observe(sample(0.0, stamp_ms=1)) is CompletionEvidence.NONE
    assert t.observe(sample(0.0, stamp_ms=51)) is CompletionEvidence.NONE
    assert t.observe(sample(0.0, stamp_ms=151)) is CompletionEvidence.NO_MOTION_REQUIRED


def test_small_nonzero_target_requires_motion_evidence():
    t = tracker(target=0.01, start=0.0)
    assert t.requires_motion_evidence
    assert not t.no_motion_required

    # Inside tolerance but still at the start pose: the position gate passes,
    # yet no motion has been observed.
    assert t.observe(sample(0.0, stamp_ms=1)) is CompletionEvidence.NONE
    assert t.reason == "motion_evidence_missing"

    # A measured move beyond the evidence epsilon unlocks the dwell.
    assert t.observe(sample(0.011, stamp_ms=11)) is CompletionEvidence.NONE
    assert t.observe(sample(0.011, stamp_ms=61)) is CompletionEvidence.NONE
    assert t.observe(sample(0.011, stamp_ms=111)) is CompletionEvidence.REACHED


def test_target_outside_tolerance_needs_no_explicit_motion_evidence():
    t = tracker(target=0.1, start=0.0)
    assert not t.requires_motion_evidence
    assert t.observe(sample(0.1, stamp_ms=1)) is CompletionEvidence.NONE
    assert t.observe(sample(0.1, stamp_ms=101)) is CompletionEvidence.REACHED


def test_frozen_sample_never_accumulates_dwell():
    t = tracker(target=0.1, start=0.0)
    t.observe(sample(0.1, stamp_ms=1))
    for now_ms in range(1, 200, 20):
        assert t.observe(sample(0.1, stamp_ms=1, now_ms=now_ms)) is CompletionEvidence.NONE
    assert t.reason == "sample_not_new"


def test_stale_sample_never_completes():
    t = tracker(target=0.1, start=0.0)
    t.observe(sample(0.1, stamp_ms=1))
    # now is 500 ms after the sample; max age is 200 ms.
    assert t.observe(sample(0.1, stamp_ms=11, now_ms=511)) is CompletionEvidence.NONE
    assert t.reason == "sample_stale"


def test_unknown_quality_never_completes():
    t = tracker(target=0.1, start=0.0)
    for stamp in range(1, 300, 20):
        result = t.observe(
            sample(0.1, stamp_ms=stamp, quality=QUALITY_UNKNOWN)
        )
        assert result is CompletionEvidence.NONE
    assert t.reason == "sample_quality"


def test_incomplete_valid_mask_never_completes():
    t = tracker(target=0.1, start=0.0)
    result = t.observe(sample(0.1, stamp_ms=1, valid_mask=FULL_VALID_MASK & 0x3F))
    assert result is CompletionEvidence.NONE
    assert t.reason == "sample_valid_mask"


def test_missing_velocity_never_completes():
    t = tracker(target=0.1, start=0.0)
    result = t.observe(
        MeasuredSample(
            position=(0.1,) * 7,
            velocity=(),
            stamp_ns=1 * MS,
            now_ns=1 * MS,
            quality=QUALITY_MEASURED,
            valid_mask=FULL_VALID_MASK,
        )
    )
    assert result is CompletionEvidence.NONE
    assert t.reason == "sample_width"


def test_non_finite_sample_never_completes():
    t = tracker(target=0.1, start=0.0)
    result = t.observe(
        MeasuredSample(
            position=(0.1, 0.1, 0.1, float("nan"), 0.1, 0.1, 0.1),
            velocity=(0.0,) * 7,
            stamp_ns=1 * MS,
            now_ns=1 * MS,
            quality=QUALITY_MEASURED,
            valid_mask=FULL_VALID_MASK,
        )
    )
    assert result is CompletionEvidence.NONE
    assert t.reason == "sample_non_finite"


def test_velocity_above_limit_resets_dwell():
    t = tracker(target=0.1, start=0.0)
    t.observe(sample(0.1, stamp_ms=1))
    assert t.observe(sample(0.1, stamp_ms=51, velocity=0.2)) is CompletionEvidence.NONE
    assert t.reason == "velocity_above_limit"
    assert t.observe(sample(0.1, stamp_ms=81)) is CompletionEvidence.NONE
    assert t.observe(sample(0.1, stamp_ms=161)) is CompletionEvidence.NONE
    assert t.observe(sample(0.1, stamp_ms=191)) is CompletionEvidence.REACHED


def test_position_outside_tolerance_resets_dwell():
    t = tracker(target=0.1, start=0.0)
    t.observe(sample(0.1, stamp_ms=1))
    assert t.observe(sample(0.07, stamp_ms=51)) is CompletionEvidence.NONE
    assert t.reason == "outside_tolerance"
    assert t.observe(sample(0.1, stamp_ms=81)) is CompletionEvidence.NONE
    assert t.observe(sample(0.1, stamp_ms=191)) is CompletionEvidence.REACHED


def test_unavailable_start_blocks_completion_even_outside_tolerance():
    t = tracker(target=0.1, start=None)
    assert t.requires_motion_evidence
    for stamp in range(1, 300, 20):
        assert t.observe(sample(0.1, stamp_ms=stamp)) is CompletionEvidence.NONE
    assert t.reason == "motion_evidence_unavailable"


def test_simulated_quality_is_accepted():
    t = tracker(target=0.1, start=0.0)
    assert t.observe(sample(0.1, stamp_ms=1, quality=QUALITY_SIMULATED)) is CompletionEvidence.NONE
    assert t.observe(sample(0.1, stamp_ms=101, quality=QUALITY_SIMULATED)) is CompletionEvidence.REACHED


def test_config_rejects_zero_dwell():
    with pytest.raises(ValueError):
        MeasuredCompletionConfig(dwell_s=0.0)


def test_tracker_rejects_wrong_target_width():
    t = MeasuredCompletionTracker()
    t.start((0.0, 0.0), (0.0,) * 7)
    assert t.observe(sample(0.0, stamp_ms=1)) is CompletionEvidence.NONE
    assert t.reason == "target_width"

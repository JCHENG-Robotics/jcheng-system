"""ServoStream tests: tick, clamp, staleness, hold/reject budgets."""

import math

import numpy as np
import pytest

from jcheng_system_core.servo import ServoRejected, ServoStep
from jcheng_system_core.servo_stream import (
    ServoStream,
    ServoStreamConfig,
    StreamOutcome,
    StreamTarget,
)

TICK = 0.05
JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def make_step(target_positions, joint_step_rad=0.01) -> ServoStep:
    return ServoStep(
        joint_names=JOINTS,
        target_positions=tuple(float(v) for v in target_positions),
        duration_s=0.04,
        tcp_position=(0.25, 0.0, 0.10),
        target_position=(0.25, 0.0, 0.10),
        remaining_position_error_m=0.0,
        remaining_rotation_error_rad=0.0,
        yaw_error_rad=0.0,
        joint_step_rad=joint_step_rad,
        converged=False,
        ik_position_error_m=0.0,
        ik_rotation_error_rad=0.0,
        iterations=1,
    )


class FakeSink:
    def __init__(self, accept: bool = True) -> None:
        self.accept = accept
        self.sent = []
        self.holds = []

    def send(self, target_positions, duration_s):
        self.sent.append((target_positions, duration_s))
        return self.accept

    def hold(self, reason):
        self.holds.append(reason)


def make_stream(*, step=None, target=None, accept=True, last=None,
                config=None, compute_raises=False):
    state = np.zeros(6)
    sink = FakeSink(accept=accept)
    target_box = {"target": target if target is not None
                  else StreamTarget(tcp=np.eye(4), stamp_s=0.0)}

    def compute(current, target_tcp):
        if compute_raises:
            raise ServoRejected("out of reach")
        return step if step is not None else make_step([0.0] * 6)

    stream = ServoStream(
        config or ServoStreamConfig(),
        compute,
        lambda: target_box["target"],
        lambda: state,
        sink,
        last_target=last,
    )
    return stream, sink, target_box


def test_the_first_tick_commands_the_step():
    stream, sink, _ = make_stream(step=make_step([0.01, 0, 0, 0, 0, 0]))
    outcome, detail = stream.tick(now=0.0)
    assert outcome is StreamOutcome.STEPPED
    assert sink.sent and sink.sent[0][1] == pytest.approx(TICK)
    assert sink.sent[0][0][0] == pytest.approx(0.01)
    assert stream.last_target is not None
    assert detail["target_age_s"] == pytest.approx(0.0)


def test_a_step_is_clamped_against_the_last_command():
    stream, sink, _ = make_stream(
        step=make_step([math.radians(4.0)] * 6),
        last=np.zeros(6),
    )
    stream.tick(now=0.0)
    assert sink.sent[0][0] == pytest.approx((0.025,) * 6)
    assert stream.stats.max_command_delta_rad == pytest.approx(0.025)


def test_a_refused_setpoint_fails_closed():
    stream, sink, _ = make_stream(accept=False)
    outcome, detail = stream.tick(now=0.0)
    assert outcome is StreamOutcome.REJECTED
    assert "setpoint" in detail["stop_reason"]
    assert sink.holds


def test_a_stale_target_holds_once_then_stops():
    stream, sink, _ = make_stream(
        target=StreamTarget(tcp=np.eye(4), stamp_s=-10.0))
    outcomes = [stream.tick(now=0.0)[0] for _ in range(5)]
    assert outcomes[:4] == [StreamOutcome.HELD_STALE] * 4
    assert outcomes[-1] is StreamOutcome.STOPPED
    # One hold command per episode, not one per tick.
    assert len(sink.holds) == 1
    assert sink.sent == []


def test_a_control_law_rejection_surfaces_immediately():
    stream, sink, _ = make_stream(compute_raises=True)
    outcome, detail = stream.tick(now=0.0)
    assert outcome is StreamOutcome.REJECTED
    assert "control-law" in detail["stop_reason"]
    assert stream.stats.rejected == 1


def test_a_deadline_streak_holds_then_stops():
    stream, sink, _ = make_stream()
    stream.tick(now=0.0)
    outcomes = []
    now = 0.0
    for _ in range(9):
        now += 2.0 * TICK  # every tick is late
        outcomes.append(stream.tick(now=now)[0])
    assert StreamOutcome.HELD_OVERRUN in outcomes
    assert outcomes[-1] is StreamOutcome.STOPPED
    assert sink.holds


def test_a_fresh_step_clears_the_hold_budget():
    stream, sink, box = make_stream()
    box["target"] = StreamTarget(tcp=np.eye(4), stamp_s=-10.0)
    for _ in range(3):
        stream.tick(now=0.0)
    assert stream.holding
    box["target"] = StreamTarget(tcp=np.eye(4), stamp_s=0.0)
    outcome, _ = stream.tick(now=0.0)
    assert outcome is StreamOutcome.STEPPED
    assert not stream.holding


def test_stats_and_detail_are_evidence_ready():
    stream, _, _ = make_stream(step=make_step([0.01, 0, 0, 0, 0, 0]))
    stream.tick(now=0.0)
    stats = stream.stats.to_dict()
    assert stats["ticks"] == 1 and stats["stepped"] == 1
    assert stats["max_command_delta_deg"] == pytest.approx(
        math.degrees(0.01), abs=1e-6)


def test_config_rejects_bad_bounds():
    with pytest.raises(ValueError):
        ServoStreamConfig(tick_s=0.0)
    with pytest.raises(ValueError):
        ServoStreamConfig(max_command_delta_rad=-0.1)
    with pytest.raises(ValueError):
        ServoStreamConfig(max_missed_ticks=0)

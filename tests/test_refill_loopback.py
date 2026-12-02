"""R8d loopback: learning envelope dicts -> system refill state -> ACK dicts.

The learning package is not imported (L3 -> L2 code import is not allowed).
The producer below emits the same dict shape as
``jcheng_learning.refill.RefillEnvelope.to_dict()`` and the bridge returns the
same dict shape as ``RefillDecision.to_dict()``; the learning side's
``reconcile()`` test consumes that shape.
"""

from __future__ import annotations

from jcheng_system_core.refill import (
    ACCEPT,
    MOTION_STOPPING,
    REFILL_ACTIVE,
    REFILL_HORIZON_EXPIRED,
    REFILL_REPLACED,
    REPLACE_FUTURE,
    RefillChunk,
    RefillState,
)

LEARNING_SCHEMA = 'jcheng.learning.refill-envelope.v1'


class LearningProducer:
    """Minimal stand-in for ``jcheng_learning.refill.RefillProducer``."""

    def __init__(self) -> None:
        self.generation = -1
        self.observation_id = ''
        self.stamp_ns = 0

    def envelope(
        self,
        observation_id: str,
        stamp_ns: int,
        *,
        steps: int,
        horizon_ms: int,
        continuous_refill: bool,
    ) -> dict:
        if observation_id != self.observation_id:
            self.generation += 1
            self.observation_id = observation_id
            self.stamp_ns = stamp_ns
        return {
            'schema': LEARNING_SCHEMA,
            'observation_id': observation_id,
            'event_generation': self.generation,
            'observation_stamp_ns': int(stamp_ns),
            'horizon_ms': int(horizon_ms),
            'steps': int(steps),
            'step_interval_ns': 20_000_000,
            'positions': [[0.0] * 6 for _ in range(int(steps))],
            'continuous_refill': bool(continuous_refill),
        }


class SystemBridge:
    """Map the learning dict to ``RefillChunk``/``RefillState``."""

    def __init__(self) -> None:
        self.state = RefillState(max_steps_per_chunk=1000, max_horizon_ms=5000)

    def submit(self, payload: dict, now_s: float, **flags) -> dict:
        chunk = RefillChunk(
            observation_id=payload['observation_id'],
            event_generation=int(payload['event_generation']),
            observation_stamp_s=int(payload['observation_stamp_ns']) / 1e9,
            horizon_ms=int(payload['horizon_ms']),
            steps=int(payload['steps']),
            step_interval_s=int(payload['step_interval_ns']) / 1e9,
            continuous_refill=bool(payload['continuous_refill']),
        )
        return self.state.on_chunk(chunk, now_s, **flags).to_dict()

    def consumed(self, steps: int) -> int:
        return self.state.note_consumed(steps)


def test_learning_to_system_refill_loopback():
    producer = LearningProducer()
    bridge = SystemBridge()

    first = bridge.submit(
        producer.envelope(
            'obs-a', 10_000_000_000, steps=10, horizon_ms=1000,
            continuous_refill=False,
        ),
        now_s=10.1,
    )
    assert first['accepted'] is True
    assert first['action'] == ACCEPT
    assert first['accepted_steps'] == 10

    assert bridge.consumed(4) == 6

    refill = bridge.submit(
        producer.envelope(
            'obs-a', 10_000_000_000, steps=6, horizon_ms=1000,
            continuous_refill=True,
        ),
        now_s=10.1,
    )
    assert refill['accepted'] is True
    assert refill['action'] == REPLACE_FUTURE
    assert refill['reason_code'] == REFILL_REPLACED
    assert refill['accepted_steps'] == 6
    assert refill['replaced_steps'] == 6

    # A new observation may not jump the active chunk without continuous refill.
    blocked = bridge.submit(
        producer.envelope(
            'obs-b', 11_000_000_000, steps=5, horizon_ms=500,
            continuous_refill=False,
        ),
        now_s=11.1,
    )
    assert blocked['accepted'] is False
    assert blocked['reason_code'] == REFILL_ACTIVE

    replaced = bridge.submit(
        producer.envelope(
            'obs-b', 11_000_000_000, steps=5, horizon_ms=500,
            continuous_refill=True,
        ),
        now_s=11.1,
    )
    assert replaced['accepted'] is True
    assert replaced['action'] == REPLACE_FUTURE
    assert replaced['replaced_steps'] == 6
    assert replaced['accepted_steps'] == 5

    expired = bridge.submit(
        producer.envelope(
            'obs-b', 11_000_000_000, steps=5, horizon_ms=500,
            continuous_refill=True,
        ),
        now_s=11.6,
    )
    assert expired['accepted'] is False
    assert expired['reason_code'] == REFILL_HORIZON_EXPIRED

    stopped = bridge.submit(
        producer.envelope(
            'obs-b', 11_000_000_000, steps=5, horizon_ms=500,
            continuous_refill=True,
        ),
        now_s=11.2,
        stopping=True,
    )
    assert stopped['accepted'] is False
    assert stopped['reason_code'] == MOTION_STOPPING

    assert bridge.consumed(5) == 0
    new_chunk = bridge.submit(
        producer.envelope(
            'obs-c', 12_000_000_000, steps=4, horizon_ms=1000,
            continuous_refill=False,
        ),
        now_s=12.1,
    )
    assert new_chunk['accepted'] is True
    assert new_chunk['action'] == ACCEPT
    assert new_chunk['accepted_steps'] == 4

    snapshot = bridge.state.snapshot()
    assert snapshot['last_generation'] == 2
    assert snapshot['observation_id'] == 'obs-c'
    assert snapshot['active'] is True
    assert snapshot['future_steps'] == 4

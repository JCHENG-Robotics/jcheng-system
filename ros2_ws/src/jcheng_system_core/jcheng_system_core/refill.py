"""Refill identity and replace-future state for streaming chunks (R8a).

Pure Python; no ROS, executor or device. The state machine answers:

* which observation a chunk belongs to (``observation_id``);
* whether a newer policy event generation is allowed to replace the future;
* whether an observation is still inside its horizon;
* whether a refill may be applied while a chunk is active.

The module never executes a step and never writes a terminal. It only returns
an accept/replace/reject decision and the accepted-step ACK. The caller remains
the existing lease/arbiter/streaming path.
"""

from __future__ import annotations

import dataclasses
import math

ACCEPT = 'accept'
REPLACE_FUTURE = 'replace_future'
REJECT = 'reject'

OK = 'OK'
REFILL_REPLACED = 'REFILL_REPLACED'
REFILL_GENERATION_STALE = 'REFILL_GENERATION_STALE'
REFILL_OBSERVATION_MISMATCH = 'REFILL_OBSERVATION_MISMATCH'
REFILL_HORIZON_EXPIRED = 'REFILL_HORIZON_EXPIRED'
REFILL_HORIZON_TOO_LONG = 'REFILL_HORIZON_TOO_LONG'
REFILL_ACTIVE = 'REFILL_ACTIVE'
REFILL_TOO_LARGE = 'REFILL_TOO_LARGE'
MOTION_TERMINAL = 'MOTION_TERMINAL'
MOTION_STOPPING = 'MOTION_STOPPING'
INVALID_COMMAND = 'INVALID_COMMAND'


@dataclasses.dataclass(frozen=True)
class RefillChunk:
    """One policy chunk bound to an observation snapshot."""

    observation_id: str
    event_generation: int
    observation_stamp_s: float
    horizon_ms: int
    steps: int
    step_interval_s: float
    continuous_refill: bool = False

    def __post_init__(self) -> None:
        if not str(self.observation_id).strip():
            raise ValueError('observation_id is required')
        if int(self.event_generation) < 0:
            raise ValueError('event_generation must be non-negative')
        if int(self.horizon_ms) <= 0:
            raise ValueError('horizon_ms must be positive')
        if not 1 <= int(self.steps) <= 1000:
            raise ValueError('steps must be 1..1000')
        stamp = float(self.observation_stamp_s)
        interval = float(self.step_interval_s)
        if not math.isfinite(stamp) or stamp < 0:
            raise ValueError('observation_stamp_s must be finite and non-negative')
        if not math.isfinite(interval) or interval <= 0:
            raise ValueError('step_interval_s must be positive')

    def to_dict(self) -> dict:
        return {
            'observation_id': self.observation_id,
            'event_generation': int(self.event_generation),
            'observation_stamp_s': float(self.observation_stamp_s),
            'horizon_ms': int(self.horizon_ms),
            'steps': int(self.steps),
            'step_interval_s': float(self.step_interval_s),
            'continuous_refill': bool(self.continuous_refill),
        }


@dataclasses.dataclass(frozen=True)
class RefillDecision:
    """Accept/replace/reject plus the accepted-step ACK."""

    accepted: bool
    action: str
    reason_code: str
    observation_id: str
    event_generation: int
    accepted_steps: int = 0
    replaced_steps: int = 0

    def to_dict(self) -> dict:
        return {
            'accepted': bool(self.accepted),
            'action': self.action,
            'reason_code': self.reason_code,
            'observation_id': self.observation_id,
            'event_generation': int(self.event_generation),
            'accepted_steps': int(self.accepted_steps),
            'replaced_steps': int(self.replaced_steps),
        }

    @classmethod
    def reject(cls, chunk: RefillChunk, reason: str) -> 'RefillDecision':
        return cls(
            accepted=False,
            action=REJECT,
            reason_code=reason,
            observation_id=chunk.observation_id,
            event_generation=int(chunk.event_generation),
        )


@dataclasses.dataclass
class RefillState:
    """Tracks the active chunk and the last observation generation.

    ``note_consumed`` advances the active cursor; a refill only replaces the
    part that has not been consumed yet. A terminal or stopping session must be
    passed explicitly on each call so the caller cannot forget it.
    """

    max_steps_per_chunk: int = 1000
    max_horizon_ms: int = 5000
    last_generation: int = -1
    observation_id: str = ''
    active_total_steps: int = 0
    active_consumed_steps: int = 0
    active_generation: int = -1

    def __post_init__(self) -> None:
        if int(self.max_steps_per_chunk) < 1:
            raise ValueError('max_steps_per_chunk must be positive')
        if int(self.max_horizon_ms) < 1:
            raise ValueError('max_horizon_ms must be positive')

    @property
    def active(self) -> bool:
        return self.active_total_steps > self.active_consumed_steps

    @property
    def future_steps(self) -> int:
        return max(0, self.active_total_steps - self.active_consumed_steps)

    def on_chunk(
        self,
        chunk: RefillChunk,
        now_s: float,
        *,
        terminal: bool = False,
        stopping: bool = False,
    ) -> RefillDecision:
        """Decide whether a chunk may be accepted or may replace the future."""
        if terminal:
            return RefillDecision.reject(chunk, MOTION_TERMINAL)
        if stopping:
            return RefillDecision.reject(chunk, MOTION_STOPPING)
        now_s = float(now_s)
        if not math.isfinite(now_s):
            return RefillDecision.reject(chunk, INVALID_COMMAND)
        if int(chunk.steps) > int(self.max_steps_per_chunk):
            return RefillDecision.reject(chunk, REFILL_TOO_LARGE)
        if int(chunk.horizon_ms) > int(self.max_horizon_ms):
            return RefillDecision.reject(chunk, REFILL_HORIZON_TOO_LONG)

        deadline = float(chunk.observation_stamp_s) + int(chunk.horizon_ms) / 1000.0
        if now_s > deadline:
            return RefillDecision.reject(chunk, REFILL_HORIZON_EXPIRED)

        generation = int(chunk.event_generation)
        if generation < self.last_generation:
            return RefillDecision.reject(chunk, REFILL_GENERATION_STALE)
        if generation == self.last_generation and self.observation_id:
            if chunk.observation_id != self.observation_id:
                return RefillDecision.reject(chunk, REFILL_OBSERVATION_MISMATCH)
        if generation > self.last_generation and self.observation_id:
            if chunk.observation_id == self.observation_id:
                # A new generation must correspond to a new observation.
                return RefillDecision.reject(chunk, REFILL_OBSERVATION_MISMATCH)

        replace = False
        replaced_steps = 0
        if self.active:
            if not chunk.continuous_refill:
                return RefillDecision.reject(chunk, REFILL_ACTIVE)
            replace = True
            replaced_steps = self.future_steps

        self.last_generation = generation
        self.observation_id = chunk.observation_id
        self.active_total_steps = int(chunk.steps)
        self.active_consumed_steps = 0
        self.active_generation = generation
        return RefillDecision(
            accepted=True,
            action=REPLACE_FUTURE if replace else ACCEPT,
            reason_code=REFILL_REPLACED if replace else OK,
            observation_id=chunk.observation_id,
            event_generation=generation,
            accepted_steps=int(chunk.steps),
            replaced_steps=replaced_steps,
        )

    def note_consumed(self, steps: int = 1) -> int:
        """Advance the active cursor; returns the remaining future steps."""
        steps = int(steps)
        if steps < 0:
            raise ValueError('steps must be non-negative')
        if not self.active:
            return 0
        self.active_consumed_steps = min(
            self.active_total_steps, self.active_consumed_steps + steps
        )
        return self.future_steps

    def snapshot(self) -> dict:
        return {
            'last_generation': int(self.last_generation),
            'observation_id': self.observation_id,
            'active': self.active,
            'active_total_steps': int(self.active_total_steps),
            'active_consumed_steps': int(self.active_consumed_steps),
            'future_steps': int(self.future_steps),
        }

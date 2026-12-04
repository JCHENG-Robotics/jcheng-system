"""Streaming servo loop core (ROS-free, P5 foundation).

Runs the servo control law at a fixed tick rate against a stamped target
stream and a measured-state source, and hands bounded setpoints to a sink.
The gateway keeps admission, safety, the lease and the stop latch; this class
owns only the control timing, the step clamp and the hold policy.

Why it exists: the 2026-12-03 P4 runs showed the HTTP client path is
period-bound (p50 100 ms at 10 Hz) and its p95 tail under a co-located producer
is CPU contention, not transport. A 20 Hz tick (50 ms) does not fit the HTTP
request budget (the gateway caps 20 req/s), so P5 moves the loop behind the
gateway's in-process executor. This module is that loop, testable without ROS;
the executor adapter (``jcheng_vendor.piper_servo_stream``) and the timer live
in the gateway process.

Tick contract:

* one step per ``tick_s``; every setpoint is clamped against the last
  commanded target, so a state lag can never trip the executor's per-tick
  STEP_LIMIT;
* a missing or stale target holds the stream (a hold is *not* a latched stop:
  the caller keeps the session and the lease alive while it waits);
* a control-law rejection, a refused setpoint or an exhausted hold/overrun
  budget is surfaced as ``REJECTED``/``STOPPED`` — the caller must stop the
  session (fail closed).

``StreamTarget.velocity`` carries the target's cell-frame velocity for the
later velocity feed-forward; the control law ignores it in this version.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Callable, Protocol

import numpy as np

from .servo import ServoRejected, ServoStep


class StreamOutcome(str, Enum):
    """One tick's outcome."""

    STEPPED = "STEPPED"
    HELD_STALE = "HELD_STALE"
    HELD_OVERRUN = "HELD_OVERRUN"
    REJECTED = "REJECTED"
    STOPPED = "STOPPED"


@dataclass(frozen=True)
class StreamTarget:
    """One stamped TCP target (4x4, base frame) from the perception producer."""

    tcp: np.ndarray
    stamp_s: float
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def age_s(self, now: float) -> float:
        return float(now) - float(self.stamp_s)


@dataclass(frozen=True)
class ServoStreamConfig:
    """Loop bounds. The 0.025 rad clamp is the executor's step at 0.05 s and
    0.5 rad/s, so the gateway STEP_LIMIT can never be hit."""

    tick_s: float = 0.05
    target_max_age_s: float = 0.25
    max_command_delta_rad: float = 0.025
    max_missed_ticks: int = 3
    hold_ticks_before_stop: int = 5

    def __post_init__(self) -> None:
        if self.tick_s <= 0.0:
            raise ValueError("tick_s must be positive")
        if self.target_max_age_s <= 0.0:
            raise ValueError("target_max_age_s must be positive")
        if self.max_command_delta_rad < 0.0:
            raise ValueError("max_command_delta_rad must be non-negative")
        if self.max_missed_ticks < 1 or self.hold_ticks_before_stop < 1:
            raise ValueError("missed/hold budgets must be positive")


class StepFunction(Protocol):
    """``servo.compute_step`` with the robot model already bound."""

    def __call__(self, current: np.ndarray, target_tcp: np.ndarray) -> ServoStep: ...


class SetpointSink(Protocol):
    """In-process executor surface; ``send`` returns False when refused."""

    def send(self, target_positions: tuple[float, ...], duration_s: float) -> bool: ...

    def hold(self, reason: str) -> None: ...


@dataclass
class StreamStats:
    ticks: int = 0
    stepped: int = 0
    held_stale: int = 0
    held_overrun: int = 0
    rejected: int = 0
    max_command_delta_rad: float = 0.0

    def to_dict(self) -> dict:
        return {
            "ticks": self.ticks,
            "stepped": self.stepped,
            "held_stale": self.held_stale,
            "held_overrun": self.held_overrun,
            "rejected": self.rejected,
            "max_command_delta_deg": math.degrees(self.max_command_delta_rad),
        }


class ServoStream:
    """One streaming servo session, driven by an external timer.

    The caller owns the timer and the admission decision; ``tick`` takes the
    wall time so it is fully testable without a clock.
    """

    def __init__(
        self,
        config: ServoStreamConfig,
        compute: StepFunction,
        target_source: Callable[[], StreamTarget | None],
        state_source: Callable[[], np.ndarray],
        sink: SetpointSink,
        last_target: np.ndarray | None = None,
    ) -> None:
        self.config = config
        self._compute = compute
        self._target_source = target_source
        self._state_source = state_source
        self._sink = sink
        self._last_target = (
            None if last_target is None else np.asarray(last_target, dtype=np.float64)
        )
        self._last_tick_at: float | None = None
        self._misses = 0
        self._hold_ticks = 0
        self._hold_reported = False
        self.stats = StreamStats()

    # -- state ---------------------------------------------------------

    @property
    def last_target(self) -> np.ndarray | None:
        return None if self._last_target is None else self._last_target.copy()

    @property
    def holding(self) -> bool:
        return self._hold_ticks > 0

    def reset_holds(self) -> None:
        """Clear the hold budget after a fresh, on-time target arrives."""

        self._hold_ticks = 0
        self._hold_reported = False

    # -- one tick ------------------------------------------------------

    def tick(self, now: float) -> tuple[StreamOutcome, dict]:
        """Run one control tick; returns ``(outcome, detail)``.

        ``detail`` carries ``target_age_s`` and ``command_delta_deg`` for
        evidence, plus ``hold_reason``/``stop_reason`` on a hold.
        """

        self.stats.ticks += 1
        detail: dict = {"target_age_s": None, "command_delta_deg": None}

        if self._last_tick_at is not None:
            overrun = (now - self._last_tick_at) > 1.5 * self.config.tick_s
            self._misses = self._misses + 1 if overrun else 0
            if self._misses > self.config.max_missed_ticks:
                return self._hold("deadline", StreamOutcome.HELD_OVERRUN, detail)
        self._last_tick_at = now

        target = self._target_source()
        if target is None:
            return self._hold("no target", StreamOutcome.HELD_STALE, detail)
        age = target.age_s(now)
        detail["target_age_s"] = age
        if age > self.config.target_max_age_s:
            return self._hold("stale target", StreamOutcome.HELD_STALE, detail)

        try:
            current = np.asarray(self._state_source(), dtype=np.float64)
        except Exception as error:  # noqa: BLE001 - the source may fail closed
            return self._hold(f"no measured state: {error}"[:120],
                              StreamOutcome.HELD_STALE, detail)
        try:
            step = self._compute(current, target.tcp)
        except ServoRejected as error:
            self.stats.rejected += 1
            return self._rejected(f"control-law rejection: {error}", detail)

        positions = self._clamp(
            np.asarray(step.target_positions, dtype=np.float64))
        delta = (
            float(np.max(np.abs(positions - self._last_target)))
            if self._last_target is not None
            else float(step.joint_step_rad)
        )
        self.stats.max_command_delta_rad = max(
            self.stats.max_command_delta_rad, delta)
        detail["command_delta_deg"] = math.degrees(delta)
        duration = self.config.tick_s
        if not self._sink.send(tuple(float(v) for v in positions), duration):
            return self._rejected("setpoint refused", detail)
        self._last_target = positions
        self._hold_ticks = 0
        self._hold_reported = False
        self.stats.stepped += 1
        return StreamOutcome.STEPPED, detail

    # -- internals -----------------------------------------------------

    def _clamp(self, positions: np.ndarray) -> np.ndarray:
        if self._last_target is None or self.config.max_command_delta_rad <= 0.0:
            return positions
        limit = self.config.max_command_delta_rad
        return np.clip(positions, self._last_target - limit,
                       self._last_target + limit)

    def _hold(
        self, reason: str, outcome: StreamOutcome, detail: dict
    ) -> tuple[StreamOutcome, dict]:
        self._hold_ticks += 1
        if outcome is StreamOutcome.HELD_STALE:
            self.stats.held_stale += 1
        else:
            self.stats.held_overrun += 1
        if not self._hold_reported:
            # One hold command per episode, not one per 50 ms tick.
            self._sink.hold(reason)
            self._hold_reported = True
        detail["hold_reason"] = reason
        detail["hold_ticks"] = self._hold_ticks
        if self._hold_ticks >= self.config.hold_ticks_before_stop:
            detail["stop_reason"] = reason
            return StreamOutcome.STOPPED, detail
        return outcome, detail

    def _rejected(self, reason: str, detail: dict) -> tuple[StreamOutcome, dict]:
        self._sink.hold(reason)
        detail["stop_reason"] = reason
        return StreamOutcome.REJECTED, detail

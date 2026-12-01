"""ROS-free streaming session for the C++ executor boundary (R3e).

The session owns the logical side of a streaming execution: plan identity,
epoch, hold request/ack, and the single terminal decision. It does not own the
physical cursor (the C++ node does), a lease or a safety latch (the system
core does), and it never publishes a public result by itself.

The port is intentionally small so the ROS adapter and the tests can provide
different implementations:

    send_plan(plan) -> bool
    send_hold(epoch, reason) -> bool

The terminal rule mirrors the ecosystem's `_complete_once`: the first terminal
outcome wins and later reports cannot overwrite it.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Callable, Protocol, Sequence


class StreamingOutcome(str, Enum):
    COMPLETED = "COMPLETED"
    ABORTED = "ABORTED"
    FAULT = "FAULT"
    UNKNOWN = "MOTION_OUTCOME_UNKNOWN"


@dataclass(frozen=True)
class PlanSegment:
    """One timed segment, relative to ExecutionPlan.start_time_ns."""

    t0_ns: int
    t1_ns: int
    q0: tuple[float, ...]
    q1: tuple[float, ...]
    v0: tuple[float, ...] = ()
    v1: tuple[float, ...] = ()
    a0: tuple[float, ...] = ()
    a1: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        if self.t1_ns <= self.t0_ns:
            raise ValueError("segment t1_ns must be greater than t0_ns")
        if len(self.q0) != len(self.q1):
            raise ValueError("segment q0/q1 must have the same length")
        for name in ("v0", "v1", "a0", "a1"):
            value = getattr(self, name)
            if value and len(value) != len(self.q0):
                raise ValueError(f"segment {name} must match q0 length")


@dataclass(frozen=True)
class ExecutionPlan:
    plan_id: str
    epoch: int
    start_time_ns: int
    chain_id: str
    segments: tuple[PlanSegment, ...]
    commit_horizon_ns: int = 0


@dataclass(frozen=True)
class ExecutionReport:
    """The subset of the C++ report the session needs to decide a terminal."""

    plan_id: str
    epoch: int
    state: str
    applied_segment: int
    underrun: bool = False
    completed: bool = False
    hold_applied_epoch: int = 0
    fault_code: int = 0
    measured_q: tuple[float, ...] = ()
    measured_quality: int = 0


class ExecutorPort(Protocol):
    def send_plan(self, plan: ExecutionPlan) -> bool: ...

    def send_hold(self, epoch: int, reason: str) -> bool: ...


def rest_to_rest_segments(
    knots: Sequence[tuple[int, Sequence[float]]],
) -> tuple[PlanSegment, ...]:
    """Build zero-velocity, zero-acceleration segments between sparse knots.

    This is deliberately conservative: it does not invent velocities or
    accelerations from finite differences. A producer that already has a
    canonical q/v/a stream should construct `PlanSegment`s directly.
    """
    if len(knots) < 2:
        raise ValueError("at least two knots are required")
    segments: list[PlanSegment] = []
    for (t0, q0), (t1, q1) in zip(knots, knots[1:]):
        segments.append(
            PlanSegment(
                t0_ns=int(t0),
                t1_ns=int(t1),
                q0=tuple(float(x) for x in q0),
                q1=tuple(float(x) for x in q1),
            )
        )
    return tuple(segments)


class StreamingSession:
    """Logical streaming session; physical execution lives in the C++ node."""

    def __init__(
        self,
        port: ExecutorPort,
        clock: Callable[[], float],
        *,
        chain_id: str = "",
        hold_timeout_s: float = 0.05,
        plan_prefix: str = "plan",
        initial_epoch: int = 0,
    ) -> None:
        if hold_timeout_s <= 0:
            raise ValueError("hold_timeout_s must be positive")
        if initial_epoch < 0:
            raise ValueError("initial_epoch must be non-negative")
        self._port = port
        self._clock = clock
        self._chain_id = chain_id
        self._hold_timeout_s = float(hold_timeout_s)
        self._plan_prefix = plan_prefix

        self._epoch = int(initial_epoch)
        self._plan_seq = 0
        self._active_plan: ExecutionPlan | None = None
        self._stopping = False
        self._hold_epoch = 0
        self._hold_reason = ""
        self._hold_sent_at: float | None = None
        self._terminal: StreamingOutcome | None = None
        self._terminal_plan_id = ""
        self._last_report: ExecutionReport | None = None

    # -- producer side ---------------------------------------------------

    def plan(self, segments: Sequence[PlanSegment], start_time_ns: int,
             *, commit_horizon_ns: int = 0) -> ExecutionPlan:
        if self._terminal is not None:
            raise RuntimeError("streaming session is terminal")
        if self._stopping:
            raise RuntimeError("streaming session is stopping")
        if not segments:
            raise ValueError("a plan needs at least one segment")

        self._epoch += 1
        self._plan_seq += 1
        plan = ExecutionPlan(
            plan_id=f"{self._plan_prefix}-{self._plan_seq}",
            epoch=self._epoch,
            start_time_ns=int(start_time_ns),
            chain_id=self._chain_id,
            segments=tuple(segments),
            commit_horizon_ns=int(commit_horizon_ns),
        )
        if not self._port.send_plan(plan):
            raise RuntimeError("executor rejected the plan")
        self._active_plan = plan
        return plan

    def hold(self, reason: str = "OPERATOR") -> int:
        """Request a HOLD with a newer epoch; the ack is the physical evidence."""
        if self._terminal is not None:
            return self._epoch
        self._epoch += 1
        self._hold_epoch = self._epoch
        self._hold_reason = reason
        self._stopping = True
        self._hold_sent_at = self._clock()
        self._port.send_hold(self._hold_epoch, reason)
        return self._hold_epoch

    # -- executor side ---------------------------------------------------

    def on_report(self, report: ExecutionReport) -> None:
        self._last_report = report
        if self._terminal is not None:
            return

        # Fault is the most severe outcome; it must not be masked by a hold ack.
        if report.fault_code or report.state == "FAULT":
            self._finish(StreamingOutcome.FAULT, report)
            return

        if (
            self._stopping
            and report.hold_applied_epoch
            and report.hold_applied_epoch >= self._hold_epoch
        ):
            self._finish(StreamingOutcome.ABORTED, report)
            return

        if report.underrun:
            self._finish(StreamingOutcome.UNKNOWN, report)
            return

        if (
            report.completed
            and self._active_plan is not None
            and report.plan_id == self._active_plan.plan_id
        ):
            self._finish(StreamingOutcome.COMPLETED, report)

    def poll(self) -> StreamingOutcome | None:
        """Return the terminal, completing a hold as UNKNOWN if no ack arrived."""
        if self._terminal is None and self._stopping and self._hold_sent_at is not None:
            if self._clock() - self._hold_sent_at > self._hold_timeout_s:
                self._finish(StreamingOutcome.UNKNOWN, None)
        return self._terminal

    # -- accessors -------------------------------------------------------

    @property
    def terminal(self) -> StreamingOutcome | None:
        return self._terminal

    @property
    def terminal_plan_id(self) -> str:
        return self._terminal_plan_id

    @property
    def active_plan(self) -> ExecutionPlan | None:
        return self._active_plan

    @property
    def epoch(self) -> int:
        return self._epoch

    @property
    def hold_epoch(self) -> int:
        return self._hold_epoch

    @property
    def hold_reason(self) -> str:
        return self._hold_reason

    @property
    def stopping(self) -> bool:
        return self._stopping

    @property
    def last_report(self) -> ExecutionReport | None:
        return self._last_report

    def _finish(self, outcome: StreamingOutcome, report: ExecutionReport | None) -> None:
        if self._terminal is not None:
            return
        self._terminal = outcome
        self._stopping = False
        self._terminal_plan_id = (
            report.plan_id if report is not None else (self._active_plan.plan_id if self._active_plan else "")
        )

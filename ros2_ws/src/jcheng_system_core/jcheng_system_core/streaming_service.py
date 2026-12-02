"""R3e3c: admission and session lifecycle for a submitted streaming plan.

The service is ROS-free. The ROS node converts the internal
``SubmitStreamingPlan`` request into :class:`StreamingSubmission` and delegates
here. The arbiter remains the only admission and terminal writer; the session
owns plan epochs, hold requests and the single logical terminal.

One submission targets one 7-joint chain. This matters for the dual-AR5
profile: the profile has 14 joints in two chains, while the C++ executor is
fixed at 7. A service must select a chain, not count all profile joints.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import threading
import uuid
from typing import Callable, Protocol, Sequence

from .measured_completion import MeasuredCompletionConfig
from .models import MotionCommand
from .streaming_session import (
    ExecutionReport,
    PlanSegment,
    StreamingSession,
)


class StreamingPort(Protocol):
    def send_plan(self, plan) -> bool: ...

    def send_hold(self, epoch: int, reason: str) -> bool: ...


@dataclass(frozen=True)
class StreamingSubmission:
    lease_id: str
    holder: str
    intent_id: str
    source: str
    chain_id: str
    start_time_ns: int
    segments: tuple[PlanSegment, ...]


class StreamingPlanService:
    """Validate one streaming submission, then hand it to the arbiter.

    ``bind_session`` is called before the plan is published so executor reports
    that arrive immediately cannot be lost. The caller is expected to serialize
    submissions; the arbiter still rejects a concurrent motion as busy.
    """

    def __init__(
        self,
        stack,
        port: StreamingPort,
        *,
        bind_session: Callable[[StreamingSession], None] | None = None,
        plan_prefix: str = "stream",
        hold_timeout_s: float = 0.05,
        clock: Callable[[], float] | None = None,
        require_measured_completion: bool = False,
        completion_config: MeasuredCompletionConfig | None = None,
        completion_timeout_s: float = 1.0,
    ) -> None:
        self._stack = stack
        self._port = port
        self._bind_session = bind_session
        self._plan_prefix = plan_prefix
        self._hold_timeout_s = float(hold_timeout_s)
        self._clock = clock or stack.clock.now
        self._require_measured_completion = bool(require_measured_completion)
        if self._require_measured_completion:
            self._completion_config = (
                completion_config or MeasuredCompletionConfig()
            )
            if completion_timeout_s <= 0:
                raise ValueError("completion_timeout_s must be positive")
        else:
            self._completion_config = None
        self._completion_timeout_s = float(completion_timeout_s)
        self._lock = threading.RLock()
        self._last_epoch = 0
        self._active_session: StreamingSession | None = None
        self._seen_intents: set[str] = set()

    # -- accessors -------------------------------------------------------

    @property
    def active_session(self) -> StreamingSession | None:
        return self._active_session

    @property
    def last_epoch(self) -> int:
        return self._last_epoch

    # -- submission ------------------------------------------------------

    def submit(self, submission: StreamingSubmission) -> tuple[bool, str]:
        with self._lock:
            problem = self._validate_submission(submission)
            if problem is not None:
                return False, problem

            intent_key = f"{submission.source}:{submission.intent_id}"
            if intent_key in self._seen_intents:
                return False, f"intent {submission.intent_id!r} was already submitted"

            active = self._active_session
            if active is not None and active.terminal is None:
                return False, "another streaming session is active"

            state = self._stack.hardware.state()
            try:
                chain_id, joint_names = self._resolve_chain(submission.chain_id)
                segments = self._clamp_segments(submission.segments, joint_names)
                self._check_segments(segments, joint_names, state)
            except ValueError as exc:
                return False, str(exc)

            completion_start = (
                self._measured_start(state, joint_names)
                if self._require_measured_completion
                else None
            )

            targets = list(segments[-1].q1)
            duration_s = (
                segments[-1].t1_ns - segments[0].t0_ns
            ) / 1_000_000_000.0
            pose_profile = self._stack.profile.profile("pose")
            holder = submission.holder or self._stack.authority.holder_for(
                submission.lease_id
            ) or ""
            command = MotionCommand(
                intent_id=submission.intent_id,
                idempotency_key=f"stream-{uuid.uuid4().hex}",
                lease_id=submission.lease_id,
                holder=holder,
                source=submission.source,
                kind="JOINT_STEP",
                profile="pose",
                contract=self._stack.version,
                joint_names=list(joint_names),
                target_positions=targets,
                max_velocity_rad_s=float(
                    pose_profile.get("max_velocity_rad_s", 0.0)
                ),
                duration_s=duration_s,
                verify_bus=True,
                require_measured_state=True,
                expected_profile_hash=self._stack.profile.profile_hash,
            )

            session = StreamingSession(
                self._port,
                self._clock,
                chain_id=chain_id,
                hold_timeout_s=self._hold_timeout_s,
                plan_prefix=self._plan_prefix,
                initial_epoch=max(self._last_epoch, active.epoch if active else 0),
                completion_config=self._completion_config,
                completion_start=completion_start,
                completion_timeout_s=self._completion_timeout_s,
            )
            if self._bind_session is not None:
                self._bind_session(session)

            result = self._stack.arbiter.start_streaming(
                command,
                session,
                segments,
                submission.start_time_ns,
            )
            self._last_epoch = max(self._last_epoch, session.epoch)
            if result is None:
                self._active_session = session
                self._seen_intents.add(intent_key)
                return True, "streaming plan accepted"

            # A rejected admission did not consume the intent. A plan that was
            # sent and immediately terminated did consume it and must not be
            # replayed.
            if result.outcome != "REJECTED":
                self._active_session = session
                self._seen_intents.add(intent_key)
            return False, f"{result.outcome}: {result.reason_code} {result.message}"

    # -- validation ------------------------------------------------------

    def _validate_submission(self, submission: StreamingSubmission) -> str | None:
        if not submission.lease_id.strip():
            return "lease_id is required"
        if not submission.intent_id.strip():
            return "intent_id is required"
        if not submission.source.strip():
            return "source is required"
        if not submission.segments:
            return "at least one segment is required"
        if submission.start_time_ns <= 0:
            return "start_time_ns must be a positive monotonic timestamp"
        return None

    def _resolve_chain(self, requested: str) -> tuple[str, tuple[str, ...]]:
        profile = self._stack.profile
        chains = profile.chains or {}
        if not chains:
            raise ValueError("profile has no chains; a 7-joint chain is required")
        if requested:
            chain_id = requested
        elif len(chains) == 1:
            chain_id = next(iter(chains))
        else:
            raise ValueError("chain_id is required for a multi-chain profile")
        if chain_id not in chains:
            raise ValueError(f"unknown chain {chain_id!r}")

        joints = sorted(
            (joint for joint in profile.joints.values() if joint.chain == chain_id),
            key=lambda joint: joint.index if joint.index is not None else 0,
        )
        indexes = [joint.index for joint in joints]
        if len(joints) != 7 or indexes != list(range(1, 8)):
            raise ValueError(
                f"chain {chain_id!r} must expose exactly 7 joints indexed 1..7"
            )
        return chain_id, tuple(joint.name for joint in joints)

    def _check_segments(
        self,
        segments: Sequence[PlanSegment],
        joint_names: Sequence[str],
        state,
    ) -> None:
        width = len(joint_names)
        previous: PlanSegment | None = None
        for index, segment in enumerate(segments):
            if len(segment.q0) != width or len(segment.q1) != width:
                raise ValueError(f"segment {index}: q arrays must have length {width}")
            for name in ("v0", "v1", "a0", "a1"):
                values = getattr(segment, name)
                if values and len(values) != width:
                    raise ValueError(
                        f"segment {index}: {name} must have length {width}"
                    )
            values = (
                tuple(segment.q0)
                + tuple(segment.q1)
                + tuple(segment.v0)
                + tuple(segment.v1)
                + tuple(segment.a0)
                + tuple(segment.a1)
            )
            if any(not math.isfinite(value) for value in values):
                raise ValueError(f"segment {index}: non-finite value")
            if previous is not None:
                if previous.t1_ns != segment.t0_ns:
                    raise ValueError("plan is not time-contiguous")
                if previous.q1 != segment.q0:
                    raise ValueError("plan position discontinuity")
            self._check_joint_rates(index, segment, joint_names)
            previous = segment

        current = dict(zip(state.joint_names, state.positions))
        first = segments[0]
        distance = max(
            (
                abs(value - current[name])
                for name, value in zip(joint_names, first.q0)
                if name in current
            ),
            default=math.inf,
        )
        limit = float(self._stack.safety.limits.start_state_max_distance_rad)
        if distance > limit:
            raise ValueError(
                f"plan start is {distance:.3f} rad from measured state"
            )

    def _measured_start(
        self, state, joint_names: Sequence[str]
    ) -> tuple[float, ...] | None:
        """Return the pre-dispatch measured pose in chain order, or None.

        A missing/stale/unmeasured start is not replaced by a command value:
        the completion tracker treats it as "evidence unavailable" and keeps
        completion blocked (the field fail-closed rule).
        """
        if not state.fresh or state.truth not in ("measured", "simulated"):
            return None
        current = dict(zip(state.joint_names, state.positions))
        values: list[float] = []
        for name in joint_names:
            if name not in current:
                return None
            value = float(current[name])
            if not math.isfinite(value):
                return None
            values.append(value)
        return tuple(values)

    def _clamp_segments(
        self,
        segments: Sequence[PlanSegment],
        joint_names: Sequence[str],
    ) -> tuple[PlanSegment, ...]:
        """Clamp segment endpoints into the chain joint limits.

        A plan can start from a measured pose that sits just outside the
        profile envelope (post-stop/sag). Clamping every q0/q1 with the same
        per-joint function keeps the time-contiguity and position-continuity
        checks intact and gives the C++ executor a plan it will accept. The
        declared v/a values are left unchanged; the rate checks still bound
        them.
        """
        width = len(joint_names)
        profile = self._stack.profile
        limits = {
            name: (profile.joint(name).lower_rad, profile.joint(name).upper_rad)
            for name in joint_names
        }
        clamped: list[PlanSegment] = []
        for index, segment in enumerate(segments):
            if len(segment.q0) != width or len(segment.q1) != width:
                raise ValueError(
                    f"segment {index}: q arrays must have length {width}"
                )
            if any(
                not math.isfinite(float(value))
                for value in tuple(segment.q0) + tuple(segment.q1)
            ):
                raise ValueError(f"segment {index}: non-finite value")
            q0 = tuple(
                min(max(float(value), limits[name][0]), limits[name][1])
                for name, value in zip(joint_names, segment.q0)
            )
            q1 = tuple(
                min(max(float(value), limits[name][0]), limits[name][1])
                for name, value in zip(joint_names, segment.q1)
            )
            if q0 == segment.q0 and q1 == segment.q1:
                clamped.append(segment)
            else:
                clamped.append(replace(segment, q0=q0, q1=q1))
        return tuple(clamped)

    def _check_joint_rates(
        self,
        index: int,
        segment: PlanSegment,
        joint_names: Sequence[str],
    ) -> None:
        """Check endpoint rate/acceleration caps; endpoints are clamped, not vetoed."""
        profile = self._stack.profile
        for position, name in enumerate(joint_names):
            joint = profile.joint(name)
            for label, values, limit in (
                ("v0", segment.v0, joint.max_velocity_rad_s),
                ("v1", segment.v1, joint.max_velocity_rad_s),
                ("a0", segment.a0, joint.max_acceleration_rad_s2),
                ("a1", segment.a1, joint.max_acceleration_rad_s2),
            ):
                if values and abs(float(values[position])) > limit + 1e-9:
                    raise ValueError(
                        f"segment {index}: {label} {name} exceeds the joint limit"
                    )

    # -- executor side ---------------------------------------------------

    def on_report(self, report: ExecutionReport) -> None:
        session = self._active_session
        if session is not None:
            session.on_report(report)

    def poll(self):
        session = self._active_session
        return session.poll() if session is not None else None

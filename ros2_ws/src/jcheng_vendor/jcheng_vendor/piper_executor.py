"""Offline PiPER joint-trajectory executor core (P3 3c).

This is the system-layer counterpart of the operator-side adapter's
``trajectory`` command. It is ROS-free and not wired into the runtime yet: the
first increment keeps the frame protocol, the per-point CAN confirmation and
the outcome semantics testable with a mock bridge.

Authority model:

* one full ``HardwareAuthority.validate_arm`` before any frame;
* enable/mode writes go through ``HardwareAuthority``;
* every joint frame goes through ``HardwareAuthority.piper_send_joint_targets``,
  which re-checks contract, safety state/latch and the lease (but not the
  trajectory geometry, whose start-distance check would fail once the arm has
  moved);
* the stop path calls ``piper_quick_stop``/``piper_hold`` without a lease, so a
  stop never becomes unreachable.

Outcome semantics mirror the M5.2 executor: a confirmed final pose is
``COMPLETED``; a stop is ``ABORTED``; a missing bus read, a joint deviation or
a settle miss after enable latches ``MOTION_OUTCOME_UNKNOWN``.
"""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass, replace
import math
import os
import threading
import time
from typing import Callable

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.evidence import EvidenceStore
from jcheng_system_core.hardware_authority import HardwareAuthority
from jcheng_system_core.idempotency import IdempotencyCache
from jcheng_system_core.models import (
    ContractVersion,
    MotionCommand,
    MotionResult,
    RobotState,
    StopResult,
    ValidationReport,
)
from jcheng_system_core.safety import SafetySupervisor
from jcheng_system_core.timebase import Clock

from .piper_readonly import (
    CTRL_MODE_CAN,
    CTRL_MODE_STANDBY,
    PiperChannelState,
)
from .piper_supplementary_stop import (
    is_active as supplementary_stop_active,
    message as supplementary_stop_message,
)

TRAJECTORY_KIND = "JOINT_TRAJECTORY"
TRAJECTORY_PROFILES = {"moveit", "fast"}
STEP_KIND = "JOINT_STEP"
STEP_PROFILES = {"step", "pose"}
SERVO_KIND = "SERVO"
SERVO_PROFILES = {"pose"}
GRIPPER_KIND = "GRIPPER"
GRIPPER_PROFILES = {"gripper"}


@dataclass(frozen=True)
class _StepFeedback:
    """Compare a single-axis step to its measured start, in bus units.

    The normal settle window can exceed the entire requested displacement.
    For steps up to half a degree also require the other axes and the measured
    gripper position to stay put. These checks can only veto completion.
    """

    start: tuple[int, ...]
    axis: int
    delta: int
    gripper: float | None
    max_age_s: float

    @staticmethod
    def grip(state: PiperChannelState, max_age_s: float) -> float | None:
        stamp, grip = state.gripper_at, state.gripper
        if (stamp is None or grip is None or not 0 <= time.monotonic() - stamp <= max_age_s
                or not math.isfinite(grip.angle_deg) or grip.status_code & 0x3F):
            return None
        # Compare the same raw feedback field. Do not infer a physical stroke.
        return grip.angle_deg

    def violation(
        self, state: PiperChannelState, measured: tuple[int, ...],
        *, final_write: float | None = None,
    ) -> str | None:
        if state.status is None or state.status.ctrl_mode not in (
            CTRL_MODE_STANDBY, CTRL_MODE_CAN
        ):
            return "step feedback lost standby/CAN mode"
        moved = measured[self.axis] - self.start[self.axis]
        if self.gripper is not None:
            if self.grip(state, self.max_age_s) != self.gripper:
                return "gripper changed or feedback unavailable during joint step"
            if any(abs(value - self.start[i]) > 100
                   for i, value in enumerate(measured) if i != self.axis):
                return "unrequested joint drift during joint step"
            if moved * self.delta < 0 or abs(moved) > abs(self.delta) + abs(self.delta) // 5:
                return "joint step displacement reversed or overshot"
        if final_write is not None:
            oldest = state.oldest_required_at()
            if oldest is None or oldest <= final_write:
                return "joint or status feedback predates the last step write"
            if self.gripper is not None and (
                state.gripper_at is None or state.gripper_at <= final_write
            ):
                return "gripper feedback predates the last step write"
            # Integer comparison keeps the 20% boundary exact at CAN resolution.
            if 5 * abs(moved - self.delta) > abs(self.delta):
                return (f"joint step displacement {moved} mdeg does not verify "
                        f"the requested {self.delta} mdeg")
        return None


class _StopAbort(Exception):
    """Deferred terminal result raised by a stop-checked write helper.

    The action is executed only after the stop gate has been released, so
    _aborted/_unknown reads, holds, evidence writes and waits stay outside the
    critical section.
    """

    def __init__(self, action: Callable[[], MotionResult]) -> None:
        super().__init__("deferred motion result")
        self.action = action


@dataclass(frozen=True)
class _HoldOutcome:
    """What the stop path actually attempted, without claiming a physical stop.

    ``hold_successes`` counts accepted bridge writes, not confirmed motion.
    ``blocked_reason`` is ``"invalid"`` when a required value is missing or
    non-finite; a blocked hold sends no JointCtrl target. ``window_complete``
    is true only when the requested hold duration was reached; a feedback
    read failure mid-window sets ``feedback_lost`` and leaves it false, so a
    successful-write count cannot by itself claim a complete window.

    Time fields are deliberately separate: ``request_elapsed_s`` starts before
    the first feedback read, ``read_elapsed_s`` is that read's cost,
    ``elapsed_s`` is the hold window itself (starting after the read), and
    ``first_write_delay_s`` is the first accepted write measured from the
    request start.
    """

    feedback_available: bool
    hold_attempts: int = 0
    hold_successes: int = 0
    quick_stop_attempted: bool = False
    quick_stop_succeeded: bool = False
    blocked_reason: str = ""
    detail: str = ""
    expected_window_s: float = 0.0
    elapsed_s: float = 0.0
    request_elapsed_s: float = 0.0
    read_elapsed_s: float = 0.0
    first_write_delay_s: float = 0.0
    window_complete: bool = False
    feedback_lost: bool = False

    @property
    def held(self) -> bool:
        return self.hold_successes > 0

    @property
    def partial(self) -> bool:
        return 0 < self.hold_successes < self.hold_attempts

    @property
    def failed(self) -> bool:
        return (
            self.feedback_available
            and self.hold_attempts > 0
            and self.hold_successes == 0
            and not self.blocked_reason
        )


def _settle_tolerance(default: float) -> float:
    """Settle tolerance in degrees; env override, default left unchanged (0.5).

    ``JCHENG_PIPER_SETTLE_TOLERANCE_DEG`` lets a supervised session run with a
    looser settle gate without changing the code default. It is an operator
    override, not a new default; the gateway keeps calling with 0.5.
    """
    raw = os.environ.get("JCHENG_PIPER_SETTLE_TOLERANCE_DEG")
    if not raw:
        return float(default)
    return float(raw)


class PiperBridge:
    """Bridge interface used by the executor; a fake implements the same API."""

    publishers: set[str] = {"jcheng_hardware"}

    def enable_joints(self) -> int:
        raise NotImplementedError

    def enter_can_mode(self, speed_pct: int) -> int:
        raise NotImplementedError

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        raise NotImplementedError

    def send_gripper(
        self,
        angle_001mm: int,
        effort_001nm: int,
        status_code: int = 0x01,
        set_zero: int = 0x00,
    ) -> int:
        """Send the 0x159 gripper target; status 0x01 enables the gripper."""
        raise NotImplementedError

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        raise NotImplementedError

    def hold(self) -> int:
        raise NotImplementedError

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        """Hold at an explicit measured pose (stop path; no lease)."""
        raise NotImplementedError

    def quick_stop(self) -> int:
        raise NotImplementedError


class PiperTrajectoryExecutor:
    def __init__(
        self,
        profile: RobotProfile,
        contract: ContractVersion,
        clock: Clock,
        safety: SafetySupervisor,
        authority: HardwareAuthority,
        bridge: PiperBridge | None = None,
        evidence: EvidenceStore | None = None,
        rate_hz: int = 20,
        speed_pct: int = 10,
        # 2026-12-04: 0.5 deg flagged a completed joint move (deviation
        # exactly 0.50) as MOTION_OUTCOME_UNKNOWN, aborting every grasp
        # pre-position. The six-joint servo runs verify < 0.0005 rad
        # (0.03 deg), so 0.5 deg was not protecting anything the 3 cm
        # grasp tolerance needs. Small steps need an independent progress check.
        tolerance_deg: float = 0.8,
        settle_s: float = 0.5,
        max_commands_per_second: int = 5,
        contact_max_deg: float = 0.0,
    ) -> None:
        self.profile = profile
        self.contract = contract
        self.clock = clock
        self.safety = safety
        self.authority = authority
        self.bridge = bridge or authority.bridge
        self.evidence = evidence
        self._evidence_lock = threading.Lock()
        self.rate_hz = max(5, int(rate_hz))
        self.speed_pct = max(1, min(20, int(speed_pct)))
        self.tolerance_deg = _settle_tolerance(tolerance_deg)
        self.settle_s = float(settle_s)
        # Contact window for contact-tolerant probe moves (0 disables it).
        # A blocked descent inside this window is reported as BLOCKED with the
        # measured pose; it is contact, not an unknown outcome, so no latch.
        self.contact_max_deg = max(0.0, float(contact_max_deg))
        self.max_commands_per_second = max(1, int(max_commands_per_second))
        self._active_lock = threading.Lock()
        self._stop_gate_lock = threading.Lock()
        self._stop_count_lock = threading.Lock()
        self._active: MotionCommand | None = None
        self._stop_event = threading.Event()
        self._stop_holds_active = 0
        self._idempotency = IdempotencyCache()
        self._active_payload_hash: str | None = None
        self._active_idempotency_key: str | None = None
        self.evidence_failures: list[dict[str, str]] = []
        self._rates: dict[str, deque[float]] = defaultdict(deque)
        self.last_stop_latency_ms: float | None = None

    # ---- helpers ---------------------------------------------------------

    def _now(self, now: float | None = None) -> float:
        return self.clock.now() if now is None else float(now)

    def _stop_pending(self) -> bool:
        return (
            self._stop_event.is_set()
            or self.safety.current_state().stop_latched
            or self._stop_hold_count() > 0
        )

    def _enter_stop_hold(self) -> None:
        # The hold count is the linearization point: it is incremented before
        # the advisory event, under the same short lock. Admission checks the
        # count and clears the event under that lock, so an established
        # request cannot be erased and never has a count=0/event-set window.
        with self._stop_count_lock:
            self._stop_holds_active += 1
            self._stop_event.set()

    def _exit_stop_hold(self) -> None:
        # Do not take _stop_gate_lock here: a hold may still own the
        # authority lock while a normal write owns the gate. The counter has
        # its own short lock so stop completion cannot deadlock with a write.
        with self._stop_count_lock:
            self._stop_holds_active = max(0, self._stop_holds_active - 1)

    def _stop_hold_count(self) -> int:
        with self._stop_count_lock:
            return self._stop_holds_active

    def _admit_stop_state(
        self, command: MotionCommand, now: float
    ) -> MotionResult | None:
        """Reject admission while a stop hold or latch is active (gate held)."""
        with self._stop_count_lock:
            if self._stop_holds_active:
                return self._rejected(
                    command,
                    ErrorCode.SAFETY_STOP_LATCHED.value,
                    "stop hold is in progress",
                    now,
                )
            # Event and count share this lock. An established request therefore
            # cannot be erased by a concurrent admission.
            if self._stop_event.is_set():
                self._stop_event.clear()
        if self.safety.current_state().stop_latched:
            return self._rejected(
                command,
                ErrorCode.SAFETY_STOP_LATCHED.value,
                "safety stop is latched",
                now,
            )
        return None

    def _write_setup(
        self,
        command: MotionCommand,
        method_name: str,
        now: float,
        *args: object,
    ) -> None:
        with self._stop_gate_lock:
            if self._stop_pending():
                raise _StopAbort(
                    lambda: self._aborted(
                        command, self._now(), "software stop", None
                    )
                )
            getattr(self.authority, method_name)(command, *args, now)

    def _write_target(
        self,
        command: MotionCommand,
        joints_mdeg: tuple[int, ...],
        report: ValidationReport,
        state: PiperChannelState | None = None,
    ) -> None:
        with self._stop_gate_lock:
            if self._stop_pending():
                raise _StopAbort(
                    lambda: self._aborted(
                        command, self._now(), "software stop", report
                    )
                )
            try:
                self.authority.piper_send_joint_targets(
                    command, joints_mdeg, self._now()
                )
            except MotionRejected as exc:
                message = str(exc)
                raise _StopAbort(
                    lambda: self._unknown(
                        command, self._now(), message, state, report
                    )
                ) from exc

    def _write_gripper(
        self,
        command: MotionCommand,
        angle: int,
        effort: int,
        report: ValidationReport,
        state: PiperChannelState,
    ) -> None:
        with self._stop_gate_lock:
            if self._stop_pending():
                raise _StopAbort(
                    lambda: self._aborted(
                        command, self._now(), "software stop", report
                    )
                )
            try:
                self.bridge.send_gripper(angle, effort, 0x01, 0x00)
            except Exception as exc:  # noqa: BLE001 - bridge boundary
                message = f"gripper write failed: {exc}"
                raise _StopAbort(
                    lambda: self._unknown(
                        command,
                        self._now(),
                        message,
                        state,
                        report,
                    )
                ) from exc

    def _write_final_hold(
        self, command: MotionCommand, report: ValidationReport
    ) -> None:
        with self._stop_gate_lock:
            if self._stop_pending():
                raise _StopAbort(
                    lambda: self._aborted(
                        command, self._now(), "software stop", report
                    )
                )
            self.authority.piper_hold()

    def _prepare_admission(
        self, command: MotionCommand, now: float
    ) -> tuple[ValidationReport | None, MotionResult | None]:
        """Validate and mark active while the stop gate is held."""
        try:
            self._rate_limit(command.source, now)
        except MotionRejected as exc:
            return None, self._rejected(command, exc.code, exc.message, now)
        report = self.authority.validate_arm(command, now)
        if not report.approved:
            message = (
                report.violations[0]
                if report.violations
                else "trajectory rejected"
            )
            return None, self._rejected(command, report.reason_code, message, now)
        try:
            self._check_command(command)
        except MotionRejected as exc:
            return None, self._rejected(command, exc.code, exc.message, now)
        try:
            self.safety.begin_motion()
        except MotionRejected as exc:
            return None, self._rejected(command, exc.code, exc.message, now)
        self._active = command
        return report, None

    def _rate_limit(self, source: str, now: float) -> None:
        window = self._rates[source]
        while window and now - window[0] > 1.0:
            window.popleft()
        if len(window) >= self.max_commands_per_second:
            raise MotionRejected(ErrorCode.RATE_LIMITED, "command rate limit exceeded")
        window.append(now)

    def _joint_mdeg(self, state: PiperChannelState) -> tuple[int, ...]:
        values = []
        for name in self.profile.joint_names:
            degree = state.joints_deg.get(name)
            if degree is None:
                raise MotionRejected(
                    ErrorCode.STATE_STALE, f"feedback is missing {name}"
                )
            values.append(int(round(degree * 1000.0)))
        return tuple(values)

    def _positions_rad(self, state: PiperChannelState | None) -> list[float]:
        if state is None:
            return [0.0] * len(self.profile.joint_names)
        return [
            math.radians(state.joints_deg[name])
            for name in self.profile.joint_names
            if name in state.joints_deg
        ]

    def _clamp_positions(self, positions: list[float]) -> list[float]:
        """Clamp positions to the profile joint limits.

        The measured start of a step can sit just outside the profile envelope
        after a stop (j2 < 0, j3 > 0). Sending that value makes the firmware
        clamp every interpolated target and the measured pose then deviates
        from the commanded one by more than the executor tolerance. Clamping
        the start and target keeps every outgoing frame inside the envelope the
        firmware will accept.
        """
        clamped: list[float] = []
        for name, value in zip(self.profile.joint_names, positions):
            joint = self.profile.joint(name)
            clamped.append(min(max(float(value), joint.lower_rad), joint.upper_rad))
        return clamped

    def _motion_points(
        self, command: MotionCommand, state: PiperChannelState
    ) -> list[tuple[list[float], float]]:
        """Resolve a command to ``(positions_rad, time_from_start)`` points.

        A JOINT_STEP has no explicit trajectory: its start is the measured pose
        and its single target is applied at ``duration_s``. Both are clamped to
        the profile limits so a start that sits just outside the envelope does
        not produce a target the firmware silently clamps. The safety
        supervisor has already checked the step magnitude and duration.
        """
        if command.kind in (STEP_KIND, SERVO_KIND):
            start = self._clamp_positions(self._positions_rad(state))
            target = list(start)
            for name, value in zip(command.joint_names, command.target_positions):
                target[self.profile.joint_order.index(name)] = float(value)
            target = self._clamp_positions(target)
            return [(start, 0.0), (target, float(command.duration_s))]
        trajectory = command.trajectory
        if trajectory is None:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "trajectory is missing"
            )
        return [
            (list(point.positions), float(point.time_from_start))
            for point in trajectory.points
        ]

    def _robot_state(self, state: PiperChannelState, now: float) -> RobotState:
        mono_now = time.monotonic()
        measured = state.measured_at(now, monotonic_now=mono_now)
        return RobotState(
            joint_names=list(self.profile.joint_names),
            positions=[
                math.radians(state.joints_deg[name])
                for name in self.profile.joint_names
            ],
            velocities=[0.0] * len(self.profile.joint_names),
            gripper_position=0.0,
            base_duty=[0.0, 0.0, 0.0, 0.0],
            battery_voltage=0.0,
            profile_hash=self.profile.profile_hash,
            truth="measured",
            verification="bus",
            fresh=state.is_fresh(
                now=mono_now,
                max_age_s=self.safety.limits.state_timeout_s,
            ),
            stamp=measured if measured is not None else now,
        )

    def _update_safety(self, state: PiperChannelState, now: float) -> None:
        self.safety.update_state(self._robot_state(state, now), now)

    def _read(self, timeout_s: float = 0.2) -> PiperChannelState:
        try:
            state = self.bridge.read_state(timeout_s)
        except MotionRejected:
            raise
        except Exception as exc:  # noqa: BLE001 - bridge boundary
            raise MotionRejected(
                ErrorCode.STATE_STALE, f"bus read failed: {exc}"
            ) from exc
        if not state.complete or state.status is None:
            raise MotionRejected(ErrorCode.STATE_STALE, "incomplete PiPER feedback")
        if not state.is_fresh(max_age_s=self.safety.limits.state_timeout_s):
            raise MotionRejected(
                ErrorCode.STATE_STALE,
                "PiPER feedback is stale",
            )
        if state.status.is_fault:
            if supplementary_stop_active(state.status):
                raise MotionRejected(
                    ErrorCode.SAFETY_FAULT,
                    supplementary_stop_message(state.status),
                )
            raise MotionRejected(
                ErrorCode.SAFETY_FAULT,
                f"PiPER fault {state.status.arm_status_name} "
                f"err_code=0x{state.status.err_code:04X}",
            )
        return state

    @staticmethod
    def _rad_to_mdeg(value: float) -> int:
        return int(round(math.degrees(float(value)) * 1000.0))

    # ---- results ---------------------------------------------------------

    # ---- UNKNOWN classification (2026-12-05) -------------------------------
    # A failing move is not one thing. Classify by whether the arm's pose is
    # *known* from a fresh bus read, because that decides the latch:
    #
    #   known pose, deviation inside the contact window, contact_tolerant
    #       -> BLOCKED, no latch   (_blocked: contact with a fixture)
    #   known pose, any other deviation / ctrl_mode fault / rejected write
    #       -> UNKNOWN + latch     (_unknown: the arm may be somewhere else)
    #   unknown pose (bus read failed, stale state, unhandled error, lease lost)
    #       -> UNKNOWN + latch     (_unknown: nothing proves where it is)
    #
    # The rule: never latch on evidence that shows where the arm is; never
    # continue on evidence that cannot.
    def _blocked(
        self,
        command: MotionCommand,
        now: float,
        message: str,
        state: PiperChannelState | None,
        report: ValidationReport | None = None,
    ) -> MotionResult:
        """A contact-tolerant move that could not reach its target.

        The bus read succeeded, so the arm is at a known measured pose: this is
        contact with an obstacle, not an unknown outcome. Hold at the measured
        pose and leave the stop latch alone; the operator-side caller decides
        whether to retreat, shift and retry. Fail closed: without a measured
        state this is an ordinary UNKNOWN and it latches.
        """
        if state is None:
            return self._unknown(command, now, message, None, report)
        try:
            self._write_target(
                command, self._joint_mdeg(state), report, state
            )
        except Exception:  # noqa: BLE001 - the hold is best effort
            pass
        self.safety.end_motion()
        return self._result(
            command,
            now,
            outcome="BLOCKED",
            code="MOTION_BLOCKED",
            message=message,
            bus_verified=True,
            state=state,
            report=report,
        )

    def _result(
        self,
        command: MotionCommand,
        now: float,
        *,
        outcome: str,
        code: str,
        message: str,
        bus_verified: bool,
        state: PiperChannelState | None,
        cache: bool = True,
        report: ValidationReport | None = None,
    ) -> MotionResult:
        result = MotionResult(
            intent_id=command.intent_id,
            outcome=outcome,
            reason_code=code,
            message=message,
            safety=self.safety.current_state(),
            measured_positions=self._positions_rad(state),
            bus_verified=bus_verified,
            calibration_invalidated=False,
            completed_at=now,
        )
        # Commit the terminal state before evidence persistence. An evidence
        # write failure must not leave an executed request In Progress or
        # rewrite the already determined outcome.
        if cache:
            payload_hash = self._active_payload_hash or command.payload_hash()
            idempotency_key = (
                self._active_idempotency_key or command.idempotency_key
            )
            self._idempotency.complete(idempotency_key, payload_hash, result)
        self._record_motion_evidence(command, report, result)
        return result

    def _record_motion_evidence(
        self,
        command: MotionCommand,
        report: ValidationReport | None,
        result: MotionResult,
    ) -> None:
        if self.evidence is None or report is None:
            return
        try:
            with self._evidence_lock:
                result.evidence_id = self.evidence.record_motion(
                    command, report, result, operator="operator"
                )
        except Exception as exc:  # noqa: BLE001 - evidence must not mask result
            self.evidence_failures.append(
                {
                    "intent_id": command.intent_id,
                    "outcome": result.outcome,
                    "error": str(exc),
                }
            )
            try:
                self.evidence.record_event(
                    "evidence_write_failed",
                    intent_id=command.intent_id,
                    outcome=result.outcome,
                    error=str(exc),
                )
            except Exception:  # noqa: BLE001 - best-effort observability
                pass

    def _rejected(
        self, command: MotionCommand, code: str, message: str, now: float
    ) -> MotionResult:
        return self._result(
            command,
            now,
            outcome="REJECTED",
            code=code,
            message=message,
            bus_verified=False,
            state=None,
            cache=False,
        )

    def _hold_target(
        self, state: PiperChannelState
    ) -> tuple[tuple[int, ...] | None, str, str]:
        """Return the measured pose as a hold target, without clamping.

        The profile joint limits are deliberately not a stop gate: after a
        stop or a sag the measured pose can sit outside the envelope
        (``_clamp_positions`` documents j2 < 0 / j3 > 0), and that is exactly
        when the hold still has to be written. Clamping is also wrong here: a
        firmware-clamped target can pull the arm toward a limit during a stop.
        Returns ``(target, blocked_reason, detail)``; ``blocked_reason`` is
        ``"invalid"`` for missing/non-finite feedback.
        """
        values: list[int] = []
        for name in self.profile.joint_names:
            degree = state.joints_deg.get(name)
            if degree is None:
                return None, "invalid", f"missing {name}"
            value = float(degree)
            if not math.isfinite(value):
                return None, "invalid", f"non-finite {name}"
            values.append(int(round(value * 1000.0)))
        return tuple(values), "", ""

    def _quick_stop_outcome(self, outcome: _HoldOutcome) -> _HoldOutcome:
        ok = self.authority.piper_quick_stop()
        return replace(
            outcome,
            quick_stop_attempted=True,
            quick_stop_succeeded=ok,
        )

    def _hold_at_measured(self, hold_s: float = 0.5) -> _HoldOutcome:
        """Hold at the latest measured pose instead of the vendor e-stop.

        The 2026-11-29 hardware stop test proved that
        ``0x150 emergency_stop=0x01`` is not a hold on this firmware: the
        controller enters EMERGENCY_STOP/STANDBY and the arm can sag. The
        normal stop therefore streams ``JointCtrl`` at the measured pose and
        re-reads feedback. The vendor quick stop remains the pre-existing
        fallback for unavailable feedback only. Calling it after every hold
        write fails would be a new physical-control policy; it is deliberately
        not done here and is tracked by Stop Safety Policy Validation.
        """
        request_started = time.monotonic()
        try:
            state = self._read()
        except MotionRejected:
            now = time.monotonic()
            outcome = self._quick_stop_outcome(
                _HoldOutcome(
                    feedback_available=False,
                    request_elapsed_s=now - request_started,
                    read_elapsed_s=now - request_started,
                )
            )
            self.last_stop_latency_ms = (now - request_started) * 1000.0
            return outcome

        # The hold window starts after the initial feedback read. The read
        # cost belongs to the request total, not to the configured hold time.
        read_done = time.monotonic()
        hold_started = read_done
        attempts = 0
        successes = 0
        blocked_reason = ""
        detail = ""
        feedback_lost = False
        window_complete = False
        first_write_delay_s = 0.0
        first = True
        deadline = hold_started + hold_s
        while True:
            target, blocked_reason, detail = self._hold_target(state)
            if target is None:
                break
            attempts += 1
            if self.authority.piper_hold_pose(target):
                successes += 1
                if first:
                    first_write_delay_s = time.monotonic() - request_started
                    self.last_stop_latency_ms = first_write_delay_s * 1000.0
                    first = False
            if time.monotonic() >= deadline:
                window_complete = True
                break
            time.sleep(0.05)
            try:
                state = self._read()
            except MotionRejected:
                feedback_lost = True
                break

        now = time.monotonic()
        outcome = _HoldOutcome(
            feedback_available=True,
            hold_attempts=attempts,
            hold_successes=successes,
            blocked_reason=blocked_reason,
            detail=detail,
            expected_window_s=hold_s,
            elapsed_s=now - hold_started,
            request_elapsed_s=now - request_started,
            read_elapsed_s=read_done - request_started,
            first_write_delay_s=first_write_delay_s,
            window_complete=window_complete,
            feedback_lost=feedback_lost,
        )
        # Missing/non-finite feedback is the same degraded case as an
        # unreadable bus: keep the pre-existing quick-stop fallback. A hold
        # write failure is reported and latched, but its fallback policy is
        # not selected by this SYS-003 change.
        if outcome.blocked_reason == "invalid":
            outcome = self._quick_stop_outcome(outcome)
        return outcome

    def _hold_pose_from_state(self, state: PiperChannelState) -> _HoldOutcome:
        target, blocked_reason, detail = self._hold_target(state)
        if target is None:
            outcome = _HoldOutcome(
                feedback_available=True,
                blocked_reason=blocked_reason,
                detail=detail,
                request_elapsed_s=0.0,
                read_elapsed_s=0.0,
            )
            if blocked_reason == "invalid":
                outcome = self._quick_stop_outcome(outcome)
            return outcome
        started = time.monotonic()
        successes = 0
        for _ in range(3):
            if self.authority.piper_hold_pose(target):
                successes += 1
            time.sleep(0.05)
        elapsed = time.monotonic() - started
        return _HoldOutcome(
            feedback_available=True,
            hold_attempts=3,
            hold_successes=successes,
            expected_window_s=0.15,
            elapsed_s=elapsed,
            request_elapsed_s=elapsed,
            window_complete=True,
        )

    def _stop_message(self, outcome: _HoldOutcome) -> str:
        if outcome.blocked_reason == "invalid":
            suffix = (
                "vendor quick stop fallback sent"
                if outcome.quick_stop_succeeded
                else "vendor quick stop fallback failed"
            )
            return f"invalid feedback ({outcome.detail}); {suffix}"
        if outcome.feedback_lost:
            return (
                "measured pose hold interrupted: feedback lost after "
                f"{outcome.elapsed_s:.2f}s of hold "
                f"({outcome.request_elapsed_s:.2f}s request; "
                f"{outcome.hold_successes}/{outcome.hold_attempts} writes)"
            )
        if outcome.hold_successes and outcome.hold_attempts:
            if outcome.partial:
                window = "window complete" if outcome.window_complete else "window incomplete"
                return (
                    "measured pose hold partially sent "
                    f"({outcome.hold_successes}/{outcome.hold_attempts}); {window}"
                )
            if not outcome.window_complete:
                return (
                    "measured pose hold window incomplete after "
                    f"{outcome.elapsed_s:.2f}s "
                    f"({outcome.hold_successes}/{outcome.hold_attempts} writes)"
                )
            return "measured pose hold sent"
        if outcome.hold_attempts and outcome.hold_successes == 0:
            return "measured pose hold failed; no fallback attempted"
        if outcome.quick_stop_attempted:
            suffix = (
                "vendor quick stop fallback sent"
                if outcome.quick_stop_succeeded
                else "vendor quick stop fallback failed"
            )
            return f"feedback unavailable; {suffix}"
        return "measured pose hold not attempted"

    def _latch_stop_failure(self, outcome: _HoldOutcome) -> None:
        """Record a stop-output failure without overwriting the stop latch."""
        if outcome.blocked_reason == "invalid":
            self.safety.latch(
                ErrorCode.STATE_STALE,
                f"invalid stop feedback: {outcome.detail}",
            )
        if outcome.quick_stop_attempted and not outcome.quick_stop_succeeded:
            self.safety.latch(
                ErrorCode.SAFETY_FAULT,
                "vendor quick stop fallback failed",
            )
        elif outcome.feedback_lost:
            self.safety.latch(
                ErrorCode.SAFETY_FAULT,
                "feedback was lost during the measured-pose hold",
            )
        elif outcome.failed:
            self.safety.latch(
                ErrorCode.SAFETY_FAULT,
                "measured pose hold writes failed",
            )
        elif outcome.partial:
            self.safety.latch(
                ErrorCode.SAFETY_FAULT,
                "measured pose hold writes were only partially accepted",
            )
        elif outcome.held and not outcome.window_complete:
            self.safety.latch(
                ErrorCode.SAFETY_FAULT,
                "measured pose hold window did not complete",
            )

    def _aborted(
        self,
        command: MotionCommand,
        now: float,
        message: str,
        report: ValidationReport | None = None,
    ) -> MotionResult:
        self.safety.begin_stop_hold()
        try:
            outcome = self._hold_at_measured(0.2)
            self._latch_stop_failure(outcome)
            self.safety.end_motion()
            return self._result(
                command,
                now,
                outcome="ABORTED",
                code=ErrorCode.SAFETY_STOP_LATCHED.value,
                message=message,
                bus_verified=False,
                state=None,
                report=report,
            )
        finally:
            self.safety.end_stop_hold()

    def _unknown(
        self,
        command: MotionCommand,
        now: float,
        message: str,
        state: PiperChannelState | None,
        report: ValidationReport | None = None,
    ) -> MotionResult:
        # Establish the guard before the latch: Reset must never observe a
        # latched unknown outcome without the stop-hold protection.
        self.safety.begin_stop_hold()
        try:
            self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, message)
            if state is not None:
                outcome = self._hold_pose_from_state(state)
            else:
                # A per-frame rejection without a state (e.g. the lease was
                # released or expired mid-motion) used to go straight to the
                # vendor quick stop, which drops position control and lets the
                # unbraked arm sag. Re-read the bus and hold at the measured
                # pose instead; the quick stop is only the fallback when the
                # bus read or the hold also fails.
                fresh: PiperChannelState | None = None
                try:
                    fresh = self._read()
                except MotionRejected:
                    fresh = None
                if fresh is not None:
                    outcome = self._hold_pose_from_state(fresh)
                else:
                    outcome = self._quick_stop_outcome(
                        _HoldOutcome(feedback_available=False)
                    )
            self._latch_stop_failure(outcome)
            self.safety.end_motion()
            return self._result(
                command,
                now,
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=message,
                bus_verified=False,
                state=state,
                report=report,
            )
        finally:
            self.safety.end_stop_hold()

    # ---- validation ------------------------------------------------------

    def _check_command(self, command: MotionCommand) -> None:
        if command.kind == TRAJECTORY_KIND:
            self._check_trajectory(command)
            return
        if command.kind == STEP_KIND:
            self._check_step(command)
            return
        if command.kind == SERVO_KIND:
            if command.profile not in SERVO_PROFILES:
                raise MotionRejected(
                    ErrorCode.UNKNOWN_PROFILE,
                    f"profile {command.profile!r} is not a servo profile",
                )
            self._check_step(command)
            return
        if command.kind == GRIPPER_KIND:
            self._check_gripper(command)
            return
        raise MotionRejected(
            ErrorCode.UNKNOWN_KIND,
            f"PiPER executor supports {TRAJECTORY_KIND}, {STEP_KIND}, {SERVO_KIND} and {GRIPPER_KIND} only",
        )

    def _check_gripper(self, command: MotionCommand) -> None:
        """A gripper command is one travel target with the profile effort."""
        if command.profile not in GRIPPER_PROFILES:
            raise MotionRejected(
                ErrorCode.UNKNOWN_PROFILE,
                f"profile {command.profile!r} is not a gripper profile",
            )
        if self.profile.gripper is None:
            raise MotionRejected(
                ErrorCode.CONFIG_INVALID, "robot profile has no gripper"
            )
        gripper = command.gripper
        if gripper is None:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "gripper command is required"
            )
        config = self.profile.profiles.get("gripper", {})
        lower = float(config.get("min_rad", self.profile.gripper_closed_rad))
        upper = float(config.get("max_rad", self.profile.gripper_open_rad))
        position = float(gripper.position_rad)
        if not math.isfinite(position) or not (
            lower - 1e-9 <= position <= upper + 1e-9
        ):
            raise MotionRejected(
                ErrorCode.JOINT_LIMIT, "gripper position outside limits"
            )
        if not math.isfinite(float(gripper.duration_s)) or gripper.duration_s <= 0:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "gripper duration_s must be positive"
            )
        if not gripper.verify_bus:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "gripper requires bus verification"
            )

    def _check_trajectory(self, command: MotionCommand) -> None:
        if command.profile not in TRAJECTORY_PROFILES:
            raise MotionRejected(
                ErrorCode.UNKNOWN_PROFILE,
                f"profile {command.profile!r} is not a trajectory profile",
            )
        trajectory = command.trajectory
        if trajectory is None or len(trajectory.points) < 2:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "trajectory needs at least two points"
            )
        if trajectory.joint_names != self.profile.joint_names:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "joint order must match the robot profile"
            )

    def _check_step(self, command: MotionCommand) -> None:
        """A joint step is a measured-start, single-target move.

        The safety supervisor owns the step magnitude, duration and limit
        checks; this local check keeps the shape and joint names sound so the
        executor can build the two-point move after it reads the bus.
        """
        if command.profile not in STEP_PROFILES:
            raise MotionRejected(
                ErrorCode.UNKNOWN_PROFILE,
                f"profile {command.profile!r} is not a step profile",
            )
        names = list(command.joint_names or [])
        targets = list(command.target_positions or [])
        if not names or len(names) != len(targets):
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "joint names and targets must align"
            )
        if command.profile == "step" and len(names) != 1:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "step requires exactly one joint"
            )
        if len(set(names)) != len(names):
            raise MotionRejected(ErrorCode.INVALID_COMMAND, "duplicate joint")
        for name, value in zip(names, targets):
            if name not in self.profile.joint_names:
                raise MotionRejected(
                    ErrorCode.INVALID_COMMAND, f"unknown joint {name}"
                )
            if not math.isfinite(float(value)):
                raise MotionRejected(
                    ErrorCode.INVALID_COMMAND, f"{name} target must be finite"
                )
        if command.duration_s is None or float(command.duration_s) <= 0:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "duration_s is required for a step"
            )

    # ---- execution -------------------------------------------------------

    def _admit_locked(
        self,
        command: MotionCommand,
        now: float,
        idempotency_key: str,
        payload_hash: str,
    ) -> tuple[ValidationReport | None, MotionResult | None]:
        """Admit execution while holding ``_active_lock``.

        Returns ``(report, None)`` when admitted, or ``(None, result)`` when the
        request is rejected/terminal. Rejections before any protected write
        cancel the idempotency entry.
        """
        admission = self._idempotency.admit(idempotency_key, payload_hash)
        if admission.status == "conflict":
            return None, self._rejected(
                command,
                ErrorCode.IDEMPOTENCY_CONFLICT.value,
                "idempotency key reused with a different payload",
                now,
            )
        if admission.status == "terminal":
            return None, admission.result
        if admission.status == "in_progress":
            return None, self._rejected(
                command,
                ErrorCode.MOTION_BUSY.value,
                "idempotent request is already in progress",
                now,
            )
        if admission.status == "full":
            return None, self._rejected(
                command,
                ErrorCode.MOTION_BUSY.value,
                "idempotency capacity exhausted; existing keys remain queryable, "
                "new keys unavailable until executor restart",
                now,
            )
        if self._active is not None:
            self._idempotency.cancel(idempotency_key, payload_hash)
            return None, self._rejected(
                command,
                ErrorCode.MOTION_BUSY.value,
                "another motion is active",
                now,
            )
        with self._stop_gate_lock:
            try:
                rejected = self._admit_stop_state(command, now)
                if rejected is not None:
                    self._idempotency.cancel(idempotency_key, payload_hash)
                    return None, rejected
                report, rejected = self._prepare_admission(command, now)
                if rejected is not None:
                    self._idempotency.cancel(idempotency_key, payload_hash)
                    return None, rejected
                self._active_payload_hash = payload_hash
                self._active_idempotency_key = idempotency_key
            except Exception:
                # No protected write happened in admission; safe to cancel.
                self._idempotency.cancel(idempotency_key, payload_hash)
                raise
        return report, None

    def execute(
        self, command: MotionCommand, now: float | None = None
    ) -> MotionResult:
        now = self._now(now)
        payload_hash = command.payload_hash()
        idempotency_key = command.idempotency_key
        report: ValidationReport | None = None
        with self._active_lock:
            # Retain the state used for admission before a new bus read
            # replaces it. Each execution owns its reference, including when
            # two callers race for the same idempotency key.
            reference = None
            if command.kind == STEP_KIND and len(command.joint_names or ()) == 1:
                measured = self.safety.last_state
                if measured is not None:
                    reference = replace(measured, joint_names=list(measured.joint_names),
                                        positions=list(measured.positions))
            report, rejected = self._admit_locked(
                command, now, idempotency_key, payload_hash
            )
            if rejected is not None:
                return rejected
        try:
            try:
                if command.kind == GRIPPER_KIND:
                    result = self._run_gripper(command, now, report)
                else:
                    result = self._run(command, now, report, reference)
            except _StopAbort as exc:
                result = exc.action()
            except MotionRejected as exc:
                # A mid-run authority rejection (lease, guard, safety) aborts
                # the motion; the outcome is unknown only if frames were sent.
                result = self._aborted(
                    command, self._now(), str(exc), report
                )
            if result.outcome == "REJECTED":
                self._idempotency.cancel(idempotency_key, payload_hash)
            return result
        except Exception as exc:
            # Also catches exceptions raised inside the _StopAbort/_aborted
            # handlers above. A handler failure after admission must not leave
            # a possibly executed request In Progress.
            if self._idempotency.in_progress(idempotency_key, payload_hash):
                self._terminalize_unhandled(command, exc, report)
            raise
        finally:
            with self._active_lock:
                self._active = None
                self._active_payload_hash = None
                self._active_idempotency_key = None

    def _terminalize_unhandled(
        self,
        command: MotionCommand,
        exc: Exception,
        report: ValidationReport | None,
    ) -> None:
        """Best-effort terminal UNKNOWN after an unexpected execution failure."""
        message = f"unhandled execution error: {exc}"
        try:
            self._unknown(command, self._now(), message, None, report)
        except Exception:
            # Keep Safety consistent with the fallback UNKNOWN even if the
            # normal _unknown path failed before/after its latch. Re-establish
            # the stop-hold guard around the fallback so Reset/Arm cannot
            # observe or clear a latched UNKNOWN before its terminal is
            # committed.
            guarded = False
            try:
                self.safety.begin_stop_hold()
                guarded = True
            except Exception:
                pass
            try:
                try:
                    self.safety.latch(
                        ErrorCode.MOTION_OUTCOME_UNKNOWN, message
                    )
                except Exception:
                    pass
                # Last-resort terminal write: never leave a possibly executed
                # request In Progress.
                try:
                    self._result(
                        command,
                        self._now(),
                        outcome="UNKNOWN",
                        code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                        message=message,
                        bus_verified=False,
                        state=None,
                        report=report,
                    )
                except Exception:
                    # Never allow cleanup to make a possible execution
                    # retryable; leave the conservative In Progress entry.
                    pass
            finally:
                if guarded:
                    try:
                        self.safety.end_stop_hold()
                    except Exception:
                        pass

    def _step_feedback(
        self, command: MotionCommand, state: PiperChannelState,
        start: tuple[int, ...], clamped: tuple[int, ...], reference: RobotState | None,
    ) -> _StepFeedback | None:
        if command.kind != STEP_KIND or len(command.joint_names) != 1:
            return None
        axis = self.profile.joint_names.index(command.joint_names[0])
        if (reference is None or reference.joint_names != list(self.profile.joint_names)
                or not all(math.isfinite(v) for v in reference.positions)):
            raise MotionRejected(ErrorCode.START_STATE, "missing joint step reference")
        anchor = tuple(self._rad_to_mdeg(x) for x in reference.positions)
        target = self._rad_to_mdeg(command.target_positions[0])
        if (len(anchor) != len(start)
                or any(abs(a - b) > 100 for a, b in zip(anchor, start))):
            raise MotionRejected(ErrorCode.START_STATE, "joint pose changed before step")
        delta = target - start[axis]
        planned = target - anchor[axis]
        if not delta:
            raise MotionRejected(ErrorCode.INVALID_COMMAND, "zero step at bus resolution")
        # Never silently stretch the approved displacement or downgrade
        # a microstep to a less restrictive step after an axis has drifted.
        if abs(delta) > abs(planned) or 5 * abs(delta - planned) > abs(planned):
            raise MotionRejected(ErrorCode.START_STATE, "step displacement changed before setup")
        age = self.safety.limits.state_timeout_s
        grip = None
        if abs(delta) <= 500:
            if start != clamped:
                raise MotionRejected(ErrorCode.START_STATE, "microstep requires an in-limit start")
            grip = _StepFeedback.grip(state, age)
            if grip is None:
                raise MotionRejected(ErrorCode.STATE_STALE, "no reliable gripper feedback")
        return _StepFeedback(start, axis, delta, grip, age)

    def _run(
        self, command: MotionCommand, now: float, report: ValidationReport,
        reference: RobotState | None,
    ) -> MotionResult:
        # Freshness must be proven before the first motion-enabling write.
        try:
            state = self._read()
        except MotionRejected as exc:
            return self._unknown(command, self._now(), str(exc), None, report)
        self._update_safety(state, self._now())
        if state.status is None or state.status.ctrl_mode not in (
            CTRL_MODE_STANDBY,
            CTRL_MODE_CAN,
        ):
            return self._unknown(
                command,
                self._now(),
                f"unexpected ctrl_mode {state.status.ctrl_mode if state.status else None}",
                state,
                report,
            )
        start = previous = self._joint_mdeg(state)
        try:
            points = self._motion_points(command, state)
            if command.kind in (STEP_KIND, SERVO_KIND):
                previous = tuple(self._rad_to_mdeg(value) for value in points[0][0])
            step = self._step_feedback(command, state, start, previous, reference)
        except MotionRejected as exc:
            self.safety.end_motion()
            return self._rejected(command, exc.code, exc.message, self._now())
        self._write_setup(command, "piper_enable_joints", self._now(now))
        self._write_setup(
            command,
            "piper_enter_can_mode",
            self._now(now),
            self.speed_pct,
        )
        self._write_target(command, previous, report, state)

        last_write = time.monotonic()
        previous_time = 0.0
        period = 1.0 / self.rate_hz
        for positions, time_from_start in points[1:]:
            target = tuple(self._rad_to_mdeg(value) for value in positions)
            duration = max(0.05, float(time_from_start) - previous_time)
            ticks = max(1, int(math.ceil(duration * self.rate_hz)))
            next_tick = time.monotonic()
            for tick in range(1, ticks + 1):
                fraction = tick / ticks
                target_now = tuple(
                    int(round(start + (goal - start) * fraction))
                    for start, goal in zip(previous, target)
                )
                self._write_target(command, target_now, report)
                last_write = time.monotonic()
                try:
                    state = self._read()
                except MotionRejected as exc:
                    return self._unknown(command, self._now(), str(exc), None, report)
                self._update_safety(state, self._now())
                measured = self._joint_mdeg(state)
                if step is not None and (problem := step.violation(state, measured)):
                    return self._unknown(command, self._now(), problem, state, report)
                deviation = max(
                    abs(value - goal) / 1000.0
                    for value, goal in zip(measured, target_now)
                )
                if deviation > self.tolerance_deg:
                    if (
                        command.contact_tolerant
                        and deviation <= self.contact_max_deg
                    ):
                        return self._blocked(
                            command,
                            self._now(),
                            f"contact: joint deviation {deviation:.2f} deg "
                            f"inside the {self.contact_max_deg:.1f} deg "
                            "contact window",
                            state,
                            report,
                        )
                    return self._unknown(
                        command,
                        self._now(),
                        f"joint deviation {deviation:.2f} deg exceeds "
                        f"{self.tolerance_deg:.1f} deg",
                        state,
                        report,
                    )
                next_tick += period
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            previous = target
            previous_time = float(time_from_start)

        # Final bus-confirmed settle.
        deadline = time.monotonic() + self.settle_s + 0.5
        try:
            state = self._read()
        except MotionRejected as exc:
            return self._unknown(command, self._now(), str(exc), None, report)
        if self._stop_pending():
            return self._aborted(command, self._now(), "software stop", report)
        deviation = max(
            abs(measured - goal) / 1000.0
            for measured, goal in zip(self._joint_mdeg(state), previous)
        )
        # A guarded microstep is single-shot. Do not keep writing a missed target.
        while (deviation > self.tolerance_deg and time.monotonic() < deadline
               and (step is None or step.gripper is None)):
            self._write_target(command, previous, report, state)
            last_write = time.monotonic()
            try:
                state = self._read()
            except MotionRejected as exc:
                return self._unknown(command, self._now(), str(exc), state, report)
            deviation = max(
                abs(measured - goal) / 1000.0
                for measured, goal in zip(self._joint_mdeg(state), previous)
            )
        if deviation > self.tolerance_deg:
            if (
                command.contact_tolerant
                and deviation <= self.contact_max_deg
            ):
                return self._blocked(
                    command,
                    self._now(),
                    f"contact: final settle deviation {deviation:.2f} deg "
                    f"inside the {self.contact_max_deg:.1f} deg contact window",
                    state,
                    report,
                )
            return self._unknown(
                command,
                self._now(),
                f"final settle deviation {deviation:.2f} deg",
                state,
                report,
            )
        if step is not None:
            problem = step.violation(state, self._joint_mdeg(state), final_write=last_write)
            if problem:
                return self._unknown(command, self._now(), problem, state, report)
        self._write_final_hold(command, report)
        self.safety.end_motion()
        return self._result(
            command,
            self._now(),
            outcome="COMPLETED",
            code=ErrorCode.OK.value,
            message="bus verified final target",
            bus_verified=True,
            state=state,
            report=report,
        )

    def _run_gripper(
        self, command: MotionCommand, now: float, report: ValidationReport
    ) -> MotionResult:
        """Send one 0x159 gripper target and verify the 0x2A8 feedback."""
        gripper = command.gripper
        if gripper is None or self.profile.gripper is None:
            return self._rejected(
                command, ErrorCode.INVALID_COMMAND.value, "gripper command missing", now
            )
        try:
            state = self._read()
        except MotionRejected as exc:
            return self._unknown(command, self._now(), str(exc), None, report)
        self._update_safety(state, self._now())
        if state.status is None or state.status.ctrl_mode not in (
            CTRL_MODE_STANDBY,
            CTRL_MODE_CAN,
        ):
            return self._unknown(
                command,
                self._now(),
                f"unexpected ctrl_mode {state.status.ctrl_mode if state.status else None}",
                state,
                report,
            )
        position = float(gripper.position_rad)
        effort_nm = float(self.profile.gripper.get("effort_nm", 1.0))
        angle = int(round(position * 1e6))
        effort = int(round(effort_nm * 1000))
        self._write_gripper(command, angle, effort, report, state)
        deadline = time.monotonic() + max(float(gripper.duration_s), 0.05)
        while time.monotonic() < deadline:
            if self._stop_pending():
                return self._aborted(command, self._now(), "software stop", report)
            time.sleep(0.02)
        if self._stop_pending():
            return self._aborted(command, self._now(), "software stop", report)
        try:
            after = self._read()
        except MotionRejected as exc:
            return self._unknown(command, self._now(), str(exc), None, report)
        self._update_safety(after, self._now())
        if self._stop_pending():
            return self._aborted(command, self._now(), "software stop", report)
        verified = after.gripper is not None
        message = (
            f"gripper target {position:.4f} m, effort {effort_nm:.2f} N.m; "
            f"feedback angle {after.gripper.angle_deg:.3f}"
            if verified and after.gripper is not None
            else "gripper target sent; no 0x2A8 feedback"
        )
        self.safety.end_motion()
        return self._result(
            command,
            self._now(),
            outcome="COMPLETED" if verified else "UNKNOWN",
            code=ErrorCode.OK.value if verified else ErrorCode.STATE_STALE.value,
            message=message,
            bus_verified=verified,
            state=after,
            report=report,
        )

    # ---- gateway surface ------------------------------------------------

    @property
    def active(self) -> bool:
        return self._active is not None

    def _rejected_report(
        self, now: float, code: str, message: str
    ) -> ValidationReport:
        return ValidationReport(
            approved=False,
            reason_code=code,
            violations=[message],
            check_ids=["kind"],
            duration_s=0.0,
            point_count=0,
            workspace_checked=False,
            table_checked=False,
            max_velocity_rad_s=0.0,
            max_acceleration_rad_s2=0.0,
            checked_at=now,
        )

    def validate(self, command: MotionCommand, now: float | None = None):
        """Validate a trajectory, joint step or gripper command.

        The local kind check keeps the HTTP/DDS validate route from approving a
        command this executor cannot run; the gripper is the 0x159 path with
        its own status/effort and 0x2A8 feedback.
        """
        now = self._now(now)
        if command.kind not in (TRAJECTORY_KIND, STEP_KIND, SERVO_KIND, GRIPPER_KIND):
            return self._rejected_report(
                now,
                ErrorCode.UNKNOWN_KIND.value,
                f"PiPER executor supports {TRAJECTORY_KIND}, {STEP_KIND}, {SERVO_KIND} and {GRIPPER_KIND} only",
            )
        try:
            self._check_command(command)
        except MotionRejected as exc:
            return self._rejected_report(now, exc.code, exc.message)
        return self.authority.validate_arm(command, now)

    def tick(self, now: float | None = None) -> None:
        """The executor is synchronous; the gateway tick has no work here."""
        return None

    def stop(
        self, operator_id: str, reason: str, now: float | None = None
    ) -> StopResult:
        """Operator stop: latch safety and hold at the measured pose.

        This is the gateway-facing stop. It deliberately does **not** send the
        vendor ``0x150 emergency_stop=0x01`` in the normal path: on this
        firmware that enters EMERGENCY_STOP/STANDBY and the arm can sag. The
        stop streams ``JointCtrl`` at the measured pose; the quick stop is
        only used when feedback is unavailable. The stop still latches safety,
        so the next motion needs an explicit reset, and it does not claim a
        physical stop.
        """
        if not operator_id.strip():
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "operator_id is required"
            )
        requested_at = self._now(now)
        self.safety.begin_stop_hold()
        self._enter_stop_hold()
        try:
            self.safety.latch(
                ErrorCode.SAFETY_STOP_LATCHED,
                f"software stop by {operator_id}: {reason}",
            )
            outcome = self._hold_at_measured(0.5)
            self._latch_stop_failure(outcome)
            self.safety.end_motion()
            return StopResult(
                accepted=True,
                safety=self.safety.current_state(),
                message=self._stop_message(outcome),
                requested_at=requested_at,
                confirmation="request_accepted",
                physical_stop="unverified",
            )
        finally:
            self._exit_stop_hold()
            self.safety.end_stop_hold()

    def request_stop(self) -> bool:
        """Abort the active trajectory and hold at the measured pose.

        The return value is true only when at least one measured-pose hold
        write was accepted. A quick-stop fallback is not a hold and therefore
        does not make this return true; the request remains a non-latching
        abort and does not change the safety stop latch.
        """
        self._enter_stop_hold()
        try:
            return self._hold_at_measured(0.3).held
        finally:
            self._exit_stop_hold()

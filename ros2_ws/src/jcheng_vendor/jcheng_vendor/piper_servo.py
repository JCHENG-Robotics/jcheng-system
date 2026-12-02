"""Non-blocking PiPER ``SERVO`` executor and the kind dispatcher (Phase 2).

Phase 1 added a bounded one-tick ``SERVO`` command and a ROS-free Cartesian
control law.  Its PiPER executor still runs each setpoint as a blocking
measured-start step: enable, CAN mode, read, interpolate at 20 Hz, settle and
verify.  That cannot sustain a 10 Hz client loop.

This module adds the streaming executor:

* the first setpoint performs the full admission (contract, lease, safety,
  measured start window), enables the joints and enters CAN mode **once**, and
  sends the first target;
* later setpoints are one ``JointCtrl`` write and return immediately, with no
  settle and no repeated enable/CAN;
* :meth:`PiperServoExecutor.tick` reads the bus asynchronously, updates the
  safety state and terminates the session on a stop latch, lease loss,
  ``ctrl_mode`` change, setpoint timeout or joint deviation.  A termination
  always sends a measured-pose hold and latches the failure (except an
  operator stop, whose latch already exists).

The gateway exposes the same ``validate``/``execute``/``tick``/``stop`` surface
through :class:`PiperDispatcher`, so ``PiperStack`` keeps one arbitrary
executor object while ``SERVO`` and the existing trajectory/step/gripper paths
share the lease, safety and stop latch.

Offline only: no ROS node, deployment unit or real hardware was exercised.
"""

from __future__ import annotations

from collections import OrderedDict, defaultdict, deque
import math
import threading
import time

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.evidence import EvidenceStore
from jcheng_system_core.hardware_authority import HardwareAuthority
from jcheng_system_core.models import (
    ContractVersion,
    MotionCommand,
    MotionResult,
    RobotState,
    StopResult,
    ValidationReport,
)
from jcheng_system_core.safety import (
    SERVO_MAX_DURATION_S,
    SERVO_MAX_STEP_RAD,
    SERVO_MIN_DURATION_S,
    SafetySupervisor,
)
from jcheng_system_core.timebase import Clock

from .piper_executor import SERVO_KIND, PiperBridge, PiperTrajectoryExecutor
from .piper_readonly import (
    CTRL_MODE_CAN,
    CTRL_MODE_STANDBY,
    PiperChannelState,
)
from .piper_supplementary_stop import (
    is_active as supplementary_stop_active,
    message as supplementary_stop_message,
)

SERVO_PROFILE = "pose"


class _ServoSession:
    """State that lives between one session's setpoints."""

    def __init__(
        self,
        command: MotionCommand,
        report: ValidationReport,
        targets_rad: list[float],
        targets_mdeg: tuple[int, ...],
        measured: PiperChannelState | None,
        now: float,
    ) -> None:
        self.command = command
        self.report = report
        self.targets_rad = list(targets_rad)
        self.targets_mdeg = tuple(targets_mdeg)
        self.measured = measured
        self.last_setpoint_at = float(now)


class PiperServoExecutor:
    """Non-blocking ``SERVO`` setpoint executor for one follower channel."""

    def __init__(
        self,
        profile: RobotProfile,
        contract: ContractVersion,
        clock: Clock,
        safety: SafetySupervisor,
        authority: HardwareAuthority,
        bridge: PiperBridge | None = None,
        evidence: EvidenceStore | None = None,
        max_commands_per_second: int = 20,
        speed_pct: int = 10,
        max_deviation_rad: float = 0.08,
        setpoint_timeout_s: float = 0.5,
        read_timeout_s: float = 0.02,
        max_idempotency: int = 256,
    ) -> None:
        self.profile = profile
        self.contract = contract
        self.clock = clock
        self.safety = safety
        self.authority = authority
        self.bridge = bridge or authority.bridge
        self.evidence = evidence
        self.max_commands_per_second = max(1, int(max_commands_per_second))
        self.speed_pct = max(1, min(100, int(speed_pct)))
        self.max_deviation_rad = float(max_deviation_rad)
        self.setpoint_timeout_s = float(setpoint_timeout_s)
        self.read_timeout_s = max(0.0, float(read_timeout_s))
        self.max_idempotency = max(1, int(max_idempotency))
        # The lock covers session state and serialize execute/tick.  The stop
        # path deliberately does not hold it while it reads/holds: latched
        # safety and the stop event are enough to stop the next setpoint, and
        # a stop must not wait on an in-flight authority write.
        self._lock = threading.RLock()
        self._session: _ServoSession | None = None
        self._stop_event = threading.Event()
        self._rates: dict[str, deque[float]] = defaultdict(deque)
        self._idempotency: OrderedDict[str, tuple[str, MotionResult]] = OrderedDict()
        self.last_stop_latency_ms: float | None = None

    # ---- small helpers ---------------------------------------------------

    def _now(self, now: float | None = None) -> float:
        return self.clock.now() if now is None else float(now)

    def _pose_config(self) -> dict:
        return self.profile.profile(SERVO_PROFILE)

    def _step_limit(self, duration_s: float) -> float:
        velocity = float(self._pose_config().get("max_velocity_rad_s", 0.0))
        return min(SERVO_MAX_STEP_RAD, velocity * float(duration_s))

    def _rate_limit(self, source: str, now: float) -> None:
        window = self._rates[source]
        while window and now - window[0] > 1.0:
            window.popleft()
        if len(window) >= self.max_commands_per_second:
            raise MotionRejected(ErrorCode.RATE_LIMITED, "servo rate limit exceeded")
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

    @staticmethod
    def _rad_to_mdeg(value: float) -> int:
        return int(round(math.degrees(float(value)) * 1000.0))

    def _clamp_positions(self, positions: list[float]) -> list[float]:
        clamped: list[float] = []
        for name, value in zip(self.profile.joint_names, positions):
            joint = self.profile.joint(name)
            clamped.append(min(max(float(value), joint.lower_rad), joint.upper_rad))
        return clamped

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

    def _read_raw(self, timeout_s: float | None = None) -> PiperChannelState:
        timeout = self.read_timeout_s if timeout_s is None else float(timeout_s)
        try:
            state = self.bridge.read_state(timeout)
        except MotionRejected:
            raise
        except Exception as exc:  # noqa: BLE001 - bridge boundary
            raise MotionRejected(
                ErrorCode.STATE_STALE, f"bus read failed: {exc}"
            ) from exc
        if not state.complete or state.status is None:
            raise MotionRejected(ErrorCode.STATE_STALE, "incomplete PiPER feedback")
        return state

    def _read_checked(self, timeout_s: float | None = None) -> PiperChannelState:
        state = self._read_raw(timeout_s)
        if not state.is_fresh(max_age_s=self.safety.limits.state_timeout_s):
            raise MotionRejected(ErrorCode.STATE_STALE, "PiPER feedback is stale")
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

    # ---- command checks --------------------------------------------------

    def _check_servo(self, command: MotionCommand) -> None:
        if command.kind != SERVO_KIND:
            raise MotionRejected(
                ErrorCode.UNKNOWN_KIND,
                f"{command.kind!r} is not a servo command",
            )
        if command.profile != SERVO_PROFILE:
            raise MotionRejected(
                ErrorCode.UNKNOWN_PROFILE,
                f"profile {command.profile!r} is not the servo profile",
            )
        names = list(command.joint_names or [])
        targets = list(command.target_positions or [])
        if not names or len(names) != len(targets):
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "joint names and targets must align"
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
        duration = command.duration_s
        if duration is None or not math.isfinite(float(duration)):
            raise MotionRejected(
                ErrorCode.DURATION_LIMIT, "duration_s is required for a servo tick"
            )
        if not (SERVO_MIN_DURATION_S <= float(duration) <= SERVO_MAX_DURATION_S):
            raise MotionRejected(
                ErrorCode.DURATION_LIMIT, "duration outside the servo window"
            )
        if not command.verify_bus:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "servo commands require bus verification"
            )
        if not command.require_measured_state:
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND,
                "servo commands require a measured start state",
            )

    def _targets_from(
        self, base_rad: list[float], command: MotionCommand
    ) -> list[float]:
        """Apply one setpoint to a full six-joint base pose.

        The base is the measured pose for the first tick and the last command
        target afterwards, so a lagging arm does not accumulate error.  An
        explicit target outside the profile envelope fails closed; an
        out-of-envelope base is clamped the same way the trajectory executor
        clamps a measured start.
        """
        target = self._clamp_positions(list(base_rad))
        for name, value in zip(command.joint_names, command.target_positions):
            joint = self.profile.joint(name)
            if not (joint.lower_rad - 1e-9 <= float(value) <= joint.upper_rad + 1e-9):
                raise MotionRejected(
                    ErrorCode.JOINT_LIMIT, f"{name} target outside joint limits"
                )
            target[self.profile.joint_order.index(name)] = float(value)
        return target

    @staticmethod
    def _joint_step(current: list[float], target: list[float]) -> float:
        return max(
            (abs(float(new) - float(old)) for old, new in zip(current, target)),
            default=0.0,
        )

    # ---- results ---------------------------------------------------------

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
        report: ValidationReport | None = None,
        record: bool = False,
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
        if record and self.evidence is not None and report is not None:
            result.evidence_id = self.evidence.record_motion(
                command, report, result, operator="operator"
            )
        return result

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
        )

    def _approved_report(self, now: float, duration_s: float) -> ValidationReport:
        return ValidationReport(
            approved=True,
            reason_code=ErrorCode.OK.value,
            violations=[],
            check_ids=["kind", "lease", "armed", "state_fresh", "limits", "rates"],
            duration_s=float(duration_s),
            point_count=1,
            workspace_checked=False,
            table_checked=False,
            max_velocity_rad_s=float(
                self._pose_config().get("max_velocity_rad_s", 0.0)
            ),
            max_acceleration_rad_s2=0.0,
            checked_at=now,
        )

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

    # ---- stop / hold -----------------------------------------------------

    def _hold_pose(self, fallback_mdeg: tuple[int, ...] | None) -> bool:
        """Hold at the measured pose, then the last target, then quick stop."""
        target: tuple[int, ...] | None = None
        try:
            state = self._read_raw(0.2)
            target = self._joint_mdeg(state)
        except MotionRejected:
            target = fallback_mdeg
        if target is not None and self.authority.piper_hold_pose(target):
            return True
        if self.authority.piper_hold():
            return True
        return self.authority.piper_quick_stop()

    def _hold_at_measured(self, fallback_mdeg: tuple[int, ...] | None,
                          hold_s: float = 0.2) -> bool:
        started = time.monotonic()
        held = self._hold_pose(fallback_mdeg)
        if held:
            self.last_stop_latency_ms = (time.monotonic() - started) * 1000.0
        deadline = time.monotonic() + max(0.0, float(hold_s))
        while time.monotonic() < deadline:
            time.sleep(0.05)
            held = self._hold_pose(fallback_mdeg) or held
        return held

    def _terminate(
        self,
        command: MotionCommand,
        now: float,
        *,
        outcome: str,
        code: str,
        message: str,
        state: PiperChannelState | None,
        report: ValidationReport | None,
        latch: ErrorCode | None = None,
        fallback_mdeg: tuple[int, ...] | None = None,
        record: bool = False,
    ) -> MotionResult:
        """End the session, latch (when asked) and hold at the measured pose."""
        if latch is not None:
            self.safety.latch(latch, message)
        self.safety.begin_stop_hold()
        try:
            self._hold_at_measured(fallback_mdeg, hold_s=0.1)
        finally:
            self.safety.end_stop_hold()
        self.safety.end_motion()
        with self._lock:
            self._session = None
        return self._result(
            command,
            now,
            outcome=outcome,
            code=code,
            message=message,
            bus_verified=False,
            state=state,
            report=report,
            record=record,
        )

    # ---- idempotency -----------------------------------------------------

    def _cached(self, command: MotionCommand) -> MotionResult | None:
        cached = self._idempotency.get(command.idempotency_key)
        if cached is None:
            return None
        cached_hash, result = cached
        if cached_hash != command.payload_hash():
            return self._rejected(
                command,
                ErrorCode.IDEMPOTENCY_CONFLICT.value,
                "idempotency key reused with a different payload",
                self._now(),
            )
        return result

    def _remember(self, command: MotionCommand, result: MotionResult) -> None:
        self._idempotency[command.idempotency_key] = (
            command.payload_hash(),
            result,
        )
        while len(self._idempotency) > self.max_idempotency:
            self._idempotency.popitem(last=False)

    # ---- execution -------------------------------------------------------

    def execute(
        self, command: MotionCommand, now: float | None = None
    ) -> MotionResult:
        """Accept one servo setpoint and return without waiting for the arm."""
        now = self._now(now)
        with self._lock:
            cached = self._cached(command)
            if cached is not None:
                return cached
            try:
                self._check_servo(command)
            except MotionRejected as exc:
                return self._rejected(command, exc.code, exc.message, now)

            session = self._session
            if session is not None:
                return self._execute_setpoint(session, command, now)
            return self._execute_first(command, now)

    def _execute_first(
        self, command: MotionCommand, now: float
    ) -> MotionResult:
        try:
            self._rate_limit(command.source, now)
        except MotionRejected as exc:
            return self._rejected(command, exc.code, exc.message, now)

        report = self.authority.validate_arm(command, now)
        if not report.approved:
            message = (
                report.violations[0]
                if report.violations
                else "servo command rejected before the first setpoint"
            )
            return self._rejected(command, report.reason_code, message, now)

        # Enable/CAN are one-time session setup; they still pass the full
        # authority validation, so a lease that died between admission and
        # here cannot reach the bridge.
        try:
            self.authority.piper_enable_joints(command, now)
            self.authority.piper_enter_can_mode(command, self.speed_pct, now)
        except MotionRejected as exc:
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=str(exc),
                state=None,
                report=report,
                latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                record=True,
            )

        try:
            state = self._read_checked()
        except MotionRejected as exc:
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=str(exc),
                state=None,
                report=report,
                latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                record=True,
            )
        self._update_safety(state, self._now())
        if state.status is None or state.status.ctrl_mode not in (
            CTRL_MODE_STANDBY,
            CTRL_MODE_CAN,
        ):
            message = (
                "unexpected ctrl_mode "
                f"{state.status.ctrl_mode if state.status else None}"
            )
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.SAFETY_FAULT.value,
                message=message,
                state=state,
                report=report,
                latch=ErrorCode.SAFETY_FAULT,
                record=True,
            )

        try:
            self.safety.begin_motion()
        except MotionRejected as exc:
            # The arm is already enabled in CAN mode at this point; hold the
            # measured pose rather than leaving an enabled arm without a
            # fresh target.
            return self._terminate(
                command,
                self._now(),
                outcome="ABORTED",
                code=exc.code,
                message=str(exc),
                state=state,
                report=report,
            )
        # Admission succeeded after a reset; a stop event left over from the
        # previous session must not abort this one.
        self._stop_event.clear()

        measured = self._positions_rad(state)
        try:
            target = self._targets_from(measured, command)
        except MotionRejected as exc:
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=str(exc),
                state=state,
                report=report,
                latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                record=True,
            )
        step = self._joint_step(measured, target)
        limit = self._step_limit(float(command.duration_s))
        if step > limit + 1e-9:
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.STEP_LIMIT.value,
                message=(
                    f"servo step {step:.3f} rad exceeds the {limit:.3f} rad tick"
                ),
                state=state,
                report=report,
                latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                record=True,
            )

        target_mdeg = tuple(self._rad_to_mdeg(value) for value in target)
        try:
            self.authority.piper_send_joint_targets(
                command, target_mdeg, self._now()
            )
        except MotionRejected as exc:
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=str(exc),
                state=state,
                report=report,
                latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                record=True,
            )
        if self._stop_event.is_set() or self.safety.current_state().stop_latched:
            return self._terminate(
                command,
                self._now(),
                outcome="ABORTED",
                code=ErrorCode.SAFETY_STOP_LATCHED.value,
                message="software stop",
                state=state,
                report=report,
                fallback_mdeg=target_mdeg,
            )

        self._session = _ServoSession(
            command=command,
            report=report,
            targets_rad=target,
            targets_mdeg=target_mdeg,
            measured=state,
            now=now,
        )
        result = self._result(
            command,
            self._now(),
            outcome="COMPLETED",
            code=ErrorCode.OK.value,
            message="servo session started; first setpoint accepted",
            bus_verified=True,
            state=state,
        )
        self._remember(command, result)
        return result

    def _execute_setpoint(
        self, session: _ServoSession, command: MotionCommand, now: float
    ) -> MotionResult:
        if (
            command.lease_id != session.command.lease_id
            or command.holder != session.command.holder
        ):
            return self._rejected(
                command,
                ErrorCode.LEASE_CONFLICT.value,
                "another servo session owns this arm",
                now,
            )
        if self._stop_event.is_set() or self.safety.current_state().stop_latched:
            return self._terminate(
                command,
                now,
                outcome="ABORTED",
                code=ErrorCode.SAFETY_STOP_LATCHED.value,
                message="software stop",
                state=None,
                report=session.report,
                fallback_mdeg=session.targets_mdeg,
            )
        try:
            self._rate_limit(command.source, now)
        except MotionRejected as exc:
            return self._rejected(command, exc.code, exc.message, now)

        try:
            target = self._targets_from(session.targets_rad, command)
        except MotionRejected as exc:
            return self._rejected(command, exc.code, exc.message, now)
        step = self._joint_step(session.targets_rad, target)
        limit = self._step_limit(float(command.duration_s))
        if step > limit + 1e-9:
            return self._rejected(
                command,
                ErrorCode.STEP_LIMIT.value,
                f"servo step {step:.3f} rad exceeds the {limit:.3f} rad tick",
                now,
            )

        target_mdeg = tuple(self._rad_to_mdeg(value) for value in target)
        try:
            self.authority.piper_send_joint_targets(command, target_mdeg, now)
        except MotionRejected as exc:
            if self.safety.current_state().stop_latched:
                return self._terminate(
                    command,
                    self._now(),
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message=str(exc),
                    state=None,
                    report=session.report,
                    fallback_mdeg=session.targets_mdeg,
                )
            return self._terminate(
                command,
                self._now(),
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=str(exc),
                state=None,
                report=session.report,
                latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                fallback_mdeg=session.targets_mdeg,
                record=True,
            )

        session.targets_rad = target
        session.targets_mdeg = target_mdeg
        session.last_setpoint_at = now
        result = self._result(
            command,
            self._now(),
            outcome="COMPLETED",
            code=ErrorCode.OK.value,
            message="servo setpoint accepted; tick owns feedback",
            bus_verified=False,
            state=None,
        )
        self._remember(command, result)
        return result

    # ---- tick ------------------------------------------------------------

    def tick(self, now: float | None = None) -> None:
        """Read the bus once and terminate the session on any abnormal state."""
        with self._lock:
            session = self._session
            if session is None:
                return
            now = self._now(now)

            if self._stop_event.is_set() or self.safety.current_state().stop_latched:
                self._terminate(
                    session.command,
                    now,
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message="software stop",
                    state=None,
                    report=session.report,
                    fallback_mdeg=session.targets_mdeg,
                )
                return

            try:
                state = self._read_raw()
            except MotionRejected as exc:
                self._terminate(
                    session.command,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=str(exc),
                    state=None,
                    report=session.report,
                    latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                    fallback_mdeg=session.targets_mdeg,
                    record=True,
                )
                return
            self._update_safety(state, now)
            current = self.safety.current_state()
            if current.stop_latched:
                # update_state can latch STATE_STALE for a stale measurement;
                # that is a terminal servo condition even when the status and
                # lease still look usable.
                stopped = self._stop_event.is_set()
                last_violation = (
                    current.violations[-1] if current.violations else "safety latch"
                )
                self._terminate(
                    session.command,
                    now,
                    outcome="ABORTED" if stopped else "UNKNOWN",
                    code=(
                        ErrorCode.SAFETY_STOP_LATCHED.value
                        if stopped
                        else ErrorCode.MOTION_OUTCOME_UNKNOWN.value
                    ),
                    message=(
                        "software stop"
                        if stopped
                        else f"safety latched during the servo tick: {last_violation}"
                    ),
                    state=state,
                    report=session.report,
                    latch=None if stopped else ErrorCode.MOTION_OUTCOME_UNKNOWN,
                    fallback_mdeg=session.targets_mdeg,
                    record=not stopped,
                )
                return

            status = state.status
            if status is not None and status.is_fault:
                message = (
                    supplementary_stop_message(status)
                    if supplementary_stop_active(status)
                    else f"PiPER fault {status.arm_status_name} "
                    f"err_code=0x{status.err_code:04X}"
                )
                self._terminate(
                    session.command,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.SAFETY_FAULT.value,
                    message=message,
                    state=state,
                    report=session.report,
                    latch=ErrorCode.SAFETY_FAULT,
                    fallback_mdeg=session.targets_mdeg,
                    record=True,
                )
                return
            if status is None or status.ctrl_mode not in (
                CTRL_MODE_STANDBY,
                CTRL_MODE_CAN,
            ):
                self._terminate(
                    session.command,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.SAFETY_FAULT.value,
                    message=(
                        "unexpected ctrl_mode "
                        f"{status.ctrl_mode if status else None}"
                    ),
                    state=state,
                    report=session.report,
                    latch=ErrorCode.SAFETY_FAULT,
                    fallback_mdeg=session.targets_mdeg,
                    record=True,
                )
                return

            lease = self.authority.authority.check(
                session.command.lease_id,
                "arm",
                now,
                holder=session.command.holder or None,
                touch=False,
            )
            if not lease.ok:
                self._terminate(
                    session.command,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=f"servo lease lost: {lease.message or lease.code}",
                    state=state,
                    report=session.report,
                    latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                    fallback_mdeg=session.targets_mdeg,
                    record=True,
                )
                return

            if now - session.last_setpoint_at > self.setpoint_timeout_s:
                self._terminate(
                    session.command,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=(
                        "servo setpoint timeout: "
                        f"{now - session.last_setpoint_at:.3f} s"
                    ),
                    state=state,
                    report=session.report,
                    latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                    fallback_mdeg=session.targets_mdeg,
                    record=True,
                )
                return

            measured = self._positions_rad(state)
            deviation = self._joint_step(session.targets_rad, measured)
            if deviation > self.max_deviation_rad + 1e-9:
                self._terminate(
                    session.command,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=(
                        f"servo deviation {deviation:.3f} rad exceeds "
                        f"{self.max_deviation_rad:.3f} rad"
                    ),
                    state=state,
                    report=session.report,
                    latch=ErrorCode.MOTION_OUTCOME_UNKNOWN,
                    fallback_mdeg=session.targets_mdeg,
                    record=True,
                )

    # ---- gateway surface -------------------------------------------------

    @property
    def active(self) -> bool:
        return self._session is not None

    def validate(self, command: MotionCommand, now: float | None = None):
        """Validate a first setpoint; an active stream is gated per setpoint."""
        now = self._now(now)
        try:
            self._check_servo(command)
        except MotionRejected as exc:
            return self._rejected_report(now, exc.code, exc.message)
        if self._session is None:
            return self.authority.validate_arm(command, now)
        if (
            command.lease_id != self._session.command.lease_id
            or command.holder != self._session.command.holder
        ):
            return self._rejected_report(
                now,
                ErrorCode.LEASE_CONFLICT.value,
                "another servo session owns this arm",
            )
        state = self.safety.current_state()
        if state.stop_latched:
            return self._rejected_report(
                now,
                ErrorCode.SAFETY_STOP_LATCHED.value,
                "safety stop is latched",
            )
        if state.state != "MOTION_ACTIVE":
            return self._rejected_report(
                now,
                ErrorCode.SYSTEM_DISARMED.value,
                "servo motion is not active",
            )
        lease = self.authority.authority.check(
            command.lease_id,
            "arm",
            now,
            holder=command.holder or None,
            touch=False,
        )
        if not lease.ok:
            return self._rejected_report(
                now,
                lease.code,
                lease.message or "servo lease is not valid",
            )
        try:
            target = self._targets_from(self._session.targets_rad, command)
        except MotionRejected as exc:
            return self._rejected_report(now, exc.code, exc.message)
        step = self._joint_step(self._session.targets_rad, target)
        limit = self._step_limit(float(command.duration_s))
        if step > limit + 1e-9:
            return self._rejected_report(
                now,
                ErrorCode.STEP_LIMIT.value,
                f"servo step {step:.3f} rad exceeds the {limit:.3f} rad tick",
            )
        return self._approved_report(now, float(command.duration_s))

    def request_stop(self) -> bool:
        """Abort the session and hold; the caller latches the safety stop."""
        self._stop_event.set()
        with self._lock:
            fallback = (
                self._session.targets_mdeg if self._session is not None else None
            )
        return self._hold_at_measured(fallback, hold_s=0.2)

    def stop(
        self, operator_id: str, reason: str, now: float | None = None
    ) -> StopResult:
        """Operator stop for an active servo stream.

        The stop latches safety, sends a measured-pose hold and ends the
        session.  It does not send the vendor ``0x150 emergency_stop`` in the
        normal path: on this firmware that can let the unbraked arm sag.
        """
        if not operator_id.strip():
            raise MotionRejected(
                ErrorCode.INVALID_COMMAND, "operator_id is required"
            )
        requested_at = self._now(now)
        self._stop_event.set()
        with self._lock:
            fallback = (
                self._session.targets_mdeg if self._session is not None else None
            )
        self.safety.begin_stop_hold()
        try:
            self.safety.latch(
                ErrorCode.SAFETY_STOP_LATCHED,
                f"software stop by {operator_id}: {reason}",
            )
            held = self._hold_at_measured(fallback, hold_s=0.3)
        finally:
            self.safety.end_stop_hold()
        self.safety.end_motion()
        with self._lock:
            self._session = None
        message = (
            "measured pose hold sent"
            if held
            else "feedback unavailable; vendor quick stop fallback"
        )
        return StopResult(
            accepted=True,
            safety=self.safety.current_state(),
            message=message,
            requested_at=requested_at,
            confirmation="request_accepted",
            physical_stop="unverified",
        )


class PiperDispatcher:
    """Route ``SERVO`` to the streaming executor and the rest as before.

    It implements the executor surface ``GatewayApp`` consumes, so ``PiperStack``
    can keep a single ``arbiter``.  It also serializes the two executors: while
    a servo session is active a trajectory/step/gripper command is rejected
    ``MOTION_BUSY`` (and the reverse), because both would otherwise write the
    same arm under the same safety state.
    """

    def __init__(
        self,
        trajectory: PiperTrajectoryExecutor,
        servo: PiperServoExecutor,
    ) -> None:
        self.trajectory = trajectory
        self.servo = servo

    @property
    def active(self) -> bool:
        return self.servo.active or self.trajectory.active

    @property
    def servo_active(self) -> bool:
        return self.servo.active

    @property
    def last_stop_latency_ms(self) -> float | None:
        if self.servo.active:
            return self.servo.last_stop_latency_ms
        return self.trajectory.last_stop_latency_ms

    def _busy(self, command: MotionCommand, now: float | None) -> MotionResult:
        now = self.servo.clock.now() if now is None else float(now)
        state = self.servo.safety.current_state()
        last = self.servo.safety.last_state
        return MotionResult(
            intent_id=command.intent_id,
            outcome="REJECTED",
            reason_code=ErrorCode.MOTION_BUSY.value,
            message="another motion (servo or trajectory) is active",
            safety=state,
            measured_positions=list(last.positions) if last is not None else [],
            bus_verified=False,
            calibration_invalidated=False,
            completed_at=now,
        )

    def execute(
        self, command: MotionCommand, now: float | None = None
    ) -> MotionResult:
        if command.kind == SERVO_KIND:
            if self.trajectory.active:
                return self._busy(command, now)
            return self.servo.execute(command, now)
        if self.servo.active:
            return self._busy(command, now)
        return self.trajectory.execute(command, now)

    def validate(self, command: MotionCommand, now: float | None = None):
        if command.kind == SERVO_KIND:
            return self.servo.validate(command, now)
        return self.trajectory.validate(command, now)

    def tick(self, now: float | None = None) -> None:
        self.servo.tick(now)

    def stop(
        self, operator_id: str, reason: str, now: float | None = None
    ) -> StopResult:
        if self.servo.active:
            return self.servo.stop(operator_id, reason, now)
        return self.trajectory.stop(operator_id, reason, now)

    def request_stop(self) -> bool:
        if self.servo.active:
            return self.servo.request_stop()
        return self.trajectory.request_stop()

"""Motion arbiter and mock executor."""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass
import threading
import time
from typing import Sequence

from .authority import LeaseManager
from .config import RobotProfile
from .durable_ledger import DurableCommandLedger, LedgerUnavailable
from .errors import BusReadFailed, ErrorCode, MotionRejected
from .evidence import EvidenceStore
from .guard import PublisherGuard
from .idempotency import IdempotencyCache
from .mock_hardware import MockHardwareBridge
from .models import (
    ContractVersion,
    MotionCommand,
    MotionResult,
    StopKind,
    StopResult,
    ValidationReport,
)
from .safety import SafetySupervisor
from .streaming_session import PlanSegment, StreamingOutcome, StreamingSession
from .timebase import Clock


@dataclass
class ActiveMotion:
    command: MotionCommand
    report: ValidationReport
    started_at: float
    terminal: MotionResult | None = None
    payload_hash: str = ""
    idempotency_key: str = ""
    streaming: StreamingSession | None = None
    # Why the active session was asked to hold. Kept so a streaming ABORTED
    # terminal reports the real reason (generation stale vs revoked) instead of
    # collapsing every lease loss into LEASE_REVOKED.
    abort_code: str = ""


class MotionArbiter:
    def __init__(
        self,
        profile: RobotProfile,
        contract: ContractVersion,
        clock: Clock,
        safety: SafetySupervisor,
        authority: LeaseManager,
        hardware: MockHardwareBridge,
        guard: PublisherGuard,
        evidence: EvidenceStore | None = None,
        max_commands_per_second: int = 20,
        ledger: "DurableCommandLedger | None" = None,
    ) -> None:
        self.profile = profile
        self.contract = contract
        self.clock = clock
        self.safety = safety
        self.authority = authority
        self.hardware = hardware
        self.guard = guard
        # RSH-06: optional durable ledger. When present, dispatch is refused if
        # the ledger cannot record it, and a prior OUTCOME_UNKNOWN entry blocks
        # a blind retry across restarts.
        self._ledger = ledger
        if self._ledger is not None:
            self._ledger.recover_orphans()
        self.evidence = evidence or EvidenceStore(clock)
        self.max_commands_per_second = max(1, int(max_commands_per_second))
        self._lock = threading.RLock()
        self._active: ActiveMotion | None = None
        self._idempotency = IdempotencyCache()
        self.evidence_failures: list[dict[str, str]] = []
        self._rates: dict[str, deque[float]] = defaultdict(deque)

    # ---- helpers ----

    @staticmethod
    def scope_for_kind(kind: str) -> str:
        if kind == "GRIPPER":
            return "gripper"
        if kind == "BASE_PULSE":
            return "base"
        return "arm"

    def _now(self, now: float | None) -> float:
        return self.clock.now() if now is None else now

    def _state_positions(self, now: float) -> list[float]:
        try:
            return list(self.hardware.state(now).positions)
        except Exception:  # noqa: BLE001 - terminal evidence must still complete
            return []

    def _rate_limit(self, source: str, now: float) -> None:
        window = self._rates[source]
        while window and now - window[0] > 1.0:
            window.popleft()
        if len(window) >= self.max_commands_per_second:
            raise MotionRejected(ErrorCode.RATE_LIMITED, "command rate limit exceeded")
        window.append(now)

    def _admit_locked(
        self,
        command: MotionCommand,
        now: float,
        idempotency_key: str,
        payload_hash: str,
    ) -> tuple[ValidationReport | None, MotionResult | None]:
        """Admit a new motion while holding ``_lock``.

        Returns ``(report, None)`` when admitted, or ``(None, result)`` when the
        request is rejected/terminal. Every rejection before a protected write
        cancels the idempotency entry.
        """
        if self._ledger is not None and idempotency_key:
            # Read-only early duplicate check. The dispatch record is written
            # only in `_ledger_dispatch`, immediately before the protected
            # write, so a validation/lease rejection cannot poison the key.
            try:
                decision = self._ledger.probe(idempotency_key, payload_hash)
            except LedgerUnavailable as exc:
                return None, self._rejected(
                    command,
                    ErrorCode.EVIDENCE_WRITE_FAILED.value,
                    f"command ledger unavailable; refusing motion: {exc}",
                    now,
                )
            if decision == "conflict":
                return None, self._rejected(
                    command,
                    ErrorCode.IDEMPOTENCY_CONFLICT.value,
                    "durable ledger: idempotency key reused with a different payload",
                    now,
                )
            if decision == "outcome_unknown":
                return None, self._rejected(
                    command,
                    ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    "durable ledger: a prior dispatch has an unknown outcome; "
                    "refusing blind re-execution",
                    now,
                )
            if decision in ("terminal", "in_progress"):
                return None, self._rejected(
                    command,
                    ErrorCode.MOTION_BUSY.value,
                    f"durable ledger: duplicate command is {decision}",
                    now,
                )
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
        try:
            self._rate_limit(command.source, now)
        except MotionRejected as exc:
            self._idempotency.cancel(idempotency_key, payload_hash)
            return None, self._rejected(command, exc.code, exc.message, now)
        try:
            report = self.validate(command, now)
        except Exception:
            self._idempotency.cancel(idempotency_key, payload_hash)
            raise
        if not report.approved:
            self._idempotency.cancel(idempotency_key, payload_hash)
            return None, self._rejected(
                command,
                report.reason_code,
                report.violations[0] if report.violations else "validation failed",
                now,
            )
        try:
            self.safety.begin_motion()
        except MotionRejected as exc:
            self._idempotency.cancel(idempotency_key, payload_hash)
            return None, self._rejected(command, exc.code, exc.message, now)
        return report, None

    def _rejected(self, command: MotionCommand, code: str, message: str, now: float) -> MotionResult:
        state = self.hardware.state(now)
        return MotionResult(
            intent_id=command.intent_id,
            outcome="REJECTED",
            reason_code=code,
            message=message,
            safety=self.safety.current_state(),
            measured_positions=list(state.positions),
            bus_verified=False,
            calibration_invalidated=False,
            completed_at=now,
        )

    def _complete_once(
        self,
        active: ActiveMotion,
        now: float,
        *,
        outcome: str,
        code: str,
        message: str,
        bus_verified: bool,
        calibration_invalidated: bool,
        measured_positions: list[float],
    ) -> MotionResult:
        """Write the terminal result exactly once; the first caller wins."""

        with self._lock:
            if active.terminal is not None:
                return active.terminal
            result = MotionResult(
                intent_id=active.command.intent_id,
                outcome=outcome,
                reason_code=code,
                message=message,
                safety=self.safety.current_state(),
                measured_positions=list(measured_positions),
                bus_verified=bus_verified,
                calibration_invalidated=calibration_invalidated,
                completed_at=now,
            )
            active.terminal = result
            self._idempotency.complete(
                active.idempotency_key or active.command.idempotency_key,
                active.payload_hash or active.command.payload_hash(),
                result,
            )
            ledger_key = active.idempotency_key or active.command.idempotency_key
            if (
                self._ledger is not None
                and ledger_key
                and self._ledger.is_in_flight(ledger_key)
            ):
                try:
                    self._ledger.complete(ledger_key, outcome)
                except LedgerUnavailable as exc:
                    # The motion already happened; the durable record failed.
                    # Surface it as an evidence failure, never as a clean stop.
                    self.evidence_failures.append(
                        {"stage": "durable_ledger", "error": str(exc)}
                    )
        self._record_motion_evidence(active, result)
        return result

    def _record_motion_evidence(
        self, active: ActiveMotion, result: MotionResult
    ) -> None:
        try:
            result.evidence_id = self.evidence.record_motion(
                active.command, active.report, result
            )
        except Exception as exc:  # noqa: BLE001 - evidence must not mask result
            self.evidence_failures.append(
                {
                    "intent_id": active.command.intent_id,
                    "outcome": result.outcome,
                    "error": str(exc),
                }
            )
            try:
                self.evidence.record_event(
                    "evidence_write_failed",
                    intent_id=active.command.intent_id,
                    outcome=result.outcome,
                    error=str(exc),
                )
            except Exception:  # noqa: BLE001 - best-effort observability
                pass

    def _clear_active(self, active: ActiveMotion) -> None:
        with self._lock:
            if self._active is active:
                self._active = None

    def _complete_streaming(
        self,
        active: ActiveMotion,
        outcome: StreamingOutcome,
        now: float,
    ) -> MotionResult:
        """Write the one terminal for a streaming plan from the session outcome."""
        session = active.streaming
        state = self.hardware.state(now)
        measured = list(state.positions)
        bus_verified = False
        if session is not None and session.last_report is not None:
            report = session.last_report
            if report.measured_q:
                values = [float(value) for value in report.measured_q]
                if len(values) == len(active.command.joint_names):
                    # A streaming executor reports only the active chain. Merge
                    # it back by joint name so the evidence keeps the full
                    # robot state (AR5 is two 7-joint chains).
                    positions = {
                        name: index for index, name in enumerate(state.joint_names)
                    }
                    for name, value in zip(active.command.joint_names, values):
                        if name in positions:
                            measured[positions[name]] = value
                elif len(values) == len(measured):
                    measured = values
                # Any other width is not safely alignable: keep the full
                # measured state rather than fabricate a mapping.
            bus_verified = int(report.measured_quality) > 0

        if outcome is StreamingOutcome.COMPLETED:
            self.safety.end_motion()
            result = self._complete_once(
                active,
                now,
                outcome="COMPLETED",
                code=ErrorCode.OK.value,
                message="streaming plan completed",
                bus_verified=bus_verified,
                calibration_invalidated=False,
                measured_positions=measured,
            )
        elif outcome is StreamingOutcome.ABORTED:
            code = active.abort_code or (
                ErrorCode.LEASE_REVOKED.value
                if session is not None and session.hold_reason == "LEASE"
                else ErrorCode.SAFETY_STOP_LATCHED.value
            )
            result = self._complete_once(
                active,
                now,
                outcome="ABORTED",
                code=code,
                message="streaming plan aborted",
                bus_verified=False,
                calibration_invalidated=False,
                measured_positions=measured,
            )
        else:
            message = "streaming session fault or unknown outcome"
            self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, message)
            result = self._complete_once(
                active,
                now,
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=message,
                bus_verified=False,
                calibration_invalidated=False,
                measured_positions=measured,
            )
        self._clear_active(active)
        return result

    # ---- validation ----

    def validate(self, command: MotionCommand, now: float | None = None) -> ValidationReport:
        now = self._now(now)
        guard = self.guard.enforce(self.safety, self.hardware.publishers)
        lease = self.authority.check(
            command.lease_id,
            self.scope_for_kind(command.kind),
            now,
            holder=command.holder or None,
            touch=True,
        )
        if not guard.ok:
            return self.safety.validate(command, False, ErrorCode.SAFETY_FAULT.value, now)
        return self.safety.validate(command, lease.ok, lease.code, now)

    # ---- execution ----

    def _ledger_dispatch(
        self,
        command: MotionCommand,
        idempotency_key: str,
        payload_hash: str,
        now: float,
    ) -> MotionResult | None:
        """Record the dispatch durably, or return a rejection.

        Called immediately before the protected write. A rejection here means
        *do not dispatch*; the caller must not mark the ledger terminal, because
        the existing entry may belong to another in-flight dispatch.
        """
        if self._ledger is None or not idempotency_key:
            return None
        try:
            decision = self._ledger.begin_dispatch(
                idempotency_key, payload_hash, client_scope=command.source
            )
        except LedgerUnavailable as exc:
            return self._rejected(
                command,
                ErrorCode.EVIDENCE_WRITE_FAILED.value,
                f"command ledger unavailable; not dispatched: {exc}",
                now,
            )
        if decision == "dispatched":
            return None
        if decision == "conflict":
            return self._rejected(
                command,
                ErrorCode.IDEMPOTENCY_CONFLICT.value,
                "durable ledger: idempotency key reused with a different payload",
                now,
            )
        if decision == "outcome_unknown":
            return self._rejected(
                command,
                ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                "durable ledger: a prior dispatch has an unknown outcome; "
                "refusing blind re-execution",
                now,
            )
        return self._rejected(
            command,
            ErrorCode.MOTION_BUSY.value,
            f"durable ledger: duplicate command is {decision}",
            now,
        )

    def start(self, command: MotionCommand, now: float | None = None) -> MotionResult | None:
        """Start a motion. Returns a terminal result, or None if active.

        State transitions are serialized. ``publish`` is inside the lock so a
        concurrent stop either completes before the command is issued (and the
        command is not published) or runs its hold after the command write.
        """
        now = self._now(now)
        payload_hash = command.payload_hash()
        idempotency_key = command.idempotency_key
        with self._lock:
            report, rejected = self._admit_locked(
                command, now, idempotency_key, payload_hash
            )
            if rejected is not None:
                return rejected
            active = ActiveMotion(command=command, report=report, started_at=now, payload_hash=payload_hash, idempotency_key=idempotency_key)
            self._active = active
            if self.safety.stop_latched:
                result = self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message="stop latched before publish",
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            try:
                rejected = self._ledger_dispatch(
                    command, idempotency_key, payload_hash, now
                )
                if rejected is not None:
                    # The ledger refused the dispatch. Do not write a terminal
                    # ledger state here: an in-flight entry may belong to
                    # another dispatch. Only undo the local admission.
                    self._idempotency.cancel(idempotency_key, payload_hash)
                    self._clear_active(active)
                    return rejected
                self.hardware.publish(command, now)
            except BusReadFailed as exc:
                self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, str(exc))
                result = self._complete_once(
                    active,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=str(exc),
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            except Exception as exc:
                # The publish may have reached the device; keep a terminal
                # UNKNOWN, never cancel back to Absent.
                self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, str(exc))
                try:
                    positions = list(self._state_positions(now))
                except Exception:
                    positions = []
                try:
                    result = self._complete_once(
                        active,
                        now,
                        outcome="UNKNOWN",
                        code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                        message=f"unhandled publish error: {exc}",
                        bus_verified=False,
                        calibration_invalidated=False,
                        measured_positions=positions,
                    )
                except Exception:
                    result = MotionResult(
                        intent_id=command.intent_id,
                        outcome="UNKNOWN",
                        reason_code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                        message=f"unhandled publish error: {exc}",
                        safety=self.safety.current_state(),
                        measured_positions=positions,
                        bus_verified=False,
                        calibration_invalidated=False,
                        completed_at=now,
                    )
                    self._idempotency.complete(
                        idempotency_key, payload_hash, result
                    )
                self._clear_active(active)
                return result
        return None

    def start_streaming(
        self,
        command: MotionCommand,
        session: StreamingSession,
        segments: Sequence[PlanSegment],
        start_time_ns: int,
        now: float | None = None,
    ) -> MotionResult | None:
        """Admit a timed plan and hand it to the C++ executor.

        The arbiter keeps the lease/latch/validation and the single terminal
        writer; the session owns plan epochs, hold requests and their acks. No
        hardware publish happens on this path.
        """
        now = self._now(now)
        payload_hash = command.payload_hash()
        idempotency_key = command.idempotency_key
        with self._lock:
            report, rejected = self._admit_locked(
                command, now, idempotency_key, payload_hash
            )
            if rejected is not None:
                return rejected

            active = ActiveMotion(
                command=command,
                report=report,
                started_at=now,
                payload_hash=payload_hash,
                idempotency_key=idempotency_key,
                streaming=session,
            )
            self._active = active
            if self.safety.stop_latched:
                result = self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message="stop latched before streaming plan",
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            try:
                rejected = self._ledger_dispatch(
                    command, idempotency_key, payload_hash, now
                )
                if rejected is not None:
                    self._idempotency.cancel(idempotency_key, payload_hash)
                    self._clear_active(active)
                    return rejected
                session.plan(segments, start_time_ns)
            except Exception as exc:
                self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, str(exc))
                result = self._complete_once(
                    active,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=str(exc),
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
        return None

    def stream(self, command: MotionCommand, now: float | None = None) -> MotionResult | None:
        """Publish one more frame into an active multi-joint stream.

        The session is opened by ``start`` (which publishes the first frame) and
        closed by ``finish``/``stop``. Every frame re-validates the lease,
        stop latch, limits and rate; a rejected frame aborts the stream and
        returns its terminal result. Returns None when the frame was published.
        """
        now = self._now(now)
        with self._lock:
            active = self._active
            if active is None:
                return self._rejected(
                    command,
                    ErrorCode.MOTION_BUSY.value,
                    "no active stream",
                    now,
                )
            if active.terminal is not None:
                return active.terminal
            try:
                self._rate_limit(command.source, now)
            except MotionRejected as exc:
                # A dropped frame is terminal for the stream. Returning a soft
                # REJECTED here would leave the active motion alive and let
                # finish() report COMPLETED after a gap in the command sequence.
                result = self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=exc.code,
                    message=exc.message,
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            report = self.validate(command, now)
            if not report.approved:
                message = (
                    report.violations[0] if report.violations else "stream frame rejected"
                )
                if report.reason_code in {
                    ErrorCode.NO_LEASE.value,
                    ErrorCode.LEASE_REVOKED.value,
                    ErrorCode.LEASE_EXPIRED.value,
                }:
                    self.safety.latch(report.reason_code, message)
                result = self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=report.reason_code,
                    message=message,
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            if self.safety.stop_latched:
                result = self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message="stop latched during stream",
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            try:
                self.hardware.publish(command, now)
            except BusReadFailed as exc:
                self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, str(exc))
                result = self._complete_once(
                    active,
                    now,
                    outcome="UNKNOWN",
                    code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                    message=str(exc),
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
                self._clear_active(active)
                return result
            active.command = command
            active.report = report
            return None

    def finish(self, now: float | None = None) -> MotionResult | None:
        now = self._now(now)
        with self._lock:
            active = self._active
        if active is None:
            return None
        if active.streaming is not None:
            return None
        command = active.command
        if command.kind == "BASE_PULSE":
            self.hardware.zero_base(now)
            if self.safety.stop_latched:
                result = self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message="stop latched during base pulse",
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
            else:
                self.safety.end_motion()
                result = self._complete_once(
                    active,
                    now,
                    outcome="COMPLETED",
                    code=ErrorCode.OK.value,
                    message="base pulse completed (open loop)",
                    bus_verified=False,
                    calibration_invalidated=True,
                    measured_positions=self._state_positions(now),
                )
            self._clear_active(active)
            return result
        try:
            measured = self.hardware.bus_read(now)
        except BusReadFailed as exc:
            self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, str(exc))
            result = self._complete_once(
                active,
                now,
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=str(exc),
                bus_verified=False,
                calibration_invalidated=False,
                measured_positions=self._state_positions(now),
            )
            self._clear_active(active)
            return result
        lease = self.authority.check(
            command.lease_id,
            self.scope_for_kind(command.kind),
            now,
            holder=command.holder or None,
        )
        if not lease.ok:
            message = lease.message or "lease lost during motion"
            self.safety.latch(lease.code, message)
            self.hardware.hold(now)
            self.hardware.zero_base(now)
            result = self._complete_once(
                active,
                now,
                outcome="ABORTED",
                code=lease.code,
                message=message,
                bus_verified=False,
                calibration_invalidated=False,
                measured_positions=measured.positions,
            )
        elif self.safety.stop_latched:
            result = self._complete_once(
                active,
                now,
                outcome="ABORTED",
                code=ErrorCode.SAFETY_STOP_LATCHED.value,
                message="motion aborted by software stop",
                bus_verified=False,
                calibration_invalidated=False,
                measured_positions=measured.positions,
            )
        else:
            self.safety.end_motion()
            result = self._complete_once(
                active,
                now,
                outcome="COMPLETED",
                code=ErrorCode.OK.value,
                message="motion completed with bus verification",
                bus_verified=True,
                calibration_invalidated=False,
                measured_positions=measured.positions,
            )
        self._clear_active(active)
        return result

    def execute(self, command: MotionCommand, now: float | None = None) -> MotionResult:
        started = self.start(command, now)
        if started is not None:
            return started
        result = self.finish(now)
        assert result is not None
        return result

    # ---- lifecycle ----

    def _drain_terminal_streaming(
        self, active: ActiveMotion, now: float
    ) -> None:
        """Release a terminal streaming active once the session is terminal.

        The idempotency terminal only records the logical outcome. If the
        session is still stopping (hold requested, ack pending) or still has no
        terminal, the active motion stays in place so a new request cannot be
        admitted while the physical executor may still be moving.
        """
        session = active.streaming
        if session is None:
            return
        try:
            outcome = session.terminal
            if outcome is None:
                if not session.stopping:
                    return
                outcome = session.poll()
        except Exception:  # noqa: BLE001 - keep active for the next tick
            return
        if outcome is not None:
            self._complete_streaming(active, outcome, now)

    def _fail_active(
        self, active: ActiveMotion, now: float, exc: Exception
    ) -> MotionResult:
        """Terminalize an active motion after an unexpected lifecycle error."""
        try:
            self.safety.latch(ErrorCode.MOTION_OUTCOME_UNKNOWN, str(exc))
        except Exception:  # noqa: BLE001 - best-effort safety observation
            pass
        try:
            return self._complete_once(
                active,
                now,
                outcome="UNKNOWN",
                code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=f"unhandled lifecycle error: {exc}",
                bus_verified=False,
                calibration_invalidated=False,
                measured_positions=self._state_positions(now),
            )
        except Exception:
            result = MotionResult(
                intent_id=active.command.intent_id,
                outcome="UNKNOWN",
                reason_code=ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
                message=f"unhandled lifecycle error: {exc}",
                safety=self.safety.current_state(),
                measured_positions=[],
                bus_verified=False,
                calibration_invalidated=False,
                completed_at=now,
            )
            self._idempotency.complete(
                active.idempotency_key or active.command.idempotency_key,
                active.payload_hash or active.command.payload_hash(),
                result,
            )
            active.terminal = result
            return result

    def _tick_streaming(
        self, active: ActiveMotion, now: float
    ) -> list[MotionResult]:
        session = active.streaming
        assert session is not None
        try:
            outcome = session.poll()
        except Exception as exc:
            self._fail_active(active, now, exc)
            # Keep using the approved streaming hold path: the cache terminal
            # must not skip the physical stop request.
            try:
                if not session.stopping:
                    session.hold("SAFETY")
            except Exception:  # noqa: BLE001 - operator stop remains available
                pass
            raise
        if outcome is not None:
            return [self._complete_streaming(active, outcome, now)]
        if self.safety.stop_latched:
            # A latched stop is the primary reason; it also invalidated the
            # lease generation, but the operator-facing cause is the stop.
            if not session.stopping:
                session.hold("SAFETY")
            return []
        lease = self.authority.check(
            active.command.lease_id,
            self.scope_for_kind(active.command.kind),
            now,
            holder=active.command.holder or None,
        )
        if not lease.ok:
            message = lease.message or "lease expired or revoked"
            self.safety.latch(lease.code, message)
            active.abort_code = lease.code
            if not session.stopping:
                session.hold("LEASE")
        return []

    def tick(self, now: float | None = None) -> list[MotionResult]:
        now = self._now(now)
        self.authority.expire(now)
        try:
            self.hardware.tick(now)
        except Exception as exc:
            with self._lock:
                active = self._active
                if active is not None and active.terminal is None:
                    self._fail_active(active, now, exc)
            raise
        self.safety.tick(now)
        with self._lock:
            active = self._active
            if active is None:
                return []
            if active.terminal is not None:
                # A terminal cache/safety result does not prove the physical
                # executor stopped. A streaming active is only released after
                # the session reaches its own terminal (hold ack or timeout).
                self._drain_terminal_streaming(active, now)
                return []
        if active.streaming is not None:
            return self._tick_streaming(active, now)
        lease = self.authority.check(
            active.command.lease_id,
            self.scope_for_kind(active.command.kind),
            now,
            holder=active.command.holder or None,
        )
        if not lease.ok:
            message = lease.message or "lease expired or revoked"
            self.safety.latch(lease.code, message)
            self.hardware.hold(now)
            self.hardware.zero_base(now)
            return [
                self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=lease.code,
                    message=message,
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
            ]
        if self.safety.stop_latched:
            self.hardware.hold(now)
            self.hardware.zero_base(now)
            return [
                self._complete_once(
                    active,
                    now,
                    outcome="ABORTED",
                    code=ErrorCode.SAFETY_STOP_LATCHED.value,
                    message="safety stop latched during motion",
                    bus_verified=False,
                    calibration_invalidated=False,
                    measured_positions=self._state_positions(now),
                )
            ]
        return []

    def stop(
        self,
        operator_id: str,
        reason: str,
        now: float | None = None,
        stop_kind: StopKind | str = StopKind.CONTROLLED,
    ) -> StopResult:
        now = self._now(now)
        if not operator_id.strip():
            raise MotionRejected(ErrorCode.INVALID_COMMAND, "operator_id is required")
        kind = (
            stop_kind
            if isinstance(stop_kind, StopKind)
            else StopKind(str(stop_kind).upper())
        )
        with self._lock:
            # Latch and hold inside the session lock: a concurrent start either
            # sees the latch and does not publish, or publishes first and this
            # hold runs after the command write.
            self.safety.latch(
                ErrorCode.SAFETY_STOP_LATCHED,
                f"software stop by {operator_id}: {reason}",
                stop_kind=kind,
            )
            active = self._active
            aborted = False
            if active is not None and active.streaming is not None:
                # The C++ executor owns the hold ack; tick() writes the terminal
                # once the session reports ABORTED (or UNKNOWN after the timeout).
                if not active.streaming.stopping:
                    active.streaming.hold("SAFETY")
            else:
                self.hardware.hold(now)
                self.hardware.zero_base(now)
                if active is not None and active.terminal is None:
                    # The first terminal wins. A concurrent finish() sees it and
                    # returns it instead of writing COMPLETED.
                    terminal = self._complete_once(
                        active,
                        now,
                        outcome="ABORTED",
                        code=ErrorCode.SAFETY_STOP_LATCHED.value,
                        message="motion aborted by software stop",
                        bus_verified=False,
                        calibration_invalidated=False,
                        measured_positions=self._state_positions(now),
                    )
                    aborted = terminal.outcome == "ABORTED"
        return StopResult(
            accepted=True,
            safety=self.safety.current_state(),
            message="software stop requested; not an emergency stop"
            if kind is StopKind.CONTROLLED
            else f"{kind.value.lower()} stop requested",
            requested_at=now,
            # S2 is only claimed when this stop completed an active session as
            # ABORTED after the mock hold/zero calls returned.
            confirmation="backend_confirmed" if aborted else "request_accepted",
            stop_kind=kind.value,
        )

    def shutdown(
        self,
        operator_id: str = "jcheng-gateway",
        reason: str = "gateway shutdown",
        now: float | None = None,
    ) -> dict[str, object]:
        """Bounded graceful shutdown: stop active motion, then revoke authority.

        RSH-04: a gateway shutdown must not leave an in-flight motion running
        and must not leave the previous authority generation valid. A software
        stop is requested while the authority/safety context is still live;
        only then is the system disarmed (which bumps the safety generation and
        invalidates every lease issued before shutdown).

        The reported stop outcome is *software* only. ``physical_stop`` stays
        ``unverified`` because no offline path can confirm the robot stopped.
        """
        with self._lock:
            active = self._active is not None
        stop = None
        if active:
            stop = self.stop(
                operator_id, reason, now=now, stop_kind=StopKind.CONTROLLED
            )
        try:
            self.safety.disarm(operator_id, reason)
        except MotionRejected:
            # An empty operator id is the only disarm rejection; still revoke
            # authority with the reserved internal identity.
            self.safety.disarm("jcheng-gateway", reason)
        return {
            "stop_requested": active,
            "stop_accepted": bool(stop.accepted) if stop is not None else False,
            "confirmation": stop.confirmation if stop is not None else "not_required",
            "physical_stop": "unverified",
            "authority_revoked": True,
            "safety_generation": self.safety.current_state().safety_generation,
        }


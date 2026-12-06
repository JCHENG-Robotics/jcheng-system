"""Offline fault-injection and soak harness for the OCU Generation-1 review.

This module exercises the existing in-process ``MockStack`` only. It adds no
motion origin, no backend and no device path; every command still goes through
``ExecuteMotion`` -> lease -> safety -> guard -> mock hardware.

The harness returns structured results instead of raising on a scenario
failure, so one broken case cannot hide the rest. It is an analysis/test tool,
not runtime code.
"""

from __future__ import annotations

import gc
import os
import threading
import tracemalloc
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from .errors import MotionRejected
from .mock_hardware import MockHardwareBridge
from .models import StopKind
from .stack import MockStack
from .teleop import TeleopIntake, TeleopSample
from .timebase import ManualClock


@dataclass
class FaultCase:
    case: str
    invariant: str
    passed: bool
    observed: dict[str, Any]

    def as_dict(self) -> dict[str, Any]:
        return {
            "case": self.case,
            "invariant": self.invariant,
            "passed": self.passed,
            "observed": self.observed,
        }


class LatencyBridge(MockHardwareBridge):
    """A mock bridge that advances the manual clock during the command write."""

    def __init__(self, *args, delay_s: float = 1.0, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.delay_s = delay_s

    def publish(self, command, now=None) -> None:  # type: ignore[override]
        self.clock.advance(self.delay_s)
        super().publish(command, now)


class RaisingBridge(MockHardwareBridge):
    """A mock bridge whose publish raises a non-bus error."""

    def publish(self, command, now=None) -> None:  # type: ignore[override]
        raise RuntimeError("scripted backend failure")


def _armed(root: Path, *, hardware: MockHardwareBridge | None = None, deadman: bool = False) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock(), hardware=hardware, allow_deadman_opt_out=True)
    stack.sync_state()
    stack.arm()
    return stack


def _lease(stack: MockStack, *, deadman: bool = False):
    return stack.lease(scope="full", ttl_ms=300_000, deadman_required=deadman)


def _command(stack: MockStack, lease_id: str):
    return stack.command(lease_id=lease_id)


def _teleop_sample(stack: MockStack, lease_id: str, seq: int) -> TeleopSample:
    now = stack.clock.now()
    return TeleopSample(
        seq=seq,
        lease_id=lease_id,
        source="teleop",
        contract=stack.version,
        mode="JOINT_VELOCITY",
        joint_velocities_rad_s=tuple(0.0 for _ in stack.profile.joint_names),
        deadman=True,
        stamp_s=now,
        received_s=now,
    )


def case_unauthorized_motion(root: Path) -> FaultCase:
    stack = _armed(root)
    command = stack.command(lease_id="")
    result = stack.arbiter.execute(command)
    passed = (
        result.outcome == "REJECTED"
        and len(stack.hardware.commands) == 0
        and stack.safety.state == "ARMED_IDLE"
    )
    return FaultCase("unauthorized_motion", "no lease -> no publish", passed, {
        "outcome": result.outcome,
        "reason": result.reason_code,
        "publishes": len(stack.hardware.commands),
        "safety": stack.safety.state,
    })


def case_stale_state(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    stack.clock.advance(2.0)
    state = stack.safety.tick()
    command = _command(stack, lease.lease_id)
    result = stack.arbiter.execute(command)
    passed = (
        state.state == "STOP_LATCHED"
        and result.outcome == "REJECTED"
        and len(stack.hardware.commands) == 0
    )
    return FaultCase("stale_state", "stale feedback latches and blocks motion", passed, {
        "safety": state.state,
        "violations": list(state.violation_codes),
        "outcome": result.outcome,
        "publishes": len(stack.hardware.commands),
    })


def case_duplicate_command(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    command = _command(stack, lease.lease_id)
    first = stack.arbiter.execute(command)
    second = stack.arbiter.execute(command)
    passed = (
        first.outcome == "COMPLETED"
        and second.outcome == "COMPLETED"
        and second.intent_id == first.intent_id
        and len(stack.hardware.commands) == 1
    )
    return FaultCase("duplicate_command", "idempotency keeps one publish", passed, {
        "first": first.outcome,
        "second": second.outcome,
        "publishes": len(stack.hardware.commands),
    })


def case_out_of_order_message(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    intake = TeleopIntake(stack)
    intake.on_sample(_teleop_sample(stack, lease.lease_id, 2))
    rejected = None
    try:
        intake.on_sample(_teleop_sample(stack, lease.lease_id, 1))
    except MotionRejected as exc:
        rejected = exc.code
    passed = rejected is not None and intake.last_seq == 2
    return FaultCase("out_of_order_message", "message sequence must strictly increase", passed, {
        "rejected_code": getattr(rejected, "value", rejected),
        "last_seq": intake.last_seq,
    })


def case_communication_latency(root: Path) -> FaultCase:
    clock = ManualClock()
    hardware = LatencyBridge(stack_profile(root, clock), clock, delay_s=1.0)
    stack = MockStack.build(root, clock=clock, hardware=hardware, allow_deadman_opt_out=True)
    stack.sync_state()
    stack.arm()
    lease = stack.lease(scope="full", ttl_ms=30_000, deadman_required=True)
    command = stack.command(lease_id=lease.lease_id)
    result = stack.arbiter.execute(command)
    passed = result.outcome in {"ABORTED", "UNKNOWN"} and result.outcome != "COMPLETED"
    return FaultCase("communication_latency", "late write cannot report COMPLETED", passed, {
        "outcome": result.outcome,
        "reason": result.reason_code,
        "safety": stack.safety.state,
    })


def stack_profile(root: Path, clock: ManualClock):
    # The bridge needs the profile only; build a throwaway stack to obtain it.
    return MockStack.build(root, clock=clock).profile


def case_device_disconnect(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    stack.hardware.set_bus_failure(True)
    command = _command(stack, lease.lease_id)
    result = stack.arbiter.execute(command)
    follow_up = stack.arbiter.execute(_command(stack, lease.lease_id))
    passed = (
        result.outcome == "UNKNOWN"
        and stack.safety.state == "STOP_LATCHED"
        and follow_up.outcome == "REJECTED"
    )
    return FaultCase("device_disconnect", "bus failure -> UNKNOWN latch, no recovery", passed, {
        "outcome": result.outcome,
        "reason": result.reason_code,
        "safety": stack.safety.state,
        "follow_up": follow_up.outcome,
    })


def case_backend_error(root: Path) -> FaultCase:
    clock = ManualClock()
    hardware = RaisingBridge(stack_profile(root, clock), clock)
    stack = MockStack.build(root, clock=clock, hardware=hardware, allow_deadman_opt_out=True)
    stack.sync_state()
    stack.arm()
    lease = stack.lease(scope="full", ttl_ms=30_000, deadman_required=False)
    result = stack.arbiter.execute(stack.command(lease_id=lease.lease_id))
    passed = result.outcome == "UNKNOWN" and stack.safety.state == "STOP_LATCHED"
    return FaultCase("backend_error", "unhandled publish error -> UNKNOWN latch", passed, {
        "outcome": result.outcome,
        "reason": result.reason_code,
        "safety": stack.safety.state,
    })


def case_illegal_transition(root: Path) -> FaultCase:
    stack = MockStack.build(root, clock=ManualClock(), allow_deadman_opt_out=True)
    stack.sync_state()
    rejected = None
    try:
        stack.safety.begin_motion()
    except MotionRejected as exc:
        rejected = exc.code
    passed = rejected is not None and stack.safety.state == "DISARMED"
    return FaultCase("illegal_transition", "begin_motion while disarmed is rejected", passed, {
        "rejected_code": getattr(rejected, "value", rejected),
        "safety": stack.safety.state,
    })


def case_motion_conflict(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    first = _command(stack, lease.lease_id)
    started = stack.arbiter.start(first)
    second = stack.arbiter.execute(_command(stack, lease.lease_id))
    stack.arbiter.stop("operator", "conflict cleanup")
    passed = started is None and second.outcome == "REJECTED" and len(stack.hardware.commands) == 1
    return FaultCase("motion_conflict", "one active motion; second is rejected", passed, {
        "first_start": "active" if started is None else started.outcome,
        "second": second.outcome,
        "reason": second.reason_code,
        "publishes": len(stack.hardware.commands),
    })


def case_concurrent_start(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    barrier = threading.Barrier(2)
    outcomes: list[str] = []
    lock = threading.Lock()

    def submit() -> None:
        command = _command(stack, lease.lease_id)
        barrier.wait()
        result = stack.arbiter.start(command)
        with lock:
            outcomes.append("active" if result is None else result.outcome)

    threads = [threading.Thread(target=submit) for _ in range(2)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=5)
    stack.arbiter.stop("operator", "concurrency cleanup")
    passed = sorted(outcomes) == ["REJECTED", "active"] and len(stack.hardware.commands) == 1
    return FaultCase("resource_contention", "two concurrent starts admit exactly one", passed, {
        "outcomes": sorted(outcomes),
        "publishes": len(stack.hardware.commands),
    })


def case_task_cancel(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    command = _command(stack, lease.lease_id)
    assert stack.arbiter.start(command) is None
    stop = stack.arbiter.stop("operator", "cancel")
    follow_up = stack.arbiter.execute(_command(stack, lease.lease_id))
    passed = (
        stop.confirmation == "backend_confirmed"
        and stack.safety.state == "STOP_LATCHED"
        and follow_up.outcome == "REJECTED"
    )
    return FaultCase("task_cancel", "cancel latches and blocks new motion", passed, {
        "confirmation": stop.confirmation,
        "safety": stack.safety.state,
        "follow_up": follow_up.outcome,
    })


def case_emergency_stop(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    assert stack.arbiter.start(_command(stack, lease.lease_id)) is None
    stop = stack.arbiter.stop("operator", "estop", stop_kind=StopKind.EMERGENCY)
    before = stack.safety.state
    stack.safety.tick()
    follow_up = stack.arbiter.execute(_command(stack, lease.lease_id))
    passed = (
        str(stop.stop_kind).lower() == "emergency"
        and before == "STOP_LATCHED"
        and stack.safety.state == "STOP_LATCHED"
        and follow_up.outcome == "REJECTED"
    )
    return FaultCase("emergency_stop", "emergency latch is not auto-recovered", passed, {
        "stop_kind": stop.stop_kind,
        "safety_before_tick": before,
        "safety_after_tick": stack.safety.state,
        "follow_up": follow_up.outcome,
    })


def case_process_crash(root: Path) -> FaultCase:
    stack = _armed(root)
    lease = _lease(stack)
    first = stack.arbiter.execute(stack.command(lease_id=lease.lease_id))
    restarted = MockStack.build(root, clock=ManualClock(), allow_deadman_opt_out=True)
    stale = restarted.arbiter.execute(restarted.command(lease_id=lease.lease_id))
    fresh = restarted.arbiter.execute(restarted.command(lease_id=""))
    passed = (
        first.outcome == "COMPLETED"
        and restarted.safety.state == "DISARMED"
        and stale.outcome == "REJECTED"
        and fresh.outcome == "REJECTED"
        and len(restarted.hardware.commands) == 0
    )
    return FaultCase("process_crash", "restart is disarmed and cannot reuse a lease", passed, {
        "first": first.outcome,
        "restart_safety": restarted.safety.state,
        "stale_lease": stale.outcome,
        "fresh_lease": fresh.outcome,
        "publishes": len(restarted.hardware.commands),
    })


def case_exception_authority(root: Path) -> FaultCase:
    clock = ManualClock()
    hardware = RaisingBridge(stack_profile(root, clock), clock)
    stack = MockStack.build(root, clock=clock, hardware=hardware, allow_deadman_opt_out=True)
    stack.sync_state()
    stack.arm()
    lease = stack.lease(scope="full", ttl_ms=30_000, deadman_required=False)
    result = stack.arbiter.execute(stack.command(lease_id=lease.lease_id))
    follow_up = stack.arbiter.execute(stack.command(lease_id=lease.lease_id))
    passed = (
        result.outcome == "UNKNOWN"
        and stack.safety.state == "STOP_LATCHED"
        and follow_up.outcome == "REJECTED"
    )
    return FaultCase("exception_authority", "an exception never widens motion authority", passed, {
        "outcome": result.outcome,
        "safety": stack.safety.state,
        "follow_up": follow_up.outcome,
    })


CASES: dict[str, Callable[[Path], FaultCase]] = {
    "unauthorized_motion": case_unauthorized_motion,
    "stale_state": case_stale_state,
    "duplicate_command": case_duplicate_command,
    "out_of_order_message": case_out_of_order_message,
    "communication_latency": case_communication_latency,
    "device_disconnect": case_device_disconnect,
    "backend_error": case_backend_error,
    "illegal_transition": case_illegal_transition,
    "motion_conflict": case_motion_conflict,
    "resource_contention": case_concurrent_start,
    "task_cancel": case_task_cancel,
    "emergency_stop": case_emergency_stop,
    "process_crash": case_process_crash,
    "exception_authority": case_exception_authority,
}


def run_fault_matrix(root: str | Path) -> dict[str, Any]:
    base = Path(root)
    cases = []
    for name, function in CASES.items():
        try:
            case = function(base)
        except Exception as exc:  # a harness error is a failed case, not a crash
            case = FaultCase(name, "case executed", False, {
                "error": f"{type(exc).__name__}: {exc}"
            })
        cases.append(case.as_dict())
    return {
        "schema": "jcheng.system.fault_matrix.v1",
        "mode": "mock",
        "cases": cases,
        "passed": sum(1 for case in cases if case["passed"]),
        "total": len(cases),
        "failed": [case["case"] for case in cases if not case["passed"]],
        "limitations": [
            "Mock stack only: no DDS, device, real servo or hardware e-stop.",
            "Latency is simulated by advancing a manual clock, not by network delay.",
            "The platform has no hardware emergency stop; the stop latch is software.",
        ],
    }


def _fd_count() -> int:
    try:
        return len(os.listdir("/proc/self/fd"))
    except OSError:
        return -1


def run_soak(root: str | Path, *, cycles: int = 500, warmup: int = 20) -> dict[str, Any]:
    """Repeated execute/tick cycles with memory, fd and thread growth checks."""

    base = Path(root)
    stack = _armed(base)
    lease = stack.lease(scope="full", ttl_ms=300_000, deadman_required=False)
    outcomes: dict[str, int] = {}
    for _ in range(warmup):
        result = stack.arbiter.execute(stack.command(lease_id=lease.lease_id))
        outcomes[result.outcome] = outcomes.get(result.outcome, 0) + 1
        stack.sync_state()
        stack.clock.advance(0.25)
    gc.collect()
    tracemalloc.start()
    baseline, _ = tracemalloc.get_traced_memory()
    fds = _fd_count()
    threads = threading.active_count()
    for _ in range(cycles):
        result = stack.arbiter.execute(stack.command(lease_id=lease.lease_id))
        outcomes[result.outcome] = outcomes.get(result.outcome, 0) + 1
        stack.sync_state()
        stack.clock.advance(0.25)
        if result.outcome != "COMPLETED":
            break
    gc.collect()
    current, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    after_fds = _fd_count()
    after_threads = threading.active_count()
    return {
        "schema": "jcheng.system.soak.v1",
        "mode": "mock",
        "cycles": cycles,
        "warmup": warmup,
        "outcomes": outcomes,
        "all_completed": outcomes.get("COMPLETED", 0) == cycles + warmup,
        "memory_baseline_bytes": baseline,
        "memory_current_bytes": current,
        "memory_peak_bytes": peak,
        "memory_delta_bytes": current - baseline,
        "fd_baseline": fds,
        "fd_after": after_fds,
        "fd_delta": after_fds - fds,
        "threads_baseline": threads,
        "threads_after": after_threads,
        "thread_delta": after_threads - threads,
        "leak_bounded": (current - baseline) < 8 * 1024 * 1024 and (after_fds - fds) <= 2 and after_threads == threads,
        "limitations": [
            "Mock stack only; wall-clock servo and DDS timing are not exercised.",
            "Idempotency cache is process-local and bounded at 1024 entries; this soak stays below it.",
        ],
    }

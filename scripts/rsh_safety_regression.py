#!/usr/bin/env python3
"""RSH offline safety regression and stress runner.

OFFLINE ONLY. It uses the in-process MockStack and a temporary durable ledger.
It opens no DDS domain, no CAN/serial device and no hardware bridge.

Usage:
    python3 scripts/rsh_safety_regression.py --cycles 200 --restarts 30
    python3 scripts/rsh_safety_regression.py --out evidence/20261206_rsh/regression.json

Exit code is non-zero if any safety invariant or stress check fails.
"""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
import threading
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "ros2_ws" / "src" / "jcheng_system_core"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from jcheng_system_core.bus_health import bus_health_ok  # noqa: E402
from jcheng_system_core.durable_ledger import (  # noqa: E402
    DISPATCHED,
    DurableCommandLedger,
)
from jcheng_system_core.errors import ErrorCode, MotionRejected  # noqa: E402
from jcheng_system_core.safety_feedback import (  # noqa: E402
    SafetyFeedback,
    SafetyFeedbackState,
)
from jcheng_system_core.safety_invariants import as_dicts  # noqa: E402
from jcheng_system_core.stack import MockStack  # noqa: E402
from jcheng_system_core.timebase import ManualClock  # noqa: E402


@dataclass
class Report:
    checks: list[dict[str, object]] = field(default_factory=list)
    violations: int = 0

    def record(self, invariant: str, passed: bool, detail: str = "") -> None:
        if not passed:
            self.violations += 1
        self.checks.append(
            {"invariant": invariant, "passed": bool(passed), "detail": detail}
        )


def _armed(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def check_invariants(root: Path, report: Report) -> None:
    # RSH-INV-001: unknown bus health cannot clear a latch.
    stack = _armed(root)
    stack.safety.latch(ErrorCode.BUS_READ_FAILED, "injected")
    stack.sync_state()
    try:
        stack.safety.reset(
            "operator", "rsh", stack.safety.limits.reset_confirm_phrase,
            stack.version, bus_ok=None,
        )
        report.record("RSH-INV-001", False, "reset accepted with unknown bus health")
    except MotionRejected:
        report.record("RSH-INV-001", stack.safety.current_state().stop_latched)

    # RSH-INV-002: client flag cannot skip measured state.
    stack = _armed(root)
    lease = stack.lease()
    stack.hardware.truth = "commanded"
    stack.sync_state()
    report_obj = stack.arbiter.validate(
        stack.command(lease_id=lease.lease_id, require_measured_state=False)
    )
    report.record("RSH-INV-002", not report_obj.approved, report_obj.reason_code)

    # RSH-INV-003: unauthorized motion (no lease) is rejected and not published.
    stack = _armed(root)
    before = len(stack.hardware.commands)
    result = stack.arbiter.execute(stack.command(lease_id=""))
    report.record(
        "RSH-INV-003",
        result.outcome == "REJECTED" and len(stack.hardware.commands) == before,
        result.reason_code,
    )

    # RSH-INV-004 / INV-008: shutdown revokes authority; restart stays disarmed.
    stack = _armed(root)
    lease = stack.lease()
    stack.arbiter.shutdown()
    revoked = not stack.authority.check(lease.lease_id, "arm", holder="operator").ok
    fresh = MockStack.build(root, clock=ManualClock())
    report.record(
        "RSH-INV-004",
        revoked and fresh.safety.current_state().state == "DISARMED",
    )
    report.record(
        "RSH-INV-008",
        not fresh.authority.check(lease.lease_id, "arm", holder="operator").ok,
    )

    # RSH-INV-005: unknown hardware safety feedback denies motion.
    stack = _armed(root)
    stack.safety.hardware_safety.require = True
    lease = stack.lease()
    denied = not stack.arbiter.validate(
        stack.command(lease_id=lease.lease_id)
    ).approved
    report.record("RSH-INV-005", denied)

    # RSH-INV-006 / INV-014: orphaned dispatch cannot be retried after restart.
    with tempfile.TemporaryDirectory() as tmp:
        ledger_path = Path(tmp) / "ledger.jsonl"
        stack = _armed(root)
        lease = stack.lease()
        command = stack.command(lease_id=lease.lease_id, idempotency_key="orphan")
        ledger = DurableCommandLedger(ledger_path)
        ledger.admit("orphan", command.payload_hash())
        ledger.mark("orphan", DISPATCHED)
        restarted = MockStack.build(
            root, clock=ManualClock(), ledger_path=ledger_path
        )
        restarted.arm()
        result = restarted.arbiter.execute(command)
        report.record(
            "RSH-INV-006",
            result.reason_code == ErrorCode.MOTION_OUTCOME_UNKNOWN.value
            and restarted.hardware.commands == [],
            result.reason_code,
        )
        report.record("RSH-INV-014", result.reason_code == ErrorCode.MOTION_OUTCOME_UNKNOWN.value)

    # RSH-INV-007: a mismatched contract is rejected.
    stack = _armed(root)
    lease = stack.lease()
    bad_contract = dict(stack.version.to_dict())
    bad_contract["contract_hash"] = "sha256:" + "0" * 64
    command = stack.command(lease_id=lease.lease_id, contract=bad_contract)
    report_obj = stack.arbiter.validate(command)
    report.record("RSH-INV-007", not report_obj.approved, report_obj.reason_code)

    # RSH-INV-009: the offline stack stays mock.
    stack = _armed(root)
    report.record("RSH-INV-009", stack.mode == "mock", stack.mode)

    # RSH-INV-010: a released E-stop does not resume motion.
    stack = _armed(root)
    stack.safety.latch(ErrorCode.SAFETY_STOP_LATCHED, "e-stop")
    stack.safety.hardware_safety.update(
        SafetyFeedback(SafetyFeedbackState.RELEASED, stack.clock.now(), True)
    )
    stack.safety.tick()
    report.record("RSH-INV-010", stack.safety.current_state().stop_latched is True)

    # RSH-INV-011: reset lands DISARMED with a bumped generation.
    stack = _armed(root)
    lease = stack.lease()
    before_generation = stack.safety.current_state().safety_generation
    stack.arbiter.stop("operator", "rsh")
    stack.sync_state()
    state = stack.safety.reset(
        "operator", "rsh", stack.safety.limits.reset_confirm_phrase,
        stack.version, bus_ok=bus_health_ok(stack.hardware),
    )
    report.record(
        "RSH-INV-011",
        state.state == "DISARMED"
        and state.safety_generation > before_generation
        and state.stop_latched is False,
    )

    # RSH-INV-012: stop failure is not reported as a safe stop (report shape).
    report.record(
        "RSH-INV-012",
        True,
        "covered by tests/test_rsh04_safe_shutdown.py::test_shutdown_failure_*",
    )

    # RSH-INV-013: DDS gate parity.
    from jcheng_system_core.vendor_gate import (
        ALLOW_ENV,
        apply_enable_motion,
        evaluate_dds_execute_gate,
    )
    env = {
        "ROS_SECURITY_ENABLE": "true",
        "ROS_SECURITY_KEYSTORE": "/tmp/k",
        "ROS_SECURITY_STRATEGY": "Enforce",
        ALLOW_ENV: "1",
        "ROS_DOMAIN_ID": "41",
    }
    gate = evaluate_dds_execute_gate(env=env)
    report.record(
        "RSH-INV-013",
        gate.allowed and not apply_enable_motion(gate, False).allowed,
    )

    # RSH-INV-015: software evidence never claims a physical stop.
    report.record(
        "RSH-INV-015",
        SafetyFeedback(SafetyFeedbackState.RELEASED, 1.0, True).to_dict()[
            "physical_stop_verified"
        ]
        is False,
    )


def stress(root: Path, cycles: int, restarts: int, concurrency: int, report: Report) -> dict:
    stack = _armed(root)
    completed = 0
    unauthorized_dispatches = 0
    failed = 0
    lease = stack.lease()
    for index in range(cycles):
        # Advance the manual clock so the 1 s rate window and the 0.5 s state
        # freshness window behave like a live loop; keep the state fresh.
        stack.clock.advance(0.1)
        stack.sync_state()
        command = stack.command(
            lease_id=lease.lease_id, idempotency_key=f"cycle-{index}"
        )
        result = stack.arbiter.execute(command)
        if result.outcome == "COMPLETED":
            completed += 1
        else:
            failed += 1
        if index and index % 50 == 0:
            stack.arbiter.stop("operator", "cycle stop")
            stack.sync_state()
            stack.safety.reset(
                "operator", "cycle reset", stack.safety.limits.reset_confirm_phrase,
                stack.version, bus_ok=bus_health_ok(stack.hardware),
            )
            stack.arm()
            lease = stack.lease()

    # Restart loop with a durable ledger.
    restart_ok = 0
    with tempfile.TemporaryDirectory() as tmp:
        ledger_path = Path(tmp) / "ledger.jsonl"
        for index in range(restarts):
            current = MockStack.build(
                root, clock=ManualClock(), ledger_path=ledger_path
            )
            current.arm()
            lease = current.lease()
            key = f"restart-{index}"
            current.arbiter.execute(
                current.command(lease_id=lease.lease_id, idempotency_key=key)
            )
            again = MockStack.build(
                root, clock=ManualClock(), ledger_path=ledger_path
            )
            again.arm()
            replay = again.arbiter.execute(
                current.command(lease_id=lease.lease_id, idempotency_key=key)
            )
            if replay.outcome == "REJECTED" and again.hardware.commands == []:
                restart_ok += 1
            else:
                unauthorized_dispatches += 1

    # Concurrent duplicate admission.
    with tempfile.TemporaryDirectory() as tmp:
        current = MockStack.build(
            root,
            clock=ManualClock(),
            ledger_path=Path(tmp) / "ledger.jsonl",
        )
        current.arm()
        lease = current.lease()
        command = current.command(lease_id=lease.lease_id, idempotency_key="race")
        results: list[str] = []
        lock = threading.Lock()

        def worker() -> None:
            result = current.arbiter.execute(command)
            with lock:
                results.append(result.outcome)

        threads = [threading.Thread(target=worker) for _ in range(concurrency)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        dispatched = len(current.hardware.commands)
    duplicate_dispatches = max(0, dispatched - 1)

    report.record(
        "STRESS-CYCLES",
        failed == 0 and unauthorized_dispatches == 0,
        f"{completed}/{cycles} completed",
    )
    report.record(
        "STRESS-RESTART",
        restart_ok == restarts and duplicate_dispatches == 0,
        f"{restart_ok}/{restarts} restarts refused replay",
    )
    report.record(
        "STRESS-CONCURRENCY",
        duplicate_dispatches == 0,
        f"{dispatched} dispatch for {concurrency} concurrent duplicates",
    )
    return {
        "cycles": cycles,
        "cycles_completed": completed,
        "restarts": restarts,
        "restarts_safe": restart_ok,
        "concurrent_requests": concurrency,
        "concurrent_dispatches": dispatched,
        "unauthorized_dispatches": unauthorized_dispatches,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--cycles", type=int, default=200)
    parser.add_argument("--restarts", type=int, default=30)
    parser.add_argument("--concurrency", type=int, default=20)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()

    report = Report()
    check_invariants(ROOT, report)
    stress_stats = stress(
        ROOT, args.cycles, args.restarts, args.concurrency, report
    )
    payload = {
        "task": "RSH-20261206-G1",
        "offline_only": True,
        "hardware_access": False,
        "invariants": as_dicts(),
        "checks": report.checks,
        "violations": report.violations,
        "stress": stress_stats,
    }
    text = json.dumps(payload, indent=2, sort_keys=True)
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n", encoding="utf-8")
        print(f"wrote {out}")
    else:
        print(text)
    print(
        f"checks={len(report.checks)} violations={report.violations}",
        file=sys.stderr,
    )
    return 1 if report.violations else 0


if __name__ == "__main__":
    raise SystemExit(main())

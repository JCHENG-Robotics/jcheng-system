"""RSH-06 — durable command idempotency across restarts.

Invariants:
  RSH-INV-006  An unknown command outcome must not trigger a blind retry.
  RSH-INV-014  A restart must not forget a terminal command identity.

Offline only: MockStack + a temp-file ledger. No ROS, no device.
"""

from __future__ import annotations

import threading
from pathlib import Path

import pytest

from jcheng_system_core.durable_ledger import (
    DISPATCHED,
    OUTCOME_UNKNOWN,
    DurableCommandLedger,
    LedgerUnavailable,
)
from jcheng_system_core.errors import ErrorCode
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock


def _stack(root: Path, ledger_path: Path) -> MockStack:
    stack = MockStack.build(
        root, clock=ManualClock(), ledger_path=str(ledger_path)
    )
    stack.arm()
    return stack


def test_restart_does_not_reexecute_a_terminal_command(
    root: Path, tmp_path: Path
) -> None:
    ledger = tmp_path / "commands.jsonl"
    first = _stack(root, ledger)
    lease = first.lease()
    command = first.command(lease_id=lease.lease_id, idempotency_key="dup-1")
    assert first.arbiter.execute(command).outcome == "COMPLETED"
    assert len(first.hardware.commands) == 1

    # A new process with the same ledger path.
    second = _stack(root, ledger)
    # A retry keeps the same command identity; only the process changed.
    result = second.arbiter.execute(command)

    assert result.outcome == "REJECTED"
    assert result.reason_code == ErrorCode.MOTION_BUSY.value
    assert second.hardware.commands == [], "a terminal command must not re-dispatch"


def test_same_key_different_payload_is_a_conflict(
    root: Path, tmp_path: Path
) -> None:
    ledger = DurableCommandLedger(tmp_path / "commands.jsonl")
    assert ledger.admit("k1", "hash-a") == "admitted"
    assert ledger.admit("k1", "hash-b") == "conflict"


def test_orphaned_dispatch_becomes_unknown_and_blocks_retry(
    root: Path, tmp_path: Path
) -> None:
    path = tmp_path / "commands.jsonl"
    stack = _stack(root, path)
    lease = stack.lease()
    command = stack.command(lease_id=lease.lease_id, idempotency_key="orphan")

    ledger = DurableCommandLedger(path)
    assert ledger.admit("orphan", command.payload_hash()) == "admitted"
    ledger.mark("orphan", DISPATCHED)

    restarted = DurableCommandLedger(path)
    recovered = restarted.recover_orphans()
    assert recovered == ["orphan"]
    assert restarted.get("orphan").state == OUTCOME_UNKNOWN
    assert restarted.admit("orphan", command.payload_hash()) == "outcome_unknown"

    second = _stack(root, path)
    result = second.arbiter.execute(command)
    assert result.outcome == "REJECTED"
    assert result.reason_code == ErrorCode.MOTION_OUTCOME_UNKNOWN.value
    assert second.hardware.commands == []


def test_corrupted_ledger_fails_closed(tmp_path: Path) -> None:
    path = tmp_path / "commands.jsonl"
    path.write_text('{"key": "k", "state": "ACCEPTED"}\nnot-json\n', encoding="utf-8")
    with pytest.raises(LedgerUnavailable):
        DurableCommandLedger(path)


def test_unwritable_ledger_fails_closed(tmp_path: Path) -> None:
    blocker = tmp_path / "not-a-dir"
    blocker.write_text("x", encoding="utf-8")
    with pytest.raises(LedgerUnavailable):
        DurableCommandLedger(blocker / "commands.jsonl")


def test_concurrent_duplicate_admission_has_one_winner(tmp_path: Path) -> None:
    ledger = DurableCommandLedger(tmp_path / "commands.jsonl")
    results: list[str] = []
    lock = threading.Lock()

    def worker() -> None:
        outcome = ledger.admit("race", "hash-a")
        with lock:
            results.append(outcome)

    threads = [threading.Thread(target=worker) for _ in range(16)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    assert results.count("admitted") == 1
    assert len(results) == 16

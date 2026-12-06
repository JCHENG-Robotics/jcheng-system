"""RSH-06 — durable command ledger for cross-restart idempotency.

The existing :class:`~jcheng_system_core.idempotency.IdempotencyCache` is
process-local: a restart forgets every terminal result, so a retried command
can be dispatched again. This module adds an append-only, fsync'd JSONL ledger
that survives a process restart.

It does **not** claim exactly-once physical execution. Dispatch and physical
execution cannot be joined in one atomic transaction, so an entry that was
dispatched but never recorded as terminal is reported as ``OUTCOME_UNKNOWN``
and must not be blindly re-dispatched.

Storage failures are explicit: :class:`LedgerUnavailable` is raised and the
caller is expected to fail closed (refuse motion), never silently fall back to
unconstrained execution.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path
import threading
import time
from typing import Any, Iterable

RECEIVED = "RECEIVED"
ACCEPTED = "ACCEPTED"
DISPATCH_PENDING = "DISPATCH_PENDING"
DISPATCHED = "DISPATCHED"
EXECUTING = "EXECUTING"
COMPLETED = "COMPLETED"
FAILED = "FAILED"
CANCELLED = "CANCELLED"
REJECTED = "REJECTED"
OUTCOME_UNKNOWN = "OUTCOME_UNKNOWN"

TERMINAL = {COMPLETED, FAILED, CANCELLED, REJECTED}
IN_FLIGHT = {RECEIVED, ACCEPTED, DISPATCH_PENDING, DISPATCHED, EXECUTING}
ALL_STATES = TERMINAL | IN_FLIGHT | {OUTCOME_UNKNOWN}


class LedgerUnavailable(RuntimeError):
    """The ledger cannot be read or written; callers must fail closed."""


@dataclass(frozen=True)
class LedgerEntry:
    key: str
    payload_hash: str
    state: str
    outcome: str = ""
    detail: str = ""
    client_scope: str = ""
    session: str = ""
    updated_at: float = 0.0


class DurableCommandLedger:
    """Append-only command ledger with restart recovery."""

    def __init__(self, path: str | Path, fsync: bool = True) -> None:
        self.path = Path(path)
        self._fsync = bool(fsync)
        self._lock = threading.RLock()
        self._entries: dict[str, LedgerEntry] = {}
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise LedgerUnavailable(f"cannot create ledger directory: {exc}") from exc
        self._load()

    # ---- persistence ----

    def _load(self) -> None:
        if not self.path.exists():
            return
        try:
            raw = self.path.read_text(encoding="utf-8")
        except OSError as exc:
            raise LedgerUnavailable(f"cannot read ledger: {exc}") from exc
        for lineno, line in enumerate(raw.splitlines(), start=1):
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise LedgerUnavailable(
                    f"corrupted ledger at line {lineno}: {exc}"
                ) from exc
            self._apply(record)

    def _apply(self, record: dict[str, Any]) -> None:
        try:
            key = str(record["key"])
            state = str(record["state"])
            payload_hash = str(record.get("payload_hash", ""))
        except (KeyError, TypeError) as exc:
            raise LedgerUnavailable(f"malformed ledger record: {record!r}") from exc
        if state not in ALL_STATES:
            raise LedgerUnavailable(f"unknown ledger state {state!r}")
        self._entries[key] = LedgerEntry(
            key=key,
            payload_hash=payload_hash,
            state=state,
            outcome=str(record.get("outcome", "")),
            detail=str(record.get("detail", "")),
            client_scope=str(record.get("client_scope", "")),
            session=str(record.get("session", "")),
            updated_at=float(record.get("updated_at", 0.0)),
        )

    def _append(self, entry: LedgerEntry) -> None:
        record = {
            "key": entry.key,
            "payload_hash": entry.payload_hash,
            "state": entry.state,
            "outcome": entry.outcome,
            "detail": entry.detail,
            "client_scope": entry.client_scope,
            "session": entry.session,
            "updated_at": entry.updated_at,
        }
        try:
            with self.path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(record, sort_keys=True) + "\n")
                handle.flush()
                if self._fsync:
                    os.fsync(handle.fileno())
        except OSError as exc:
            raise LedgerUnavailable(f"cannot write ledger: {exc}") from exc

    def _write(self, entry: LedgerEntry) -> LedgerEntry:
        self._append(entry)
        self._entries[entry.key] = entry
        return entry

    # ---- API ----

    def get(self, key: str) -> LedgerEntry | None:
        with self._lock:
            return self._entries.get(key)

    def _classify(self, key: str, payload_hash: str) -> str:
        """Classify an existing key without writing. Caller holds the lock."""

        entry = self._entries.get(key)
        if entry is None:
            return "absent"
        if entry.payload_hash and entry.payload_hash != payload_hash:
            return "conflict"
        if entry.state in TERMINAL:
            return "terminal"
        if entry.state == OUTCOME_UNKNOWN:
            return "outcome_unknown"
        return "in_progress"

    def probe(self, key: str, payload_hash: str) -> str:
        """Read-only classification.

        Use this for an early duplicate check. It must not create an entry:
        writing on admission and then rejecting validation would leave a
        permanent in-flight record that blocks a legitimate retry.
        """
        with self._lock:
            return self._classify(key, payload_hash)

    def begin_dispatch(
        self,
        key: str,
        payload_hash: str,
        *,
        client_scope: str = "",
        session: str = "",
    ) -> str:
        """Atomically check the key and record ``DISPATCHED``.

        Returns ``dispatched`` only when the caller may dispatch. Any other
        value means do not dispatch. Recording the dispatch before the write is
        the crash window the ledger is designed around: an entry left in
        ``DISPATCHED`` becomes ``OUTCOME_UNKNOWN`` after a restart.
        """
        with self._lock:
            decision = self._classify(key, payload_hash)
            if decision == "absent":
                self._write(
                    LedgerEntry(
                        key=key,
                        payload_hash=payload_hash,
                        state=DISPATCHED,
                        client_scope=client_scope,
                        session=session,
                        updated_at=time.time(),
                    )
                )
                return "dispatched"
            return decision

    def admit(
        self,
        key: str,
        payload_hash: str,
        *,
        client_scope: str = "",
        session: str = "",
    ) -> str:
        """Reserve a key in ``ACCEPTED`` without dispatching.

        Kept for callers/tests that separate admission from dispatch. The
        arbiter uses :meth:`probe` + :meth:`begin_dispatch` so a rejected
        validation cannot leave a poisoned in-flight entry.
        """
        with self._lock:
            decision = self._classify(key, payload_hash)
            if decision != "absent":
                return decision
            self._write(
                LedgerEntry(
                    key=key,
                    payload_hash=payload_hash,
                    state=ACCEPTED,
                    client_scope=client_scope,
                    session=session,
                    updated_at=time.time(),
                )
            )
            return "admitted"

    def is_in_flight(self, key: str) -> bool:
        with self._lock:
            entry = self._entries.get(key)
            return entry is not None and entry.state in IN_FLIGHT

    def mark(
        self,
        key: str,
        state: str,
        *,
        outcome: str = "",
        detail: str = "",
    ) -> LedgerEntry:
        if state not in ALL_STATES:
            raise ValueError(f"unknown ledger state {state!r}")
        with self._lock:
            current = self._entries.get(key)
            if current is None:
                raise LedgerUnavailable(f"cannot mark unknown key {key!r}")
            return self._write(
                LedgerEntry(
                    key=key,
                    payload_hash=current.payload_hash,
                    state=state,
                    outcome=outcome,
                    detail=detail,
                    client_scope=current.client_scope,
                    session=current.session,
                    updated_at=time.time(),
                )
            )

    def mark_dispatched(self, key: str) -> LedgerEntry:
        return self.mark(key, DISPATCHED)

    def mark_executing(self, key: str) -> LedgerEntry:
        return self.mark(key, EXECUTING)

    def complete(self, key: str, outcome: str) -> LedgerEntry:
        if outcome in {"FAILED", "REJECTED"}:
            state = FAILED
        elif outcome in {"CANCELLED", "ABORTED"}:
            state = CANCELLED
        elif outcome in {"UNKNOWN", OUTCOME_UNKNOWN}:
            state = OUTCOME_UNKNOWN
        else:
            state = COMPLETED
        return self.mark(key, state, outcome=outcome)

    def mark_unknown(self, key: str, detail: str = "") -> LedgerEntry:
        return self.mark(key, OUTCOME_UNKNOWN, detail=detail)

    def recover_orphans(self) -> list[str]:
        """Mark every still-in-flight entry as OUTCOME_UNKNOWN after a restart.

        A dispatch recorded but never completed may or may not have reached the
        device. Reporting it as UNKNOWN and refusing a blind retry is the only
        safe offline action.
        """
        recovered: list[str] = []
        with self._lock:
            for key, entry in list(self._entries.items()):
                if entry.state in IN_FLIGHT:
                    self._write(
                        LedgerEntry(
                            key=key,
                            payload_hash=entry.payload_hash,
                            state=OUTCOME_UNKNOWN,
                            detail="process restarted before a terminal outcome",
                            client_scope=entry.client_scope,
                            session=entry.session,
                            updated_at=time.time(),
                        )
                    )
                    recovered.append(key)
        return recovered

    def entries(self) -> Iterable[LedgerEntry]:
        with self._lock:
            return tuple(self._entries.values())

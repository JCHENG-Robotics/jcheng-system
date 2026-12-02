"""Bounded, process-local idempotency admission for motion executors.

The cache is deliberately conservative:

* ``Absent -> In Progress -> Terminal`` per key.
* An in-progress duplicate is rejected, never executed again.
* A terminal duplicate returns the first result for the same payload.
* A different payload for the same key is a conflict.
* Terminal entries are retained for the lifetime of the executor instance;
  there is no TTL eviction, because evicting a terminal key would let a late
  retry execute the physical action again.
* At ``max_entries`` new keys are rejected before admission. In-progress and
  terminal entries are never evicted.

This is a process-local guarantee, not cross-process exactly-once. A new
executor instance (restart) starts with an empty cache; callers must use a new
key only for a genuinely new intent.
"""

from __future__ import annotations

from dataclasses import dataclass
from threading import RLock
from typing import Any

DEFAULT_MAX_ENTRIES = 1024


@dataclass
class _Entry:
    payload_hash: str
    result: Any | None = None

    @property
    def in_progress(self) -> bool:
        return self.result is None


@dataclass(frozen=True)
class Admission:
    status: str
    result: Any | None = None


class IdempotencyCache:
    """Process-local bounded idempotency state machine."""

    def __init__(self, max_entries: int = DEFAULT_MAX_ENTRIES) -> None:
        if int(max_entries) < 1:
            raise ValueError("max_entries must be positive")
        self.max_entries = int(max_entries)
        self._lock = RLock()
        self._entries: dict[str, _Entry] = {}

    def admit(self, key: str, payload_hash: str) -> Admission:
        with self._lock:
            entry = self._entries.get(key)
            if entry is not None:
                if entry.payload_hash != payload_hash:
                    return Admission("conflict")
                if entry.in_progress:
                    return Admission("in_progress")
                return Admission("terminal", entry.result)
            if len(self._entries) >= self.max_entries:
                return Admission("full")
            self._entries[key] = _Entry(payload_hash=payload_hash)
            return Admission("admitted")

    def complete(self, key: str, payload_hash: str, result: Any) -> Any:
        with self._lock:
            entry = self._entries.get(key)
            if entry is None or entry.payload_hash != payload_hash:
                return result
            if entry.result is None:
                entry.result = result
            return entry.result

    def cancel(self, key: str, payload_hash: str) -> None:
        """Remove an admitted entry only when no terminal result exists."""
        with self._lock:
            entry = self._entries.get(key)
            if entry is not None and entry.payload_hash == payload_hash and entry.in_progress:
                del self._entries[key]

    def in_progress(self, key: str, payload_hash: str) -> bool:
        with self._lock:
            entry = self._entries.get(key)
            return entry is not None and entry.payload_hash == payload_hash and entry.in_progress

    def __len__(self) -> int:
        with self._lock:
            return len(self._entries)

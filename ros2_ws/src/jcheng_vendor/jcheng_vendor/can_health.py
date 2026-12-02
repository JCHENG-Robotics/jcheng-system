"""SocketCAN health classification and non-blocking TX policy.

Pure Python: no socket, no device. ``PiperControlBus`` owns one instance and
reports events; tests inject the events directly.

States and rules (R6, roadmap TA-22):

* ``READY`` — normal. TX allowed.
* ``DEGRADED`` — a recoverable error (RX queue overflow, TX queue full, short
  write). TX is still allowed, but the condition is visible. A valid received
  frame returns the bus to ``READY``.
* ``BUS_OFF`` — the controller reported bus-off. TX is rejected; the kernel may
  restart the controller, and only ``note_restarted()`` returns to ``READY``.
* ``FAILED`` — a fatal errno (ENODEV/ENETDOWN/EBADF/EIO). TX is rejected until
  the caller reopens the socket after ``reopen_backoff_s``; ``note_reopened()``
  is the only path back to ``READY``.

The module never retries in the hot path: a full TX queue returns immediately
and is counted. The caller decides whether to back off or drop the frame.
"""

from __future__ import annotations

import enum
import time
from typing import Callable


class CanState(str, enum.Enum):
    """The bus state used to gate TX."""

    READY = 'ready'
    DEGRADED = 'degraded'
    BUS_OFF = 'bus_off'
    FAILED = 'failed'


class CanEvent(str, enum.Enum):
    """Counted events for diagnostics."""

    TX_OK = 'tx_ok'
    RX_OK = 'rx_ok'
    BUS_OFF = 'bus_off'
    RESTARTED = 'restarted'
    RX_OVERFLOW = 'rx_overflow'
    TX_WOULD_BLOCK = 'tx_would_block'
    SHORT_WRITE = 'short_write'
    FATAL = 'fatal'
    REOPENED = 'reopened'


DEFAULT_REOPEN_BACKOFF_S = 0.25


class CanHealth:
    """Fail-closed CAN health state with a non-blocking TX gate."""

    def __init__(
        self,
        *,
        reopen_backoff_s: float = DEFAULT_REOPEN_BACKOFF_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if float(reopen_backoff_s) < 0:
            raise ValueError('reopen_backoff_s must be non-negative')
        self.reopen_backoff_s = float(reopen_backoff_s)
        self._clock = clock
        self.state = CanState.READY
        self.last_error = ''
        self.needs_reopen = False
        self.reopen_at = 0.0
        self.tx_frames = 0
        self.rx_frames = 0
        self.counts = {event.value: 0 for event in CanEvent}

    # -- events -----------------------------------------------------------

    def _count(self, event: CanEvent) -> None:
        self.counts[event.value] += 1

    def note_tx_ok(self) -> None:
        """A complete frame was handed to the kernel."""
        self.tx_frames += 1
        self._count(CanEvent.TX_OK)

    def note_rx_ok(self) -> None:
        """A valid frame arrived; recover from DEGRADED."""
        self.rx_frames += 1
        self._count(CanEvent.RX_OK)
        if self.state is CanState.DEGRADED:
            self.state = CanState.READY
            self.last_error = ''

    def note_bus_off(self) -> None:
        """The controller reported bus-off; TX stops until a restart."""
        self.state = CanState.BUS_OFF
        self.last_error = 'bus_off'
        self._count(CanEvent.BUS_OFF)

    def note_restarted(self) -> None:
        """The kernel restarted the controller after bus-off."""
        self.state = CanState.READY
        self.last_error = ''
        self._count(CanEvent.RESTARTED)

    def note_rx_overflow(self) -> None:
        """The RX queue overflowed; frames may have been lost."""
        if self.state is CanState.READY:
            self.state = CanState.DEGRADED
        self.last_error = 'rx_overflow'
        self._count(CanEvent.RX_OVERFLOW)

    def note_tx_would_block(self) -> None:
        """The non-blocking socket had no TX room; the frame was not queued."""
        if self.state is CanState.READY:
            self.state = CanState.DEGRADED
        self.last_error = 'tx_would_block'
        self._count(CanEvent.TX_WOULD_BLOCK)

    def note_short_write(self) -> None:
        """A send returned fewer bytes than the frame; the frame is incomplete."""
        if self.state is CanState.READY:
            self.state = CanState.DEGRADED
        self.last_error = 'short_write'
        self._count(CanEvent.SHORT_WRITE)

    def note_fatal(self, error: object | None = None) -> None:
        """A fatal socket error; the caller must reopen after the backoff."""
        self.state = CanState.FAILED
        self.needs_reopen = True
        self.reopen_at = self._clock() + self.reopen_backoff_s
        self.last_error = f'fatal:{error}' if error is not None else 'fatal'
        self._count(CanEvent.FATAL)

    def note_reopened(self) -> None:
        """The socket was reopened; only this clears FAILED."""
        self.needs_reopen = False
        self.reopen_at = 0.0
        self.state = CanState.READY
        self.last_error = ''
        self._count(CanEvent.REOPENED)

    # -- queries ----------------------------------------------------------

    def tx_allowed(self, now: float | None = None) -> bool:
        """Whether a frame may be sent now; a reopen is never implicit."""
        if self.needs_reopen:
            return False
        return self.state in (CanState.READY, CanState.DEGRADED)

    def reopen_ready(self, now: float | None = None) -> bool:
        """Whether the reopen backoff has elapsed (it still needs a reopen)."""
        if not self.needs_reopen:
            return False
        now = self._clock() if now is None else now
        return now >= self.reopen_at

    def snapshot(self) -> dict:
        """Return a JSON-friendly health view."""
        return {
            'state': self.state.value,
            'tx_allowed': self.tx_allowed(),
            'needs_reopen': bool(self.needs_reopen),
            'reopen_backoff_s': self.reopen_backoff_s,
            'last_error': self.last_error,
            'tx_frames': self.tx_frames,
            'rx_frames': self.rx_frames,
            'counts': dict(self.counts),
        }

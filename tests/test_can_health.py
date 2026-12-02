"""CAN health classification, TX gating and reopen policy (R6, no hardware)."""

from __future__ import annotations

import errno
import os
import socket
import struct

import pytest

from jcheng_vendor.can_health import CanEvent, CanHealth, CanState
from jcheng_vendor.piper_control import (
    CAN_ID_MOTION_CTRL_1,
    PiperControlBus,
    PiperControlError,
)

_FRAME = struct.Struct("=IB3x8s")


class _Clock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += float(seconds)


class _FakeSocket:
    def __init__(self) -> None:
        self.sent: list[bytes] = []
        self.send_errors: list[BaseException] = []
        self.recv_frames: list[bytes] = []
        self.bound: tuple[str, ...] | None = None
        self.closed = False
        self._fileno = os.open(os.devnull, os.O_RDONLY)

    def fileno(self) -> int:
        return self._fileno

    def bind(self, address) -> None:
        self.bound = address

    def setblocking(self, flag: bool) -> None:
        pass

    def send(self, frame: bytes) -> int:
        if self.send_errors:
            raise self.send_errors.pop(0)
        self.sent.append(frame)
        return len(frame)

    def recv(self, size: int) -> bytes:
        if self.recv_frames:
            return self.recv_frames.pop(0)
        raise BlockingIOError()

    def close(self) -> None:
        self.closed = True
        os.close(self._fileno)


def _bus(
    *,
    send_errors: tuple[BaseException, ...] = (),
    recv_frames: tuple[bytes, ...] = (),
):
    clock = _Clock()
    fake = _FakeSocket()
    fake.send_errors.extend(send_errors)
    fake.recv_frames.extend(recv_frames)
    bus = PiperControlBus(
        "can_follower1", socket_factory=lambda *args: fake, clock=clock
    )
    return bus, fake, clock


def test_initial_state_allows_tx() -> None:
    health = CanHealth()
    assert health.state is CanState.READY
    assert health.tx_allowed() is True
    assert health.needs_reopen is False
    assert health.snapshot()["state"] == "ready"


def test_bus_off_blocks_tx_until_restarted() -> None:
    health = CanHealth()
    health.note_bus_off()
    assert health.state is CanState.BUS_OFF
    assert health.tx_allowed() is False
    assert health.counts[CanEvent.BUS_OFF.value] == 1

    health.note_restarted()
    assert health.state is CanState.READY
    assert health.tx_allowed() is True
    assert health.counts[CanEvent.RESTARTED.value] == 1


def test_rx_overflow_degrades_but_still_allows_tx_and_rx_recovers() -> None:
    health = CanHealth()
    health.note_rx_overflow()
    assert health.state is CanState.DEGRADED
    assert health.tx_allowed() is True
    assert health.last_error == "rx_overflow"

    health.note_rx_ok()
    assert health.state is CanState.READY
    assert health.rx_frames == 1


def test_tx_would_block_and_short_write_are_degraded_and_counted() -> None:
    health = CanHealth()
    health.note_tx_would_block()
    assert health.state is CanState.DEGRADED
    assert health.tx_allowed() is True
    assert health.counts[CanEvent.TX_WOULD_BLOCK.value] == 1

    health.note_short_write()
    assert health.state is CanState.DEGRADED
    assert health.counts[CanEvent.SHORT_WRITE.value] == 1


def test_fatal_error_requires_backoff_and_explicit_reopen() -> None:
    clock = _Clock()
    health = CanHealth(reopen_backoff_s=0.25, clock=clock)
    health.note_fatal(errno.ENODEV)

    assert health.state is CanState.FAILED
    assert health.tx_allowed() is False
    assert health.needs_reopen is True
    assert health.reopen_ready(0.1) is False

    clock.advance(0.3)
    assert health.reopen_ready() is True
    # The backoff is necessary but not sufficient; a reopen is still required.
    assert health.tx_allowed() is False

    health.note_reopened()
    assert health.state is CanState.READY
    assert health.tx_allowed() is True
    assert health.snapshot()["needs_reopen"] is False


def test_non_blocking_send_is_reported_not_retried() -> None:
    bus, fake, _clock = _bus(send_errors=(BlockingIOError(),))

    with pytest.raises(PiperControlError, match="queue is full"):
        bus.send_frame(CAN_ID_MOTION_CTRL_1, bytes(8))

    assert fake.sent == []
    assert bus.health.state is CanState.DEGRADED
    assert bus.health.counts[CanEvent.TX_WOULD_BLOCK.value] == 1

    # The next call is allowed; the module never retries internally.
    bus.send_frame(CAN_ID_MOTION_CTRL_1, bytes(8))
    assert len(fake.sent) == 1
    assert bus.health.tx_frames == 1


def test_bus_off_rejects_before_touching_the_socket() -> None:
    bus, fake, _clock = _bus()
    bus.health.note_bus_off()

    with pytest.raises(PiperControlError, match="TX rejected in state bus_off"):
        bus.send_frame(CAN_ID_MOTION_CTRL_1, bytes(8))

    assert fake.sent == []


def test_fatal_send_requires_backoff_then_reopen() -> None:
    bus, fake, clock = _bus(
        send_errors=(OSError(errno.ENODEV, "no device"),)
    )

    with pytest.raises(PiperControlError, match="CAN TX failed"):
        bus.send_frame(CAN_ID_MOTION_CTRL_1, bytes(8))

    assert bus.health.state is CanState.FAILED
    with pytest.raises(PiperControlError, match="TX rejected in state failed"):
        bus.send_frame(CAN_ID_MOTION_CTRL_1, bytes(8))

    with pytest.raises(PiperControlError, match="backoff"):
        bus.reopen()
    clock.advance(0.25)
    bus.reopen()
    assert bus.health.state is CanState.READY

    bus.send_frame(CAN_ID_MOTION_CTRL_1, bytes(8))
    assert len(fake.sent) == 1


def test_valid_rx_frame_clears_degraded() -> None:
    frame = _FRAME.pack(0x2A1, 8, bytes(8))
    bus, _fake, _clock = _bus(recv_frames=(frame,))
    bus.health.note_rx_overflow()
    assert bus.health.state is CanState.DEGRADED

    bus.read_frames(0.0)

    assert bus.health.state is CanState.READY
    assert bus.health.rx_frames == 1
    assert bus.health.counts[CanEvent.RX_OVERFLOW.value] == 1

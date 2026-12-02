"""Write-side PiPER X protocol for the fixed cell (P3 3c core).

This module owns the CAN frames that command the arm. It is the only vendor
module with a send path; :mod:`jcheng_vendor.piper_readonly` stays receive-only.

Wire format (``piper_sdk`` 0.6.2, protocol v2, big-endian):

===== ============================================================
0x150 motion control 1: emergency_stop, track_ctrl, drag_teach, five zeros
0x151 motion control 2: ctrl_mode, move_mode, speed_pct, mit_mode,
      residence_time, installation_pos, two zeros
0x155 joints 1-2, 0x156 joints 3-4, 0x157 joints 5-6: two int32,
      0.001 degree, big-endian
0x159 gripper: int32 angle (0.001 mm travel), uint16 effort
      (0.001 N.m, 0..5000), uint8 status (0x01 enable), uint8 set_zero
0x471 motor enable: motor_num, 0x02 enable, six zeros
===== ============================================================

The gripper (0x159) is enabled by its own status byte; motor 7 is never enabled
through 0x471. The allowlist accepts only the frames above.

Envelope warning (R38, 2026-11-29): the firmware clamps joint targets to the
URDF limits even when the SDK software limit is off. A measured pose outside
that envelope is pulled to the limit by the first ``JointCtrl``; callers must
check the whole pose before sending.
"""

from __future__ import annotations

import errno
import select
import socket
import struct
import time

from .can_health import CanHealth
from .piper_readonly import PiperChannelState

CAN_ID_MOTION_CTRL_1 = 0x150
CAN_ID_MOTION_CTRL_2 = 0x151
CAN_ID_JOINT_12 = 0x155
CAN_ID_JOINT_34 = 0x156
CAN_ID_JOINT_56 = 0x157
CAN_ID_GRIPPER = 0x159
CAN_ID_MOTOR_ENABLE = 0x471

ALLOWED_SEND_IDS = frozenset(
    {
        CAN_ID_MOTION_CTRL_1,
        CAN_ID_MOTION_CTRL_2,
        CAN_ID_JOINT_12,
        CAN_ID_JOINT_34,
        CAN_ID_JOINT_56,
        CAN_ID_GRIPPER,
        CAN_ID_MOTOR_ENABLE,
    }
)

CTRL_MODE_CAN = 0x01
MOVE_MODE_JOINT = 0x01
MOTOR_ENABLE = 0x02
MOTOR_NUM_ALL_JOINTS = 0x07

_CAN_FRAME = struct.Struct("=IB3x8s")

# Socket errors that need a new file descriptor; transient queue pressure is
# handled as DEGRADED instead.
_FATAL_ERRNOS = frozenset(
    {errno.ENODEV, errno.ENETDOWN, errno.EBADF, errno.EIO}
)


class PiperControlError(RuntimeError):
    """A write-side protocol or bus error."""


def _u8(value: int, name: str, low: int = 0, high: int = 0xFF) -> int:
    if not isinstance(value, int) or not low <= value <= high:
        raise PiperControlError(f"{name} must be an int in {low}..{high}, got {value!r}")
    return value


def _i32(value: int, name: str) -> int:
    if not isinstance(value, int) or not -2147483648 <= value <= 2147483647:
        raise PiperControlError(f"{name} must fit int32, got {value!r}")
    return value


def _u16(value: int, name: str, low: int = 0, high: int = 0xFFFF) -> int:
    if not isinstance(value, int) or not low <= value <= high:
        raise PiperControlError(f"{name} must be an int in {low}..{high}, got {value!r}")
    return value


def encode_motion_ctrl_1(
    emergency_stop: int = 0, track_ctrl: int = 0, drag_teach_ctrl: int = 0
) -> bytes:
    return bytes(
        [
            _u8(emergency_stop, "emergency_stop", 0, 0x02),
            _u8(track_ctrl, "track_ctrl", 0, 0x08),
            _u8(drag_teach_ctrl, "drag_teach_ctrl", 0, 0x07),
            0,
            0,
            0,
            0,
            0,
        ]
    )


def encode_quick_stop() -> bytes:
    """0x150 emergency_stop=0x01, no trajectory or teach action."""
    return encode_motion_ctrl_1(emergency_stop=0x01)


def encode_motion_ctrl_2(
    *,
    ctrl_mode: int = CTRL_MODE_CAN,
    move_mode: int = MOVE_MODE_JOINT,
    speed_pct: int = 10,
    mit_mode: int = 0x00,
) -> bytes:
    return bytes(
        [
            _u8(ctrl_mode, "ctrl_mode", 0, 0x07),
            _u8(move_mode, "move_mode", 0, 0x05),
            _u8(speed_pct, "speed_pct", 0, 100),
            _u8(mit_mode, "mit_mode", 0, 0xFF),
            0,
            0,
            0,
            0,
        ]
    )


def encode_joint_pair(first_mdeg: int, second_mdeg: int) -> bytes:
    return struct.pack(">ii", _i32(first_mdeg, "first"), _i32(second_mdeg, "second"))


def encode_joint_targets(joints_mdeg: tuple[int, ...]) -> list[tuple[int, bytes]]:
    if len(joints_mdeg) != 6:
        raise PiperControlError(f"expected six joint targets, got {len(joints_mdeg)}")
    return [
        (CAN_ID_JOINT_12, encode_joint_pair(joints_mdeg[0], joints_mdeg[1])),
        (CAN_ID_JOINT_34, encode_joint_pair(joints_mdeg[2], joints_mdeg[3])),
        (CAN_ID_JOINT_56, encode_joint_pair(joints_mdeg[4], joints_mdeg[5])),
    ]


def encode_motor_enable(motor_num: int, enable: bool = True) -> bytes:
    return bytes(
        [
            # Joint motors only. Motor 7 is the gripper and is never enabled
            # through 0x471; the gripper uses its own 0x159 status byte.
            _u8(motor_num, "motor_num", 1, 6),
            MOTOR_ENABLE if enable else 0x01,
            0,
            0,
            0,
            0,
            0,
            0,
        ]
    )


def encode_gripper_ctrl(
    angle_001mm: int,
    effort_001nm: int,
    status_code: int = 0x01,
    set_zero: int = 0x00,
) -> bytes:
    """Encode the 0x159 gripper frame (big-endian, vendor protocol v2)."""
    angle = _i32(int(angle_001mm), "gripper angle")
    if not 0 <= angle <= 99500:
        raise PiperControlError(f"gripper angle must be 0..99500, got {angle}")
    if status_code not in (0x00, 0x01, 0x02, 0x03):
        raise PiperControlError(
            f"gripper status_code must be 0x00..0x03, got {status_code!r}"
        )
    if set_zero not in (0x00, 0xAE):
        raise PiperControlError(f"gripper set_zero must be 0x00 or 0xAE, got {set_zero!r}")
    return struct.pack(
        ">iHBB",
        angle,
        _u16(int(effort_001nm), "gripper effort", 0, 5000),
        int(status_code),
        int(set_zero),
    )


class PiperControlBus:
    """Send-capable SocketCAN endpoint for one follower channel.

    The constructor opens one ``CAN_RAW`` socket for both directions and binds
    it to a single interface. Every frame goes through :meth:`send_frame`,
    which refuses any CAN ID outside :data:`ALLOWED_SEND_IDS`; there is no
    gripper frame and no parameter write.
    """

    def __init__(
        self,
        interface: str,
        socket_factory=socket.socket,
        health: CanHealth | None = None,
        clock=time.monotonic,
    ) -> None:
        if not interface.startswith("can"):
            raise PiperControlError(f"interface must be a can name, got {interface!r}")
        self.interface = interface
        self._socket_factory = socket_factory
        self._clock = clock
        self._socket = socket_factory(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._socket.bind((interface,))
        self._socket.setblocking(False)
        self.health = health or CanHealth(clock=clock)
        self._state = PiperChannelState()
        self._last_target: tuple[int, ...] | None = None
        self.frames_sent = 0

    # -- lifecycle ---------------------------------------------------------

    def close(self) -> None:
        self._socket.close()

    def __enter__(self) -> "PiperControlBus":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # -- send --------------------------------------------------------------

    def send_frame(self, can_id: int, data: bytes) -> int:
        if can_id not in ALLOWED_SEND_IDS:
            raise PiperControlError(f"0x{can_id:03X} is not an allowed PiPER command frame")
        if len(data) != 8:
            raise PiperControlError(f"0x{can_id:03X}: expected 8 data bytes, got {len(data)}")
        if not self.health.tx_allowed(self._clock()):
            raise PiperControlError(
                f"0x{can_id:03X}: CAN TX rejected in state "
                f"{self.health.state.value} ({self.health.last_error})"
            )
        frame = _CAN_FRAME.pack(can_id, 8, bytes(data))
        try:
            written = self._socket.send(frame)
        except BlockingIOError as exc:
            # Non-blocking policy: never retry in the hot path. The frame was
            # not queued; the caller decides whether to back off.
            self.health.note_tx_would_block()
            raise PiperControlError(
                f"0x{can_id:03X}: CAN TX queue is full (non-blocking)"
            ) from exc
        except OSError as exc:
            if exc.errno in _FATAL_ERRNOS:
                self.health.note_fatal(exc.errno)
                raise PiperControlError(
                    f"0x{can_id:03X}: CAN TX failed: {exc}"
                ) from exc
            self.health.note_short_write()
            raise PiperControlError(
                f"0x{can_id:03X}: CAN TX error: {exc}"
            ) from exc
        if written != len(frame):
            self.health.note_short_write()
            raise PiperControlError(
                f"0x{can_id:03X}: sent {written} of {len(frame)} bytes"
            )
        self.health.note_tx_ok()
        self.frames_sent += 1
        return self.frames_sent

    def reopen(self) -> None:
        """Reopen the socket after a fatal error, respecting the backoff.

        The bus never reopens implicitly on a send: an upper layer decides when
        recovery is safe, then calls this method.
        """
        now = self._clock()
        if not self.health.needs_reopen:
            return
        if now < self.health.reopen_at:
            raise PiperControlError(
                f"{self.interface}: CAN reopen backoff "
                f"{self.health.reopen_at - now:.3f}s remaining"
            )
        try:
            self._socket.close()
        except OSError:
            pass
        self._socket = self._socket_factory(
            socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW
        )
        self._socket.bind((self.interface,))
        self._socket.setblocking(False)
        self.health.note_reopened()

    def enable_joints(self, motors: tuple[int, ...] = (1, 2, 3, 4, 5, 6)) -> int:
        """Enable joint motors only; the gripper motor 7 is never enabled."""
        for motor in motors:
            self.send_frame(CAN_ID_MOTOR_ENABLE, encode_motor_enable(motor))
        return len(motors)

    def enter_can_mode(self, speed_pct: int = 10) -> int:
        return self.send_frame(
            CAN_ID_MOTION_CTRL_2,
            encode_motion_ctrl_2(speed_pct=speed_pct),
        )

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        for can_id, data in encode_joint_targets(tuple(int(v) for v in joints_mdeg)):
            self.send_frame(can_id, data)
        self._last_target = tuple(int(v) for v in joints_mdeg)
        return len(joints_mdeg)

    def send_gripper(
        self,
        angle_001mm: int,
        effort_001nm: int,
        status_code: int = 0x01,
        set_zero: int = 0x00,
    ) -> int:
        """Send the 0x159 gripper target (status 0x01 enables the gripper motor)."""
        return self.send_frame(
            CAN_ID_GRIPPER,
            encode_gripper_ctrl(angle_001mm, effort_001nm, status_code, set_zero),
        )

    def hold(self) -> int:
        if self._last_target is None:
            raise PiperControlError("hold requested before any joint target was sent")
        return self.send_joint_targets(self._last_target)

    def quick_stop(self) -> int:
        """Send ``0x150 emergency_stop=0x01``. Never requires a lease.

        ``0x150 emergency_stop=0x02`` is intentionally not exposed: on this
        firmware it can replay the still-pending target. Recovery is a manual
        procedure, not an automatic exit.
        """

        return self.send_frame(CAN_ID_MOTION_CTRL_1, encode_quick_stop())

    # -- receive -----------------------------------------------------------

    def read_frames(self, timeout_s: float = 0.0) -> PiperChannelState:
        if timeout_s > 0:
            ready, _, _ = select.select([self._socket], [], [], timeout_s)
        else:
            ready = [self._socket]
        while ready:
            try:
                raw = self._socket.recv(_CAN_FRAME.size)
            except BlockingIOError:
                break
            if len(raw) < _CAN_FRAME.size:
                break
            word, dlc, data = _CAN_FRAME.unpack(raw)
            if word & (0x80000000 | 0x40000000):  # EFF / RTR
                continue
            # Timestamp is user-space receipt, not the kernel receive time.
            # A backlogged CAN queue can therefore make an old frame look
            # current; fixing that needs recvmsg/SO_TIMESTAMPNS and a
            # realtime-to-monotonic conversion (see AQA-01 residual note).
            self._state.apply(word & 0x000007FF, data[:dlc], now=time.monotonic())
            self.health.note_rx_ok()
            ready, _, _ = select.select([self._socket], [], [], 0)
        return self._state.snapshot()

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        deadline = time.monotonic() + timeout_s
        while True:
            state = self.read_frames(0.02)
            if state.complete:
                return state
            if time.monotonic() >= deadline:
                raise PiperControlError(
                    f"{self.interface}: no complete feedback within {timeout_s:.2f}s"
                )

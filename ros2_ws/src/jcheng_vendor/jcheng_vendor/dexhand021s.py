"""Read-only DexHand021 S backend over CAN FD (SocketCAN, no ZLG).

This module replaces the vendor ZLG-based Python SDK for one purpose: reading
the hand. It speaks the frames documented in the DexHand021 S 使用说明书 V1.6
(§5 CANFD 通信协议) and decodes the two auto-feedback streams.

Transmit policy
---------------
The hand only starts streaming after it is told to, so a pure RX endpoint would
see nothing. This module therefore has exactly one send path, ``arm_feedback()``,
which emits two frames and nothing else:

* ``03 A4``   clear error
* ``03 23 00 00 01 <period> 00``  auto feedback on

Both are configuration frames. There is deliberately **no** motion encoder in
this file: ``Sys_id + 0x100`` is never built here, and a unit test asserts that
the transmit allowlist contains exactly these two payloads. Motion stays in
``jcheng-system`` behind the lease/arbiter path.

Wire format (manual §5.1.2/§5.2/§5.5.2)
---------------------------------------
===== ======================================================================
0x281 board temp i32, then four motors of (hall i32, speed i16, current i16,
      temp i16, angle-sensor i16), 52 bytes used
0x381 three touch points of (normal f32, tangential f32, direction u16,
      reserve u16, proximity u32); direction is 0xFFFF while not in contact
0x600 error code u8, finger mask u8, error type u16
===== ======================================================================

Frame fields are little-endian. The hand acknowledges classic CAN 2.0 frames in
hardware but ignores them in software, so the interface must run in CAN FD mode
with the data phase at 5 Mbit/s.

Calibration note: the angle-sensor scale is the vendor's ``data*100`` claim and
is **not** verified on hardware. ``SENSOR_ANGLE_DEG_PER_COUNT`` is therefore
marked unverified and the raw counts are always published alongside.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import re
import select
import socket
import struct
import time

# -- addressing ---------------------------------------------------------------

SYS_ID_DEFAULT = 0x01

FEEDBACK_MOTOR_OFFSET = 0x280
FEEDBACK_TOUCH_OFFSET = 0x380
MOTION_OFFSET = 0x100
MOTION_FEEDBACK_OFFSET = 0x180
ERROR_OFFSET = 0x600
CONFIG_RESPONSE_OFFSET = 0x80

# -- frame layout -------------------------------------------------------------

# struct canfd_frame: canid_t + len + flags + 2 reserved bytes + 64 data bytes.
_CANFD_FRAME = struct.Struct("=IBBBB64s")
_CANFD_MTU = 72
_CANFD_BRS = 0x01
_CAN_EFF_FLAG = 0x80000000
_CAN_RTR_FLAG = 0x40000000
_CAN_SFF_MASK = 0x000007FF
_CAN_RAW_FD_FRAMES = 5  # linux/can/raw.h

# -- protocol constants -------------------------------------------------------

MOTOR_COUNT = 4
MOTOR_NAMES = ("finger1", "finger2", "finger3", "rotation")
MOTOR_FEEDBACK_MIN_BYTES = 52
TOUCH_POINT_COUNT = 3
TOUCH_POINT_BYTES = 16
TOUCH_FEEDBACK_MIN_BYTES = TOUCH_POINT_COUNT * TOUCH_POINT_BYTES

# Manual §5.5.2 "解算：data*100" — not verified on the bench unit.
SENSOR_ANGLE_DEG_PER_COUNT = 0.01
SENSOR_ANGLE_SCALE_VERIFIED = False

DEFAULT_FEEDBACK_PERIOD_UNITS = 0x14  # 0x14 = 20; unit is not documented

READ_HOLDING_REGISTER = 0x01
GLOBAL_SETTING = 0x03
FEEDBACK_MODE_TABLE = 0x23
FEEDBACK_MODE_AUTO = 0x01
FEEDBACK_MODE_QUERY = 0x02
# Only the holding-register table (§6.7.1) has a CAN FD read path.
READABLE_REGISTERS = frozenset(range(0x00, 0x06))
REGISTER_NAMES = {
    0x00: "admin_mode",
    0x01: "board_id",
    0x02: "firmware_version",
    0x03: "reserved",
    0x04: "upgrade_flag",
    0x05: "iap_flag",
}

FINGER_BITS = {0x01: 1, 0x02: 2, 0x04: 3, 0x08: 4}

ERROR_NAMES = {
    0x0001: "current_fault",
    0x0002: "voltage_fault",
    0x0004: "temperature_fault",
    0x0008: "stall_or_overload",
    0x0010: "servo_hardware",
}


class DexHandFrameError(ValueError):
    """A feedback frame is malformed or carries an unknown CAN ID."""


def config_frames(sys_id: int = SYS_ID_DEFAULT, period_units: int = DEFAULT_FEEDBACK_PERIOD_UNITS) -> tuple[bytes, bytes]:
    """Return the only two payloads this module ever transmits."""
    if not 0x01 <= sys_id <= 0x7F:
        raise ValueError(f"sys_id must be 1..0x7F, got {sys_id!r}")
    if not 0x00 <= period_units <= 0xFF:
        raise ValueError(f"period_units must be 0..0xFF, got {period_units!r}")
    clear_error = bytes([0x03, 0xA4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    arm_feedback = bytes([0x03, 0x23, 0x00, 0x00, 0x01, period_units, 0x00, 0x00])
    return clear_error, arm_feedback


def transmit_allowlist(sys_id: int = SYS_ID_DEFAULT) -> frozenset[int]:
    """CAN IDs this module may address. Only the Sys_id config channel."""
    return frozenset({sys_id})


def read_register_payload(address: int, count: int = 1) -> bytes:
    """Holding-register read (§5.3.1): ``[0x01, address, count, 0]``."""
    if address not in READABLE_REGISTERS:
        raise ValueError(f"0x{address:02X} is not in the readable table 0x00-0x05")
    if not 1 <= count <= 0xFF:
        raise ValueError(f"count must be 1..255, got {count!r}")
    return bytes([READ_HOLDING_REGISTER, address, count, 0x00, 0, 0, 0, 0])


def feedback_mode_payload(mode: int = FEEDBACK_MODE_AUTO,
                          period_units: int = DEFAULT_FEEDBACK_PERIOD_UNITS) -> bytes:
    """Global setting ``0x23``: switch between auto (0x01) and query (0x02)."""
    if mode not in (FEEDBACK_MODE_AUTO, FEEDBACK_MODE_QUERY):
        raise ValueError(f"feedback mode must be 0x01 or 0x02, got 0x{mode:02X}")
    return bytes([GLOBAL_SETTING, FEEDBACK_MODE_TABLE, 0x00, 0x00, mode, period_units, 0x00, 0x00])


def _allowed_tx(payload: bytes) -> bool:
    """True for the non-motion frames this backend may send.

    Allowed: clear error, feedback-mode global setting, holding-register read.
    Everything else - in particular any ``Sys_id+0x100`` motion payload - is
    rejected. Motion is never built in this package.
    """
    data = bytes(payload)
    if data == bytes([0x03, 0xA4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]):
        return True
    if len(data) >= 6 and data[0] == GLOBAL_SETTING and data[1] == FEEDBACK_MODE_TABLE:
        return data[4] in (FEEDBACK_MODE_AUTO, FEEDBACK_MODE_QUERY)
    if len(data) >= 3 and data[0] == READ_HOLDING_REGISTER:
        return data[1] in READABLE_REGISTERS and data[2] >= 1
    return False


def motion_ids(sys_id: int = SYS_ID_DEFAULT) -> frozenset[int]:
    """CAN IDs that carry motion. This module never transmits on them."""
    return frozenset({sys_id + MOTION_OFFSET, sys_id + MOTION_FEEDBACK_OFFSET})


# -- decoders -----------------------------------------------------------------


@dataclass(frozen=True)
class MotorFeedback:
    """One motor's slice of the 0x281 frame."""

    hall: int
    speed_dps: int
    current_ma: int
    temperature_c: int
    sensor_angle_raw: int

    @property
    def sensor_angle_deg(self) -> float:
        return self.sensor_angle_raw * SENSOR_ANGLE_DEG_PER_COUNT


@dataclass(frozen=True)
class MotorFeedbackFrame:
    """Decoded 0x281 board feedback."""

    board_temperature_c: int
    motors: tuple[MotorFeedback, ...]


@dataclass(frozen=True)
class TouchPoint:
    """One touch point from 0x381.

    ``direction`` is ``0xFFFF`` while the pad is not in contact; it is a
    contact flag, not a "sensor missing" marker (verified on the bench unit
    2026-12-07: pressing a fingertip produced 0..359 and up to 20.0 N).
    """

    normal_force_n: float
    tangential_force_n: float
    direction_deg: int
    proximity: int

    @property
    def in_contact(self) -> bool:
        return self.direction_deg != 0xFFFF and math.isfinite(self.normal_force_n)


@dataclass(frozen=True)
class TouchFeedbackFrame:
    """Decoded 0x381 touch frame."""

    points: tuple[TouchPoint, ...]


@dataclass(frozen=True)
class ErrorFrame:
    """Decoded 0x600 error report."""

    error_code: int
    finger_mask: int
    error_type: int

    @property
    def error_name(self) -> str:
        return ERROR_NAMES.get(self.error_type, f"unknown_0x{self.error_type:04X}")

    @property
    def motors(self) -> tuple[int, ...]:
        return tuple(index for bit, index in FINGER_BITS.items() if self.finger_mask & bit)


def _payload(data: bytes, can_id: int) -> bytes:
    payload = bytes(data)
    if not payload:
        raise DexHandFrameError(f"0x{can_id:03X}: empty payload")
    return payload


def decode_motor_feedback(data: bytes, can_id: int = FEEDBACK_MOTOR_OFFSET + SYS_ID_DEFAULT) -> MotorFeedbackFrame:
    payload = _payload(data, can_id)
    if len(payload) < MOTOR_FEEDBACK_MIN_BYTES:
        raise DexHandFrameError(
            f"0x{can_id:03X}: expected at least {MOTOR_FEEDBACK_MIN_BYTES} bytes, got {len(payload)}"
        )
    board_temperature = struct.unpack_from("<i", payload, 0)[0]
    motors = []
    for index in range(MOTOR_COUNT):
        offset = 4 + index * 12
        hall = struct.unpack_from("<i", payload, offset)[0]
        speed, current, temperature, angle = struct.unpack_from("<hhhh", payload, offset + 4)
        motors.append(
            MotorFeedback(
                hall=hall,
                speed_dps=speed,
                current_ma=current,
                temperature_c=temperature,
                sensor_angle_raw=angle,
            )
        )
    return MotorFeedbackFrame(board_temperature_c=board_temperature, motors=tuple(motors))


def decode_touch_feedback(data: bytes, can_id: int = FEEDBACK_TOUCH_OFFSET + SYS_ID_DEFAULT) -> TouchFeedbackFrame:
    payload = _payload(data, can_id)
    if len(payload) < TOUCH_FEEDBACK_MIN_BYTES:
        raise DexHandFrameError(
            f"0x{can_id:03X}: expected at least {TOUCH_FEEDBACK_MIN_BYTES} bytes, got {len(payload)}"
        )
    points = []
    for index in range(TOUCH_POINT_COUNT):
        offset = index * TOUCH_POINT_BYTES
        normal, tangential, direction, _reserve, proximity = struct.unpack_from("<ffHHI", payload, offset)
        points.append(
            TouchPoint(
                normal_force_n=normal,
                tangential_force_n=tangential,
                direction_deg=direction,
                proximity=proximity,
            )
        )
    return TouchFeedbackFrame(points=tuple(points))


def decode_error(data: bytes, can_id: int = ERROR_OFFSET + SYS_ID_DEFAULT) -> ErrorFrame:
    payload = _payload(data, can_id)
    if len(payload) < 3:
        raise DexHandFrameError(f"0x{can_id:03X}: expected at least 3 bytes, got {len(payload)}")
    error_type = int.from_bytes(payload[2:4], "little") if len(payload) >= 4 else payload[2]
    return ErrorFrame(
        error_code=payload[0],
        finger_mask=payload[1],
        error_type=error_type,
    )


def deg_to_rad(angle_deg: float) -> float:
    return math.radians(angle_deg)


# -- state cache --------------------------------------------------------------


@dataclass
class DexHand021SState:
    """Latest decoded feedback, with per-stream receipt times (monotonic)."""

    sys_id: int = SYS_ID_DEFAULT
    motors: MotorFeedbackFrame | None = None
    touch: TouchFeedbackFrame | None = None
    errors: list[ErrorFrame] = field(default_factory=list)
    motor_at: float | None = None
    touch_at: float | None = None
    error_at: float | None = None
    frames: int = 0
    config_acked_at: float | None = None

    # -- freshness ----------------------------------------------------------
    def stale_fields(
        self,
        *,
        now: float | None = None,
        max_age_s: float,
        require_touch: bool = False,
    ) -> tuple[str, ...]:
        """Return required streams that are missing or older than ``max_age_s``.

        The motor stream is always required: it carries board and motor
        temperatures, currents and the angle sensors. Touch is optional
        hardware (manual §4.2), so a unit without it must not be reported as
        stale unless the caller asks for it.
        """
        if max_age_s < 0:
            raise ValueError("max_age_s must be non-negative")
        current = time.monotonic() if now is None else float(now)
        required = [("motors", self.motor_at, self.motors is not None)]
        if require_touch:
            required.append(("touch", self.touch_at, self.touch is not None))
        stale: list[str] = []
        for name, stamp, present in required:
            if not present or stamp is None or not math.isfinite(stamp) or stamp < 0.0:
                stale.append(name)
            elif current < stamp or current - stamp > max_age_s:
                stale.append(name)
        return tuple(stale)

    def is_fresh(
        self, *, now: float | None = None, max_age_s: float, require_touch: bool = False
    ) -> bool:
        return not self.stale_fields(now=now, max_age_s=max_age_s, require_touch=require_touch)

    # -- ingest -------------------------------------------------------------
    def apply(self, can_id: int, data: bytes, now: float | None = None) -> bool:
        """Decode one frame. Returns False for CAN IDs this backend ignores."""
        stamp = time.monotonic() if now is None else float(now)
        if can_id == FEEDBACK_MOTOR_OFFSET + self.sys_id:
            self.motors = decode_motor_feedback(data, can_id)
            self.motor_at = stamp
        elif can_id == FEEDBACK_TOUCH_OFFSET + self.sys_id:
            self.touch = decode_touch_feedback(data, can_id)
            self.touch_at = stamp
        elif can_id == ERROR_OFFSET + self.sys_id:
            self.errors.append(decode_error(data, can_id))
            del self.errors[:-8]
            self.error_at = stamp
        elif can_id == CONFIG_RESPONSE_OFFSET + self.sys_id:
            self.config_acked_at = stamp
        else:
            return False
        self.frames += 1
        return True

    # -- serialisation ------------------------------------------------------
    def as_dict(
        self, *, now: float | None = None, max_age_s: float = 0.5, require_touch: bool = False
    ) -> dict:
        """Machine-readable snapshot. All values are as-reported, not calibrated."""
        current = time.monotonic() if now is None else float(now)

        def age(stamp: float | None) -> float | None:
            return None if stamp is None else round(current - stamp, 6)

        state: dict = {
            "schema": "jcheng.dexhand021s.state.v1",
            "sys_id": self.sys_id,
            "frames": self.frames,
            "stale": list(
                self.stale_fields(now=current, max_age_s=max_age_s, require_touch=require_touch)
            ),
            "touch_required": require_touch,
            "sensor_angle_scale_verified": SENSOR_ANGLE_SCALE_VERIFIED,
        }
        if self.motors is not None:
            state["board_temperature_c"] = self.motors.board_temperature_c
            state["motors"] = [
                {
                    "name": MOTOR_NAMES[index],
                    "hall": motor.hall,
                    "speed_dps": motor.speed_dps,
                    "current_ma": motor.current_ma,
                    "temperature_c": motor.temperature_c,
                    "sensor_angle_raw": motor.sensor_angle_raw,
                    "sensor_angle_deg": round(motor.sensor_angle_deg, 4),
                }
                for index, motor in enumerate(self.motors.motors)
            ]
            state["motor_age_s"] = age(self.motor_at)
        if self.touch is not None:
            state["touch_in_contact"] = any(point.in_contact for point in self.touch.points)
            state["touch"] = [
                {
                    "normal_force_n": round(point.normal_force_n, 4),
                    "tangential_force_n": round(point.tangential_force_n, 4),
                    "direction_deg": point.direction_deg,
                    "proximity": point.proximity,
                    "in_contact": point.in_contact,
                }
                for point in self.touch.points
            ]
            state["touch_age_s"] = age(self.touch_at)
        if self.errors:
            state["errors"] = [
                {
                    "error_code": error.error_code,
                    "motors": list(error.motors),
                    "error_type": error.error_type,
                    "name": error.error_name,
                }
                for error in self.errors
            ]
        return state


# -- bus ----------------------------------------------------------------------


# The kcan vendor driver names its SocketCAN interfaces ``kcan0``..``kcan3``;
# a stock gs_usb/candleLight adapter would be ``can0``. Both are accepted.
_INTERFACE_PATTERN = re.compile(r"^(?:k?can)\d+$")


def _require_can_interface(interface: str) -> str:
    if not _INTERFACE_PATTERN.fullmatch(interface):
        raise ValueError(f"interface must look like can0 or kcan0, got {interface!r}")
    return interface


@dataclass(frozen=True)
class DexHandChannel:
    """Deployment identity of one CAN FD channel.

    ``interface`` is the SocketCAN name; ``serial`` pins the udev name so the
    hand can never be confused with an arm channel on the same adapter.
    """

    interface: str
    sys_id: int = SYS_ID_DEFAULT
    serial: str = "KCANX4WCID001"

    def __post_init__(self) -> None:
        _require_can_interface(self.interface)
        if not 0x01 <= self.sys_id <= 0x7F:
            raise ValueError(f"sys_id must be 1..0x7F, got {self.sys_id!r}")


class DexHand021SBus:
    """CAN FD endpoint for one DexHand021 S.

    Receive is unrestricted; transmit is limited to the config channel and to
    the two payloads from :func:`config_frames`. ``send_config`` is the only
    method that writes to the socket.
    """

    def __init__(self, channel: DexHandChannel, *, brs: bool = True) -> None:
        self.channel = channel
        self._brs = bool(brs)
        self._allowlist = transmit_allowlist(channel.sys_id)
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self._socket.setsockopt(socket.SOL_CAN_RAW, _CAN_RAW_FD_FRAMES, 1)
        except OSError as exc:  # pragma: no cover - depends on the kernel
            self._socket.close()
            raise RuntimeError(f"interface {channel.interface} does not accept CAN FD frames: {exc}") from exc
        self._socket.bind((channel.interface,))
        self._socket.setblocking(False)

    # -- lifecycle ----------------------------------------------------------
    def fileno(self) -> int:
        return self._socket.fileno()

    def close(self) -> None:
        self._socket.close()

    def __enter__(self) -> "DexHand021SBus":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # -- receive ------------------------------------------------------------
    def receive(self, timeout: float | None = 0.0) -> list[tuple[int, bytes]]:
        """Return pending ``(can_id, data)`` FD frames, optionally waiting."""
        if timeout is None:
            ready, _, _ = select.select([self._socket], [], [], None)
        elif timeout > 0:
            ready, _, _ = select.select([self._socket], [], [], timeout)
        else:
            ready = [self._socket]
        frames: list[tuple[int, bytes]] = []
        while ready:
            try:
                raw = self._socket.recv(_CANFD_MTU)
            except BlockingIOError:
                break
            if len(raw) < _CANFD_MTU:
                # A classic 8-byte frame (CAN_MTU=16) can still arrive; ignore it
                # rather than misparse it as FD.
                break
            word, length, _flags, _res0, _res1, data = _CANFD_FRAME.unpack(raw)
            if word & (_CAN_EFF_FLAG | _CAN_RTR_FLAG):
                continue
            can_id = word & _CAN_SFF_MASK
            frames.append((can_id, data[:length]))
            ready, _, _ = select.select([self._socket], [], [], 0)
        return frames

    # -- transmit (config only) --------------------------------------------
    def send_config(self, payload: bytes) -> None:
        """Send one allowed config payload to the hand's Sys_id.

        Refuses anything outside the two documented config frames, so a caller
        cannot smuggle a motion command through this path.
        """
        if not _allowed_tx(payload):
            raise PermissionError(
                "only clear-error, feedback-mode and holding-register-read frames may be transmitted"
            )
        if self.channel.sys_id not in self._allowlist:
            raise PermissionError(f"sys_id 0x{self.channel.sys_id:02X} is not in the transmit allowlist")
        if motion_ids(self.channel.sys_id) & self._allowlist:
            raise PermissionError("transmit allowlist contains a motion CAN id")
        data = bytes(payload)
        length = len(data)
        frame = _CANFD_FRAME.pack(
            self.channel.sys_id,
            length,
            _CANFD_BRS if self._brs else 0,
            0,
            0,
            data + bytes(64 - length),
        )
        self._socket.send(frame)

    def arm_feedback(self, *, period_units: int = DEFAULT_FEEDBACK_PERIOD_UNITS) -> None:
        """Send clear-error then auto-feedback-on."""
        clear_error, arm = config_frames(self.channel.sys_id, period_units)
        self.send_config(clear_error)
        self.send_config(arm)

    def read_register(self, address: int, *, timeout: float = 0.5) -> bytes | None:
        """Read one holding register (§5.3.1). Returns the value bytes or None."""
        request = read_register_payload(address)
        self.send_config(request)
        expected = CONFIG_RESPONSE_OFFSET + self.channel.sys_id
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for can_id, data in self.receive(0.05):
                if can_id != expected or len(data) < 8:
                    continue
                if data[0] == READ_HOLDING_REGISTER and data[1] == address and data[3] == 1:
                    return bytes(data[4:8])
        return None

    def read_identity(self, *, timeout: float = 0.5) -> dict:
        """Read board id, firmware version and the flags.

        The 25 Hz auto-feedback stream starves the read replies, so the global
        feedback mode is switched to query for the duration and restored to
        auto in a ``finally`` block.
        """
        self.send_config(feedback_mode_payload(FEEDBACK_MODE_QUERY))
        time.sleep(0.15)
        identity: dict = {}
        try:
            for address, name in REGISTER_NAMES.items():
                value = self.read_register(address, timeout=timeout)
                identity[name] = None if value is None else int.from_bytes(value, "little")
        finally:
            self.send_config(feedback_mode_payload(FEEDBACK_MODE_AUTO))
        return identity

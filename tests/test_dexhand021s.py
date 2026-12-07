from __future__ import annotations

import json
import math
import struct

import pytest

from jcheng_vendor.dexhand021s import (
    FEEDBACK_MODE_AUTO,
    FEEDBACK_MODE_QUERY,
    READABLE_REGISTERS,
    DEFAULT_FEEDBACK_PERIOD_UNITS,
    ERROR_OFFSET,
    FEEDBACK_MOTOR_OFFSET,
    FEEDBACK_TOUCH_OFFSET,
    MOTOR_NAMES,
    SENSOR_ANGLE_DEG_PER_COUNT,
    SENSOR_ANGLE_SCALE_VERIFIED,
    SYS_ID_DEFAULT,
    DexHand021SBus,
    DexHand021SState,
    DexHandChannel,
    DexHandFrameError,
    config_frames,
    decode_error,
    decode_motor_feedback,
    decode_touch_feedback,
    deg_to_rad,
    feedback_mode_payload,
    motion_ids,
    read_register_payload,
    transmit_allowlist,
)

# Golden frame captured from the bench unit on 2026-12-07 (kcan3, Sys_id 0x01).
# Field layout: board temp i32, then four motors of (hall i32, speed i16,
# current i16, temp i16, angle-sensor i16).
MOTORS_FRAME = bytes.fromhex(
    "2d000000"          # board 45 C
    "ecffffff"          # motor1 hall -20
    "00000000"          # motor1 speed 0, current 0
    "20000d00"          # motor1 temp 32, angle 13
    "2d000000"          # motor2 hall 45
    "00000000"          # motor2 speed 0, current 0
    "21001b00"          # motor2 temp 33, angle 27
    "35000000"          # motor3 hall 53
    "00000000"          # motor3 speed 0, current 0
    "20002000"          # motor3 temp 32, angle 32
    "51050000"          # motor4 hall 1361
    "00000000"          # motor4 speed 0, current 0
    "2500e223"          # motor4 temp 37, angle 9186
    "00000000" "00000000" "00000000"   # padding to 64 bytes
)

TOUCH_FRAME = bytes.fromhex("0000000000000000ffff000000000000" * 3)


def test_decode_motor_feedback_matches_the_bench_capture() -> None:
    frame = decode_motor_feedback(MOTORS_FRAME)

    assert frame.board_temperature_c == 45
    assert [motor.hall for motor in frame.motors] == [-20, 45, 53, 1361]
    assert [motor.temperature_c for motor in frame.motors] == [32, 33, 32, 37]
    assert [motor.sensor_angle_raw for motor in frame.motors] == [13, 27, 32, 9186]
    assert all(motor.speed_dps == 0 for motor in frame.motors)
    assert all(motor.current_ma == 0 for motor in frame.motors)


def test_angle_scale_is_declared_unverified() -> None:
    # The vendor's "data*100" claim has not been checked against a protractor.
    assert SENSOR_ANGLE_SCALE_VERIFIED is False
    assert SENSOR_ANGLE_DEG_PER_COUNT == 0.01
    motor = decode_motor_feedback(MOTORS_FRAME).motors[3]
    assert motor.sensor_angle_raw == 9186
    assert math.isclose(motor.sensor_angle_deg, 91.86)


def test_decode_touch_reports_no_contact_when_idle() -> None:
    # Idle capture from the bench unit: zero force and direction 0xFFFF, which
    # means "not in contact", not "sensor missing" (pressing a fingertip that
    # day produced 0..359 and up to 20.0 N on the same unit).
    frame = decode_touch_feedback(TOUCH_FRAME)

    assert len(frame.points) == 3
    assert not any(point.in_contact for point in frame.points)
    assert all(point.direction_deg == 0xFFFF for point in frame.points)
    assert all(point.normal_force_n == 0.0 for point in frame.points)


def test_decode_touch_detects_contact() -> None:
    pressed = bytearray(TOUCH_FRAME)
    struct.pack_into("<ffHHI", pressed, 0, 7.5, 1.2, 145, 0, 19584882)
    point = decode_touch_feedback(bytes(pressed)).points[0]

    assert point.in_contact
    assert point.normal_force_n == 7.5
    assert point.direction_deg == 145


def test_short_or_empty_frames_are_rejected() -> None:
    with pytest.raises(DexHandFrameError):
        decode_motor_feedback(MOTORS_FRAME[:40])
    with pytest.raises(DexHandFrameError):
        decode_touch_feedback(TOUCH_FRAME[:16])
    with pytest.raises(DexHandFrameError):
        decode_error(b"")


def test_decode_error_maps_finger_bits_and_type() -> None:
    frame = decode_error(bytes([0xEE, 0b0101, 0x08, 0x00]))

    assert frame.error_code == 0xEE
    assert frame.motors == (1, 3)
    assert frame.error_name == "stall_or_overload"


def test_config_frames_are_exactly_the_two_documented_payloads() -> None:
    clear_error, arm = config_frames()

    assert clear_error == bytes([0x03, 0xA4, 0, 0, 0, 0, 0, 0])
    assert arm == bytes([0x03, 0x23, 0x00, 0x00, 0x01, DEFAULT_FEEDBACK_PERIOD_UNITS, 0x00, 0x00])


def test_transmit_allowlist_never_overlaps_the_motion_ids() -> None:
    allow = transmit_allowlist(SYS_ID_DEFAULT)

    assert allow == {SYS_ID_DEFAULT}
    assert not allow & motion_ids(SYS_ID_DEFAULT)
    assert SYS_ID_DEFAULT + 0x100 in motion_ids(SYS_ID_DEFAULT)


def test_register_read_and_mode_payloads_are_built_correctly() -> None:
    assert read_register_payload(0x02) == bytes([0x01, 0x02, 0x01, 0, 0, 0, 0, 0])
    assert feedback_mode_payload(FEEDBACK_MODE_QUERY)[:5] == bytes([0x03, 0x23, 0x00, 0x00, 0x02])
    assert feedback_mode_payload(FEEDBACK_MODE_AUTO)[:5] == bytes([0x03, 0x23, 0x00, 0x00, 0x01])
    with pytest.raises(ValueError):
        read_register_payload(0x6D)          # settings table: write-only
    with pytest.raises(ValueError):
        feedback_mode_payload(0x03)


def test_the_readable_table_is_what_the_manual_documents() -> None:
    assert READABLE_REGISTERS == frozenset({0x00, 0x01, 0x02, 0x03, 0x04, 0x05})


def test_send_config_allows_reads_but_still_refuses_motion() -> None:
    bus = DexHand021SBus.__new__(DexHand021SBus)
    bus.channel = DexHandChannel(interface="kcan3")
    bus._allowlist = transmit_allowlist(bus.channel.sys_id)
    bus._socket = None

    # allowed: clear error, auto/query mode, holding-register read
    for payload in (bytes([0x03, 0xA4, 0, 0, 0, 0, 0, 0]),
                    feedback_mode_payload(FEEDBACK_MODE_QUERY),
                    read_register_payload(0x02)):
        with pytest.raises((PermissionError, AttributeError)):
            # validation passes, then the fake socket is touched and fails
            bus.send_config(payload)

    # rejected before any socket use: every motion mode frame
    for motion in (bytes([0x04, 0x01, 0x64, 0x00, 0, 0, 0, 0]),
                   bytes([0x05, 0x01, 0x64, 0x00, 0x64, 0x00, 0, 0]),
                   bytes([0x06, 0x01, 0x64, 0x00, 0x64, 0x00, 0, 0])):
        with pytest.raises(PermissionError):
            bus.send_config(motion)


def test_send_config_refuses_anything_but_the_config_pair() -> None:
    # No socket is opened: send_config validates the payload before touching it.
    bus = DexHand021SBus.__new__(DexHand021SBus)
    bus.channel = DexHandChannel(interface="kcan3")
    bus._allowlist = transmit_allowlist(bus.channel.sys_id)

    with pytest.raises(PermissionError):
        bus.send_config(bytes([0x04, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]))
    with pytest.raises(PermissionError):
        bus.send_config(b"")


def test_channel_rejects_a_non_can_interface_and_a_bad_sys_id() -> None:
    with pytest.raises(ValueError):
        DexHandChannel(interface="kcan3".replace("kcan", "eth"))
    with pytest.raises(ValueError):
        DexHandChannel(interface="kcan3", sys_id=0x80)


def test_state_ingests_both_streams_and_reports_freshness() -> None:
    state = DexHand021SState()

    assert state.apply(FEEDBACK_MOTOR_OFFSET + SYS_ID_DEFAULT, MOTORS_FRAME, now=100.0)
    assert state.apply(FEEDBACK_TOUCH_OFFSET + SYS_ID_DEFAULT, TOUCH_FRAME, now=100.0)
    assert not state.apply(0x123, b"\x00", now=100.0)

    # Touch is optional hardware, so it is not required by default.
    assert state.stale_fields(now=100.2, max_age_s=0.5) == ()
    assert state.stale_fields(now=100.2, max_age_s=0.5, require_touch=True) == ()
    assert state.stale_fields(now=101.0, max_age_s=0.5) == ("motors",)
    assert set(state.stale_fields(now=101.0, max_age_s=0.5, require_touch=True)) == {"motors", "touch"}

    snapshot = state.as_dict(now=100.2, max_age_s=0.5)
    assert snapshot["schema"] == "jcheng.dexhand021s.state.v1"
    assert snapshot["board_temperature_c"] == 45
    assert [motor["name"] for motor in snapshot["motors"]] == list(MOTOR_NAMES)
    assert snapshot["touch_in_contact"] is False
    assert snapshot["sensor_angle_scale_verified"] is False
    assert json.loads(json.dumps(snapshot)) == snapshot


def test_error_frames_are_capped_and_recorded() -> None:
    state = DexHand021SState()
    for index in range(12):
        state.apply(ERROR_OFFSET + SYS_ID_DEFAULT, bytes([index, 0x01, 0x01, 0x00]), now=float(index))

    assert len(state.errors) == 8
    assert state.errors[-1].error_code == 11


def test_a_unit_without_the_touch_option_is_not_stale() -> None:
    state = DexHand021SState()
    state.apply(FEEDBACK_MOTOR_OFFSET + SYS_ID_DEFAULT, MOTORS_FRAME, now=50.0)

    assert state.touch is None
    assert state.stale_fields(now=50.1, max_age_s=0.5) == ()
    assert state.stale_fields(now=50.1, max_age_s=0.5, require_touch=True) == ("touch",)
    assert state.as_dict(now=50.1, max_age_s=0.5)["touch_required"] is False


def test_deg_to_rad_matches_the_standard_conversion() -> None:
    assert math.isclose(deg_to_rad(180.0), math.pi)

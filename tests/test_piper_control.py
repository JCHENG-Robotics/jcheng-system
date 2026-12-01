"""Golden-frame and allowlist tests for the PiPER write protocol."""

from __future__ import annotations

import struct

import pytest

from jcheng_vendor.piper_control import (
    CAN_ID_GRIPPER,
    CAN_ID_JOINT_12,
    CAN_ID_JOINT_34,
    CAN_ID_JOINT_56,
    CAN_ID_MOTION_CTRL_1,
    CAN_ID_MOTION_CTRL_2,
    CAN_ID_MOTOR_ENABLE,
    PiperControlBus,
    PiperControlError,
    encode_gripper_ctrl,
    encode_joint_targets,
    encode_motion_ctrl_1,
    encode_motion_ctrl_2,
    encode_motor_enable,
    encode_quick_stop,
)


def test_motion_ctrl_1_layout() -> None:
    assert encode_motion_ctrl_1() == bytes.fromhex("00 00 00 00 00 00 00 00")
    assert encode_quick_stop() == bytes.fromhex("01 00 00 00 00 00 00 00")
    assert encode_motion_ctrl_1(0, 0x06, 0) == bytes.fromhex(
        "00 06 00 00 00 00 00 00"
    )


def test_motion_ctrl_2_layout() -> None:
    assert encode_motion_ctrl_2() == bytes.fromhex("01 01 0A 00 00 00 00 00")
    assert encode_motion_ctrl_2(speed_pct=30) == bytes.fromhex(
        "01 01 1E 00 00 00 00 00"
    )
    with pytest.raises(PiperControlError):
        encode_motion_ctrl_2(speed_pct=101)


def test_joint_pair_big_endian() -> None:
    frames = dict(encode_joint_targets((3221, -2397, 0, 34577, 1937, 13447)))
    assert frames[CAN_ID_JOINT_12] == struct.pack(">ii", 3221, -2397)
    assert frames[CAN_ID_JOINT_34] == struct.pack(">ii", 0, 34577)
    assert frames[CAN_ID_JOINT_56] == struct.pack(">ii", 1937, 13447)
    with pytest.raises(PiperControlError):
        encode_joint_targets((0, 0, 0, 0, 0))


def test_motor_enable_layout() -> None:
    assert encode_motor_enable(1) == bytes.fromhex("01 02 00 00 00 00 00 00")
    assert encode_motor_enable(6) == bytes.fromhex("06 02 00 00 00 00 00 00")
    with pytest.raises(PiperControlError):
        encode_motor_enable(7)


class _FakeSocket:
    def __init__(self) -> None:
        self.sent: list[bytes] = []
        self.bound: tuple[str, ...] | None = None
        self.closed = False

    def bind(self, address) -> None:
        self.bound = address

    def setblocking(self, flag: bool) -> None:
        pass

    def send(self, frame: bytes) -> int:
        self.sent.append(frame)
        return len(frame)

    def close(self) -> None:
        self.closed = True


def _bus() -> tuple[PiperControlBus, _FakeSocket]:
    fake = _FakeSocket()
    bus = PiperControlBus("can_follower1", socket_factory=lambda *args: fake)
    return bus, fake


def test_send_allowlist_accepts_the_gripper_and_refuses_unknown_ids() -> None:
    bus, fake = _bus()
    assert bus.send_gripper(0, 1000) == 1
    with pytest.raises(PiperControlError):
        bus.send_frame(0x2A1, bytes(8))
    assert len(fake.sent) == 1
    assert struct.unpack("=I", fake.sent[0][:4])[0] & 0x7FF == CAN_ID_GRIPPER


def test_joint_targets_send_three_frames_in_order() -> None:
    bus, fake = _bus()
    count = bus.send_joint_targets((3221, -2397, 0, 34577, 1937, 13447))
    assert count == 6
    ids = [struct.unpack("=I", frame[:4])[0] & 0x7FF for frame in fake.sent]
    assert ids == [CAN_ID_JOINT_12, CAN_ID_JOINT_34, CAN_ID_JOINT_56]
    bus.hold()
    assert len(fake.sent) == 6
    assert bus.frames_sent == 6


def test_enable_and_mode_frames() -> None:
    bus, fake = _bus()
    assert bus.enable_joints() == 6
    assert len(fake.sent) == 6
    assert {struct.unpack("=I", frame[:4])[0] & 0x7FF for frame in fake.sent} == {
        CAN_ID_MOTOR_ENABLE
    }
    bus.enter_can_mode(10)
    assert struct.unpack("=I", fake.sent[-1][:4])[0] & 0x7FF == CAN_ID_MOTION_CTRL_2
    bus.quick_stop()
    assert struct.unpack("=I", fake.sent[-1][:4])[0] & 0x7FF == CAN_ID_MOTION_CTRL_1
    assert fake.sent[-1][8:10] == b"\x01\x00"


def test_bus_has_no_automatic_estop_exit() -> None:
    # 0x150=0x02 can replay the pending target on this firmware; the bus
    # deliberately exposes only the 0x01 quick stop.
    assert not hasattr(PiperControlBus, "exit_quick_stop")
    assert not hasattr(PiperControlBus, "reset")


def test_gripper_ctrl_layout() -> None:
    assert CAN_ID_GRIPPER == 0x159
    assert encode_gripper_ctrl(0, 0) == bytes.fromhex("00 00 00 00 00 00 01 00")
    assert encode_gripper_ctrl(99500, 1000) == bytes.fromhex(
        "00 01 84 AC 03 E8 01 00"
    )
    assert encode_gripper_ctrl(50000, 500, 0x03, 0xAE) == bytes.fromhex(
        "00 00 C3 50 01 F4 03 AE"
    )
    with pytest.raises(PiperControlError, match="angle"):
        encode_gripper_ctrl(99501, 1000)
    with pytest.raises(PiperControlError, match="effort"):
        encode_gripper_ctrl(0, 5001)
    with pytest.raises(PiperControlError, match="status_code"):
        encode_gripper_ctrl(0, 1000, 0x04)

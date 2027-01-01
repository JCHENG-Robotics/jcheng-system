"""Follower-only bridge tests (fake bus, no hardware)."""

from __future__ import annotations

import time

import pytest

from jcheng_vendor.piper_bridge import PiperCanBridge, follower_channel
from jcheng_vendor.piper_readonly import (
    ARM_STATUS_NORMAL,
    CTRL_MODE_CAN,
    PiperChannel,
    PiperChannelState,
    PiperStatus,
)

FOLLOWER = PiperChannel(
    interface="can_follower1",
    role="follower",
    serial="0042001F4648571220363032",
    usb_path="1-4.4.4",
)
LEADER = PiperChannel(
    interface="can_leader1",
    role="leader",
    serial="002900324148570B20343133",
    usb_path="1-4.4.3",
)


def _state() -> PiperChannelState:
    state = PiperChannelState(
        joints_deg={
            "joint1": 5.271,
            "joint2": 0.0,
            "joint3": 0.0,
            "joint4": 34.577,
            "joint5": 1.962,
            "joint6": 13.438,
        },
        status=PiperStatus(
            ctrl_mode=CTRL_MODE_CAN,
            arm_status=ARM_STATUS_NORMAL,
            mode_feed=0x01,
            teach_status=0x00,
            motion_status=0x00,
            trajectory_num=0x00,
            err_code=0x0000,
        ),
        gripper=None,
        frames=1,
    )
    now = time.monotonic()
    state.status_at = now
    state.joint_seen_at = {name: now for name in state.joints_deg}
    state.last_frame_at = now
    return state


class FakeBus:
    def __init__(self) -> None:
        self.calls: list[object] = []
        self.last_target: tuple[int, ...] | None = None
        self.state = _state()
        self.closed = False

    def enable_joints(self) -> int:
        self.calls.append("enable")
        return 6

    def enter_can_mode(self, speed_pct: int) -> int:
        self.calls.append(("mode", speed_pct))
        return 1

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        self.calls.append(("targets", joints_mdeg))
        self.last_target = joints_mdeg
        return 6

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        self.calls.append(("read", timeout_s))
        return self.state

    def hold(self) -> int:
        self.calls.append("hold")
        return 6

    def quick_stop(self) -> int:
        self.calls.append("quick_stop")
        return 1

    def close(self) -> None:
        self.calls.append("close")
        self.closed = True


def test_bridge_refuses_leader_channel() -> None:
    with pytest.raises(ValueError, match="follower-only"):
        PiperCanBridge(LEADER, bus=FakeBus())


def test_bridge_delegates_follower_frames() -> None:
    bus = FakeBus()
    bridge = PiperCanBridge(FOLLOWER, bus=bus)
    assert bridge.enable_joints() == 6
    assert bridge.enter_can_mode(10) == 1
    assert bridge.send_joint_targets((5271, 0, 0, 34577, 1962, 13438)) == 6
    assert bridge.hold() == 6
    assert bridge.hold_pose((5273, 0, 0, 34501, 1929, 13465)) == 6
    assert bridge.quick_stop() == 1
    assert bus.calls[0] == "enable"
    assert bus.calls[1] == ("mode", 10)
    assert bus.calls[2][0] == "targets"
    assert bus.calls[-1] == "quick_stop"


def test_bridge_caches_last_feedback_state() -> None:
    bus = FakeBus()
    bridge = PiperCanBridge(FOLLOWER, bus=bus)
    assert bridge.state() is None
    state = bridge.read_state(0.1)
    assert state == bus.state
    assert state is not bus.state
    assert bridge.state() is state
    assert ("read", 0.1) in bus.calls


def test_bridge_close_is_idempotent() -> None:
    bus = FakeBus()
    bridge = PiperCanBridge(FOLLOWER, bus=bus)
    bridge.close()
    bridge.close()
    assert bus.closed is True
    assert bus.calls.count("close") == 1


@pytest.mark.parametrize("interface", ["can_arm1", "can_follower1", "can0"])
def test_follower_channel_uses_the_selected_interface(interface: str) -> None:
    channel = follower_channel(interface)
    assert (channel.interface, channel.role) == (interface, "follower")


@pytest.mark.parametrize(
    ("interface", "reason"),
    [
        ("", "no CAN interface selected"),
        ("can", "not a CAN interface name"),
        ("eth0", "not a CAN interface name"),
        ("can_arm1\n", "not a CAN interface name"),
        ("can_arm1_too_long", "not a CAN interface name"),
        ("can_leader1", "teach input"),
    ],
)
def test_follower_channel_refuses(interface: str, reason: str) -> None:
    with pytest.raises(ValueError, match=reason):
        follower_channel(interface)

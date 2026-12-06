"""ROS output adapter tests for the base twist bridge.

These do not start a node: a recording publisher captures the message, so the
test covers the exact wire shape the downstream executor consumes.
"""

from __future__ import annotations

import pytest

pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402

from jcheng_base.base_bridge import RosTwistBaseBridge  # noqa: E402
from jcheng_system_core.errors import ErrorCode, MotionRejected  # noqa: E402


class RecordingPublisher:
    def __init__(self) -> None:
        self.messages: list[TwistStamped] = []

    def publish(self, msg: TwistStamped) -> None:
        self.messages.append(msg)


def _bridge(frame_id: str = "base_link") -> tuple[RecordingPublisher, RosTwistBaseBridge]:
    publisher = RecordingPublisher()
    bridge = RosTwistBaseBridge(
        publisher, lambda: Time(sec=7, nanosec=8), frame_id=frame_id
    )
    return publisher, bridge


def test_twist_message_carries_the_bounded_velocity() -> None:
    publisher, bridge = _bridge()
    bridge.publish_base_twist(0.05, -0.02, 0.3)
    assert len(publisher.messages) == 1
    msg = publisher.messages[0]
    assert isinstance(msg, TwistStamped)
    assert msg.header.frame_id == "base_link"
    assert msg.header.stamp.sec == 7
    assert msg.header.stamp.nanosec == 8
    assert msg.twist.linear.x == pytest.approx(0.05)
    assert msg.twist.linear.y == pytest.approx(-0.02)
    assert msg.twist.linear.z == 0.0
    assert msg.twist.angular.x == 0.0
    assert msg.twist.angular.y == 0.0
    assert msg.twist.angular.z == pytest.approx(0.3)


def test_zero_base_publishes_a_zero_twist() -> None:
    publisher, bridge = _bridge()
    bridge.zero_base()
    msg = publisher.messages[-1]
    assert msg.twist.linear.x == 0.0
    assert msg.twist.linear.y == 0.0
    assert msg.twist.angular.z == 0.0


def test_duty_path_is_refused() -> None:
    _, bridge = _bridge()
    with pytest.raises(MotionRejected) as exc:
        bridge.publish_motor_speeds([0.0, 0.0, 0.0, 0.0])
    assert exc.value.code == ErrorCode.HARDWARE_UNAVAILABLE.value


def test_frame_id_is_required() -> None:
    with pytest.raises(ValueError):
        _bridge(frame_id="  ")

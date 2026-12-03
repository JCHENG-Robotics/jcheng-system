"""ROS-facing base bridges for the intake node.

``RosTwistBaseBridge`` turns the authority-approved base intent into a
``geometry_msgs/TwistStamped`` message on a scoped topic. It is only an
output adapter: lease, deadman, limits and the stop latch stay in
``HardwareAuthority``/``BaseAuthority``. A downstream executor (for example
the VMR chassis bridge) is responsible for its own deadman and for refusing
writes unless it is explicitly enabled.

The bridge never publishes a motor-duty frame. ``publish_motor_speeds`` is
kept as a fail-closed method so a misconfigured duty path cannot silently
reach the robot.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from geometry_msgs.msg import TwistStamped

from jcheng_system_core.errors import ErrorCode, MotionRejected


class RosTwistBaseBridge:
    """Publish bounded base velocity as ``TwistStamped``.

    Parameters are injected so the class can be tested without a node:
    ``publisher`` needs a ``publish(msg)`` method, ``stamp`` returns a
    ``builtin_interfaces/Time`` for the header.
    """

    def __init__(
        self,
        publisher: Any,
        stamp: Callable[[], Any],
        frame_id: str = "base_link",
    ) -> None:
        if not callable(stamp):
            raise TypeError("stamp must be callable")
        if not frame_id.strip():
            raise ValueError("frame_id is required")
        self._publisher = publisher
        self._stamp = stamp
        self._frame_id = frame_id

    def publish_base_twist(
        self, linear_x: float, linear_y: float, angular_z: float
    ) -> None:
        msg = TwistStamped()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = self._frame_id
        msg.twist.linear.x = float(linear_x)
        msg.twist.linear.y = float(linear_y)
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = float(angular_z)
        self._publisher.publish(msg)

    def zero_base(self) -> None:
        self.publish_base_twist(0.0, 0.0, 0.0)

    def publish_motor_speeds(
        self, duty: list[float], now: float | None = None
    ) -> None:
        raise MotionRejected(
            ErrorCode.HARDWARE_UNAVAILABLE,
            "the twist bridge has no motor-duty output",
        )

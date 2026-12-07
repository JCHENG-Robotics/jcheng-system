"""Read-only DexHand021 S ROS 2 node (SocketCAN, no vendor SDK).

Publishes the hand's state in two forms:

``/dexhand021s/joint_states`` (``sensor_msgs/JointState``)
    Four entries: ``finger1``, ``finger2``, ``finger3``, ``rotation``.
    ``position`` is the angle-sensor value converted with the vendor's
    ``data*100`` scale, i.e. degrees = raw / 100. That scale is **not verified
    on hardware** (see ``SENSOR_ANGLE_SCALE_VERIFIED``), so the raw counts are
    also published in the JSON topic.

``/dexhand021s/state`` (``std_msgs/String``, JSON)
    The full decoded frame: board and motor temperatures, hall counts, speeds,
    currents, angle-sensor raw counts, touch points and freshness.

The node never commands motion. Its only transmit path is the hand's
``clear error`` + ``auto feedback on`` configuration pair, re-sent when the
stream stalls (``rearm_after_s``). Motion commands stay in the lease/arbiter
path; the vehicle for them is not in this module.

Parameters
----------
interface        SocketCAN name of the hand's channel, e.g. ``kcan3`` (required)
sys_id           hand address, default 1
publish_rate_hz  state publication rate, default 50
max_age_s        freshness bound for both feedback streams, default 0.5
rearm_after_s    re-send the config pair when the stream is older than this,
                 default 1.0 (0 disables re-arming)
require_touch    treat the touch stream as required, default false (the sensor
                 is an option and most units do not have it)
brs              set the CAN FD bit-rate-switch flag, default true (5 Mbit/s)
"""

from __future__ import annotations

import json
import time

from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .dexhand021s import (
    MOTOR_NAMES,
    DexHand021SBus,
    DexHand021SState,
    DexHandChannel,
    deg_to_rad,
)


class DexHand021SNode(Node):
    def __init__(self, parameter_overrides: list | None = None) -> None:
        super().__init__(
            "jcheng_dexhand021s", parameter_overrides=parameter_overrides or []
        )
        self.declare_parameter("interface", "")
        self.declare_parameter("sys_id", 0x01)
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("max_age_s", 0.5)
        self.declare_parameter("rearm_after_s", 1.0)
        self.declare_parameter("brs", True)
        # Touch is optional hardware (manual §4.2). Set true only on a unit
        # fitted with the sensor, otherwise the freshness check would call a
        # healthy hand stale forever.
        self.declare_parameter("require_touch", False)
        self.declare_parameter("state_topic", "/dexhand021s/state")
        self.declare_parameter("joint_topic", "/dexhand021s/joint_states")

        interface = str(self.get_parameter("interface").value)
        if not interface:
            raise RuntimeError(
                "interface:=<canX> is required; find the hand's channel with "
                "`ip -br link` and confirm it with `candump` before starting"
            )
        self._channel = DexHandChannel(
            interface=interface,
            sys_id=int(self.get_parameter("sys_id").value),
        )
        self._max_age_s = float(self.get_parameter("max_age_s").value)
        self._rearm_after_s = float(self.get_parameter("rearm_after_s").value)
        self._require_touch = bool(self.get_parameter("require_touch").value)
        if self._max_age_s <= 0:
            raise RuntimeError("max_age_s must be positive")

        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        if rate_hz <= 0:
            raise RuntimeError("publish_rate_hz must be positive")

        self._state = DexHand021SState(sys_id=self._channel.sys_id)
        self._bus = DexHand021SBus(
            self._channel, brs=bool(self.get_parameter("brs").value)
        )
        self._joint_pub = self.create_publisher(
            JointState, str(self.get_parameter("joint_topic").value), 10
        )
        self._state_pub = self.create_publisher(
            String, str(self.get_parameter("state_topic").value), 10
        )

        self._last_rearm_at = 0.0
        self._rearm_failures = 0
        self._arm_feedback()
        self._timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f"reading DexHand021 S sys_id=0x{self._channel.sys_id:02X} on "
            f"{self._channel.interface} (CAN FD, config-only TX)"
        )

    # -- lifecycle ----------------------------------------------------------
    def destroy_node(self) -> bool:
        try:
            self._timer.cancel()
        finally:
            self._bus.close()
        return super().destroy_node()

    # -- transmit (config only) --------------------------------------------
    def _arm_feedback(self) -> None:
        self._last_rearm_at = time.monotonic()
        try:
            self._bus.arm_feedback()
        except OSError as exc:
            self._rearm_failures += 1
            if self._rearm_failures in (1, 10) or self._rearm_failures % 100 == 0:
                self.get_logger().warning(
                    f"cannot send feedback-config frames on "
                    f"{self._channel.interface}: {exc} "
                    f"({self._rearm_failures} failures)"
                )

    # -- loop ---------------------------------------------------------------
    def _tick(self) -> None:
        for can_id, data in self._bus.receive(0.0):
            try:
                self._state.apply(can_id, data)
            except ValueError as exc:
                self.get_logger().debug(f"ignoring frame 0x{can_id:03X}: {exc}")

        now = time.monotonic()
        if self._rearm_after_s > 0 and now - self._last_rearm_at >= self._rearm_after_s:
            if self._state.stale_fields(
                now=now, max_age_s=self._max_age_s, require_touch=self._require_touch
            ):
                self._arm_feedback()

        stale = self._state.stale_fields(
            now=now, max_age_s=self._max_age_s, require_touch=self._require_touch
        )
        if stale:
            self.get_logger().warning(
                f"DexHand021 S feedback stale: {', '.join(stale)}",
                throttle_duration_sec=2.0,
            )

        self._publish(now)

    def _publish(self, now: float) -> None:
        stamp = self.get_clock().now().to_msg()

        snapshot = self._state.as_dict(
            now=now, max_age_s=self._max_age_s, require_touch=self._require_touch
        )
        message = String()
        message.data = json.dumps(snapshot, separators=(",", ":"), sort_keys=True)
        self._state_pub.publish(message)

        motors = self._state.motors
        if motors is None:
            return
        joint = JointState()
        joint.header.stamp = stamp
        joint.header.frame_id = self._channel.interface
        joint.name = list(MOTOR_NAMES)
        joint.position = [deg_to_rad(motor.sensor_angle_deg) for motor in motors.motors]
        joint.velocity = [deg_to_rad(motor.speed_dps) for motor in motors.motors]
        # effort is intentionally empty: the 0x281 frame carries motor current,
        # not joint torque, and there is no current-to-torque model on record.
        self._joint_pub.publish(joint)


def main() -> None:
    import rclpy

    rclpy.init()
    node = DexHand021SNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":  # pragma: no cover - console entry point
    main()

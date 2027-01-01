"""PiPER HTTP gateway process (loopback only).

This is the executable form of the merged ``PiperStack``: it serves the same
``/v1/motion/*`` HTTP surface as the M5.2 vendor gateway, backed by the
follower-only PiPER bridge and trajectory executor. It joins no capability or
vendor DDS graph for motion; the ``rclpy`` node exists only for parameters,
logging and process lifecycle.

Safety defaults:

* refuses to start unless ``enable_motion:=true`` (an explicit operator flag);
* refuses to start without a token (parameter or ``JCHENG_PIPER_GATEWAY_TOKEN``);
* refuses to start without an explicit CAN interface (``can_interface`` or
  ``JCHENG_PIPER_CAN_INTERFACE``); there is no default arm;
* starts ``DISARMED`` and needs an explicit arm + lease before any frame;
* binds ``127.0.0.1`` only; the operator reaches it through an SSH tunnel;
* the stop is a software quick stop plus hold, not a physical e-stop.
"""

from __future__ import annotations

import os
from pathlib import Path

from jcheng_system_core.config import find_repo_root
from jcheng_system_core.gateway import GatewayApp, GatewayServer, TickThread
from jcheng_system_core.timebase import Clock
from rclpy.node import Node

from .piper_bridge import CAN_INTERFACE_ENV, PiperCanBridge, follower_channel
from .piper_executor import PiperBridge
from .piper_servo_host import PiperServoStreamHost
from .piper_stack import PiperStack


class PiperGatewayNode(Node):
    def __init__(
        self,
        bridge: PiperBridge | None = None,
        parameter_overrides: list | None = None,
    ) -> None:
        super().__init__(
            "jcheng_piper_gateway", parameter_overrides=parameter_overrides or []
        )
        self.declare_parameter("root", "")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8768)
        self.declare_parameter("token", "")
        self.declare_parameter("enable_motion", False)
        # The one arm this process may move. Empty refuses to start.
        self.declare_parameter("can_interface", "")
        self.declare_parameter("evidence_path", "")
        self.declare_parameter("poll_s", 0.05)
        # "Did the arm reach the commanded pose?" tolerance, in degrees. The
        # deployment default stays the reviewed 0.5; a site raises it only with
        # evidence (see docs/SAFETY.md, settle tolerance).
        self.declare_parameter("settle_tolerance_deg", 0.5)
        # Contact-tolerant probe window, in degrees (0 disables it). A move
        # marked contact_tolerant that is blocked inside this window reports
        # outcome BLOCKED with the measured pose instead of latching
        # MOTION_OUTCOME_UNKNOWN; the insert descent is the only caller.
        self.declare_parameter("contact_max_deg", 0.0)
        # P5 in-process servo stream (opt-in): a target JSON path enables a
        # 20 Hz loop that runs while an operator lease named by the holder
        # owns the arm. The HTTP arm/lease and /v1/motion/stop stay the
        # admission surface.
        self.declare_parameter("servo_stream_target", "")
        self.declare_parameter("servo_stream_cell", "")
        self.declare_parameter("servo_stream_kinematics", "")
        self.declare_parameter("servo_stream_holder", "operator")
        self.declare_parameter("servo_stream_log", "")

        if not bool(self.get_parameter("enable_motion").value):
            raise RuntimeError(
                "motion is disabled; start with enable_motion:=true only in an "
                "operator-authorized session"
            )
        token = str(
            self.get_parameter("token").value
            or os.environ.get("JCHENG_PIPER_GATEWAY_TOKEN", "")
        )
        if not token:
            raise RuntimeError(
                "a gateway token is required (token parameter or "
                "JCHENG_PIPER_GATEWAY_TOKEN)"
            )
        root_value = str(
            self.get_parameter("root").value or os.environ.get("JCHENG_ROOT", "")
        )
        self.root = Path(root_value).expanduser() if root_value else find_repo_root()
        evidence_path = str(self.get_parameter("evidence_path").value or "") or None
        self.clock = Clock()
        can_interface = str(
            self.get_parameter("can_interface").value
            or os.environ.get(CAN_INTERFACE_ENV, "")
        )
        if bridge is None:
            bridge = PiperCanBridge(follower_channel(can_interface))
        self.stack = PiperStack.build(
            self.root,
            bridge,
            clock=self.clock,
            evidence_path=evidence_path,
            settle_tolerance_deg=float(
                self.get_parameter("settle_tolerance_deg").value
            ),
            contact_max_deg=float(
                self.get_parameter("contact_max_deg").value
            ),
        )
        self.app = GatewayApp(self.stack, token)
        self._host = str(self.get_parameter("host").value)
        self._port = int(self.get_parameter("port").value)
        self._poll_s = max(0.01, float(self.get_parameter("poll_s").value))
        self.ticker: TickThread | None = None
        self.server: GatewayServer | None = None
        self.servo_stream: PiperServoStreamHost | None = None
        self.get_logger().info(
            "PiPER gateway configured: DISARMED, follower "
            f"{can_interface or 'an injected bridge'}, HTTP {self._host}:{self._port}"
        )

    def start(self) -> None:
        # Fail closed before serving: the first measured state must be readable.
        self.stack.sync_state()
        self.ticker = TickThread(self.stack, self._poll_s)
        self.ticker.start()
        self.server = GatewayServer(self.app, self._host, self._port)
        self.server.start()
        target = str(self.get_parameter("servo_stream_target").value or "")
        if target:
            cell = str(self.get_parameter("servo_stream_cell").value or "")
            if not cell:
                raise RuntimeError(
                    "servo_stream_target requires servo_stream_cell")
            kinematics = str(
                self.get_parameter("servo_stream_kinematics").value or "")
            if not kinematics:
                kinematics = str(self.root / "configs" / "robots" / "piper_x"
                                 / "kinematics.yaml")
            holder = str(self.get_parameter("servo_stream_holder").value)
            self.servo_stream = PiperServoStreamHost(
                self.stack,
                self.stack.arbiter.servo,
                target_path=target,
                cell_path=cell,
                holder=holder,
                kinematics_path=kinematics,
                log_path=(str(self.get_parameter("servo_stream_log").value)
                          or None),
            )
            self.create_timer(0.05, self._servo_stream_tick)
            self.get_logger().info(
                "in-process servo stream enabled: target {} holder {} "
                "(a lease held by {} starts the 20 Hz loop)".format(
                    target, holder, holder))
        self.get_logger().info(
            f"PiPER gateway serving on http://{self._host}:{self.server.port}; "
            "arm and lease are required before any motion"
        )

    def _servo_stream_tick(self) -> None:
        if self.servo_stream is not None:
            self.servo_stream.tick()

    def stop(self) -> None:
        if self.servo_stream is not None:
            self.servo_stream.close()
            self.servo_stream = None
        if self.server is not None:
            self.server.stop()
            self.server = None
        if self.ticker is not None:
            self.ticker.stop()
            self.ticker = None

    def destroy_node(self) -> bool:
        self.stop()
        return super().destroy_node()


def main() -> int:
    import rclpy

    rclpy.init(args=None)
    node = None
    try:
        node = PiperGatewayNode()
        node.start()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

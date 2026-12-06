"""Integration probe for the accepted base-intent path (no motion).

Runs `jcheng_base_intake` in-process with the gateway's own LeaseManager
injected (the documented `lease_source=gateway` composition). A valid envelope
must reach `/jcheng/base/exec` as a bounded twist; a stop must produce a zero
twist; a released lease must not.

The VMR executor is NOT started, so nothing can reach the chassis. This test
is opt-in because it uses live DDS on domain 42:

    ROS_DOMAIN_ID=42 JCHENG_RUN_ACCEPT_PATH=1 \
      python3 -m pytest -q tests_ros/test_base_accept_path.py
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import TwistStamped  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from jcheng_base.node import BaseIntakeNode  # noqa: E402
from jcheng_system_core.authority import LeaseManager  # noqa: E402
from jcheng_system_core.config import load_contract  # noqa: E402
from jcheng_system_core.timebase import Clock  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
INTENT_TOPIC = "/jcheng/intent/base"
EXEC_TOPIC = "/jcheng/base/exec"

pytestmark = [
    pytest.mark.skipif(
        os.environ.get("JCHENG_RUN_ACCEPT_PATH") != "1",
        reason="set JCHENG_RUN_ACCEPT_PATH=1 to run the live accept-path probe",
    ),
    pytest.mark.skipif(
        os.environ.get("ROS_DOMAIN_ID") != "42",
        reason="the base intake requires ROS_DOMAIN_ID=42",
    ),
]


def _wait(predicate, timeout_s: float, interval_s: float = 0.05) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval_s)
    return False


def _is_zero(msg: TwistStamped) -> bool:
    return (
        abs(msg.twist.linear.x) < 1e-9
        and abs(msg.twist.linear.y) < 1e-9
        and abs(msg.twist.angular.z) < 1e-9
    )


def _envelope(contract, lease_id: str, seq: int, *, vx: float = 0.05) -> str:
    return json.dumps({
        "schema": "jcheng.mobile.base_intent.v1",
        "lease_id": lease_id,
        "holder": "jcheng-mobile",
        "command_id": f"{lease_id}:accept-path:{seq}",
        "seq": seq,
        "stamp_ns": time.monotonic_ns(),
        "frame": "base_link",
        "linear": {"x": vx, "y": 0.0},
        "angular": {"z": 0.0},
        "duty_limit": 0.5,
        "contract": contract.to_dict(),
    })


def test_accepted_intent_reaches_exec_as_bounded_twist_then_stops() -> None:
    contract = load_contract(ROOT / "configs" / "contract.yaml")
    clock = Clock()
    manager = LeaseManager(contract.version, clock)

    # Acquire before the node is constructed so the lease timestamps (manager
    # clock) are behind the node's own monotonic clock. Both clocks are
    # process-local monotonic offsets; a 2 s deadman absorbs the construction
    # delay.
    lease = manager.acquire(
        holder="jcheng-mobile",
        scope="base",
        mode="exclusive",
        priority=100,
        ttl_ms=30_000,
        deadman_required=True,
        contract=contract.version,
        deadman_ms=2_000,
    )

    rclpy.init(args=[
        "--ros-args",
        "-p", "enabled:=true",
        "-p", "lease_source:=gateway",
        "-p", "base_bridge:=ros_twist",
        "-p", f"root:={ROOT}",
    ])
    intake = None
    probe = None
    executor = None
    spin_thread = None
    try:
        intake = BaseIntakeNode(shared_lease_view=manager)
        assert intake.lease_origin == "gateway"

        probe = rclpy.create_node("accept_path_probe")
        publisher = probe.create_publisher(String, INTENT_TOPIC, 10)
        received: list[TwistStamped] = []
        probe.create_subscription(
            TwistStamped, EXEC_TOPIC, received.append, 10
        )

        executor = MultiThreadedExecutor()
        executor.add_node(intake)
        executor.add_node(probe)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        assert _wait(lambda: publisher.get_subscription_count() > 0, 5.0)

        publisher.publish(
            String(data=_envelope(contract.version, lease.lease_id, 1))
        )
        assert _wait(
            lambda: any(not _is_zero(msg) for msg in received), 3.0
        ), "accepted intent never produced a non-zero exec twist"
        twist = next(msg for msg in received if not _is_zero(msg))
        assert twist.header.frame_id == "base_link"
        assert twist.twist.linear.x == pytest.approx(0.05, abs=1e-6)
        assert twist.twist.linear.y == pytest.approx(0.0, abs=1e-9)
        assert twist.twist.angular.z == pytest.approx(0.0, abs=1e-9)

        received.clear()
        intake.intake.stop("accept-path", "probe complete")
        assert _wait(
            lambda: any(_is_zero(msg) for msg in received), 3.0
        ), "stop did not produce a zero exec twist"

        received.clear()
        assert manager.release(lease.lease_id, holder="jcheng-mobile")
        publisher.publish(
            String(data=_envelope(contract.version, lease.lease_id, 2))
        )
        time.sleep(0.5)
        assert not any(not _is_zero(msg) for msg in received), (
            "a released lease still produced a non-zero exec twist"
        )
    finally:
        if executor is not None:
            executor.shutdown()
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        if intake is not None:
            intake.destroy_node()
        if probe is not None:
            probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

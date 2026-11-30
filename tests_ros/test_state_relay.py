"""ROS two-context test for the telemetry state relay.

A source publisher joins the privileged telemetry domain (41), the relay
copies each ``RobotState``, and a subscriber on the capability domain 42 must
receive identical fields, including ``truth``/``verification`` and the header
stamp (no relabel, no re-stamp).
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from jcheng_interfaces.msg import RobotState

from jcheng_system_core.state_relay import StateRelayConfig, load_state_relay_config

from jcheng_telemetry.state_relay import StateRelay, main

SOURCE_DOMAIN = 41
SINK_DOMAIN = 42
TOPIC = "/jcheng/telemetry/state"


def _qos() -> QoSProfile:
    return QoSProfile(
        depth=10,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def _state() -> RobotState:
    message = RobotState()
    message.header.stamp.sec = 1234
    message.header.stamp.nanosec = 567890
    message.header.frame_id = "base_link"
    message.seq = 7
    message.source = "jcheng_telemetry"
    message.fresh = True
    message.joint_names = ["joint1", "joint2"]
    message.chain_ids = ["arm", "arm"]
    message.positions = [0.1, -0.2]
    message.velocities = [0.01, -0.02]
    message.gripper_position = 0.05
    message.profile_hash = "sha256:" + "a" * 64
    message.truth = "measured"
    message.verification = "bus"
    return message


@pytest.fixture()
def relay():
    instance = StateRelay(
        StateRelayConfig(SOURCE_DOMAIN, SINK_DOMAIN, TOPIC, 10)
    )
    instance.start()
    try:
        yield instance
    finally:
        instance.stop()


def test_shipped_config_relays_state_to_domain_42(root: Path) -> None:
    config = load_state_relay_config(root / "configs" / "state_relay.yaml")
    assert config.source_domain_id == 0
    assert config.sink_domain_id == 42
    assert config.topic == "/jcheng/telemetry/state"


def test_relay_rejects_a_bad_config_before_joining_any_domain(tmp_path: Path) -> None:
    path = tmp_path / "relay.yaml"
    path.write_text("source_domain_id: 43\nsink_domain_id: 42\n", encoding="utf-8")
    assert main(["--config", str(path)]) == 2


def test_relay_copies_the_state_across_domains(relay) -> None:
    source_context = Context()
    sink_context = Context()
    rclpy.init(context=source_context, domain_id=SOURCE_DOMAIN)
    rclpy.init(context=sink_context, domain_id=SINK_DOMAIN)
    source_node = Node("state_relay_test_source", context=source_context)
    sink_node = Node("state_relay_test_sink", context=sink_context)
    source_executor = SingleThreadedExecutor(context=source_context)
    sink_executor = SingleThreadedExecutor(context=sink_context)
    source_executor.add_node(source_node)
    sink_executor.add_node(sink_node)
    received = []
    publisher = source_node.create_publisher(RobotState, TOPIC, _qos())
    sink_node.create_subscription(RobotState, TOPIC, received.append, _qos())
    threads = [
        threading.Thread(target=source_executor.spin, name="test-source", daemon=True),
        threading.Thread(target=sink_executor.spin, name="test-sink", daemon=True),
    ]
    for thread in threads:
        thread.start()
    try:
        message = _state()
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not received:
            publisher.publish(message)
            time.sleep(0.1)
        assert received, "relay did not deliver RobotState to domain 42"
        forwarded = received[0]
        assert forwarded.header.stamp.sec == 1234
        assert forwarded.header.stamp.nanosec == 567890
        assert forwarded.header.frame_id == "base_link"
        assert forwarded.seq == 7
        assert forwarded.source == "jcheng_telemetry"
        assert forwarded.fresh
        assert list(forwarded.joint_names) == ["joint1", "joint2"]
        assert list(forwarded.positions) == [0.1, -0.2]
        assert forwarded.gripper_position == 0.05
        assert forwarded.truth == "measured"
        assert forwarded.verification == "bus"
        assert relay.forwarded >= 1
        assert relay.truth_counts.get("measured", 0) >= 1
        assert relay.last_truth == "measured"
    finally:
        source_executor.shutdown()
        sink_executor.shutdown()
        for thread in threads:
            thread.join(timeout=2.0)
        source_node.destroy_node()
        sink_node.destroy_node()
        if rclpy.ok(context=source_context):
            rclpy.shutdown(context=source_context)
        if rclpy.ok(context=sink_context):
            rclpy.shutdown(context=sink_context)

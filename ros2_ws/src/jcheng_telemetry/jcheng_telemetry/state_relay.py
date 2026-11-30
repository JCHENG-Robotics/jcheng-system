"""Two-context state relay: telemetry domain -> capability domain 42.

Copies ``RobotState`` messages unchanged: header stamp, seq, source, truth and
verification all stay as the telemetry node published them. It never relabels
a ``commanded``/``timed`` sample as ``measured``; capability consumers enforce
their own freshness and truth checks.

The relay joins the telemetry domain and domain 42 with two independent rclpy
contexts in one process. It publishes nothing else and has no lease or motion
authority.
"""

from __future__ import annotations

import argparse
import sys
import threading
from pathlib import Path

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


class StateRelay:
    """Copy ``RobotState`` from the telemetry domain to domain 42."""

    def __init__(self, config: StateRelayConfig) -> None:
        self._config = config
        self._source_context = Context()
        self._sink_context = Context()
        rclpy.init(context=self._source_context, domain_id=config.source_domain_id)
        rclpy.init(context=self._sink_context, domain_id=config.sink_domain_id)
        self._source_node = Node("jcheng_state_relay_source", context=self._source_context)
        self._sink_node = Node("jcheng_state_relay_sink", context=self._sink_context)
        qos = QoSProfile(
            depth=config.qos_depth,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = self._sink_node.create_publisher(
            RobotState, config.topic, qos
        )
        self._source_node.create_subscription(
            RobotState, config.topic, self._forward, qos
        )
        self._source_executor = SingleThreadedExecutor(context=self._source_context)
        self._sink_executor = SingleThreadedExecutor(context=self._sink_context)
        self._source_executor.add_node(self._source_node)
        self._sink_executor.add_node(self._sink_node)
        self._threads = [
            threading.Thread(
                target=self._source_executor.spin, name="state-relay-source", daemon=True
            ),
            threading.Thread(
                target=self._sink_executor.spin, name="state-relay-sink", daemon=True
            ),
        ]
        self._started = False
        self._stopped = False
        self._forwarded = 0
        self._truth_counts: dict[str, int] = {}
        self._last_truth = "unknown"
        self._warned_non_measured = False
        self._source_node.get_logger().info(
            "state relay ready: domain {} -> {} topic {}".format(
                config.source_domain_id,
                config.sink_domain_id,
                config.topic,
            )
        )

    def _forward(self, message: RobotState) -> None:
        self._publisher.publish(message)
        self._forwarded += 1
        truth = str(message.truth or "unknown")
        self._truth_counts[truth] = self._truth_counts.get(truth, 0) + 1
        self._last_truth = truth
        if truth != "measured" and not self._warned_non_measured:
            self._warned_non_measured = True
            self._source_node.get_logger().warning(
                "relaying a non-measured state (truth={}); consumers must "
                "refuse it".format(truth)
            )

    @property
    def forwarded(self) -> int:
        return self._forwarded

    @property
    def truth_counts(self) -> dict[str, int]:
        return dict(self._truth_counts)

    @property
    def last_truth(self) -> str:
        return self._last_truth

    def start(self) -> None:
        if self._started or self._stopped:
            return
        for thread in self._threads:
            thread.start()
        self._started = True

    def wait(self) -> None:
        for thread in self._threads:
            thread.join()

    def stop(self) -> None:
        if self._stopped:
            return
        self._stopped = True
        self._source_executor.shutdown()
        self._sink_executor.shutdown()
        for thread in self._threads:
            thread.join(timeout=2.0)
        self._source_node.destroy_node()
        self._sink_node.destroy_node()
        if rclpy.ok(context=self._source_context):
            rclpy.shutdown(context=self._source_context)
        if rclpy.ok(context=self._sink_context):
            rclpy.shutdown(context=self._sink_context)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", required=True, help="state relay YAML config"
    )
    args, _unknown = parser.parse_known_args(argv)
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        config = load_state_relay_config(Path(args.config))
    except (OSError, ValueError) as exc:
        print(f"state relay config error: {exc}", file=sys.stderr)
        return 2
    relay = StateRelay(config)
    relay.start()
    try:
        relay.wait()
    except KeyboardInterrupt:
        pass
    finally:
        relay.stop()
    return 0


__all__ = ["StateRelay", "main", "parse_args"]

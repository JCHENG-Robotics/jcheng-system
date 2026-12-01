"""R3e2 loopback: Python StreamingSession <-> real C++ executor node.

This test starts `jcheng_rt_executor` on an isolated domain, drives it through
`configure`/`activate`, and uses rclpy to implement the `ExecutorPort`. It
covers the two boundary behaviours that unit tests cannot:

1. plan -> the C++ core executes -> `completed` report -> COMPLETED;
2. hold -> the C++ core applies the epoch barrier -> hold ack -> ABORTED.

It is test-only: no production runtime, VLA or teleop producer is wired.
Run it with the workspace sourced:

    colcon build --packages-select jcheng_rt_executor_msgs jcheng_rt_executor
    source install/setup.bash
    python3 -m pytest -q tests_ros/test_streaming_loopback.py
"""

from __future__ import annotations

import array
import os
import shutil
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

try:
    from jcheng_rt_executor_msgs.msg import ExecutionPlan as PlanMsg  # noqa: E402
    from jcheng_rt_executor_msgs.msg import ExecutionReport as ReportMsg  # noqa: E402
    from jcheng_rt_executor_msgs.msg import HoldCommand as HoldMsg  # noqa: E402
    from jcheng_rt_executor_msgs.msg import Segment as SegmentMsg  # noqa: E402
except Exception:  # pragma: no cover - exercised only without a built workspace
    pytest.skip(
        "jcheng_rt_executor_msgs is not importable; build the workspace first",
        allow_module_level=True,
    )

from jcheng_system_core.streaming_session import (  # noqa: E402
    ExecutionReport,
    PlanSegment,
    StreamingOutcome,
    StreamingSession,
)

DOMAIN_ID = "187"
NODE_NAME = "jcheng_rt_executor"
PLAN_TOPIC = f"/{NODE_NAME}/plan"
HOLD_TOPIC = f"/{NODE_NAME}/hold"
REPORT_TOPIC = f"/{NODE_NAME}/report"
CHANGE_STATE_SRV = f"/{NODE_NAME}/change_state"

STATE_NAMES = {0: "IDLE", 1: "EXECUTING", 2: "HOLD", 3: "FAULT"}


def _qos() -> QoSProfile:
    return QoSProfile(
        depth=10,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.RELIABLE,
    )


def _arr(values, width: int) -> array.array:
    if values:
        return array.array("d", values)
    return array.array("d", [0.0] * width)


class RosPort:
    """ExecutorPort backed by rclpy publishers; reports feed the session."""

    def __init__(self, node: Node) -> None:
        self._node = node
        self.session: StreamingSession | None = None
        self._plan_pub = node.create_publisher(PlanMsg, PLAN_TOPIC, _qos())
        self._hold_pub = node.create_publisher(HoldMsg, HOLD_TOPIC, _qos())
        self._report_sub = node.create_subscription(
            ReportMsg, REPORT_TOPIC, self._on_report, _qos()
        )

    def send_plan(self, plan) -> bool:
        msg = PlanMsg()
        msg.plan_id = plan.plan_id
        msg.executor_epoch = plan.epoch
        msg.chain_id = plan.chain_id
        msg.start_time_ns = plan.start_time_ns
        msg.commit_horizon_ns = plan.commit_horizon_ns
        for segment in plan.segments:
            out = SegmentMsg()
            out.t0_ns = segment.t0_ns
            out.t1_ns = segment.t1_ns
            width = len(segment.q0)
            out.q0 = _arr(segment.q0, width)
            out.q1 = _arr(segment.q1, width)
            out.v0 = _arr(segment.v0, width)
            out.v1 = _arr(segment.v1, width)
            out.a0 = _arr(segment.a0, width)
            out.a1 = _arr(segment.a1, width)
            msg.segments.append(out)
        self._plan_pub.publish(msg)
        return True

    def send_hold(self, epoch: int, reason: str) -> bool:
        msg = HoldMsg()
        msg.executor_epoch = epoch
        msg.reason = 1  # REASON_OPERATOR
        self._hold_pub.publish(msg)
        return True

    def _on_report(self, msg: ReportMsg) -> None:
        if self.session is None:
            return
        self.session.on_report(
            ExecutionReport(
                plan_id=msg.plan_id,
                epoch=msg.executor_epoch,
                state=STATE_NAMES.get(msg.state, "UNKNOWN"),
                applied_segment=msg.applied_segment,
                underrun=bool(msg.underrun),
                completed=bool(msg.completed),
                hold_applied_epoch=msg.hold_applied_epoch,
                fault_code=msg.fault_code,
            )
        )


def _spin_until(node: Node, predicate, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if predicate():
            return True
    return False


def _transition(node: Node, client, transition_id: int) -> None:
    request = ChangeState.Request()
    request.transition.id = transition_id
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    response = future.result()
    assert response is not None and response.success, f"transition {transition_id} failed"


def _package_available() -> bool:
    if shutil.which("ros2") is None:
        return False
    try:
        completed = subprocess.run(
            ["ros2", "pkg", "prefix", "jcheng_rt_executor"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return completed.returncode == 0


@pytest.fixture(scope="module")
def executor():
    if not _package_available():
        pytest.skip("jcheng_rt_executor is not built; run colcon build first")

    os.environ["ROS_DOMAIN_ID"] = DOMAIN_ID
    if not rclpy.ok():
        rclpy.init()

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = DOMAIN_ID
    process = subprocess.Popen(
        ["ros2", "run", "jcheng_rt_executor", "executor_node"],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    node = Node("streaming_loopback_test")
    client = node.create_client(ChangeState, CHANGE_STATE_SRV)
    if not client.wait_for_service(timeout_sec=10.0):
        output = ""
        if process.poll() is not None:
            output = process.communicate(timeout=2)[0] or ""
        process.terminate()
        node.destroy_node()
        rclpy.shutdown()
        pytest.fail(f"executor lifecycle service never appeared\n{output}")

    _transition(node, client, Transition.TRANSITION_CONFIGURE)
    _transition(node, client, Transition.TRANSITION_ACTIVATE)

    try:
        yield node
    finally:
        try:
            _transition(node, client, Transition.TRANSITION_DEACTIVATE)
        except Exception:
            pass
        try:
            _transition(node, client, Transition.TRANSITION_CLEANUP)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3)


def _session(executor: Node, initial_epoch: int) -> tuple[StreamingSession, RosPort]:
    port = RosPort(executor)
    session = StreamingSession(
        port,
        time.monotonic,
        chain_id="l",
        plan_prefix="loop",
        initial_epoch=initial_epoch,
    )
    port.session = session
    return session, port


def test_plan_completes(executor: Node) -> None:
    session, _port = _session(executor, initial_epoch=100)
    start_ns = time.monotonic_ns() + 200_000_000
    plan = session.plan(
        [PlanSegment(0, 50_000_000, (0.0,) * 7, (0.01,) * 7)],
        start_time_ns=start_ns,
    )

    assert _spin_until(executor, lambda: session.poll() is not None, 3.0), "no terminal report"
    assert session.terminal is StreamingOutcome.COMPLETED
    assert session.terminal_plan_id == plan.plan_id


def test_hold_aborts(executor: Node) -> None:
    session, _port = _session(executor, initial_epoch=200)
    start_ns = time.monotonic_ns() + 200_000_000
    plan = session.plan(
        [PlanSegment(0, 500_000_000, (0.0,) * 7, (0.02,) * 7)],
        start_time_ns=start_ns,
    )

    assert _spin_until(executor, lambda: session.last_report is not None, 1.0), "no report"
    hold_epoch = session.hold("OPERATOR")
    assert hold_epoch > plan.epoch

    assert _spin_until(executor, lambda: session.poll() is not None, 2.0), "no hold terminal"
    assert session.terminal is StreamingOutcome.ABORTED
    assert session.terminal_plan_id == plan.plan_id
    assert session.last_report is not None
    assert session.last_report.hold_applied_epoch == hold_epoch

"""R3e2 loopback: Python StreamingSession <-> real C++ executor node.

This test starts `jcheng_rt_executor` on an isolated domain, drives it through
`configure`/`activate`, and uses the production `RosExecutorPort` from
`jcheng_runtime.streaming_port`. It covers the two boundary behaviours that
unit tests cannot:

1. plan -> the C++ core executes -> `completed` report -> COMPLETED;
2. hold -> the C++ core applies the epoch barrier -> hold ack -> ABORTED.

It is test-only: no production runtime, VLA or teleop producer is wired.
Run it with the workspace sourced:

    colcon build --packages-select jcheng_rt_executor_msgs jcheng_rt_executor
    source install/setup.bash
    python3 -m pytest -q tests_ros/test_streaming_loopback.py
"""

from __future__ import annotations

import os
import shutil
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from rclpy.node import Node  # noqa: E402

try:
    from jcheng_runtime.streaming_port import RosExecutorPort  # noqa: E402
    from jcheng_system_core.streaming_session import (  # noqa: E402
        PlanSegment,
        StreamingOutcome,
        StreamingSession,
    )
except Exception:  # pragma: no cover - exercised only without a built workspace
    pytest.skip(
        "jcheng_rt_executor_msgs/jcheng_runtime is not importable; build the workspace first",
        allow_module_level=True,
    )

DOMAIN_ID = "187"
NODE_NAME = "jcheng_rt_executor"
CHANGE_STATE_SRV = f"/{NODE_NAME}/change_state"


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


def _session(executor: Node, initial_epoch: int) -> StreamingSession:
    port = RosExecutorPort(executor)
    session = StreamingSession(
        port,
        time.monotonic,
        chain_id="l",
        plan_prefix="loop",
        initial_epoch=initial_epoch,
    )
    port.bind_session(session)
    return session


def test_plan_completes(executor: Node) -> None:
    session = _session(executor, initial_epoch=100)
    start_ns = time.monotonic_ns() + 200_000_000
    plan = session.plan(
        [PlanSegment(0, 50_000_000, (0.0,) * 7, (0.01,) * 7)],
        start_time_ns=start_ns,
    )

    assert _spin_until(executor, lambda: session.poll() is not None, 3.0), "no terminal report"
    assert session.terminal is StreamingOutcome.COMPLETED
    assert session.terminal_plan_id == plan.plan_id


def test_hold_aborts(executor: Node) -> None:
    session = _session(executor, initial_epoch=200)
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

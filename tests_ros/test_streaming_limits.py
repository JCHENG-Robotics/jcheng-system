"""R3e3 node limit smoke: the C++ node rejects an out-of-range plan.

Starts a fresh executor node with the limit parameters enabled and checks:

1. a plan outside the joint range is rejected and reported as FAULT;
2. a plan inside the range, velocity and acceleration limits completes.

A fresh node per test avoids a latched fault from the previous case leaking into
the next session. The test is skipped when the workspace is not built.
"""

from __future__ import annotations

import os
import shutil
import signal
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
except Exception:  # pragma: no cover - only without a built workspace
    pytest.skip(
        "jcheng_rt_executor_msgs/jcheng_runtime is not importable; build the workspace first",
        allow_module_level=True,
    )

DOMAIN_ID = "188"
NODE_NAME = "jcheng_rt_executor"
CHANGE_STATE_SRV = f"/{NODE_NAME}/change_state"

PARAMS_YAML = """\
/**:
  ros__parameters:
    backend: fake
    q_min: [-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0]
    q_max: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
    v_max: 1.0
    a_max: 10.0
"""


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


def _stop_executor(process: subprocess.Popen) -> None:
    """Stop `ros2 run` and the executor it spawned.

    `ros2 run` waits on the executable without forwarding SIGTERM, so killing
    only the launcher leaves the C++ node alive on the test domain and the next
    fixture instance competes with its stale `change_state` service. The child
    runs in its own session, so signal the whole process group.
    """
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=3)
    if process.stdout is not None:
        process.stdout.close()


@pytest.fixture()
def limited_executor(tmp_path):
    if not _package_available():
        pytest.skip("jcheng_rt_executor is not built; run colcon build first")

    os.environ["ROS_DOMAIN_ID"] = DOMAIN_ID
    if not rclpy.ok():
        rclpy.init()

    params = tmp_path / "limits.yaml"
    params.write_text(PARAMS_YAML, encoding="utf-8")
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = DOMAIN_ID
    process = subprocess.Popen(
        [
            "ros2",
            "run",
            "jcheng_rt_executor",
            "executor_node",
            "--ros-args",
            "--params-file",
            str(params),
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )

    node = Node("streaming_limits_test")
    client = node.create_client(ChangeState, CHANGE_STATE_SRV)
    if not client.wait_for_service(timeout_sec=10.0):
        output = ""
        if process.poll() is not None:
            output = process.communicate(timeout=2)[0] or ""
        _stop_executor(process)
        node.destroy_node()
        rclpy.shutdown()
        pytest.fail(f"executor lifecycle service never appeared\n{output}")

    try:
        _transition(node, client, Transition.TRANSITION_CONFIGURE)
        _transition(node, client, Transition.TRANSITION_ACTIVATE)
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
        _stop_executor(process)


def _session(executor: Node, initial_epoch: int) -> StreamingSession:
    port = RosExecutorPort(executor)
    session = StreamingSession(
        port,
        time.monotonic,
        chain_id="l",
        plan_prefix="limits",
        initial_epoch=initial_epoch,
    )
    port.bind_session(session)
    return session


def test_out_of_range_plan_is_rejected(limited_executor: Node) -> None:
    session = _session(limited_executor, initial_epoch=100)
    session.plan(
        [PlanSegment(0, 50_000_000, (0.0,) * 7, (2.0,) * 7)],
        start_time_ns=time.monotonic_ns() + 200_000_000,
    )

    assert _spin_until(
        limited_executor, lambda: session.poll() is not None, 2.0
    ), "no rejection report"
    assert session.terminal is StreamingOutcome.FAULT


def test_valid_plan_completes(limited_executor: Node) -> None:
    session = _session(limited_executor, initial_epoch=200)
    session.plan(
        [PlanSegment(0, 1_000_000_000, (0.0,) * 7, (0.5,) * 7)],
        start_time_ns=time.monotonic_ns() + 200_000_000,
    )

    assert _spin_until(
        limited_executor, lambda: session.poll() is not None, 4.0
    ), "no completion report"
    assert session.terminal is StreamingOutcome.COMPLETED

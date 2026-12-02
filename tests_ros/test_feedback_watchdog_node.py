"""R3f: a zero-stamp feedback message must not refresh the watchdog.

The node used to substitute ``steady_now_ns()`` when ``stamp_ns == 0``. A
publisher that repeats a cached sample with a zero stamp could then keep the
watchdog alive forever. The only valid input is a new, positive stamp; a
configured ``require_feedback=true`` node must instead expire and report FAULT.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from jcheng_rt_executor_msgs.msg import ExecutionReport, JointFeedback  # noqa: E402
from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402

DOMAIN_ID = "189"
NODE_NAME = "jcheng_rt_executor"
CHANGE_STATE_SRV = f"/{NODE_NAME}/change_state"
REPORT_TOPIC = f"/{NODE_NAME}/report"
FEEDBACK_TOPIC = f"/{NODE_NAME}/feedback"

PARAMS_YAML = """\
/**:
  ros__parameters:
    backend: fake
    require_feedback: true
    feedback_timeout_ms: 500
"""


def _spin_until(node: Node, predicate, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if predicate():
            return True
    return predicate()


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


def _feedback(stamp_ns: int) -> JointFeedback:
    message = JointFeedback()
    message.q = [0.0] * 7
    message.v = [0.0] * 7
    message.stamp_ns = int(stamp_ns)
    message.quality = 1
    return message


@pytest.fixture()
def feedback_executor(tmp_path):
    if not _package_available():
        pytest.skip("jcheng_rt_executor is not built; run colcon build first")

    os.environ["ROS_DOMAIN_ID"] = DOMAIN_ID
    if not rclpy.ok():
        rclpy.init()

    params = tmp_path / "feedback.yaml"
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

    node = Node("feedback_watchdog_test")
    states: list[int] = []
    node.create_subscription(
        ExecutionReport,
        REPORT_TOPIC,
        lambda msg: states.append(int(msg.state)),
        10,
    )
    publisher = node.create_publisher(
        JointFeedback,
        FEEDBACK_TOPIC,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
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
        # Let discovery settle with a real positive stamp, then activate. The
        # old node would restamp the zero messages below with the receiver
        # clock and stay alive; the fixed node keeps this pre-activation stamp
        # and must expire it.
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            publisher.publish(_feedback(time.monotonic_ns()))
            rclpy.spin_once(node, timeout_sec=0.01)
        _transition(node, client, Transition.TRANSITION_ACTIVATE)
        yield node, publisher, states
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


def test_zero_stamp_expires_and_faults(feedback_executor) -> None:
    node, publisher, states = feedback_executor
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and 3 not in states:
        publisher.publish(_feedback(0))
        rclpy.spin_once(node, timeout_sec=0.01)

    assert 3 in states, f"executor did not fault on zero-stamp feedback: {states}"

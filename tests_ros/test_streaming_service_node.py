"""R3e3c node wiring: service conversion, AR5 chain selection, no hardware."""

from __future__ import annotations

import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
from jcheng_interfaces.srv import AcquireLease, ArmSystem  # noqa: E402
from jcheng_rt_executor_msgs.msg import Segment  # noqa: E402
from jcheng_rt_executor_msgs.srv import SubmitStreamingPlan  # noqa: E402

from jcheng_runtime.conversions import contract_to_msg  # noqa: E402
from jcheng_runtime.node import RuntimeNode  # noqa: E402


@pytest.fixture()
def runtime(root: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("JCHENG_ROOT", str(root))
    if not rclpy.ok():
        rclpy.init(
            args=[
                "--ros-args",
                "-p",
                "robot:=ar5",
                "-p",
                "streaming_executor:=true",
            ]
        )
    node = RuntimeNode()
    try:
        yield node
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _arm(node: RuntimeNode) -> None:
    node.stack.sync_state()
    request = ArmSystem.Request()
    request.operator_id = "pytest"
    request.checklist_hash = "checklist"
    request.confirm_phrase = node.stack.safety.limits.arm_confirm_phrase
    request.contract = contract_to_msg(node.stack.version)
    request.profile_hash = node.stack.profile.profile_hash
    response = node._arm(request, ArmSystem.Response())
    assert response.armed, response.message


def _lease(node: RuntimeNode) -> str:
    request = AcquireLease.Request()
    request.holder = "pytest"
    request.scope = "arm"
    request.mode = "exclusive"
    request.priority = 100
    request.ttl_ms = 30_000
    request.deadman_required = False
    request.contract = contract_to_msg(node.stack.version)
    response = node._acquire(request, AcquireLease.Response())
    assert response.granted, response.message
    return response.lease.lease_id


def _zeros() -> list[float]:
    return [0.0] * 7


def _request(lease_id: str, *, chain: str = "left", intent: str = "node-1"):
    request = SubmitStreamingPlan.Request()
    request.lease_id = lease_id
    request.holder = "pytest"
    request.intent_id = intent
    request.source = "pytest"
    request.chain_id = chain
    request.start_time_ns = time.monotonic_ns() + 100_000_000
    segment = Segment()
    segment.t0_ns = 0
    segment.t1_ns = 50_000_000
    segment.q0 = _zeros()
    segment.q1 = [0.01] * 7
    segment.v0 = _zeros()
    segment.v1 = _zeros()
    segment.a0 = _zeros()
    segment.a1 = _zeros()
    request.segments = [segment]
    return request


def test_node_accepts_ar5_left_chain(runtime: RuntimeNode) -> None:
    _arm(runtime)
    lease_id = _lease(runtime)
    assert runtime.streaming_service is not None

    response = runtime._submit_streaming(
        _request(lease_id), SubmitStreamingPlan.Response()
    )

    assert response.accepted, response.message
    session = runtime.streaming_service.active_session
    assert session is not None and session.active_plan is not None
    assert session.active_plan.chain_id == "left"


def test_node_rejects_unknown_chain(runtime: RuntimeNode) -> None:
    _arm(runtime)
    lease_id = _lease(runtime)

    response = runtime._submit_streaming(
        _request(lease_id, chain="middle"), SubmitStreamingPlan.Response()
    )

    assert not response.accepted
    assert "unknown chain" in response.message

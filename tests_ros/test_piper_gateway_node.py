"""PiPER HTTP gateway node tests (fake bridge, loopback server)."""

from __future__ import annotations

import json
from pathlib import Path
import urllib.request

import pytest
import rclpy
from rclpy.parameter import Parameter

from jcheng_vendor.piper_gateway_node import PiperGatewayNode

from test_piper_runtime import FakeBridge

TOKEN = "piper-gateway-test-token"


@pytest.fixture()
def gateway(root: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("JCHENG_ROOT", str(root))
    monkeypatch.delenv("JCHENG_PIPER_GATEWAY_TOKEN", raising=False)
    if not rclpy.ok():
        rclpy.init()
    node = PiperGatewayNode(
        bridge=FakeBridge(),
        parameter_overrides=[
            Parameter("enable_motion", value=True),
            Parameter("token", value=TOKEN),
            Parameter("port", value=0),
        ],
    )
    try:
        yield node
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _headers() -> dict[str, str]:
    return {"authorization": f"Bearer {TOKEN}", "content-type": "application/json"}


def test_gateway_refuses_to_start_without_the_motion_flag(
    root: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("JCHENG_ROOT", str(root))
    if not rclpy.ok():
        rclpy.init()
    try:
        with pytest.raises(RuntimeError, match="motion is disabled"):
            PiperGatewayNode(bridge=FakeBridge())
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_gateway_refuses_to_start_without_a_token(
    root: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("JCHENG_ROOT", str(root))
    monkeypatch.delenv("JCHENG_PIPER_GATEWAY_TOKEN", raising=False)
    if not rclpy.ok():
        rclpy.init()
    try:
        with pytest.raises(RuntimeError, match="token"):
            PiperGatewayNode(
                bridge=FakeBridge(),
                parameter_overrides=[
                    Parameter("enable_motion", value=True),
                    Parameter("token", value=""),
                ],
            )
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_gateway_serves_health_on_loopback(gateway: PiperGatewayNode) -> None:
    gateway.start()
    try:
        assert gateway.server is not None
        with urllib.request.urlopen(
            f"http://127.0.0.1:{gateway.server.port}/v1/health", timeout=2.0
        ) as response:
            payload = json.load(response)
        assert payload["capabilities"] == ["hardware"]
    finally:
        gateway.stop()


def test_gateway_app_executes_a_trajectory(gateway: PiperGatewayNode) -> None:
    gateway.stack.arm()
    lease = gateway.stack.lease()
    command = gateway.stack.command(lease.lease_id)
    status, payload = gateway.app.handle(
        "POST",
        "/v1/motion/execute",
        _headers(),
        json.dumps(command.to_dict()).encode(),
    )
    assert status == 200, payload
    assert payload["outcome"] == "COMPLETED"
    assert payload["bus_verified"] is True

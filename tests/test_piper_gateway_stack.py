"""HTTP composition over the PiPER trajectory executor (offline fake bridge)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import MotionRejected
from jcheng_system_core.gateway import GatewayApp
from jcheng_system_core.models import MotionCommand
from jcheng_vendor.piper_stack import PiperStack

from test_piper_executor import FakePiperBridge

ROOT = Path(__file__).resolve().parents[1]
TOKEN = "piper-stack-token"


def _headers() -> dict[str, str]:
    return {"authorization": f"Bearer {TOKEN}", "content-type": "application/json"}


def _stack() -> tuple[PiperStack, FakePiperBridge, GatewayApp]:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    bridge = FakePiperBridge(profile)
    stack = PiperStack.build(ROOT, bridge)
    return stack, bridge, GatewayApp(stack, TOKEN)


def test_health_advertises_hardware() -> None:
    _, _, app = _stack()
    status, payload = app.handle("GET", "/v1/health", {})
    assert status == 200
    assert payload["capabilities"] == ["hardware"]
    assert app.ws_hello()["mode"] == "hardware"


def test_validate_accepts_a_joint_trajectory() -> None:
    stack, _, app = _stack()
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id)
    status, payload = app.handle(
        "POST",
        "/v1/motion/validate",
        _headers(),
        json.dumps(command.to_dict()).encode(),
    )
    assert status == 200, payload
    assert payload["approved"] is True
    assert payload["report"]["point_count"] == 2


def _schema_shaped_command(stack: PiperStack, lease) -> dict:
    """The Studio v0.9 command shape: no non-contract ``holder`` field."""
    payload = stack.command(lease.lease_id).to_dict()
    payload.pop("holder", None)
    assert "holder" not in payload
    return payload


def test_validate_accepts_schema_shaped_command_without_holder() -> None:
    stack, _, app = _stack()
    stack.arm()
    lease = stack.lease()
    status, payload = app.handle(
        "POST",
        "/v1/motion/validate",
        _headers(),
        json.dumps(_schema_shaped_command(stack, lease)).encode(),
    )
    assert status == 200, payload
    assert payload["approved"] is True, payload


def test_validate_rejects_wrong_explicit_holder() -> None:
    stack, _, app = _stack()
    stack.arm()
    lease = stack.lease()
    command = _schema_shaped_command(stack, lease)
    command["holder"] = "mallory"
    status, payload = app.handle(
        "POST", "/v1/motion/validate", _headers(), json.dumps(command).encode()
    )
    assert status == 200, payload
    assert payload["approved"] is False
    assert payload["reason_code"] == "NOT_LEASE_HOLDER"


def test_execute_accepts_schema_shaped_command_without_holder() -> None:
    stack, bridge, app = _stack()
    stack.arm()
    lease = stack.lease()
    status, payload = app.handle(
        "POST",
        "/v1/motion/execute",
        _headers(),
        json.dumps(_schema_shaped_command(stack, lease)).encode(),
    )
    assert status == 200, payload
    assert payload["outcome"] == "COMPLETED", payload
    assert payload["bus_verified"] is True
    assert bridge.sent


def test_execute_over_http_reaches_the_piper_executor() -> None:
    stack, bridge, app = _stack()
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id)
    status, payload = app.handle(
        "POST",
        "/v1/motion/execute",
        _headers(),
        json.dumps(command.to_dict()).encode(),
    )
    assert status == 200, payload
    assert payload["outcome"] == "COMPLETED"
    assert payload["bus_verified"] is True
    assert bridge.sent
    assert bridge.joints["joint1"] > 0.0


def _servo_command(stack, lease):
    state = stack.hardware.state()
    target = list(state.positions)
    target[0] += 0.02
    return MotionCommand.from_dict(
        {
            "intent_id": "servo-http",
            "idempotency_key": "servo-http",
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": "servo-http-test",
            "kind": "SERVO",
            "profile": "pose",
            "contract": stack.version.to_dict(),
            "joint_names": list(stack.profile.joint_names),
            "target_positions": target,
            "duration_s": 0.1,
            "max_velocity_rad_s": 0.5,
            "verify_bus": True,
            "require_measured_state": True,
        }
    )


def test_validate_accepts_servo() -> None:
    stack, _, app = _stack()
    stack.arm()
    lease = stack.lease()
    status, payload = app.handle(
        "POST",
        "/v1/motion/validate",
        _headers(),
        json.dumps(_servo_command(stack, lease).to_dict()).encode(),
    )
    assert status == 200, payload
    assert payload["approved"] is True


def test_execute_servo_over_http() -> None:
    stack, bridge, app = _stack()
    stack.arm()
    lease = stack.lease()
    before = bridge.joints["joint1"]
    status, payload = app.handle(
        "POST",
        "/v1/motion/execute",
        _headers(),
        json.dumps(_servo_command(stack, lease).to_dict()).encode(),
    )
    assert status == 200, payload
    assert payload["outcome"] == "COMPLETED", payload
    assert payload["bus_verified"] is True
    assert bridge.joints["joint1"] > before


def test_stop_reports_request_accepted_unverified() -> None:
    stack, bridge, app = _stack()
    stack.arm()
    status, payload = app.handle(
        "POST",
        "/v1/motion/stop",
        _headers(),
        json.dumps({"operator_id": "operator", "reason": "test stop"}).encode(),
    )
    assert status == 200, payload
    assert payload["accepted"] is True
    assert payload["confirmation"] == "request_accepted"
    assert payload["physical_stop"] == "unverified"
    assert bridge.quick_stops == 0
    assert bridge.hold_poses >= 1


def test_stack_latches_the_non_certified_supplementary_stop() -> None:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    bridge = FakePiperBridge(profile, arm_status=1)
    stack = PiperStack.build(ROOT, bridge)
    with pytest.raises(MotionRejected):
        stack.sync_state()
    with pytest.raises(MotionRejected):
        stack.sync_state()
    state = stack.safety.current_state()
    assert state.stop_latched is True
    assert "SAFETY_FAULT" in state.violation_codes
    assert (
        sum("supplementary stop (non-certified" in item for item in state.violations)
        == 1
    )
    assert any("may sag" in item for item in state.violations)
    assert any(
        "0x150=2" in item and "0x471" in item for item in state.violations
    )


def test_stack_latches_a_generic_arm_fault_without_the_supplementary_label() -> None:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    bridge = FakePiperBridge(profile, arm_status=2)
    stack = PiperStack.build(ROOT, bridge)
    with pytest.raises(MotionRejected):
        stack.sync_state()
    state = stack.safety.current_state()
    assert state.stop_latched is True
    assert all("supplementary stop" not in item for item in state.violations)
    assert any("arm_status=0x02" in item for item in state.violations)


def test_state_route_reports_measured_piper_joints() -> None:
    stack, _, app = _stack()
    stack.arm()
    status, payload = app.handle("GET", "/v1/state", _headers())
    assert status == 200, payload
    assert payload["joint_names"] == stack.profile.joint_names
    assert payload["truth"] == "measured"
    assert payload["verification"] == "bus"
    assert len(payload["positions"]) == len(stack.profile.joint_names)


def test_gripper_over_http_reaches_the_gateway_hardware() -> None:
    stack, bridge, app = _stack()
    stack.arm()
    lease = stack.lease(scope="gripper")
    command = MotionCommand.from_dict(
        {
            "intent_id": "gateway-gripper",
            "idempotency_key": "gateway-gripper",
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": "test",
            "kind": "GRIPPER",
            "profile": "gripper",
            "contract": stack.version.to_dict(),
            "gripper": {
                "position_rad": 0.0,
                "max_velocity_rad_s": 0.05,
                "duration_s": 0.1,
                "verify_bus": True,
            },
            "verify_bus": True,
            "require_measured_state": True,
        }
    )
    status, payload = app.handle(
        "POST", "/v1/motion/validate", _headers(),
        json.dumps(command.to_dict()).encode(),
    )
    assert status == 200 and payload["approved"], payload
    status, payload = app.handle(
        "POST", "/v1/motion/execute", _headers(),
        json.dumps(command.to_dict()).encode(),
    )
    assert status == 200, payload
    assert payload["outcome"] == "COMPLETED", payload
    assert bridge.gripper_sent == [(0, 1000, 0x01, 0x00)]


def test_settle_tolerance_defaults_to_the_reviewed_half_degree() -> None:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    stack = PiperStack.build(ROOT, FakePiperBridge(profile))
    assert stack.arbiter.trajectory.tolerance_deg == pytest.approx(0.5)


def test_settle_tolerance_is_configurable_for_a_site() -> None:
    """A site may raise the 'did we arrive' tolerance with its own evidence.

    2026-12-04: with 0.5 the executor aborted a slow descent on a j5 reading of
    1.17 deg; the Orin ran a session-local 0.8 and still aborted at 0.84 deg
    while the TCP was 0.28 mm from target. The value must therefore be a
    parameter, not a constant, but the reviewed default stays 0.5.
    """
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    stack = PiperStack.build(
        ROOT, FakePiperBridge(profile), settle_tolerance_deg=1.0
    )
    assert stack.arbiter.trajectory.tolerance_deg == pytest.approx(1.0)


@pytest.mark.parametrize("value", [0.0, -0.1])
def test_settle_tolerance_rejects_non_positive(value: float) -> None:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )
    with pytest.raises(ValueError):
        PiperStack.build(
            ROOT, FakePiperBridge(profile), settle_tolerance_deg=value
        )

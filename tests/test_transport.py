"""Transport MVE tests: cell target -> base TCP -> plan -> gateway."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.gateway import GatewayApp
from jcheng_system_core.kinematics import (
    ArmChain,
    inverse,
    limits_from_profile,
    make_transform,
    tcp_pose,
    tool_from_offset,
)
from jcheng_system_core.models import ContractVersion
from jcheng_system_core.transport import (
    CellRegistry,
    CellTarget,
    GatewayClient,
    TransportError,
    build_command,
    plan_transport,
)
from jcheng_vendor.piper_stack import PiperStack

from test_piper_executor import FakePiperBridge

ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
CHAIN_PATH = ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"
CELL_PATH = ROOT / "tests" / "fixtures" / "piper_cell.yaml"
TOOL = tool_from_offset(0.150)
TOKEN = "transport-mve-token"
A_DEG = (0.663, 107.141, -68.033, 56.387, 0.468, 1.908)


@pytest.fixture(scope="module")
def profile() -> RobotProfile:
    return RobotProfile.from_file(PROFILE_PATH)


@pytest.fixture(scope="module")
def chain() -> ArmChain:
    return ArmChain.from_file(CHAIN_PATH)


@pytest.fixture(scope="module")
def registry() -> CellRegistry:
    return CellRegistry.from_file(CELL_PATH)


def _target() -> CellTarget:
    center = np.array([0.3845, 0.0, 0.009])
    return CellTarget.from_dict(
        {
            "frame_id": "board",
            "center_m": center.tolist(),
            "transform": make_transform(np.eye(3), center).tolist(),
            "stamp": "2026-11-30T09:53:49+00:00",
            "reprojection_rms_px": 0.113,
            "samples": 1,
        }
    )


def _lifted_start(profile: RobotProfile, chain: ArmChain) -> list[float]:
    """A reachable pose 12 cm above the table, from the A calibration pose."""
    anchor = [math.radians(value) for value in A_DEG]
    lifted = tcp_pose(chain, anchor, TOOL)
    lifted[:3, 3] = [0.34, 0.0, 0.12]
    result = inverse(
        chain, lifted, anchor, limits_from_profile(profile), tool=TOOL
    )
    return list(result.positions)


def test_cell_registry_parses_and_composes(registry: CellRegistry) -> None:
    assert registry.cell_id == "cell_piper_x_20261130"
    cell_from_base = registry.transform("cell", "base_link")
    assert np.allclose(cell_from_base[:3, 3], [-0.056, 0.0, 0.01058])
    tool = registry.tool("tcp_left")
    assert tool.parent == "flange_link"
    assert tool.matrix[2, 3] == pytest.approx(0.150)
    assert registry.tool("tcp_left").verification == "Unverified"


def test_cell_registry_rejects_a_non_rigid_matrix() -> None:
    raw = {
        "cell": {"id": "bad", "root_frame": "cell", "base_frame": "base_link"},
        "transforms": [
            {
                "parent": "cell",
                "child": "base_link",
                "matrix": np.diag([2.0, 1.0, 1.0, 1.0]).tolist(),
            }
        ],
    }
    with pytest.raises(TransportError, match="orthonormal"):
        CellRegistry.from_dict(raw)


def test_cell_target_parses_and_checks_consistency() -> None:
    target = _target()
    assert target.frame_id == "board"
    assert np.allclose(target.center_m, [0.3845, 0.0, 0.009])
    assert np.allclose(target.normal, [0.0, 0.0, 1.0])
    with pytest.raises(TransportError, match="disagree"):
        CellTarget.from_dict(
            {
                "center_m": [0.4, 0.0, 0.009],
                "transform": make_transform(
                    np.eye(3), [0.3845, 0.0, 0.009]
                ).tolist(),
            }
        )
    # center_m is the median over samples and transform is the best frame;
    # a sub-millimetre difference is the normal static-target spread.
    median = CellTarget.from_dict(
        {
            "center_m": [0.3849, 0.0, 0.009],
            "transform": make_transform(
                np.eye(3), [0.3845, 0.0, 0.009]
            ).tolist(),
        }
    )
    assert np.allclose(median.center_m, [0.3849, 0.0, 0.009])


def test_plan_transport_to_the_hover(
    profile: RobotProfile, chain: ArmChain, registry: CellRegistry
) -> None:
    start = _lifted_start(profile, chain)
    result = plan_transport(
        profile, chain, registry, _target(), start, steps=6
    )
    # The cell origin is 56 mm ahead of base_link on a 10.58 mm spacer; a
    # cell-frame hover must be mapped through the inverse (base_from_cell).
    assert np.allclose(
        result.goal_tcp[:3, 3], [0.4405, 0.0, 0.04842], atol=1e-6
    )
    assert result.cell_verification == "Partially verified"
    assert result.tool_verification == "Unverified"
    assert result.plan.joint_names == tuple(profile.joint_names)
    assert result.plan.max_position_error_m <= 5e-4
    assert result.plan.points[0].positions == pytest.approx(start)
    assert result.plan.duration_s > 0.0


def test_plan_transport_rejects_a_downward_target(
    profile: RobotProfile, chain: ArmChain, registry: CellRegistry
) -> None:
    flipped = make_transform(
        np.diag([1.0, -1.0, -1.0]), [0.3845, 0.0, 0.009]
    )
    target = CellTarget.from_dict(
        {
            "center_m": [0.3845, 0.0, 0.009],
            "transform": flipped.tolist(),
        }
    )
    with pytest.raises(TransportError, match="normal must point up"):
        plan_transport(
            profile, chain, registry, target, _lifted_start(profile, chain)
        )


def test_plan_transport_rejects_a_start_below_the_table(
    profile: RobotProfile, chain: ArmChain, registry: CellRegistry
) -> None:
    anchor = [math.radians(value) for value in A_DEG]
    with pytest.raises(TransportError, match="clearance"):
        plan_transport(profile, chain, registry, _target(), anchor)


def test_plan_transport_rejects_a_missing_tool(
    profile: RobotProfile, chain: ArmChain
) -> None:
    raw = {
        "cell": {
            "id": "no_tools",
            "root_frame": "cell",
            "base_frame": "base_link",
        },
        "transforms": [
            {
                "parent": "cell",
                "child": "base_link",
                "matrix": np.eye(4).tolist(),
            }
        ],
        "tools": [],
    }
    registry = CellRegistry.from_dict(raw)
    with pytest.raises(TransportError, match="no tool"):
        plan_transport(
            profile, chain, registry, _target(), _lifted_start(profile, chain)
        )


def test_gateway_client_round_trip(
    profile: RobotProfile, chain: ArmChain, registry: CellRegistry
) -> None:
    start = _lifted_start(profile, chain)
    bridge = FakePiperBridge(profile)
    bridge.joints = {
        name: math.degrees(value) for name, value in zip(profile.joint_names, start)
    }
    stack = PiperStack.build(ROOT, bridge)
    stack.arm()
    app = GatewayApp(stack, TOKEN)

    def request(method, path, payload, headers):
        body = json.dumps(payload).encode() if payload is not None else b""
        return app.handle(method, path, dict(headers), body)

    client = GatewayClient("http://transport-mve.test", TOKEN, request=request)
    contract_data = client.contract()
    contract = ContractVersion.from_dict(contract_data["contract"])
    assert contract_data["profile_hash"] == profile.profile_hash
    state = client.state()
    assert state["truth"] == "measured"
    assert state["fresh"] is True
    assert state["joint_names"] == profile.joint_names

    result = plan_transport(
        profile, chain, registry, _target(), state["positions"], steps=6
    )
    lease = client.acquire_lease("operator", contract)
    command = build_command(
        result.plan,
        contract=contract,
        lease_id=lease["lease_id"],
        holder="operator",
        max_velocity_rad_s=0.1,
        expected_profile_hash=profile.profile_hash,
    )
    report = client.validate(command)
    assert report["approved"] is True, report
    assert report["report"]["point_count"] == len(result.plan.points)
    outcome = client.execute(command)
    assert outcome["outcome"] == "COMPLETED", outcome
    after = client.state()
    final_tcp = tcp_pose(
        chain, after["positions"], registry.tool("tcp_left").matrix
    )
    error_mm = float(
        np.linalg.norm(final_tcp[:3, 3] - result.goal_tcp[:3, 3])
    ) * 1e3
    assert error_mm <= 5.0, f"post-state TCP error {error_mm:.2f} mm"
    assert bridge.sent
    client.release_lease(lease["lease_id"], "operator")


def test_offline_script_prints_a_plan(
    profile: RobotProfile, chain: ArmChain, tmp_path: Path
) -> None:
    target = _target()
    target_path = tmp_path / "target.json"
    target_path.write_text(
        json.dumps(
            {
                "frame_id": target.frame_id,
                "center_m": target.center_m.tolist(),
                "transform": target.transform.tolist(),
                "stamp": target.stamp,
                "samples": target.samples,
            }
        ),
        encoding="utf-8",
    )
    start = _lifted_start(profile, chain)
    completed = subprocess.run(
        [
            sys.executable,
            str(ROOT / "deploy" / "piper-cell" / "transport_mve.py"),
            "--target", str(target_path),
            "--cell", str(CELL_PATH),
            "--start-joints", *[repr(value) for value in start],
            "--json",
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(completed.stdout)
    assert payload["cell_id"] == "cell_piper_x_20261130"
    assert payload["plan"]["joint_names"] == profile.joint_names
    assert payload["plan"]["points"][0]["positions"] == pytest.approx(start)

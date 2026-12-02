"""ROS-free Cartesian planner tests: chain, IK, paths and the safety gate."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from jcheng_system_core.config import RobotProfile, load_contract
from jcheng_system_core.kinematics import (
    ArmChain,
    KinematicsError,
    Workspace,
    inverse,
    limits_from_profile,
    make_transform,
    plan_line,
    plan_pose,
    tcp_pose,
    tool_from_offset,
)
from jcheng_system_core.models import MotionCommand, RobotState
from jcheng_system_core.safety import SafetyLimits, SafetySupervisor
from jcheng_system_core.timebase import Clock

ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
CHAIN_PATH = ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"
TOOL = tool_from_offset(0.150)

# 2026-11-30 cell touch points: measured joints and the recorded base_link
# fingertips (jcheng-perception evidence/calibration_20261130_cell_frame/).
TOUCH_POINTS = {
    "A": ((0.663, 107.141, -68.033, 56.387, 0.468, 1.908),
          (0.356, 0.0026, -0.01318)),
    "B": ((0.524, 145.256, -134.808, 80.542, 0.649, 0.0),
          (0.5458, 0.0029, -0.01108)),
    "C": ((-28.668, 114.343, -79.512, 57.918, 1.497, -30.175),
          (0.3568, -0.2006, -0.01188)),
    "D": ((30.679, 114.311, -79.541, 59.141, 0.0, 34.092),
          (0.3475, 0.2061, -0.01178)),
}
START = (0.2, 0.6, -0.7, 0.4, 0.2, 0.1)
WORKSPACE = Workspace(
    lower=(0.0, -0.35, 0.0),
    upper=(0.70, 0.35, 0.40),
    table_offset_m=0.01058,
    table_clearance_m=0.005,
)


@pytest.fixture(scope="module")
def profile() -> RobotProfile:
    return RobotProfile.from_file(PROFILE_PATH)


@pytest.fixture(scope="module")
def chain() -> ArmChain:
    return ArmChain.from_file(CHAIN_PATH)


@pytest.fixture(scope="module")
def limits(profile: RobotProfile):
    return limits_from_profile(profile)


def _above_table_target(chain: ArmChain, start=START) -> np.ndarray:
    target = tcp_pose(chain, start, TOOL)
    target[:3, 3] += np.array([0.04, 0.0, 0.03])
    return target


def test_chain_matches_the_profile(profile: RobotProfile, chain: ArmChain) -> None:
    assert chain.joints == tuple(profile.joint_names)
    assert chain.source is not None
    assert chain.source["urdf_sha256"] == profile.source_hashes["urdf"]


def test_fk_reproduces_the_cell_touch_points(chain: ArmChain) -> None:
    for name, (degrees, recorded) in TOUCH_POINTS.items():
        joints = [math.radians(value) for value in degrees]
        fingertip = tcp_pose(chain, joints, TOOL)[:3, 3]
        error_mm = float(np.linalg.norm(fingertip - np.array(recorded))) * 1e3
        assert error_mm <= 0.5, f"point {name}: {error_mm:.3f} mm"


def test_ik_recovers_a_reachable_pose(chain: ArmChain, limits) -> None:
    target = tcp_pose(chain, START, TOOL)
    seed = [value + 0.05 for value in START]
    result = inverse(chain, target, seed, limits, tool=TOOL)
    assert result.position_error_m <= 5e-4
    assert result.rotation_error_rad <= 8.7e-3
    for name, value in zip(chain.joints, result.positions):
        lower, upper = limits[name]
        assert lower <= value <= upper


def test_plan_line_builds_a_bounded_trajectory(
    profile: RobotProfile, chain: ArmChain, limits
) -> None:
    target = _above_table_target(chain)
    plan = plan_line(chain, START, target, limits, WORKSPACE, tool=TOOL, steps=6)
    assert len(plan.points) == 7
    assert plan.points[0].positions == pytest.approx(START)
    assert plan.points[0].time_from_start == 0.0
    assert plan.max_position_error_m <= 5e-4
    assert plan.max_rotation_error_rad <= 8.7e-3
    times = [point.time_from_start for point in plan.points]
    assert all(later > earlier for earlier, later in zip(times, times[1:]))
    assert times[-1] == pytest.approx(plan.duration_s)
    maximum_velocity = 0.0
    for previous, point in zip(plan.points, plan.points[1:]):
        delta_t = point.time_from_start - previous.time_from_start
        maximum_velocity = max(
            maximum_velocity,
            max(
                abs(new - old) for old, new in
                zip(previous.positions, point.positions)
            ) / delta_t,
        )
    assert maximum_velocity <= 0.25 + 1e-9
    trajectory = plan.to_trajectory()
    assert trajectory.joint_names == profile.joint_names
    assert len(trajectory.points[0].positions) == len(profile.joint_names)


def test_plan_is_deterministic(chain: ArmChain, limits) -> None:
    target = _above_table_target(chain)
    first = plan_line(chain, START, target, limits, WORKSPACE, tool=TOOL)
    second = plan_line(chain, START, target, limits, WORKSPACE, tool=TOOL)
    assert first.points == second.points


def test_plan_rejects_bad_targets(chain: ArmChain, limits) -> None:
    outside = make_transform(np.eye(3), [0.90, 0.0, 0.20])
    with pytest.raises(KinematicsError, match="outside the workspace"):
        plan_pose(chain, START, outside, limits, WORKSPACE, tool=TOOL)
    below = make_transform(np.eye(3), [0.30, 0.0, -0.02])
    deep = Workspace(
        lower=(0.0, -0.35, -0.05),
        upper=(0.70, 0.35, 0.40),
        table_offset_m=0.01058,
        table_clearance_m=0.005,
    )
    with pytest.raises(KinematicsError, match="clearance"):
        plan_pose(chain, START, below, limits, deep, tool=TOOL)
    broken = make_transform(np.eye(3), [0.30, 0.0, 0.20])
    broken[0, 0] = 2.0
    with pytest.raises(KinematicsError, match="orthonormal"):
        plan_pose(chain, START, broken, limits, WORKSPACE, tool=TOOL)


def test_plan_rejects_an_unreachable_target(chain: ArmChain, limits) -> None:
    huge = Workspace(lower=(-5.0, -5.0, -5.0), upper=(5.0, 5.0, 5.0))
    far = make_transform(np.eye(3), [3.0, 0.0, 3.0])
    with pytest.raises(KinematicsError, match="did not converge"):
        plan_pose(chain, START, far, limits, huge, tool=TOOL)


def test_plan_clamps_a_start_outside_limits(chain: ArmChain, limits) -> None:
    bad_start = (0.2, -0.1, -0.7, 0.4, 0.2, 0.1)
    clamped = tuple(
        min(max(value, limits[name][0]), limits[name][1])
        for name, value in zip(chain.joints, bad_start)
    )
    # A wide workspace isolates the start clamp from the workspace gate.
    wide = Workspace(lower=(-5.0, -5.0, -5.0), upper=(5.0, 5.0, 5.0))
    target = tcp_pose(chain, clamped, TOOL)
    plan = plan_line(chain, bad_start, target, limits, wide, tool=TOOL)
    assert plan.points[0].positions == pytest.approx(clamped)


def test_plan_rejects_a_slow_plan_over_the_duration_limit(
    chain: ArmChain, limits
) -> None:
    target = _above_table_target(chain)
    with pytest.raises(KinematicsError, match="exceeds"):
        plan_line(
            chain, START, target, limits, WORKSPACE, tool=TOOL,
            max_velocity_rad_s=1e-4,
        )


def test_planned_trajectory_passes_the_safety_gate(
    profile: RobotProfile, chain: ArmChain, limits
) -> None:
    contract = load_contract(ROOT / "configs" / "contract.yaml")
    clock = Clock()
    safety = SafetySupervisor(
        profile, contract.version, clock, SafetyLimits()
    )
    safety.update_state(
        RobotState(
            joint_names=list(profile.joint_names),
            positions=list(START),
            velocities=[0.0] * len(START),
            gripper_position=0.0,
            base_duty=[0.0] * 4,
            battery_voltage=0.0,
            profile_hash=profile.profile_hash,
            truth="measured",
            verification="bus",
            fresh=True,
            stamp=clock.now(),
        ),
        clock.now(),
    )
    safety.arm(
        operator_id="operator",
        checklist_hash="cartesian-planner-test",
        confirm_phrase=safety.limits.arm_confirm_phrase,
        contract=contract.version,
        profile_hash=profile.profile_hash,
    )
    plan = plan_line(
        chain, START, _above_table_target(chain), limits, WORKSPACE, tool=TOOL
    )
    command = MotionCommand.from_dict(
        {
            "intent_id": "planner-test",
            "idempotency_key": "planner-test",
            "lease_id": "lease-test",
            "source": "test",
            "kind": "JOINT_TRAJECTORY",
            "profile": "moveit",
            "contract": contract.version.to_dict(),
            "trajectory": plan.to_trajectory().to_dict(),
            "verify_bus": True,
            "require_measured_state": True,
        }
    )
    report = safety.validate(command, lease_ok=True, lease_code="")
    assert report.approved, report.violations

"""ROS-free servo step tests: target construction, bounds, convergence, gates."""

from pathlib import Path
import math

import numpy as np
import pytest

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.kinematics import (
    ArmChain,
    Workspace,
    limits_from_profile,
    tcp_pose,
    tool_from_offset,
)
from jcheng_system_core.servo import (
    ServoConfig,
    ServoRejected,
    compute_step,
    target_tcp_from_cell,
)

ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
CHAIN_PATH = ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"
TOOL = tool_from_offset(0.150)
START = (0.2, 0.6, -0.7, 0.4, 0.2, 0.1)
WORKSPACE = Workspace(
    lower=(0.0, -0.35, 0.0),
    upper=(0.70, 0.35, 0.40),
    table_offset_m=0.01058,
    table_clearance_m=0.005,
)
CONFIG = ServoConfig(
    duration_s=0.1,
    max_cartesian_step_m=0.01,
    max_rotation_step_rad=0.02,
    max_joint_step_rad=0.05,
    position_tolerance_m=0.001,
    rotation_tolerance_rad=0.01,
    standoff_m=0.0,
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


def test_target_tcp_from_cell_applies_the_normal_standoff() -> None:
    target = target_tcp_from_cell(
        (0.30, 0.10, 0.017), 0.2, None, standoff_m=0.10)
    assert np.allclose(target[:3, 3], [0.30, 0.10, 0.117], atol=1e-12)
    # The tool points down; the jaw axis is cell -y at yaw 0.
    assert np.allclose(target[:3, 2], [0.0, 0.0, -1.0], atol=1e-12)


def test_a_small_step_converges_within_the_per_tick_caps(
    chain: ArmChain, limits
) -> None:
    target = tcp_pose(chain, START, TOOL)
    target[:3, 3] += np.array([0.02, 0.0, 0.01])
    current = np.array(START, dtype=np.float64)
    steps = []
    for _ in range(20):
        step = compute_step(
            current, target, chain, TOOL, limits, WORKSPACE, CONFIG)
        assert step.joint_step_rad <= CONFIG.max_joint_step_rad + 1e-9
        assert step.ik_position_error_m <= CONFIG.ik_position_tolerance_m + 1e-9
        assert step.ik_rotation_error_rad <= (
            CONFIG.ik_rotation_tolerance_rad + 1e-9)
        steps.append(step)
        if step.converged:
            break
        current = np.array(step.target_positions)
    assert steps[-1].converged
    assert steps[-1].remaining_position_error_m <= CONFIG.position_tolerance_m
    # The first step is bounded by the Cartesian cap, not the full error.
    assert steps[0].remaining_position_error_m > 0.0


def test_the_rotation_step_is_bounded_and_yaw_is_reported(
    chain: ArmChain, limits
) -> None:
    current = np.array(START, dtype=np.float64)
    target = tcp_pose(chain, current, TOOL)
    yaw = 0.20
    rotation = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw), math.cos(yaw), 0.0],
        [0.0, 0.0, 1.0],
    ])
    target[:3, :3] = rotation @ target[:3, :3]
    step = compute_step(
        current, target, chain, TOOL, limits, WORKSPACE, CONFIG)
    assert step.remaining_rotation_error_rad > 0.0
    assert step.remaining_rotation_error_rad <= 0.20 - 0.0199
    assert abs(step.yaw_error_rad) > 0.1
    assert not step.converged


def test_a_target_below_the_table_is_rejected(chain: ArmChain, limits) -> None:
    target = tcp_pose(chain, START, TOOL)
    target[2, 3] = -0.05
    below = Workspace(
        lower=(0.0, -0.35, -0.20),
        upper=(0.70, 0.35, 0.40),
        table_offset_m=0.01058,
        table_clearance_m=0.005,
    )
    with pytest.raises(ServoRejected, match="table clearance"):
        compute_step(
            START, target, chain, TOOL, limits, below, CONFIG)


def test_a_target_outside_the_workspace_is_rejected(
    chain: ArmChain, limits
) -> None:
    target = tcp_pose(chain, START, TOOL)
    target[:3, 3] = [1.0, 0.0, 0.2]
    with pytest.raises(ServoRejected, match="outside the workspace"):
        compute_step(
            START, target, chain, TOOL, limits, WORKSPACE, CONFIG)


def test_current_positions_outside_limits_are_accepted(
    chain: ArmChain, limits
) -> None:
    # A stop can leave the measured pose just outside the profile envelope.
    # The control law still runs; the converged setpoint is clamped into the
    # limits the firmware accepts.
    current = list(START)
    index = chain.joints.index("joint6")
    upper = limits["joint6"][1]
    current[index] = upper + 0.01
    target = tcp_pose(chain, current, TOOL)
    step = compute_step(
        current, target, chain, TOOL, limits, WORKSPACE, CONFIG)
    assert step.converged is True
    assert step.target_positions[index] == upper
    for name, value in zip(step.joint_names, step.target_positions):
        lower, upper = limits[name]
        assert lower - 1e-9 <= value <= upper + 1e-9


def test_a_non_rigid_target_is_rejected(chain: ArmChain, limits) -> None:
    target = tcp_pose(chain, START, TOOL)
    target[0, 0] += 0.1
    with pytest.raises(ServoRejected, match="not orthonormal"):
        compute_step(
            START, target, chain, TOOL, limits, WORKSPACE, CONFIG)

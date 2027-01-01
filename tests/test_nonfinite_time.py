"""NaN compares false with every bound, so time fields need an explicit check.

A NaN duration used to be approved and then interpolated as the 50 ms minimum,
i.e. the whole step in one tick.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from jcheng_system_core.models import MotionCommand
from jcheng_system_core.stack import MockStack

from test_piper_executor import _command, _setup

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture()
def stack():
    stack = MockStack.build(ROOT)
    stack.arm()
    return stack


@pytest.mark.parametrize("value", [math.nan, math.inf])
@pytest.mark.parametrize("profile", ["step", "pose"])
def test_step_duration_must_be_finite(stack, profile, value) -> None:
    lease = stack.lease()
    command = stack.command(lease.lease_id, profile=profile, duration_s=value)
    report = stack.arbiter.validate(command)
    assert not report.approved
    assert report.reason_code == "DURATION_LIMIT"


def test_gripper_duration_must_be_finite(stack) -> None:
    lease = stack.lease()
    command: MotionCommand = stack.command(
        lease.lease_id,
        kind="GRIPPER",
        profile="gripper",
        joint_names=[],
        target_positions=[],
        gripper={
            "position_rad": 0.1,
            "duration_s": math.nan,
            "max_velocity_rad_s": 0.1,
            "verify_bus": True,
        },
    )
    report = stack.arbiter.validate(command)
    assert not report.approved
    assert report.reason_code == "DURATION_LIMIT"


@pytest.mark.parametrize("index", [0, -1])
def test_trajectory_time_must_be_finite(index) -> None:
    profile, contract, executor, bridge, lease = _setup()
    command = _command(profile, contract, lease)
    points = list(command.trajectory.points)
    object.__setattr__(points[index], "time_from_start", math.nan)
    result = executor.execute(command)
    assert result.outcome == "REJECTED"
    assert result.reason_code == "INVALID_COMMAND"
    assert bridge.enable_calls == 0

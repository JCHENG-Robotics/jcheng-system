"""D16/D41 profile impedance guard tests (no SDK, no RT)."""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
import yaml

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.impedance import (
    ImpedanceConfigError,
    config_from_backend,
    start_plan,
)

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "configs" / "robots" / "ar5" / "profile.yaml"


def profile_data() -> dict:
    return copy.deepcopy(yaml.safe_load(PROFILE.read_text(encoding="utf-8")))


def load_mutated(tmp_path: Path, mutate) -> RobotProfile:
    data = profile_data()
    mutate(data["chains"][0]["backend"]["impedance"], data["chains"][0]["backend"])
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return RobotProfile.from_file(path)


def test_site_profile_is_valid_and_plan_order():
    profile = RobotProfile.from_file(PROFILE)
    backend = profile.chains["left"]["backend"]
    config = config_from_backend(backend)
    assert config.confirmed is True
    assert config.joint_stiffness == (100.0, 100.0, 100.0, 80.0, 80.0, 80.0, 80.0)
    assert config.has_joint_damping is False
    assert start_plan(config).names() == (
        "setJointImpedance",
        "setFcJntPosSafetyThreshold",
        "startMove",
    )


def test_unconfirmed_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["confirmed"] = False

    with pytest.raises(ValueError, match="IMPEDANCE_UNCONFIRMED"):
        load_mutated(tmp_path, mutate)


def test_stiffness_ceiling_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["joint_stiffness"][0] = 3001

    with pytest.raises(ValueError, match="IMPEDANCE_STIFFNESS_CEILING"):
        load_mutated(tmp_path, mutate)


def test_joint5_ceiling_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["joint_stiffness"][4] = 301

    with pytest.raises(ValueError, match="IMPEDANCE_STIFFNESS_CEILING"):
        load_mutated(tmp_path, mutate)


def test_nonpositive_damping_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["joint_damping"] = [0, 0, 0, 0, 0, 0, -1]

    with pytest.raises(ValueError, match="IMPEDANCE_DAMPING"):
        load_mutated(tmp_path, mutate)


def test_deviation_out_of_range_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["max_position_deviation_rad"] = 0.5

    with pytest.raises(ValueError, match="IMPEDANCE_DEVIATION"):
        load_mutated(tmp_path, mutate)


def test_filter_out_of_range_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["joint_filter_cutoff_hz"] = 0.5

    with pytest.raises(ValueError, match="IMPEDANCE_FILTER"):
        load_mutated(tmp_path, mutate)


def test_missing_impedance_block_is_rejected(tmp_path):
    def mutate(imp, backend):
        backend.pop("impedance")

    with pytest.raises(ValueError, match="IMPEDANCE_MISSING"):
        load_mutated(tmp_path, mutate)


def test_wrong_length_is_rejected(tmp_path):
    def mutate(imp, backend):
        imp["joint_stiffness"] = [100, 100, 100]

    with pytest.raises(ValueError, match="IMPEDANCE_LENGTH"):
        load_mutated(tmp_path, mutate)


def test_position_mode_ignores_impedance_fields(tmp_path):
    data = profile_data()
    backend = data["chains"][0]["backend"]
    backend["control_mode"] = "joint_position"
    backend["impedance"] = {"confirmed": False, "joint_stiffness": []}
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    profile = RobotProfile.from_file(path)
    assert profile.chains["left"]["backend"]["control_mode"] == "joint_position"


def test_unknown_mode_is_rejected(tmp_path):
    def mutate(imp, backend):
        backend["control_mode"] = "torque"

    with pytest.raises(ValueError, match="IMPEDANCE_MODE"):
        load_mutated(tmp_path, mutate)


def test_validate_backend_ignores_can_arm():
    backend = {"type": "rokae_xcore", "control_mode": "joint_impedance", "impedance": {}}
    from jcheng_system_core.impedance import validate_backend

    validate_backend("arm", backend, "can_arm")  # no ethernet_arm, no raise

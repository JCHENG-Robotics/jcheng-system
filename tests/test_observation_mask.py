"""Observation-mask tests (R5 mock; no ROS, no hardware)."""

from pathlib import Path

import pytest

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.observation_mask import (
    build_observation_mask,
    profile_chains,
)


def _profile(root: Path, robot: str) -> RobotProfile:
    return RobotProfile.from_file(root / "configs" / "robots" / robot / "profile.yaml")


def test_v1_profile_has_the_default_chain(root: Path) -> None:
    profile = _profile(root, "armpi_ultra")
    assert profile_chains(profile) == ("arm",)


def test_no_lease_has_no_action_authority(root: Path) -> None:
    mask = build_observation_mask(_profile(root, "armpi_ultra"))

    assert mask.available_chains == ("arm",)
    assert mask.required_chains == ("arm",)
    assert mask.authorized_action_chains == ()
    assert mask.unauthorized_chains == ("arm",)
    assert mask.complete is True


def test_full_lease_authorizes_every_available_chain(root: Path) -> None:
    mask = build_observation_mask(
        _profile(root, "armpi_ultra"), lease_scope="full"
    )

    assert mask.authorized_action_chains == ("arm",)
    assert mask.unauthorized_chains == ()
    assert mask.blocked_action_chains == ()
    assert mask.complete is True


def test_chain_scoped_lease_separates_authority_from_completeness(root: Path) -> None:
    profile = _profile(root, "ar5")
    assert profile_chains(profile) == ("left", "right")

    mask = build_observation_mask(
        profile,
        available_chains=("left", "right"),
        required_chains=("left", "right"),
        lease_scope="arm",
        lease_chain_id="left",
    )

    assert mask.complete is True
    assert mask.authorized_action_chains == ("left",)
    assert mask.unauthorized_chains == ("right",)
    assert mask.blocked_action_chains == ()


def test_missing_required_chain_is_incomplete(root: Path) -> None:
    mask = build_observation_mask(
        _profile(root, "ar5"),
        available_chains=("left",),
        required_chains=("left", "right"),
        lease_scope="full",
    )

    assert mask.complete is False
    assert mask.missing_chains == ("right",)
    assert mask.authorized_action_chains == ("left",)


def test_authorized_but_unobserved_chain_is_blocked_not_authorized(root: Path) -> None:
    mask = build_observation_mask(
        _profile(root, "ar5"),
        available_chains=("right",),
        required_chains=("right",),
        lease_scope="arm",
        lease_chain_id="left",
    )

    assert mask.complete is True
    assert mask.authorized_action_chains == ()
    assert mask.blocked_action_chains == ("left",)
    assert mask.unauthorized_chains == ("right",)


def test_gripper_scope_does_not_authorize_arm_chains(root: Path) -> None:
    mask = build_observation_mask(
        _profile(root, "armpi_ultra"),
        lease_scope="gripper",
    )

    assert mask.authorized_action_chains == ()
    assert mask.unauthorized_chains == ("arm",)


def test_unknown_chain_is_rejected(root: Path) -> None:
    profile = _profile(root, "ar5")

    with pytest.raises(ValueError):
        build_observation_mask(profile, available_chains=("middle",))
    with pytest.raises(ValueError):
        build_observation_mask(profile, required_chains=("middle",))
    with pytest.raises(ValueError):
        build_observation_mask(profile, lease_scope="arm", lease_chain_id="middle")


def test_duplicate_chain_is_rejected(root: Path) -> None:
    with pytest.raises(ValueError):
        build_observation_mask(
            _profile(root, "ar5"), available_chains=("left", "left")
        )


def test_mask_dict_is_json_friendly(root: Path) -> None:
    mask = build_observation_mask(
        _profile(root, "ar5"),
        available_chains=("left",),
        required_chains=("left", "right"),
        lease_scope="arm",
        lease_chain_id="left",
    )

    view = mask.to_dict()
    assert view["available_chains"] == ["left"]
    assert view["required_chains"] == ["left", "right"]
    assert view["authorized_action_chains"] == ["left"]
    assert view["complete"] is False
    assert view["missing_chains"] == ["right"]

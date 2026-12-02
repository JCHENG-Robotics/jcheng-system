"""robot-profile.v2 impedance validation (D16/D41).

The profile is the only place the site impedance truth enters the runtime.
These rules mirror the field implementation in ``RESS_0.8.6`` (``rokae_config.hpp``
and ``hardware_assembly.cpp``); nothing here calls the SDK or starts RT.

Provenance: A16 D16/D41, ``phase1-d41`` MVE (11 tests).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

MIN_DEVIATION_RAD = math.radians(2.0)
MAX_DEVIATION_RAD = math.radians(15.0)
STIFFNESS_CEILING_LOW = 3000.0  # J1..J4 [Nm/rad]
STIFFNESS_CEILING_HIGH = 300.0  # J5..J7 [Nm/rad]
MIN_FILTER_HZ = 1.0
MAX_FILTER_HZ = 1000.0
IMPEDANCE_MODES = ("joint_impedance", "impedance")


class ImpedanceConfigError(ValueError):
    """A profile impedance block is missing or unsafe; fail closed."""

    def __init__(self, reason: str, detail: str = "") -> None:
        self.reason = reason
        super().__init__(f"{reason}: {detail}" if detail else reason)


@dataclass(frozen=True)
class JointImpedanceConfig:
    control_mode: str
    joint_stiffness: tuple[float, ...]
    joint_damping: tuple[float, ...]
    max_position_deviation_rad: float
    joint_filter_cutoff_hz: float
    confirmed: bool

    @property
    def has_joint_damping(self) -> bool:
        # RESS: all-zero damping means "keep the controller default"; it is
        # not a call to setJointImpedanceDamp().
        return any(float(value) != 0.0 for value in self.joint_damping)


@dataclass(frozen=True)
class ImpedanceStartPlan:
    mode: str
    calls: tuple[tuple[str, object], ...]

    def names(self) -> tuple[str, ...]:
        return tuple(name for name, _ in self.calls)


def _floats(value: Any, label: str) -> tuple[float, ...]:
    if value is None:
        return ()
    if not isinstance(value, (list, tuple)):
        raise ImpedanceConfigError("IMPEDANCE_TYPE", f"{label} must be a list")
    try:
        return tuple(float(item) for item in value)
    except (TypeError, ValueError) as exc:
        raise ImpedanceConfigError("IMPEDANCE_TYPE", f"{label} is not numeric") from exc


def config_from_backend(backend: Mapping[str, Any]) -> JointImpedanceConfig:
    """Read a backend.impedance block; validates before returning."""
    mode = str(backend.get("control_mode", "joint_position")).strip().lower()
    impedance = backend.get("impedance")
    if not isinstance(impedance, Mapping):
        raise ImpedanceConfigError(
            "IMPEDANCE_MISSING",
            "control_mode=joint_impedance requires an impedance block",
        )
    config = JointImpedanceConfig(
        control_mode=mode,
        joint_stiffness=_floats(impedance.get("joint_stiffness"), "joint_stiffness"),
        joint_damping=_floats(impedance.get("joint_damping"), "joint_damping"),
        max_position_deviation_rad=float(
            impedance.get("max_position_deviation_rad", 0.0)
        ),
        joint_filter_cutoff_hz=float(impedance.get("joint_filter_cutoff_hz", 0.0)),
        confirmed=bool(impedance.get("confirmed", False)),
    )
    validate(config)
    return config


def validate(config: JointImpedanceConfig) -> None:
    """Validate exactly the field rules; raise ImpedanceConfigError."""
    mode = str(config.control_mode).strip().lower()
    if mode not in ("joint_position",) + IMPEDANCE_MODES:
        raise ImpedanceConfigError("IMPEDANCE_MODE", f"unknown mode {config.control_mode!r}")
    if mode == "joint_position":
        return

    if not config.confirmed:
        raise ImpedanceConfigError(
            "IMPEDANCE_UNCONFIRMED",
            "joint_impedance requires impedance.confirmed=true",
        )

    stiffness = tuple(float(value) for value in config.joint_stiffness)
    if len(stiffness) != 7:
        raise ImpedanceConfigError(
            "IMPEDANCE_LENGTH", f"joint_stiffness must have 7 values, got {len(stiffness)}"
        )
    for index, value in enumerate(stiffness):
        if not math.isfinite(value) or value <= 0.0:
            raise ImpedanceConfigError(
                "IMPEDANCE_STIFFNESS", f"joint_stiffness[{index + 1}] must be > 0"
            )
        ceiling = STIFFNESS_CEILING_LOW if index < 4 else STIFFNESS_CEILING_HIGH
        if value > ceiling:
            raise ImpedanceConfigError(
                "IMPEDANCE_STIFFNESS_CEILING",
                f"joint_stiffness[{index + 1}]={value} exceeds {ceiling}",
            )

    if config.has_joint_damping:
        damping = tuple(float(value) for value in config.joint_damping)
        if len(damping) != 7:
            raise ImpedanceConfigError(
                "IMPEDANCE_LENGTH", f"joint_damping must have 7 values, got {len(damping)}"
            )
        for index, value in enumerate(damping):
            if not math.isfinite(value) or value <= 0.0:
                raise ImpedanceConfigError(
                    "IMPEDANCE_DAMPING",
                    f"joint_damping[{index + 1}] must be > 0 when provided",
                )

    deviation = float(config.max_position_deviation_rad)
    if not math.isfinite(deviation) or not (
        MIN_DEVIATION_RAD <= deviation <= MAX_DEVIATION_RAD
    ):
        raise ImpedanceConfigError(
            "IMPEDANCE_DEVIATION",
            f"max_position_deviation_rad={deviation} outside [2deg,15deg]",
        )

    cutoff = float(config.joint_filter_cutoff_hz)
    if cutoff != 0.0 and (
        not math.isfinite(cutoff) or not MIN_FILTER_HZ <= cutoff <= MAX_FILTER_HZ
    ):
        raise ImpedanceConfigError(
            "IMPEDANCE_FILTER",
            f"joint_filter_cutoff_hz={cutoff} must be 0 or within [1,1000] Hz",
        )


def start_plan(config: JointImpedanceConfig) -> ImpedanceStartPlan:
    """Ordered calls before startMove(); does not call the SDK."""
    validate(config)
    mode = str(config.control_mode).strip().lower()
    if mode == "joint_position":
        return ImpedanceStartPlan(
            mode="joint_position", calls=(("startMove", "joint_position"),)
        )
    calls: list[tuple[str, object]] = [
        ("setJointImpedance", tuple(float(value) for value in config.joint_stiffness))
    ]
    if config.has_joint_damping:
        calls.append(
            ("setJointImpedanceDamp", tuple(float(value) for value in config.joint_damping))
        )
    calls.append(
        ("setFcJntPosSafetyThreshold", float(config.max_position_deviation_rad))
    )
    if float(config.joint_filter_cutoff_hz) > 0.0:
        calls.append(("setFilterFrequency", float(config.joint_filter_cutoff_hz)))
    calls.append(("startMove", "joint_impedance"))
    return ImpedanceStartPlan(mode="joint_impedance", calls=tuple(calls))


def validate_backend(chain_id: str, backend: Any, kind: str) -> None:
    """Validate one chain's backend for an ethernet_arm profile."""
    if kind != "ethernet_arm":
        return
    if not isinstance(backend, Mapping):
        raise ImpedanceConfigError(
            "IMPEDANCE_BACKEND", f"{chain_id}: backend must be a mapping"
        )
    if backend.get("type") != "rokae_xcore":
        return
    mode = str(backend.get("control_mode", "joint_position")).strip().lower()
    if mode not in ("joint_position",) + IMPEDANCE_MODES:
        raise ImpedanceConfigError(
            "IMPEDANCE_MODE", f"{chain_id}: unsupported control_mode {mode!r}"
        )
    if mode == "joint_position":
        return
    try:
        config_from_backend(backend)
    except ImpedanceConfigError as exc:
        raise ImpedanceConfigError(exc.reason, f"{chain_id}: {exc}") from exc

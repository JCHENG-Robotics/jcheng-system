"""RSH-03 — unified motion authorization (DDS enable_motion parity).

Invariants:
  RSH-INV-003  All motion must pass a unified authorization gate.
  RSH-INV-013  A per-run operator opt-in is required in addition to the
               environment/DDS/SROS2 gate.

Offline only: pure gate functions, no ROS, no DDS, no hardware.
"""

from __future__ import annotations

from jcheng_system_core.vendor_gate import (
    ALLOW_ENV,
    ENABLE_MOTION_REQUIRED,
    PRIVILEGED_DDS_SERVICES,
    apply_enable_motion,
    evaluate_dds_execute_gate,
)

_SROS2 = {
    "ROS_SECURITY_ENABLE": "true",
    "ROS_SECURITY_KEYSTORE": "/tmp/keystore",
    "ROS_SECURITY_STRATEGY": "Enforce",
}
_ALLOWED_ENV = {**_SROS2, ALLOW_ENV: "1", "ROS_DOMAIN_ID": "41"}


def test_allowed_gate_still_requires_the_operator_opt_in() -> None:
    gate = evaluate_dds_execute_gate(env=_ALLOWED_ENV)
    assert gate.allowed is True

    denied = apply_enable_motion(gate, enabled=False)
    assert denied.allowed is False
    assert denied.code == ENABLE_MOTION_REQUIRED

    assert apply_enable_motion(gate, enabled=True).allowed is True


def test_operator_opt_in_cannot_bypass_the_environment_gate() -> None:
    # Wrong domain: the opt-in must not manufacture permission.
    env = {**_ALLOWED_ENV, "ROS_DOMAIN_ID": "0"}
    gate = evaluate_dds_execute_gate(env=env)
    assert apply_enable_motion(gate, enabled=True).allowed is False

    # Missing allow env entirely.
    env = dict(_SROS2)
    env["ROS_DOMAIN_ID"] = "41"
    gate = evaluate_dds_execute_gate(env=env)
    assert apply_enable_motion(gate, enabled=True).allowed is False


def test_all_privileged_services_share_the_same_surface() -> None:
    for name in (
        "/jcheng/authority/acquire_lease",
        "/jcheng/safety/arm",
        "/jcheng/safety/reset",
    ):
        assert name in PRIVILEGED_DDS_SERVICES

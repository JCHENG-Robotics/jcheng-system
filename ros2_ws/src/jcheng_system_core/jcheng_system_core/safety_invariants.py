"""RSH safety invariant registry.

Stable identifiers for the invariants hardened by RSH-20261206-G1. Each entry
points at the implementation and the regression entry point. Evidence level is
deliberately conservative: ``offline`` never means a physical safety proof.

This module is data plus a tiny lookup; it does not execute anything.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class SafetyInvariant:
    invariant_id: str
    requirement: str
    implementation: str
    verification: str
    evidence_level: str = "offline-unit"


INVARIANTS: tuple[SafetyInvariant, ...] = (
    SafetyInvariant(
        "RSH-INV-001",
        "Unknown or unhealthy bus health must not clear a stop latch.",
        "jcheng_system_core.bus_health / SafetySupervisor.reset",
        "tests/test_rsh01_reset_fail_closed.py",
    ),
    SafetyInvariant(
        "RSH-INV-002",
        "A client flag cannot skip the trusted measured-state requirement.",
        "SafetySupervisor.validate",
        "tests/test_rsh02_measured_state_trust.py",
    ),
    SafetyInvariant(
        "RSH-INV-003",
        "All motion passes a unified authorization gate.",
        "LeaseManager + HardwareAuthority + vendor_gate",
        "tests/test_rsh03_motion_authorization.py",
    ),
    SafetyInvariant(
        "RSH-INV-004",
        "Shutdown must revoke motion authority.",
        "MotionArbiter.shutdown / GatewayServer.stop",
        "tests/test_rsh04_safe_shutdown.py",
    ),
    SafetyInvariant(
        "RSH-INV-005",
        "Unknown hardware safety feedback must not authorize motion.",
        "SafetySupervisor + HardwareSafetyGate",
        "tests/test_rsh05_hardware_safety.py",
        "offline-interface",
    ),
    SafetyInvariant(
        "RSH-INV-006",
        "An unknown command outcome must not trigger blind re-execution.",
        "DurableCommandLedger + MotionArbiter._admit_locked",
        "tests/test_rsh06_durable_ledger.py",
        "offline-unit+restart",
    ),
    SafetyInvariant(
        "RSH-INV-007",
        "An incompatible or unknown safety contract must not authorize motion.",
        "ContractVersion.mismatch + applications contract_in_range",
        "tests/test_rsh07_contract_identity.py",
    ),
    SafetyInvariant(
        "RSH-INV-008",
        "A process restart must not restore an old motion authorization.",
        "SafetySupervisor generation + MockStack.build",
        "tests/test_rsh04_safe_shutdown.py",
    ),
    SafetyInvariant(
        "RSH-INV-009",
        "An offline backend must not silently switch to hardware.",
        "MockStack / runtime backend selection",
        "tests/test_rsh_safety_regression.py",
    ),
    SafetyInvariant(
        "RSH-INV-010",
        "Releasing an E-stop must not automatically resume motion.",
        "SafetySupervisor latch + generation",
        "tests/test_rsh_safety_regression.py",
    ),
    SafetyInvariant(
        "RSH-INV-011",
        "Reset must not implicitly authorize motion.",
        "SafetySupervisor.reset -> DISARMED + generation bump",
        "tests/test_rsh01_reset_fail_closed.py",
    ),
    SafetyInvariant(
        "RSH-INV-012",
        "A stop failure must never be reported as a safe stop.",
        "GatewayServer.stop failure reporting",
        "tests/test_rsh04_safe_shutdown.py",
    ),
    SafetyInvariant(
        "RSH-INV-013",
        "A DDS operator opt-in is required in addition to the environment gate.",
        "vendor_gate.apply_enable_motion",
        "tests/test_rsh03_motion_authorization.py",
    ),
    SafetyInvariant(
        "RSH-INV-014",
        "A restart must not forget a terminal command identity.",
        "DurableCommandLedger",
        "tests/test_rsh06_durable_ledger.py",
        "offline-unit+restart",
    ),
    SafetyInvariant(
        "RSH-INV-015",
        "Software E-stop is not proof of a physical stop.",
        "SafetyFeedback.to_dict / stop reporting",
        "tests/test_rsh05_hardware_safety.py",
        "offline-interface",
    ),
)

_BY_ID = {item.invariant_id: item for item in INVARIANTS}


def get(invariant_id: str) -> SafetyInvariant:
    return _BY_ID[invariant_id]


def all_ids() -> tuple[str, ...]:
    return tuple(item.invariant_id for item in INVARIANTS)


def as_dicts() -> list[dict[str, str]]:
    return [
        {
            "invariant_id": item.invariant_id,
            "requirement": item.requirement,
            "implementation": item.implementation,
            "verification": item.verification,
            "evidence_level": item.evidence_level,
        }
        for item in INVARIANTS
    ]

"""Non-certified supplementary stop channel for the PiPER X.

An external physical E-stop may send CAN ``0x150`` with ``emergency_stop=0x01``.
The arm then reports ``arm_status=0x01`` (EMERGENCY_STOP) on ``0x2A1``. This
module owns the host-side label and message only.

This is **not** a safety function and carries no certification:

* the arm has no brakes, so the damping stop can sag;
* there is no STO, dual-channel safety input or safety-rated position monitor;
* the host must never auto-send ``0x150=0x02`` (it can replay the pending
  target) or ``0x471`` (motor enable).

The external controller owns the physical button and the repeated
``0x150=0x01`` frames; recovery is a manual procedure.
"""

from __future__ import annotations

from .piper_readonly import ARM_STATUS_EMERGENCY_STOP, PiperStatus

CERTIFICATION_STATUS = "non-certified"


def is_active(status: PiperStatus) -> bool:
    """Return True when the arm reports the vendor emergency-stop state."""

    return status.arm_status == ARM_STATUS_EMERGENCY_STOP


def message(status: PiperStatus) -> str:
    """A fixed, non-certified label for the safety state and logs."""

    return (
        "supplementary stop (non-certified, not a safety function): "
        f"PiPER arm_status=0x{status.arm_status:02X} "
        f"err_code=0x{status.err_code:04X} emergency_stop; "
        "the arm may sag; no automatic 0x150=2 or 0x471; "
        "release the physical button and clear the pending target "
        "before a manual recovery"
    )

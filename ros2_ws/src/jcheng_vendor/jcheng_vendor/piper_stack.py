"""Composition root for the PiPER HTTP gateway (offline).

This is the PiPER counterpart of :mod:`jcheng_vendor.gateway_stack`. It wires
the follower bridge, the trajectory executor, the streaming servo executor,
the safety supervisor and the lease manager into the same object surface
``GatewayApp`` already consumes, so ``/v1/motion/validate`` and
``/v1/motion/execute`` accept a ``JOINT_TRAJECTORY``, ``JOINT_STEP``,
``GRIPPER`` or ``SERVO`` without a new HTTP shape.

The gateway tick calls :meth:`PiperStack.tick`: when a servo session is active
the servo executor owns the bus read and the safety update; otherwise the
stack keeps the existing measured-state sync. No ROS node or deploy unit is
changed here. The stack is ROS-free and is exercised with a fake bridge in the
tests; a thin node/launch binding is the next increment.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import time
import uuid
from typing import Any

from jcheng_system_core.authority import LeaseManager
from jcheng_system_core.config import ContractConfig, RobotProfile, load_contract
from jcheng_system_core.evidence import EvidenceStore
from jcheng_system_core.errors import ErrorCode, MotionRejected
from jcheng_system_core.guard import PublisherGuard
from jcheng_system_core.hardware_authority import HardwareAuthority
from jcheng_system_core.models import ContractVersion, MotionCommand, RobotState
from jcheng_system_core.safety import SafetyLimits, SafetySupervisor
from jcheng_system_core.timebase import Clock

from .executor import BusSample
from .piper_executor import PiperBridge, PiperTrajectoryExecutor
from .piper_servo import PiperDispatcher, PiperServoExecutor
from .piper_readonly import (
    CTRL_MODE_CAN,
    CTRL_MODE_STANDBY,
    PiperChannelState,
)
from .piper_supplementary_stop import (
    is_active as supplementary_stop_active,
    message as supplementary_stop_message,
)


class PiperGatewayHardware:
    """Adapt a PiPER bridge to the executor and ``GatewayApp`` surfaces."""

    def __init__(
        self,
        bridge: PiperBridge,
        profile: RobotProfile,
        clock: Clock,
        feedback_timeout_s: float = 0.5,
    ) -> None:
        self._bridge = bridge
        self.profile = profile
        self.clock = clock
        self.feedback_timeout_s = float(feedback_timeout_s)
        if self.feedback_timeout_s < 0:
            raise ValueError("feedback_timeout_s must be non-negative")
        self.publishers = set(getattr(bridge, "publishers", {"jcheng_hardware"}))
        self._last_state: PiperChannelState | None = None
        self._bus_failed = False
        # RSH-01: health is unknown until this process has read the bus once.
        self._bus_verified = False

    @property
    def bus_failed(self) -> bool:
        return self._bus_failed

    def bus_health(self) -> str:
        if self._bus_failed:
            return "unhealthy"
        return "healthy" if self._bus_verified else "unknown"

    # -- bridge protocol ---------------------------------------------------

    def enable_joints(self) -> int:
        return self._bridge.enable_joints()

    def enter_can_mode(self, speed_pct: int) -> int:
        return self._bridge.enter_can_mode(speed_pct)

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        return self._bridge.send_joint_targets(joints_mdeg)

    def send_gripper(
        self,
        angle_001mm: int,
        effort_001nm: int,
        status_code: int = 0x01,
        set_zero: int = 0x00,
    ) -> int:
        return self._bridge.send_gripper(
            angle_001mm, effort_001nm, status_code, set_zero
        )

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        try:
            state = self._bridge.read_state(timeout_s).snapshot()
        except Exception:
            self._bus_failed = True
            raise
        self._bus_failed = False
        self._bus_verified = True
        self._last_state = state
        return state

    def read_bus(self, timeout_s: float = 1.0) -> BusSample:
        """DDS-runtime read shape: one sample with a RobotState and no pulses."""
        self.read_state(timeout_s)
        return BusSample(state=self.state(self.clock.now()), pulses={})

    def hold(self) -> int:
        return self._bridge.hold()

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        hold = getattr(self._bridge, "hold_pose", None)
        if not callable(hold):
            hold = self._bridge.send_joint_targets
        return hold(tuple(int(value) for value in joints_mdeg))

    def quick_stop(self) -> int:
        return self._bridge.quick_stop()

    # -- gateway surface ---------------------------------------------------

    def state(
        self,
        now: float | None = None,
        *,
        max_age_s: float | None = None,
        freshness_now: float | None = None,
    ) -> RobotState:
        clock_stamp = self.clock.now() if now is None else float(now)
        if self._last_state is None:
            return RobotState(
                joint_names=list(self.profile.joint_names),
                positions=[0.0] * len(self.profile.joint_names),
                velocities=[0.0] * len(self.profile.joint_names),
                gripper_position=0.0,
                base_duty=[0.0, 0.0, 0.0, 0.0],
                battery_voltage=0.0,
                profile_hash=self.profile.profile_hash,
                truth="measured",
                verification="none",
                fresh=False,
                stamp=clock_stamp,
            )
        state = self._last_state
        timeout = self.feedback_timeout_s if max_age_s is None else float(max_age_s)
        mono_now = (
            time.monotonic() if freshness_now is None else float(freshness_now)
        )
        measured = state.measured_at(clock_stamp, monotonic_now=mono_now)
        return RobotState(
            joint_names=list(self.profile.joint_names),
            positions=[
                math.radians(state.joints_deg[name])
                for name in self.profile.joint_names
            ],
            velocities=[0.0] * len(self.profile.joint_names),
            gripper_position=0.0,
            base_duty=[0.0, 0.0, 0.0, 0.0],
            battery_voltage=0.0,
            profile_hash=self.profile.profile_hash,
            truth="measured",
            verification="bus",
            fresh=state.is_fresh(
                now=mono_now,
                max_age_s=timeout,
            ),
            stamp=measured if measured is not None else clock_stamp,
        )

    def zero_base(self, now: float | None = None) -> None:
        """A fixed-cell PiPER has no chassis write path."""
        return None


@dataclass
class PiperStack:
    profile: RobotProfile
    contract: ContractConfig
    clock: object
    safety: SafetySupervisor
    authority: LeaseManager
    hardware: PiperGatewayHardware
    guard: PublisherGuard
    evidence: EvidenceStore
    arbiter: PiperDispatcher
    mode: str = "hardware"
    capabilities: tuple[str, ...] = ("hardware",)
    hardware_authority: HardwareAuthority | None = None
    servo: PiperServoExecutor | None = None

    @property
    def version(self) -> ContractVersion:
        return self.contract.version

    @classmethod
    def build(
        cls,
        root: str | Path,
        bridge: PiperBridge,
        clock: Clock | None = None,
        evidence_path: str | Path | None = None,
        settle_s: float = 0.5,
        settle_tolerance_deg: float = 0.5,
        contact_max_deg: float = 0.0,
        allow_deadman_opt_out: bool = False,
        require_holder: bool = True,
    ) -> "PiperStack":
        if settle_tolerance_deg <= 0.0:
            raise ValueError("settle_tolerance_deg must be positive")
        root = Path(root)
        clock = clock or Clock()
        profile = RobotProfile.from_file(
            root / "configs" / "robots" / "piper_x" / "profile.yaml"
        )
        contract = load_contract(root / "configs" / "contract.yaml")
        safety = SafetySupervisor(profile, contract.version, clock, SafetyLimits())
        authority = LeaseManager(
            contract.version,
            clock,
            allow_deadman_opt_out=allow_deadman_opt_out,
            require_holder=require_holder,
        )
        authority.set_generation_source(safety.current_generation)
        guard = PublisherGuard()
        evidence = EvidenceStore(clock, evidence_path)
        hardware = PiperGatewayHardware(
            bridge,
            profile,
            clock,
            feedback_timeout_s=safety.limits.state_timeout_s,
        )
        hardware_authority = HardwareAuthority(
            contract=contract.version,
            authority=authority,
            safety=safety,
            clock=clock,
            bridge=hardware,
            guard=guard,
            max_base_duty=0.0,
        )
        trajectory = PiperTrajectoryExecutor(
            profile=profile,
            contract=contract.version,
            clock=clock,
            safety=safety,
            authority=hardware_authority,
            bridge=hardware,
            evidence=evidence,
            settle_s=settle_s,
            tolerance_deg=settle_tolerance_deg,
            contact_max_deg=contact_max_deg,
        )
        servo = PiperServoExecutor(
            profile=profile,
            contract=contract.version,
            clock=clock,
            safety=safety,
            authority=hardware_authority,
            bridge=hardware,
            evidence=evidence,
        )
        arbiter = PiperDispatcher(trajectory=trajectory, servo=servo)
        authority.set_stop_hook(
            lambda lease_id, reason: arbiter.stop(
                "lease_revoke", f"{lease_id}: {reason}"
            )
        )
        return cls(
            profile=profile,
            contract=contract,
            clock=clock,
            safety=safety,
            authority=authority,
            hardware=hardware,
            guard=guard,
            evidence=evidence,
            arbiter=arbiter,
            hardware_authority=hardware_authority,
            servo=servo,
        )

    # -- lifecycle ---------------------------------------------------------

    def sync_state(self) -> None:
        state = self.hardware.read_state(0.2)
        status = state.status
        if status is None:
            message = "PiPER feedback status is missing"
            self.safety.latch(ErrorCode.SAFETY_FAULT, message)
            raise MotionRejected(ErrorCode.SAFETY_FAULT, message)
        if status.is_fault:
            if supplementary_stop_active(status):
                message = supplementary_stop_message(status)
                # The gateway ticks sync_state while the external button is
                # latched; do not append the same message on every poll.
                if message not in self.safety.current_state().violations:
                    self.safety.latch(ErrorCode.SAFETY_FAULT, message)
                raise MotionRejected(ErrorCode.SAFETY_FAULT, message)
            message = (
                f"PiPER arm_status=0x{status.arm_status:02X} "
                f"err_code=0x{status.err_code:04X}"
            )
            self.safety.latch(ErrorCode.SAFETY_FAULT, message)
            raise MotionRejected(ErrorCode.SAFETY_FAULT, message)
        if status.ctrl_mode not in (CTRL_MODE_STANDBY, CTRL_MODE_CAN):
            message = f"PiPER ctrl_mode=0x{status.ctrl_mode:02X} is not standby/CAN"
            self.safety.latch(ErrorCode.SAFETY_FAULT, message)
            raise MotionRejected(ErrorCode.SAFETY_FAULT, message)
        self.safety.update_state(
            self.hardware.state(
                self.clock.now(),
                max_age_s=self.safety.limits.state_timeout_s,
            ),
            self.clock.now(),
        )

    def tick(self, now: float | None = None) -> None:
        """Advance the gateway tick.

        An active servo session owns the bus read and the safety update, so
        the 0.2 s ``sync_state`` poll must not run first: it would add a
        second reader and stretch the servo loop past its 10 Hz period. When
        no servo session is active the measured-state sync is unchanged.
        """
        if self.arbiter.servo_active:
            self.arbiter.tick(now)
            return
        self.sync_state()
        self.arbiter.tick(now)

    def arm(self, operator: str = "operator") -> object:
        self.sync_state()
        return self.safety.arm(
            operator_id=operator,
            checklist_hash="piper-gateway-test-checklist",
            confirm_phrase=self.safety.limits.arm_confirm_phrase,
            contract=self.version,
            profile_hash=self.profile.profile_hash,
        )

    def lease(
        self,
        holder: str = "operator",
        scope: str = "arm",
        priority: int = 100,
        ttl_ms: int = 30_000,
        deadman_required: bool | None = True,
    ):
        return self.authority.acquire(
            holder=holder,
            scope=scope,
            mode="exclusive",
            priority=priority,
            ttl_ms=ttl_ms,
            deadman_required=deadman_required,
            contract=self.version,
        )

    def command(
        self,
        lease_id: str | None = None,
        *,
        duration_s: float = 0.2,
        joint: str = "joint1",
        delta_rad: float = 0.05,
        **overrides: Any,
    ) -> MotionCommand:
        holder = overrides.pop("holder", None)
        if holder is None and lease_id:
            holder = self.authority.holder_for(lease_id) or ""
        state = self.hardware.state(
            self.clock.now(),
            max_age_s=self.safety.limits.state_timeout_s,
        )
        if not state.fresh:
            raise MotionRejected(
                ErrorCode.STATE_STALE,
                "PiPER feedback is stale",
            )
        start = list(state.positions)
        target = list(start)
        target[self.profile.joint_names.index(joint)] += float(delta_rad)
        base = {
            "intent_id": f"intent-{uuid.uuid4().hex[:8]}",
            "idempotency_key": f"idem-{uuid.uuid4().hex[:8]}",
            "lease_id": lease_id or "",
            "holder": holder or "",
            "source": "jcheng_piper_gateway",
            "kind": "JOINT_TRAJECTORY",
            "profile": "moveit",
            "contract": self.version.to_dict(),
            "trajectory": {
                "joint_names": list(self.profile.joint_names),
                "points": [
                    {"positions": start, "time_from_start": 0.0},
                    {"positions": target, "time_from_start": duration_s},
                ],
            },
            "duration_s": duration_s,
            "max_velocity_rad_s": 1.5,
            "max_acceleration_rad_s2": 1.0,
            "verify_bus": True,
            "require_measured_state": True,
        }
        base.update(overrides)
        return MotionCommand.from_dict(base)

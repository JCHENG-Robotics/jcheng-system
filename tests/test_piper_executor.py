"""Mock tests for the PiPER trajectory executor core (no hardware)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

from jcheng_system_core.authority import LeaseManager
from jcheng_system_core.config import RobotProfile, load_contract
from jcheng_system_core.evidence import EvidenceStore
from jcheng_system_core.hardware_authority import HardwareAuthority
from jcheng_system_core.models import MotionCommand, RobotState
from jcheng_system_core.safety import SafetyLimits, SafetySupervisor
from jcheng_system_core.timebase import Clock
from jcheng_vendor.piper_executor import PiperTrajectoryExecutor
from jcheng_vendor.piper_readonly import (
    ARM_STATUS_NORMAL,
    CTRL_MODE_CAN,
    PiperChannelState,
    PiperGripper,
    PiperStatus,
)

ROOT = Path(__file__).resolve().parents[1]
START_DEG = {
    "joint1": 0.0,
    "joint2": 0.0,
    "joint3": 0.0,
    "joint4": 34.577,
    "joint5": 1.937,
    "joint6": 13.447,
}


def _status(
    arm_status: int = ARM_STATUS_NORMAL,
    ctrl_mode: int = CTRL_MODE_CAN,
) -> PiperStatus:
    return PiperStatus(
        ctrl_mode=ctrl_mode,
        arm_status=arm_status,
        mode_feed=0x01,
        teach_status=0x00,
        motion_status=0x00,
        trajectory_num=0x00,
        err_code=0x0000,
    )


class FakePiperBridge:
    def __init__(
        self,
        profile: RobotProfile,
        ignore_targets: bool = False,
        arm_status: int = ARM_STATUS_NORMAL,
        clamp_targets: bool = False,
        ctrl_mode: int = CTRL_MODE_CAN,
    ) -> None:
        self.profile = profile
        self.ignore_targets = ignore_targets
        self.arm_status = arm_status
        self.clamp_targets = clamp_targets
        self.ctrl_mode = ctrl_mode
        self.fail_reads = False
        self.joints = dict(START_DEG)
        self.sent: list[tuple[int, ...]] = []
        self.enable_calls = 0
        self.mode_calls = 0
        self.read_calls = 0
        self.quick_stops = 0
        self.holds = 0
        self.hold_poses = 0
        self.gripper_sent: list[tuple[int, int, int, int]] = []
        self.gripper: PiperGripper | None = None

    def enable_joints(self) -> int:
        self.enable_calls += 1
        return 6

    def enter_can_mode(self, speed_pct: int) -> int:
        self.mode_calls += 1
        return 1

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        self.sent.append(tuple(joints_mdeg))
        if not self.ignore_targets:
            measured = {}
            for index, name in enumerate(self.profile.joint_names):
                degree = joints_mdeg[index] / 1000.0
                if self.clamp_targets:
                    joint = self.profile.joint(name)
                    degree = min(
                        max(degree, math.degrees(joint.lower_rad)),
                        math.degrees(joint.upper_rad),
                    )
                measured[name] = degree
            self.joints = measured
        return 6

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        self.hold_poses += 1
        return self.send_joint_targets(joints_mdeg)

    def send_gripper(
        self,
        angle_001mm: int,
        effort_001nm: int,
        status_code: int = 0x01,
        set_zero: int = 0x00,
    ) -> int:
        self.gripper_sent.append(
            (int(angle_001mm), int(effort_001nm), int(status_code), int(set_zero))
        )
        self.gripper = PiperGripper(
            angle_deg=angle_001mm / 1000.0,
            effort=int(effort_001nm),
            status_code=int(status_code),
        )
        return 1

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        self.read_calls += 1
        if self.fail_reads:
            raise RuntimeError("feedback unavailable")
        state = PiperChannelState(
            joints_deg=dict(self.joints),
            status=_status(self.arm_status, self.ctrl_mode),
            gripper=self.gripper,
            frames=1,
        )
        now = time.monotonic()
        state.status_at = now
        state.joint_seen_at = {name: now for name in self.profile.joint_names}
        state.gripper_at = now
        state.last_frame_at = now
        return state

    def hold(self) -> int:
        self.holds += 1
        return 6

    def quick_stop(self) -> int:
        self.quick_stops += 1
        return 1


def _robot_state(profile: RobotProfile, clock: Clock) -> RobotState:
    return RobotState(
        joint_names=list(profile.joint_names),
        positions=[math.radians(START_DEG[name]) for name in profile.joint_names],
        velocities=[0.0] * len(profile.joint_names),
        gripper_position=0.0,
        base_duty=[0.0, 0.0, 0.0, 0.0],
        battery_voltage=0.0,
        profile_hash=profile.profile_hash,
        truth="measured",
        verification="bus",
        fresh=True,
        stamp=clock.now(),
    )


def _setup(
    ignore_targets: bool = False,
    arm_status: int = ARM_STATUS_NORMAL,
    clamp_targets: bool = False,
    evidence_path: Path | None = None,
    bridge: FakePiperBridge | None = None,
    tolerance_deg: float = 1.0,
    settle_s: float = 0.2,
    contact_max_deg: float = 0.0,
):
    profile = RobotProfile.from_file(ROOT / "configs" / "robots" / "piper_x" / "profile.yaml")
    contract = load_contract(ROOT / "configs" / "contract.yaml")
    clock = Clock()
    safety = SafetySupervisor(profile, contract.version, clock, SafetyLimits())
    leases = LeaseManager(contract.version, clock)
    bridge = bridge or FakePiperBridge(
        profile,
        ignore_targets=ignore_targets,
        arm_status=arm_status,
        clamp_targets=clamp_targets,
    )
    safety.update_state(_robot_state(profile, clock), clock.now())
    safety.arm(
        operator_id="operator",
        checklist_hash="piper-executor-test",
        confirm_phrase=safety.limits.arm_confirm_phrase,
        contract=contract.version,
        profile_hash=profile.profile_hash,
    )
    lease = leases.acquire(
        holder="operator",
        scope="arm",
        mode="exclusive",
        priority=100,
        ttl_ms=30_000,
        deadman_required=True,
        contract=contract.version,
    )
    authority = HardwareAuthority(
        contract=contract.version,
        authority=leases,
        safety=safety,
        clock=clock,
        bridge=bridge,
        max_base_duty=0.1,
    )
    executor = PiperTrajectoryExecutor(
        profile=profile,
        contract=contract.version,
        clock=clock,
        safety=safety,
        authority=authority,
        bridge=bridge,
        evidence=EvidenceStore(clock, evidence_path),
        rate_hz=50,
        tolerance_deg=tolerance_deg,
        settle_s=settle_s,
        contact_max_deg=contact_max_deg,
    )
    return profile, contract, executor, bridge, lease


def _command(profile, contract, lease, *, duration_s=0.2, target_rad=0.05):
    start = [math.radians(START_DEG[name]) for name in profile.joint_names]
    target = list(start)
    target[0] = target_rad
    return MotionCommand.from_dict(
        {
            "intent_id": "piper-trajectory",
            "idempotency_key": "piper-trajectory",
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": "test",
            "kind": "JOINT_TRAJECTORY",
            "profile": "moveit",
            "contract": contract.version.to_dict(),
            "trajectory": {
                "joint_names": list(profile.joint_names),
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
    )


def test_trajectory_completes_with_bus_verification() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(_command(profile, contract, lease))
    assert result.outcome == "COMPLETED", result
    assert result.bus_verified is True
    assert bridge.enable_calls == 1
    assert bridge.mode_calls == 1
    assert bridge.sent
    assert bridge.quick_stops == 0
    assert abs(bridge.joints["joint1"] - math.degrees(0.05)) < 0.2


def test_stop_after_frames_aborts() -> None:
    profile, contract, executor, bridge, lease = _setup()
    command = _command(profile, contract, lease, duration_s=0.6, target_rad=0.1)
    results = []
    worker = threading.Thread(target=lambda: results.append(executor.execute(command)))
    worker.start()
    deadline = time.monotonic() + 2.0
    while not bridge.sent and time.monotonic() < deadline:
        time.sleep(0.001)
    executor.request_stop()
    worker.join(3.0)
    assert not worker.is_alive()
    assert results[0].outcome == "ABORTED", results[0]


def test_lease_loss_mid_motion_holds_instead_of_quick_stop() -> None:
    # The per-frame lease gate rejects the next frame when the lease is gone;
    # the no-state _unknown path must re-read and hold at the measured pose,
    # not send the vendor quick stop (which can let the arm sag).
    profile, contract, executor, bridge, lease = _setup()
    command = _command(profile, contract, lease, duration_s=0.6, target_rad=0.1)
    results = []
    worker = threading.Thread(target=lambda: results.append(executor.execute(command)))
    worker.start()
    deadline = time.monotonic() + 2.0
    while not bridge.sent and time.monotonic() < deadline:
        time.sleep(0.001)
    executor.authority.authority.release(lease.lease_id, holder="operator")
    worker.join(3.0)
    assert not worker.is_alive()
    assert results[0].outcome == "UNKNOWN", results[0]
    assert "lease" in results[0].message
    assert bridge.quick_stops == 0
    assert bridge.hold_poses >= 1
    assert executor.safety.current_state().stop_latched is True
    assert bridge.quick_stops == 0
    assert bridge.hold_poses >= 1


def test_joint_deviation_latches_unknown() -> None:
    profile, contract, executor, bridge, lease = _setup(ignore_targets=True)
    result = executor.execute(_command(profile, contract, lease, duration_s=0.2, target_rad=0.1))
    assert result.outcome == "UNKNOWN", result
    assert result.reason_code == "MOTION_OUTCOME_UNKNOWN"
    assert bridge.quick_stops == 0
    assert bridge.hold_poses >= 1
    assert executor.safety.current_state().stop_latched is True


def test_contact_tolerant_deviation_reports_blocked_without_latch() -> None:
    # A blocked contact-tolerant step is a known pose, not an unknown outcome:
    # the insert descent must be able to retreat and retry without a latch.
    profile, contract, executor, bridge, lease = _setup(
        ignore_targets=True, contact_max_deg=6.0
    )
    command = _command(profile, contract, lease, duration_s=0.2,
                       target_rad=0.1)
    command.contact_tolerant = True
    result = executor.execute(command)
    assert result.outcome == "BLOCKED", result
    assert result.reason_code == "MOTION_BLOCKED"
    assert result.bus_verified is True
    assert result.measured_positions
    assert executor.safety.current_state().stop_latched is False
    assert bridge.quick_stops == 0


def test_blocked_without_a_measured_state_still_latches() -> None:
    # Fail closed: "contact" needs a fresh bus read. Without one the outcome is
    # UNKNOWN with the latch, even for a contact-tolerant command.
    profile, contract, executor, bridge, lease = _setup(contact_max_deg=6.0)
    command = _command(profile, contract, lease)
    command.contact_tolerant = True
    result = executor._blocked(command, executor.clock.now(), "contact", None)
    assert result.outcome == "UNKNOWN", result
    assert executor.safety.current_state().stop_latched is True


def test_contact_tolerant_without_a_window_still_latches() -> None:
    # The contact window is opt-in per deployment: with 0 (disabled) the
    # previous behaviour is unchanged even for a contact-tolerant command.
    profile, contract, executor, bridge, lease = _setup(ignore_targets=True)
    command = _command(profile, contract, lease, duration_s=0.2,
                       target_rad=0.1)
    command.contact_tolerant = True
    result = executor.execute(command)
    assert result.outcome == "UNKNOWN", result
    assert executor.safety.current_state().stop_latched is True


def test_missing_lease_rejects_before_any_frame() -> None:
    profile, contract, executor, bridge, lease = _setup()
    command = _command(profile, contract, lease)
    command.lease_id = "missing"
    result = executor.execute(command)
    assert result.outcome == "REJECTED", result
    assert bridge.sent == []
    assert bridge.enable_calls == 0


def test_validate_exposes_the_authority_report() -> None:
    profile, contract, executor, bridge, lease = _setup()
    report = executor.validate(_command(profile, contract, lease))
    assert report.approved is True
    assert report.point_count == 2


def _step_command(
    profile,
    contract,
    lease,
    *,
    duration_s: float = 1.0,
    target_rad: float = 0.05,
    joint: str = "joint1",
) -> MotionCommand:
    return MotionCommand.from_dict(
        {
            "intent_id": "piper-step",
            "idempotency_key": "piper-step",
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": "test",
            "kind": "JOINT_STEP",
            "profile": "step",
            "contract": contract.version.to_dict(),
            "joint_names": [joint],
            "target_positions": [target_rad],
            "duration_s": duration_s,
            "max_velocity_rad_s": 0.35,
            "verify_bus": True,
            "require_measured_state": True,
        }
    )


def test_step_completes_with_bus_verification() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(_step_command(profile, contract, lease, target_rad=0.05))
    assert result.outcome == "COMPLETED", result
    assert result.bus_verified is True
    assert bridge.enable_calls == 1
    assert bridge.mode_calls == 1
    assert bridge.quick_stops == 0
    assert abs(bridge.joints["joint1"] - math.degrees(0.05)) < 0.2
    # Untargeted joints stay at their measured start.
    assert abs(bridge.joints["joint4"] - START_DEG["joint4"]) < 0.2


def test_step_beyond_the_start_state_window_is_rejected() -> None:
    # The safety supervisor applies start_state_max_distance_rad (0.08) to a
    # step's target, so a 0.1 rad step is refused even though the step profile
    # allows 0.35 rad.
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(_step_command(profile, contract, lease, target_rad=0.1))
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "START_STATE"
    assert bridge.sent == []
    assert bridge.enable_calls == 0


def test_validate_approves_a_step() -> None:
    profile, contract, executor, bridge, lease = _setup()
    report = executor.validate(_step_command(profile, contract, lease))
    assert report.approved is True, report
    assert report.duration_s == 1.0


def test_step_beyond_the_profile_limit_is_rejected() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(
        _step_command(profile, contract, lease, target_rad=0.5)
    )
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "STEP_LIMIT"
    assert bridge.sent == []
    assert bridge.enable_calls == 0


def test_step_rejects_an_unknown_joint() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(
        _step_command(profile, contract, lease, joint="joint9")
    )
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "INVALID_COMMAND"
    assert bridge.sent == []
    assert bridge.enable_calls == 0


def _servo_command(
    profile,
    contract,
    lease,
    *,
    duration_s: float = 0.1,
    delta_rad: float = 0.02,
    profile_name: str = "pose",
    key: str = "piper-servo",
) -> MotionCommand:
    start = [math.radians(START_DEG[name]) for name in profile.joint_names]
    target = list(start)
    target[0] = start[0] + delta_rad
    return MotionCommand.from_dict(
        {
            "intent_id": key,
            "idempotency_key": key,
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": "servo-test",
            "kind": "SERVO",
            "profile": profile_name,
            "contract": contract.version.to_dict(),
            "joint_names": list(profile.joint_names),
            "target_positions": target,
            "duration_s": duration_s,
            "max_velocity_rad_s": 0.5,
            "verify_bus": True,
            "require_measured_state": True,
        }
    )


def test_servo_completes_with_bus_verification() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(_servo_command(profile, contract, lease))
    assert result.outcome == "COMPLETED", result
    assert result.bus_verified is True
    assert bridge.enable_calls == 1
    assert abs(bridge.joints["joint1"] - math.degrees(0.02)) < 0.2


def test_servo_validate_accepts_a_pose_setpoint() -> None:
    profile, contract, executor, bridge, lease = _setup()
    report = executor.validate(_servo_command(profile, contract, lease))
    assert report.approved is True
    assert abs(report.duration_s - 0.1) < 1e-9


def test_servo_rejects_a_step_beyond_the_tick_window() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(
        _servo_command(profile, contract, lease, delta_rad=0.06, key="servo-big")
    )
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "STEP_LIMIT"
    assert bridge.sent == []


def test_servo_rejects_a_duration_outside_the_window() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(
        _servo_command(profile, contract, lease, duration_s=0.01, key="servo-fast")
    )
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "DURATION_LIMIT"
    assert bridge.sent == []


def test_servo_rejects_a_non_pose_profile() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.execute(
        _servo_command(profile, contract, lease, profile_name="step",
                       key="servo-step-profile")
    )
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "UNKNOWN_PROFILE"
    assert bridge.sent == []


def test_step_clamps_an_out_of_envelope_start() -> None:
    # A stop can leave the arm just outside the profile (j2 < 0, j3 > 0). The
    # firmware clamps such targets, so an unclamped start would make the
    # measured pose differ from the interpolated setpoint by more than the
    # executor tolerance. The executor must clamp the start and target.
    profile, contract, executor, bridge, lease = _setup(clamp_targets=True)
    bridge.joints["joint2"] = -0.4
    bridge.joints["joint3"] = 0.9
    now = executor.clock.now()
    measured = RobotState(
        joint_names=list(profile.joint_names),
        positions=[math.radians(bridge.joints[name]) for name in profile.joint_names],
        velocities=[0.0] * len(profile.joint_names),
        gripper_position=0.0,
        base_duty=[0.0, 0.0, 0.0, 0.0],
        battery_voltage=0.0,
        profile_hash=profile.profile_hash,
        truth="measured",
        verification="bus",
        fresh=True,
        stamp=now,
    )
    executor.safety.update_state(measured, now)
    result = executor.execute(
        _step_command(
            profile, contract, lease, joint="joint3", target_rad=0.0, duration_s=3.0
        )
    )
    assert result.outcome == "COMPLETED", result
    assert result.bus_verified is True
    first = bridge.sent[0]
    assert first[1] == 0  # joint2 clamped from -0.4 deg to the 0 limit
    assert first[2] == 0  # joint3 clamped from +0.9 deg to the 0 limit


def test_trajectory_points_are_clamped_to_the_joint_limits() -> None:
    # joint2 has a lower limit of 0. Both an intermediate and the final point
    # ask for less; no frame may leave the envelope and the arm ends on it.
    profile, contract, executor, bridge, lease = _setup()
    command = _command(profile, contract, lease, duration_s=0.4)
    start = list(command.trajectory.points[0].positions)
    index = profile.joint_order.index("joint2")
    joint = profile.joint("joint2")
    points = []
    for step, time_from_start in enumerate((0.0, 0.2, 0.4)):
        positions = list(start)
        positions[index] = start[index] if step == 0 else joint.lower_rad - 0.02 * step
        points.append({"positions": positions, "time_from_start": time_from_start})
    command = MotionCommand.from_dict(
        {
            **command.to_dict(),
            "trajectory": {"joint_names": list(profile.joint_names), "points": points},
        }
    )
    result = executor.execute(command)
    assert result.outcome == "COMPLETED", result
    floor = math.degrees(joint.lower_rad) * 1000.0
    assert min(frame[index] for frame in bridge.sent) == floor


def test_trajectory_starts_from_the_clamped_measured_pose() -> None:
    profile, contract, executor, bridge, lease = _setup(clamp_targets=True)
    bridge.joints["joint2"] = -0.4
    bridge.joints["joint3"] = 0.9
    now = executor.clock.now()
    executor.safety.update_state(executor._robot_state(bridge.read_state(0.2), now), now)
    command = _command(profile, contract, lease)
    measured = [math.radians(bridge.joints[name]) for name in profile.joint_names]
    points = [
        {"positions": measured, "time_from_start": 0.0},
        {"positions": measured, "time_from_start": 0.2},
    ]
    command = MotionCommand.from_dict(
        {
            **command.to_dict(),
            "trajectory": {"joint_names": list(profile.joint_names), "points": points},
        }
    )
    result = executor.execute(command)
    assert result.outcome == "COMPLETED", result
    assert all(frame[1] == 0 and frame[2] == 0 for frame in bridge.sent)


def test_validate_rejects_an_unsupported_kind() -> None:
    profile, contract, executor, bridge, lease = _setup()
    command = _step_command(profile, contract, lease)
    command.kind = "POSE"
    command.profile = "pose"
    report = executor.validate(command)
    assert report.approved is False
    assert report.reason_code == "UNKNOWN_KIND"


def test_operator_stop_latches_safety_and_reports_unverified() -> None:
    profile, contract, executor, bridge, lease = _setup()
    result = executor.stop("operator", "test stop")
    assert result.accepted is True
    assert result.confirmation == "request_accepted"
    assert result.physical_stop == "unverified"
    assert result.safety.stop_latched is True
    assert bridge.quick_stops == 0
    assert bridge.hold_poses >= 1


def test_supplementary_stop_aborts_without_auto_recovery() -> None:
    # An external 0x150=0x01 physical stop is visible as arm_status=0x01.
    # The executor must abort, latch the non-certified label, and never
    # auto-send 0x150=0x02 or 0x471. The only 0x150 it may send is the
    # 0x01 quick-stop fallback when the measured-pose hold is unavailable.
    profile, contract, executor, bridge, lease = _setup(arm_status=1)
    result = executor.execute(_command(profile, contract, lease))
    assert result.outcome == "UNKNOWN", result
    assert "supplementary stop (non-certified" in result.message
    state = executor.safety.current_state()
    assert state.stop_latched is True
    assert any(
        "supplementary stop (non-certified" in item for item in state.violations
    )
    # Freshness/status is checked before any motion-enabling write; a
    # supplementary stop must not be preceded by enable/mode frames.
    assert bridge.enable_calls == 0
    assert bridge.mode_calls == 0
    assert bridge.quick_stops >= 1
    assert not hasattr(bridge, "exit_quick_stop")
    assert not hasattr(bridge, "reset")


def test_stop_holds_the_measured_pose_not_the_pending_target() -> None:
    profile, contract, executor, bridge, lease = _setup(ignore_targets=True)
    command = _command(profile, contract, lease, duration_s=0.6, target_rad=0.1)
    results = []
    worker = threading.Thread(target=lambda: results.append(executor.execute(command)))
    worker.start()
    deadline = time.monotonic() + 2.0
    while not bridge.sent and time.monotonic() < deadline:
        time.sleep(0.001)
    executor.request_stop()
    worker.join(3.0)
    assert results[0].outcome == "ABORTED"
    measured = tuple(
        int(round(bridge.joints[name] * 1000.0)) for name in profile.joint_names
    )
    assert bridge.sent[-1] == measured
    assert bridge.quick_stops == 0


def test_stop_falls_back_to_quick_stop_without_feedback() -> None:
    profile, contract, executor, bridge, lease = _setup()
    bridge.fail_reads = True
    result = executor.stop("operator", "test stop")
    assert result.accepted is True
    assert "fallback" in result.message
    assert bridge.quick_stops >= 1


def _evidence_records(path: Path) -> list[dict]:
    return [
        json.loads(line)
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]


def test_completed_motion_writes_evidence(tmp_path: Path) -> None:
    # The system layer's own evidence was empty on the 2026-12-01 M2b run
    # because the PiPER executor never called record_motion. A terminal result
    # must now carry an evidence id and one JSONL motion record.
    path = tmp_path / "evidence.jsonl"
    profile, contract, executor, bridge, lease = _setup(evidence_path=path)
    result = executor.execute(_command(profile, contract, lease))
    assert result.outcome == "COMPLETED", result
    assert result.evidence_id.startswith("ev-")
    records = _evidence_records(path)
    assert len(records) == 1
    record = records[0]
    assert record["kind"] == "motion"
    assert record["evidence_id"] == result.evidence_id
    assert record["contract_hash"] == contract.version.contract_hash
    assert record["request"]["kind"] == "JOINT_TRAJECTORY"
    assert record["validation"]["approved"] is True
    assert record["result"]["outcome"] == "COMPLETED"
    assert record["result"]["bus_verified"] is True
    assert record["observations"][0]["outcome"] == "COMPLETED"


def test_unknown_motion_writes_evidence(tmp_path: Path) -> None:
    path = tmp_path / "evidence.jsonl"
    profile, contract, executor, bridge, lease = _setup(
        ignore_targets=True, evidence_path=path
    )
    result = executor.execute(
        _command(profile, contract, lease, duration_s=0.2, target_rad=0.1)
    )
    assert result.outcome == "UNKNOWN", result
    assert result.evidence_id.startswith("ev-")
    records = _evidence_records(path)
    assert len(records) == 1
    assert records[0]["result"]["outcome"] == "UNKNOWN"
    assert records[0]["observations"][0]["bus_verified"] is False


def test_aborted_motion_writes_evidence(tmp_path: Path) -> None:
    path = tmp_path / "evidence.jsonl"
    profile, contract, executor, bridge, lease = _setup(evidence_path=path)
    command = _command(profile, contract, lease, duration_s=0.6, target_rad=0.1)
    results = []
    worker = threading.Thread(target=lambda: results.append(executor.execute(command)))
    worker.start()
    deadline = time.monotonic() + 2.0
    while not bridge.sent and time.monotonic() < deadline:
        time.sleep(0.001)
    executor.request_stop()
    worker.join(3.0)
    assert not worker.is_alive()
    assert results[0].outcome == "ABORTED", results[0]
    assert results[0].evidence_id.startswith("ev-")
    records = _evidence_records(path)
    assert len(records) == 1
    assert records[0]["result"]["outcome"] == "ABORTED"


def test_rejected_motion_writes_no_evidence(tmp_path: Path) -> None:
    path = tmp_path / "evidence.jsonl"
    profile, contract, executor, bridge, lease = _setup(evidence_path=path)
    command = _command(profile, contract, lease)
    command.lease_id = "missing"
    result = executor.execute(command)
    assert result.outcome == "REJECTED", result
    assert result.evidence_id == ""
    assert _evidence_records(path) == []


def _gripper_lease(executor, contract):
    return executor.authority.authority.acquire(
        holder="operator",
        scope="gripper",
        mode="exclusive",
        priority=100,
        ttl_ms=30_000,
        deadman_required=True,
        contract=contract.version,
    )


def _gripper_command(profile, contract, lease, position=0.0, duration=0.1):
    return MotionCommand.from_dict(
        {
            "intent_id": "piper-gripper",
            "idempotency_key": "piper-gripper",
            "lease_id": lease.lease_id,
            "holder": "operator",
            "source": "test",
            "kind": "GRIPPER",
            "profile": "gripper",
            "contract": contract.version.to_dict(),
            "gripper": {
                "position_rad": position,
                "max_velocity_rad_s": 0.05,
                "duration_s": duration,
                "verify_bus": True,
            },
            "verify_bus": True,
            "require_measured_state": True,
        }
    )


def test_gripper_command_closes_and_verifies_feedback() -> None:
    profile, contract, executor, bridge, lease = _setup()
    gripper_lease = _gripper_lease(executor, contract)
    result = executor.execute(_gripper_command(profile, contract, gripper_lease))
    assert result.outcome == "COMPLETED", result.message
    assert result.bus_verified is True
    assert bridge.gripper_sent == [(0, 1000, 0x01, 0x00)]
    assert "feedback angle" in result.message


def test_gripper_command_rejects_an_out_of_range_position() -> None:
    profile, contract, executor, bridge, lease = _setup()
    gripper_lease = _gripper_lease(executor, contract)
    result = executor.execute(
        _gripper_command(profile, contract, gripper_lease, position=0.2)
    )
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "JOINT_LIMIT"
    assert bridge.gripper_sent == []


def test_gripper_validate_accepts_the_new_kind() -> None:
    profile, contract, executor, bridge, lease = _setup()
    gripper_lease = _gripper_lease(executor, contract)
    report = executor.validate(_gripper_command(profile, contract, gripper_lease))
    assert report.approved, report.violations


def test_settle_tolerance_default_and_env_override(monkeypatch) -> None:
    from jcheng_vendor.piper_executor import _settle_tolerance

    monkeypatch.delenv("JCHENG_PIPER_SETTLE_TOLERANCE_DEG", raising=False)
    assert _settle_tolerance(0.5) == 0.5          # default unchanged
    monkeypatch.setenv("JCHENG_PIPER_SETTLE_TOLERANCE_DEG", "0.8")
    assert _settle_tolerance(0.5) == 0.8          # operator override
    monkeypatch.delenv("JCHENG_PIPER_SETTLE_TOLERANCE_DEG")
    assert _settle_tolerance(0.5) == 0.5

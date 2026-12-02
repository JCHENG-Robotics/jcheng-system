"""PiPER DDS runtime node tests (fake bridge, no hardware)."""

from __future__ import annotations

import math
from pathlib import Path
import time
from types import SimpleNamespace

import pytest
import rclpy
from builtin_interfaces.msg import Duration
from jcheng_interfaces.msg import (
    JointTrajectory,
    JointTrajectoryPoint,
    MotionCommand as MotionCommandMsg,
)
from jcheng_interfaces.srv import (
    AcquireLease,
    ArmSystem,
    GetCapabilities,
    GetSafetyState,
    ValidateMotion,
)
from jcheng_runtime.conversions import contract_to_msg
from rclpy.action import GoalResponse
from std_msgs.msg import Bool

from jcheng_vendor.piper_readonly import (
    ARM_STATUS_NORMAL,
    CTRL_MODE_CAN,
    PiperChannelState,
    PiperStatus,
)
from jcheng_vendor.piper_runtime_node import PiperRuntimeNode

JOINT_ORDER = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
START_DEG = {
    "joint1": 5.271,
    "joint2": 0.0,
    "joint3": 0.0,
    "joint4": 34.577,
    "joint5": 1.962,
    "joint6": 13.438,
}


def _status() -> PiperStatus:
    return PiperStatus(
        ctrl_mode=CTRL_MODE_CAN,
        arm_status=ARM_STATUS_NORMAL,
        mode_feed=0x01,
        teach_status=0x00,
        motion_status=0x00,
        trajectory_num=0x00,
        err_code=0x0000,
    )


class FakeBridge:
    publishers = {"jcheng_hardware"}

    def __init__(self) -> None:
        self.joints = dict(START_DEG)
        self.sent: list[tuple[int, ...]] = []
        self.quick_stops = 0
        self.holds = 0
        self.hold_poses = 0
        self.stale = False

    def enable_joints(self) -> int:
        return 6

    def enter_can_mode(self, speed_pct: int) -> int:
        return 1

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        self.sent.append(tuple(joints_mdeg))
        self.joints = {
            name: joints_mdeg[index] / 1000.0
            for index, name in enumerate(JOINT_ORDER)
        }
        return 6

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        self.hold_poses += 1
        return self.send_joint_targets(joints_mdeg)

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        state = PiperChannelState(
            joints_deg=dict(self.joints),
            status=_status(),
            gripper=None,
            frames=1,
        )
        now = time.monotonic() - (10.0 if self.stale else 0.0)
        state.status_at = now
        state.joint_seen_at = {name: now for name in self.joints}
        state.last_frame_at = now
        return state

    def hold(self) -> int:
        self.holds += 1
        return 6

    def quick_stop(self) -> int:
        self.quick_stops += 1
        return 1


class FakeGoal:
    def __init__(self, command) -> None:
        self.request = SimpleNamespace(command=command)
        self.feedbacks = []
        self.succeeded = False
        self.aborted = False

    def publish_feedback(self, feedback) -> None:
        self.feedbacks.append(feedback)

    def succeed(self) -> None:
        self.succeeded = True

    def abort(self) -> None:
        self.aborted = True


@pytest.fixture()
def runtime(root: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("JCHENG_ROOT", str(root))
    bridge = FakeBridge()
    if not rclpy.ok():
        rclpy.init()
    node = PiperRuntimeNode(bridge=bridge)
    node._initial_poll_once()
    try:
        yield node, bridge
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _arm(node: PiperRuntimeNode) -> None:
    request = ArmSystem.Request()
    request.operator_id = "pytest"
    request.checklist_hash = "checklist"
    request.confirm_phrase = node.safety.limits.arm_confirm_phrase
    request.contract = contract_to_msg(node.contract.version)
    request.profile_hash = node.profile.profile_hash
    response = node._arm(request, ArmSystem.Response())
    assert response.armed, response.message


def _lease(node: PiperRuntimeNode):
    request = AcquireLease.Request()
    request.holder = "pytest"
    request.scope = "arm"
    request.mode = "exclusive"
    request.priority = 100
    request.ttl_ms = 30_000
    request.deadman_required = True
    request.contract = contract_to_msg(node.contract.version)
    response = node._acquire(request, AcquireLease.Response())
    assert response.granted, response.message
    return response.lease


def _command(node: PiperRuntimeNode, lease_id: str) -> MotionCommandMsg:
    start = [math.radians(START_DEG[name]) for name in node.profile.joint_names]
    target = list(start)
    target[0] += 0.05
    trajectory = JointTrajectory()
    trajectory.joint_names = list(node.profile.joint_names)
    first = JointTrajectoryPoint()
    first.positions = start
    first.time_from_start = Duration(sec=0, nanosec=0)
    second = JointTrajectoryPoint()
    second.positions = target
    second.time_from_start = Duration(sec=0, nanosec=200_000_000)
    trajectory.points = [first, second]
    command = MotionCommandMsg()
    command.intent_id = "intent-piper-runtime"
    command.idempotency_key = "idem-piper-runtime"
    command.lease_id = lease_id
    command.source = "pytest"
    command.kind = "JOINT_TRAJECTORY"
    command.profile = "moveit"
    command.contract = contract_to_msg(node.contract.version)
    command.trajectory = trajectory
    command.duration_s = 0.2
    command.max_velocity_rad_s = 1.5
    command.max_acceleration_rad_s2 = 1.0
    command.verify_bus = True
    command.require_measured_state = True
    return command


def _step_command(node, lease_id, *, step_rad: float = 0.05) -> MotionCommandMsg:
    command = MotionCommandMsg()
    command.intent_id = "intent-piper-step"
    command.idempotency_key = "idem-piper-step"
    command.lease_id = lease_id
    command.source = "pytest"
    command.kind = "JOINT_STEP"
    command.profile = "step"
    command.contract = contract_to_msg(node.contract.version)
    command.joint_names = ["joint1"]
    command.target_positions = [math.radians(START_DEG["joint1"]) + step_rad]
    command.duration_s = 1.0
    command.max_velocity_rad_s = 0.35
    command.verify_bus = True
    command.require_measured_state = True
    return command


def test_goal_accepts_trajectory_and_joint_step_and_rejects_unsupported_kind(
    runtime,
) -> None:
    node, _ = runtime
    _arm(node)
    lease = _lease(node)
    assert node._goal(SimpleNamespace(command=_command(node, lease.lease_id))) == GoalResponse.ACCEPT
    assert node._goal(SimpleNamespace(command=_step_command(node, lease.lease_id))) == GoalResponse.ACCEPT

    gripper = _command(node, lease.lease_id)
    gripper.kind = "GRIPPER"
    gripper.profile = "gripper"
    gripper.trajectory = JointTrajectory()
    assert node._goal(SimpleNamespace(command=gripper)) == GoalResponse.REJECT


def test_validate_and_execute_a_trajectory(runtime) -> None:
    node, bridge = runtime
    _arm(node)
    lease = _lease(node)
    command = _command(node, lease.lease_id)
    response = node._validate(
        ValidateMotion.Request(command=command), ValidateMotion.Response()
    )
    assert response.approved, response.violations
    goal = FakeGoal(command)
    result = node._execute(goal)
    assert goal.succeeded is True
    assert result.result.outcome == "COMPLETED"
    assert bridge.sent


def test_validate_accepts_a_joint_step(runtime) -> None:
    node, _ = runtime
    _arm(node)
    lease = _lease(node)
    command = _step_command(node, lease.lease_id)
    response = node._validate(
        ValidateMotion.Request(command=command), ValidateMotion.Response()
    )
    assert response.approved, response.violations


def test_validate_rejects_an_unsupported_kind(runtime) -> None:
    node, _ = runtime
    _arm(node)
    lease = _lease(node)
    command = _command(node, lease.lease_id)
    command.kind = "SPIN"
    command.profile = "step"
    response = node._validate(
        ValidateMotion.Request(command=command), ValidateMotion.Response()
    )
    assert response.approved is False
    assert response.reason_code == "UNKNOWN_KIND"


def test_safety_stop_latches_and_reports(runtime) -> None:
    node, bridge = runtime
    _arm(node)
    node._on_safety_stop(Bool(data=True))
    state = node._get_safety(GetSafetyState.Request(), GetSafetyState.Response())
    assert state.state.stop_latched is True
    assert state.state.state == "STOP_LATCHED"
    assert bridge.quick_stops == 0
    assert bridge.hold_poses >= 1


def test_capabilities_do_not_claim_the_servo_publisher(runtime) -> None:
    node, _ = runtime
    response = node._capabilities(
        GetCapabilities.Request(), GetCapabilities.Response()
    )
    manifest = response.capabilities[0]
    assert manifest.name == "jcheng_piper_runtime"
    assert list(manifest.publishes) == []
    assert manifest.hardware_access is True


def test_initial_stale_feedback_cannot_arm(root: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("JCHENG_ROOT", str(root))
    bridge = FakeBridge()
    bridge.stale = True
    if not rclpy.ok():
        rclpy.init()
    node = PiperRuntimeNode(bridge=bridge)
    node._initial_poll_once()
    try:
        request = ArmSystem.Request()
        request.operator_id = "pytest"
        request.checklist_hash = "stale-feedback"
        request.confirm_phrase = node.safety.limits.arm_confirm_phrase
        request.contract = contract_to_msg(node.contract.version)
        request.profile_hash = node.profile.profile_hash
        response = node._arm(request, ArmSystem.Response())
        assert response.armed is False
        assert node.safety.current_state().stop_latched is True
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

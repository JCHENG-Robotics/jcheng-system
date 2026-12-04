"""PiperServoStreamSink tests: SERVO command shape and refusal handling."""

from types import SimpleNamespace

from jcheng_system_core.models import ContractVersion
from jcheng_vendor.piper_executor import SERVO_KIND
from jcheng_vendor.piper_servo import SERVO_PROFILE
from jcheng_vendor.piper_servo_stream import PiperServoStreamSink


class _FakeExecutor:
    def __init__(self, outcome: str = "COMPLETED") -> None:
        self.outcome = outcome
        self.commands = []

    def execute(self, command):
        self.commands.append(command)
        return SimpleNamespace(outcome=self.outcome,
                               reason_code="OK" if self.outcome == "COMPLETED"
                               else "STEP_LIMIT")


def _sink(outcome: str = "COMPLETED"):
    executor = _FakeExecutor(outcome)
    profile = SimpleNamespace(joint_names=["joint1", "joint2", "joint3",
                                           "joint4", "joint5", "joint6"])
    contract = ContractVersion(major=0, minor=8, patch=0,
                               contract_hash="sha256:" + "a" * 64)
    sink = PiperServoStreamSink(executor, profile, contract,
                                lease_id="lease-1", holder="operator")
    return sink, executor


def test_send_builds_a_complete_servo_command():
    sink, executor = _sink()
    assert sink.send([0.1, 0.2, 0.3, 0.4, 0.5, 0.6], 0.05) is True
    command = executor.commands[0]
    assert command.kind == SERVO_KIND
    assert command.profile == SERVO_PROFILE
    assert command.lease_id == "lease-1"
    assert command.holder == "operator"
    assert command.joint_names == ["joint1", "joint2", "joint3", "joint4",
                                   "joint5", "joint6"]
    assert command.target_positions == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    assert command.duration_s == 0.05
    assert command.verify_bus is True
    assert command.require_measured_state is True
    assert command.intent_id.startswith("servo-stream-")


def test_every_setpoint_gets_a_distinct_idempotency_key():
    sink, executor = _sink()
    sink.send([0.0] * 6, 0.05)
    sink.send([0.0] * 6, 0.05)
    keys = [command.idempotency_key for command in executor.commands]
    assert len(set(keys)) == 2


def test_a_non_completed_result_refuses_the_setpoint():
    sink, _ = _sink(outcome="REJECTED")
    assert sink.send([0.0] * 6, 0.05) is False
    assert sink.refused == 1 and sink.sent == 0
    assert sink.last_result.reason_code == "STEP_LIMIT"


def test_hold_is_recorded_without_latching():
    sink, executor = _sink()
    sink.hold("stale target")
    assert sink.last_hold == "stale target"
    assert executor.commands == []

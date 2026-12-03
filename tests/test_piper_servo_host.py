"""PiperServoStreamHost tests: lease gate, session lifecycle, state source."""

import math
import os
import time
from types import SimpleNamespace

import numpy as np

from jcheng_system_core.models import ContractVersion
from jcheng_system_core.servo import ServoStep
from jcheng_system_core.servo_stream import StreamOutcome
from jcheng_vendor.piper_servo_host import PiperServoStreamHost

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def make_step(target_positions=(0.01, 0.0, 0.0, 0.0, 0.0, 0.0)):
    return ServoStep(
        joint_names=JOINTS,
        target_positions=tuple(float(v) for v in target_positions),
        duration_s=0.05,
        tcp_position=(0.25, 0.0, 0.10),
        target_position=(0.25, 0.0, 0.10),
        remaining_position_error_m=0.0,
        remaining_rotation_error_rad=0.0,
        yaw_error_rad=0.0,
        joint_step_rad=0.01,
        converged=False,
        ik_position_error_m=0.0,
        ik_rotation_error_rad=0.0,
        iterations=1,
    )


class FakeAuthority:
    def __init__(self) -> None:
        self.lease = None

    def owner(self, scope, now=None):
        return self.lease


class FakeSafety:
    def __init__(self) -> None:
        self.latched = False

    def current_state(self):
        return SimpleNamespace(stop_latched=self.latched)


class FakeStack:
    def __init__(self) -> None:
        self.profile = SimpleNamespace(joint_names=list(JOINTS))
        self.version = ContractVersion(major=0, minor=8, patch=0,
                                       contract_hash="sha256:" + "a" * 64)
        self.authority = FakeAuthority()
        self.safety = FakeSafety()
        self._state = SimpleNamespace(positions=[0.0] * 6)
        self.hardware = SimpleNamespace(state=self._hardware_state)

    def _hardware_state(self, now=None, **kwargs):
        return self._state


class FakeResult:
    def __init__(self, outcome="COMPLETED", measured=None, verified=True):
        self.outcome = outcome
        self.reason_code = "OK"
        self.measured_positions = measured or [0.0] * 6
        self.bus_verified = verified


class FakeExecutor:
    def __init__(self) -> None:
        self.commands = []
        self.stops = []
        self.outcome = "COMPLETED"
        self.measured = [0.0] * 6
        self.verified = True

    def execute(self, command):
        self.commands.append(command)
        return FakeResult(self.outcome, self.measured, self.verified)

    def stop(self, operator_id, reason, now=None):
        self.stops.append((operator_id, reason))
        return SimpleNamespace()


def _lease(holder="operator", lease_id="lease-1"):
    return SimpleNamespace(lease_id=lease_id, holder=holder)


def make_host(tmp_path, seen=None, executor=None, stack=None):
    target = tmp_path / "target.json"
    if not target.exists():
        target.write_text('{"position": [0.25, 0.0, 0.017], "yaw_deg": 0.0}',
                          encoding="utf-8")
    stack = stack or FakeStack()
    executor = executor or FakeExecutor()

    def compute(current, target_tcp):
        if seen is not None:
            seen.append(np.asarray(current, dtype=np.float64))
        return make_step()

    host = PiperServoStreamHost(
        stack, executor, target_path=target, holder="operator", compute=compute)
    return host, stack, executor


def test_no_lease_means_no_setpoint(tmp_path):
    host, _, executor = make_host(tmp_path)
    assert host.tick(wall_now=time.time()) is None
    assert executor.commands == []
    assert host.sessions == 0


def test_a_matching_lease_starts_and_sends(tmp_path):
    host, stack, executor = make_host(tmp_path)
    stack.authority.lease = _lease()
    outcome = host.tick(wall_now=time.time())
    assert outcome is StreamOutcome.STEPPED
    assert host.sessions == 1
    command = executor.commands[0]
    assert command.lease_id == "lease-1"
    assert command.holder == "operator"
    assert command.duration_s == 0.05


def test_a_holder_mismatch_never_starts(tmp_path):
    host, stack, executor = make_host(tmp_path)
    stack.authority.lease = _lease(holder="someone-else")
    assert host.tick(wall_now=time.time()) is None
    assert executor.commands == []
    assert host.sessions == 0


def test_the_next_state_comes_from_the_bus_verified_result(tmp_path):
    seen = []
    host, _, executor = make_host(tmp_path, seen=seen)
    host.stack.authority.lease = _lease()
    executor.measured = [0.2] * 6
    host.tick(wall_now=time.time())
    host.tick(wall_now=time.time())
    assert len(seen) == 2
    assert np.allclose(seen[0], 0.0)
    assert np.allclose(seen[1], 0.2)


def test_a_refused_setpoint_stops_the_session(tmp_path):
    host, stack, executor = make_host(tmp_path)
    stack.authority.lease = _lease()
    executor.outcome = "REJECTED"
    host.tick(wall_now=time.time())
    assert len(executor.stops) == 1
    assert host.last_outcome is StreamOutcome.REJECTED
    assert host.stops == 1


def test_lease_loss_ends_the_session(tmp_path):
    host, stack, executor = make_host(tmp_path)
    stack.authority.lease = _lease()
    host.tick(wall_now=time.time())
    stack.authority.lease = None
    host.tick(wall_now=time.time())
    assert len(executor.stops) == 1
    assert host.stops == 1


def test_a_latched_safety_ends_the_session(tmp_path):
    host, stack, executor = make_host(tmp_path)
    stack.authority.lease = _lease()
    host.tick(wall_now=time.time())
    stack.safety.latched = True
    host.tick(wall_now=time.time())
    assert len(executor.stops) == 1


def test_a_stale_target_holds_then_stops(tmp_path):
    host, stack, executor = make_host(tmp_path)
    stack.authority.lease = _lease()
    old = time.time() - 10.0
    target = tmp_path / "target.json"
    os.utime(target, (old, old))
    outcomes = [host.tick(wall_now=time.time()) for _ in range(10)]
    assert outcomes[0] is StreamOutcome.HELD_STALE
    assert outcomes[-1] is StreamOutcome.STOPPED
    assert executor.commands == []
    assert len(executor.stops) == 1


def test_a_missing_target_holds(tmp_path):
    target = tmp_path / "target.json"
    target.write_text("{}", encoding="utf-8")
    stack = FakeStack()
    stack.authority.lease = _lease()
    host = PiperServoStreamHost(
        stack, FakeExecutor(), target_path=tmp_path / "missing.json",
        holder="operator", compute=lambda current, tcp: make_step())
    assert host.tick(wall_now=time.time()) is StreamOutcome.HELD_STALE


def test_a_tick_writes_the_evidence_log(tmp_path):
    import json

    log = tmp_path / "stream.jsonl"
    target = tmp_path / "target.json"
    target.write_text('{"position": [0.25, 0.0, 0.017], "yaw_deg": 0.0}',
                      encoding="utf-8")
    stack = FakeStack()
    stack.authority.lease = _lease()
    host = PiperServoStreamHost(
        stack, FakeExecutor(), target_path=target, holder="operator",
        compute=lambda current, tcp: make_step(), log_path=log)
    host.tick(wall_now=time.time())
    records = [json.loads(line) for line in log.read_text().splitlines()]
    assert records and records[0]["outcome"] == "STEPPED"
    assert records[0]["sessions"] == 1
    host.close()

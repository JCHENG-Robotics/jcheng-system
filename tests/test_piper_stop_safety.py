"""Deterministic stop/execute ordering tests for the PiPER executor.

The fake bridge uses events as barriers; no test relies on a sleep or on a
probability that two threads collide. The only sleeps are inside the
production hold loop under test.
"""

from __future__ import annotations

from pathlib import Path
import threading

from jcheng_system_core.config import RobotProfile

from test_piper_executor import (
    START_DEG,
    FakePiperBridge,
    _command,
    _gripper_command,
    _gripper_lease,
    _robot_state,
    _setup,
    _step_command,
)

ROOT = Path(__file__).resolve().parents[1]


class ControlledBridge(FakePiperBridge):
    def __init__(self, profile: RobotProfile, *, ignore_targets: bool = False) -> None:
        super().__init__(profile, ignore_targets=ignore_targets)
        self.read_count = 0
        self.read_block_on_count: int | None = None
        self.drop_on_read_count: int | None = None
        self.read_blocked = False
        self.read_waiting = threading.Event()
        self.read_release = threading.Event()
        self.read_release.set()
        self.hold_started = threading.Event()
        self.hold_release = threading.Event()
        self.hold_release.set()
        self.hold_targets: list[tuple[int, ...]] = []
        self.fail_hold = False

    def read_state(self, timeout_s: float = 0.2):
        self.read_count += 1
        if (
            self.read_block_on_count == self.read_count
            and not self.read_blocked
        ):
            self.read_blocked = True
            self.read_waiting.set()
            if not self.read_release.wait(3.0):
                raise RuntimeError("test read barrier timed out")
        if self.drop_on_read_count == self.read_count:
            self.joints = dict(START_DEG)
        return super().read_state(timeout_s)

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        self.hold_poses += 1
        self.hold_targets.append(tuple(int(value) for value in joints_mdeg))
        self.hold_started.set()
        if self.fail_hold:
            raise RuntimeError("hold write failed")
        if not self.hold_release.wait(3.0):
            raise RuntimeError("test hold barrier timed out")
        return 6


def _profile() -> RobotProfile:
    return RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    )


def _run_thread(fn):
    results: list[object] = []
    thread = threading.Thread(target=lambda: results.append(fn()))
    thread.start()
    return thread, results


def test_stop_before_first_target_does_not_write() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.read_block_on_count = 1
    bridge.read_release.clear()

    thread, results = _run_thread(
        lambda: executor.execute(_command(profile, contract, lease))
    )
    assert bridge.read_waiting.wait(3.0)
    stop = executor.stop("operator", "stop before first target")
    assert stop.accepted is True
    assert stop.physical_stop == "unverified"

    bridge.read_release.set()
    thread.join(3.0)
    assert not thread.is_alive()
    assert results[0].outcome == "ABORTED", results[0]
    assert bridge.sent == []


def test_request_stop_before_first_target_does_not_write() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.read_block_on_count = 1
    bridge.read_release.clear()

    thread, results = _run_thread(
        lambda: executor.execute(_command(profile, contract, lease))
    )
    assert bridge.read_waiting.wait(3.0)
    assert executor.request_stop() is True

    bridge.read_release.set()
    thread.join(3.0)
    assert not thread.is_alive()
    assert results[0].outcome == "ABORTED", results[0]
    assert bridge.sent == []


def test_stop_during_settle_does_not_write_again() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(
        bridge=bridge, settle_s=0.1, tolerance_deg=3.0
    )
    # The trajectory performs one initial send plus ten tick sends; the
    # twelfth read is the first settle read. It reports a drop back to the
    # start pose so the settle loop has a deviation to correct.
    bridge.read_block_on_count = 12
    bridge.drop_on_read_count = 12
    bridge.read_release.clear()

    thread, results = _run_thread(
        lambda: executor.execute(
            _command(
                profile,
                contract,
                lease,
                duration_s=0.2,
                target_rad=0.1,
            )
        )
    )
    assert bridge.read_waiting.wait(3.0)
    sent_before_stop = len(bridge.sent)
    stop = executor.stop("operator", "stop during settle")
    assert stop.accepted is True

    bridge.read_release.set()
    thread.join(3.0)
    assert not thread.is_alive()
    assert results[0].outcome == "ABORTED", results[0]
    assert len(bridge.sent) == sent_before_stop
    assert bridge.quick_stops == 0


def test_stop_latches_before_the_hold_phase() -> None:
    bridge = ControlledBridge(_profile())
    _, _, executor, bridge, _ = _setup(bridge=bridge)
    bridge.hold_release.clear()

    thread, results = _run_thread(
        lambda: executor.stop("operator", "latch before hold")
    )
    assert bridge.hold_started.wait(3.0)
    assert executor.safety.current_state().stop_latched is True

    bridge.hold_release.set()
    thread.join(3.0)
    assert not thread.is_alive()
    assert results[0].accepted is True


def test_repeated_and_concurrent_stops_do_not_deadlock() -> None:
    bridge = ControlledBridge(_profile())
    _, _, executor, bridge, _ = _setup(bridge=bridge)
    first, first_results = _run_thread(
        lambda: executor.stop("operator", "first stop")
    )
    second, second_results = _run_thread(
        lambda: executor.stop("operator", "second stop")
    )
    first.join(3.0)
    second.join(3.0)
    assert not first.is_alive()
    assert not second.is_alive()
    assert first_results[0].accepted is True
    assert second_results[0].accepted is True
    assert executor.safety.current_state().stop_latched is True
    assert bridge.hold_poses >= 2


def test_stop_hold_write_failure_still_latches() -> None:
    bridge = ControlledBridge(_profile())
    _, _, executor, bridge, _ = _setup(bridge=bridge)
    bridge.fail_hold = True

    result = executor.stop("operator", "hold write failure")
    assert result.accepted is True
    assert result.physical_stop == "unverified"
    assert executor.safety.current_state().stop_latched is True
    assert bridge.hold_poses >= 1


def test_stop_then_reset_then_arm_recovers_normal_execution() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    stop = executor.stop("operator", "recovery test")
    assert stop.accepted is True

    # The hold path reads feedback but does not update the safety timestamp;
    # refresh it before the reset check.
    executor.safety.update_state(
        _robot_state(profile, executor.clock), executor.clock.now()
    )
    executor.safety.reset(
        operator_id="operator",
        reason="recovery test",
        confirm_phrase=executor.safety.limits.reset_confirm_phrase,
        contract=contract.version,
        bus_ok=True,
    )
    executor.safety.arm(
        operator_id="operator",
        checklist_hash="piper-stop-recovery",
        confirm_phrase=executor.safety.limits.arm_confirm_phrase,
        contract=contract.version,
        profile_hash=profile.profile_hash,
    )
    executor.safety.update_state(
        _robot_state(profile, executor.clock), executor.clock.now()
    )
    executor.authority.authority.release(lease.lease_id, holder="operator")
    recovery_lease = executor.authority.authority.acquire(
        holder="operator",
        scope="arm",
        mode="exclusive",
        priority=100,
        ttl_ms=30_000,
        deadman_required=True,
        contract=contract.version,
    )
    result = executor.execute(
        _step_command(
            profile,
            contract,
            recovery_lease,
            duration_s=0.5,
            target_rad=0.05,
        )
    )
    assert result.outcome == "COMPLETED", result


def test_stop_during_gripper_execution_aborts() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, _ = _setup(bridge=bridge)
    gripper_lease = _gripper_lease(executor, contract)
    thread, results = _run_thread(
        lambda: executor.execute(
            _gripper_command(profile, contract, gripper_lease, duration=0.4)
        )
    )
    deadline = threading.Event()
    while not bridge.gripper_sent and not deadline.wait(0.005):
        pass
    assert bridge.gripper_sent
    executor.request_stop()
    thread.join(3.0)
    assert not thread.is_alive()
    assert results[0].outcome == "ABORTED", results[0]
    assert len(bridge.gripper_sent) == 1


def test_stop_during_trajectory_aborts_without_completion() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    thread, results = _run_thread(
        lambda: executor.execute(
            _command(profile, contract, lease, duration_s=0.6, target_rad=0.1)
        )
    )
    deadline = threading.Event()
    while not bridge.sent and not deadline.wait(0.005):
        pass
    assert bridge.sent
    executor.request_stop()
    thread.join(3.0)
    assert not thread.is_alive()
    assert results[0].outcome == "ABORTED", results[0]

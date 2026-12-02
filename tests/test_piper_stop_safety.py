"""Deterministic stop/execute ordering tests for the PiPER executor.

The fake bridge uses events as barriers; no test relies on a sleep or on a
probability that two threads collide. The only sleeps are inside the
production hold loop under test.
"""

from __future__ import annotations

import json
from pathlib import Path
import threading
import time

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.errors import MotionRejected
from jcheng_system_core.gateway import GatewayApp
from jcheng_vendor.piper_stack import PiperStack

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
        self.second_hold_started = threading.Event()
        self.hold_release = threading.Event()
        self.hold_release.set()
        self.hold_targets: list[tuple[int, ...]] = []
        self.fail_hold = False
        self.send_started = threading.Event()
        self.send_release = threading.Event()
        self.send_release.set()
        self.fail_send = False

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        self.send_started.set()
        if not self.send_release.wait(3.0):
            raise RuntimeError("test send barrier timed out")
        if self.fail_send:
            raise MotionRejected("TEST_WRITE", "injected write failure")
        return super().send_joint_targets(joints_mdeg)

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
        if self.hold_poses >= 2:
            self.second_hold_started.set()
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


TOKEN = "aqa-stop-token"


def _headers() -> dict[str, str]:
    return {"authorization": f"Bearer {TOKEN}", "content-type": "application/json"}


def _gateway(bridge: ControlledBridge) -> tuple[PiperStack, GatewayApp]:
    stack = PiperStack.build(ROOT, bridge)
    stack.sync_state()
    return stack, GatewayApp(stack, TOKEN)


def _post(app: GatewayApp, path: str, payload: dict) -> tuple[int, dict]:
    return app.handle(
        "POST",
        path,
        _headers(),
        json.dumps(payload).encode("utf-8"),
    )


def test_gateway_reset_and_arm_are_rejected_during_stop_hold() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    bridge.hold_release.clear()
    stop_body = {"operator_id": "operator", "reason": "gateway stop"}
    stop_results = []
    stop_thread = threading.Thread(
        target=lambda: stop_results.append(_post(app, "/v1/motion/stop", stop_body))
    )
    stop_thread.start()
    assert bridge.hold_started.wait(3.0)

    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "must wait",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    assert stack.safety.current_state().stop_latched is True

    arm_status, arm_payload = _post(
        app,
        "/v1/safety/arm",
        {
            "operator_id": "operator",
            "checklist_hash": "must-wait",
            "confirm_phrase": stack.safety.limits.arm_confirm_phrase,
            "contract": stack.version.to_dict(),
            "profile_hash": stack.profile.profile_hash,
        },
    )
    assert arm_status != 200
    assert arm_payload["error"]["code"] == "SAFETY_STOP_LATCHED"

    bridge.hold_release.set()
    stop_thread.join(3.0)
    assert not stop_thread.is_alive()
    assert stop_results[0][0] == 200
    assert stack.safety.current_state().stop_latched is True


def test_gateway_two_stops_and_reset_are_serialized() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    bridge.hold_release.clear()
    stop_body = {"operator_id": "operator", "reason": "concurrent stop"}
    results = []
    threads = [
        threading.Thread(
            target=lambda: results.append(_post(app, "/v1/motion/stop", stop_body))
        )
        for _ in range(2)
    ]
    for thread in threads:
        thread.start()
    assert bridge.hold_started.wait(3.0)

    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "during stops",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"

    bridge.hold_release.set()
    for thread in threads:
        thread.join(3.0)
        assert not thread.is_alive()
    assert [status for status, _ in results] == [200, 200]
    assert stack.safety.current_state().stop_latched is True


def test_gateway_stop_hold_failure_can_recover_after_hold() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    bridge.fail_hold = True
    status, payload = _post(
        app,
        "/v1/motion/stop",
        {"operator_id": "operator", "reason": "hold failure"},
    )
    assert status == 200, payload
    assert stack.safety.current_state().stop_latched is True

    bridge.fail_hold = False
    stack.sync_state()
    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "recover",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    assert reset_status == 200, reset_payload
    assert stack.safety.current_state().stop_latched is False


def test_gateway_normal_reset_arm_execute_after_stop() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    status, payload = _post(
        app,
        "/v1/motion/stop",
        {"operator_id": "operator", "reason": "stop then recover"},
    )
    assert status == 200, payload

    stack.sync_state()
    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "normal recovery",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    assert reset_status == 200, reset_payload
    arm_status, arm_payload = _post(
        app,
        "/v1/safety/arm",
        {
            "operator_id": "operator",
            "checklist_hash": "normal-recovery",
            "confirm_phrase": stack.safety.limits.arm_confirm_phrase,
            "contract": stack.version.to_dict(),
            "profile_hash": stack.profile.profile_hash,
        },
    )
    assert arm_status == 200, arm_payload

    lease = stack.lease()
    command = stack.command(lease.lease_id)
    execute_status, execute_payload = _post(
        app, "/v1/motion/execute", command.to_dict()
    )
    assert execute_status == 200, execute_payload
    assert execute_payload["outcome"] == "COMPLETED"


def test_stop_waits_for_one_blocked_write_and_not_the_trajectory() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.send_release.clear()
    execution = []
    worker = threading.Thread(
        target=lambda: execution.append(
            executor.execute(
                _command(
                    profile,
                    contract,
                    lease,
                    duration_s=0.6,
                    target_rad=0.1,
                )
            )
        )
    )
    worker.start()
    assert bridge.send_started.wait(3.0)

    stop_started = threading.Event()
    stop_result = []
    stop_t0 = time.monotonic()

    def _stop() -> None:
        stop_started.set()
        stop_result.append(executor.stop("operator", "blocked write"))

    stopper = threading.Thread(target=_stop)
    stopper.start()
    assert stop_started.wait(3.0)
    bridge.send_release.set()
    stopper.join(3.0)
    worker.join(3.0)
    stop_elapsed = time.monotonic() - stop_t0

    assert not stopper.is_alive()
    assert not worker.is_alive()
    assert stop_result[0].accepted is True
    assert execution[0].outcome == "ABORTED", execution[0]
    # The first target was already admitted when stop arrived; no further
    # normal target is written after the stop.
    assert len(bridge.sent) == 1
    assert stop_elapsed < 2.0
    print(f"AQA03 blocked-write stop elapsed: {stop_elapsed:.6f}s")


def test_write_error_unknown_hold_does_not_deadlock_with_stop() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.fail_send = True
    bridge.hold_release.clear()
    execution = []
    worker = threading.Thread(
        target=lambda: execution.append(
            executor.execute(_command(profile, contract, lease))
        )
    )
    worker.start()
    assert bridge.hold_started.wait(3.0)

    stop_started = threading.Event()
    stop_result = []

    def _stop() -> None:
        stop_started.set()
        stop_result.append(executor.stop("operator", "write error"))

    stopper = threading.Thread(target=_stop)
    stopper.start()
    assert stop_started.wait(3.0)
    bridge.hold_release.set()
    stopper.join(3.0)
    worker.join(3.0)

    assert not stopper.is_alive()
    assert not worker.is_alive()
    assert stop_result[0].accepted is True
    assert execution[0].outcome == "UNKNOWN", execution[0]
    assert executor.safety.current_state().stop_latched is True


def test_repeated_stop_during_abort_hold_does_not_deadlock() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.hold_release.clear()
    execution = []
    worker = threading.Thread(
        target=lambda: execution.append(
            executor.execute(
                _command(
                    profile,
                    contract,
                    lease,
                    duration_s=0.6,
                    target_rad=0.1,
                )
            )
        )
    )
    worker.start()
    assert bridge.send_started.wait(3.0)
    request = threading.Thread(target=executor.request_stop)
    request.start()
    assert bridge.hold_started.wait(3.0)
    stopper = threading.Thread(
        target=lambda: executor.stop("operator", "repeat stop")
    )
    stopper.start()
    bridge.hold_release.set()
    request.join(3.0)
    stopper.join(3.0)
    worker.join(3.0)
    assert not request.is_alive()
    assert not stopper.is_alive()
    assert not worker.is_alive()
    assert execution[0].outcome == "ABORTED", execution[0]


def test_unknown_hold_does_not_hold_the_stop_gate() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.fail_send = True
    bridge.hold_release.clear()
    execution = []
    worker = threading.Thread(
        target=lambda: execution.append(
            executor.execute(_command(profile, contract, lease))
        )
    )
    worker.start()
    assert bridge.hold_started.wait(3.0)

    acquired = executor._stop_gate_lock.acquire(blocking=False)
    assert acquired, "stop gate was held during an unknown/aborted hold"
    executor._stop_gate_lock.release()
    bridge.hold_release.set()
    worker.join(3.0)
    assert not worker.is_alive()
    assert execution[0].outcome == "UNKNOWN", execution[0]


def test_lease_revoke_during_stop_hold_exits_bounded() -> None:
    bridge = ControlledBridge(_profile())
    stack = PiperStack.build(ROOT, bridge)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id)
    execution = []
    worker = threading.Thread(target=lambda: execution.append(stack.arbiter.execute(command)))
    worker.start()
    deadline = time.monotonic() + 3.0
    while not bridge.sent and time.monotonic() < deadline:
        time.sleep(0.001)
    assert bridge.sent

    bridge.hold_release.clear()
    stop_thread = threading.Thread(
        target=lambda: stack.arbiter.stop("operator", "stop before revoke")
    )
    stop_thread.start()
    assert bridge.hold_started.wait(3.0)

    revoked = []
    revoke_thread = threading.Thread(
        target=lambda: revoked.append(
            stack.authority.revoke(
                lease.lease_id,
                "operator",
                "revoke during stop",
                stack.version,
            )
        )
    )
    revoke_thread.start()
    bridge.hold_release.set()
    stop_thread.join(3.0)
    revoke_thread.join(3.0)
    worker.join(3.0)

    assert not stop_thread.is_alive()
    assert not revoke_thread.is_alive()
    assert not worker.is_alive()
    assert revoked == [True]
    assert execution[0].outcome in {"ABORTED", "UNKNOWN"}, execution[0]
    assert stack.safety.current_state().stop_latched is True


def test_execute_admission_rejected_while_request_stop_hold_active() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.hold_release.clear()
    stop_result = []
    stopper = threading.Thread(
        target=lambda: stop_result.append(executor.request_stop())
    )
    stopper.start()
    assert bridge.hold_started.wait(3.0)

    result = executor.execute(_command(profile, contract, lease))

    assert result.outcome == "REJECTED", result
    assert result.reason_code == "SAFETY_STOP_LATCHED"
    assert bridge.sent == []
    assert executor.safety.current_state().stop_latched is False

    bridge.hold_release.set()
    stopper.join(3.0)
    assert not stopper.is_alive()
    assert stop_result == [True]


def test_reset_and_arm_rejected_during_unknown_hold() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id)
    bridge.fail_send = True
    bridge.hold_release.clear()
    execution = []
    worker = threading.Thread(
        target=lambda: execution.append(stack.arbiter.execute(command))
    )
    worker.start()
    assert bridge.hold_started.wait(3.0)

    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "during unknown hold",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    arm_status, arm_payload = _post(
        app,
        "/v1/safety/arm",
        {
            "operator_id": "operator",
            "checklist_hash": "during-unknown-hold",
            "confirm_phrase": stack.safety.limits.arm_confirm_phrase,
            "contract": stack.version.to_dict(),
            "profile_hash": stack.profile.profile_hash,
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    assert arm_status != 200
    assert arm_payload["error"]["code"] == "SAFETY_STOP_LATCHED"

    bridge.hold_release.set()
    worker.join(3.0)
    assert not worker.is_alive()
    assert execution[0].outcome == "UNKNOWN", execution[0]


def test_reset_and_arm_rejected_during_aborted_hold() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id, duration_s=2.0)
    bridge.hold_release.clear()
    execution = []
    worker = threading.Thread(
        target=lambda: execution.append(stack.arbiter.execute(command))
    )
    worker.start()
    deadline = time.monotonic() + 3.0
    while not bridge.sent and time.monotonic() < deadline:
        time.sleep(0.001)
    assert bridge.sent

    request = threading.Thread(target=stack.arbiter.request_stop)
    request.start()
    assert bridge.second_hold_started.wait(10.0)
    assert bridge.hold_poses >= 2

    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "during aborted hold",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    arm_status, arm_payload = _post(
        app,
        "/v1/safety/arm",
        {
            "operator_id": "operator",
            "checklist_hash": "during-aborted-hold",
            "confirm_phrase": stack.safety.limits.arm_confirm_phrase,
            "contract": stack.version.to_dict(),
            "profile_hash": stack.profile.profile_hash,
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    assert arm_status != 200
    assert arm_payload["error"]["code"] == "SAFETY_STOP_LATCHED"

    bridge.hold_release.set()
    request.join(3.0)
    worker.join(3.0)
    assert not request.is_alive()
    assert not worker.is_alive()
    assert execution[0].outcome == "ABORTED", execution[0]
    assert stack.safety.current_state().stop_latched is False


def test_stop_request_linearizes_count_before_advisory_event() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    bridge.hold_release.clear()
    counts_at_event = []
    original_set = executor._stop_event.set

    def checked_set() -> None:
        counts_at_event.append(executor._stop_holds_active)
        original_set()

    executor._stop_event.set = checked_set  # type: ignore[method-assign]
    stopper = threading.Thread(target=executor.request_stop)
    stopper.start()
    assert bridge.hold_started.wait(3.0)
    assert counts_at_event
    assert counts_at_event[0] >= 1
    bridge.hold_release.set()
    stopper.join(3.0)
    assert not stopper.is_alive()


def test_hold_count_without_event_still_rejects_admission() -> None:
    bridge = ControlledBridge(_profile())
    profile, contract, executor, bridge, lease = _setup(bridge=bridge)
    with executor._stop_count_lock:
        executor._stop_holds_active += 1
    try:
        result = executor.execute(_command(profile, contract, lease))
    finally:
        with executor._stop_count_lock:
            executor._stop_holds_active -= 1
    assert result.outcome == "REJECTED", result
    assert result.reason_code == "SAFETY_STOP_LATCHED"
    assert bridge.sent == []


def test_unknown_guard_is_established_before_latch() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id)
    bridge.fail_send = True
    original_latch = stack.safety.latch
    entered = threading.Event()
    release = threading.Event()

    def blocked_latch(*args, **kwargs):
        entered.set()
        if not release.wait(3.0):
            raise RuntimeError("latch barrier timed out")
        return original_latch(*args, **kwargs)

    stack.safety.latch = blocked_latch  # type: ignore[method-assign]
    worker = threading.Thread(target=lambda: stack.arbiter.execute(command))
    worker.start()
    assert entered.wait(3.0)
    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "during unknown latch",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    arm_status, arm_payload = _post(
        app,
        "/v1/safety/arm",
        {
            "operator_id": "operator",
            "checklist_hash": "during-unknown-latch",
            "confirm_phrase": stack.safety.limits.arm_confirm_phrase,
            "contract": stack.version.to_dict(),
            "profile_hash": stack.profile.profile_hash,
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    assert arm_status != 200
    assert arm_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    release.set()
    worker.join(3.0)
    assert not worker.is_alive()


def test_unknown_guard_covers_terminal_result() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id)
    bridge.fail_send = True
    original_result = stack.arbiter.trajectory._result
    entered = threading.Event()
    release = threading.Event()

    def blocked_result(*args, **kwargs):
        entered.set()
        if not release.wait(3.0):
            raise RuntimeError("result barrier timed out")
        return original_result(*args, **kwargs)

    stack.arbiter.trajectory._result = blocked_result  # type: ignore[method-assign]
    worker = threading.Thread(target=lambda: stack.arbiter.execute(command))
    worker.start()
    assert entered.wait(3.0)
    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "during terminal result",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    release.set()
    worker.join(3.0)
    assert not worker.is_alive()


def test_stop_guard_covers_end_motion_and_result() -> None:
    bridge = ControlledBridge(_profile())
    stack, app = _gateway(bridge)
    stack.arm()
    original_end = stack.safety.end_motion
    entered = threading.Event()
    release = threading.Event()

    def blocked_end():
        entered.set()
        if not release.wait(3.0):
            raise RuntimeError("end_motion barrier timed out")
        return original_end()

    stack.safety.end_motion = blocked_end  # type: ignore[method-assign]
    stop_results = []
    stopper = threading.Thread(
        target=lambda: stop_results.append(
            _post(
                app,
                "/v1/motion/stop",
                {"operator_id": "operator", "reason": "terminal guard"},
            )
        )
    )
    stopper.start()
    assert entered.wait(3.0)
    reset_status, reset_payload = _post(
        app,
        "/v1/safety/reset",
        {
            "operator_id": "operator",
            "reason": "during stop terminal",
            "confirm_phrase": stack.safety.limits.reset_confirm_phrase,
            "contract": stack.version.to_dict(),
        },
    )
    assert reset_status != 200
    assert reset_payload["error"]["code"] == "SAFETY_STOP_LATCHED"
    release.set()
    stopper.join(3.0)
    assert not stopper.is_alive()
    assert stop_results[0][0] == 200

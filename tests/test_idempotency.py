"""T04 / SYS-005: bounded idempotency admission and no duplicate execution."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import threading

import pytest

from jcheng_system_core.errors import MotionRejected
from jcheng_system_core.idempotency import IdempotencyCache
from jcheng_system_core.stack import MockStack

from test_piper_executor import _command, _setup as _piper_setup
from jcheng_vendor.piper_executor import _StopAbort
from test_vendor_executor_c2p import _setup as _vendor_setup

ROOT = Path(__file__).resolve().parents[1]


class FailingEvidence:
    def record_motion(self, *args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("evidence write failed")

    def record_event(self, *args, **kwargs):  # type: ignore[no-untyped-def]
        pass


def test_cache_state_machine_and_capacity() -> None:
    cache = IdempotencyCache(max_entries=2)
    assert cache.admit("a", "h1").status == "admitted"
    assert cache.admit("a", "h1").status == "in_progress"
    assert cache.admit("a", "h2").status == "conflict"
    cache.complete("a", "h1", "result-a")
    assert cache.admit("a", "h1").status == "terminal"
    assert cache.admit("b", "h2").status == "admitted"
    assert cache.admit("c", "h3").status == "full"
    # terminal/in-progress entries are never evicted by admission
    assert len(cache) == 2
    cache.cancel("b", "h2")
    assert cache.admit("c", "h3").status == "admitted"
    assert len(cache) == 2


def test_cache_cancel_does_not_remove_terminal() -> None:
    cache = IdempotencyCache(max_entries=2)
    cache.admit("a", "h")
    cache.complete("a", "h", "result")
    cache.cancel("a", "h")
    assert cache.admit("a", "h").status == "terminal"


def test_piper_duplicate_in_progress_and_terminal() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-concurrent"
    entered = threading.Event()
    release = threading.Event()
    original_enable = bridge.enable_joints

    def hooked_enable() -> int:
        entered.set()
        assert release.wait(3.0)
        return original_enable()

    bridge.enable_joints = hooked_enable  # type: ignore[method-assign]
    first_results = []
    worker = threading.Thread(
        target=lambda: first_results.append(executor.execute(command))
    )
    worker.start()
    assert entered.wait(3.0)
    duplicate = executor.execute(command)
    assert duplicate.outcome == "REJECTED"
    assert duplicate.reason_code == "MOTION_BUSY"
    assert "in progress" in duplicate.message
    release.set()
    worker.join(3.0)
    assert first_results and first_results[0].outcome == "COMPLETED"
    assert bridge.enable_calls == 1
    terminal = executor.execute(command)
    assert terminal is first_results[0]
    assert bridge.enable_calls == 1


def test_piper_late_second_request_rechecks_cache_under_lock() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-recheck"
    t1_in_run = threading.Event()
    t2_checked = threading.Event()
    t1_done = threading.Event()
    real_lock = executor._active_lock
    original_enable = bridge.enable_joints

    def hooked_enable() -> int:
        t1_in_run.set()
        assert t2_checked.wait(2.0)
        return original_enable()

    bridge.enable_joints = hooked_enable  # type: ignore[method-assign]

    class ObservingLock:
        def __enter__(self):  # type: ignore[no-untyped-def]
            if threading.current_thread().name == "t04-recheck-t2":
                t2_checked.set()
                assert t1_done.wait(3.0)
            return real_lock.__enter__()

        def __exit__(self, *args):  # type: ignore[no-untyped-def]
            return real_lock.__exit__(*args)

    executor._active_lock = ObservingLock()  # type: ignore[assignment]
    results = []
    t1 = threading.Thread(
        target=lambda: (results.append(executor.execute(command)), t1_done.set()),
        name="t04-recheck-t1",
    )
    t2 = threading.Thread(
        target=lambda: results.append(executor.execute(command)),
        name="t04-recheck-t2",
    )
    t1.start()
    assert t1_in_run.wait(2.0)
    t2.start()
    t1.join(4.0)
    t2.join(4.0)
    assert not t1.is_alive() and not t2.is_alive()
    assert [result.outcome for result in results] == ["COMPLETED", "COMPLETED"]
    assert results[0] is results[1]
    assert bridge.enable_calls == 1


def test_piper_same_key_different_payload_conflicts() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    first = _command(profile, contract, lease)
    first.idempotency_key = "t04-piper-conflict"
    assert executor.execute(first).outcome == "COMPLETED"
    second = _command(profile, contract, lease, target_rad=0.06)
    second.idempotency_key = "t04-piper-conflict"
    result = executor.execute(second)
    assert result.outcome == "REJECTED"
    assert result.reason_code == "IDEMPOTENCY_CONFLICT"
    assert bridge.enable_calls == 1


def test_piper_cache_full_rejects_before_execution() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    executor._idempotency = IdempotencyCache(max_entries=1)
    first = _command(profile, contract, lease)
    first.idempotency_key = "t04-piper-full-1"
    assert executor.execute(first).outcome == "COMPLETED"
    second = _command(profile, contract, lease, target_rad=0.06)
    second.idempotency_key = "t04-piper-full-2"
    result = executor.execute(second)
    assert result.outcome == "REJECTED"
    assert result.reason_code == "MOTION_BUSY"
    assert "capacity exhausted" in result.message
    assert bridge.enable_calls == 1


def test_piper_post_write_unknown_is_terminal_and_not_retried() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-unknown"
    original_read = bridge.read_state
    reads = 0

    def flaky_read(timeout_s: float = 0.2):  # type: ignore[no-untyped-def]
        nonlocal reads
        reads += 1
        if reads >= 2:
            raise RuntimeError("feedback lost after write")
        return original_read(timeout_s)

    bridge.read_state = flaky_read  # type: ignore[method-assign]
    first = executor.execute(command)
    assert first.outcome == "UNKNOWN"
    assert bridge.enable_calls == 1
    retry = executor.execute(command)
    assert retry is first
    assert bridge.enable_calls == 1


def test_completed_key_survives_safety_reset_without_reexecution() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-reset"
    first = executor.execute(command)
    assert first.outcome == "COMPLETED"
    executor.safety.reset(
        operator_id="operator",
        reason="reset after completion",
        confirm_phrase="",
        contract=contract.version,
        bus_ok=True,
    )
    retry = executor.execute(command)
    assert retry is first
    assert bridge.enable_calls == 1


def test_evidence_failure_keeps_terminal_and_no_reexecution() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    executor.evidence = FailingEvidence()  # type: ignore[assignment]
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-evidence-failure"
    first = executor.execute(command)
    assert first.outcome == "COMPLETED"
    assert not first.evidence_id
    assert executor.evidence_failures
    retry = executor.execute(command)
    assert retry is first
    assert bridge.enable_calls == 1


def test_prewrite_exception_cancels_admission() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-prewrite"
    original_validate = executor.authority.validate_arm

    def failing_validate(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("validation crash before write")

    executor.authority.validate_arm = failing_validate  # type: ignore[method-assign]
    try:
        executor.execute(command)
    except RuntimeError:
        pass
    else:
        raise AssertionError("validation crash should propagate")
    executor.authority.validate_arm = original_validate  # type: ignore[method-assign]
    result = executor.execute(command)
    assert result.outcome == "COMPLETED"
    assert bridge.enable_calls == 1


def test_stop_abort_handler_exception_becomes_terminal() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-stopabort-handler"

    def fail_action():  # type: ignore[no-untyped-def]
        raise RuntimeError("stop abort action failed")

    def raise_abort(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise _StopAbort(fail_action)

    executor._run = raise_abort  # type: ignore[method-assign]
    with pytest.raises(RuntimeError):
        executor.execute(command)
    retry = executor.execute(command)
    assert retry.outcome == "UNKNOWN"
    assert retry.reason_code == "MOTION_OUTCOME_UNKNOWN"


def test_aborted_handler_exception_becomes_terminal() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-aborted-handler"

    def fail_run(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise MotionRejected("TEST", "mid-run rejection")

    def fail_aborted(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("aborted handler failed")

    executor._run = fail_run  # type: ignore[method-assign]
    executor._aborted = fail_aborted  # type: ignore[method-assign]
    with pytest.raises(RuntimeError):
        executor.execute(command)
    retry = executor.execute(command)
    assert retry.outcome == "UNKNOWN"


def test_unknown_safety_state_blocks_arm_and_execute() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-unknown-safety"

    def fail_run(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("run crashed")

    def fail_unknown(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("unknown failed before guard")

    executor._run = fail_run  # type: ignore[method-assign]
    executor._unknown = fail_unknown  # type: ignore[method-assign]
    with pytest.raises(RuntimeError):
        executor.execute(command)
    state = executor.safety.current_state()
    assert state.stop_latched is True
    assert "MOTION_OUTCOME_UNKNOWN" in state.violation_codes
    with pytest.raises(MotionRejected):
        executor.safety.begin_motion()


def test_idempotency_key_mutation_uses_admission_identity() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    original_key = "t04-piper-key-mutation"
    command.idempotency_key = original_key
    original_enable = bridge.enable_joints

    def mutate_then_enable() -> int:
        command.idempotency_key = "mutated-after-admit"
        return original_enable()

    bridge.enable_joints = mutate_then_enable  # type: ignore[method-assign]
    first = executor.execute(command)
    assert first.outcome == "COMPLETED"
    retry_command = replace(command, idempotency_key=original_key)
    retry = executor.execute(retry_command)
    assert retry is first
    assert bridge.enable_calls == 1


def test_unknown_failure_falls_back_to_terminal() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-unknown-failure"

    def fail_run(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("run crashed")

    def fail_unknown(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("unknown handling crashed")

    executor._run = fail_run  # type: ignore[method-assign]
    executor._unknown = fail_unknown  # type: ignore[method-assign]
    try:
        executor.execute(command)
    except RuntimeError:
        pass
    else:
        raise AssertionError("run crash should propagate")
    retry = executor.execute(command)
    assert retry.outcome == "UNKNOWN"
    assert retry.reason_code == "MOTION_OUTCOME_UNKNOWN"


def test_capacity_full_still_returns_existing_key_result() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    executor._idempotency = IdempotencyCache(max_entries=1)
    first = _command(profile, contract, lease)
    first.idempotency_key = "t04-piper-full-existing"
    result = executor.execute(first)
    second = _command(profile, contract, lease, target_rad=0.06)
    second.idempotency_key = "t04-piper-full-new"
    assert executor.execute(second).reason_code == "MOTION_BUSY"
    assert executor.execute(first) is result
    assert bridge.enable_calls == 1


def test_command_mutation_does_not_strand_in_progress() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-mutation"
    original_enable = bridge.enable_joints

    def mutate_then_enable() -> int:
        command.intent_id = "mutated-after-admit"
        return original_enable()

    bridge.enable_joints = mutate_then_enable  # type: ignore[method-assign]
    result = executor.execute(command)
    assert result.outcome == "COMPLETED"
    retry = executor.execute(command)
    assert retry.reason_code == "IDEMPOTENCY_CONFLICT"
    assert bridge.enable_calls == 1


def test_vendor_duplicate_in_progress_and_terminal() -> None:
    executor, bridge, command = _vendor_setup()
    command.idempotency_key = "t04-vendor-concurrent"
    bridge.block_snapshot = True
    first_results = []
    worker = threading.Thread(
        target=lambda: first_results.append(executor.execute(command))
    )
    worker.start()
    assert bridge.snapshot_entered.wait(3.0)
    duplicate = executor.execute(command)
    assert duplicate.outcome == "REJECTED"
    assert duplicate.reason_code == "MOTION_BUSY"
    bridge.release_snapshot.set()
    worker.join(3.0)
    assert first_results and first_results[0].outcome == "COMPLETED"
    assert bridge.events.count("send_step") == 1
    terminal = executor.execute(command)
    assert terminal is first_results[0]
    assert bridge.events.count("send_step") == 1


def test_vendor_evidence_failure_keeps_terminal() -> None:
    executor, bridge, command = _vendor_setup()
    executor.evidence = FailingEvidence()  # type: ignore[assignment]
    command.idempotency_key = "t04-vendor-evidence-failure"
    first = executor.execute(command)
    assert first.outcome == "COMPLETED"
    assert not first.evidence_id
    assert executor.evidence_failures
    retry = executor.execute(command)
    assert retry is first
    assert bridge.events.count("send_step") == 1


def test_lease_revoke_duplicate_returns_terminal_without_reexecution() -> None:
    profile, contract, executor, bridge, lease = _piper_setup()
    command = _command(profile, contract, lease)
    command.idempotency_key = "t04-piper-revoked"
    first = executor.execute(command)
    assert first.outcome == "COMPLETED"
    executor.authority.authority.revoke(
        lease.lease_id, "operator", "test revoke", contract.version
    )
    retry = executor.execute(command)
    assert retry is first
    assert bridge.enable_calls == 1


def test_stop_concurrent_with_duplicate_request() -> None:
    executor, bridge, command = _vendor_setup()
    command.idempotency_key = "t04-vendor-stop-duplicate"
    bridge.block_snapshot = True
    results = []
    worker = threading.Thread(target=lambda: results.append(executor.execute(command)))
    worker.start()
    assert bridge.snapshot_entered.wait(3.0)
    duplicate = executor.execute(command)
    assert duplicate.reason_code == "MOTION_BUSY"
    stop = executor.stop("operator", "stop while duplicate waits")
    assert stop.accepted is True
    bridge.release_snapshot.set()
    worker.join(3.0)
    assert not worker.is_alive()
    assert results and results[0].outcome == "ABORTED"
    assert bridge.events.count("send_step") == 0


def test_stop_survives_bridge_state_failure() -> None:
    stack = MockStack.build(ROOT)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id, idempotency_key="t04-motion-state-fail")
    assert stack.arbiter.start(command) is None

    def fail_state(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("bridge state unavailable")

    stack.hardware.state = fail_state  # type: ignore[method-assign]
    stop = stack.arbiter.stop("operator", "state failure")
    assert stop.accepted is True
    retry = stack.arbiter.start(command)
    assert retry is not None
    assert retry.outcome in {"ABORTED", "UNKNOWN"}


def test_tick_hardware_failure_terminalizes_active() -> None:
    stack = MockStack.build(ROOT)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id, idempotency_key="t04-tick-hardware")
    assert stack.arbiter.start(command) is None

    def fail_tick(*args, **kwargs):  # type: ignore[no-untyped-def]
        raise RuntimeError("hardware tick failed")

    stack.hardware.tick = fail_tick  # type: ignore[method-assign]
    with pytest.raises(RuntimeError):
        stack.arbiter.tick()
    retry = stack.arbiter.start(command)
    assert retry is not None
    assert retry.outcome == "UNKNOWN"


def test_tick_streaming_poll_failure_terminalizes_active() -> None:
    stack = MockStack.build(ROOT)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id, idempotency_key="t04-tick-poll")
    assert stack.arbiter.start(command) is None
    active = stack.arbiter._active
    assert active is not None

    class FailingSession:
        stopping = False

        def poll(self):  # type: ignore[no-untyped-def]
            raise RuntimeError("streaming poll failed")

        def hold(self, reason):  # type: ignore[no-untyped-def]
            return 1

    active.streaming = FailingSession()  # type: ignore[assignment]
    with pytest.raises(RuntimeError):
        stack.arbiter.tick()
    retry = stack.arbiter.start(command)
    assert retry is not None
    assert retry.outcome == "UNKNOWN"


def test_motion_evidence_failure_keeps_terminal() -> None:
    stack = MockStack.build(ROOT)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id, idempotency_key="t04-motion-evidence")
    stack.arbiter.evidence = FailingEvidence()  # type: ignore[assignment]
    assert stack.arbiter.start(command) is None
    stack.arbiter.stop("operator", "stop")
    retry = stack.arbiter.start(command)
    assert retry is not None
    assert not retry.evidence_id
    assert stack.arbiter.evidence_failures


def test_vendor_same_key_different_payload_conflicts() -> None:
    executor, bridge, command = _vendor_setup()
    command.idempotency_key = "t04-vendor-conflict"
    assert executor.execute(command).outcome == "COMPLETED"
    other = replace(command, target_positions=[0.06])
    result = executor.execute(other)
    assert result.outcome == "REJECTED"
    assert result.reason_code == "IDEMPOTENCY_CONFLICT"
    assert bridge.events.count("send_step") == 1


def test_motion_arbiter_in_progress_and_terminal() -> None:
    stack = MockStack.build(ROOT)
    stack.arm()
    lease = stack.lease()
    command = stack.command(lease.lease_id, idempotency_key="t04-motion-key")
    assert stack.arbiter.start(command) is None
    duplicate = stack.arbiter.start(command)
    assert duplicate is not None
    assert duplicate.reason_code == "MOTION_BUSY"
    stack.arbiter.stop("operator", "test stop")
    terminal = stack.arbiter.start(command)
    assert terminal is not None
    assert terminal.outcome in {"ABORTED", "COMPLETED"}
    assert len(stack.hardware.commands) == 1

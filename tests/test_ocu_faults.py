"""Tests for the OCU fault-injection and soak harness."""

from __future__ import annotations

from pathlib import Path

from jcheng_system_core.faults import CASES, run_fault_matrix, run_soak


def test_fault_matrix_passes_all_cases(root: Path) -> None:
    report = run_fault_matrix(root)
    assert report["total"] == len(CASES)
    assert report["failed"] == []
    assert report["passed"] == report["total"]
    assert report["mode"] == "mock"


def test_named_invariants_are_observed(root: Path) -> None:
    report = {case["case"]: case for case in run_fault_matrix(root)["cases"]}
    assert report["unauthorized_motion"]["observed"]["publishes"] == 0
    assert report["stale_state"]["observed"]["safety"] == "STOP_LATCHED"
    assert report["duplicate_command"]["observed"]["publishes"] == 1
    assert report["device_disconnect"]["observed"]["follow_up"] == "REJECTED"
    assert report["task_cancel"]["observed"]["follow_up"] == "REJECTED"
    assert report["emergency_stop"]["observed"]["safety_after_tick"] == "STOP_LATCHED"
    assert report["process_crash"]["observed"]["restart_safety"] == "DISARMED"
    assert report["exception_authority"]["observed"]["follow_up"] == "REJECTED"


def test_soak_is_bounded_and_completes(root: Path) -> None:
    report = run_soak(root, cycles=100, warmup=10)
    assert report["all_completed"] is True
    assert report["outcomes"] == {"COMPLETED": 110}
    assert report["leak_bounded"] is True
    assert report["fd_delta"] <= 2
    assert report["thread_delta"] == 0


def test_fault_module_is_ros_free() -> None:
    source = Path("ros2_ws/src/jcheng_system_core/jcheng_system_core/faults.py").read_text(encoding="utf-8")
    for token in ("import rclpy", "rclcpp", "socket", "/dev/", "serial", "pyserial"):
        assert token not in source

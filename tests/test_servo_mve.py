"""Dry-run servo CLI tests: convergence, bounded steps, Phase 1 execute gate."""

import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / "deploy" / "piper-cell"
if str(DEPLOY) not in sys.path:
    sys.path.insert(0, str(DEPLOY))

import servo_mve  # noqa: E402

CELL = ROOT / "tests" / "fixtures" / "piper_cell.yaml"
# 2026-11-30 touch point A: a top-down pose near the cell table.
START_DEG = (0.663, 107.141, -68.033, 56.387, 0.468, 1.908)
START = [math.radians(value) for value in START_DEG]
TARGET_CELL = [0.300, 0.0026, -0.0023]


def _write_inputs(tmp_path, target_cell=None, yaw_deg=0.0):
    state = tmp_path / "state.json"
    state.write_text(json.dumps({
        "joint_names": ["joint{}".format(index) for index in range(1, 7)],
        "positions": START,
    }))
    target = tmp_path / "target.json"
    target.write_text(json.dumps({
        "schema": "jcheng.perception.servo_target.v1",
        "frame": "cell",
        "position": TARGET_CELL if target_cell is None else target_cell,
        "yaw_deg": yaw_deg,
    }))
    return state, target


def test_dry_run_converges_with_bounded_steps(tmp_path) -> None:
    state, target = _write_inputs(tmp_path)
    report = tmp_path / "report.json"
    code = servo_mve.main([
        "--target", str(target),
        "--state-json", str(state),
        "--cell", str(CELL),
        "--standoff-m", "0.05",
        "--max-ticks", "50",
        "--report", str(report),
    ])
    assert code == 0
    payload = json.loads(report.read_text())
    assert payload["converged"] is True
    assert payload["error"] is None
    assert payload["tick_count"] <= 10
    cap = math.radians(3.0)
    for tick in payload["ticks"]:
        assert tick["joint_step_rad"] <= cap + 1e-9
        assert tick["iterations"] >= 0


def test_dry_run_rejects_a_target_below_the_table(tmp_path) -> None:
    state, target = _write_inputs(
        tmp_path, target_cell=[0.300, 0.0026, -0.005])
    report = tmp_path / "report.json"
    code = servo_mve.main([
        "--target", str(target),
        "--state-json", str(state),
        "--cell", str(CELL),
        "--standoff-m", "0.0",
        "--max-ticks", "10",
        "--report", str(report),
    ])
    assert code == 1
    payload = json.loads(report.read_text())
    assert payload["converged"] is False
    assert "table clearance" in payload["error"]


def test_execute_is_refused_in_phase_one(tmp_path) -> None:
    state, target = _write_inputs(tmp_path)
    with pytest.raises(SystemExit):
        servo_mve.main([
            "--target", str(target),
            "--state-json", str(state),
            "--cell", str(CELL),
            "--execute",
        ])

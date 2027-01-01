from __future__ import annotations

from pathlib import Path

from jcheng_system_core.scenarios import required_for, run_all


def test_required_mock_scenarios(root: Path) -> None:
    report = run_all(root)
    scenarios = {item["id"]: item for item in report["scenarios"]}
    assert report["summary"]["required_failed"] == 0, report
    assert report["summary"]["failed"] == 0, report
    for scenario_id in sorted(required_for(root)):
        assert scenarios[scenario_id]["status"] == "pass", scenarios[scenario_id]


def test_future_scenarios_are_explicit(root: Path) -> None:
    report = run_all(root)
    scenarios = {item["id"]: item for item in report["scenarios"]}
    assert scenarios["S9"]["status"] == "skipped"
    assert scenarios["S13"]["status"] == "skipped"
    assert scenarios["S17"]["status"] == "skipped"


def test_required_mock_scenarios_on_v2_profile(root: Path) -> None:
    report = run_all(root, robot="piper_x")
    scenarios = {item["id"]: item for item in report["scenarios"]}
    assert report["robot"] == "piper_x"
    assert report["summary"]["required_failed"] == 0, report
    assert report["summary"]["failed"] == 0, report
    for scenario_id in sorted(report["required"]):
        assert scenarios[scenario_id]["status"] == "pass", scenarios[scenario_id]
    assert "S14" not in report["required"]
    assert scenarios["S14"]["status"] == "skipped", scenarios["S14"]

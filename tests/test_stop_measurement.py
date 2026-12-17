"""Offline stop-measurement parser checks (E06 / E10 draft)."""

import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = REPO_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import stop_measurement  # noqa: E402

FIXTURES = REPO_ROOT / "tests" / "fixtures" / "stop_measurement"
ALIGNMENT = json.loads((FIXTURES / "alignment.json").read_text())


def _trials(name):
    return json.loads((FIXTURES / name).read_text())["trials"]


def test_positive_alignment_and_statistics():
    report = stop_measurement.aggregate(_trials("positive.json"), alignment=ALIGNMENT,
                                        threshold_ms=100.0, min_samples=2)
    assert report["overall"] == "pass"
    assert report["duplicate_trial_ids"] == []
    # ui 0, gw 20/21, ack 25/30, physical 60+100=160 / 55+100=155
    s = report["summary"]
    assert s["ui_to_gateway_accepted_ms"]["max_ms"] == 21.0
    assert s["ui_to_backend_confirmed_ms"]["max_ms"] == 30.0
    assert s["ui_to_physical_stop_ms"]["max_ms"] == 90.0
    assert s["ui_to_physical_stop_ms"]["verdict"] == "pass"
    assert s["gateway_accepted_to_physical_stop_ms"]["max_ms"] == 70.0


def test_positive_without_threshold_failure():
    # threshold 200 accepts the aligned physical latency
    report = stop_measurement.aggregate(_trials("positive.json"), alignment=ALIGNMENT,
                                        threshold_ms=200.0, min_samples=2)
    assert report["overall"] == "pass"


def test_missing_physical_stop_is_rejected():
    report = stop_measurement.aggregate(_trials("missing_physical.json"), alignment=ALIGNMENT)
    assert "missing_physical_stop" in report["trials"][0]["errors"]
    assert report["overall"] == "inconclusive"


def test_unsynchronized_clocks_are_rejected():
    report = stop_measurement.aggregate(_trials("clock_unsynchronized.json"), alignment=None)
    assert "clock_unsynchronized" in report["trials"][0]["errors"]


def test_negative_duration_is_rejected():
    report = stop_measurement.aggregate(_trials("negative_duration.json"), alignment=ALIGNMENT)
    assert any(e.startswith("negative_duration_") for e in report["trials"][0]["errors"])


def test_resolution_insufficient_for_bound():
    report = stop_measurement.aggregate(_trials("resolution_insufficient.json"), alignment=ALIGNMENT)
    assert "resolution_insufficient_for_bound" in report["trials"][0]["errors"]


def test_missing_post_stop_displacement():
    report = stop_measurement.aggregate(_trials("missing_displacement.json"), alignment=ALIGNMENT)
    assert "missing_post_stop_displacement" in report["trials"][0]["errors"]


def test_duplicate_trial_ids_reject_batch():
    report = stop_measurement.aggregate(_trials("duplicate_trial.json"), alignment=ALIGNMENT)
    assert report["duplicate_trial_ids"] == ["trial-106"]
    assert report["overall"] == "rejected"


def test_exceeded_bound():
    report = stop_measurement.aggregate(_trials("exceeded.json"), alignment=ALIGNMENT,
                                        threshold_ms=100.0)
    assert report["overall"] == "exceeded"


def test_insufficient_samples_inconclusive():
    report = stop_measurement.aggregate(_trials("positive.json"), alignment=ALIGNMENT,
                                        threshold_ms=200.0, min_samples=3)
    assert report["overall"] == "inconclusive"

"""Offline data only. No ROS, sockets or live operator credentials."""
import copy
import math

import pytest
import yaml

from scripts.piper_offline_review import CellRegistry, observation, review_inference, sweep


@pytest.fixture
def cell(root):
    raw = yaml.safe_load((root / "tests/fixtures/piper_cell.yaml").read_text())
    raw["tools"].append({
        "name": "wrist_camera_left", "parent": "flange_link", "child": "camera",
        "matrix": [[1, 0, 0, 0], [0, 1, 0, -0.06], [0, 0, 1, 0.04], [0, 0, 0, 1]],
        "verification": "Unverified",
    })
    return CellRegistry.from_dict(raw)


def window():
    state = {"event": "bus", "tx": 12, "grip": 0, "q": [0] * 6, "drive_flags": [64] * 6,
             "fault": False, "gflags": 64, "mode": 1, "max_age": 0.04, "cmd": 0, "gcmd": 0}
    return [{"event": "begin", "tx": 12, "elapsed": 0},
            *(dict(copy.deepcopy(state), elapsed=i / 100) for i in (2, 4, 6)),
            {"event": "end", "tx": 12, "elapsed": 0.07}]


def test_transient_change_cannot_disappear_in_final_pose():
    rows = window()
    rows[2]["q"][0] = 215
    rows[2]["tx"] += 1
    rows[2]["fault"] = True
    rows[2]["max_age"] = 0.9
    result, last = observation(rows)
    assert last.tolist() == [0] * 6 and result["span_mdeg"][0] == 215
    assert set(result["issues"]) == {"feedback_changed", "feedback_gap", "bus_activity",
                                     "status_changed_or_unexpected"}


def test_window_requires_ordered_complete_readings():
    rows = window()
    assert observation(rows)[0]["issues"] == []
    with pytest.raises(ValueError):
        observation(rows[:-1])
    rows[2]["elapsed"] = 0
    with pytest.raises(ValueError):
        observation(rows)


def test_clear_table_does_not_authorize_missing_geometry(cell):
    result = sweep(cell, [0] * 6, "joint6", 0.5)
    assert not result["motion_authorized"] and not result["table_risks"]
    assert result["samples"] >= 21
    assert set(result["missing_obstacles"]) == {"support", "cables"}
    minima = result["min_height_mm"]
    assert set(minima) == {"finger_proxy", "tcp", "camera_proxy", "camera_housing"}
    assert minima["camera_proxy"] < minima["camera_housing"]


@pytest.mark.parametrize("name,angle", [("joint2", 95), ("joint4", 88)])
def test_checks_intermediate_geometry_and_table(cell, name, angle):
    result = sweep(cell, [0, 8, -6, 0, -7, -5], name, angle)
    assert "tcp" in result["table_risks"]
    assert "finger_proxy" in result["table_risks"]
    assert not result["motion_authorized"]


def test_survey_checks_frames_and_collisions(cell):
    box = {"name": "support", "lower": [-1000]*3, "upper": [1000]*3}
    survey = {"cell_id": cell.cell_id, "frame": "cell", "units": "mm", "obstacles": [box]}
    report = sweep(cell, [0]*6, "joint6", -0.2, survey)
    assert len(report["possible_overlaps"]) == 4
    assert report["missing_obstacles"] == ["cables"]
    for change in ({"frame": "base"}, {"units": "m"}, {"cell_id": "elsewhere"},
                   {"obstacles": [box, box]}, {"obstacles": [dict(box, upper=[math.nan]*3)]}):
        with pytest.raises(ValueError):
            sweep(cell, [0]*6, "joint6", -0.2, {**survey, **change})


@pytest.mark.parametrize("value", [170, -170, math.nan, True, "1", math.inf])
def test_does_not_clamp_or_accept_invalid_input(cell, value):
    with pytest.raises(ValueError):
        sweep(cell, [0]*6, "joint6", value)


def test_old_observation_never_replayed():
    before = {"kind": "observation", "arm_mode": 2, "arm_fault": False, "joint_mdeg": [0]*6}
    summary = {"kind": "verified", "shape": [1, 50, 7], "finite": 350, "execution": "BLOCKED",
               "sent": 0, "training_range_violations": 48, "steps_outside_bridge_span": 48}
    result = review_inference([before, summary], [-215, 0, 0, 0, 0, 0])
    assert result["motion_authorized"] is False
    assert {"start_changed", "input_mode_or_fault", "steps_outside_bridge_span",
            "training_range_violations"}.issubset(result["issues"])
    clean = dict(summary, training_range_violations=0, steps_outside_bridge_span=0)
    assert not review_inference([dict(before, arm_mode=1), clean], [0]*6)["motion_authorized"]
    with pytest.raises(ValueError):
        review_inference([before, summary, summary], [0]*6)

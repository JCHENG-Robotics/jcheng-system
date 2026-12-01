"""Target-source gate tests: colour compatibility and the depth fail-closed path.

No gateway, camera or arm is involved. The payloads copy the shapes the
perception CLIs emit: ``known_rectangle`` (colour) and ``depth_top_rectangle``
(depth).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

from jcheng_system_core.kinematics import make_transform
from jcheng_system_core.transport import TransportError

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / "deploy" / "piper-cell"
if str(DEPLOY) not in sys.path:
    sys.path.insert(0, str(DEPLOY))

from target_source import load_target  # noqa: E402


def _rotation_z(degrees: float) -> np.ndarray:
    angle = math.radians(degrees)
    return np.array([
        [math.cos(angle), -math.sin(angle), 0.0],
        [math.sin(angle), math.cos(angle), 0.0],
        [0.0, 0.0, 1.0],
    ])


def _colour_payload() -> dict:
    return {
        "frame_id": "known_rectangle",
        "center_m": [0.203574, 0.101732, 0.017],
        "transform": make_transform(
            _rotation_z(-1.035), [0.203574, 0.101732, 0.017]).tolist(),
        "dimensions_m": [0.128, 0.086],
        "height_m": 0.017,
        "reprojection_rms_px": 0.215,
        "samples": 1,
        "stamp": "2026-12-01T07:12:09+00:00",
    }


def _depth_payload() -> dict:
    payload = _colour_payload()
    payload.update({
        "frame_id": "depth_top_rectangle",
        "center_m": [0.2094, 0.1288, 0.017],
        "transform": make_transform(
            _rotation_z(1.48), [0.2094, 0.1288, 0.017]).tolist(),
        "dimensions_m": [0.128, 0.086],
        "height_m": 0.017,
        "fill": 0.91,
        "boundary_rms_mm": 16.5,
        "yaw_source": "side_wall",
        "wall_span_mm": 113.2,
        "stamp": "2026-12-01T08:12:48+00:00",
    })
    payload.pop("reprojection_rms_px", None)
    payload.pop("samples", None)
    return payload


def _write(tmp_path: Path, payload: dict) -> str:
    path = tmp_path / "target.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    return str(path)


def test_colour_payload_keeps_the_original_contract(tmp_path: Path):
    pose = load_target(_write(tmp_path, _colour_payload()), "colour")
    assert (pose.x, pose.y) == pytest.approx((0.203574, 0.101732))
    assert pose.yaw_deg == pytest.approx(-1.035)
    assert pose.source == "colour"
    assert pose.notes == ()


def test_depth_payload_parses_and_passes_the_gate(tmp_path: Path):
    pose = load_target(_write(tmp_path, _depth_payload()), "depth")
    assert (pose.x, pose.y) == pytest.approx((0.2094, 0.1288))
    assert pose.yaw_deg == pytest.approx(1.48)
    assert pose.source == "depth"
    assert pose.notes == ()
    assert pose.payload["dimensions_m"] == [0.128, 0.086]


def test_depth_payload_seed_yaw_carries_a_note(tmp_path: Path):
    payload = _depth_payload()
    payload["yaw_source"] = "seed"
    pose = load_target(_write(tmp_path, payload), "depth")
    assert "seed" in pose.notes[0]


def test_depth_source_requires_a_depth_frame_id(tmp_path: Path):
    payload = _depth_payload()
    payload["frame_id"] = "known_rectangle"
    with pytest.raises(TransportError, match="depth top-face"):
        load_target(_write(tmp_path, payload), "depth")


def test_depth_source_requires_dimensions(tmp_path: Path):
    payload = _depth_payload()
    payload.pop("dimensions_m")
    with pytest.raises(TransportError, match="dimensions_m"):
        load_target(_write(tmp_path, payload), "depth")


@pytest.mark.parametrize(
    "field,value,match",
    [
        ("fill", 0.30, "fill"),
        ("boundary_rms_mm", 40.0, "boundary"),
        ("height_m", 0.20, "height"),
        ("height_m", 0.001, "height"),
    ])
def test_depth_source_rejects_bad_quality_fields(tmp_path: Path, field, value, match):
    payload = _depth_payload()
    payload[field] = value
    with pytest.raises(TransportError, match=match):
        load_target(_write(tmp_path, payload), "depth")


def test_depth_source_rejects_a_target_outside_the_cell_window(tmp_path: Path):
    payload = _depth_payload()
    payload["center_m"] = [0.62, 0.1288, 0.017]
    payload["transform"] = make_transform(
        _rotation_z(1.48), [0.62, 0.1288, 0.017]).tolist()
    with pytest.raises(TransportError, match="cell window"):
        load_target(_write(tmp_path, payload), "depth")


def test_depth_source_rejects_a_size_outside_the_gate(tmp_path: Path):
    payload = _depth_payload()
    payload["dimensions_m"] = [0.42, 0.086]
    with pytest.raises(TransportError, match="size"):
        load_target(_write(tmp_path, payload), "depth")


def test_depth_source_rejects_a_centre_height_mismatch(tmp_path: Path):
    payload = _depth_payload()
    payload["center_m"] = [0.2094, 0.1288, 0.030]
    payload["transform"] = make_transform(
        _rotation_z(1.48), [0.2094, 0.1288, 0.030]).tolist()
    with pytest.raises(TransportError, match="disagree"):
        load_target(_write(tmp_path, payload), "depth")


def test_depth_source_checks_the_expected_size(tmp_path: Path):
    payload = _depth_payload()
    path = _write(tmp_path, payload)
    with pytest.raises(TransportError, match="length"):
        load_target(path, "depth", expected_length_m=0.160,
                    expected_width_m=0.086)
    pose = load_target(path, "depth", expected_length_m=0.128,
                       expected_width_m=0.086)
    assert pose.source == "depth"


def test_unknown_source_is_rejected(tmp_path: Path):
    with pytest.raises(TransportError, match="source"):
        load_target(_write(tmp_path, _depth_payload()), "lidar")

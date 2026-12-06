"""Pick/place MVE tests: cell-frame rotation, target JSON and session timing.

The tests do not open a gateway, a CAN bus or a camera. They exercise the
pieces that connect the perception target to the measured cell transform and
the operator report.
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from jcheng_system_core.config import RobotProfile
from jcheng_system_core.gateway import GatewayApp
from jcheng_system_core.kinematics import make_transform
from jcheng_system_core.transport import GatewayClient, TransportError
from jcheng_vendor.piper_stack import PiperStack

from test_piper_executor import FakePiperBridge

ROOT = Path(__file__).resolve().parents[1]
MVE_PATH = ROOT / "deploy" / "piper-cell" / "grasp_mve.py"
SPEC = importlib.util.spec_from_file_location("grasp_mve", MVE_PATH)
grasp = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(grasp)


def _rotation_z(degrees: float) -> np.ndarray:
    angle = math.radians(degrees)
    return np.array([
        [math.cos(angle), -math.sin(angle), 0.0],
        [math.sin(angle), math.cos(angle), 0.0],
        [0.0, 0.0, 1.0],
    ])


def test_tool_rotation_applies_the_cell_to_base_rotation():
    cell_from_base = make_transform(_rotation_z(10.0), [0.056, 0.0, -0.01058])
    plain = grasp._rotation_cell_tcp(math.radians(3.0))
    rotated = grasp._rotation_cell_tcp(math.radians(3.0), cell_from_base)
    # cell_from_base is T_cell_base; its inverse is the base-from-cell
    # rotation the planner must apply.
    assert rotated == pytest.approx(_rotation_z(-10.0) @ plain, abs=1e-12)
    assert np.linalg.det(rotated) == pytest.approx(1.0)
    assert rotated[:3, 2] == pytest.approx([0.0, 0.0, -1.0])
    # At yaw 0 the jaw axis is cell -y; the base frame sees the inverse
    # cell rotation.
    jaw = grasp._rotation_cell_tcp(0.0, cell_from_base) @ np.array([1.0, 0.0, 0.0])
    assert jaw == pytest.approx(_rotation_z(-10.0) @ np.array([0.0, -1.0, 0.0]))


def test_target_pose_reads_a_top_face_target(tmp_path: Path):
    transform = make_transform(_rotation_z(7.0), [0.21, 0.13, 0.017])
    path = tmp_path / "box.json"
    path.write_text(json.dumps({
        "frame_id": "known_rectangle",
        "center_m": [0.21, 0.13, 0.017],
        "transform": transform.tolist(),
        "stamp": "2026-12-01T00:00:00+00:00",
        "samples": 1,
    }), encoding="utf-8")
    x, y, yaw = grasp._target_pose(str(path))
    assert (x, y) == pytest.approx((0.21, 0.13))
    assert yaw == pytest.approx(7.0)


def test_target_pose_rejects_a_non_top_face_pose(tmp_path: Path):
    rotation_x = np.array([
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0],
    ])
    transform = make_transform(rotation_x, [0.21, 0.13, 0.017])
    path = tmp_path / "wall.json"
    path.write_text(json.dumps({
        "center_m": [0.21, 0.13, 0.017],
        "transform": transform.tolist(),
    }), encoding="utf-8")
    with pytest.raises(TransportError, match="top-face"):
        grasp._target_pose(str(path))


def test_target_pose_rejects_a_centre_transform_mismatch(tmp_path: Path):
    transform = make_transform(_rotation_z(0.0), [0.25, 0.13, 0.017])
    path = tmp_path / "mismatch.json"
    path.write_text(json.dumps({
        "center_m": [0.21, 0.13, 0.017],
        "transform": transform.tolist(),
    }), encoding="utf-8")
    with pytest.raises(TransportError, match="5 mm"):
        grasp._target_pose(str(path))


def test_run_stage_runs_recover_pick_place_in_order(monkeypatch):
    calls = []

    def fake(name):
        def stage(client, ctx, args):
            calls.append(name)
            return 0
        return stage

    monkeypatch.setattr(grasp, "stage_recover", fake("recover"))
    monkeypatch.setattr(grasp, "stage_pick", fake("pick"))
    monkeypatch.setattr(grasp, "stage_place", fake("place"))
    assert grasp.stage_run(None, {}, SimpleNamespace()) == 0
    assert calls == ["recover", "pick", "place"]


def test_run_stage_stops_on_the_first_failure(monkeypatch):
    calls = []

    def fake(name, code):
        def stage(client, ctx, args):
            calls.append(name)
            return code
        return stage

    monkeypatch.setattr(grasp, "stage_recover", fake("recover", 1))
    monkeypatch.setattr(grasp, "stage_pick", fake("pick", 0))
    monkeypatch.setattr(grasp, "stage_place", fake("place", 0))
    assert grasp.stage_run(None, {}, SimpleNamespace()) == 1
    assert calls == ["recover"]


def _write_target(path: Path, x: float, y: float, yaw_deg: float) -> None:
    transform = make_transform(
        _rotation_z(yaw_deg), [x, y, 0.017])
    path.write_text(json.dumps({
        "frame_id": "known_rectangle",
        "center_m": [x, y, 0.017],
        "transform": transform.tolist(),
        "stamp": "2026-12-01T00:00:00+00:00",
        "samples": 1,
    }), encoding="utf-8")


def test_offline_run_dry_run_plans_the_full_chain(
    tmp_path: Path, monkeypatch
) -> None:
    profile = RobotProfile.from_file(
        ROOT / "configs" / "robots" / "piper_x" / "profile.yaml")
    bridge = FakePiperBridge(profile)
    final = [3.19, 81.18, -59.11, 73.0, 0.0, 2.54]
    bridge.joints = dict(zip(profile.joint_names, final))
    stack = PiperStack.build(ROOT, bridge)
    stack.arm()
    app = GatewayApp(stack, "offline-token")

    def request(method, path, payload, headers):
        body = json.dumps(payload).encode() if payload is not None else b""
        return app.handle(method, path, dict(headers), body)

    monkeypatch.setattr(
        grasp, "GatewayClient",
        lambda url, token, timeout_s=10.0: GatewayClient(
            url, token, request=request, timeout_s=timeout_s))

    box = tmp_path / "box.json"
    place = tmp_path / "place.json"
    _write_target(box, 0.2094, 0.1288, 1.48)
    _write_target(place, 0.2060, 0.0145, 0.63)
    token = tmp_path / "token"
    token.write_text("offline-token", encoding="utf-8")
    report = tmp_path / "report.json"

    code = grasp.main([
        "--stage", "run",
        "--dry-run",
        "--cell", str(ROOT / "tests" / "fixtures" / "piper_cell.yaml"),
        "--token-file", str(token),
        "--box-target", str(box),
        "--place-target", str(place),
        "--report", str(report),
    ])
    assert code == 0
    payload = json.loads(report.read_text(encoding="utf-8"))
    assert payload["status"] == "completed"
    assert payload["targets"]["box"]["source"] == str(box)
    assert payload["targets"]["place"]["source"] == str(place)
    assert [entry["label"] for entry in payload["timings"]] == [
        "pre-position", "descend", "lift",
        "place hover", "pre-insert", "seat", "retreat",
    ]
    assert all(entry["phase"] == "plan" for entry in payload["timings"])
    assert all(entry["elapsed_ms"] >= 0.0 for entry in payload["timings"])
    assert all(entry["duration_s"] > 0.0 for entry in payload["timings"])


def test_session_report_records_targets_and_timings(tmp_path: Path):
    report = tmp_path / "session.json"
    args = SimpleNamespace(
        stage="run",
        holder="operator",
        box_x=0.21,
        box_y=0.13,
        box_yaw_deg=1.5,
        place_x=0.20,
        place_y=0.01,
        place_yaw_deg=0.6,
        box_target="box.json",
        place_target=None,
        report=str(report),
    )
    ctx = {
        "started_at": "2026-12-01T00:00:00+00:00",
        "timings": [{"phase": "plan", "label": "descend", "elapsed_ms": 1.5}],
    }
    grasp._write_report(ctx, args, 0)
    payload = json.loads(report.read_text(encoding="utf-8"))
    assert payload["status"] == "completed"
    assert payload["return_code"] == 0
    assert payload["targets"]["box"]["source"] == "box.json"
    assert payload["targets"]["place"]["source"] == "cli"
    assert payload["timings"][0]["phase"] == "plan"


def test_execute_returns_none_when_the_motion_is_not_completed():
    class FakeClient:
        def __init__(self, outcome):
            self.outcome = outcome

        def execute(self, command):
            return {"outcome": self.outcome, "reason_code": "", "message": ""}

    assert grasp._execute(FakeClient("UNKNOWN"), object(), "lift") is None
    completed = grasp._execute(FakeClient("COMPLETED"), object(), "lift")
    assert completed["outcome"] == "COMPLETED"


def test_close_travel_parses_the_gripper_feedback():
    message = ("gripper target 0.0000 m, effort 1.00 N.m; "
               "feedback angle 58.100")
    assert grasp._close_travel_mm({"message": message}) == pytest.approx(58.1)
    assert grasp._close_travel_mm(
        {"message": message.replace("58.100", "54.100")}) == pytest.approx(54.1)
    assert grasp._close_travel_mm(
        {"message": "feedback angle 47.100"}) == pytest.approx(47.1)
    assert grasp._close_travel_mm({"message": "no feedback"}) is None
    assert grasp._close_travel_mm({"message": "feedback angle nan"}) is None
    assert grasp._close_travel_mm(None) is None


def test_close_travel_gate_is_fail_closed():
    assert grasp._close_travel_ok(58.1, 57.0, 59.5)
    assert grasp._close_travel_ok(57.0, 57.0, 59.5)
    assert grasp._close_travel_ok(59.5, 57.0, 59.5)
    for travel in (56.6, 54.1, 47.1, 59.6, None):
        assert not grasp._close_travel_ok(travel, 57.0, 59.5)


def test_pick_target_applies_the_operator_jaw_offset():
    args = SimpleNamespace(box_x=0.2094, box_y=0.1288, target_offset_cell_y=0.030)
    x, y = grasp._pick_target(args)
    assert x == pytest.approx(0.2094)
    assert y == pytest.approx(0.1588)
    args.target_offset_cell_y = 0.0
    assert grasp._pick_target(args) == pytest.approx((0.2094, 0.1288))


def test_place_base_applies_the_operator_bias():
    args = SimpleNamespace(place_x=0.2135, place_y=-0.0032,
                           place_bias_x_mm=0.2, place_bias_y_mm=1.5)
    x, y = grasp._place_base(args)
    assert x == pytest.approx(0.2137)
    assert y == pytest.approx(-0.0017)


def test_stage_place_hover_uses_the_biased_base(monkeypatch):
    goals = []

    def fake_move(client, ctx, args, label, rotation, goal, **kwargs):
        goals.append(goal)
        return {"outcome": "COMPLETED"}

    monkeypatch.setattr(grasp, "_arm_move", fake_move)
    args = SimpleNamespace(place_x=0.2135, place_y=-0.0032, place_yaw_deg=1.18,
                           place_bias_x_mm=0.2, place_bias_y_mm=1.5,
                           skip_hover=False, phase="hover", pre_z=0.10)
    assert grasp.stage_place(None, {}, args) == 0
    assert goals == [pytest.approx((0.2137, -0.0017, 0.10))]


def test_soft_seat_starts_at_the_biased_base(monkeypatch):
    goals = []

    def fake_move(client, ctx, args, label, rotation, goal, **kwargs):
        goals.append(goal)
        return {"outcome": "BLOCKED"}

    monkeypatch.setattr(grasp, "_arm_move", fake_move)
    args = SimpleNamespace(pre_insert_z=0.021, place_z=0.019, soft_steps=1,
                           spiral_step_mm=1.0, spiral_max_mm=1.0,
                           place_x=0.2135, place_y=-0.0032,
                           place_bias_x_mm=0.0, place_bias_y_mm=1.5,
                           soft_velocity=0.004)
    assert grasp._soft_seat(None, {}, args, None) is False
    assert goals[0] == pytest.approx((0.2135, -0.0017, 0.019))


def test_close_gripper_steps_slowly_and_stops_at_contact(monkeypatch):
    targets = []

    class FakeClient:
        def release_lease(self, *args, **kwargs):
            pass

    monkeypatch.setattr(grasp, "_lease", lambda *a, **k: {"lease_id": "l1"})
    monkeypatch.setattr(grasp, "_command",
                        lambda *a, **k: {"gripper": k["gripper"]})
    monkeypatch.setattr(grasp, "_validate", lambda *a, **k: True)

    def fake_execute(client, command, label, ctx=None, **kwargs):
        position_mm = command["gripper"]["position_rad"] * 1000.0
        targets.append(position_mm)
        feedback = max(position_mm, 55.0)   # pads contact the tray at 55 mm
        return {"message": "feedback angle {:.3f}".format(feedback)}

    monkeypatch.setattr(grasp, "_execute", fake_execute)
    args = SimpleNamespace(holder="operator", open_rad=0.0995,
                           close_step_mm=1.0, close_preload_mm=0.0,
                           close_contact_slack_mm=0.6, close_travel_mm=0.0,
                           close_step_dwell_s=0.0)
    result = grasp._close_gripper(FakeClient(), {"contract": "test"}, args)
    assert result is not None
    assert len(targets) > 20                       # staged, not one snap
    assert targets[0] == pytest.approx(98.5)
    # never pushes more than one step + slack past the contact
    assert min(targets) >= 55.0 - 1.6 - 1e-6
    assert "feedback angle 55.000" in result["message"]


def test_close_gripper_squeezes_a_preload_after_the_contact(monkeypatch):
    targets = []

    class FakeClient:
        def release_lease(self, *args, **kwargs):
            pass

    monkeypatch.setattr(grasp, "_lease", lambda *a, **k: {"lease_id": "l1"})
    monkeypatch.setattr(grasp, "_command",
                        lambda *a, **k: {"gripper": k["gripper"]})
    monkeypatch.setattr(grasp, "_validate", lambda *a, **k: True)

    def fake_execute(client, command, label, ctx=None, **kwargs):
        position_mm = command["gripper"]["position_rad"] * 1000.0
        targets.append(position_mm)
        feedback = max(position_mm, 55.0)
        return {"message": "feedback angle {:.3f}".format(feedback)}

    monkeypatch.setattr(grasp, "_execute", fake_execute)
    args = SimpleNamespace(holder="operator", open_rad=0.0995,
                           close_step_mm=1.0, close_preload_mm=2.0,
                           close_contact_slack_mm=0.6, close_travel_mm=0.0,
                           close_step_dwell_s=0.0)
    grasp._close_gripper(FakeClient(), {"contract": "test"}, args)
    # contact is detected one step below 55 mm (53.5); the 2 mm squeeze
    # ends two more steps down
    assert min(targets) == pytest.approx(51.5)
    assert min(targets) < 55.0


def test_blocked_pick_descend_lifts_immediately(monkeypatch):
    calls = []

    def fake_move(client, ctx, args, label, rotation, goal, **kwargs):
        calls.append((label, goal, kwargs.get("contact_tolerant")))
        if label == "descend":
            return {"outcome": "BLOCKED"}
        return {"outcome": "COMPLETED"}

    monkeypatch.setattr(grasp, "_arm_move", fake_move)
    args = SimpleNamespace(pre_z=0.10, descend_velocity=0.02)
    assert grasp._descend_or_lift(None, {}, args, None, (0.2, 0.1), 0.012,
                                  "descend") is False
    assert calls[0][0] == "descend"
    assert calls[0][1] == pytest.approx((0.2, 0.1, 0.012))
    assert calls[0][2] is True                      # contact tolerant
    assert calls[1][0] == "descend lift"
    assert calls[1][1] == pytest.approx((0.2, 0.1, 0.10))


def test_pick_hover_phase_stops_after_the_pre_position(monkeypatch):
    calls = []

    def fake_move(client, ctx, args, label, rotation, goal, **kwargs):
        calls.append((label, goal))
        return {"outcome": "COMPLETED"}

    monkeypatch.setattr(grasp, "_open_gripper",
                        lambda *a, **k: {"outcome": "COMPLETED"})
    monkeypatch.setattr(grasp, "_arm_move", fake_move)
    args = SimpleNamespace(box_x=0.2, box_y=0.1, box_yaw_deg=0.0,
                           target_offset_cell_y=0.0, pre_z=0.10,
                           grasp_z=0.012, phase="hover",
                           pre_close_rad=0.0, pre_close_z=0.10)
    assert grasp.stage_pick(None, {}, args) == 0
    assert calls == [("pre-position", pytest.approx((0.2, 0.1, 0.10)))]

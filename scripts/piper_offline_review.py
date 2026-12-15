"""Read-only PiPER cell review. No bus, network, gateway, or trajectory output.

The only inputs are files. This screen can identify hazards but cannot
establish physical clearance or issue motion approval.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/jcheng_system_core"))
from jcheng_system_core.config import RobotProfile
from jcheng_system_core.kinematics import ArmChain, forward
from jcheng_system_core.transport import CellRegistry


def _vector(values, length, label):
    if (not isinstance(values, (list, tuple)) or len(values) != length
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in values)):
        raise ValueError(f"invalid {label}")
    return np.array(values, dtype=float)


def _rows(path):
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    if not rows or not all(isinstance(x, dict) for x in rows):
        raise ValueError("empty or malformed evidence")
    return rows


def observation(rows):
    """Validate receive-only log structure and expose changes, even transient ones."""
    if (len(rows) < 4 or rows[0].get("event") != "begin" or rows[-1].get("event") != "end"
            or any(r.get("event") != "bus" for r in rows[1:-1])):
        raise ValueError("incomplete bus snapshot window")
    elapsed = _vector([r["elapsed"] for r in rows], len(rows), "elapsed times")
    if np.any(np.diff(elapsed) <= 0):
        raise ValueError("non-monotonic bus window")
    readings = rows[1:-1]
    poses = np.array([_vector(r["q"], 6, "joint feedback") for r in readings])
    if any(type(v) is not int for r in readings for v in r["q"]):
        raise ValueError("expected integer millidegrees")
    issues = []
    if any(r["tx"] != rows[0]["tx"] for r in rows) or any(
            r["cmd"] != 0 or r["gcmd"] != 0 for r in readings):
        issues.append("bus_activity")
    if any(r["fault"] is not False or r["mode"] != 1 or r["drive_flags"] != [64] * 6
           or r["gflags"] != 64 for r in readings):
        issues.append("status_changed_or_unexpected")
    ages = _vector([r["max_age"] for r in readings], len(readings), "frame ages")
    if min(ages) < 0 or max(ages) > 0.2 or max(np.diff(elapsed)) > 0.2:
        issues.append("feedback_gap")
    spans = np.ptp(poses, axis=0)
    if spans.any() or any(r["grip"] != readings[0]["grip"] for r in readings):
        issues.append("feedback_changed")
    return {"samples": len(readings), "duration_s": float(elapsed[-1] - elapsed[0]),
            "span_mdeg": spans.tolist(), "issues": issues}, poses[-1]


def _boxes(survey, cell_id):
    if survey is None:
        return {}
    if survey["cell_id"] != cell_id or survey["frame"] != "cell" or survey["units"] != "mm":
        raise ValueError("survey cell, frame or units mismatch")
    boxes = {}
    for item in survey["obstacles"]:
        name = item["name"]
        lo = _vector(item["lower"], 3, "obstacle lower")
        hi = _vector(item["upper"], 3, "obstacle upper")
        if not isinstance(name, str) or not name.strip() or name in boxes or np.any(lo >= hi):
            raise ValueError("invalid or duplicate obstacle")
        boxes[name] = (lo, hi)
    return boxes


def sweep(cell, start_deg, joint, end_deg, survey=None):
    """Sample a single joint with all other joints fixed. Return minima only.

    Bounds use the recorded TCP, a radial finger opening proxy, and a
    camera box. Neither the gripper exterior nor its mounting bracket is known.
    """
    folder = ROOT / "configs/robots/piper_x"
    profile = RobotProfile.from_file(folder / "profile.yaml")
    chain = ArmChain.from_file(folder / "kinematics.yaml")
    if (cell.root_frame != "cell" or cell.base_frame != chain.base_link
            or tuple(profile.joint_names) != chain.joints or joint not in chain.joints):
        raise ValueError("wrong frame, profile or joint")
    base = cell.transform(cell.root_frame, cell.base_frame)
    tcp = cell.tool("tcp_left")
    camera = cell.tool("wrist_camera_left")
    if tcp.parent != "flange_link" or camera.parent != tcp.parent:
        raise ValueError("unexpected tool parent")
    if not np.allclose(tcp.matrix[:3, 3], [0, 0, 0.150], atol=1e-6, rtol=0):
        raise ValueError("finger proxy requires the measured 150 mm tool")
    boxes = _boxes(survey, cell.cell_id)
    q = _vector(start_deg, 6, "start")
    axis = chain.joints.index(joint)
    end = _vector([end_deg], 1, "end")[0]
    for i, name in enumerate(chain.joints):
        limit = profile.joints[name]
        for value in [q[i], end] if i == axis else [q[i]]:
            if not limit.lower_rad <= math.radians(value) <= limit.upper_rad:
                raise ValueError(f"{name} outside simulated profile")
    # Gemini 305 housing 42 x 42 x 23 mm. Optical origin inside the case
    # assumed, so allow one FULL dimension in either direction. The extra
    # 3.12 mm is a sensitivity allowance from the wrist calibration residual,
    # not an accuracy guarantee. A bracket or plug may project beyond this.
    camera_extent = np.array([42., 42., 23.])
    # Datasheet v1.0 pp. 28, 29 and 44: left RGB optical frame, 18 mm
    # baseline and 3.95 mm behind the glass. Separately report nominal
    # housing and expanded proxy so a possible overlap stays visible.
    housing_offset = np.array([9., 0., 3.95 - 23. / 2])
    count = max(2, math.ceil(abs(end - q[axis]) / 0.025) + 1)
    lowest = {}
    overlaps = set()
    for angle in np.linspace(q[axis], end, count):
        q[axis] = angle
        flange = base @ forward(chain, np.radians(q))
        wrist = flange @ camera.matrix
        tip = (flange @ tcp.matrix)[:3, 3] * 1000.
        # Inner opening radius at full spread, rotated about the tool axis
        # because jaw orientation is unknown. Span the 53.53 mm finger length.
        z = flange[:3, 2]
        finger_center = tip - z * (53.53 / 2)
        finger_extent = np.abs(z) * (53.53 / 2) + 63.265 * np.sqrt(np.maximum(0, 1 - z*z))
        parts = {
            "tcp": (tip, np.zeros(3)),
            "finger_proxy": (finger_center, finger_extent),
            "camera_housing": (wrist[:3, 3] * 1000. + wrist[:3, :3] @ housing_offset,
                               abs(wrist[:3, :3]) @ (camera_extent / 2)),
            "camera_proxy": (wrist[:3, 3] * 1000., abs(wrist[:3, :3]) @ camera_extent + 3.12),
        }
        for part, (center, extent) in parts.items():
            lower, upper = center - extent, center + extent
            lowest[part] = min(lowest.get(part, math.inf), float(lower[2]))
            for name, (lo, hi) in boxes.items():
                if np.all(lower <= hi) and np.all(upper >= lo):
                    overlaps.add((part, name))
    return {"samples": count, "min_height_mm": lowest,
            "table_risks": sorted(k for k, v in lowest.items() if v <= 0),
            "possible_overlaps": sorted(overlaps),
            "missing_obstacles": sorted({"support", "cables"} - boxes.keys()),
            "tool_verification": [tcp.verification, camera.verification],
            "scope": "sampled tool proxies only", "motion_authorized": False}


def review_inference(rows, current_mdeg):
    """Audit a saved real-input inference summary, never replay the actions."""
    def event(kind):
        matches = [r for r in rows if r.get("kind") == kind]
        if len(matches) != 1:
            raise ValueError(f"expected exactly one {kind} record")
        return matches[0]
    obs, result = event("observation"), event("verified")
    start = _vector(obs["joint_mdeg"], 6, "model input")
    delta = _vector(current_mdeg, 6, "current pose") - start
    issues = ["historical_input", "no_live_trajectory_verification"]
    if delta.any():
        issues.append("start_changed")
    if obs["arm_mode"] != 1 or obs["arm_fault"] is not False:
        issues.append("input_mode_or_fault")
    if result["shape"] != [1, 50, 7] or result["finite"] != 350:
        issues.append("invalid_output")
    for key in ("training_range_violations", "steps_outside_bridge_span"):
        if type(result[key]) is not int or not 0 <= result[key] <= 50:
            raise ValueError(f"invalid {key}")
        if result[key]:
            issues.append(key)
    if result["execution"] != "BLOCKED" or result["sent"] != 0:
        issues.append("unexpected_execution_record")
    return {"issues": issues, "pose_delta_mdeg": delta.tolist(),
            "out_of_span_steps": result["steps_outside_bridge_span"],
            "motion_authorized": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("cell", "samples", "survey", "inference"):
        parser.add_argument("--" + name, type=Path, required=name in ("cell", "samples"))
    parser.add_argument("--joint", required=True)
    parser.add_argument("--end-deg", type=float, required=True)
    args = parser.parse_args()
    window, last = observation(_rows(args.samples))
    survey = json.loads(args.survey.read_text()) if args.survey else None
    geometry = sweep(CellRegistry.from_file(args.cell), (last / 1000).tolist(),
                     args.joint, args.end_deg, survey)
    report = {"bus_window": window, "geometry": geometry, "motion_authorized": False}
    if args.inference:
        report["inference"] = review_inference(_rows(args.inference), last.tolist())
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Dry-run the bounded end-effector servo against a fused cell target.

Phase 1 is offline: this tool reads one `servo_target.v1` JSON (from the
perception fusion CLI) and a measured or recorded joint state, then runs the
ROS-free `jcheng_system_core.servo` loop. It prints every bounded joint
setpoint and writes a report. It never calls the gateway motion routes, never
opens CAN and never moves the arm.

The real PiPER HTTP executor is a blocking step executor (5 commands/s); a
higher-rate hardware servo is the Phase 2 streaming executor.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CORE = ROOT / "ros2_ws" / "src" / "jcheng_system_core"
if str(CORE) not in sys.path:
    sys.path.insert(0, str(CORE))

from jcheng_system_core.config import RobotProfile  # noqa: E402
from jcheng_system_core.kinematics import (  # noqa: E402
    ArmChain,
    Workspace,
    limits_from_profile,
)
from jcheng_system_core.servo import (  # noqa: E402
    ServoConfig,
    ServoRejected,
    compute_step,
    target_tcp_from_cell,
)
from jcheng_system_core.transport import CellRegistry, GatewayClient  # noqa: E402

DEFAULT_PROFILE = ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
DEFAULT_KINEMATICS = ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"
TOOL_NAME = "tcp_left"


def _load_target(path: str | Path) -> dict:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise SystemExit("servo target must be a JSON object")
    frame = str(payload.get("frame", "cell"))
    if frame != "cell":
        raise SystemExit(
            "Phase 1 expects a cell-frame servo target, got {!r}".format(frame))
    position = payload.get("position", payload.get("position_m"))
    if position is None:
        raise SystemExit("servo target has no position")
    position = [float(value) for value in position]
    if len(position) != 3 or not all(math.isfinite(value) for value in position):
        raise SystemExit("servo target position must be 3 finite values")
    yaw = payload.get("yaw_deg")
    if yaw is None:
        raise SystemExit("servo target has no yaw_deg")
    yaw = float(yaw)
    if not math.isfinite(yaw):
        raise SystemExit("servo target yaw is not finite")
    return {
        "position": position,
        "yaw_rad": math.radians(yaw),
        "confidence": payload.get("confidence"),
        "weights": payload.get("weights"),
        "sources": payload.get("sources"),
        "stamp": payload.get("stamp"),
        "schema": payload.get("schema"),
    }


def _load_state_json(path: str | Path) -> tuple[list[str], list[float]]:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if "joint_names" in payload and "positions" in payload:
        names = [str(name) for name in payload["joint_names"]]
        values = [float(value) for value in payload["positions"]]
        return names, values
    if "joints_deg" in payload:
        names = [str(name) for name in payload["joints_deg"]]
        values = [math.radians(float(payload["joints_deg"][name]))
                  for name in names]
        return names, values
    if "positions_deg" in payload:
        names = [str(name) for name in payload.get("joint_names", [])]
        values = [math.radians(float(value))
                  for value in payload["positions_deg"]]
        return names, values
    raise SystemExit("state JSON needs joint_names/positions or joints_deg")


def _load_state(args) -> tuple[list[str], list[float]]:
    if args.state_json:
        return _load_state_json(args.state_json)
    if not args.gateway or not args.token_file:
        raise SystemExit(
            "provide --state-json or --gateway with --token-file")
    token = Path(args.token_file).read_text(encoding="utf-8").strip()
    client = GatewayClient(args.gateway, token)
    state = client.state()
    names = [str(name) for name in state.get("joint_names", [])]
    values = [float(value) for value in state.get("positions", [])]
    if not names or len(names) != len(values):
        raise SystemExit("gateway state has no aligned joint_names/positions")
    return names, values


def _ordered(names: list[str], values: list[float], order) -> list[float]:
    if list(names) != list(order):
        raise SystemExit(
            "state joint order {!r} does not match the profile {!r}".format(
                names, list(order)))
    return values


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--target", required=True,
                        help="fused cell-frame servo_target.v1 JSON")
    parser.add_argument("--state-json", default=None,
                        help="recorded measured state JSON")
    parser.add_argument("--gateway", default=None,
                        help="read-only gateway base URL, e.g. "
                             "http://127.0.0.1:8768")
    parser.add_argument("--token-file", default=None)
    parser.add_argument("--cell", required=True,
                        help="perception cell registry YAML")
    parser.add_argument("--profile", default=str(DEFAULT_PROFILE))
    parser.add_argument("--kinematics", default=str(DEFAULT_KINEMATICS))
    parser.add_argument("--standoff-m", type=float, default=0.10)
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--duration-s", type=float, default=None,
                        help="per-tick duration (default 1/rate)")
    parser.add_argument("--max-cartesian-step-mm", type=float, default=20.0)
    parser.add_argument("--max-rotation-step-deg", type=float, default=3.0)
    parser.add_argument("--max-joint-step-deg", type=float, default=3.0)
    parser.add_argument("--tolerance-mm", type=float, default=2.0)
    parser.add_argument("--tolerance-deg", type=float, default=1.0)
    parser.add_argument("--table-clearance-m", type=float, default=0.005)
    parser.add_argument("--workspace-lower", type=float, nargs=3,
                        default=[0.0, -0.35, -0.02])
    parser.add_argument("--workspace-upper", type=float, nargs=3,
                        default=[0.70, 0.35, 0.40])
    parser.add_argument("--max-ticks", type=int, default=100)
    parser.add_argument("--report", default=None)
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--execute", action="store_true",
                        help="not supported in Phase 1 (dry-run only)")
    args = parser.parse_args(argv)

    if args.execute:
        raise SystemExit(
            "Phase 1 is dry-run only; a real servo session needs the Phase 2 "
            "streaming executor and an explicit operator authorization")
    if args.rate_hz <= 0:
        raise SystemExit("--rate-hz must be positive")
    duration = args.duration_s if args.duration_s is not None else 1.0 / args.rate_hz

    profile = RobotProfile.from_file(args.profile)
    chain = ArmChain.from_file(args.kinematics)
    limits = limits_from_profile(profile)
    registry = CellRegistry.from_file(args.cell)
    tool = registry.tool(TOOL_NAME).matrix
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    workspace = Workspace(
        lower=tuple(args.workspace_lower),
        upper=tuple(args.workspace_upper),
        table_normal=tuple(float(v) for v in cell_from_base[2, :3]),
        table_offset_m=float(cell_from_base[2, 3]),
        table_clearance_m=args.table_clearance_m,
        frame=registry.base_frame,
    )
    config = ServoConfig(
        duration_s=duration,
        max_cartesian_step_m=args.max_cartesian_step_mm * 1e-3,
        max_rotation_step_rad=math.radians(args.max_rotation_step_deg),
        max_joint_step_rad=math.radians(args.max_joint_step_deg),
        position_tolerance_m=args.tolerance_mm * 1e-3,
        rotation_tolerance_rad=math.radians(args.tolerance_deg),
        standoff_m=args.standoff_m,
    )

    target = _load_target(args.target)
    names, values = _load_state(args)
    current = np.array(_ordered(names, values, profile.joint_names),
                       dtype=np.float64)
    target_tcp = target_tcp_from_cell(
        target["position"], target["yaw_rad"], cell_from_base,
        config.standoff_m)

    ticks = []
    converged = False
    error = None
    for tick in range(max(1, args.max_ticks)):
        try:
            step = compute_step(
                current, target_tcp, chain, tool, limits, workspace, config)
        except ServoRejected as exc:
            error = str(exc)
            print("rejected at tick {}: {}".format(tick, error), flush=True)
            break
        ticks.append(step.to_dict())
        print(
            "tick {:3d} pos_err {:6.2f} mm  rot_err {:5.2f} deg  "
            "yaw_err {:5.2f} deg  joint_step {:5.2f} deg  converged {}".format(
                tick,
                step.remaining_position_error_m * 1e3,
                math.degrees(step.remaining_rotation_error_rad),
                math.degrees(step.yaw_error_rad),
                math.degrees(step.joint_step_rad),
                step.converged,
            ),
            flush=True,
        )
        if step.converged:
            converged = True
            break
        current = np.array(step.target_positions, dtype=np.float64)

    report = {
        "schema": "jcheng.system.servo_dry_run.v1",
        "phase": "dry-run",
        "target": target,
        "target_tcp": target_tcp.tolist(),
        "start_joint_names": list(names),
        "start_positions": list(values),
        "config": {
            "rate_hz": args.rate_hz,
            "duration_s": duration,
            "standoff_m": args.standoff_m,
            "max_cartesian_step_m": config.max_cartesian_step_m,
            "max_rotation_step_rad": config.max_rotation_step_rad,
            "max_joint_step_rad": config.max_joint_step_rad,
            "position_tolerance_m": config.position_tolerance_m,
            "rotation_tolerance_rad": config.rotation_tolerance_rad,
        },
        "cell_id": registry.cell_id,
        "tool": TOOL_NAME,
        "ticks": ticks,
        "tick_count": len(ticks),
        "converged": converged,
        "final_joint_names": list(profile.joint_names),
        "final_positions": [float(v) for v in current],
        "error": error,
        "note": ("Dry-run only. The PiPER HTTP executor is a blocking "
                 "measured-start step executor; a real servo session needs "
                 "the Phase 2 streaming executor and operator authorization."),
    }
    if args.report:
        Path(args.report).write_text(
            json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print("wrote", args.report, flush=True)
    if args.json:
        print(json.dumps(report, indent=2))
    if error is not None:
        return 1
    return 0 if converged else 2


if __name__ == "__main__":
    raise SystemExit(main())

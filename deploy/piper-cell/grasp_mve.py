#!/usr/bin/env python3
"""Operator-side pick/place MVE for the white box on the fixed PiPER cell.

The box is a 128 x 86 mm tray; the jaws close along the 86 mm sides (cell y).
Every pose is in the measured ``cell`` frame and converted to ``base_link``
through the registered cell transforms. The script plans Cartesian lines with
the ROS-free system kinematics and submits ``JOINT_STEP``/``JOINT_TRAJECTORY``
/``GRIPPER`` commands to the system gateway; it never opens the CAN bus and
never moves without a validated command.

Stages (each one resumes the gateway session independently):

    recover   reset the stop latch, arm, step j2/j3 into the envelope, open
              the jaws
    pick      pre-position above the box, descend with the jaws open, close at
              the profile effort, lift
    place     descend over the place target, open, retreat

Examples:

    python3 deploy/piper-cell/grasp_mve.py --cell /tmp/cell_piper_x.yaml \
      --token-file /tmp/piper-gateway-token --stage recover --execute \
      --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT

    python3 deploy/piper-cell/grasp_mve.py --cell /tmp/cell_piper_x.yaml \
      --token-file /tmp/piper-gateway-token --stage pick --dry-run \
      --box-x 0.2094 --box-y 0.1288 --box-yaw-deg 1.48

The box pose is operator-supplied: it comes from the top-camera detection, not
from this script. ``--box-yaw-deg`` is the box's long-axis yaw in the cell
frame; the jaw axis is aligned to it so the fingers close on the 86 mm walls.
"""

import argparse
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CORE = ROOT / "ros2_ws" / "src" / "jcheng_system_core"
if str(CORE) not in sys.path:
    sys.path.insert(0, str(CORE))

from jcheng_system_core.config import RobotProfile  # noqa: E402
from jcheng_system_core.kinematics import (  # noqa: E402
    ArmChain,
    KinematicsError,
    Workspace,
    limits_from_profile,
    make_transform,
    plan_line,
    tcp_pose,
    tool_from_offset,
)
from jcheng_system_core.models import ContractVersion, MotionCommand  # noqa: E402
from jcheng_system_core.safety import SafetyLimits  # noqa: E402
from jcheng_system_core.transport import (  # noqa: E402
    CellRegistry,
    GatewayClient,
    GatewayError,
    TransportError,
    build_command,
)

DEFAULT_PROFILE = ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
DEFAULT_KINEMATICS = ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"
TOOL_NAME = "tcp_left"

# The measured tool is 150 mm along the flange +z. The jaw axis is the flange
# +x (URDF gripper mount: gripper_base rpy 0 0 pi/2, jaw joint axis -> +x).
JAW_AXIS_X = np.array([0.0, -1.0, 0.0])
TOOL_DOWN = np.array([0.0, 0.0, -1.0])


def _rotation_cell_tcp(yaw_rad: float) -> np.ndarray:
    """Tool orientation: z down, jaw axis (tool x) along the cell -y at yaw 0."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    base = np.column_stack([JAW_AXIS_X, np.cross(TOOL_DOWN, JAW_AXIS_X), TOOL_DOWN])
    return yaw @ base


def _token(path: str | None) -> str:
    if path:
        return Path(path).read_text(encoding="utf-8").strip()
    return ""


def _state_joints(state: dict, profile: RobotProfile) -> list[float]:
    if state.get("truth") != "measured":
        raise TransportError(
            "gateway state truth is {!r}, not measured".format(state.get("truth")))
    if not state.get("fresh"):
        raise TransportError("gateway state is not fresh")
    names = list(state.get("joint_names", []))
    if names != list(profile.joint_names):
        raise TransportError(
            "gateway joint order does not match the profile: {} vs {}".format(
                names, profile.joint_names))
    return [float(value) for value in state.get("positions", [])]


def _lease(client, holder, contract, scope, *, ttl_ms=120_000, deadman_ms=60_000):
    """Acquire a lease with an explicit deadman window (client helper lacks it)."""
    return client._call("POST", "/v1/leases", {
        "holder": holder,
        "scope": scope,
        "mode": "exclusive",
        "priority": 100,
        "ttl_ms": ttl_ms,
        "deadman_required": True,
        "deadman_ms": deadman_ms,
        "contract": contract.to_dict(),
    })


def _renew(client, lease_id, holder, contract, ttl_ms=120_000):
    return client._call("POST", "/v1/leases/{}/renew".format(lease_id), {
        "holder": holder,
        "ttl_ms": ttl_ms,
        "contract": contract.to_dict(),
    })


def _command(contract, lease_id, holder, kind, profile, **fields):
    identifier = "grasp-{}-{:d}".format(kind.lower(), time.time_ns())
    payload = {
        "intent_id": identifier,
        "idempotency_key": identifier,
        "lease_id": lease_id,
        "holder": holder,
        "source": "grasp-mve",
        "kind": kind,
        "profile": profile,
        "contract": contract.to_dict(),
        "verify_bus": True,
        "require_measured_state": True,
    }
    payload.update(fields)
    return MotionCommand.from_dict(payload)


def _plan_segment(registry, chain, profile, tool, start, goal_cell, rotation,
                  *, steps, velocity, table_clearance):
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    base_from_cell = np.linalg.inv(cell_from_base)
    goal_base = (base_from_cell @ np.r_[goal_cell, 1.0])[:3]
    goal_tcp = make_transform(rotation, goal_base)
    start_tcp = tcp_pose_base(chain, start, tool)
    margin = 0.15
    lower = np.minimum(start_tcp[:3, 3], goal_base) - margin
    upper = np.maximum(start_tcp[:3, 3], goal_base) + margin
    workspace = Workspace(
        lower=tuple(float(v) for v in lower),
        upper=tuple(float(v) for v in upper),
        table_normal=tuple(float(v) for v in cell_from_base[2, :3]),
        table_offset_m=float(cell_from_base[2, 3]),
        table_clearance_m=float(table_clearance),
        frame=registry.base_frame,
    )
    plan = plan_line(
        chain, start, goal_tcp, limits_from_profile(profile), workspace,
        tool=tool, steps=steps, max_velocity_rad_s=velocity,
    )
    return plan, goal_tcp


def tcp_pose_base(chain, joints, tool):
    return tcp_pose(chain, joints, tool)


def _validate(client, command):
    report = client.validate(command)
    print("  validate: approved={} {}".format(
        report.get("approved"), report.get("reason_code", "")), flush=True)
    if report.get("violations"):
        print("  violations: {}".format(report["violations"]), flush=True)
    return bool(report.get("approved"))


def _execute(client, command, label):
    result = client.execute(command)
    print("  {}: outcome={} code={} message={}".format(
        label, result.get("outcome"), result.get("reason_code"),
        result.get("message", "")), flush=True)
    return result


def stage_recover(client, ctx, args):
    """Reset if latched, arm, step j2/j3 into the envelope, open the jaws."""
    safety = client.safety()
    print("safety: state={} latched={}".format(
        safety.get("state"), safety.get("stop_latched")), flush=True)
    if safety.get("state") == "STOP_LATCHED" or safety.get("stop_latched"):
        reset = client._call("POST", "/v1/safety/reset", {
            "operator_id": args.holder,
            "reason": "grasp MVE recovery",
            "confirm_phrase": SafetyLimits().reset_confirm_phrase,
            "contract": ctx["contract_data"]["contract"],
        })
        print("reset: {}".format(reset.get("reason_code", "ok")), flush=True)
        safety = client.safety()
        print("safety after reset: {}".format(safety.get("state")), flush=True)
    if safety.get("state") == "DISARMED":
        armed = client._call("POST", "/v1/safety/arm", {
            "operator_id": args.holder,
            "checklist_hash": "grasp-mve-{}".format(args.stage),
            "confirm_phrase": SafetyLimits().arm_confirm_phrase,
            "contract": ctx["contract_data"]["contract"],
            "profile_hash": ctx["profile_hash"],
        })
        print("arm: {}".format(armed.get("armed")), flush=True)
    lease = _lease(client, args.holder, ctx["contract"], "arm")
    try:
        command = _command(
            ctx["contract"], lease["lease_id"], args.holder, "JOINT_STEP",
            "pose",
            joint_names=["joint2", "joint3"],
            target_positions=[math.radians(args.recover_j2_deg),
                              math.radians(args.recover_j3_deg)],
            duration_s=float(args.recover_duration),
        )
        if not _validate(client, command):
            return 1
        _execute(client, command, "recover")
    finally:
        client.release_lease(lease["lease_id"], args.holder)
    _open_gripper(client, ctx, args)
    state = client.state()
    print("state joints_deg: {}".format(
        [round(math.degrees(v), 2) for v in _state_joints(state, ctx["profile"])]),
        flush=True)
    return 0


def _open_gripper(client, ctx, args):
    lease = _lease(client, args.holder, ctx["contract"], "gripper")
    try:
        command = _command(
            ctx["contract"], lease["lease_id"], args.holder, "GRIPPER", "gripper",
            gripper={
                "position_rad": float(args.open_rad),
                "max_velocity_rad_s": 0.05,
                "duration_s": 1.0,
                "verify_bus": True,
            },
        )
        if _validate(client, command):
            _execute(client, command, "gripper open")
    finally:
        client.release_lease(lease["lease_id"], args.holder)


def _close_gripper(client, ctx, args):
    lease = _lease(client, args.holder, ctx["contract"], "gripper")
    try:
        command = _command(
            ctx["contract"], lease["lease_id"], args.holder, "GRIPPER", "gripper",
            gripper={
                "position_rad": 0.0,
                "max_velocity_rad_s": 0.05,
                "duration_s": float(args.close_duration),
                "verify_bus": True,
            },
        )
        if not _validate(client, command):
            return None
        return _execute(client, command, "gripper close")
    finally:
        client.release_lease(lease["lease_id"], args.holder)


def _arm_move(client, ctx, args, label, rotation, goal_cell, *, steps,
              velocity, table_clearance):
    registry = ctx["registry"]
    profile = ctx["profile"]
    chain = ctx["chain"]
    tool = ctx["tool"]
    state = client.state()
    start = _state_joints(state, profile)
    plan, goal_tcp = _plan_segment(
        registry, chain, profile, tool, start, goal_cell, rotation,
        steps=steps, velocity=velocity, table_clearance=table_clearance)
    print("{}: goal base {} duration {:.2f}s max position error {:.2f} mm".format(
        label, np.round(goal_tcp[:3, 3], 4).tolist(), plan.duration_s,
        plan.max_position_error_m * 1e3), flush=True)
    print("  final joints_deg: {}".format(
        [round(math.degrees(v), 1) for v in plan.final_positions]), flush=True)
    lease = _lease(client, args.holder, ctx["contract"], "arm")
    try:
        command = build_command(
            plan,
            contract=ctx["contract"],
            lease_id=lease["lease_id"],
            holder=args.holder,
            max_velocity_rad_s=velocity,
            expected_profile_hash=ctx["profile_hash"],
            source="grasp-mve",
        )
        if not _validate(client, command):
            return None
        return _execute(client, command, label)
    finally:
        client.release_lease(lease["lease_id"], args.holder)


def stage_arm(client, ctx, args):
    """Reset the latch if needed and arm; no motion."""
    safety = client.safety()
    print("safety: state={} latched={}".format(
        safety.get("state"), safety.get("stop_latched")), flush=True)
    if safety.get("state") == "STOP_LATCHED" or safety.get("stop_latched"):
        reset = client._call("POST", "/v1/safety/reset", {
            "operator_id": args.holder,
            "reason": "grasp MVE arm stage",
            "confirm_phrase": SafetyLimits().reset_confirm_phrase,
            "contract": ctx["contract_data"]["contract"],
        })
        print("reset: {}".format(reset.get("reason_code", "ok")), flush=True)
        safety = client.safety()
    if safety.get("state") == "DISARMED":
        armed = client._call("POST", "/v1/safety/arm", {
            "operator_id": args.holder,
            "checklist_hash": "grasp-mve-arm",
            "confirm_phrase": SafetyLimits().arm_confirm_phrase,
            "contract": ctx["contract_data"]["contract"],
            "profile_hash": ctx["profile_hash"],
        })
        print("arm: {}".format(armed.get("armed")), flush=True)
    state = client.state()
    print("state joints_deg: {}".format(
        [round(math.degrees(v), 2) for v in _state_joints(state, ctx["profile"])]),
        flush=True)
    return 0


def stage_pick(client, ctx, args):
    box = (args.box_x, args.box_y)
    rotation = _rotation_cell_tcp(math.radians(args.box_yaw_deg))
    pre = (box[0], box[1], args.pre_z)
    grasp = (box[0], box[1], args.grasp_z)
    moved = _arm_move(client, ctx, args, "pre-position", rotation, pre,
                      steps=12, velocity=0.055, table_clearance=0.02)
    if moved is None:
        return 1
    moved = _arm_move(client, ctx, args, "descend", rotation, grasp,
                      steps=8, velocity=0.04, table_clearance=0.005)
    if moved is None:
        return 1
    state = client.state()
    print("at grasp joints_deg: {}".format(
        [round(math.degrees(v), 2) for v in _state_joints(state, ctx["profile"])]),
        flush=True)
    closed = _close_gripper(client, ctx, args)
    if closed is None:
        return 1
    lift = (box[0], box[1], args.pre_z)
    moved = _arm_move(client, ctx, args, "lift", rotation, lift,
                      steps=6, velocity=0.05, table_clearance=0.005)
    if moved is None:
        return 1
    state = client.state()
    print("lifted joints_deg: {}".format(
        [round(math.degrees(v), 2) for v in _state_joints(state, ctx["profile"])]),
        flush=True)
    return 0


def stage_place(client, ctx, args):
    """Move over the frame, lower near the rim, optionally seat and release."""
    rotation = _rotation_cell_tcp(math.radians(args.place_yaw_deg))
    if not args.skip_hover:
        hover = (args.place_x, args.place_y, args.pre_z)
        moved = _arm_move(client, ctx, args, "place hover", rotation, hover,
                          steps=10, velocity=0.06, table_clearance=0.02)
        if moved is None:
            return 1
        if args.phase == "hover":
            return 0
    if not args.skip_pre_insert:
        pre_insert = (args.place_x, args.place_y, args.pre_insert_z)
        moved = _arm_move(client, ctx, args, "pre-insert", rotation, pre_insert,
                          steps=6, velocity=0.03, table_clearance=0.01)
        if moved is None:
            return 1
        if args.phase == "pre-insert":
            return 0
    seat = (args.place_x, args.place_y, args.place_z)
    moved = _arm_move(client, ctx, args, "seat", rotation, seat,
                      steps=5, velocity=0.015, table_clearance=0.004)
    if moved is None:
        return 1
    _open_gripper(client, ctx, args)
    retreat = (args.place_x, args.place_y, args.pre_z)
    moved = _arm_move(client, ctx, args, "retreat", rotation, retreat,
                      steps=6, velocity=0.05, table_clearance=0.005)
    return 0 if moved is not None else 1


STAGES = {"arm": stage_arm, "recover": stage_recover, "pick": stage_pick,
          "place": stage_place}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=sorted(STAGES), required=True)
    parser.add_argument("--gateway", default="http://127.0.0.1:8768")
    parser.add_argument("--token-file", default=None)
    parser.add_argument("--cell", required=True)
    parser.add_argument("--profile", default=str(DEFAULT_PROFILE))
    parser.add_argument("--kinematics", default=str(DEFAULT_KINEMATICS))
    parser.add_argument("--holder", default="jericho")
    parser.add_argument("--timeout", type=float, default=180.0,
                        help="HTTP timeout (s); must exceed the motion duration")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--box-x", type=float, default=0.2094)
    parser.add_argument("--box-y", type=float, default=0.1288)
    parser.add_argument("--box-yaw-deg", type=float, default=1.48)
    parser.add_argument("--place-x", type=float, default=0.2060)
    parser.add_argument("--place-y", type=float, default=0.0145)
    parser.add_argument("--place-yaw-deg", type=float, default=0.63)
    parser.add_argument("--place-z", type=float, default=0.007)
    parser.add_argument("--pre-z", type=float, default=0.10)
    parser.add_argument("--grasp-z", type=float, default=0.007)
    parser.add_argument("--pre-insert-z", type=float, default=0.019)
    parser.add_argument("--phase", choices=("hover", "pre-insert", "seat"),
                        default="seat")
    parser.add_argument("--skip-hover", action="store_true")
    parser.add_argument("--skip-pre-insert", action="store_true")
    parser.add_argument("--open-rad", type=float, default=0.0995)
    parser.add_argument("--close-duration", type=float, default=1.2)
    parser.add_argument("--recover-j2-deg", type=float, default=2.0)
    parser.add_argument("--recover-j3-deg", type=float, default=-2.0)
    parser.add_argument("--recover-duration", type=float, default=3.0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    if args.execute and args.confirm != SafetyLimits().arm_confirm_phrase:
        parser.error("--execute requires --confirm {!r}".format(
            SafetyLimits().arm_confirm_phrase))

    token = _token(args.token_file)
    if not token:
        parser.error("--token-file is required (gateway bearer token)")
    profile = RobotProfile.from_file(args.profile)
    chain = ArmChain.from_file(args.kinematics)
    registry = CellRegistry.from_file(args.cell)
    tool = registry.tool(TOOL_NAME).matrix
    client = GatewayClient(args.gateway, token, timeout_s=float(args.timeout))
    contract_data = client.contract()
    ctx = {
        "profile": profile,
        "chain": chain,
        "registry": registry,
        "tool": tool,
        "contract": ContractVersion.from_dict(contract_data["contract"]),
        "contract_data": contract_data,
        "profile_hash": str(contract_data.get("profile_hash", "")),
    }
    if args.dry_run and args.stage != "pick":
        parser.error("--dry-run is only implemented for pick")
    if args.dry_run:
        state = client.state()
        start = _state_joints(state, profile)
        print("start joints_deg: {}".format(
            [round(math.degrees(v), 2) for v in start]), flush=True)
        rotation = _rotation_cell_tcp(math.radians(args.box_yaw_deg))
        for label, cell, steps, velocity, clearance in (
            ("pre-position", (args.box_x, args.box_y, args.pre_z),
             10, 0.10, 0.02),
            ("descend", (args.box_x, args.box_y, args.grasp_z),
             8, 0.04, 0.005),
        ):
            plan, goal = _plan_segment(
                registry, chain, profile, tool, start, cell, rotation,
                steps=steps, velocity=velocity, table_clearance=clearance)
            print("{}: goal base {} duration {:.2f}s".format(
                label, np.round(goal[:3, 3], 4).tolist(), plan.duration_s),
                flush=True)
            start = list(plan.final_positions)
        return 0
    if not args.execute:
        parser.error("pass --execute (with --confirm) or --dry-run")
    return STAGES[args.stage](client, ctx, args)


if __name__ == "__main__":
    sys.exit(main())

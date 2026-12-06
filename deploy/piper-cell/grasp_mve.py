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
import datetime
import json
import math
from pathlib import Path
import re
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CORE = ROOT / "ros2_ws" / "src" / "jcheng_system_core"
if str(CORE) not in sys.path:
    sys.path.insert(0, str(CORE))
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from target_source import load_target  # noqa: E402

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


def _rotation_cell_tcp(yaw_rad: float, cell_from_base=None) -> np.ndarray:
    """Tool orientation: z down, jaw axis (tool x) along the cell -y at yaw 0.

    The measured cell -> base_link edge is a translation in the current cell
    registry, but the caller must not assume that: when ``cell_from_base`` is
    supplied its rotation is applied explicitly. The returned matrix is a
    base-frame rotation, ready for ``plan_line``.
    """
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    base = np.column_stack([JAW_AXIS_X, np.cross(TOOL_DOWN, JAW_AXIS_X), TOOL_DOWN])
    rotation = yaw @ base
    if cell_from_base is not None:
        base_from_cell = np.linalg.inv(np.asarray(cell_from_base, dtype=float))
        rotation = base_from_cell[:3, :3] @ rotation
    return rotation


def _target_pose(path: str, source: str = "colour",
                 **kwargs) -> tuple[float, float, float]:
    """Read a perception target JSON and return ``(x, y, yaw_deg)``.

    The target is a top-face pose in the cell frame: its +z must point up and
    its +x is the long axis (the known-rectangle detector and the depth
    detector both emit this convention). ``CellTarget`` enforces that
    ``center_m`` and the transform translation agree within 5 mm; the depth
    source additionally applies the fail-closed gates in ``target_source``.
    """
    pose = load_target(path, source, **kwargs)
    return (pose.x, pose.y, pose.yaw_deg)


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


def _record(ctx, phase, label, elapsed_ms, **fields):
    """Append one timing entry to the session report (no-op without a ctx)."""
    if ctx is None:
        return
    entry = {
        "phase": phase,
        "label": label,
        "elapsed_ms": round(float(elapsed_ms), 3),
    }
    entry.update(fields)
    ctx.setdefault("timings", []).append(entry)


def _validate(client, command, ctx=None, label=""):
    started = time.perf_counter()
    report = client.validate(command)
    _record(ctx, "validate", label, (time.perf_counter() - started) * 1e3,
            approved=bool(report.get("approved")),
            reason_code=report.get("reason_code", ""))
    print("  validate: approved={} {}".format(
        report.get("approved"), report.get("reason_code", "")), flush=True)
    if report.get("violations"):
        print("  violations: {}".format(report["violations"]), flush=True)
    return bool(report.get("approved"))


def _execute(client, command, label, ctx=None, allow_blocked=False, **fields):
    started = time.perf_counter()
    result = client.execute(command)
    _record(ctx, "execute", label, (time.perf_counter() - started) * 1e3,
            outcome=result.get("outcome", ""), **fields)
    print("  {}: outcome={} code={} message={}".format(
        label, result.get("outcome"), result.get("reason_code"),
        result.get("message", "")), flush=True)
    if result.get("outcome") == "BLOCKED" and allow_blocked:
        return result
    if result.get("outcome") != "COMPLETED":
        return None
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
        if not _validate(client, command, ctx, "recover"):
            return 1
        if _execute(client, command, "recover", ctx) is None:
            return 1
    finally:
        client.release_lease(lease["lease_id"], args.holder)
    if _open_gripper(client, ctx, args) is None:
        return 1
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
        if _validate(client, command, ctx, "gripper open"):
            return _execute(client, command, "gripper open", ctx)
        return None
    finally:
        client.release_lease(lease["lease_id"], args.holder)


def _close_gripper(client, ctx, args):
    """Close slowly, stop at the first contact, then squeeze a small preload.

    The executor writes one 0x159 target per GRIPPER command and never ramps
    (``duration_s``/``max_velocity_rad_s`` are not used by the hardware
    path), so a single close-to-zero command moves at full speed and keeps
    pushing after the pads touch the tray. On 2026-12-06 that shoved the
    tray off the slot edge. This walks the target down in <=--close-step-mm
    steps, stops at the first contact (feedback lags the target), and then
    continues slowly for --close-preload-mm to build a holding force without
    an impact. A pure stop-at-touch grip was too light: the tray slid 24 mm
    through the fingers during the place moves.
    """
    step_mm = max(0.2, float(getattr(args, "close_step_mm", 1.0)))
    slack_mm = max(0.0, float(getattr(args, "close_contact_slack_mm", 0.6)))
    preload_mm = max(0.0, float(getattr(args, "close_preload_mm", 2.0)))
    travel_target = max(0.0, float(getattr(args, "close_travel_mm", 0.0) or 0.0))
    dwell = max(0.0, float(getattr(args, "close_step_dwell_s", 0.30)))
    start_mm = float(getattr(args, "pre_close_rad", 0.0) or 0.0) * 1000.0
    if start_mm <= 0.0:
        start_mm = float(args.open_rad) * 1000.0
    targets = []
    value = start_mm - step_mm
    while value > travel_target + 1e-9:
        targets.append(value)
        value -= step_mm
    targets.append(travel_target)
    lease = _lease(client, args.holder, ctx["contract"], "gripper")
    result = None
    contact_target = None
    try:
        for target_mm in targets:
            command = _command(
                ctx["contract"], lease["lease_id"], args.holder, "GRIPPER",
                "gripper",
                gripper={
                    "position_rad": target_mm / 1000.0,
                    "max_velocity_rad_s": 0.02,
                    "duration_s": max(0.05, dwell),
                    "verify_bus": True,
                },
            )
            if not _validate(client, command, ctx, "gripper close"):
                return None
            result = _execute(client, command, "gripper close", ctx)
            if result is None:
                return None
            feedback = _close_travel_mm(result)
            if feedback is not None and feedback > target_mm + slack_mm:
                print("gripper close: contact at {:.1f} mm (target {:.1f})"
                      .format(feedback, target_mm), flush=True)
                contact_target = target_mm
                break
            if dwell:
                time.sleep(dwell)
        if contact_target is not None and preload_mm > 1e-9:
            squeeze_target = max(travel_target,
                                 contact_target - preload_mm)
            print("gripper close: squeezing {:.1f} mm past the contact "
                  "(slow, no impact)".format(preload_mm), flush=True)
            value = contact_target - step_mm
            while value > squeeze_target - 1e-9:
                command = _command(
                    ctx["contract"], lease["lease_id"], args.holder,
                    "GRIPPER", "gripper",
                    gripper={
                        "position_rad": value / 1000.0,
                        "max_velocity_rad_s": 0.02,
                        "duration_s": max(0.05, dwell),
                        "verify_bus": True,
                    },
                )
                if not _validate(client, command, ctx, "gripper close"):
                    return None
                result = _execute(client, command, "gripper close", ctx)
                if result is None:
                    return None
                if dwell:
                    time.sleep(dwell)
                value -= step_mm
    finally:
        client.release_lease(lease["lease_id"], args.holder)
    return result

_CLOSE_FEEDBACK_RE = re.compile(
    r"feedback angle\s+([-+]?(?:\d+(?:\.\d*)?|\.\d+))")


def _close_travel_mm(result):
    """Return the 0x2A8 gripper feedback travel in mm, or None.

    The executor's GRIPPER result message carries the feedback angle as
    ``feedback angle <mm>``. A missing or non-finite value is treated as a
    failed grasp by the pick gate.
    """
    if not isinstance(result, dict):
        return None
    match = _CLOSE_FEEDBACK_RE.search(str(result.get("message", "")))
    if match is None:
        return None
    try:
        travel = float(match.group(1))
    except ValueError:
        return None
    return travel if math.isfinite(travel) else None


def _close_travel_ok(travel_mm, good_min_mm, good_max_mm):
    """Fail closed when the close travel is missing or outside the band."""
    if travel_mm is None or not math.isfinite(travel_mm):
        return False
    return good_min_mm <= travel_mm <= good_max_mm

def _arm_move(client, ctx, args, label, rotation, goal_cell, *, steps,
              velocity, table_clearance, contact_tolerant=False,
              allow_blocked=False):
    registry = ctx["registry"]
    profile = ctx["profile"]
    chain = ctx["chain"]
    tool = ctx["tool"]
    state = client.state()
    start = _state_joints(state, profile)
    started = time.perf_counter()
    plan, goal_tcp = _plan_segment(
        registry, chain, profile, tool, start, goal_cell, rotation,
        steps=steps, velocity=velocity, table_clearance=table_clearance)
    _record(
        ctx, "plan", label, (time.perf_counter() - started) * 1e3,
        points=len(plan.points), duration_s=round(plan.duration_s, 3),
        max_position_error_mm=round(plan.max_position_error_m * 1e3, 3))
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
            contact_tolerant=contact_tolerant,
        )
        if not _validate(client, command, ctx, label):
            return None
        return _execute(client, command, label, ctx,
                        allow_blocked=allow_blocked,
                        motion_s=round(plan.duration_s, 3))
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


def _pick_target(args):
    """Pick centre in cell metres, with the optional operator jaw offset."""
    return (float(args.box_x),
            float(args.box_y) + float(args.target_offset_cell_y))


def _gripper_move(client, ctx, args, label, position_rad):
    """One GRIPPER command with a fresh lease (no ramp; 0x159 direct)."""
    lease = _lease(client, args.holder, ctx["contract"], "gripper")
    try:
        command = _command(
            ctx["contract"], lease["lease_id"], args.holder, "GRIPPER",
            "gripper",
            gripper={"position_rad": float(position_rad),
                     "max_velocity_rad_s": 0.05,
                     "duration_s": 0.5,
                     "verify_bus": True},
        )
        if not _validate(client, command, ctx, label):
            return None
        return _execute(client, command, label, ctx)
    finally:
        client.release_lease(lease["lease_id"], args.holder)


def _descend_or_lift(client, ctx, args, rotation, box, z, label):
    """Move down to z; a BLOCKED descent lifts straight back to pre_z.

    Operator 2026-12-06: any obstructed downward move must lift at once.
    Contact-tolerant means the executor reports BLOCKED with the measured
    pose instead of latching UNKNOWN (which then loses CAN and sags).
    """
    moved = _arm_move(client, ctx, args, label, rotation,
                      (box[0], box[1], z), steps=8,
                      velocity=float(args.descend_velocity),
                      table_clearance=0.005, contact_tolerant=True,
                      allow_blocked=True)
    if moved is None:
        return False
    if moved.get("outcome") == "BLOCKED":
        print("{}: BLOCKED at z={:.4f}; lifting back to {:.4f} now "
              "(no hold-down, no latch)".format(label, z, args.pre_z),
              flush=True)
        _arm_move(client, ctx, args, label + " lift", rotation,
                  (box[0], box[1], args.pre_z), steps=4, velocity=0.05,
                  table_clearance=0.005, contact_tolerant=True,
                  allow_blocked=True)
        return False
    return True


def stage_tcp(client, ctx, args):
    """Print the current TCP pose in cell coordinates (read-only, no motion)."""
    state = client.state()
    joints = _state_joints(state, ctx["profile"])
    tcp_base = tcp_pose_base(ctx["chain"], joints, ctx["tool"])
    # the registry transform maps base -> cell (despite its name); the planner
    # uses its inverse to turn a cell goal into a base goal
    tcp_cell = ctx["cell_from_base"] @ tcp_base
    print(json.dumps({
        "joints_deg": [round(math.degrees(v), 2) for v in joints],
        "tcp_cell": [round(float(v), 5) for v in tcp_cell[:3, 3]],
        "tcp_base": [round(float(v), 5) for v in tcp_base[:3, 3]],
    }), flush=True)
    return 0


def stage_pick(client, ctx, args):
    box = _pick_target(args)
    rotation = _rotation_cell_tcp(
        math.radians(args.box_yaw_deg), ctx.get("cell_from_base"))
    if _open_gripper(client, ctx, args) is None:
        return 1
    pre = (box[0], box[1], args.pre_z)
    grasp = (box[0], box[1], args.grasp_z)
    moved = _arm_move(client, ctx, args, "pre-position", rotation, pre,
                      steps=12, velocity=0.095, table_clearance=0.02)
    if moved is None:
        return 1
    if getattr(args, "phase", "seat") == "hover":
        return 0
    if float(args.pre_close_z) < float(args.pre_z) - 1e-6:
        # lower the still-open jaws to the pre-close height first
        if not _descend_or_lift(client, ctx, args, rotation, box,
                                float(args.pre_close_z), "descend open"):
            return 1
    if getattr(args, "pre_close_rad", 0.0):
        # operator 2026-12-06: above the tray, with the TCP aligned to the
        # tray centre, shorten the jaws to 90 mm (symmetric about the TCP)
        # before the straight descent.
        pre_closed = _gripper_move(client, ctx, args, "gripper pre-close",
                                   args.pre_close_rad)
        if pre_closed is None:
            return 1
        print("gripper pre-close: {} (feedback {:.1f} mm)".format(
            pre_closed.get("outcome"),
            _close_travel_mm(pre_closed) or -1.0), flush=True)
    if not _descend_or_lift(client, ctx, args, rotation, box,
                            float(args.grasp_z), "descend"):
        return 1
    state = client.state()
    print("at grasp joints_deg: {}".format(
        [round(math.degrees(v), 2) for v in _state_joints(state, ctx["profile"])]),
        flush=True)
    closed = _close_gripper(client, ctx, args)
    if closed is None:
        return 1
    travel = _close_travel_mm(closed)
    accepted = _close_travel_ok(
        travel, args.close_good_min, args.close_good_max)
    _record(ctx, "gate", "close travel", 0.0, travel_mm=travel,
            good_min_mm=args.close_good_min,
            good_max_mm=args.close_good_max, accepted=accepted)
    print("close travel: {} (band {:.1f}..{:.1f} mm) -> {}".format(
        "missing" if travel is None else "{:.3f} mm".format(travel),
        args.close_good_min, args.close_good_max,
        "accept" if accepted else "REJECT"), flush=True)
    if not accepted:
        print("close travel outside the grasp band; opening and retreating "
              "without lift", flush=True)
        if _open_gripper(client, ctx, args) is None:
            print("gripper open failed; leaving the arm at the grasp pose",
                  flush=True)
            return 1
        retreat = (box[0], box[1], args.pre_z)
        if _arm_move(client, ctx, args, "gate retreat", rotation, retreat,
                     steps=6, velocity=0.05, table_clearance=0.005) is None:
            print("gate retreat failed; the arm stays at the retreat pose",
                  flush=True)
        return 1
    lift = (box[0], box[1], args.pre_z)
    moved = _arm_move(client, ctx, args, "lift", rotation, lift,
                      steps=6, velocity=0.05, table_clearance=0.005)
    if moved is None:
        return 1
    return 0


def _place_base(args):
    """Place centre plus the operator bias, in cell metres.

    The bias is applied to the whole descent (hover, pre-insert, seat,
    release). Its purpose is the self-centring step the operator specified:
    aim the tray at the slot's NEAR long wall (the side-camera side, cell +y)
    so the wall pushes it back as it goes down instead of landing on the far
    rim. Keep it at ~1-2 mm; larger values just make every spiral offset
    collide.
    """
    return (float(args.place_x) + float(args.place_bias_x_mm) / 1e3,
            float(args.place_y) + float(args.place_bias_y_mm) / 1e3)


def _soft_seat(client, ctx, args, rotation):
    """Contact-aware insertion: step down, and on contact shift and retry.

    This is contact-aware compliance, not torque control. Each step is a
    contact-tolerant command: the executor reports BLOCKED with the measured
    pose instead of latching MOTION_OUTCOME_UNKNOWN, so the loop can retreat
    1 mm, shift by the spiral step and try again. Success is the full descent
    to place_z without contact; five contacts leave the tray held and report
    INSERT_BLOCKED. A missing force channel on this platform rules out true
    impedance control.
    """
    z0 = float(args.pre_insert_z)
    z1 = float(args.place_z)
    steps = max(1, int(args.soft_steps))
    delta = (z0 - z1) / steps
    retreat_m = 0.001
    offsets = [(0.0, 0.0)]
    step_mm = max(0.5, float(args.spiral_step_mm))
    max_mm = max(step_mm, float(args.spiral_max_mm))
    ring = step_mm
    while ring <= max_mm + 1e-9:
        offsets.extend([
            (ring, 0.0), (-ring, 0.0), (0.0, ring), (0.0, -ring),
            (ring, ring), (-ring, -ring), (ring, -ring), (-ring, ring),
        ])
        ring += step_mm
    contacts = 0
    base_x, base_y = _place_base(args)
    for ox, oy in offsets:
        if contacts >= 5:
            break
        x = base_x + ox / 1000.0
        y = base_y + oy / 1000.0
        z = z0
        entered = True
        while z > z1 + 1e-9:
            z = max(z1, z - delta)
            label = "insert dx={:+.0f} dy={:+.0f} z={:.4f}".format(ox, oy, z)
            result = _arm_move(
                client, ctx, args, label, rotation, (x, y, z), steps=3,
                velocity=float(args.soft_velocity), table_clearance=0.004,
                contact_tolerant=True, allow_blocked=True)
            if result is None:
                print("insert: hard failure at dx={:+.0f} dy={:+.0f} "
                      "z={:.4f}; not releasing".format(ox, oy, z), flush=True)
                return False
            if result.get("outcome") == "BLOCKED":
                contacts += 1
                print("insert: contact {} at z={:.4f} (dx={:+.0f} "
                      "dy={:+.0f} mm); retreating {:.1f} mm and shifting"
                      .format(contacts, z, ox, oy, retreat_m * 1e3),
                      flush=True)
                _arm_move(client, ctx, args, "insert retreat", rotation,
                          (x, y, min(z0, z + retreat_m)), steps=3,
                          velocity=0.03, table_clearance=0.005,
                          contact_tolerant=True, allow_blocked=True)
                entered = False
                break
        if entered:
            print("insert: reached z={:.4f} without contact at dx={:+.0f} "
                  "dy={:+.0f} mm".format(z1, ox, oy), flush=True)
            return True
    print("insert: INSERT_BLOCKED after {} contact(s); the tray stays held"
          .format(contacts), flush=True)
    return False


def stage_place(client, ctx, args):
    """Move over the frame, lower near the rim, optionally seat and release."""
    rotation = _rotation_cell_tcp(
        math.radians(args.place_yaw_deg), ctx.get("cell_from_base"))
    place_x, place_y = _place_base(args)
    if args.place_bias_x_mm or args.place_bias_y_mm:
        print("place bias: +{:.2f} mm x, +{:.2f} mm y -> ({:.4f}, {:.4f})"
              .format(args.place_bias_x_mm, args.place_bias_y_mm,
                      place_x, place_y), flush=True)
    if not args.skip_hover:
        hover = (place_x, place_y, args.pre_z)
        moved = _arm_move(client, ctx, args, "place hover", rotation, hover,
                          steps=10, velocity=0.06, table_clearance=0.02)
        if moved is None:
            return 1
        if args.phase == "hover":
            return 0
    if not args.skip_pre_insert:
        pre_insert = (place_x, place_y, args.pre_insert_z)
        moved = _arm_move(client, ctx, args, "pre-insert", rotation, pre_insert,
                          steps=6, velocity=0.03, table_clearance=0.01)
        if moved is None:
            return 1
        if args.phase == "pre-insert":
            return 0
    if args.phase == "descend":
        z = float(args.place_descend_z
                  if args.place_descend_z is not None else args.place_z)
        result = _arm_move(client, ctx, args,
                           "descend z={:.4f}".format(z), rotation,
                           (place_x, place_y, z), steps=4,
                           velocity=float(args.soft_velocity),
                           table_clearance=0.004,
                           contact_tolerant=True, allow_blocked=True)
        if result is None:
            return 1
        if result.get("outcome") == "BLOCKED":
            print("descend: BLOCKED at z={:.4f}; lifting straight back to "
                  "pre-insert {:.4f} (owner rule: any blocked descent lifts "
                  "at once)".format(z, float(args.pre_insert_z)), flush=True)
            _arm_move(client, ctx, args, "descend lift", rotation,
                      (place_x, place_y, float(args.pre_insert_z)), steps=4,
                      velocity=0.05, table_clearance=0.005,
                      contact_tolerant=True, allow_blocked=True)
            return 2
        return 0
    if args.soft_seat:
        if not _soft_seat(client, ctx, args, rotation):
            return 1
    else:
        seat = (place_x, place_y, args.place_z)
        moved = _arm_move(client, ctx, args, "seat", rotation, seat,
                          steps=5, velocity=0.015, table_clearance=0.004)
        if moved is None:
            return 1
    if _open_gripper(client, ctx, args) is None:
        return 1
    retreat = (place_x, place_y, args.pre_z)
    moved = _arm_move(client, ctx, args, "retreat", rotation, retreat,
                      steps=6, velocity=0.05, table_clearance=0.005)
    if moved is None:
        return 1
    if args.home_after_seat:
        clear = (place_x, place_y, 0.20)
        _arm_move(client, ctx, args, "home-clear", rotation, clear,
                  steps=8, velocity=0.06, table_clearance=0.02)
        if _return_home(client, ctx, args) is None:
            print("home-after-seat: home move did not complete", flush=True)
            return 1
    return 0


def stage_run(client, ctx, args):
    """Run recover -> pick -> place as one supervised session."""
    global _SESSION_START_DEG
    if getattr(args, "home_after_seat", False) and _SESSION_START_DEG is None:
        state = client.state()
        _SESSION_START_DEG = [math.degrees(v)
                              for v in _state_joints(state, ctx["profile"])]
        print("session start joints_deg: {}".format(
            [round(v, 2) for v in _SESSION_START_DEG]), flush=True)
    for stage in (stage_recover, stage_pick, stage_place):
        code = stage(client, ctx, args)
        if code != 0:
            return code
    return 0


def _dry_run_plan(client, ctx, args):
    """Plan the requested stages from the measured state; no command is sent."""
    profile = ctx["profile"]
    chain = ctx["chain"]
    registry = ctx["registry"]
    tool = ctx["tool"]
    state = client.state()
    start = _state_joints(state, profile)
    print("start joints_deg: {}".format(
        [round(math.degrees(v), 2) for v in start]), flush=True)

    def plan(label, cell, rotation, steps, velocity, clearance):
        nonlocal start
        started = time.perf_counter()
        plan_result, goal = _plan_segment(
            registry, chain, profile, tool, start, cell, rotation,
            steps=steps, velocity=velocity, table_clearance=clearance)
        _record(
            ctx, "plan", label, (time.perf_counter() - started) * 1e3,
            points=len(plan_result.points),
            duration_s=round(plan_result.duration_s, 3),
            max_position_error_mm=round(
                plan_result.max_position_error_m * 1e3, 3))
        print("{}: goal base {} duration {:.2f}s".format(
            label, np.round(goal[:3, 3], 4).tolist(),
            plan_result.duration_s), flush=True)
        start = list(plan_result.final_positions)

    cell_from_base = ctx.get("cell_from_base")
    if args.stage in ("pick", "run"):
        rotation = _rotation_cell_tcp(
            math.radians(args.box_yaw_deg), cell_from_base)
        plan("pre-position", (args.box_x, args.box_y, args.pre_z),
             rotation, 10, 0.10, 0.02)
        plan("descend", (args.box_x, args.box_y, args.grasp_z),
             rotation, 8, 0.04, 0.005)
        plan("lift", (args.box_x, args.box_y, args.pre_z),
             rotation, 6, 0.05, 0.005)
    if args.stage in ("place", "run"):
        rotation = _rotation_cell_tcp(
            math.radians(args.place_yaw_deg), cell_from_base)
        place_x, place_y = _place_base(args)
        if not args.skip_hover:
            plan("place hover", (place_x, place_y, args.pre_z),
                 rotation, 10, 0.06, 0.02)
            if args.stage == "place" and args.phase == "hover":
                return 0
        if not args.skip_pre_insert:
            plan("pre-insert", (place_x, place_y,
                                args.pre_insert_z),
                 rotation, 6, 0.03, 0.01)
            if args.stage == "place" and args.phase == "pre-insert":
                return 0
        plan("seat", (place_x, place_y, args.place_z),
             rotation, 5, 0.015, 0.004)
        plan("retreat", (place_x, place_y, args.pre_z),
             rotation, 6, 0.05, 0.005)
    return 0


def _write_report(ctx, args, status):
    """Write the optional machine-readable session report."""
    if not args.report:
        return
    box = {
        "x": args.box_x,
        "y": args.box_y,
        "yaw_deg": args.box_yaw_deg,
        "source": args.box_target or "cli",
        "target_source": getattr(args, "target_source", "colour"),
    }
    target = ctx.get("box_target")
    if target is not None:
        box.update({
            "yaw_source": target.payload.get("yaw_source"),
            "dimensions_m": target.payload.get("dimensions_m"),
            "height_m": target.payload.get("height_m"),
            "fill": target.payload.get("fill"),
            "boundary_rms_mm": target.payload.get("boundary_rms_mm"),
            "notes": list(target.notes),
        })
    payload = {
        "stage": args.stage,
        "holder": args.holder,
        "status": "completed" if status == 0 else "failed",
        "return_code": int(status),
        "targets": {
            "box": box,
            "place": {"x": args.place_x, "y": args.place_y,
                      "yaw_deg": args.place_yaw_deg,
                      "bias_x_mm": getattr(args, "place_bias_x_mm", 0.0),
                      "bias_y_mm": getattr(args, "place_bias_y_mm", 0.0),
                      "source": args.place_target or "cli"},
        },
        "started_at": ctx.get("started_at"),
        "finished_at": datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
        "timings": ctx.get("timings", []),
    }
    Path(args.report).write_text(
        json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    print("report: {}".format(args.report), flush=True)


STAGES = {"arm": stage_arm, "recover": stage_recover,
          "tcp": stage_tcp, "pick": stage_pick,
          "place": stage_place, "run": stage_run}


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
    parser.add_argument("--box-target", default=None,
                        help="perception target JSON; overrides box x/y/yaw")
    parser.add_argument("--target-source", choices=("colour", "depth"),
                        default="colour",
                        help="--box-target payload source; depth applies the "
                             "fail-closed footprint gate")
    parser.add_argument("--box-length", type=float, default=None,
                        help="expected box length (m) for the depth gate")
    parser.add_argument("--box-width", type=float, default=None,
                        help="expected box width (m) for the depth gate")
    parser.add_argument("--size-tolerance-m", type=float, default=0.010,
                        help="allowed |measured - expected| size (m)")
    parser.add_argument("--place-x", type=float, default=0.2060)
    parser.add_argument("--place-y", type=float, default=0.0145)
    parser.add_argument("--place-yaw-deg", type=float, default=0.63)
    parser.add_argument("--place-bias-x-mm", type=float, default=0.0,
                        help="cell +x offset for the whole place descent")
    parser.add_argument("--place-bias-y-mm", type=float, default=0.0,
                        help="cell +y offset for the whole place descent "
                             "(+y is the side-camera/near wall, where the "
                             "slot is meant to self-centre)")
    parser.add_argument("--place-target", default=None,
                        help="perception target JSON; overrides place x/y/yaw")
    parser.add_argument("--place-z", type=float, default=0.007)
    parser.add_argument("--pre-z", type=float, default=0.10)
    parser.add_argument("--grasp-z", type=float, default=0.007)
    parser.add_argument("--pre-insert-z", type=float, default=0.019)
    parser.add_argument("--soft-seat", action="store_true",
                        help="descend to seat in small steps and retreat on "
                             "contact instead of one blind seat move")
    parser.add_argument("--soft-steps", type=int, default=4,
                        help="number of soft-seat descent steps")
    parser.add_argument("--soft-velocity", type=float, default=0.008,
                        help="soft-seat descent velocity (m/s)")
    parser.add_argument("--home-after-seat", action="store_true",
                        help="after a successful seat, lift clear then return "
                             "to the session start pose")
    parser.add_argument("--home-joints", default="",
                        help='"j1,...,j6" degrees; default: the pose measured '
                             "at --stage run entry")
    parser.add_argument("--phase",
                        choices=("hover", "pre-insert", "descend", "seat"),
                        default="seat")
    parser.add_argument("--place-descend-z", type=float, default=None,
                        help="target z for --phase descend (no release)")
    parser.add_argument("--skip-hover", action="store_true")
    parser.add_argument("--skip-pre-insert", action="store_true")
    parser.add_argument("--open-rad", type=float, default=0.0995)
    parser.add_argument("--pre-close-rad", type=float, default=0.090,
                        help="in-air jaw opening before the pick descent; 0.090 "
                             "= 90 mm, 2 mm/side around the TCP")
    parser.add_argument("--pre-close-z", type=float, default=0.10,
                        help="z where the in-air pre-close happens (default "
                             "pre_z); lower it to close just above the rim")
    parser.add_argument("--descend-velocity", type=float, default=0.02,
                        help="pick descend velocity (rad/s)")
    parser.add_argument("--close-duration", type=float, default=1.2)
    parser.add_argument("--close-step-mm", type=float, default=1.0,
                        help="staged close: step size per GRIPPER command "
                             "(the executor does not ramp 0x159)")
    parser.add_argument("--close-contact-slack-mm", type=float, default=0.6,
                        help="stop the staged close when the feedback lags "
                             "the target by this much (contact)")
    parser.add_argument("--close-preload-mm", type=float, default=2.0,
                        help="slow squeeze past the first contact to build a "
                             "holding force (0 = stop at the touch; 2026-12-06 "
                             "the touch-only grip slid 24 mm)")
    parser.add_argument("--close-step-dwell-s", type=float, default=0.30,
                        help="seconds between staged close steps; the gateway counts every lease/validate/execute request against 20/s")
    parser.add_argument("--target-offset-cell-y", type=float, default=0.0,
                        help="operator jaw-centre offset in cell y (m), e.g. 0.030")
    parser.add_argument("--close-good-min", type=float, default=57.0,
                        help="minimum 0x2A8 close travel (mm) for a valid "
                             "grasp; the pick refuses to lift outside the band")
    parser.add_argument("--close-good-max", type=float, default=59.5,
                        help="maximum 0x2A8 close travel (mm) for a valid "
                             "grasp; the pick refuses to lift outside the band")
    parser.add_argument("--recover-j2-deg", type=float, default=2.0)
    parser.add_argument("--recover-j3-deg", type=float, default=-2.0)
    parser.add_argument("--recover-duration", type=float, default=3.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--report", default=None,
                        help="write a JSON timing/session report to this path")
    args = parser.parse_args(argv)
    if args.execute and args.confirm != SafetyLimits().arm_confirm_phrase:
        parser.error("--execute requires --confirm {!r}".format(
            SafetyLimits().arm_confirm_phrase))
    if args.stage == "run" and args.phase != "seat":
        parser.error("--stage run always seats; --phase is only for place")
    if not 0.0 <= args.close_good_min <= args.close_good_max <= 100.0:
        parser.error(
            "--close-good-min/max must satisfy 0 <= min <= max <= 100 mm")

    if args.target_source == "depth" and not args.box_target:
        parser.error("--target-source depth requires --box-target")
    box_target = None
    try:
        if args.box_target:
            box_target = load_target(
                args.box_target, args.target_source,
                expected_length_m=args.box_length,
                expected_width_m=args.box_width,
                size_tolerance_m=args.size_tolerance_m)
            args.box_x, args.box_y, args.box_yaw_deg = (
                box_target.x, box_target.y, box_target.yaw_deg)
            for note in box_target.notes:
                print("box target note: {}".format(note), flush=True)
            print("box target: source={} x={:.4f} y={:.4f} yaw={:.2f} deg"
                  .format(box_target.source, box_target.x, box_target.y,
                          box_target.yaw_deg), flush=True)
        if args.place_target:
            args.place_x, args.place_y, args.place_yaw_deg = _target_pose(
                args.place_target)
    except TransportError as error:
        # Fail closed: a rejected target never reaches the gateway.
        print("error: {}".format(error), flush=True)
        return 1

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
        "cell_from_base": registry.transform(
            registry.root_frame, registry.base_frame),
        "contract": ContractVersion.from_dict(contract_data["contract"]),
        "contract_data": contract_data,
        "profile_hash": str(contract_data.get("profile_hash", "")),
        "box_target": box_target,
        "started_at": datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
        "timings": [],
    }
    if args.dry_run and args.stage not in ("pick", "place", "run"):
        parser.error("--dry-run is implemented for pick, place and run")
    if not args.execute and not args.dry_run and args.stage != "tcp":
        parser.error("pass --execute (with --confirm) or --dry-run")

    code = 1
    try:
        if args.dry_run:
            code = _dry_run_plan(client, ctx, args)
        else:
            code = STAGES[args.stage](client, ctx, args)
    finally:
        _write_report(ctx, args, code)
    return code


if __name__ == "__main__":
    sys.exit(main())

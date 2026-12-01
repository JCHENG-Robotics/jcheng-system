#!/usr/bin/env python3
"""Operator-side transport MVE: top-camera cell target -> base TCP -> gateway.

Offline (plan only, nothing moves):

    python3 deploy/piper-cell/transport_mve.py \
      --target /tmp/target.json \
      --cell ~/jcheng-perception/config/cell_piper_x.yaml \
      --start-joints 0.663 107.141 -68.033 56.387 0.468 1.908

Through the gateway (validate first; add --execute for a supervised move):

    python3 deploy/piper-cell/transport_mve.py \
      --target /tmp/target.json \
      --cell ~/jcheng-perception/config/cell_piper_x.yaml \
      --gateway http://127.0.0.1:8768 --token-file ~/.config/jcheng/piper-token

The measured start joints come from ``--start-joints`` offline or from the
gateway's ``/v1/state`` (bus-measured) online. A move needs an armed gateway,
a lease, a cleared cell and the operator's per-session authorization; this
script never arms the system and never bypasses the gateway.
"""

import argparse
import json
import math
import os
from pathlib import Path
import sys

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
    tcp_pose,
)
from jcheng_system_core.models import ContractVersion  # noqa: E402
from jcheng_system_core.safety import SafetyLimits  # noqa: E402
from jcheng_system_core.transport import (  # noqa: E402
    CellRegistry,
    GatewayClient,
    GatewayError,
    TransportError,
    build_command,
    plan_transport,
)

DEFAULT_PROFILE = ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
DEFAULT_KINEMATICS = ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"


def _token(path: str | None) -> str:
    """Read the gateway bearer token from a file or the environment."""
    if path:
        return Path(path).read_text(encoding="utf-8").strip()
    return os.environ.get("JCHENG_GATEWAY_TOKEN", "").strip()


def _print_result(result, as_json: bool) -> None:
    """Print the plan in JSON or a compact human summary."""
    if as_json:
        print(json.dumps(result.as_dict(), indent=2, sort_keys=True))
        return
    print("cell: {}  target: {}".format(result.cell_id, result.target_frame))
    print("start TCP: {}".format(
        ", ".join("{:.4f}".format(value) for value in result.start_tcp[:3, 3])))
    print("goal TCP:  {}".format(
        ", ".join("{:.4f}".format(value) for value in result.goal_tcp[:3, 3])))
    print("verification: cell={!r} tool={!r}".format(
        result.cell_verification, result.tool_verification))
    print("plan: {} points, {:.2f} s, max {:.3f} mm / {:.3f} deg".format(
        len(result.plan.points),
        result.plan.duration_s,
        result.plan.max_position_error_m * 1e3,
        math.degrees(result.plan.max_rotation_error_rad),
    ))


def _state_joints(state: dict, profile: RobotProfile) -> list[float]:
    """Return the measured joints in profile order and require measured truth."""
    if state.get("truth") != "measured":
        raise TransportError(
            "gateway state truth is {!r}, not measured".format(state.get("truth"))
        )
    if not state.get("fresh"):
        raise TransportError("gateway state is not fresh")
    names = list(state.get("joint_names", []))
    positions = list(state.get("positions", []))
    if names != list(profile.joint_names):
        raise TransportError(
            "gateway joint order does not match the profile: {} vs {}".format(
                names, profile.joint_names
            )
        )
    return [float(value) for value in positions]


def _command(result, contract, lease_id, holder, args, profile_hash):
    """Build the gateway command for a planned transport."""
    return build_command(
        result.plan,
        contract=contract,
        lease_id=lease_id,
        holder=holder,
        max_velocity_rad_s=args.velocity,
        expected_profile_hash=profile_hash,
    )


def _tcp_error_mm(chain, tool, positions, goal) -> float:
    """Return the bus-FK TCP distance to the goal in millimetres."""
    current = tcp_pose(chain, positions, tool.matrix)
    return float(np.linalg.norm(current[:3, 3] - goal[:3, 3])) * 1e3


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", required=True,
                        help="cell target JSON from perception's cell_target.py")
    parser.add_argument("--target-source", choices=("colour", "depth"),
                        default="colour",
                        help="target payload source; depth applies the "
                             "fail-closed footprint gate")
    parser.add_argument("--target-length", type=float, default=None,
                        help="expected target length (m) for the depth gate")
    parser.add_argument("--target-width", type=float, default=None,
                        help="expected target width (m) for the depth gate")
    parser.add_argument("--size-tolerance-m", type=float, default=0.010,
                        help="allowed |measured - expected| size (m)")
    parser.add_argument("--cell", required=True,
                        help="measured cell registry YAML")
    parser.add_argument("--profile", default=str(DEFAULT_PROFILE))
    parser.add_argument("--kinematics", default=str(DEFAULT_KINEMATICS))
    parser.add_argument("--tool", default="tcp_left")
    parser.add_argument("--clearance-m", type=float, default=0.05)
    parser.add_argument("--velocity", type=float, default=0.1,
                        help="planning joint velocity in rad/s")
    parser.add_argument("--steps", type=int, default=8)
    parser.add_argument("--margin-m", type=float, default=0.15,
                        help="planner workspace box margin around the segment")
    parser.add_argument("--table-clearance-m", type=float, default=0.02)
    parser.add_argument("--start-joints", nargs=6, type=float, default=None,
                        metavar="Q", help="measured joints in radians (offline)")
    parser.add_argument("--gateway", default=None,
                        help="gateway base URL, e.g. http://127.0.0.1:8768")
    parser.add_argument("--token-file", default=None)
    parser.add_argument("--holder", default="operator")
    parser.add_argument("--ttl-ms", type=int, default=30_000)
    parser.add_argument("--execute", action="store_true",
                        help="execute after a successful validate (real motion)")
    parser.add_argument("--confirm", default=None,
                        help="required phrase for --execute")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)

    if args.execute and args.confirm != SafetyLimits().arm_confirm_phrase:
        parser.error(
            "--execute requires --confirm {!r}".format(
                SafetyLimits().arm_confirm_phrase)
        )
    if args.gateway is None and args.start_joints is None:
        parser.error("--start-joints is required without --gateway")

    try:
        profile = RobotProfile.from_file(args.profile)
        chain = ArmChain.from_file(args.kinematics)
        registry = CellRegistry.from_file(args.cell)
        target_pose = load_target(
            args.target, args.target_source,
            expected_length_m=args.target_length,
            expected_width_m=args.target_width,
            size_tolerance_m=args.size_tolerance_m)
        target = target_pose.target
        if not args.json:
            for note in target_pose.notes:
                print("target note: {}".format(note))
            print("target: source={} x={:.4f} y={:.4f} yaw={:.2f} deg"
                  .format(target_pose.source, target_pose.x,
                          target_pose.y, target_pose.yaw_deg))

        if args.gateway is None:
            start = [float(value) for value in args.start_joints]
            result = plan_transport(
                profile, chain, registry, target, start,
                tool_name=args.tool,
                clearance_m=args.clearance_m,
                velocity_rad_s=args.velocity,
                steps=args.steps,
                margin_m=args.margin_m,
                table_clearance_m=args.table_clearance_m,
            )
            _print_result(result, args.json)
            return 0

        token = _token(args.token_file)
        if not token:
            raise TransportError(
                "gateway token is empty; pass --token-file or JCHENG_GATEWAY_TOKEN"
            )
        client = GatewayClient(args.gateway, token)
        contract_data = client.contract()
        contract = ContractVersion.from_dict(contract_data["contract"])
        profile_hash = str(contract_data.get("profile_hash", ""))
        safety = client.safety()
        if args.execute and safety.get("state") != "ARMED_IDLE":
            raise TransportError(
                "gateway safety state is {!r}; arm the system first".format(
                    safety.get("state"))
            )
        start = _state_joints(client.state(), profile)
        result = plan_transport(
            profile, chain, registry, target, start,
            tool_name=args.tool,
            clearance_m=args.clearance_m,
            velocity_rad_s=args.velocity,
            steps=args.steps,
            margin_m=args.margin_m,
            table_clearance_m=args.table_clearance_m,
        )
        _print_result(result, args.json)
        lease = client.acquire_lease(
            args.holder, contract, ttl_ms=args.ttl_ms
        )
        lease_id = str(lease.get("lease_id", ""))
        if not lease_id:
            raise TransportError("gateway did not return a lease id")
        command = _command(
            result, contract, lease_id, args.holder, args, profile_hash
        )
        report = client.validate(command)
        print("validate: approved={} {}".format(
            report.get("approved"), report.get("reason_code", "")))
        if report.get("violations"):
            print("violations: {}".format(report["violations"]))
        if not report.get("approved"):
            client.release_lease(lease_id, args.holder)
            return 1
        if not args.execute:
            client.release_lease(lease_id, args.holder)
            print("validated only; pass --execute with --confirm to move")
            return 0
        outcome = client.execute(command)
        print("execute: {}".format(json.dumps(outcome, sort_keys=True)))
        try:
            after = client.state()
            error_mm = _tcp_error_mm(
                chain, registry.tool(args.tool),
                after.get("positions", []), result.goal_tcp,
            )
            print("after: tcp_error {:.2f} mm (truth={}, fresh={})".format(
                error_mm, after.get("truth"), after.get("fresh")))
        except GatewayError as error:
            print("after: cannot read state: {}".format(error), file=sys.stderr)
        client.release_lease(lease_id, args.holder)
        return 0
    except (TransportError, KinematicsError, GatewayError) as error:
        print("error: {}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

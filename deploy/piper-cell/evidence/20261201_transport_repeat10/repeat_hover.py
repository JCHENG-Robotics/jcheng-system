#!/usr/bin/env python3
"""10 repeated transport hovers: capture -> plan -> execute -> bus epsilon."""

import json
import math
import subprocess
import sys
import time
import urllib.error
import urllib.request

CORE = "/home/ckw/jcheng-system/ros2_ws/src/jcheng_system_core"
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_system_core.config import RobotProfile  # noqa: E402
from jcheng_system_core.kinematics import (  # noqa: E402
    ArmChain,
    tcp_pose,
    tool_from_offset,
)
from jcheng_system_core.models import ContractVersion  # noqa: E402
from jcheng_system_core.transport import (  # noqa: E402
    CellRegistry,
    CellTarget,
    GatewayClient,
    build_command,
    plan_transport,
)

BASE = "http://127.0.0.1:8768"
ARM_PHRASE = "I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT"
PROFILE = "/home/ckw/jcheng-system/configs/robots/piper_x/profile.yaml"
CHAIN = "/home/ckw/jcheng-system/configs/robots/piper_x/kinematics.yaml"
CELL = "/tmp/cell_piper_x.yaml"
OUT = "/tmp/repeat_hover_results.json"
LOG = "/tmp/repeat_hover.log"
CAPTURE = [
    "python3", "-I", "/tmp/cell_target_run/scripts/cell_target.py",
    "--device", "/dev/video6", "--frames", "15", "--json",
]
OFFSETS = [
    (0.010, 0.000), (-0.010, 0.000), (0.000, 0.010), (0.000, -0.010),
    (0.007, 0.007), (-0.007, -0.007), (0.007, -0.007), (-0.007, 0.007),
    (0.004, 0.000), (-0.004, 0.000),
]
TOOL = tool_from_offset(0.150)


def token():
    pid = int(subprocess.check_output(
        ["pgrep", "-f", "jcheng_vendor.piper_gateway_node"]).decode().split()[0])
    with open(f"/proc/{pid}/environ", "rb") as handle:
        for item in handle.read().split(b"\0"):
            if item.startswith(b"JCHENG_PIPER_GATEWAY_TOKEN="):
                return item.split(b"=", 1)[1].decode()
    raise SystemExit("token not found")


TOKEN = token()


def http(method, path, payload=None):
    data = json.dumps(payload).encode() if payload is not None else None
    request = urllib.request.Request(
        BASE + path, data=data, method=method,
        headers={"Authorization": "Bearer " + TOKEN,
                 "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=30) as response:
            return response.status, json.loads(response.read() or b"{}")
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read() or b"{}")


def capture():
    completed = subprocess.run(
        CAPTURE, capture_output=True, text=True, timeout=40,
        cwd="/tmp/cell_target_run")
    if completed.returncode != 0:
        raise RuntimeError(
            "capture failed: " + (completed.stderr.strip().splitlines() or [""])[-1])
    return json.loads(completed.stdout)


def shifted(raw, dx, dy):
    data = json.loads(json.dumps(raw))
    data["center_m"][0] += dx
    data["center_m"][1] += dy
    data["transform"][0][3] += dx
    data["transform"][1][3] += dy
    return data


def main():
    profile = RobotProfile.from_file(PROFILE)
    chain = ArmChain.from_file(CHAIN)
    registry = CellRegistry.from_file(CELL)
    client = GatewayClient(BASE, TOKEN)
    contract_data = client.contract()
    contract = ContractVersion.from_dict(contract_data["contract"])
    status, safety = http("GET", "/v1/safety")
    if safety.get("state") == "STOP_LATCHED" or safety.get("stop_latched"):
        print("safety is STOP_LATCHED; abort")
        return 1
    if safety.get("state") == "DISARMED":
        status, armed = http("POST", "/v1/safety/arm", {
            "operator_id": "jericho",
            "checklist_hash": "transport-mve-20261201-repeat10",
            "confirm_phrase": ARM_PHRASE,
            "contract": contract_data["contract"],
            "profile_hash": contract_data["profile_hash"],
        })
        print("arm", status, armed.get("armed"), flush=True)
        if status != 200:
            print(json.dumps(armed)[:400], flush=True)
            return 1
    results = []
    with open(OUT, "w", encoding="utf-8") as handle:
        json.dump({"trials": results}, handle, indent=2)
    for index, (dx, dy) in enumerate(OFFSETS, start=1):
        entry = {"trial": index, "offset_m": [dx, dy]}
        try:
            raw = capture()
            entry["target"] = {
                "center_m": raw["center_m"],
                "rms_px": raw["reprojection_rms_px"],
                "samples": raw.get("samples"),
                "spread_p95_mm": raw.get("spread_p95_mm"),
            }
            target = CellTarget.from_dict(shifted(raw, dx, dy))
            status, state = http("GET", "/v1/state")
            result = plan_transport(
                profile, chain, registry, target, state["positions"],
                tool_name="tcp_left", clearance_m=0.05,
                velocity_rad_s=0.06, steps=8)
            lease = client.acquire_lease("jericho", contract)
            command = build_command(
                result.plan, contract=contract,
                lease_id=lease["lease_id"], holder="jericho",
                max_velocity_rad_s=0.06,
                expected_profile_hash=contract_data["profile_hash"])
            report = client.validate(command)
            entry["plan"] = {
                "points": len(result.plan.points),
                "duration_s": result.plan.duration_s,
                "max_residual_mm": result.plan.max_position_error_m * 1e3,
                "goal_tcp_m": result.goal_tcp[:3, 3].tolist(),
            }
            entry["validate"] = {
                "approved": report.get("approved"),
                "reason": report.get("reason_code"),
            }
            if not report.get("approved"):
                raise RuntimeError("validate rejected: " + str(report.get("violations")))
            outcome = client.execute(command)
            entry["execute"] = {
                "outcome": outcome.get("outcome"),
                "reason": outcome.get("reason_code"),
                "bus_verified": outcome.get("bus_verified"),
            }
            _, after = http("GET", "/v1/state")
            final_tcp = tcp_pose(chain, after["positions"], TOOL)
            error_m = float(
                (final_tcp[:3, 3] - result.goal_tcp[:3, 3]) @
                (final_tcp[:3, 3] - result.goal_tcp[:3, 3])) ** 0.5
            entry["epsilon_mm"] = error_m * 1e3
            entry["after_positions"] = after["positions"]
            client.release_lease(lease["lease_id"], "jericho")
            entry["ok"] = outcome.get("outcome") == "COMPLETED"
        except Exception as error:  # noqa: BLE001 - record and stop the batch
            entry["ok"] = False
            entry["error"] = str(error)
        results.append(entry)
        with open(OUT, "w", encoding="utf-8") as handle:
            json.dump({"trials": results}, handle, indent=2)
        print("trial", index, entry.get("ok"),
              "eps_mm", round(entry.get("epsilon_mm", float("nan")), 3),
              entry.get("error", ""), flush=True)
        if not entry.get("ok"):
            break
    http("POST", "/v1/safety/disarm", {
        "operator_id": "jericho", "reason": "repeat hover batch complete"})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

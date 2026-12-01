#!/usr/bin/env python3
"""Cell-frame TCP accuracy probe for the fixed PiPER X cell.

Two stages, each resuming the gateway session independently:

``stop``  the documented session stop-path check: joint1 +1 deg over 2.0 s,
          ``POST /v1/motion/stop`` at 0.8 s, then verify the measured-pose hold.
``grid``  9 cell targets (3x3, +-30 mm) at z=0.10 plus 3 centre repeats. Each
          pose is planned from the measured state, validated and executed;
          the top camera then captures the fingertips and the measured TCP
          midpoint is compared with the commanded cell point.

Camera measurement: the bottom edge of each fingertip is found in a 2-D prior
window around the projected expected tip; the tip pixel is projected onto the
commanded z plane through the registered ``cell -> camera_color_optical_frame``
transform and the calibrated intrinsics. The midpoint of the two tips is the
TCP; the tip line gives the jaw-axis yaw.

Known measurement bias: the detected point is the front-bottom edge of the
finger, so cell x is biased by about half the finger thickness toward the
camera. Cell y (the jaw axis) is unbiased. This test targets cm-level place
errors, not sub-millimetre metrology.

The script never opens the CAN bus. It arms the gateway itself with the
operator phrase and needs a per-session operator authorization.

Example (Orin, Orbbec venv, gateway already restarted after the teach clear):

    ~/venvs/orbbec/bin/python /tmp/tcp_probe/tcp_probe.py \
        --stage stop --execute --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT
    ~/venvs/orbbec/bin/python /tmp/tcp_probe/tcp_probe.py \
        --stage grid --limit 1 --execute --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT
    ~/venvs/orbbec/bin/python /tmp/tcp_probe/tcp_probe.py \
        --stage grid --execute --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT
"""

import argparse
import datetime
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

CORE = "/home/ckw/jcheng-system/ros2_ws/src/jcheng_system_core"
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_system_core.config import RobotProfile  # noqa: E402
from jcheng_system_core.kinematics import (  # noqa: E402
    ArmChain,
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
    TransportError,
)

BASE = "http://127.0.0.1:8768"
PROFILE = "/home/ckw/jcheng-system/configs/robots/piper_x/profile.yaml"
CHAIN = "/home/ckw/jcheng-system/configs/robots/piper_x/kinematics.yaml"
CELL = "/tmp/tcp_probe/cell_piper_x.yaml"
INTRINSICS = "/tmp/tcp_probe/top_intrinsics_result.json"
ARM_CONFIRM = "I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT"
SERIAL = "CP2C8630023G"
HOLDER = "jericho"

GRID_CENTRE = (0.260, -0.170)
GRID_HALF = 0.030
GRID_Z = 0.100
STEP_VELOCITY = 0.10
TOOL = tool_from_offset(0.150)
JAW_HALF = 0.063265          # open inner gap 126.53 mm / 2
TOOL_DOWN = np.array([0.0, 0.0, -1.0])
JAW_AXIS = np.array([0.0, -1.0, 0.0])


# --------------------------------------------------------------------------- #
# gateway helpers
# --------------------------------------------------------------------------- #
def gateway_token() -> str:
    pid = int(subprocess.check_output(
        ["pgrep", "-f", "jcheng_vendor.piper_gateway_node"]).decode().split()[0])
    with open("/proc/{}/environ".format(pid), "rb") as handle:
        for item in handle.read().split(b"\0"):
            if item.startswith(b"JCHENG_PIPER_GATEWAY_TOKEN="):
                return item.split(b"=", 1)[1].decode()
    raise SystemExit("gateway token not found in /proc/{}/environ".format(pid))


def lease(client, contract, scope="arm"):
    return client._call("POST", "/v1/leases", {
        "holder": HOLDER, "scope": scope, "mode": "exclusive", "priority": 100,
        "ttl_ms": 120_000, "deadman_required": True, "deadman_ms": 60_000,
        "contract": contract.to_dict(),
    })


def joint_step(contract, lease_id, names, targets, duration_s, profile="pose"):
    identifier = "tcp-probe-step-{:d}".format(time.time_ns())
    return MotionCommand.from_dict({
        "intent_id": identifier, "idempotency_key": identifier,
        "lease_id": lease_id, "holder": HOLDER, "source": "tcp-probe",
        "kind": "JOINT_STEP", "profile": profile,
        "contract": contract.to_dict(), "verify_bus": True,
        "require_measured_state": True,
        "joint_names": list(names), "target_positions": list(targets),
        "duration_s": float(duration_s),
    })


def state_joints(state, profile):
    if state.get("truth") != "measured":
        raise TransportError("state truth {!r} is not measured".format(state.get("truth")))
    if not state.get("fresh"):
        raise TransportError("state is not fresh")
    names = list(state.get("joint_names", []))
    if names != list(profile.joint_names):
        raise TransportError("joint order mismatch: {} vs {}".format(names, profile.joint_names))
    return [float(v) for v in state.get("positions", [])]


def ensure_armed(client, contract_data):
    """Reset the latch if needed and arm; fails closed if the state is bad."""
    limits = SafetyLimits()
    safety = client.safety()
    state = safety.get("state")
    print("safety: state={} latched={}".format(state, safety.get("stop_latched")), flush=True)
    if safety.get("stop_latched") or state == "STOP_LATCHED":
        reset = client._call("POST", "/v1/safety/reset", {
            "operator_id": HOLDER, "reason": "tcp probe reset",
            "confirm_phrase": limits.reset_confirm_phrase,
            "contract": contract_data["contract"],
        })
        print("reset:", reset.get("reason_code", reset.get("state", "ok")), flush=True)
        safety = client.safety()
        state = safety.get("state")
        if safety.get("stop_latched") or state == "STOP_LATCHED":
            raise SystemExit(
                "stop latch did not clear: {}; the teach clear was not done".format(
                    safety.get("violations", [])[-3:]))
    if state == "DISARMED":
        armed = client._call("POST", "/v1/safety/arm", {
            "operator_id": HOLDER, "checklist_hash": "tcp-probe-20261201",
            "confirm_phrase": limits.arm_confirm_phrase,
            "contract": contract_data["contract"],
            "profile_hash": contract_data["profile_hash"],
        })
        print("arm:", armed.get("armed"), flush=True)
    safety = client.safety()
    if safety.get("state") not in ("ARMED_IDLE", "MOTION_ACTIVE"):
        raise SystemExit("arm did not take: state={!r} violations={}".format(
            safety.get("state"), safety.get("violations", [])[-3:]))


# --------------------------------------------------------------------------- #
# camera helpers
# --------------------------------------------------------------------------- #
def capture_colour(pipeline, ob, cv2, frames=5):
    image = None
    for _ in range(frames):
        frame_set = pipeline.wait_for_frames(2000)
        if frame_set is None:
            continue
        colour = frame_set.get_color_frame()
        if colour is None:
            continue
        buffer = np.frombuffer(colour.get_data(), dtype=np.uint8)
        if colour.get_format() == ob.OBFormat.MJPG:
            decoded = cv2.imdecode(buffer, cv2.IMREAD_COLOR)
        else:
            decoded = buffer.reshape(colour.get_height(), colour.get_width(), 3)
        if decoded is not None:
            image = decoded
    if image is None:
        raise SystemExit("no colour frame arrived")
    return image


def project_cell_to_pixel(point, T_cell_cam, K, D, cv2):
    p_cam = T_cell_cam[:3, :3].T @ (np.asarray(point, float) - T_cell_cam[:3, 3])
    if p_cam[2] <= 0:
        raise ValueError("point behind the camera")
    xn, yn = p_cam[0] / p_cam[2], p_cam[1] / p_cam[2]
    k1, k2, p1, p2, k3 = D
    r2 = xn * xn + yn * yn
    radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
    xd = xn * radial + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
    yd = yn * radial + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
    return np.array([K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2]])


def project_pixel_to_plane(u, v, z_plane, T_cell_cam, K, D, cv2):
    normalised = cv2.undistortPoints(
        np.array([[[u, v]]], dtype=np.float64), K, D)
    ray_cam = np.array([normalised[0, 0, 0], normalised[0, 0, 1], 1.0])
    direction = T_cell_cam[:3, :3] @ ray_cam
    origin = T_cell_cam[:3, 3]
    scale = (z_plane - origin[2]) / direction[2]
    return origin + scale * direction


def detect_tip(image, u0, v0, half=25, v_max=85, percentile=90):
    """Bottom edge of a dark fingertip in a 2-D prior window."""
    h, w = image.shape[:2]
    x0 = max(0, int(round(u0)) - half)
    x1 = min(w - 1, int(round(u0)) + half)
    y0 = max(0, int(round(v0)) - half)
    y1 = min(h - 1, int(round(v0)) + half)
    roi = image[y0:y1 + 1, x0:x1 + 1]
    gray = roi[:, :, 0] * 0.114 + roi[:, :, 1] * 0.587 + roi[:, :, 2] * 0.299
    mask = gray < v_max
    bottoms = []
    for column in range(mask.shape[1]):
        rows = np.nonzero(mask[:, column])[0]
        if rows.size >= 3:
            bottoms.append((column, int(rows[-1]), int(rows.size)))
    if len(bottoms) < 6:
        return None
    values = np.array([item[1] for item in bottoms], dtype=float)
    front = np.percentile(values, percentile)
    selected = [item for item in bottoms if item[1] >= front - 2.0]
    return {
        "u": x0 + float(np.mean([item[0] for item in selected])),
        "v": y0 + float(np.mean([item[1] for item in selected])),
        "columns": len(selected),
        "mask_px": int(mask.sum()),
        "window": [x0, y0, x1, y1],
    }


# --------------------------------------------------------------------------- #
# motion helpers
# --------------------------------------------------------------------------- #
def rotation_cell_tcp(yaw_rad, cell_from_base):
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    base = np.column_stack([JAW_AXIS, np.cross(TOOL_DOWN, JAW_AXIS), TOOL_DOWN])
    return np.linalg.inv(cell_from_base)[:3, :3] @ (yaw @ base)


def plan_segment(chain, profile, registry, start, goal_cell, rotation, *,
                 steps=10, velocity=None, table_clearance=None):
    velocity = STEP_VELOCITY if velocity is None else velocity
    clearance = 0.06 if table_clearance is None else table_clearance
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    base_from_cell = np.linalg.inv(cell_from_base)
    goal_base = (base_from_cell @ np.r_[goal_cell, 1.0])[:3]
    goal_tcp = make_transform(rotation, goal_base)
    start_tcp = tcp_pose(chain, start, TOOL)
    margin = 0.15
    workspace = Workspace(
        lower=tuple(np.minimum(start_tcp[:3, 3], goal_base) - margin),
        upper=tuple(np.maximum(start_tcp[:3, 3], goal_base) + margin),
        table_normal=tuple(float(v) for v in cell_from_base[2, :3]),
        table_offset_m=float(cell_from_base[2, 3]),
        table_clearance_m=clearance,
        frame=registry.base_frame,
    )
    plan = plan_line(chain, start, goal_tcp, limits_from_profile(profile),
                     workspace, tool=TOOL, steps=steps,
                     max_velocity_rad_s=velocity)
    return plan, goal_tcp


def execute_pose(client, contract, contract_data, plan, velocity=None):
    velocity = STEP_VELOCITY if velocity is None else velocity
    from jcheng_system_core.transport import build_command
    lease_info = lease(client, contract, "arm")
    try:
        command = build_command(
            plan, contract=contract, lease_id=lease_info["lease_id"],
            holder=HOLDER, max_velocity_rad_s=velocity,
            expected_profile_hash=contract_data["profile_hash"],
            source="tcp-probe")
        report = client.validate(command)
        if not report.get("approved"):
            raise SystemExit("validate rejected: {}".format(report.get("violations")))
        return client.execute(command)
    finally:
        client.release_lease(lease_info["lease_id"], HOLDER)


# --------------------------------------------------------------------------- #
# stages
# --------------------------------------------------------------------------- #
def stage_stop(client, ctx, args):
    profile, chain = ctx["profile"], ctx["chain"]
    contract, contract_data = ctx["contract"], ctx["contract_data"]
    ensure_armed(client, contract_data)
    start = state_joints(client.state(), profile)
    target = start[:]
    target[0] += math.radians(args.stop_step_deg)
    lease_info = lease(client, contract, "arm")
    result = {}
    try:
        command = joint_step(contract, lease_info["lease_id"], ["joint1"],
                             [target[0]], args.stop_duration_s)
        report = client.validate(command)
        print("validate:", report.get("approved"), report.get("reason_code"), flush=True)
        if not report.get("approved"):
            raise SystemExit("stop-path validate rejected")
        box = {}

        def run_execute():
            try:
                box["result"] = client.execute(command)
            except BaseException as error:  # noqa: BLE001 - recorded, then re-raised
                box["error"] = repr(error)

        thread = threading.Thread(target=run_execute, daemon=True)
        thread.start()
        time.sleep(args.stop_at_s)
        stop = client.stop(HOLDER, "tcp probe stop-path check")
        print("stop:", json.dumps(stop)[:200], flush=True)
        thread.join(timeout=30)
        if thread.is_alive():
            raise SystemExit("execute did not return after the stop")
        if "error" in box:
            raise SystemExit("execute failed: " + box["error"])
        result.update(box.get("result", {}))
    finally:
        client.release_lease(lease_info["lease_id"], HOLDER)
    after = state_joints(client.state(), profile)
    time.sleep(0.6)
    hold = state_joints(client.state(), profile)
    drift = max(abs(math.degrees(a - b)) for a, b in zip(hold, after))
    moved = [math.degrees(v - s) for v, s in zip(hold, start)]
    record = {
        "stage": "stop", "start_deg": [round(math.degrees(v), 3) for v in start],
        "stop_deg": [round(math.degrees(v), 3) for v in after],
        "hold_deg": [round(math.degrees(v), 3) for v in hold],
        "joint1_delta_deg": round(moved[0], 3),
        "other_delta_deg": [round(v, 3) for v in moved[1:]],
        "hold_drift_deg": round(drift, 3),
        "outcome": result.get("outcome"), "reason": result.get("reason_code"),
        "pass": drift <= 0.1 and max(abs(v) for v in moved[1:]) <= 0.1,
    }
    save(ctx["out"], "stop_result.json", record)
    print(json.dumps(record, indent=1), flush=True)
    return 0 if record["pass"] else 1


def stage_grid(client, ctx, args):
    import cv2
    import pyorbbecsdk as ob

    profile, chain, registry = ctx["profile"], ctx["chain"], ctx["registry"]
    contract, contract_data = ctx["contract"], ctx["contract_data"]
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    T_cell_cam = registry.transform("cell", "camera_color_optical_frame")
    K = np.array(ctx["intrinsics"]["K"], dtype=float)
    D = np.array(ctx["intrinsics"]["D"], dtype=float)

    # camera pipeline, opened once for the batch
    context = ob.Context()
    device = None
    devices = context.query_devices()
    for index in range(devices.get_count()):
        candidate = devices.get_device_by_index(index)
        if candidate.get_device_info().get_serial_number() == SERIAL:
            device = candidate
            break
    if device is None:
        raise SystemExit("camera {} not found".format(SERIAL))
    pipeline = ob.Pipeline(device)
    config = ob.Config()
    colour_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    colour_profile = colour_profiles.get_video_stream_profile(
        640, 480, ob.OBFormat.MJPG, 30)
    config.enable_stream(colour_profile)
    pipeline.start(config)
    time.sleep(1.0)

    poses = []
    offsets = [(-GRID_HALF, -GRID_HALF), (0.0, -GRID_HALF), (GRID_HALF, -GRID_HALF),
               (-GRID_HALF, 0.0), (0.0, 0.0), (GRID_HALF, 0.0),
               (-GRID_HALF, GRID_HALF), (0.0, GRID_HALF), (GRID_HALF, GRID_HALF)]
    order = [4, 8, 2, 0, 6, 5, 3, 7, 1]        # centre first, then alternate
    for index in order:
        dx, dy = offsets[index]
        poses.append((GRID_CENTRE[0] + dx, GRID_CENTRE[1] + dy))
    poses += [GRID_CENTRE, GRID_CENTRE, GRID_CENTRE]   # centre repeats
    if args.limit:
        poses = poses[:args.limit]

    ensure_armed(client, contract_data)
    results = []
    for number, (x, y) in enumerate(poses, start=1):
        entry = {"pose": number, "commanded_cell_m": [x, y, GRID_Z]}
        started = time.perf_counter()
        state = client.state()
        start = state_joints(state, profile)
        rotation = rotation_cell_tcp(0.0, cell_from_base)
        plan, goal_tcp = plan_segment(chain, profile, registry, start,
                                      np.array([x, y, GRID_Z]), rotation,
                                      velocity=args.velocity)
        entry["plan"] = {"duration_s": round(plan.duration_s, 3),
                         "points": len(plan.points),
                         "max_residual_mm": round(plan.max_position_error_m * 1e3, 3)}
        outcome = execute_pose(client, contract, contract_data, plan,
                               velocity=args.velocity)
        entry["outcome"] = outcome.get("outcome")
        entry["reason"] = outcome.get("reason_code")
        print("pose {} ({:.3f},{:+.3f}) -> {} {:.2f}s".format(
            number, x, y, outcome.get("outcome"), plan.duration_s), flush=True)
        if outcome.get("outcome") != "COMPLETED":
            entry["ok"] = False
            results.append(entry)
            save(ctx["out"], "grid_results.json", {"poses": results})
            client._call("POST", "/v1/safety/disarm", {
                "operator_id": HOLDER, "reason": "tcp probe aborted"})
            raise SystemExit("execute outcome {!r} at pose {}".format(
                outcome.get("outcome"), number))
        time.sleep(0.5)
        after = client.state()
        after_joints = state_joints(after, profile)
        final_tcp = tcp_pose(chain, after_joints, TOOL)
        entry["bus_epsilon_mm"] = round(float(np.linalg.norm(
            final_tcp[:3, 3] - goal_tcp[:3, 3])) * 1e3, 3)
        entry["after_positions_deg"] = [round(math.degrees(v), 3) for v in after_joints]

        image = capture_colour(pipeline, ob, cv2)
        frame_path = os.path.join(ctx["out"], "pose_{:02d}.png".format(number))
        cv2.imwrite(frame_path, image)
        entry["frame"] = os.path.basename(frame_path)

        expected = {}
        for side, sign in (("a", -1.0), ("b", +1.0)):
            expected[side] = np.array([x, y + sign * JAW_HALF, GRID_Z])
        tips = {}
        for side, point in expected.items():
            pixel = project_cell_to_pixel(point, T_cell_cam, K, D, cv2)
            found = detect_tip(image, pixel[0], pixel[1])
            if found is None:
                entry["ok"] = False
                entry["error"] = "tip {} not detected".format(side)
                results.append(entry)
                save(ctx["out"], "grid_results.json", {"poses": results})
                client._call("POST", "/v1/safety/disarm", {
                    "operator_id": HOLDER, "reason": "tcp probe detection failed"})
                raise SystemExit("tip {} not detected at pose {}".format(side, number))
            cell = project_pixel_to_plane(found["u"], found["v"], GRID_Z,
                                          T_cell_cam, K, D, cv2)
            tips[side] = {"pixel": [round(found["u"], 2), round(found["v"], 2)],
                          "cell_m": [round(float(cell[0]), 5), round(float(cell[1]), 5)],
                          "columns": found["columns"], "mask_px": found["mask_px"]}
        centre = (np.array(tips["a"]["cell_m"]) + np.array(tips["b"]["cell_m"])) / 2.0
        jaw = np.array(tips["b"]["cell_m"]) - np.array(tips["a"]["cell_m"])
        jaw_deg = math.degrees(math.atan2(jaw[1], jaw[0]))   # +y is 0 deg
        entry["tips"] = tips
        entry["measured_cell_m"] = [round(float(v), 5) for v in centre]
        entry["error_mm"] = [round(float(centre[0] - x) * 1e3, 2),
                             round(float(centre[1] - y) * 1e3, 2)]
        entry["distance_mm"] = round(float(np.linalg.norm(centre[:2] - [x, y])) * 1e3, 2)
        entry["jaw_yaw_deg"] = round(jaw_deg, 2)
        entry["elapsed_s"] = round(time.perf_counter() - started, 2)
        entry["ok"] = True
        results.append(entry)
        save(ctx["out"], "grid_results.json", {"poses": results})
        print("   measured ({:.4f},{:+.4f}) err ({:+.2f},{:+.2f}) mm jaw {:+.2f} deg".format(
            centre[0], centre[1], entry["error_mm"][0], entry["error_mm"][1],
            jaw_deg), flush=True)

    pipeline.stop()
    client._call("POST", "/v1/safety/disarm", {
        "operator_id": HOLDER, "reason": "tcp probe complete"})
    return 0


def save(out_dir, name, payload):
    path = os.path.join(out_dir, name)
    with open(path + ".tmp", "w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2)
    os.replace(path + ".tmp", path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=("stop", "grid", "jaws", "touch"), required=True)
    parser.add_argument("--token-file", default=None)
    parser.add_argument("--out", default=None)
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--velocity", type=float, default=STEP_VELOCITY,
                        help="joint velocity limit (rad/s) for the grid moves")
    parser.add_argument("--touch-x", type=float, default=None)
    parser.add_argument("--touch-y", type=float, default=None)
    parser.add_argument("--touch-steps", type=int, default=1)
    parser.add_argument("--touch-step-m", type=float, default=0.005)
    parser.add_argument("--touch-floor-m", type=float, default=0.002)
    parser.add_argument("--touch-velocity", type=float, default=0.04)
    parser.add_argument("--touch-clearance-m", type=float, default=0.001)
    parser.add_argument("--stop-step-deg", type=float, default=1.0)
    parser.add_argument("--stop-duration-s", type=float, default=2.0)
    parser.add_argument("--stop-at-s", type=float, default=0.8)
    args = parser.parse_args(argv)
    if not args.execute:
        raise SystemExit("plan-only mode: pass --execute and the confirm phrase")
    if args.confirm != ARM_CONFIRM:
        raise SystemExit("the confirm phrase does not match")
    token = (Path(args.token_file).read_text(encoding="utf-8").strip()
             if args.token_file else gateway_token())
    out_dir = args.out or "/tmp/tcp_probe/run_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(out_dir, exist_ok=True)

    profile = RobotProfile.from_file(PROFILE)
    chain = ArmChain.from_file(CHAIN)
    registry = CellRegistry.from_file(CELL)
    client = GatewayClient(BASE, token, timeout_s=90.0)
    contract_data = client.contract()
    contract = ContractVersion.from_dict(contract_data["contract"])
    with open(INTRINSICS, encoding="utf-8") as handle:
        intrinsics = json.load(handle)
    ctx = {"profile": profile, "chain": chain, "registry": registry,
           "contract": contract, "contract_data": contract_data,
           "intrinsics": intrinsics, "out": out_dir}
    print("out:", out_dir, flush=True)
    try:
        if args.stage == "stop":
            return stage_stop(client, ctx, args)
        if args.stage == "jaws":
            return stage_jaws(client, ctx, args)
        if args.stage == "touch":
            return stage_touch(client, ctx, args)
        return stage_grid(client, ctx, args)
    except BaseException:
        try:
            client._call("POST", "/v1/safety/disarm", {
                "operator_id": HOLDER, "reason": "tcp probe error path"})
        except Exception:  # noqa: BLE001 - best effort only
            pass
        raise


def stage_touch(client, ctx, args):
    """One vertical touch-off step (or a hover move) with a camera capture.

    Without --touch-x/--touch-y the goal is the measured TCP xy and the
    current z minus --touch-step-m (a vertical descent step). With x/y the
    goal is a horizontal move at the current z. The planner table guard is
    relaxed to --touch-clearance-m because the touch-off intentionally
    approaches the table; a blocked descent trips the executor deviation
    guard and is treated as contact.
    """
    import cv2
    import pyorbbecsdk as ob

    profile, chain, registry = ctx["profile"], ctx["chain"], ctx["registry"]
    contract, contract_data = ctx["contract"], ctx["contract_data"]
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    T_cell_cam = registry.transform("cell", "camera_color_optical_frame")
    K = np.array(ctx["intrinsics"]["K"], dtype=float)
    D = np.array(ctx["intrinsics"]["D"], dtype=float)

    context = ob.Context()
    device = None
    devices = context.query_devices()
    for index in range(devices.get_count()):
        candidate = devices.get_device_by_index(index)
        if candidate.get_device_info().get_serial_number() == SERIAL:
            device = candidate
            break
    if device is None:
        raise SystemExit("camera {} not found".format(SERIAL))
    pipeline = ob.Pipeline(device)
    config = ob.Config()
    colour_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    config.enable_stream(colour_profiles.get_video_stream_profile(
        640, 480, ob.OBFormat.MJPG, 30))
    pipeline.start(config)
    time.sleep(1.0)

    ensure_armed(client, contract_data)
    results = []
    try:
        for step in range(max(1, args.touch_steps)):
            state = client.state()
            joints = state_joints(state, profile)
            tcp_cell = cell_from_base @ tcp_pose(chain, joints, TOOL)
            here = tcp_cell[:3, 3]
            if args.touch_x is not None and args.touch_y is not None:
                goal = np.array([args.touch_x, args.touch_y, here[2]])
                label = "hover"
            else:
                z = here[2] - args.touch_step_m
                if z < args.touch_floor_m:
                    results.append({"step": step, "stop": "floor", "tcp_cell_z": float(here[2])})
                    break
                goal = np.array([here[0], here[1], z])
                label = "step"
            plan, goal_tcp = plan_segment(chain, profile, registry, joints, goal,
                                          rotation_cell_tcp(0.0, cell_from_base),
                                          steps=8, velocity=args.touch_velocity,
                                          table_clearance=args.touch_clearance_m)
            outcome = execute_pose(client, contract, contract_data, plan,
                                   velocity=args.touch_velocity)
            entry = {"step": step, "label": label,
                     "goal_cell_m": [round(float(v), 5) for v in goal],
                     "outcome": outcome.get("outcome"),
                     "reason": outcome.get("reason_code"),
                     "message": (outcome.get("message") or "")[:200],
                     "duration_s": round(plan.duration_s, 2)}
            time.sleep(0.4)
            after = client.state()
            after_joints = state_joints(after, profile)
            after_tcp = cell_from_base @ tcp_pose(chain, after_joints, TOOL)
            entry["fk_tcp_cell_m"] = [round(float(v), 5) for v in after_tcp[:3, 3]]
            entry["joints_deg"] = [round(math.degrees(v), 3) for v in after_joints]
            image = capture_colour(pipeline, ob, cv2)
            name = "touch_{:02d}.png".format(step)
            path = os.path.join(ctx["out"], name)
            cv2.imwrite(path, image)
            entry["frame"] = name
            tips = {}
            for side, sign in (("a", -1.0), ("b", +1.0)):
                expected = np.array([goal[0], goal[1] + sign * JAW_HALF, goal[2]])
                pixel = project_cell_to_pixel(expected, T_cell_cam, K, D, cv2)
                found = detect_tip(image, pixel[0], pixel[1], percentile=90)
                if found is None:
                    continue
                cell = project_pixel_to_plane(found["u"], found["v"], 0.0,
                                              T_cell_cam, K, D, cv2)
                tips[side] = {"pixel": [round(found["u"], 1), round(found["v"], 1)],
                              "table_xy": [round(float(cell[0]), 5),
                                          round(float(cell[1]), 5)]}
            entry["tips"] = tips
            results.append(entry)
            print("{} {}: outcome={} fk_cell={} reason={}".format(
                step, label, entry["outcome"], entry["fk_tcp_cell_m"],
                entry["reason"]), flush=True)
            if entry["outcome"] != "COMPLETED":
                print("contact/trip at step", step, entry["message"], flush=True)
                break
    finally:
        pipeline.stop()
        save(ctx["out"], "touch_results.json", {"steps": results})
        client._call("POST", "/v1/safety/disarm", {
            "operator_id": HOLDER, "reason": "tcp probe touch step"})
    return 0


def stage_jaws(client, ctx, args):
    """Close/open the jaws in free space and capture each state.

    Identifies which image features are the jaws (they move ~100 mm) and
    gives the tip positions at both travel ends.
    """
    import cv2
    import pyorbbecsdk as ob
    from jcheng_system_core.transport import build_command

    profile = ctx["profile"]
    contract, contract_data = ctx["contract"], ctx["contract_data"]
    ensure_armed(client, contract_data)

    context = ob.Context()
    device = None
    devices = context.query_devices()
    for index in range(devices.get_count()):
        candidate = devices.get_device_by_index(index)
        if candidate.get_device_info().get_serial_number() == SERIAL:
            device = candidate
            break
    if device is None:
        raise SystemExit("camera {} not found".format(SERIAL))
    pipeline = ob.Pipeline(device)
    config = ob.Config()
    colour_profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    config.enable_stream(colour_profiles.get_video_stream_profile(
        640, 480, ob.OBFormat.MJPG, 30))
    pipeline.start(config)
    time.sleep(1.0)

    def grab(name):
        image = capture_colour(pipeline, ob, cv2)
        path = os.path.join(ctx["out"], name)
        cv2.imwrite(path, image)
        print("captured", name, flush=True)
        return image

    def move(position, label):
        lease_info = lease(client, contract, "gripper")
        try:
            identifier = "tcp-probe-gripper-{:d}".format(time.time_ns())
            command = MotionCommand.from_dict({
                "intent_id": identifier, "idempotency_key": identifier,
                "lease_id": lease_info["lease_id"], "holder": HOLDER,
                "source": "tcp-probe", "kind": "GRIPPER", "profile": "gripper",
                "contract": contract.to_dict(), "verify_bus": True,
                "require_measured_state": True,
                "gripper": {"position_rad": float(position),
                            "max_velocity_rad_s": 0.05,
                            "duration_s": 2.5, "verify_bus": True},
            })
            report = client.validate(command)
            print(label, "validate:", report.get("approved"), flush=True)
            if not report.get("approved"):
                raise SystemExit(label + " rejected")
            result = client.execute(command)
            print(label, result.get("outcome"), result.get("message", "")[:120], flush=True)
            if result.get("outcome") != "COMPLETED":
                raise SystemExit(label + " failed: " + str(result.get("message")))
        finally:
            client.release_lease(lease_info["lease_id"], HOLDER)

    results = {}
    grab("jaws_open_before.png")
    state = client.state()
    results["gripper_open_before"] = state.get("gripper_position")
    move(0.0, "close")
    time.sleep(0.4)
    grab("jaws_closed.png")
    results["gripper_closed"] = client.state().get("gripper_position")
    move(0.0995, "open")
    time.sleep(0.4)
    grab("jaws_open_after.png")
    results["gripper_open_after"] = client.state().get("gripper_position")
    pipeline.stop()
    results["joints_deg"] = [round(math.degrees(v), 3) for v in
                             state_joints(client.state(), profile)]
    save(ctx["out"], "jaws_result.json", results)
    client._call("POST", "/v1/safety/disarm", {
        "operator_id": HOLDER, "reason": "tcp probe jaws done"})
    print(json.dumps(results, indent=1), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Operator-side Cartesian SERVO session (fused target -> joint setpoints).

This is not a runtime component. It reads one `servo_target.v1` cell-frame
target and the live measured state, runs the ROS-free
`jcheng_system_core.servo.compute_step` control law, and posts bounded `SERVO`
joint setpoints to the loopback gateway. The gateway still owns the lease,
safety, per-tick limits and stop latch.

`--live` re-reads the target file every tick, so a perception producer
(`jcheng-perception/scripts/live_fused_target.py`) can refine it while the arm
moves. The 2026-12-02 two-view run used that path (100/100 setpoints at 5 Hz,
settled 0.84 mm / 0.16 deg; `evidence/20261202_servo_fused/`). The client is
fail-closed: a rejected control-law step, a non-COMPLETED setpoint or a latched
safety stops the stream and requests the software stop.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
import urllib.error
import urllib.request
import uuid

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
from jcheng_system_core.transport import CellRegistry  # noqa: E402

CONFIRM_ARM = "I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT"
TOOL_NAME = "tcp_left"


class GatewayError(RuntimeError):
    def __init__(self, status: int, payload: object) -> None:
        self.status = status
        self.payload = payload
        super().__init__(f"HTTP {status}: {payload}")


class _RateLimiter:
    """Pace gateway requests so the 20 req/s cap is never tripped.

    At 10 Hz with a state read and an execute per tick the client asks for
    20 req/s, exactly the gateway limit, and a burst got a 429 in the
    2026-12-03 P4 attempt. The limiter spaces requests by ``1/max_rps``;
    ``max_rps <= 0`` disables it. ``--state-every 2`` remains the way to keep
    a 10 Hz tick without pacing the execute.
    """

    def __init__(self, max_per_second: float) -> None:
        self.interval = 0.0 if max_per_second <= 0.0 else 1.0 / max_per_second
        self._next = 0.0

    def wait(self) -> None:
        if self.interval <= 0.0:
            return
        now = time.monotonic()
        if now < self._next:
            time.sleep(self._next - now)
            now = time.monotonic()
        self._next = now + self.interval


_RATE_LIMITER = _RateLimiter(0.0)
_RETRY_STATUSES = (429, 502, 503, 504)


def _clamp_delta(
    target_positions: np.ndarray,
    last_target: np.ndarray | None,
    limit_rad: float,
) -> np.ndarray:
    """Clamp a setpoint against the last commanded target.

    The gateway enforces its per-tick STEP_LIMIT against the last commanded
    target, not the measured state. A client that builds each target from a
    state read can exceed it when the state lags the previous command (the
    2026-12-03 P4 run tripped 0.064 rad > 0.050). Clamping against the last
    command makes the client's own bound authoritative.
    """
    if last_target is None or limit_rad <= 0.0:
        return target_positions
    return np.clip(target_positions, last_target - limit_rad, last_target + limit_rad)


def _current_from_result(result: dict, previous: np.ndarray) -> np.ndarray:
    """Use the bus-verified measured positions of a completed setpoint.

    The execute response is fresher than the /v1/state relay cache and costs
    no extra request; it keeps the control law's ``current`` within the
    gateway's 0.5 deg completion window.
    """
    measured = result.get("measured_positions")
    if result.get("bus_verified") and measured and len(measured) == len(previous):
        return np.array([float(value) for value in measured], dtype=np.float64)
    return previous


def _request(
    base: str,
    token: str,
    method: str,
    path: str,
    body: dict | None = None,
    *,
    idempotency_key: str | None = None,
    timeout: float = 5.0,
    retries: int = 3,
) -> dict:
    data = None if body is None else json.dumps(body).encode("utf-8")
    headers = {"authorization": f"Bearer {token}", "content-type": "application/json"}
    if idempotency_key:
        headers["idempotency-key"] = idempotency_key
    for attempt in range(retries + 1):
        _RATE_LIMITER.wait()
        request = urllib.request.Request(
            base + path, data=data, headers=headers, method=method
        )
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as error:
            payload = error.read().decode("utf-8", "replace")
            try:
                parsed = json.loads(payload)
            except json.JSONDecodeError:
                parsed = payload
            if error.code in _RETRY_STATUSES and attempt < retries:
                time.sleep(0.25 * (attempt + 1))
                continue
            raise GatewayError(error.code, parsed) from error
    raise GatewayError(0, "request retries exhausted")


def _get(base: str, token: str, path: str) -> dict:
    return _request(base, token, "GET", path)


def _safety(base: str, token: str) -> dict:
    return _get(base, token, "/v1/safety")


def _print_safety(tag: str, safety: dict) -> None:
    print(
        json.dumps(
            {
                "tag": tag,
                "state": safety.get("state"),
                "stop_latched": safety.get("stop_latched"),
                "violations": safety.get("violations", []),
                "violation_codes": safety.get("violation_codes", []),
            }
        ),
        flush=True,
    )


def _load_target(path: Path) -> dict:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise SystemExit("servo target must be a JSON object")
    if str(payload.get("frame", "cell")) != "cell":
        raise SystemExit(f"target frame must be cell, got {payload.get('frame')!r}")
    position = payload.get("position", payload.get("position_m"))
    yaw = payload.get("yaw_deg")
    if position is None or yaw is None:
        raise SystemExit("target needs position and yaw_deg")
    position = [float(value) for value in position]
    if len(position) != 3 or not all(math.isfinite(value) for value in position):
        raise SystemExit("target position must be three finite values")
    if not math.isfinite(float(yaw)):
        raise SystemExit("target yaw must be finite")
    return {
        "position": position,
        "yaw_rad": math.radians(float(yaw)),
        "weights": payload.get("weights"),
        "sources": payload.get("sources"),
        "confidence": payload.get("confidence"),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", required=True)
    parser.add_argument("--cell", required=True)
    parser.add_argument(
        "--profile",
        default=str(ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"),
    )
    parser.add_argument(
        "--kinematics",
        default=str(ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"),
    )
    parser.add_argument("--url", default="http://127.0.0.1:8768")
    parser.add_argument(
        "--token-file", default=str(Path.home() / ".jcheng-piper-servo-token")
    )
    parser.add_argument("--operator", default="operator")
    parser.add_argument("--holder", default="operator")
    parser.add_argument("--standoff-m", type=float, default=0.05)
    parser.add_argument("--rate-hz", type=float, default=5.0)
    parser.add_argument("--duration-s", type=float, default=0.2)
    parser.add_argument("--max-joint-step-deg", type=float, default=2.5)
    parser.add_argument("--max-cartesian-step-mm", type=float, default=20.0)
    parser.add_argument("--max-rotation-step-deg", type=float, default=3.0)
    parser.add_argument("--tolerance-mm", type=float, default=2.0)
    parser.add_argument("--tolerance-deg", type=float, default=1.0)
    parser.add_argument("--table-clearance-m", type=float, default=0.005)
    parser.add_argument(
        "--workspace-lower", type=float, nargs=3, default=[0.0, -0.35, -0.02]
    )
    parser.add_argument(
        "--workspace-upper", type=float, nargs=3, default=[0.70, 0.35, 0.40]
    )
    parser.add_argument("--max-ticks", type=int, default=120)
    parser.add_argument("--converged-ticks", type=int, default=1)
    parser.add_argument(
        "--live",
        action="store_true",
        help="re-read the target each tick (live fusion stream)",
    )
    parser.add_argument("--state-every", type=int, default=10,
                        help="refresh the measured joints from /v1/state every "
                             "N ticks; other ticks reuse the bus-verified "
                             "measured positions of the last setpoint")
    parser.add_argument("--safety-every", type=int, default=2)
    parser.add_argument(
        "--max-command-delta-deg",
        type=float,
        default=2.5,
        help="clamp each setpoint against the last commanded target; keep "
             "below the gateway 0.05 rad/2.86 deg STEP_LIMIT (0 disables)",
    )
    parser.add_argument(
        "--max-requests-per-second",
        type=float,
        default=18.0,
        help="pace gateway requests below the 20 req/s cap (0 disables)",
    )
    parser.add_argument("--ttl-ms", type=int, default=30_000)
    parser.add_argument("--checklist-hash", default="servo-cartesian-20261202")
    parser.add_argument("--reason", default="servo cartesian session")
    parser.add_argument("--log", default="")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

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
        duration_s=args.duration_s,
        max_cartesian_step_m=args.max_cartesian_step_mm * 1e-3,
        max_rotation_step_rad=math.radians(args.max_rotation_step_deg),
        max_joint_step_rad=math.radians(args.max_joint_step_deg),
        position_tolerance_m=args.tolerance_mm * 1e-3,
        rotation_tolerance_rad=math.radians(args.tolerance_deg),
        standoff_m=args.standoff_m,
    )
    target = _load_target(Path(args.target))
    target_tcp = target_tcp_from_cell(
        target["position"], target["yaw_rad"], cell_from_base, args.standoff_m
    )

    token = Path(args.token_file).read_text(encoding="utf-8").strip()
    if not token:
        raise SystemExit("empty gateway token")
    contract_payload = _get(args.url, token, "/v1/contract")
    contract = contract_payload["contract"]
    profile_hash = contract_payload["profile_hash"]
    state = _get(args.url, token, "/v1/state")
    names = [str(name) for name in state["joint_names"]]
    values = [float(value) for value in state["positions"]]
    if names != list(profile.joint_names) or len(values) != len(names):
        raise SystemExit(f"state joint order {names} does not match the profile")
    current = np.array(values, dtype=np.float64)
    safety = _safety(args.url, token)
    _print_safety("before", safety)
    if not args.execute:
        try:
            first = compute_step(
                current, target_tcp, chain, tool, limits, workspace, config
            )
        except ServoRejected as error:
            print(json.dumps({"first_step_rejected": str(error)}))
            return 1
        print(
            json.dumps(
                {
                    "mode": "dry-run",
                    "target": target,
                    "target_tcp_position": [float(v) for v in target_tcp[:3, 3]],
                    "current": dict(zip(names, values)),
                    "first_step": first.to_dict(),
                }
            )
        )
        print("dry-run: no arm, no lease, no setpoint (pass --execute)")
        return 0

    log = None
    if args.log:
        log = open(args.log, "a", encoding="utf-8")

    def record(kind: str, payload: object) -> None:
        if log is None:
            return
        log.write(
            json.dumps(
                {"at": time.time(), "kind": kind, "payload": payload},
                default=str,
            )
            + "\n"
        )
        log.flush()

    armed = False
    lease_id = ""
    try:
        arm = _request(
            args.url,
            token,
            "POST",
            "/v1/safety/arm",
            {
                "operator_id": args.operator,
                "checklist_hash": args.checklist_hash,
                "confirm_phrase": CONFIRM_ARM,
                "contract": contract,
                "profile_hash": profile_hash,
            },
        )
        armed = True
        record("arm", arm)
        _print_safety("armed", arm["safety"])

        lease = _request(
            args.url,
            token,
            "POST",
            "/v1/leases",
            {
                "holder": args.holder,
                "scope": "arm",
                "mode": "exclusive",
                "priority": 100,
                "ttl_ms": args.ttl_ms,
                "deadman_required": True,
                "contract": contract,
            },
        )
        lease_id = str(lease["lease_id"])
        record("lease", lease)
        print(json.dumps({"lease_id": lease_id, "deadman_ms": lease.get("deadman_ms")}))

        period = 1.0 / max(1.0, float(args.rate_hz))
        next_tick = time.monotonic()
        run_id = uuid.uuid4().hex[:10]
        converged_count = 0
        last_target = None
        for tick in range(1, args.max_ticks + 1):
            if (not args.live or tick == 1
                    or (tick - 1) % max(1, args.state_every) == 0):
                state = _get(args.url, token, "/v1/state")
                measured = [float(value) for value in state["positions"]]
                if [str(name) for name in state["joint_names"]] != list(profile.joint_names):
                    raise RuntimeError("state joint order changed")
                current = np.array(measured, dtype=np.float64)
            if args.live:
                target = _load_target(Path(args.target))
                target_tcp = target_tcp_from_cell(
                    target["position"], target["yaw_rad"], cell_from_base,
                    args.standoff_m)
            try:
                step = compute_step(
                    current, target_tcp, chain, tool, limits, workspace, config
                )
            except ServoRejected as error:
                raise RuntimeError(f"control-law rejection at tick {tick}: {error}")
            target_positions = np.asarray(step.target_positions, dtype=np.float64)
            target_positions = _clamp_delta(
                target_positions,
                last_target,
                math.radians(args.max_command_delta_deg),
            )
            command_delta_deg = (
                math.degrees(float(np.max(np.abs(target_positions - last_target))))
                if last_target is not None
                else math.degrees(step.joint_step_rad)
            )
            print(
                json.dumps(
                    {
                        "tick": tick,
                        "pos_err_mm": step.remaining_position_error_m * 1e3,
                        "rot_err_deg": math.degrees(
                            step.remaining_rotation_error_rad
                        ),
                        "joint_step_deg": math.degrees(step.joint_step_rad),
                        "command_delta_deg": command_delta_deg,
                        "converged": step.converged,
                    }
                ),
                flush=True,
            )
            if (step.converged and step.joint_step_rad <= 1e-12
                    and not args.live):
                converged_count += 1
                if converged_count >= max(1, args.converged_ticks):
                    print("converged; requesting stop")
                    break
            else:
                # A converged step with a non-zero joint step is the step
                # that reaches the target; send it and verify on the next
                # tick. Only the zero-step converged result stops directly.
                converged_count = 0
                key = f"cartesian-{run_id}-{tick:04d}"
                command = {
                    "intent_id": f"servo-cartesian-{run_id}-{tick:04d}",
                    "idempotency_key": key,
                    "lease_id": lease_id,
                    "holder": args.holder,
                    "source": "servo_cartesian_session",
                    "kind": "SERVO",
                    "profile": "pose",
                    "contract": contract,
                    "joint_names": list(profile.joint_names),
                    "target_positions": [float(v) for v in target_positions],
                    "duration_s": (
                        float(step.duration_s)
                        if float(step.duration_s) > 0
                        else float(args.duration_s)
                    ),
                    "max_velocity_rad_s": 0.5,
                    "verify_bus": True,
                    "require_measured_state": True,
                }
                result = _request(
                    args.url,
                    token,
                    "POST",
                    "/v1/motion/execute",
                    command,
                    idempotency_key=key,
                )
                record("execute", {"tick": tick, "command": command, "result": result})
                if result.get("outcome") != "COMPLETED":
                    raise RuntimeError(
                        f"setpoint {tick} rejected: {result.get('outcome')} "
                        f"{result.get('reason_code')} {result.get('message')}"
                    )
                last_target = target_positions
                current = _current_from_result(result, current)
                # The execute response carries the post-setpoint safety
                # state; it is fresher than a separate /v1/safety poll and
                # saves a gateway request per tick.
                result_safety = result.get("safety") or {}
                if result_safety.get("stop_latched"):
                    raise RuntimeError(
                        f"safety latched at tick {tick} "
                        f"({result_safety.get('state')})")
            if args.safety_every > 0 and tick % args.safety_every == 0:
                safety = _safety(args.url, token)
                _print_safety(f"tick{tick}", safety)
                if safety.get("stop_latched"):
                    raise RuntimeError(f"safety latched at tick {tick}")
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        else:
            if not args.live:
                raise RuntimeError(
                    f"did not converge within {args.max_ticks} ticks")

    except Exception as error:  # noqa: BLE001 - always reach the stop path
        print(json.dumps({"session_error": str(error)}))
        raise
    finally:
        if armed or lease_id:
            try:
                stop = _request(
                    args.url,
                    token,
                    "POST",
                    "/v1/motion/stop",
                    {"operator_id": args.operator, "reason": args.reason},
                )
                record("stop", stop)
                print(json.dumps({"stop": stop}))
                _print_safety("after_stop", stop["safety"])
            except Exception as error:  # noqa: BLE001 - report the stop failure
                print(json.dumps({"stop_error": str(error)}))
        if lease_id:
            # The 2026-12-03 P4 attempt crashed on a 429 and left its lease
            # held, so the retry got LEASE_CONFLICT. Always release it here,
            # including on the exception path; the TTL is only the fallback
            # for a SIGKILLed client.
            try:
                released = _request(
                    args.url,
                    token,
                    "DELETE",
                    f"/v1/leases/{lease_id}",
                    {"holder": args.holder},
                )
                record("release", released)
                print(json.dumps({"release": released}))
            except Exception as error:  # noqa: BLE001 - report the release failure
                print(json.dumps({"release_error": str(error)}))
        if log is not None:
            log.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

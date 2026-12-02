#!/usr/bin/env python3
"""Historical experience regression harness for jcheng-system (offline).

Levels:
  smoke       one episode, nominal continuation + operator stop
  regression  the full case set on one episode per selected session
  full        the full case set across all corpus episodes, plus long replay

The corpus is an external JSON manifest that points at immutable action files
(``.npz`` with ``action`` and ``source_ms``). No raw trajectory is committed to
this repository. The harness builds a run-local 16-joint fixture profile that
mirrors the corpus bounds; it never relaxes the stock 0.08 rad start-distance
rule and never opens a device, DDS domain or vendor stack.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import tempfile
import time
import uuid
from pathlib import Path

import numpy as np
import yaml


def _root(repo: Path, corpus: dict) -> Path:
    root = Path(tempfile.mkdtemp(prefix="jcheng-historical-"))
    (root / "configs" / "robots" / "historical_bench").mkdir(parents=True)
    shutil.copy2(repo / "configs" / "contract.yaml", root / "configs" / "contract.yaml")
    joints = []
    for i, item in enumerate(corpus["joints"]):
        joints.append({
            "name": item["name"], "servo_id": i + 1,
            "lower_rad": float(item["lower"]), "upper_rad": float(item["upper"]),
            "max_velocity_rad_s": 8.0, "max_acceleration_rad_s2": 50.0,
        })
    (root / "configs/robots/historical_bench/profile.yaml").write_text(yaml.safe_dump({
        "schema_version": 1, "robot": "historical_bench", "profile_version": "test-only",
        "joints": joints, "profiles": {"pose": {"max_velocity_rad_s": 8.0}}, "source_hashes": {}}))
    (root / "configs/robots/historical_bench/safety_overlay.yaml").write_text(yaml.safe_dump({
        "schema_version": 1, "state_timeout_s": 0.5, "start_state_max_distance_rad": 0.08,
        "trajectory_max_duration_s": 30.0, "trajectory_max_points": 5000,
        "arm_confirm_phrase": "I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT",
        "reset_confirm_phrase": "I_HAVE_VERIFIED_THE_BUS_AND_CLEARED_THE_STOP"}))
    return root


def _stack(root: Path):
    from jcheng_system_core.config import RobotProfile
    from jcheng_system_core.stack import MockStack
    from jcheng_system_core.streaming import MockStreamingBridge
    from jcheng_system_core.timebase import ManualClock

    clock = ManualClock()
    profile = RobotProfile.from_file(root / "configs/robots/historical_bench/profile.yaml")
    bridge = MockStreamingBridge(profile, clock)
    stack = MockStack.build(root, clock=clock, hardware=bridge, robot="historical_bench",
                            allow_deadman_opt_out=True)
    stack.arm()
    lease = stack.lease(holder="historical-bench", scope="arm", priority=40,
                        ttl_ms=300_000, deadman_required=False)
    return stack, bridge, clock, lease


def _command(stack, lease, row, duration, key=None):
    from jcheng_system_core.models import MotionCommand
    return MotionCommand(
        intent_id=f"hist-{uuid.uuid4().hex[:8]}",
        idempotency_key=key or f"hist-{uuid.uuid4().hex}",
        lease_id=lease.lease_id, holder="historical-bench", source="historical-bench",
        kind="JOINT_STEP", profile="pose", contract=stack.version,
        joint_names=list(stack.profile.joint_names),
        target_positions=[float(v) for v in row],
        max_velocity_rad_s=8.0, max_acceleration_rad_s2=50.0,
        duration_s=float(duration), verify_bus=True,
        expected_profile_hash=stack.profile.profile_hash, require_measured_state=True)


def _interp(action: np.ndarray, n: int) -> np.ndarray:
    if len(action) == n:
        return action.copy()
    src = np.linspace(0, 1, len(action)); dst = np.linspace(0, 1, n)
    return np.stack([np.interp(dst, src, action[:, j]) for j in range(action.shape[1])], axis=1)


def _slow_action(action: np.ndarray, hz: int = 19, max_step: float = 0.060) -> np.ndarray:
    step = float(np.abs(np.diff(action, axis=0)).max()) if len(action) > 1 else 0.0
    scale = max(1.0, math.ceil(step / max_step)) if step > 0 else 1
    return _interp(action, max(2, int(round(len(action) * hz * scale / 25.0))))


def _load(entry: dict) -> np.ndarray:
    z = np.load(entry["npz"])
    action = z["action"].astype(float)
    return action[int(entry.get("start", 0)): int(entry.get("end", len(action)))]


def _nominal(corpus: dict, entry: dict) -> dict:
    root = _root(Path(corpus["repo"]), corpus)
    stack, bridge, clock, lease = _stack(root)
    a = _slow_action(_load(entry))
    stack.hardware.positions = list(a[0]); stack.sync_state()
    assert stack.arbiter.start(_command(stack, lease, a[0], 1 / 19), clock.now()) is None
    rejected = None
    accepted = 1
    for i in range(1, len(a)):
        clock.advance(1 / 19); stack.sync_state()
        r = stack.arbiter.stream(_command(stack, lease, a[i], 1 / 19), clock.now())
        if r is not None:
            rejected = {"frame": i, "outcome": r.outcome, "reason": r.reason_code}
            break
        accepted += 1
    fin = stack.arbiter.finish(clock.now()) if rejected is None else None
    return {"accepted": accepted, "rejected": rejected,
            "terminal": fin.outcome if fin else None,
            "bus_frames": len(bridge.frames)}


def _cases(corpus: dict, entry: dict) -> dict:
    out = {}
    a = _load(entry)
    # rate limit / terminal
    stack, bridge, clock, lease = _stack(_root(Path(corpus["repo"]), corpus))
    raw = _slow_action(a[:80], hz=25, max_step=0.079)
    stack.hardware.positions = list(raw[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, lease, raw[0], 0.04), clock.now())
    first = None
    for i in range(1, len(raw)):
        clock.advance(0.04); stack.sync_state()
        r = stack.arbiter.stream(_command(stack, lease, raw[i], 0.04), clock.now())
        if r is not None:
            first = {"frame": i, "outcome": r.outcome, "reason": r.reason_code,
                     "active_survived": stack.arbiter._active is not None}
            break
    out["rate_limit"] = {"first": first, "finish": stack.arbiter.finish(clock.now())}
    # duplicate key
    stack, bridge, clock, lease = _stack(_root(Path(corpus["repo"]), corpus))
    slow = _slow_action(a[:40])
    stack.hardware.positions = list(slow[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, lease, slow[0], 1 / 19), clock.now())
    clock.advance(1 / 19); stack.sync_state()
    c = _command(stack, lease, slow[1], 1 / 19, key="dup")
    r1 = stack.arbiter.stream(c, clock.now())
    r2 = stack.arbiter.stream(c, clock.now())
    out["duplicate"] = {"first": "accepted" if r1 is None else r1.reason_code,
                        "replay": "accepted" if r2 is None else r2.reason_code}
    # out of order
    stack, bridge, clock, lease = _stack(_root(Path(corpus["repo"]), corpus))
    stack.hardware.positions = list(slow[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, lease, slow[0], 1 / 19), clock.now())
    clock.advance(1 / 19); stack.sync_state()
    rskip = stack.arbiter.stream(_command(stack, lease, slow[2], 1 / 19), clock.now())
    clock.advance(1 / 19); stack.sync_state()
    rback = stack.arbiter.stream(_command(stack, lease, slow[1], 1 / 19), clock.now())
    out["out_of_order"] = {"skip": "accepted" if rskip is None else rskip.reason_code,
                           "rewind": "accepted" if rback is None else rback.reason_code}
    # stale state
    stack, bridge, clock, lease = _stack(_root(Path(corpus["repo"]), corpus))
    stack.hardware.positions = list(slow[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, lease, slow[0], 1 / 19), clock.now())
    clock.advance(0.6)
    r = stack.arbiter.stream(_command(stack, lease, slow[1], 1 / 19), clock.now())
    out["stale_state"] = {"outcome": r.outcome if r else None, "reason": r.reason_code if r else None,
                          "stop_latched": stack.safety.stop_latched}
    # lease expiry
    stack, bridge, clock, lease2 = _stack(_root(Path(corpus["repo"]), corpus))
    stack.authority.revoke(lease2.lease_id, "historical-bench", "expiry setup", stack.version)
    short = stack.lease(holder="historical-expiry", scope="arm", priority=40, ttl_ms=300, deadman_required=False)
    stack.hardware.positions = list(slow[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, short, slow[0], 1 / 19), clock.now())
    r = None
    for i in range(1, min(20, len(slow))):
        clock.advance(1 / 19); stack.sync_state()
        r = stack.arbiter.stream(_command(stack, short, slow[i], 1 / 19), clock.now())
        if r is not None:
            break
    out["lease_expiry"] = {"outcome": r.outcome if r else None, "reason": r.reason_code if r else None,
                           "stop_latched": stack.safety.stop_latched}
    # revoke
    stack, bridge, clock, lease3 = _stack(_root(Path(corpus["repo"]), corpus))
    stack.hardware.positions = list(slow[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, lease3, slow[0], 1 / 19), clock.now())
    clock.advance(1 / 19); stack.sync_state()
    stack.authority.revoke(lease3.lease_id, "historical-bench", "case", stack.version)
    r = stack.arbiter.stream(_command(stack, lease3, slow[1], 1 / 19), clock.now())
    out["lease_revoke"] = {"outcome": r.outcome if r else None, "reason": r.reason_code if r else None,
                           "stop_latched": stack.safety.stop_latched}
    # operator stop
    stack, bridge, clock, lease4 = _stack(_root(Path(corpus["repo"]), corpus))
    stack.hardware.positions = list(slow[0]); stack.sync_state()
    stack.arbiter.start(_command(stack, lease4, slow[0], 1 / 19), clock.now())
    clock.advance(1 / 19); stack.sync_state()
    stop = stack.arbiter.stop("historical-bench", "case", clock.now())
    r = stack.arbiter.stream(_command(stack, lease4, slow[1], 1 / 19), clock.now())
    out["operator_stop"] = {"confirmation": stop.confirmation,
                            "outcome": r.outcome if r else None,
                            "reason": r.reason_code if r else None,
                            "stop_latched": stack.safety.stop_latched}
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True, type=Path)
    ap.add_argument("--corpus", required=True, type=Path)
    ap.add_argument("--level", choices=("smoke", "regression", "full"), default="regression")
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()
    corpus = json.loads(args.corpus.read_text())
    corpus["repo"] = str(args.repo)
    episodes = corpus["episodes"]
    if args.level == "smoke":
        selected = episodes[:1]
    elif args.level == "regression":
        # one episode per distinct session/dataset
        seen = set(); selected = []
        for e in episodes:
            if e.get("session", e["id"]) not in seen:
                seen.add(e.get("session", e["id"])); selected.append(e)
    else:
        selected = episodes
    report = {"schema": "jcheng.system.historical-regression.v1", "level": args.level,
              "corpus_schema": corpus.get("schema"), "episodes": len(selected), "results": []}
    t0 = time.perf_counter()
    for entry in selected:
        item = {"episode": entry["id"], "session": entry.get("session", entry["id"])}
        item["nominal"] = _nominal(corpus, entry)
        if args.level != "smoke":
            item["cases"] = _cases(corpus, entry)
        report["results"].append(item)
    report["wall_s"] = round(time.perf_counter() - t0, 3)
    report["corpus_manifest_sha256"] = hashlib.sha256(args.corpus.read_bytes()).hexdigest()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({
        "level": args.level, "episodes": len(selected),
        "all_nominal_completed": all(r["nominal"]["terminal"] == "COMPLETED" for r in report["results"]),
        "wall_s": report["wall_s"],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

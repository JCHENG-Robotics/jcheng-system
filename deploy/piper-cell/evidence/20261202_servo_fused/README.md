# Two-view Cartesian servo — 2026-12-02 (supervised)

> **Status: Partially verified.** One supervised closed loop, 100/100 `SERVO`
> setpoints `COMPLETED` at 5.0 Hz (median tick 0.1998 s), settled target error
> **0.84 mm / 0.16 deg** at the last measured tick. The run closed the loop from
> a live two-view fused target (top 0.30 / wrist 0.70) to bounded joint
> setpoints through the HTTP gateway. This is **one run, not a repeatability
> claim**; there is no grasp, no place and no seated-place success. The
> producer's average update rate stayed below 5 Hz (camera stalls), the wrist
> position still falls back to the four-corner plane fit, and the safety was
> left `STOP_LATCHED` after the supervised stop. The software stop is not an
> e-stop.

## 1. Environment

| Item | Value |
|---|---|
| Robot host | AGX Orin, `ckw@192.168.5.31`; gateway source-run at `127.0.0.1:8768` |
| Gateway source | `~/jcheng-system-servo-20261202` (session copy of this repo; the client is now `deploy/piper-cell/servo_cartesian_session.py`) |
| Gateway | `piper_gateway_node`, contract **0.7.0** (`sha256:6919c437…`), profile `sha256:58d81c1c…` |
| Perception | `jcheng-perception` branch `feat/wrist-axis-vote-20261202` (merged as PR #50, squash `7108efe`); producer `scripts/live_fused_target.py` |
| Cell registry | `jcheng-perception/config/cell_piper_x.yaml` (`cell_piper_x_20261130`) |
| Operator | jericho, on site, per-session authorization; clear cell, tray seated |
| Times | UTC in all logs (local is UTC+8) |

The client is operator-side. The gateway remains the only motion origin and
owns the lease, safety, per-tick limits and stop latch; the client never opens
CAN and never moves without a validated command.

## 2. Code under test

- **Perception (view + fusion).** Wrist yaw is voted from the straight visible
  tray edges on the cell plane: image-border runs are excluded, the 90 deg
  ambiguity is resolved by the known 86 mm width, and the top view's yaw is a
  hint when both views are present. Top candidate selection takes a cell-frame
  position prior (last fused target, else the wrist view) and crops the mask
  window to the tray's 77 mm half-diagonal, so a touching white connector
  cannot merge the tray past the 200 mm footprint window. The producer
  re-reads the measured joints every frame and recomputes the eye-in-hand wrist
  pose; `fresh: false` is rejected.
- **System (control law + client).** `jcheng_system_core.servo.compute_step`
  turns the cell-frame target into a bounded joint step (Cartesian step,
  rotation step, joint step, workspace/table guards). The client
  (`deploy/piper-cell/servo_cartesian_session.py --live`) re-reads the target
  file and the measured state each tick, posts `SERVO` pose setpoints with
  `verify_bus`/`require_measured_state`, and stops fail-closed on any rejected
  control-law step, non-`COMPLETED` setpoint or latched safety.
- **Offline checks.** Perception: 278 passed, 2 skipped; `scripts/check_repo.sh`
  green. Synthetic A/B on a 50 deg partial band: old plane-rect yaw −40.1 deg
  (90 deg wrong), new vote +49.8 deg; on the real wrist frame cropped at
  0/40/80/120/160/200 rows the new yaw stays 2.7–3.9 deg.

## 3. Camera-only two-view check (no motion)

5 Hz for 12 s: 47 targets accepted, 1 top reject, 3 wrist rejects, 2 cross-view
rejects. Fused target `(0.3121, 0.0068, 0.017) m`, yaw mean 0.8 deg, weights
top 0.30 / wrist 0.70; position std 1.8/4.3 mm, yaw std 2.2 deg, frame-to-frame
jump p95 11.4 mm. A 5 s window measured 25 targets (5.0 Hz).

## 4. Run 1 — closed loop (09:39:21–09:39:41 UTC)

Client:

```bash
python3 servo_cartesian_session.py --execute --live --rate-hz 5 \
  --duration-s 0.2 --max-joint-step-deg 2.0 --max-ticks 100 \
  --state-every 1 --safety-every 2
```

Producer: 5 Hz, `--state-every 1`, jump gates 15 mm / 10 deg, delayed 4 s
after the client so the gateway startup burst is not mistaken for a target
jump.

| Metric | Value |
|---|---|
| Setpoints | **100/100 `COMPLETED`** |
| Tick interval | median **0.1998 s (5.0 Hz)**, mean 0.2001, min 0.1265, max 0.2815 |
| Session span | 19.812 s (first to last execute) |
| Settled target | `(0.3149, 0.0152, 0.017) m`, yaw −0.20 deg, both views |
| Error at tick 97 | **0.84 mm / 0.16 deg**; ticks 91–94 zero-step converged at the same error |
| Fusion weights | top `0.2963` / wrist `0.7037` |
| Safety | `MOTION_ACTIVE` throughout; clean `/v1/motion/stop` at 09:39:41 UTC → `STOP_LATCHED` |
| Final joints (bus) | `j1 −0.01204, j2 1.82911, j3 −1.40305, j4 1.23098, j5 0, j6 0.03567` rad |

The last ticks tracked a live yaw update (4.1 → 1.2 deg), i.e. the setpoint
kept moving while the measurement converged; the final error is the measured
post-move error, not a planned residual.

`100/100` and the 5 Hz tick statistics above were recomputed independently from
`run1_session.jsonl` (100 `execute` events, all `COMPLETED`) and match the
client log.

## 5. Run 2 — step-margin probe (09:42:26–09:42:39 UTC)

The same client with `--safety-every 0` (safety now comes from the execute
response, removing 2.5 req/s; no 429) and a 6 Hz producer target, delayed 4 s.

- 65 `COMPLETED`, then tick 66 was rejected:
  `STEP_LIMIT servo step 0.052 rad exceeds the 0.050 rad tick`. The client
  stopped cleanly and requested the software stop.
- Producer inter-target interval median 0.167 s (6 Hz) but mean 0.425 s / p95
  0.51 s: periodic camera stalls pull the average down, so the 6 Hz target did
  not produce a sustained 6 Hz stream under the client.
- **Finding:** this is a step-margin issue, not a perception issue. 2.0 deg/tick
  leaves only 0.86 deg over the gateway's 0.05 rad (2.86 deg) per-tick limit,
  and a trailing measured state can add that much. Use **1.8 deg/tick** for the
  next session.

## 6. What this does and does not show

- **Shows:** the full chain works on hardware for one supervised run —
  two-view fused cell target (schema `jcheng.perception.servo_target.v1`) →
  bounded Cartesian control law → `SERVO` setpoints → gateway lease/safety →
  `COMPLETED` → measured convergence → clean stop.
- **Does not show:** repeatability (n=1), a sustained 5 Hz producer under client
  load, grasp/place/seated success, force or slip behaviour, or a hardware
  e-stop.
- **Open limits:** the wrist position is the four-corner plane fallback when the
  depth corners hit the jaws; the wrist depth scale and the top/wrist absolute
  chain gap remain Unverified. The prior 2026-12-01 pick/place result still
  stands (pick close gate useful, place not seated).
- **State left behind:** safety `STOP_LATCHED`, arm parked at the run 2 stop
  pose. The next session must reset the latch and re-check the cell before any
  motion.

## 7. Files

| File | Content |
|---|---|
| `run1_client.log` | Client stdout: arm, lease, per-tick error/step, stop, final safety |
| `run1_session.jsonl` | Client event log: arm, lease, 100 execute commands/results, stop |
| `run1_fusion.log` | Producer stdout: per-target position/yaw/weights, rejects, single-view waits |
| `run1_target.json` | Final `servo_target.v1` payload (position, yaw, covariance, weights, depths) |
| `run1_final_state.json` | `/v1/state` after the stop (bus-verified measured joints) |
| `run1_final_health.json` | `/v1/health` after the stop (`STOP_LATCHED`, contract 0.7.0) |
| `run2_client.log` | Run 2 stdout, including the tick 66 `STEP_LIMIT` rejection |
| `run2_session.jsonl` | Run 2 event log: 65 `COMPLETED`, one `REJECTED`, stop |
| `run2_final_state.json` | `/v1/state` after the run 2 stop |

`run1_fusion.log` ends with a `KeyboardInterrupt` traceback: the producer was
stopped with Ctrl-C after the client finished, not a fault.

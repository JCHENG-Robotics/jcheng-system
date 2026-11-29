# 2026-11-29 — first real teach-episode replay (PiPER X, 商品整理 EP50)

> Evidence class: one supervised real teach segment, one arm, Studio → system
> HTTP gateway. **Partially verified** P3 3c / console replay path. This is not
> a task success: the gripper was not replayed and no object was grasped or
> moved. It is the first time a segment recorded from the 2026-11-29 51-episode
> 商品整理 dataset was exported and replayed on the follower through the
> system lease and executor.

## Dataset

| Item | Value |
|---|---|
| Dataset | `piper_20261129_085556` |
| Episodes / frames | 51 / 26127 @ 30 fps |
| Task | 商品整理 |
| Feature pair | `action` (teleop target) and `observation.state` (follower measured), 7-vector |
| Finalization | `/api/disconnect` closed the parquet (footer), then `mode converted` |
| Training copy | `.../training/piper_20261129_085556_train_20261129_094353` (latest of four conversion runs) |

The replay uses `observation.state` (the follower's measured path), not the
commanded `action`. The capture stack stores it as `RANGE_M100_100`; the
exporter unnormalizes with `lerobot_robot_piper.piper_follower` calibration
(j1 -150..150, j2 0..180, j3 -170..0, j4 -100..100, j5 -65..65, j6 -100..130).

## Plan

`merch_ep50_return` (20 waypoints, 24.0 s, peak 3.00 deg/s):

- window EP50 frames 311..335 (0.83 s, the final return), time-scale 19.5x,
  downsampled to 19 recorded points;
- first point = measured start `+7.860/+0.000/-0.295/+31.306/+14.416/+4.350 deg`;
- 8.4 s slow transition to the recorded window start (j3 -25.5 deg, the
  reverse of the recorded return);
- then the recorded window to
  `+12.328/+1.819/-0.295/+29.028/+11.798/+11.808 deg`;
- no gripper command; no workspace/table/collision model.

`points_sha256 = sha256:33690b73eb0b1ca9bb83d411076e41daf2aceb2a2ada0afa935550b39c75e9a0`

## Flow

1. Capture service: 51 episodes finalized and converted; `/api/disconnect`
   closed the dataset, then `/api/quit?convert=0` exited the process and
   released `can_follower1`.
2. Gateway: `jcheng-system` 0.3.0-dev0 source run, `DISARMED`, loopback 8768,
   domain 41, contract 0.3.0 `sha256:8bc92d…`, profile `sha256:65bc9254…`.
3. Studio 8124 router restarted with `ARMPI_GATEWAY_V1_URL/TOKEN/CONTRACT_HASH`
   and `ARMPI_PIPER_REPLAY=1`; `capture_connected=false`, `ready=true`.
4. Operator authorization (chat) with clear workspace / support / physical
   power; `arm` → `ARMED_IDLE`; lease `lease-67661e5101f7`, holder `owner`,
   TTL 120 s, deadman 60 s.
5. Studio preview → system validate: `approved=true`, checks
   contract/lease/armed/state_fresh/limits/rates, no violations.
6. `POST /api/piper/replay/execute` with the preview token and
   `RUN merch_ep50_return 20wp 24.0s`.
7. Release + disarm.

## Result

| Check | Result |
|---|---|
| Outcome | `COMPLETED` |
| Message | `bus verified final target` |
| Duration | 23.998 s |
| Final measured (deg) | `+12.242/+1.859/-0.367/+29.002/+11.795/+11.829` |
| Final error vs plan | ≤ 0.14 deg on every joint |
| `bus_verified` | true |
| Safety during/after | `ARMED_IDLE` → `DISARMED`, `stop_latched=false` |
| `can_leader1` tx | 190 → 190 (no leader write) |
| `can_follower1` tx | 535732 → 537212 (+1480) |
| Capture vs gateway | capture service stopped; no second writer |

## Limits

- One 24 s sub-segment of one episode on one arm; not the 商品整理 task and no
  object manipulation. The gripper is not in the replay command.
- The first 8.4 s is a deliberate reverse transition to the recorded segment
  start, not the forward task; the arm ends near, but not exactly at, the
  episode's final pose.
- No workspace/table/collision model; `workspace_checked=false`,
  `table_checked=false`.
- No e-stop or brake; software stop can sag; physical power is the final guard.
  No in-flight stop-latency test in this run (the earlier smoke/stop evidence
  covers the 9 ms HTTP stop and the sag caveat).
- The gateway's `evidence_id` is empty and the gateway JSONL contains no motion
  record (executor does not call `EvidenceStore.record_motion`); the HTTP
  responses and Studio state are the evidence here. This is a known defect.
- The capture service disconnect moved the arm ~8 deg (j6 -7.6, j1 -4.5) from
  the EP50 final pose; the plan starts from the measured pose after that.

## Authorization

Operator (chat): "授权并执行（推荐）", after being shown the 20-point / 24.0 s /
3 deg/s plan, the current pose, `DISARMED`, the stopped capture service, the
8.4 s reverse transition, the no-gripper limit, and the requirement for a clear
cell, a watcher and reachable physical power. The Studio never acquired or held
the lease; the operator supplied the lease id and holder.

## Files

- `plan.json` — exported replay plan with provenance and calibration
- `preview.json` — system validate response (preview token redacted/expired)
- `execute.json` — execute response with measured positions and safety
- `state_after.json`, `safety_after.json` — post-run state and disarm safety
- `tx.json` — `can_leader1` / `can_follower1` tx before/after
- `gateway.log` — gateway startup log
- `dataset.json` — dataset info and training copies
- `studio_status.json`, `studio_trajectories.json` — Studio replay surface state

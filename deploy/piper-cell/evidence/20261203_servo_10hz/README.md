# 2026-12-03 — 10 Hz live servo (top camera, hand-moved tray)

> Evidence class: **hardware session**. Motion was authorized by the operator
> for these runs only; the software stop is not an e-stop and the arm has no
> brake or self-collision model. Verification: **Partially verified** — the
> 10 Hz loop and live tracking work, but the p95 <= 110 ms bound is met only
> without the co-located producer (see Findings 3).

## Setup

* Orin, PiPER X follower on `can_follower1`, HTTP gateway on
  `127.0.0.1:8768` (contract 0.7.0, profile `sha256:58d81c1c...`).
* Perception: top Gemini 335L only (`live_fused_target.py --view top
  --allow-single-view --rate-hz 10`, seg + edge fit, tracker shadow sidecar).
  The producer writes `servo_target.v1` to a target file; the client re-reads
  it every tick (`--live`).
* Client: `deploy/piper-cell/servo_cartesian_session.py`, 10 Hz,
  `--duration-s 0.1`, `--max-joint-step-deg 2.0`, 18 req/s pacing. Run 1 ran
  the #144 client; runs 2-4 ran the #146 client (setpoints clamped against the
  last commanded target, `current` from the bus-verified
  `measured_positions`).
* The operator moved the tray by hand inside the top-view window.

## Runs

| run | client | producer | ticks | completed | tick p50 / p95 | pos_err p95 |
|---|---|---|---|---|---|---|
| 1 | pre-fix (#144) | top 10 Hz | 62 | 61 + 1 `STEP_LIMIT` | 99.1 / 136.6 ms | 0-2 mm until the end |
| 2 | #146, state-every 10 | top 10 Hz | 300 | 300 | 99.9 / 144.1 ms | 8.7 mm (max 15.9) |
| 3 | #146, state-every 30 | top 10 Hz | 300 | 300 | 100.2 / 150.3 ms | 10.7 mm (max 15.0) |
| 4 | #146, state-every 30 | **off** | 150 | 150 | 100.0 / 102.2 ms (max 103.5) | 1.9 mm (static) |

Tray motion during the tracking runs (producer target lines):

| run | x span | y span | yaw span | speed p50 / p95 / max |
|---|---|---|---|---|
| 2 | 42.3 mm | 6.9 mm | 15.9 deg | 0.068 / 0.186 / 0.248 m/s |
| 3 | 34.2 mm | 5.1 mm | 12.9 deg | 0.042 / 0.181 / 0.226 m/s |

## Findings

1. **The pre-fix run exposed the gateway bound.** Run 1 completed 61 of 62
   setpoints and then got `REJECTED STEP_LIMIT servo step 0.064 rad exceeds
   the 0.050 rad tick` at tick 62, exactly when the moving target first
   saturated the 2 deg step. The client had built the target from a
   `/v1/state` read that lagged the previous command by ~1.8 deg; the gateway
   compares against the last commanded target.
2. **The clamp holds on a moving target.** Runs 2-4 (750 setpoints) had no
   rejection. The clamp engaged while the target moved (command delta p95
   2.50 deg) and the arm followed with `pos_err` p95 8.7-10.7 mm at a tray
   speed of ~40-70 mm/s (p95 ~185 mm/s), max 15.9 mm.
3. **The p95 tick tail is producer CPU contention, not the request pattern.**
   With the producer stopped, the same client + gateway path ran 150/150
   setpoints at p50 100.0 / p95 102.2 / max 103.5 ms. With the 10 Hz top
   producer on the same Orin, the tail is 144-150 ms, and changing the state
   resync from every 10 ticks to every 30 did not move it. The <= 110 ms
   bound is met by the client + gateway path alone; **with the co-located
   producer it is not met.** The next step is P5 (an in-process domain-42
   node, or the producer on a separate box), not more client-side pacing.
4. **Gateway evidence did not append.** The execute responses carry
   `evidence_id: ""` and the gateway evidence file was not written during
   these runs; the client JSONL (`at` epoch seconds, command, result) is the
   primary record here. The missing gateway-side evidence is a known gap.

## Limits

* Top camera only. The wrist two-view metric is still 52.6 mm (P3 bound not
  met); top-primary stands.
* The tray motion was hand-placed, not a fixed velocity profile; run 2 and
  run 3 are different speed ranges.
* The 2.5 deg clamp saturates during motion; the arm slews at <= 25 deg/s in
  joint space (2.5 deg x 10 Hz).
* Each run ends with a software stop (`STOP_LATCHED`, `physical_stop:
  unverified`); clearing it is an operator reset. No e-stop exists on this
  platform.

## Evidence files

| File | Content |
|---|---|
| `run1_pre_fix.jsonl` / `.log` | pre-fix run: 62 executes, `STEP_LIMIT` rejection at tick 62 |
| `run2_live_state10.jsonl` / `.log` | first moving-target run with the clamp, state resync every 10 ticks |
| `run3_live_state30.jsonl` / `.log` | repeat with state resync every 30 ticks |
| `run3_producer.log` | producer target lines for run 3 (per-frame `host_time`, position, yaw) |
| `run4_static.jsonl` / `.log` | no-producer attribution run (static target, 150 ticks) |

The `.jsonl` files are the client's `--log` records: `{"at": epoch,
"kind": arm|lease|execute|stop|release, "payload": ...}`. The `.log` files
are the client stdout (per-tick `pos_err_mm`, `joint_step_deg`,
`command_delta_deg`, `converged`).

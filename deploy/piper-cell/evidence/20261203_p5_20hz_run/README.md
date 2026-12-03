# 2026-12-03 — P5 20 Hz in-process servo run (top-only, hand-moved tray)

> Evidence class: **hardware run, operator-authorized session**. Verification:
> **Partially verified** — the ≥60 s sustained-rate criterion is met; the
> p95 tick criterion is missed by 2.7 ms; the run ended on the operator's
> lease release. This is not a full acceptance (see the gaps).

## Setup

* Orin, gateway started with `servo_stream_target` /
  `servo_stream_holder=operator` / `servo_max_commands_per_second=30` (the
  default 20/s sliding window rejects the 21st command in a second at 20 Hz).
* Top-only producer (`live_fused_target.py --view top`, 10 Hz) on the target
  seam; the preview service was stopped for the run.
* The operator armed + leased through
  `deploy/piper-cell/servo_stream_lease.py` (5 Hz renew, 75 s) and moved the
  tray by hand. The arm was hand-guided first (j4 84.6 deg, the profile bound
  is 89; a pose at 89.3 deg makes the IK land outside the limits).

## Result (last session, `servo_stream_20261203.jsonl`)

* **1492 setpoints STEPPED in 75.0 s** (≈19.9 Hz), 2 brief target holds, and
  one final refusal at the operator's lease release
  (`REJECTED SAFETY_STOP_LATCHED`) — **0 STEP_LIMIT, 0 RATE_LIMITED, 0
  setpoint timeout**.
* Tick interval: **p50 50.0 ms, p95 62.7 ms, max 111.0 ms** (target <= 60 ms:
  **not met by 2.7 ms**; the tail is ROS-timer/Python scheduling jitter, not
  the transport).
* Command delta: p95/max **1.03 deg** = the 0.018 rad clamp (seeded with the
  measured pose at session start, so even the first setpoint is clamped).
* Target age: p50 47 ms, p95 90 ms, max 590 ms (the operator moved the tray
  without occluding it this time).

## What was fixed during this session

1. `PiperServoExecutor` rate limit is now a parameter
   (`servo_max_commands_per_second`, default 20): at 20 Hz the default
   rejected the 21st command in any second (`RATE_LIMITED`).
2. The first setpoint is clamped (`last_target` seeded with the measured
   joints): the control law's 1.94 deg first step exceeded the executor's
   0.025 rad limit and was refused.
3. `--view top` opens only the top pipeline (the wrist camera did not
   enumerate after the USB recovery; a top-primary run does not need it).
4. The gateway node requires a teach-exit before `sync_state` (the arm
   re-enters teach on power-up) and the driver stack keeps the measured state
   in `stack.hardware.state()`.

## Gaps (not acceptance)

* p95 tick 62.7 ms vs the 60 ms target — a dedicated 20 Hz thread (not a ROS
  timer) is the next step.
* A target occlusion longer than the executor's 0.5 s setpoint timeout still
  stops the session (the run before this one did at 38 s). The fix is a
  hold-command policy: during a stale target, keep sending the held position
  as a setpoint instead of stopping.
* One session, one tray path; the operator moved the tray by hand.
* The stop at the end is the operator's lease release (fail-closed), not an
  e-stop.

## Files

| File | Content |
|---|---|
| `servo_stream_20261203.jsonl` | per-tick records (outcome, target age, command delta, session/stop counters) |
| `p5_lease.log` | the arm+lease helper (armed, lease id, released) |
| `gateway_p5.log` | the gateway start (stream enabled) |

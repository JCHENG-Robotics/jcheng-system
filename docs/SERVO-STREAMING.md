# SERVO streaming (P5) — in-process 20 Hz loop

Status: **implemented (2026-12-03)** — ROS-free loop core, in-process setpoint
sink and the opt-in gateway host (`servo_stream_target`) are in main and
mock-tested; **no 20 Hz hardware run**. Delivery: In progress.
Verification: Unverified on hardware (mock L1 only).

## Why in-process

The 2026-12-03 P4 evidence (`deploy/piper-cell/evidence/20261203_servo_10hz/`):

* the 10 Hz HTTP loop runs at p50 100 ms; **p95 102 ms** with the loop alone,
  **144–150 ms** with the 10 Hz top producer co-located (CPU contention, not
  transport);
* the gateway caps **20 req/s** per token; a 20 Hz tick with a state read and
  an execute per tick would need 40 req/s;
* the PiPER executor is already non-blocking (`PiperServoExecutor`, 20
  commands/s, a 0.05 s tick owns feedback, later setpoints are one CAN write),
  so the transport and the request budget are the limit, not the executor.

## What exists (2026-12-03 data-plane map)

* Domains: vendor 0, privileged 41, capability 42, simulation 43.
* Measured state on 42: `jcheng_telemetry` publishes `RobotState` at 10 Hz
  (4 Hz bus reads) and `jcheng_state_relay` copies it to 42 — the relay is
  **not deployed**, and the PiPER nodes publish no `RobotState` at all
  (measured state is the in-process CAN read).
* No SERVO wire surface: `MotionCommand` has no `SERVO` kind, the PiPER goal
  callback rejects SERVO, and the hardware nodes subscribe to nothing but
  `/safety_stop`; leases and safety are process-local (cross-process lease
  sharing is not implemented).
* The HTTP gateway and the PiPER executor are **one process**
  (`piper_gateway_node`): the lease manager, safety supervisor, executor and
  the measured state are already in the same address space.

## Architecture

Run the control loop inside the gateway process:

```
target seam (JSON + tracker) ─┐
measured state (in-process)  ─┼─> ServoStream.tick (20 Hz timer)
                              │      compute_step -> delta clamp
                              └──> PiperServoExecutor.execute (lease, safety,
                                   step/duration limits, first-setpoint verify)
```

* The gateway keeps admission, safety, the lease, the deadman and the stop
  latch; the loop owns only timing, the step clamp and the hold policy.
* No interface change is needed for v1: the target stays the operator JSON
  seam (the producer already writes it at 10 Hz) and the setpoints never leave
  the process. A DDS target/setpoint surface remains a later option.
* Fail-closed: a control-law rejection, a refused setpoint or an exhausted
  hold budget stops the session (`PiperServoExecutor.stop` latches the
  safety); a stale target only holds.

## The core (this change)

`ros2_ws/src/jcheng_system_core/jcheng_system_core/servo_stream.py`:

* `ServoStreamConfig` — tick 0.05 s (20 Hz), target max age 0.25 s, command
  delta 0.025 rad (the executor step at 0.05 s / 0.5 rad/s, so the gateway
  STEP_LIMIT cannot be tripped by a state lag), missed-tick and hold budgets.
* `ServoStream.tick(now)` — one step per tick; clamps against the last
  commanded target; holds on a missing/stale target (one hold command per
  episode, not per tick); returns `REJECTED`/`STOPPED` when the caller must
  stop; `stats`/`detail` carry the evidence fields.
* Timer-free and ROS-free (`now` is passed in): 9 tests in
  `tests/test_servo_stream.py` (step, clamp, stale hold + budget, rejection,
  refused setpoint, deadline streak, hold reset, stats, config bounds).

## Remaining work

1. `jcheng_vendor.piper_servo_stream.PiperServoStreamSink` — build the SERVO
   `MotionCommand` (lease/holder, `profile=pose`, duration 0.05 s,
   `verify_bus=True`, first-setpoint verify) and call
   `PiperServoExecutor.execute`; tests with a fake executor.
2. Host the 20 Hz timer in `piper_gateway_node` behind an opt-in config flag;
   target source = the JSON seam + `PoseTracker` prediction to the tick; state
   source = the stack's measured state; operator start = the existing HTTP arm
   + lease, stop = `/v1/motion/stop`.
3. Acceptance (hardware, separate per-session authorization): sustained 20 Hz
   >= 60 s, p95 tick <= 60 ms, zero STEP_LIMIT/timeout rejections, clean stop;
   evidence under `deploy/piper-cell/evidence/`.

## Runbook (Orin, operator-authorized session)

The loop is opt-in: without `servo_stream_target` the gateway behaves exactly
as before.

1. Sync the gateway source tree on the Orin and start it with the stream
   parameters (the target file is the producer's existing seam):

   ```bash
   python3 -m jcheng_vendor.piper_gateway_node --ros-args \
     -p root:=$HOME/jcheng-system-servo-20261202 \
     -p enable_motion:=true \
     -p can_interface:=<can-interface-of-the-arm> \
     -p evidence_path:=$HOME/jcheng-piper-servo-20261202.jsonl \
     -p servo_stream_target:=/tmp/p4_target.json \
     -p servo_stream_cell:=$HOME/shadow-20261202-perception/config/cell_piper_x.yaml \
     -p servo_stream_holder:=operator \
     -p servo_stream_log:=/tmp/servo_stream_20261203.jsonl
   ```

2. Producer: `live_fused_target.py --view top --allow-single-view --rate-hz 10
   ... --out /tmp/p4_target.json` (camera only; it never moves the arm).
3. Admission: `python3 deploy/piper-cell/servo_stream_lease.py
   --token-file <token>` — arms and acquires the lease, renews it at 5 Hz.
   The host starts on the next 50 ms tick; it logs one JSONL record per tick
   (`outcome`, `target_age_s`, `command_delta_deg`, session/stop counters).
4. Stop: Ctrl-C the lease helper (release → the host stops with a latched
   hold) or `POST /v1/motion/stop`. The gateway's `stop` closes the session
   on shutdown.
5. Acceptance: sustained 20 Hz for >= 60 s, p95 tick <= 60 ms, zero
   STEP_LIMIT/timeout rejections, a clean stop; record the stream JSONL and
   the executor evidence under `deploy/piper-cell/evidence/`.

The lease helper never sends a setpoint; the host never arms or leases. A
missing lease, a latched safety, a stale target beyond the hold budget or a
refused setpoint all end the session with a latched hold (fail closed).

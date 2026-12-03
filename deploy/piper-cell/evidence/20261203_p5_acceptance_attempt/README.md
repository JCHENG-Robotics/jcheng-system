# 2026-12-03 — P5 20 Hz in-process acceptance: attempt record (NOT met)

> Evidence class: **failed hardware acceptance**. This is not a success
> claim. The 20 Hz in-process loop never sent a setpoint in this session.
> The P5 exit criteria (sustained 20 Hz >= 60 s, p95 tick <= 60 ms, zero
> STEP_LIMIT/timeout, clean stop) are **NOT met**. Verification: Unverified.

## What ran

The gateway was started with the P5 stream enabled (`servo_stream_target`,
`servo_stream_holder=operator`, `servo_stream_log`), the top-only producer
fed the target seam at 10 Hz, and the operator armed + leased through
`deploy/piper-cell/servo_stream_lease.py`. The in-process host ran its 20 Hz
timer for ~50 ticks across several attempts.

## Result

`servo_stream_20261203.jsonl`: **53 tick records — 0 `STEPPED`**, 45
`HELD_STALE`, 5 `STOPPED`, 3 `REJECTED`:

* 3 control-law rejections on hand-dragged poses:
  `joint2 is outside its joint limits` (target x 0.334 m, out of reach),
  `joint3 ...` and `joint4 ...` (the pose sat at j4 = 89.3 deg, the profile
  bound; any target variation pushes the IK solution over it);
* the `STOPPED` records are the hold budget firing on a stale target: the
  producer had exited (300 s lifetime) or was blocked at camera open;
* the loop never reached `PiperServoExecutor.execute`, so no setpoint, no
  motion.

## Blockers observed (each independent)

1. **Arm pose at the j4 bound.** A hand-guided pose at j4 = 89.3 deg
   (profile +/-89 deg) makes the control law reject every target. Re-dragging
   to j4 ~73 deg produced a passing dry-run (step 1.5 deg, 125 mm error), so
   the pose gate is the fixable one.
2. **Camera hand-off race.** With the preview service running, the producer's
   UVC open failed (`uvc_open -6 BUSY`) even with the 20 s retry: the preview's
   camera mode re-opened the device during the hand-off window. The preview
   service was stopped for the last attempts, which removed the contention.
3. **Producer lifetime / wedge.** A 300 s producer expired mid-run; a later
   producer started but delivered no top-camera frames (the log shows only
   wrist timestamp anomalies), so the target aged out and the stream held then
   stopped. The top camera may need a physical check after the repeated SDK
   hand-offs.
4. **Operator-side sequencing.** Reset (latch) -> helper (arm+lease) ->
   producer freshness must be orchestrated; each failed attempt latches and
   needs a reset. Manual sequencing cost most of the session.

## What this does and does not show

* The host's lease gate, safety gate, target-age policy and fail-closed stop
  work end-to-end on the real gateway (the stream starts on the lease, holds
  on stale targets, stops and latches on the budget; the helper's renew now
  carries `ttl_ms` + contract).
* The 20 Hz control path itself is **unproven on hardware**: no setpoint was
  ever accepted.

## Next session (preconditions)

1. Hand-guide the arm to j2 ~84-90, j3 ~-60, **j4 <= 85 deg**; verify with a
   dry-run before the run (the laptop reproduces `compute_step` exactly).
2. Stop `jcheng-camera-preview.service` for the run (the Studio preview is
   not needed during acceptance); restart it afterwards.
3. Start the producer immediately before the lease; keep its lifetime longer
   than the run; confirm the top camera delivers frames (a physical check if
   not).
4. Script the sequence (stop preview -> producer -> fresh target -> reset ->
   helper -> collect) so the operator only moves the tray.
5. Acceptance unchanged: 20 Hz >= 60 s, p95 tick <= 60 ms, 0
   STEP_LIMIT/timeout, clean stop; then restore the preview service.

# 2026-11-29 — in-flight stop test and stop-path failures (PiPER)

> Evidence class: **failed hardware safety test**. This is not a success
> claim. The stop path is under repair and is not hardware-verified. No arm,
> lease or motion is authorized by this record.

## Sequence

1. Started the installed HTTP gateway, armed, leased and validated a 5 s
   `joint2` 0 → +0.1 rad trajectory. At 1.0 s the operator posted
   `/v1/motion/stop`.
2. **Stop result:** HTTP response 1.27 ms; execute returned
   `ABORTED / SAFETY_STOP_LATCHED`; reset with the reset phrase was accepted.
   But `0x150 emergency_stop=0x01` put the controller into
   `arm_status=1` EMERGENCY_STOP / `ctrl_mode=0` STANDBY. The arm sagged from
   `j4 0° / j5 +22.8°` to `j4 ≈34.4° / j5 ≈0.5°`; `j2 −2.18° / j3 +1.90°`
   ended outside the envelope; `bus_stable_ms` was `None`.
3. **Resume attempt (authorized, bounded monitor):** `0x150
   emergency_stop=0x02` cleared the e-stop but **replayed the pending
   target**. In 0.6 s the arm moved `j4 34.455° → 0`, `j5 0.508° → 0`,
   `j6 14.714° → 0` (max deviation 34.455°). The monitor's `0x01` after >2°
   could not prevent the motion. It ended at j1 0, j2 −0.439, j3 +0.480,
   j4 0, j5 0, j6 0, normal/standby, still 0.44/0.48° outside the envelope.
4. **Micro-correction attempt (authorized):** a raw `ModeCtrl` + `JointCtrl`
   with j2=0 / j3=0 from that out-of-envelope pose triggered
   `arm_status=1` and **disabled all six motors**. The arm sagged to
   `j2 −2.196 / j3 +1.847 / j4 34.488 / j5 0.490 / j6 14.756`.

## Evidence files

| File | Content |
|---|---|
| `stop_result.json` | stop HTTP result, execute `ABORTED`, stop/reset responses, j2 min/max, sample count |
| `resume_result.json` | e-stop resume before/after pose and max deviation |
| `micro_result.json` | micro-correction before/target/after and motor enable flags |
| `stop_test.py` | orchestrator: arm, lease, validate, execute, stop, 16 Hz state poll |
| `resume_attempt.py` | bounded resume: one `0x02`, 2 s pose monitor, `0x01` if >2° |
| `micro_correction.py` | raw `ModeCtrl` + `JointCtrl` attempt |

## Findings

- `0x150 emergency_stop=0x01` is **not a hold** on this firmware; it enters
  EMERGENCY_STOP/STANDBY and the arm can sag.
- `0x150 emergency_stop=0x02` clears the e-stop but replays the still-pending
  target; it is not a safe recovery without clearing/cancelling the target.
- A raw `JointCtrl` target from a pose outside the URDF envelope triggers an
  e-stop and disables the motors. The adapter's envelope guard was correct;
  the raw micro-correction bypassed it and failed.
- The gateway safety state showed `DISARMED` after reset while the controller
  was in emergency stop: `PiperGatewayHardware.state` does not reflect
  `arm_status`.
- The 1.27 ms stop response is only the HTTP/software path, not a controlled
  physical stop. `bus_stable_ms=None` means no hold was confirmed.

## Current state at the end of the session

The arm is in `arm_status=1`, `ctrl_mode=0`, **all motors disabled** (limp),
resting at j1 0 / j2 −2.196 / j3 +1.847 / j4 34.488 / j5 0.490 / j6 14.756.
No writers were active; the gateway is stopped/disabled; `piper_web` is
stopped; `can_follower1` tx 161274, `can_leader1` tx 164.

Recovery needs the vendor app or a power cycle, then a hand reposition of
j2/j3 into the envelope with torque off. Do not send CAN motion commands
until then.

## Fix under test (not hardware-verified)

- `PiperTrajectoryExecutor.stop` now holds at the **measured** pose
  (`JointCtrl` streamed for 0.5 s) and does not send `0x150
  emergency_stop=0x01` in the normal path. The quick stop is a fallback only
  when feedback is unavailable.
- `PiperStack.sync_state` latches `SAFETY_FAULT` on a non-normal `arm_status`
  or a `ctrl_mode` other than standby/CAN; the gateway no longer shows
  `DISARMED` for an e-stopped arm.
- Mock tests cover hold-at-measured, the feedback-loss fallback, the
  non-trajectory kind gate and the arm-fault latch.
- Hardware re-test is pending arm recovery.

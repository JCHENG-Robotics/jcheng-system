# R3f qualification primitives (D03 / D07)

Two ROS-free primitives prepare the realtime ROKAE backend without powering or
moving the robot. They are ported from the owner-authorized 3PI field tree on
ti5robot (R3.6.6, 2026-11-19) and live in `jcheng_rt_executor`:

| header | field rule |
|---|---|
| `state_receive.hpp` | `updateRobotState()` returning 0 means "no new sample"; never restamp a cached sample as fresh |
| `rt_qualification.hpp` | qualify the actual 1 kHz callback stream before publishing READY |

## D03 — state receive freshness

`StateReceiveTracker` separates "the vendor answered with a new payload" from
"the read returned the previous cached value":

- `observe(received, now_ns)` advances the sample stamp only when
  `received > 0`; a zero/negative return increments the consecutive-miss count
  and leaves the stamp unchanged;
- `fresh(now_ns)` is true only while the retained sample is within the stale
  window (200 ms default, matching the arm feedback policy) and the clock has
  not regressed;
- the last sample is retained until it goes stale; it is never relabelled as
  new.

The read-only ROKAE backend uses the tracker in `refresh()`. A failed NRT read
counts as a miss and does not update `measured_stamp_ns`; `diagnostics()`
reports `state_fresh` and `receive_misses`.

The realtime backend still needs the analogous branch around
`robot->updateRobotState(period)`: on return 0, keep the previous values but do
not update the stamp/quality, and let the health stale gate fail closed.

## D07 — RT startup qualification

`RtQualificationGate` implements the field gate:

| parameter | field value |
|---|---|
| warm-up discarded | 100 ms |
| measured window | 250 ms |
| callback rate | at least 90% of `realtime_hz × window` |
| maximum callback gap | 5 ms |
| measured-state qualification | first measured stamp after the RT start boundary, 750 ms timeout (backend-owned) |

Usage in the R3f backend:

1. `startLoop()` returns; the vendor accepting it is not evidence.
2. Call `gate.reset(monotonic_now_ns())` at the start of the warm-up.
3. Call `gate.on_callback(now_ns)` from the RT callback.
4. After the warm-up + window, call `gate.evaluate(now_ns)`.
5. A non-qualified result is `kNotReady`: do not publish the arm as
   enabled/READY and do not start motion.
6. Only after the callback gate passes, wait (bounded) for a measured state
   sample whose timestamp is at or after the RT start boundary. A timeout is
   also `kNotReady`.

The gate owns no sleeping, vendor calls or locks. The backend owns the warm-up
wait and the measured-state wait; the RT callback remains lock/IO free.

## What is not done

- The fake node still uses a wall timer. It is not RT evidence and must not be
  claimed as qualification; the gate is not wired into the fake backend.
- No `updateRobotState` RT loop exists yet; D03 is applied to the read-only NRT
  read and encoded as a testable policy for the R3f callback.
- Starting realtime, enabling the arm or moving it requires a separate
  supervised hardware session (per the project rule).
- xCore power-off-on-mode-change and joint-impedance fields remain R3f/R6
  work; see `3P1_renew/phase0-audit/A15-field-delta-2026-12-02.md` D08/D10.

## Tests

`test_state_receive` and `test_rt_qualification` are CTest targets in
`jcheng_rt_executor`; both are synthetic-time tests and need no ROS, SDK or
hardware.

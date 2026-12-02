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

The ROS executor boundary follows the same rule: `JointFeedback.stamp_ns == 0`
is "no new sample" and is ignored, not restamped with the receiver clock.
Repeated stamps likewise cannot refresh `FeedbackWatchdog`; with
`require_feedback=true` the node expires and publishes FAULT.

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

## D06 — bounded 1 s timing summary

`RtTimingMonitor` (`rt_timing.hpp`) turns the RT callback stream into one
non-RT summary per second:

- callbacks in the window, elapsed window, measured callback Hz;
- window maximum gap and lifetime maximum gap;
- counts of gaps >1.5 ms, >2 ms and >5 ms;
- maximum callback execution time;
- `warning` and a reason (`no_callbacks`, `low_rate`, `gap_gt_5ms`,
  `max_gap`, `ok`).

The warning policy matches the field monitor: measured rate <90% of expected,
window max gap >=2 ms, or any gap >5 ms is a warning; a window with no
callbacks is also a warning. `poll(now_ns)` is the only place that produces a
summary and resets the window; the callback path is lock/IO free. The caller
appends its own queue/underrun/late-reject counters to the log line.

## D07b — measured-state qualification

`MeasuredStateQualification` (`measured_state_qualification.hpp`) completes the
startup gate:

1. arm it with the monotonic timestamp captured at RT start;
2. feed it the measured-state stamp from each state sample;
3. a sample stamped before the start boundary is the stale pre-enable sample
   and never qualifies;
4. if no qualifying sample arrives within 750 ms, the backend returns
   `kNotReady` instead of publishing the arm as enabled/READY.

The backend owns the 2 ms-cadence wait loop; this class owns only the
boundary/timeout decision. If the vendor delivers a qualifying sample at the
final read after the deadline, it still qualifies, matching the field loop.

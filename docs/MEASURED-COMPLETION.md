# Measured completion evidence (R3e3d)

A timed plan reaching its final segment is **not** proof that the arm reached
the commanded pose. This slice separates the two claims:

- the C++ `ExecutorCore` reports physical plan completion (`completed=True`);
- the Python `StreamingSession` writes the public terminal, and with
  `require_measured_completion` it only writes `COMPLETED` after measured
  evidence satisfies the field-proven policy.

## Provenance

The rules are ported from the owner-authorized 3PI field tree on ti5robot
(R3.6.6), specifically the 2026-11-10 field patch:

- `src/control/whole_robot_control_scheduler.cpp`
  (`updateDirectArmMeasuredCompletion`): a verdict is only meaningful on a new,
  healthy measured sample; a frozen or stale sample must never accumulate
  dwell; missing velocity means completion cannot be proven.
- `src/control/whole_robot_control_motion.cpp`
  (`freshMeasuredStart`, `recordDirectArmMeasuredGoal`): capture a fresh
  pre-dispatch measured start; a target already inside tolerance must show
  motion evidence unless it is an exact no-op.
- Manager defaults: tolerance `0.02 rad`, velocity `0.05 rad/s`, dwell
  `100 ms`, arm feedback stale limit `200 ms`.

The implementation is a native Python module, not a copy of the C++ state
machine. It is ROS-free and SDK-free.

## Policy

`MeasuredCompletionTracker` (`jcheng_system_core/measured_completion.py`)
starts with the plan's final target and the pre-dispatch measured pose.

A sample is usable only when all of these hold:

1. position and velocity have 7 finite values;
2. `quality` is measured or simulated;
3. `valid_mask` covers all 7 joints;
4. the sample stamp is non-zero and no older than `max_sample_age_s` relative
   to the executor clock reading in the same report;
5. the stamp is strictly newer than the last sample that passed every gate.

Then:

- every joint must be within `tolerance_rad` of the target;
- every joint velocity must be at or below `velocity_limit_rad_s`;
- if the target was already inside tolerance of the start pose and is not an
  exact no-op (`1e-6 rad`), at least one joint must have moved more than
  `5e-4 rad` from the start before dwell can begin;
- the target must remain satisfied for `dwell_s` of executor time.

Any failure restarts dwell. The last-sample cursor advances only on a sample
that passed every gate, so a frozen stamp cannot satisfy the new-sample rule
later. A missing or stale pre-dispatch start is not replaced by a command
value: the tracker keeps completion blocked (fail closed).

## Report fields

`jcheng_rt_executor_msgs/ExecutionReport` now carries:

| field | meaning |
|---|---|
| `measured_q[7]` | measured joint positions |
| `measured_v[7]` | measured joint velocities (required for completion) |
| `measured_stamp_ns` | device sample stamp |
| `measured_quality` | `0` unknown / `1` measured / `2` simulated |
| `measured_valid_mask` | bit `i` set when joint `i` is valid |
| `now_ns` | executor steady-clock reading at report time |

`measured_stamp_ns` and `now_ns` are in the same executor clock domain, so
freshness does not depend on mapping a cross-process clock.

The fake backend keeps `quality=0` and `valid_mask=0`: fake execution can
never claim measured completion. The read-only ROKAE backend reports
`quality=1` and `valid_mask=0x7F` for its NRT sample.

## Enabling

The gate is opt-in while the only built executor backend is fake:

- `StreamingPlanService(..., require_measured_completion=True)`;
- runtime parameter `streaming_require_measured_completion` (default `false`);
- `completion_timeout_s` bounds the wait after plan completion; a timeout ends
  the session as `MOTION_OUTCOME_UNKNOWN`, which the arbiter latches as a
  safety-relevant non-success.

A production AR5 profile must enable this gate once the realtime backend
reports measured state. It must not be enabled against a cached sample.

## Out of scope

- The read-only `RokaeBackend` currently refreshes only on `connect`; the
  realtime backend must distinguish `updateRobotState()==0` (no new sample)
  from a fresh measurement before the gate can be used on hardware. See the
  field patch in `rokae_xcore_backend.cpp`.
- Velocity/validity for the fake backend remain unknown by design.
- No hardware is powered, moved or published by this slice.

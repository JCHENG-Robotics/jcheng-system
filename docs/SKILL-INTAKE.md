# Skill-intent intake (M3, mock core)

> Status: **core implemented (2026-11-30), mock-only.** The runtime subscriber,
> the interfaces v0.5.0 pin update and the domain-42 observation relays are not
> in this slice. No hardware path and no motion authorization are implied.

## 1. Purpose

`jcheng-learning` publishes a bounded `SkillIntent` proposal on
`/jcheng/intent/skill` (domain 42). `SkillIntake` is the system-side boundary
that validates it and turns it into the same lease-gated, measured-state,
bounded `JOINT_STEP` path as teleoperation. Every step goes through
`MotionArbiter` and the existing safety, guard and evidence path; the intake
does not add a second motion origin.

The policy holds no lease. The intake resolves the **active arm lease** held by
an authorized client (`LeaseManager.owner("arm")`); with no such lease it
rejects the intent with `NO_LEASE`.

## 2. Validation

| Check | Failure |
|---|---|
| Contract major/patch/hash | `CONTRACT_*` |
| `source == "jcheng-learning"` | `SOURCE_NOT_REGISTERED` |
| `model_sha256` in the admitted policy-card set | `CAPABILITY_MISMATCH` |
| `profile_hash` matches the deployed profile | `PROFILE_HASH_MISMATCH` |
| `seq` strictly increases | `INVALID_COMMAND` |
| `require_measured_state` is true | `INVALID_COMMAND` |
| `joint_names`/order match the profile | `INVALID_COMMAND` |
| `steps` 1..1000; positions `steps x joints`; gripper width | `INVALID_COMMAND` |
| finite values; `gripper_unit` in `m`/`rad`; interval/velocity/duration | `INVALID_COMMAND` |
| `observation_age_max_ms` within 1..500 (system bound) | `INVALID_COMMAND` |

`observation_stamp_s` is the learning host's observation time. It is
provenance; liveness uses the intake receipt time and `deadman_s` (500 ms).

## 3. Chunk sampling

The intent carries 50 absolute-joint steps at `step_interval_s` (1/30 s in the
current policy). The intake samples the chunk at `step_period_s` (0.1 s), takes
the row at `elapsed / step_interval_s`, and clamps each target to
`min(max_velocity, profile joint limit) * step_period_s` away from the measured
state. The result is one multi-joint `JOINT_STEP` through the arbiter. A new
intent resets the cursor; no new intent within `deadman_s` aborts the session
without latching.

Gripper positions are validated but **not executed** in this slice: the system
gripper path is a separate `GRIPPER` motion and needs its own review.

## 4. Not in this slice

- The runtime subscriber `/jcheng/intent/skill` and the message mapping.
- The `jcheng-interfaces` v0.5.0 pin/lock update in this repository.
- The domain-42 state and camera relays; the production state tap is
  `measured`/`bus` and the M5 runtime mock tap is `commanded`/`timed`.
- Any hardware execution, lease acquisition by the policy, or motion claim.

## 5. Tests

`tests/test_skill_intake.py` (17): happy path through the arbiter, no lease,
contract/model/profile rejection, sequence rollback, joint-name/finite/shape
rejection, unmeasured intent, observation-age bound, deadman abort, explicit
stop latch, step-bound clamp, chunk progression, stale measured state and the
diagnostic state view.

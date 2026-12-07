# Skill-intent intake (M3, mock core + runtime)

> Status: **core and runtime subscriber implemented (2026-11-30), mock/simulation
> only.** `jcheng-interfaces` v0.9.0 is pinned in `configs/contract.yaml` and the
> lock; the domain-42 state relay is implemented in this repository
> (`docs/STATE-RELAY.md`) and the camera relay in `jcheng-perception`. Neither
> is deployed on a real cell, and the learning node's camera-key binding is a
> deployment decision. No hardware path and no motion authorization are
> implied.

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
state. The result is one multi-joint `JOINT_STEP` through the arbiter. When the
measured pose sits outside the profile envelope, the sampled target can too;
since 2026-12-02 the safety layer does not veto it and the executor clamps the
step target to the limits before sending. A new
intent resets the cursor; no new intent within `deadman_s` aborts the session
without latching.

Gripper positions are validated but **not executed** in this slice: the system
gripper path is a separate `GRIPPER` motion and needs its own review.


## 3.1 Runtime wiring

`jcheng_runtime` subscribes to `/jcheng/intent/skill` with best effort depth 1
(the learning publisher QoS), maps the message to `SkillIntentSample` and calls
`SkillIntake.on_intent`; the 20 Hz runtime tick calls `skill.tick()`, which
throttles itself to the 10 Hz step period. `/safety_stop` aborts the skill
intake together with teleoperation. `skill_allowed_models` is a comma-separated
policy-card hash allow-list; the default empty set rejects every intent.

The runtime state tap on the capability domain is the mock tap
(`commanded`/`timed`) or the simulation bridge tap (`measured`/`simulated`).
The learning node requires `measured`, so the mock tap is refused by design.
For the production measured/bus path, `jcheng_state_relay`
(`docs/STATE-RELAY.md`) copies `/jcheng/telemetry/state` from domain 0/41 to 42
unchanged; it does not relabel a non-measured sample.

## 4. Not in this slice

- Deployment of the domain-42 relays on a real cell. The relays exist in code
  (`docs/STATE-RELAY.md`; `jcheng-perception` `docs/RELAY.md`); the runtime mock
  tap is `commanded`/`timed` (the learning node refuses it) and the simulation
  bridge tap is `measured`/`simulated`, so the mock closed loop runs the runtime
  directly on 42.
- Binding the learning node's camera keys (`top`, `left_wrist`) to the PiPER
  cell's actual camera sources: a deployment decision, not a rename.
- Any hardware execution, lease acquisition by the policy, or motion claim.
- A production deployment restart: the runtime and the deployed gateway must
  be started from the v0.7.0 code after this migration.

## 5. Tests

`tests/test_skill_intake.py` (17): happy path through the arbiter, no lease,
contract/model/profile rejection, sequence rollback, joint-name/finite/shape
rejection, unmeasured intent, observation-age bound, deadman abort, explicit
stop latch, step-bound clamp, chunk progression, stale measured state and the
diagnostic state view.

`tests_ros/test_teleop_runtime.py::test_skill_subscriber_steps_through_arbiter`
covers the ROS subscriber path end to end with the mock stack (50-step chunk,
bounded first step, no latch).

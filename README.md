# jcheng-system

**English** | [简体中文](README.zh-CN.md)

The privileged runtime and system integration point for JCHENG Robotics.

> **Active Platform Focus (2027-01-01)**:
> - **Active**: **AgileX NERO** (`deploy/nero-cell`) and **PiPER X** (`deploy/piper-cell`, `configs/robots/piper_x`).
> - **Frozen**: **ArmPi Ultra** (`deploy/armpi-ultra`, `configs/robots/armpi_ultra`), **Rokae AR5/AR5L/AR5R** (`configs/robots/ar5`), and `gate2_arm` — kept read-only for historical tests/regression; no new feature work.
>
> Status: **Experimental** — v0.3.0 release candidate; main pins `jcheng-interfaces` v0.9.0 as of
> 2026-12-06. M4 read-only hardware, M5.2 core motion, M6 offline
> replay/real MoveIt plan-only, the teleop intake and the test-only domain-43
> simulation bridge are verified on the mock/simulation. The fixed-cell PiPER X
> path has an offline domain-41 runtime and HTTP gateway; the gateway was
> started on the Orin read-only and moved the follower through the system layer
> in supervised sessions. On 2026-12-01 one supervised single-trial pick/place
> sequence completed end to end (grasp, transport, seat into the printed frame,
> release) with bus-verified motions; a later tray retry did **not** seat and is
> recorded as failed. A measured place-slot target was then recorded at
> `(0.19908, 0.00044)` m, yaw `0.973°`, rim 4.8 mm; it is +6.9 mm x /
> +14.1 mm y from the old touch-fit default and must replace that default for
> this fixture. Perception's 2026-12-04 midline-anchored re-fit moves the
> recorded slot to `(0.19905, 0.00248)` m (yaw unchanged at `0.973°`), correcting
> a known 10.8 mm narrow free fit; it is still one seated image. That is one
> trial each, not a repeatability or accuracy
> claim. A separate 10-trial transport-hover run completed 10/10 with a
> bus-FK ε p95 of 0.690 mm (ε + camera η-repeat p95 0.72 mm), and a mid-motion
> lease release held at the measured pose instead of quick-stopping. R38 is
> partially resolved (small range only), and the PiPER stop path is fixed
> offline with hardware validation pending. The skill-intent intake (v0.5.0
> `SkillIntent` runtime), the domain-42 state relay and the Cartesian
> planner/transport MVE client are implemented and mock/local-Jazzy tested;
> none is deployed on a real cell. The PiPER `JOINT_STEP` executor is
> mock-verified and one supervised 3.0 s step completed with bus verification
> on 2026-12-01. The depth-target MVE path and the read-only ROKAE xCore AR5
> backend are offline/read-only additions. The R3 streaming executor is
> offline/mock only: the core, the chain-scoped `SubmitStreamingPlan` intake
> (R3e3c), measured-completion evidence (R3e3d) and the R3f freshness and
> RT-qualification primitives exist, but the production runtime and
> `MotionArbiter` path are unchanged and no hardware stream has run. The
> 2026-12-02 SERVO path adds a bounded Cartesian step and a non-blocking PiPER
> servo executor; five supervised 10 Hz sessions (one to six joints, up to
> 0.1 rad/s) and one fused two-view run completed 100/100 setpoints at a
> median 5.0 Hz tick, settling at 0.84 mm / 0.16 deg. That is one fused run,
> not a closed-loop or repeatability claim, and the producer averaged below
> 5 Hz. Safety hardening on 2026-12-02 binds every lease to the safety
> generation with five classified stop kinds, rejects stale or partially
> frozen feedback in the safety chain, orders stop against motion writes and
> closes the stop-lifecycle transition windows. The reset confirmation phrase
> is optional by default, and arm targets outside the profile envelope are
> clamped rather than rejected (gripper limits still apply). On 2026-12-03 the
> SERVO client was hardened and re-run live at 10 Hz: it releases its lease on
> exit, paces requests below the 20 req/s gateway cap with bounded retries for
> 429/502/503/504, and clamps each setpoint against the last *commanded* target
> (default 2.5 deg, below the 0.05 rad gateway limit). The pre-fix run completed
> 61/62 setpoints and then tripped `STEP_LIMIT` at tick 62; runs 2 and 3 then
> completed 300/300 each while the operator moved the tray at 42-68 mm/s, with
> position-error p95 8.7 / 10.7 mm, and run 4 (producer off) held a tick p95 of
> 102.2 ms. With the 10 Hz top producer co-located on the Orin the tick p95 is
> 144-150 ms, so the 110 ms bound is met by the client + gateway path alone and
> **not** with the co-located producer. The gateway evidence writer did not
> append during these runs; the client JSONL is the primary record. The P5
> in-process 20 Hz loop core and its opt-in gateway host (`servo_stream_target`)
> are implemented and mock-tested (10 host lifecycle cases), including a
> ROS-free `ServoStream`, an in-process setpoint sink and an arm+lease helper;
> no 20 Hz hardware run exists and the P5 acceptance is pending. Also on
> 2026-12-03: an offline historical-experience regression harness over the
> external JCR-MMR-002 corpus (smoke/regression/full, mock only), a terminal `ABORTED`
> result for a rate-limited streaming frame, the operator jaw-centre offset for
> the grasp MVE (`--target-offset-cell-y`, default 0.0) and the 0.3.0 release
> candidate with the Wave C/D ecosystem lock; none changes the hardware claims.
> On 2026-12-04 the joint-deviation abort was relaxed from 0.5 to 0.8 deg: a
> grasp pre-position that reached its target read exactly 0.50 deg and was
> reported `MOTION_OUTCOME_UNKNOWN`, so every pick aborted before the jaws could
> close. A supervised Orin session with 0.8 deg then completed recover (8 s
> step), a 56.3 mm pick close (gate 56.0-59.5 mm) and a `COMPLETED` lift; one
> session, no evidence bundle. The settle tolerance is now a parameter
> (`settle_tolerance_deg`): `PiperStack` and the gateway default to the
> reviewed 0.5 deg, the executor class default is 0.8 deg, and
> `JCHENG_PIPER_SETTLE_TOLERANCE_DEG` overrides it for a supervised session.
> The grasp MVE gained contact-aware `--soft-seat` and `--home-after-seat`
> (offline only: a non-`COMPLETED` descent step is read as contact, not torque
> control; no unit test or hardware run). On 2026-12-03/04 the VMR AMR chassis
> bridge was added: read-only telemetry (odom, map pose, battery, diagnostics,
> laser points) was verified live on the Orin, while the gated twist executor
> is built, disabled by default and has never been enabled or commanded. Owner
> decision 2026-12-04: mobile (M10 + ICP/SLAM/Nav2) owns the TF tree and
> navigation; the VMR chassis is only the executor. The ecosystem baseline is
> Jazzy/Ubuntu 24.04/Python 3.12, and `jcheng-mobile` 0.2.0 is admitted as a
> locked module (base intent only; the system lease, deadman, limits and stop
> latch still decide).
> D19 execution
> identity, R5 observation masks, R6 CAN health/non-blocking TX and the R8
> refill state are offline/mock primitives with no runtime wiring. S7
> (stale-state injection) and S9 (runtime publisher detection) are not
> verified on hardware, stop latency and the physical stop remain unverified,
> and no teleop hardware or PiPER X L3 claim is made. The runtime is not
> safety-certified.
> English canonical; the Chinese README is a translation.

## Main branch (2026-12-07)

Main now pins `jcheng-interfaces` v0.9.0 (`sha256:e2688e93…`) in [configs/contract.yaml](configs/contract.yaml) ([#162](https://github.com/JCHENG-Robotics/jcheng-system/pull/162), 2026-12-07). RSH Generation-1 hardening merged in [#159](https://github.com/JCHENG-Robotics/jcheng-system/pull/159). Its [acceptance evidence](docs/RSH-20261206-G1-REPORT.md) is offline.

## Main branch (2026-12-10)

The 2026-12-06/07 window added three offline capabilities that were not in the
2026-12-07 sync note. All are mock/unit only; none of them ran DDS, a device,
CAN, serial, servo or hardware motion.

- **Contact-tolerant probe moves and a classified `BLOCKED` outcome**
  ([#156](https://github.com/JCHENG-Robotics/jcheng-system/pull/156), 2026-12-06):
  `MotionCommand.contact_tolerant` plus a `contact_max_deg` window on
  `PiperTrajectoryExecutor` (0 disables, wired through `PiperStack.build` and the
  gateway node parameter) turn a blocked small probing move inside the window
  into `BLOCKED` with the measured pose, holding at the measured pose without a
  stop latch. Outside the window, or when no measured state exists, the
  `UNKNOWN` latch is unchanged (fail-closed). `grasp_mve._soft_seat` is now the
  insert loop (0.5 mm steps, 1 mm retreat on contact, ±2..6 mm spiral, 5 contacts
  then `INSERT_BLOCKED` with the tray still held). This is contact-aware
  compliance read from the deviation abort, not torque control; no hardware run.
- **ROS-free pick-and-place job over a motion port**
  ([#156](https://github.com/JCHENG-Robotics/jcheng-system/pull/156), 2026-12-06):
  `jcheng_system_core.jobs` expresses the proven `grasp_mve --stage run`
  sequence (pre-position, descend, close, close-travel gate, probe, lift, place
  hover, pre-insert, contact-aware insert, release/retreat) in the core over an
  injected port. The gateway supplies planner + arbiter; tests supply a fake.
  Every command still goes through the arbiter, lease, limits and stop latch;
  the module adds no motion authority and touches no device.
- **OCU-E1 fault injection and soak** ([#158](https://github.com/JCHENG-Robotics/jcheng-system/pull/158), 2026-12-06):
  `jcheng_system_core.faults` runs 14 fault cases on the in-process `MockStack`
  (authorization, stale state, duplicate/out-of-order input, latency,
  disconnect, backend error, illegal transition, motion conflict, concurrent
  starts, cancel, emergency stop, restart, exception authority) and a 500-cycle
  soak with memory/fd/thread checks. 14/14 cases pass and the soak completes
  520/520 with no fd or thread growth. The report records six pre-existing
  safety gaps without changing their semantics. Evidence:
  `evidence/20261206_ocu_faults/`.

Also in this window: `docs/ocu/E1-FAULT-INJECTION.md`, the
`JCR-MMR-002` naming rename in docs/evidence/URDF provenance and the
execution-identity module ([#161](https://github.com/JCHENG-Robotics/jcheng-system/pull/161),
naming only, no behaviour change), and the RSH Generation-1 hardening from
[#159](https://github.com/JCHENG-Robotics/jcheng-system/pull/159) that the
2026-12-07 note already listed. The offline suite is 686 passed (local run
2026-12-10). Real-robot safety, physical stop latency and all motion claims
remain unverified; the RSH report itself still says the integration check was
run pre-merge and that real-robot safety is **not** verified.

## Main branch (2026-12-11)

The ESS close-out work ([#166](https://github.com/JCHENG-Robotics/jcheng-system/pull/166))
reconciled the ecosystem lock and hardened the interfaces waiver. It is offline
only: no DDS, device, CAN, serial, servo or hardware motion ran.

- **Stale consumer pins reconciled** (`locks/ecosystem.lock.yaml`):
  `jcheng-applications`, `jcheng-studio` and `jcheng-teleop` now pin 0.9-range
  commits, and their lock entries declare `interfaces >=0.9,<0.10` with the
  v0.9.0 contract hash
  (`sha256:e2688e93…`). `jcheng-mobile` keeps its truthful `>=0.8,<0.9` pin and
  `sha256:bbaf1edc…` hash under an explicit `interfaces_waiver` instead of
  overclaiming 0.9; the waiver records the reason, scope, evidence, a null
  (unassigned) owner, a review condition and a `2027-06-30` expiry.
- **Waiver integrity enforced** (`tools/verify_lock.py`): a waived entry must
  carry non-empty reason/scope/evidence/review-condition/expiry-condition
  fields, a present `owner` (null allowed), a concrete `sha256:` contract hash
  and valid range clauses. Null fields are rejected before coercion, and a
  module checkout's declared hash/spec must match the entry. `--as-of
  YYYY-MM-DD` evaluates waiver expiry, and an invalid date is an error rather
  than a silent skip.
- **Result**: 10 new lockfile tests; the full offline suite is 696 passed
  (local run 2026-12-11); the repository gate is OK; `tools/verify_lock.py
  --root .` prints `LOCK OK`.

The ESS feature-maturity matrix stays advisory and this change promotes no
feature. Real-robot safety, physical stop latency and every motion conclusion
remain unverified.

## Main branch (2026-12-16)

The HTTP gateway holder fix ([#168](https://github.com/JCHENG-Robotics/jcheng-system/pull/168))
was tested locally offline, with no ROS/DDS, device, CAN, serial or servo activity in that test run.

- **Missing holder bound from the lease id.** The published v0.9 `MotionCommand`
  schema has no `holder` property and forbids additional properties, while
  `LeaseManager` requires a holder. `POST /v1/motion/validate` and
  `POST /v1/motion/execute` now derive an absent `holder` from `lease_id` before
  validation, matching the DDS runtime node's `_bind_holder`. An explicitly
  supplied mismatched holder is still rejected with `NOT_LEASE_HOLDER`, and
  `require_holder` stays enabled.
- **Origin and scope.** The gap was found by a jcheng-studio v0.13 supervised
  replay preflight against the deployed v0.8.0 gateway. The System test run did not exercise ROS/DDS or hardware. See the separate Studio integration evidence below.
- **Result.** Regression tests in `tests/test_lease_holder.py` and
  `tests/test_piper_gateway_stack.py`; the full offline suite is **699 passed**
  (local run 2026-12-16), the repository gate is OK and `tools/verify_lock.py
  --root .` reports `LOCK OK`.

[Studio #81](https://github.com/JCHENG-Robotics/jcheng-studio/pull/81) separately records one supervised PiPER X follower-arm replay and software stop on 2026-12-16 using System `9011a28` and the v0.9.0 contract. The hardware evidence covers that session. Physical e-stop, gripper or payload, UNKNOWN recovery and production deployment remain unverified.

## Main branch (2026-12-17)

The offline stop-measurement parser ([#171](https://github.com/JCHENG-Robotics/jcheng-system/pull/171)),
offline only: no ROS/DDS, device, CAN, serial, servo or hardware access. It adds
`scripts/stop_measurement.py` as an E10 draft helper that separates the four
event layers — `ui_trigger`, `gateway_accepted`, `backend_confirmed` and
`physical_stop` — instead of collapsing them into one duration. Each event must
carry a timestamp and clock id; cross-clock durations require a declared clock
alignment (`base_clock`, `offsets_ms`) or the trial is rejected as
`clock_unsynchronized`. Trials with missing events, missing
`instrument_resolution_ms`, negative durations, insufficient instrument
resolution for the declared bound, missing `post_stop_displacement` or
duplicate `trial_id` values are rejected. Aggregation reports per-duration
max/p95/mean against a configurable threshold (default 100 ms) with
`pass`/`exceeded`/`inconclusive`/`insufficient_samples` verdicts; a missing or
insufficient sample set is never reported as a pass. The final start/end
events, sample count and statistic remain to be frozen with the site and
independent QA before E10. Tests: `tests/test_stop_measurement.py` (10 passed)
with fixtures under `tests/fixtures/stop_measurement/`; the full offline suite
is **709 passed** (local run 2026-12-17), the repository gate is OK and
`tools/verify_lock.py --root .` reports `LOCK OK`.

This parser is offline tooling only and makes **no** hardware or physical
stop-latency claim. Physical stop latency, real-robot safety and the E10
hardware measurement remain unverified; the separately authorized 2026-12-16
Studio supervised replay software stop is a different, scoped session record.

## 1. Deliverables

| Package | Role |
|---|---|
| `jcheng_system_core` | Pure-Python mock core: config, safety state machine, leases, arbitration, mock hardware, guard, gateway, evidence, scenarios, skill-intent intake, Cartesian kinematics, cell-transport client, state-relay config |
| `jcheng_safety` | Safety diagnostic CLI |
| `jcheng_authority` | Lease diagnostic CLI |
| `jcheng_motion` | Arbiter diagnostic CLI |
| `jcheng_hardware` | Mock hardware CLI + read-only bus bridge (`readonly.py`) |
| `jcheng_gateway` | Mock HTTP gateway entry point |
| `jcheng_guard` | Publisher-allowlist diagnostic |
| `jcheng_testkit` | S1–S17 scenario runner |
| `jcheng_telemetry` | Read-only telemetry cache, read-only gateway, preflight, evidence, short probe, `jcheng_state_relay` (domain 0/41 -> 42 `RobotState` copy) |
| `jcheng_runtime` | M5.1 ROS transport: lease/safety/validation services, `ExecuteMotion` action, stop latch (mock); teleop and `/jcheng/intent/skill` subscribers |
| `jcheng_vendor` | M5.2 supervised ArmPi hardware runtime (single joint/gripper, `/servo_controller`, bus verification); PiPER X CAN protocol, follower bridge, trajectory executor (`JOINT_TRAJECTORY` + `JOINT_STEP`), HTTP/DDS gateway surfaces |
| `jcheng_moveit` | M6 S17 plan-only goal construction/validation; does not execute MoveIt |
| `jcheng_vmr_bridge` | VMR AMR chassis: read-only telemetry + opt-in (`JCHENG_ENABLE_VMR`) gated twist executor, disabled by default; pure C++ bound/deadman guard tested on every build |
| `jcheng_bringup` | `mock_stack`, `readonly`, `motion_mock` and `motion_vendor` launch files |

### 1.1 Deployment images and profiles

The ArmPi Ultra runtime spec, flatten/publish scripts and the published
`armpi-ultra:flatten-20261125` image (7.1 GB, `linux/arm64`, digest
`sha256:d4e6f3901f1c43e08f4018ff7f7b55dec21b2955dba8b98404a440a1f89df15f`)
are in [`deploy/armpi-ultra/`](deploy/armpi-ultra/README.md). The flatten and
rebuild acceptance is in
[`docs/ACCEPTANCE-20261125.md`](deploy/armpi-ultra/docs/ACCEPTANCE-20261125.md).

The fixed-cell PiPER X deployment is in [`deploy/piper-cell/`](deploy/piper-cell/README.md):
a read-only CAN profile (the leader never receives a command frame) and a
separate, manual-start HTTP gateway unit. The gateway is never enabled at boot
and needs an operator arm, a lease and an `Idempotency-Key` before any motion.

The dual NERO host has a CAN profile in [`deploy/nero-cell/`](deploy/nero-cell/README.md):
interface names fixed by adapter serial and automatic 1 Mbps bring-up. It sends
no CAN frame, and this repository has no NERO motion backend.

## 2. Architecture

```text
HTTP client
  → jcheng_gateway (token / rate limit)
  → jcheng_system_core.MotionArbiter
      → LeaseManager
      → SafetySupervisor
      → HardwareBridge (mock or vendor)
      → EvidenceStore
```

- Only the hardware bridge publishes commands. Nothing detects a foreign
  publisher at runtime (S9).
- Completion comes from a bus read, not from the command cache; a bus failure
  latches `UNKNOWN`.
- The contract hash is pinned to interfaces v0.9.0:
  `sha256:e2688e9370382127d5886f3d50bfae37caed244a1eb8ce24cf27e94be44cd74f`.

### 2.1 M4 read-only chain

```text
vendor nodes (domain 0)
  ├─ /controller_manager/joint_states  → truth=commanded
  ├─ /ros_robot_controller/battery
  └─ /ros_robot_controller/bus_servo/get_state (GetBusServoState, read-only position)
        → jcheng_telemetry (domain 0)
            → /jcheng/telemetry/state (RobotState)
            → /jcheng/telemetry/safety (SafetyState, read-only view)
            → 127.0.0.1 read-only HTTP gateway (GET only)
```

- Only `RobotState`/`SafetyState` are published; no command publisher exists.
- Only `GetBusServoState` is called with `get_position=1`; servo IDs 1..6 in
  strict order.
- No serial/device access, no vendor-container restart, no enable, lease or
  motion.
- The M4 telemetry runs in domain 0; domain 41/42 bridging is prepared but not
  implemented.

### 2.2 M5.1 ROS transport (mock)

```text
HTTP/CLI client
  → /jcheng/authority/*_lease        (LeaseManager)
  → /jcheng/safety/validate_motion   (SafetySupervisor, validation only)
  → /jcheng/safety/{arm,disarm,reset,get_state}
  → /jcheng/motion/execute           (ExecuteMotion action)
      → MotionArbiter → MockHardwareBridge
  → /safety_stop (Bool, true)        → STOP_LATCHED
```

- Default state is `DISARMED`; arming needs a checklist and confirmation
  phrase.
- Motion requires a valid lease; missing, expired, preempted or revoked leases
  are rejected.
- `ValidateMotion` validates only; it does not execute or publish.
- `/safety_stop=true` latches immediately and rejects new commands.
- M5.1 uses `MockStack` only: no vendor command publisher, no write service, no
  device access.
- M5.2 adds the `/servo_controller` bridge; the single joint and gripper passed
  core hardware acceptance. The gripper uses timed completion plus bus
  evidence; the arm keeps the ±8 pulse tolerance.

### 2.3 Fixed-cell PiPER X path

```text
operator over an SSH tunnel
  → 127.0.0.1:8768 (token, enable_motion, DISARMED at start)
  → PiperStack → LeaseManager / SafetySupervisor
  → PiperCanBridge (follower channel only)
  → PiperTrajectoryExecutor → SocketCAN (the configured can_interface)
```

- The leader channel is a read-only teach input; no command frame is sent to it.
- `/v1/motion/execute` accepts `JOINT_TRAJECTORY` and `JOINT_STEP`; `/v1/motion/stop`
  returns `request_accepted` / `physical_stop=unverified`.
- A `JOINT_STEP` resolves to a measured-start, single-target move at
  `duration_s` and runs the same `HardwareAuthority.validate_arm` gate
  (contract, lease, armed, fresh measured state, duration and the 0.08 rad
  start-state window; the profile envelope is a clamp boundary, not a veto
  since 2026-12-02). `GRIPPER` stays rejected because the bridge
  never enables motor 7. The 0.08 rad window caps one step even though the
  profile allows `max_step_rad: 0.35`.
- `jcheng_piper_runtime` adds a domain-41 `ExecuteMotion` + authority/safety
  service surface, but it is offline only: no launch, unit, deploy or hardware
  run, and the DDS gate stays denied by default. Its goal handler accepts
  `JOINT_TRAJECTORY` and `JOINT_STEP` as well.
- The gateway process is on domain 41 and joins no capability/vendor motion
  graph; the HTTP server is loopback-only. The `piper_web`/`piper-capture`
  process is a second CAN writer and must be stopped before an armed session.
- The 2026-12-03 P5 host is opt-in: with `servo_stream_target` set and an
  operator lease held by `servo_stream_holder`, `piper_gateway_node` runs the
  20 Hz `ServoStream` in-process, takes the measured state from the executor's
  bus-verified `measured_positions` and stops (latched) on a lost lease, a
  latched safety, a refused setpoint or an exhausted hold budget. HTTP
  arm/lease and `/v1/motion/stop` remain the only admission surface; the host
  never arms or leases. No 20 Hz hardware run has been made.

### 2.4 Capability-plane skill intent (mock)

```text
jcheng-learning policy (domain 42)
  → /jcheng/intent/skill (SkillIntent, best effort depth 1)
      → jcheng_runtime SkillIntake
          → contract / source / model hash / profile hash / seq checks
          → active arm lease lookup (the policy holds none)
          → bounded multi-joint JOINT_STEPs at 10 Hz
          → MotionArbiter → the existing safety/guard/evidence path
```

- The intent is a proposal, not motion authority: `SkillIntent` carries no
  lease, and the intake rejects it with `NO_LEASE` when no authorized arm lease
  is active.
- Each tick clamps the target to `max_velocity * step_period` from the measured
  state; deadman expiry aborts without latching, an explicit `/safety_stop`
  latches.
- `skill_allowed_models` is a comma-separated policy-card hash allow-list;
  empty rejects all. Gripper positions are validated but not executed.
- This path is mock/simulation only. The domain-42 state relay exists but is
  not deployed; the camera relay lives in `jcheng-perception`, and the learning
  node's camera-key binding is a deployment decision.

### 2.5 Cell-target transport MVE (offline)

`jcheng_system_core.kinematics` is a ROS-free Cartesian-to-joint planner, and
`deploy/piper-cell/transport_mve.py` is its first end-to-end consumer: a
top-camera planar target becomes a base-frame TCP hover goal, the planner emits
a bounded `JOINT_TRAJECTORY`, and the system gateway validates it (and executes
it only with `--execute` plus the confirmation phrase). The client reads the
measured state, acquires and releases an arm lease, and prints the post-execute
bus-FK TCP error. No hardware session has run; the gateway round trip is tested
against the in-process PiPER stack with a fake bridge.

### 2.6 VMR AMR base bridge (read-only telemetry verified)

`jcheng_vmr_bridge` adapts the VMR chassis network RPC to the system base path.
`vmr_telemetry` publishes odom, chassis pose, battery, diagnostics and laser
points on domain 42; `vmr_base_executor` consumes `/jcheng/base/exec`
(`TwistStamped`) and is disabled by default. `jcheng_base` keeps
`base_bridge=unavailable` by default and has no launch file that enables it.
The executor adds its own bounds, frame check and a 300 ms deadman on top of
the system authority's lease/deadman/limits; it does not validate leases and
the exec topic must have no other publisher. The pure C++ `vmr_twist_guard` and
its gtest suite are built on every CI run; the SDK nodes require
`-DJCHENG_ENABLE_VMR=ON` and `VMR_SDK_ROOT`. See
[`docs/VMR-BRIDGE.md`](docs/VMR-BRIDGE.md).

## 3. Requirements

- ROS 2 Jazzy on Ubuntu 24.04 (ecosystem baseline since 2026-12-02). The
  legacy ArmPi Ultra Humble container is frozen and unsupported.
- Python ≥ 3.12, `pytest`, `PyYAML`.
- No hardware for the mock and read-only offline paths; the vendor path requires
  the robot and separate authorization.

## 4. Quick start

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src
source install/setup.bash

# 699 offline tests (core, scenarios, read-only, vendor, PiPER mock, SERVO, streaming, jobs, OCU faults, RSH, lockfile, gateway holder)
python3 -m pytest -q

# ROS transport tests (needs a built interfaces v0.9.0 + ROS install):
# 28 passed / 2 skipped locally on Jazzy, 2026-11-30 (interfaces v0.5.0)
python3 -m pytest -q tests_ros

# M5.1 mock runtime (lease, safety, validation, action; no hardware)
ros2 launch jcheng_bringup motion_mock.launch.py root:="$PWD"

# S1–S17 (14 pass / 3 skipped)
ros2 run jcheng_testkit jcheng_scenarios --root . \
  --out e2e/reports/m3-mock.json

# S1–S17 on another robot profile (piper_x: 13 pass / 4 skipped;
# S14 is base-only and skipped for a fixed-cell profile)
ros2 run jcheng_testkit jcheng_scenarios --root . --robot piper_x \
  --out e2e/reports/20261129_v2_mock_scenarios/scenarios.json

# Short read-only probe (mock; no robot)
ros2 run jcheng_telemetry jcheng_readonly_probe \
  --root . --duration-s 3 --interval-s 0.2 \
  --out e2e/reports/m4-readonly.json \
  --evidence e2e/reports/m4-readonly.jsonl

# Copy read-only RobotState to the capability domain 42 (M3 learning node)
ros2 run jcheng_telemetry jcheng_state_relay --config configs/state_relay.yaml
```

The mock gateway needs a token:

```bash
ros2 run jcheng_gateway jcheng_gateway --port 8766 --token "<secret>"
# or
ros2 launch jcheng_bringup mock_stack.launch.py token:="<secret>"
```

Mock gateway endpoints: `/v1/health`, `/v1/contract`, `/v1/state`,
`/v1/safety`, `/v1/leases`, `/v1/motion/validate`, `/v1/motion/execute`,
`/v1/motion/stop`, `/v1/capabilities`, `/v1/events`.
Read-only gateway endpoints: `/v1/health`, `/v1/contract`, `/v1/state`,
`/v1/safety`, `/v1/battery`, `/v1/topics`, `/v1/cameras`, `/v1/tf`,
`/v1/events`. Every non-GET method returns 403; there are no motion, lease,
arm or reset routes.

Both gateways also expose a read-only WebSocket stream at `/v1/ws/state`
(Bearer token required). After the upgrade the server sends one `hello`
envelope, then `state` and `safety` envelopes at about 10 Hz using
`jcheng-interfaces/schemas/ws/jcheng-ws.v1.json`. Client ping is answered with
pong; client close ends the stream; other client data is ignored. The stream
has no lease, motion, event or write path.

## 5. Safety boundary

- Default `DISARMED`; arming requires an operator, checklist and confirmation
  phrase.
- Stale state, a latched stop, a profile/contract-hash mismatch, a missing
  lease, an unauthorized publisher or a bus failure is rejected or latched.
- Stop is a software stop, not an emergency stop.
- The PiPER stop path holds at the measured pose for 0.5 s; the vendor
  `emergency_stop` frame is a fallback only. On 2026-11-29 the e-stop path
  entered EMERGENCY_STOP/STANDBY and the arm sagged about 34° on j4/j5, so a
  non-normal `arm_status` or unexpected `ctrl_mode` now latches `SAFETY_FAULT`
  instead of reporting `DISARMED`.
- An external physical E-stop may send CAN `0x150=0x01`; the host labels
  `arm_status=0x01` as `supplementary stop (non-certified, not a safety
  function)`, latches it, and never auto-sends `0x150=0x02` or `0x471`. The arm
  can sag; recovery is manual.
- The current field button is a self-made direct 24V power cut (owner-stated,
  unverified): it is not the CAN `0x150` path, has no known rating and is not
  certified. Pressing it removes power; the unbraked arm can drop.
- The vendor host `急停` button / `arm_status=0x01` state, teach/mode switching
  and motor enable/disable are software/mode stops, not safety E-stops; they
  do not remove power and are not a PL/SIL claim.
- The 2026-11-30 deployed Orin gateway copy still had the old quick-stop plus
  re-send-target path (`piper_hold_pose` absent). It must be redeployed from a
  commit that contains the stop fix, rebuilt and restarted before any supervised
  motion; the session checklist checks this (`docs/TRANSPORT-MVE-SESSION.md`).
- A `JOINT_STEP` is a real motion command, not a preview: it needs the same
  lease, armed state, fresh measured state and stop latch as a trajectory, and
  the 0.08 rad start-state window effectively caps one step.
- The platform has no e-stop, brake, independent encoder or self-collision
  model.
- The M4 read-only chain has no command publisher, write service or device
  access.
- `/controller_manager/joint_states` is labelled `commanded` and is not a
  completion source.
- Every real-robot motion requires separate, explicit on-site authorization.

## 6. Validation status

| Claim | Status | Evidence |
|---|---|---|
| Mock scenarios S1–S17 (required) | Verified (L2–L3) | 14 pass, 3 skipped; `e2e/reports/m3-mock.json` |
| Read-only integration writes nothing | Verified (L5) | 30 min, 1799/1799 `measured`, `writes=0` |
| Mock ROS lease/safety/action/stop | Verified (L2–L3) | 5 `tests_ros`; CI `m5-mock` |
| Supervised joint/gripper motion | Verified, core (L5) | 505 vs 512 pulses; gripper 183→645 / 647→183 |
| S13 replay decisions | Verified (L4) | 21/21; validate mean 0.0166 ms, p95 ≤0.0352 ms |
| S17 plan-only construction | Verified (L1) | `test_moveit_plan_only.py` |
| Real MoveIt plan-only (S17) | Verified (L5) | 2026-11-25: `SUCCESS`, 8-point plan, 0 controller servers, no command topics |
| Skill-intent intake core + runtime subscriber | Verified, mock/simulation (L2) | `tests/test_skill_intake.py` (17), `tests_ros/test_teleop_runtime.py` (6); `docs/SKILL-INTAKE.md`; no hardware |
| Domain-42 state relay (0/41 -> 42) | Verified, local Jazzy (L1) | `tests/test_state_relay.py` (6), `tests_ros/test_state_relay.py` (3); deployment Unverified; `docs/STATE-RELAY.md` |
| Cartesian planner and cell-transport MVE client | Verified, offline (L1–L2) | `tests/test_kinematics.py` (10), `tests/test_transport.py` (9); gateway round trip uses a fake bridge; no hardware session |
| PiPER HTTP gateway start (Orin) | Verified, read-only (L5) | 2026-11-29: unit `active`, `/v1/health` 200, `DISARMED`, `/v1/state` fresh, tx unchanged; `deploy/piper-cell/evidence/20261129_gateway_start/` |
| First system-layer supervised PiPER trajectory | Partially verified (L5) | 2026-11-29: joint2 0→+0.02→0 rad, `COMPLETED`, `bus_verified=true`; one arm, one trajectory; no pick-and-place, stop latency, gripper or DDS runtime |
| R38 small-range calibration | Partially verified (L5) | j2 ±2°, j3 ∓2°, j4 ±2° tracked 1:1, settle 0.003–0.084°; extremes, velocity/acceleration and gripper unmeasured |
| PiPER `JOINT_STEP` executor and domain-41 goal | Verified, mock (L1) | `tests/test_piper_executor.py` (14), `tests_ros/test_piper_runtime.py` (6); one real 3.0 s step aborted mid-motion, physical recovery pending |
| PiPER domain-41 runtime and stop-path fix | Offline only | `tests_ros/test_piper_runtime.py`, mock hold/fallback/fault tests; no clean hardware run |
| PiPER supplementary external stop (non-certified) | Offline only | `tests/test_piper_supplementary_stop.py`, `tests/test_piper_gateway_stack.py`, `tests/test_piper_executor.py`; `docs/PIPER-EXECUTOR.md` §6.2; no hardware, no certification |
| R3 timed-segment streaming executor, chain intake, measured completion and R3f primitives | Verified, offline/mock (L1–L2) | `ros2_ws/src/jcheng_rt_executor/`; `tests/test_streaming_session.py`; `tests_ros/test_streaming_loopback.py`; no production runtime or hardware |
| PiPER SERVO (bounded step + non-blocking executor) | Verified, mock (L1); five supervised L5 sessions (2026-12-02) | `tests/test_servo.py`; `tests/test_piper_servo.py`; `deploy/piper-cell/evidence/20261202_servo_minimum/`; no fused target in these five |
| Two-view fused Cartesian servo | Partially verified, one L5 run (2026-12-02) | 100/100 setpoints, median 5.0 Hz, settled 0.84 mm / 0.16 deg; producer <5 Hz; `deploy/piper-cell/evidence/20261202_servo_fused/` |
| 10 Hz live SERVO with the command clamp | Partially verified, one L5 session (2026-12-03) | 300/300 setpoints on two runs, pos_err p95 8.7 / 10.7 mm; tick p95 144-150 ms with the co-located producer, 102.2 ms without; `deploy/piper-cell/evidence/20261203_servo_10hz/` |
| P5 in-process 20 Hz SERVO stream (core + gateway host) | Verified, offline/mock (L1) | `tests/test_servo_stream.py` (9), `tests/test_piper_servo_host.py` (10); no 20 Hz hardware run; `docs/SERVO-STREAMING.md` |
| Historical-experience regression harness | Verified, offline/mock (L1) | `scripts/historical_regression.py`; `tests/test_historical_regression_fixture.py`; `evidence/20261203_historical_regression/`; not a production gate |
| Operator jaw-centre offset for the grasp MVE | Verified, offline (L1) | `--target-offset-cell-y` default 0.0; `tests/test_grasp_mve.py` |
| VMR telemetry (read-only) | Verified, read-only (L5, 2026-12-03) | topics live on the Orin; two persistent chassis exceptions; `docs/VMR-BRIDGE.md`; no motion |
| VMR gated twist executor and base bridge | Built, never enabled (L1-L2) | `vmr_twist_guard` 6/6 on x86 and Orin; 4 `tests_ros/test_base_bridge.py`; opt-in accept-path probe; no SDK motion |
| Joint-deviation abort 0.8 deg | Verified in one supervised Orin session (L5, 2026-12-04) | recover 8 s, close 56.3 mm (gate 56.0-59.5), lift `COMPLETED`; commit #152; no evidence bundle |
| Parameterised settle tolerance | Verified, offline (L1) | `settle_tolerance_deg` on stack/gateway; `JCHENG_PIPER_SETTLE_TOLERANCE_DEG` override; `tests/test_piper_gateway_stack.py`, `tests/test_piper_executor.py` |
| Contact-aware soft seat / home-after-seat | Implemented, offline only; hardware Unverified | `deploy/piper-cell/grasp_mve.py --soft-seat/--home-after-seat`; no unit test or hardware run |
| Rate-limited streaming frame is terminal | Verified, offline/mock (L1) | `tests/test_stream_rate_limit_terminal.py` |
| R4 generation-bound leases and classified stops | Verified, offline/mock (L1) | `tests/test_generation_leases.py`; `tests/test_safety.py`; `docs/SAFETY.md`; contract v0.8.0; no hardware |
| PiPER safety freshness and stop lifecycle | Verified, offline/mock (L1) | per-field feedback receipt validation, stop-before-write ordering, stop-hold guards; `tests/test_safety_freshness.py`, `tests/test_piper_stop_safety.py`; hardware stop latency Unverified |
| RSH Generation-1 hardening | Complete, offline/mock (L1); merged in #159; real-robot safety Unverified | fail-closed reset, measured-state trust, DDS `enable_motion`, shutdown revoke, durable ledger; `tests/test_rsh0*.py`, `scripts/rsh_safety_regression.py`; `docs/RSH-20261206-G1-REPORT.md` |
| Contact-tolerant probe moves and classified `BLOCKED` | Verified, offline/mock (L1) | `tests/test_piper_executor.py` (BLOCKED without latch in the window, UNKNOWN with latch when disabled, fail-closed without a measured state); `contact_max_deg`, `contact_tolerant`; hardware Unverified |
| ROS-free pick-and-place job over a motion port | Verified, offline (L1) | `jcheng_system_core/jobs.py`; `tests/test_jobs.py`; injected port, no motion authority of its own |
| OCU-E1 fault injection and soak | Verified, offline/mock (L2) | 14/14 fault cases pass, 500-cycle soak 520/520 with no fd/thread growth; `tests/test_ocu_faults.py`; `scripts/ocu_fault_matrix.py`; `evidence/20261206_ocu_faults/`; no DDS, device or hardware e-stop |
| JCR-MMR-002 naming in AR5 docs/evidence | Complete, documentation only (L0) | #161; URDF provenance comments and execution-identity module; no behaviour change |
| D19 identity, R5 observation masks, R6 CAN health, R8 refill | Verified, offline/mock (L1) | `tests/test_execution_identity.py`, `test_observation_mask.py`, `test_can_health.py`, `test_refill*.py`; no runtime wiring |
| S14 base, full G8 | Unverified | Not run |
| S7 stale-state injection | Unverified | Not run on hardware |
| S9 runtime publisher detection | Not implemented | `PublisherGuard` only checked a constant and was removed on 2027-01-01 |

Three earlier gripper attempts, made under the exact ±8 pulse criterion before
the baseline timed-completion semantics were adopted, latched `UNKNOWN`
(170→183, 194→207, 640→620/619 pulses). The accepted result is the final run in
the table; the failed attempts are kept as history in
[M5 scope](docs/M5-SCOPE.md).

Full report: [ACCEPTANCE.md](ACCEPTANCE.md).

## 7. Related repositories

- [`jcheng-interfaces`](https://github.com/JCHENG-Robotics/jcheng-interfaces) — contract and hash.
- [`jcheng-manipulation`](https://github.com/JerichoCheng/jcheng-manipulation) — frozen `v1.0.0` baseline and design record.
- [`jcheng-ops`](https://github.com/JCHENG-Robotics/jcheng-ops) — health and recovery.
- [`.github`](https://github.com/JCHENG-Robotics/.github) — ecosystem roadmap, changelog and acceptance.

## 8. License

MIT; see [LICENSE](LICENSE). Third-party dependencies keep their own
licenses; the inventory is in [LICENSE-REVIEW.md](LICENSE-REVIEW.md).

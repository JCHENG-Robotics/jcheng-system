# Changelog

All notable changes to this project are documented here. Format based on
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); this project follows
[Semantic Versioning](https://semver.org/).

## [Unreleased]

- **2027-01-01 — PiPER gateway CAN interface is configurable.** The gateway and
  the DDS runtime no longer pin `can_follower1`. Each needs an explicit
  `can_interface` parameter or `JCHENG_PIPER_CAN_INTERFACE`; there is no default,
  and both refuse to start without it. `can_leader*` is still refused.
  **Breaking for deployments:** set the variable when running
  `deploy/piper-cell/install-piper-gateway.sh`. The build instructions now include
  `jcheng_rt_executor_msgs`, which `jcheng_runtime` needs. Offline tests only; no
  hardware run.

- **2027-01-01 — PiPER trajectory limits; PublisherGuard removed.** The PiPER
  executor clamps every `JOINT_TRAJECTORY` point and the measured start to the
  profile joint limits, as it already did for steps and servo targets (owner
  policy 2026-12-02: the envelope is a clamp boundary, not a veto).
  `PublisherGuard` is removed: it compared a constant that the bridge reported
  about itself, so it could never fail on hardware. Scenario S9 is now an
  explicit gap: foreign hardware publishers are not detected. Mock and offline
  tests only; no hardware run.

- **2027-01-01 — Remove over-defensive behaviour.** A full idempotency cache
  now evicts its oldest finished entry instead of refusing every new command
  until the executor restarts; the bound is 4096 entries, and only a table full
  of in-progress requests still refuses. The PiPER executor no longer repeats
  the checks `SafetySupervisor` already makes. NaN or infinite durations, which
  used to pass validation, are rejected (`tests/test_nonfinite_time.py`). The
  milestone gates drop file lists and repeated secret scans, and the CI jobs
  `m4-readonly` and `m5-vendor` no longer repeat the `m5-mock` tests. No motion
  limit, lease, stop or arming rule changed. Mock and offline tests only; no
  hardware run.

- **2026-12-28 — Dual NERO CAN profile**: adds `deploy/nero-cell/`, a udev rule
  that names the two USB-CAN adapters `can_arm1`/`can_arm2` by serial, a
  device-bound `nero-can@.service` that brings each one up at 1 Mbps, and an
  installer. Host configuration only; it sends no CAN frame and adds no motion
  path. Tests: `tests/test_nero_cell_can.py`.

- **2026-12-17 — Offline stop measurement parser (#171), offline only:** adds
  `scripts/stop_measurement.py`, an E10 draft helper separating `ui_trigger`,
  `gateway_accepted`, `backend_confirmed` and `physical_stop` with clock-id and
  declared-alignment checks, rejection reasons for missing events, negative
  durations, insufficient instrument resolution, missing post-stop displacement
  and duplicate trial ids, plus per-duration max/p95/mean aggregation against a
  configurable threshold (default 100 ms) with pass/exceeded/inconclusive
  verdicts. Tests: `tests/test_stop_measurement.py` (10 passed); fixtures in
  `tests/fixtures/stop_measurement/`; full offline suite 709 passed (local run
  2026-12-17), repository gate OK and `LOCK OK`. No ROS/DDS, device, CAN, serial,
  servo or hardware access; physical stop latency and E10 hardware measurement
  remain unverified.

- **2026-12-16 — Studio integration evidence.** [Studio #81](https://github.com/JCHENG-Robotics/jcheng-studio/pull/81) separately records one supervised PiPER X follower-arm replay and software stop on 2026-12-16 using System `9011a28` and the v0.9.0 contract. The hardware evidence covers that session. Physical e-stop, gripper or payload, UNKNOWN recovery and production deployment remain unverified.

- **2026-12-16 — Documentation sync through 2026-12-16**: records the offline
  HTTP gateway holder fix ([#168](https://github.com/JCHENG-Robotics/jcheng-system/pull/168))
  in the five-document set. No ROS/DDS, device, CAN or hardware run; the full
  offline suite is 699 passed (local run 2026-12-16), repository gate OK and
  `LOCK OK`. Real-robot safety and all motion claims remain unverified.

- **2026-12-16 — HTTP gateway binds a missing holder from the lease id**
  (offline only; no ROS/DDS, device, CAN or hardware run): found by the
  jcheng-studio v0.13 supervised replay preflight against the deployed v0.8.0
  gateway. The published v0.9 `MotionCommand` schema has no `holder` property
  and forbids additional properties, while `LeaseManager` requires a holder;
  `POST /v1/motion/validate` and `/v1/motion/execute` now derive an absent
  `holder` from `lease_id` before validation, matching the DDS runtime node's
  `_bind_holder`. An explicitly supplied mismatched holder is still rejected
  with `NOT_LEASE_HOLDER` and `require_holder` stays enabled. Tests:
  `tests/test_lease_holder.py`, `tests/test_piper_gateway_stack.py`; full
  offline test suite passed; repository gate OK.

- **2026-12-11 — ESS lock reconciliation and waiver integrity**
  ([#166](https://github.com/JCHENG-Robotics/jcheng-system/pull/166), offline
  only; no DDS, device, CAN, serial, servo or hardware motion):
  `locks/ecosystem.lock.yaml` pins `jcheng-applications`, `jcheng-studio` and
  `jcheng-teleop` at commits that declare `interfaces >=0.9,<0.10` and records
  their `sha256:e2688e93…` contract hash. `jcheng-mobile` keeps its truthful
  `>=0.8,<0.9` pin and `sha256:bbaf1edc…` hash under an explicit
  `interfaces_waiver` (reason, scope, evidence, null owner, review condition,
  `2027-06-30` expiry) instead of overclaiming 0.9. `tools/verify_lock.py`
  requires non-empty reason/scope/evidence/review/expiry fields, a present
  `owner`, a concrete `sha256:` contract hash and valid range clauses; it
  rejects null fields before coercion, matches a module checkout's declared
  hash/spec to the entry, and evaluates waiver expiry with `--as-of`
  `YYYY-MM-DD` (an invalid date is an error). Tests: 10 new lockfile tests;
  full offline suite 696 passed; repository gate OK; `LOCK OK`.

- Main now pins `jcheng-interfaces` v0.9.0 (`sha256:e2688e93…`) in [configs/contract.yaml](configs/contract.yaml) ([#162](https://github.com/JCHENG-Robotics/jcheng-system/pull/162), 2026-12-07).

- Naming: the AR5 execution docs, evidence, URDF provenance comments and the
  execution-identity module now use the `JCR-MMR-002` identity
  ([#161](https://github.com/JCHENG-Robotics/jcheng-system/pull/161),
  2026-12-07). Naming only; the touched code path is unchanged.

- Contact-tolerant probe moves and a classified `BLOCKED` outcome (2026-12-06,
  **offline/mock only**; [#156](https://github.com/JCHENG-Robotics/jcheng-system/pull/156)):
  `MotionCommand.contact_tolerant` (payload/hash only when set) and a
  `contact_max_deg` window on `PiperTrajectoryExecutor` (0 disables, forwarded
  by `PiperStack.build` and the gateway node) report `BLOCKED` with the measured
  pose for a blocked probing move inside the window, holding there without a
  stop latch. With the window disabled, or with no measured state, the
  `UNKNOWN` latch is unchanged (fail-closed). `grasp_mve._soft_seat` becomes the
  insert loop: 0.5 mm steps, 1 mm retreat on contact, ±2..6 mm spiral, and five
  contacts end in `INSERT_BLOCKED` with the tray still held. This reads contact
  from the deviation abort; it is not torque control. No hardware run.

- ROS-free pick-and-place sequence over a motion port (2026-12-06,
  **offline only**; [#156](https://github.com/JCHENG-Robotics/jcheng-system/pull/156)):
  `jcheng_system_core.jobs` expresses the proven `grasp_mve --stage run`
  sequence (pre-position, descend, close, close-travel gate, probe, lift, place
  hover, pre-insert, contact-aware insert, release/retreat) over an injected
  port supplied by the gateway (planner + arbiter) or a fake in tests. It adds
  no motion authority and touches no device; every command still passes the
  arbiter, lease, limits and stop latch. `tests/test_jobs.py`.

- RSH Generation-1 safety hardening (2026-12-06, **offline only; PR #159 merged**): fail-closed reset requires positive bus health
  (RSH-01); the measured-state check can no longer be disabled by a client flag
  (RSH-02); the vendor DDS surface requires `enable_motion:=true` in addition to
  the environment gate (RSH-03); gateway shutdown stops active motion and
  revokes authority, and a stop failure is reported as `FAILED` (RSH-04); a
  hardware safety-feedback interface with a fail-closed gate (RSH-05, interface
  only); a durable command ledger with restart/orphan handling (RSH-06). Adds
  `scripts/rsh_safety_regression.py`, the invariant registry and
  `docs/RSH-20261206-G1-REPORT.md`. No real robot motion, DDS, device or
  hardware E-stop was used. Real-robot safety and functional-safety
  certification remain unverified.

- OCU Generation-1 fault injection and soak (2026-12-06):
  `jcheng_system_core.faults` exercises 14 fault cases on the in-process
  `MockStack` (unauthorized motion, stale state, duplicate/out-of-order input,
  latency, disconnect, backend error, illegal transition, motion conflict,
  concurrent starts, cancel, emergency stop, process restart, exception
  authority) and a 500-cycle soak with memory/fd/thread checks. All 14 cases
  pass; the soak completes 520/520 outcomes (500 cycles + 20 warm-up) with no fd
  or thread growth. Adds
  `scripts/ocu_fault_matrix.py`, `docs/ocu/E1-FAULT-INJECTION.md` and the
  evidence bundle. No DDS, device, hardware e-stop or new motion path. The
  report also records six pre-existing safety gaps that were not changed here.

- Settle tolerance parameterised (2026-12-04): `PiperStack.build(...)` and the gateway
  accept `settle_tolerance_deg` (reviewed default **0.5**, forwarded to
  `PiperTrajectoryExecutor`; non-positive values are rejected). The executor class
  default is **0.8** after the abort relaxation below, and
  `JCHENG_PIPER_SETTLE_TOLERANCE_DEG` overrides either for a supervised session.
  Needed because a slow descent aborted at a j5 deviation of 1.17 deg with 0.5, and a
  session-local 0.8 still aborted at 0.84 deg while the TCP was 0.28 mm from target.
  `docs/SAFETY.md` §4 records the rule: raising it on site needs its own measured
  evidence.

- Joint-deviation abort relaxed 0.5 → 0.8 deg (2026-12-04): a grasp
  pre-position that reached its final target (max position error 0.01 mm) read
  exactly 0.50 deg and was reported `MOTION_OUTCOME_UNKNOWN`, so every pick
  aborted before the jaws could close. The six-joint servo sessions verify
  <0.0005 rad (0.03 deg), so 0.5 deg was not protecting the 3 cm grasp
  tolerance; 0.8 deg still catches a real stall. One supervised Orin session
  completed recover (8 s step), a 56.3 mm close (gate 56.0-59.5 mm) and a
  `COMPLETED` lift. No evidence bundle or repeat.

- Contact-aware soft seat and home-after-seat (2026-12-04):
  `grasp_mve.py --soft-seat` descends toward the seat in `--soft-steps` small
  `JOINT_TRAJECTORY` moves and retreats without releasing the gripper when a
  step is not `COMPLETED` (the executor's deviation abort is read as contact).
  This is contact-aware compliance, not torque control. `--home-after-seat`
  lifts to z=0.20 after the retreat and sends one trajectory back to the pose
  measured at `--stage run` entry (or `--home-joints`), duration <= 29 s. Code
  only; no unit test or hardware run.

- In-process servo stream host (2026-12-03, P5): `piper_gateway_node` can
  host the 20 Hz loop with `servo_stream_target` (opt-in; the operator lease
  named by `servo_stream_holder` starts it, HTTP arm/lease and
  `/v1/motion/stop` stay the admission surface). `PiperServoStreamHost` reads
  the target JSON seam, takes the measured state from the executor's
  bus-verified `measured_positions`, runs `ServoStream` at 20 Hz and ends with
  a latched stop on a lost lease, a latched safety, a refused setpoint or an
  exhausted hold budget. `deploy/piper-cell/servo_stream_lease.py` is the
  arm+lease helper (never sends a setpoint). Per-tick evidence JSONL via
  `servo_stream_log`; runbook and acceptance in `docs/SERVO-STREAMING.md`.
  Tests: `tests/test_piper_servo_host.py` (10).
- SERVO streaming core (2026-12-03, P5): `jcheng_system_core.servo_stream`
  is the ROS-free 20 Hz loop core for the in-process servo path — one step per
  tick, a target-age hold (one hold command per episode), a command delta clamp
  against the last commanded target (0.025 rad = the executor step at 0.05 s /
  0.5 rad/s, so the gateway STEP_LIMIT cannot be tripped), and fail-closed
  REJECTED/STOPPED outcomes. `docs/SERVO-STREAMING.md` records the 2026-12-03
  domain-42 data-plane map and the remaining wiring (executor sink, timer host,
  acceptance). Tests: `tests/test_servo_stream.py` (9).
- Historical-experience regression harness (2026-12-03): `scripts/historical_regression.py`
  and `docs/HISTORICAL-REGRESSION.md` add smoke/regression/full levels over the
  immutable external JCR-MMR-002 motion corpus. It runs through the ROS-free
  `MockStack`/`MockStreamingBridge` only, keeps the 0.08 rad start-distance
  rule, records episode ids and a manifest SHA-256 instead of raw data, and is
  **not** a production gate. Evidence: `evidence/20261203_historical_regression/`;
  CI fixture `tests/test_historical_regression_fixture.py`.
- Operator jaw-centre offset for the grasp MVE (2026-12-03):
  `deploy/piper-cell/grasp_mve.py --target-offset-cell-y` (default 0.0) exposes
  the cell-y offset the 2026-12-02 session applied by hand to centre the jaws.
  Default 0.0 preserves the old behaviour. Tests: `tests/test_grasp_mve.py`.
  `docs/PIPER-MAINLINE-STATUS.md` records the mainline evidence and the open
  blockers (no motion authorization).
- `jcheng_vmr_bridge` (2026-12-03): VMR AMR telemetry node (odom, map pose,
  battery, diagnostics, laser points, `map->odom->base_link` TF) and a gated
  twist executor. The SDK nodes are opt-in via `-DJCHENG_ENABLE_VMR=ON` plus
  `VMR_SDK_ROOT`; the pure C++ `vmr_twist_guard` (bounds + deadman) and its
  gtest build everywhere. The executor is disabled by default, rejects
  non-finite/over-limit/wrong-frame commands, and stops on deadman expiry or
  shutdown. It does not validate leases; `jcheng_base` does.
- `vmr_telemetry` gained `publish_tf` (default true). Setting it false keeps
  the telemetry topics but lets another node own `odom -> base_link`, which is
  required when comparing ICP odometry with the chassis odometry on one host.
- `tests_ros/test_base_accept_path.py` (2026-12-03, opt-in via
  `JCHENG_RUN_ACCEPT_PATH=1`): injects the gateway's LeaseManager into
  `jcheng_base`, asserts an accepted envelope reaches the exec topic as a
  bounded twist, a stop yields a zero twist, and a released lease cannot.
### Fixed

- A rate-limited stream frame is terminal (2026-12-03): a `MotionRejected`
  raised by the per-source rate limiter in the streaming path now completes the
  active motion as `ABORTED` and clears it, instead of returning a soft
  `REJECTED` that left the motion alive and let `finish()` report `COMPLETED`
  after a command gap. Tests: `tests/test_stream_rate_limit_terminal.py`.
- `jcheng_base` logged accepted and rejected intents from a single source line
  with two severities; rclpy raises `Logger severity cannot be changed between
  calls`. Split into separate call sites. Found by the accept-path probe.
### Changed

- Refreshed `locks/ecosystem.lock.yaml` to the Wave C/D tag commits:
  applications 0.2.0, studio 0.11.0 and teleop 0.4.0. `tools/verify_lock.py`
  reports `LOCK OK`; interfaces stays at `v0.8.0` / `bbaf1edc...`.
- Servo client step clamp (2026-12-03): each setpoint is now clamped against
  the last *commanded* target (`--max-command-delta-deg`, default 2.5 deg,
  below the gateway 0.05 rad STEP_LIMIT) instead of trusting the measured
  state alone, and the next tick's `current` comes from the bus-verified
  `measured_positions` of the execute response (`--state-every` now defaults
  to 10, a periodic /v1/state resync). The 2026-12-03 P4 run completed 61/62
  setpoints, then tripped `REJECTED STEP_LIMIT 0.064 rad > 0.050` at tick 62
  when the moving target first saturated the 2 deg step: the state read lagged
  the previous command by ~1.8 deg, so the new target landed 3.64 deg from the
  last command. Tests: clamp bounds, no-op small steps, free first tick,
  bus-verified state reuse.
- Servo client robustness (2026-12-03): the Cartesian servo session client
  now releases its lease in the `finally`, including the exception path, so a
  crashed run no longer leaves `LEASE_CONFLICT` for the next; it paces gateway
  requests below the 20 req/s cap (`--max-requests-per-second`, default 18)
  and retries `429/502/503/504` with a bounded backoff. The 2026-12-03 P4
  attempt got `429 RATE_LIMITED` after 10 ticks at 10 Hz (`state + execute`
  per tick) and `409 LEASE_CONFLICT` on the retry; `--state-every 2` keeps a
  10 Hz tick at 15 req/s. Tests: rate-limiter pacing, 429 retry, no retry on
  403.
- Ecosystem baseline `2026.12.3` (2026-12-02): the toolchain moves from
  Humble/Ubuntu 22.04/Python 3.10 to Jazzy/Ubuntu 24.04/Python 3.12, and all
  system CI jobs build in `ros:jazzy-ros-base`. The frozen ArmPi Ultra robot
  pin is retained as evidence only; it is not a supported runtime target.
- `jcheng-mobile` 0.2.0 is admitted as a locked module at
  `jcheng-interfaces >=0.8,<0.9` (commit `5ed368e`). Mobile publishes base
  intent only; the system lease, deadman, limits and stop latch still decide.
- `scripts/humble_ci.sh` is renamed to `scripts/ros2_ci.sh` and now runs the
  same gates in `ros:jazzy-ros-base`.
- `HardwareAuthority` gained a `twist` base output mode next to `duty`
  (2026-12-03): it validates the intent's `linear_x/linear_y/angular_z`
  against `max_base_linear_mps`/`max_base_angular_rps` (tightened by
  `duty_limit`) and calls `bridge.publish_base_twist`. `zero_base` sends a
  zero twist in that mode. Duty mode is unchanged.
- `jcheng_base` gained `base_bridge=unavailable|ros_twist` (default
  `unavailable`) and publishes the gated velocity as `TwistStamped` on
  `exec_topic` (`/jcheng/base/exec`). The node remains disabled by default.
- Owner decision 2026-12-04: mobile owns Nav2 and the TF tree on the Ti5/VMR;
  the chassis is the executor and its own map navigation is not used for
  autonomous goals. `vmr_telemetry.launch.py` now defaults to
  `publish_tf=false` and `publish_map_odom=false`; the chassis pose remains a
  read-only cross-check topic.

## [0.3.0] — 2026-12-03

### Changed

- Regenerated `locks/ecosystem.lock.yaml` for the 2026-12-03 baseline: the
  `jcheng-applications`, `jcheng-studio` and `jcheng-teleop` commits now point at
  `origin/main` instead of older ancestors. `tools/verify_lock.py` reports
  `LOCK OK`; no contract hash, toolchain or runtime behaviour changed.
  (REVR-01 B-03.)

### Added

- Two-view Cartesian servo client and its first fused hardware run
  (2026-12-02): `deploy/piper-cell/servo_cartesian_session.py` is the
  operator-side session client for the supervised fused-target servo runs. It
  reads one `servo_target.v1` cell-frame target and the live measured state,
  runs the ROS-free `jcheng_system_core.servo.compute_step` control law and
  posts bounded `SERVO` pose setpoints through the loopback gateway. `--live`
  re-reads the target file every tick so a perception producer can refine it
  while the arm moves; a rejected control-law step, a non-`COMPLETED` setpoint
  or a latched safety stops the stream and requests the software stop. The
  first fused run completed 100/100 setpoints at a median 0.1998 s tick
  (5.0 Hz), settling at 0.84 mm / 0.16 deg with the two-view weights top 0.30
  / wrist 0.70; a second probe hit `STEP_LIMIT` (0.052 rad) at 2.0 deg/tick,
  so the next session uses 1.8 deg/tick. One run, not a repeatability claim;
  the producer's average update rate stayed below 5 Hz. Evidence:
  `deploy/piper-cell/evidence/20261202_servo_fused/`. The perception side is
  PR #50 (squash `7108efe`).

- R8d refill loopback (2026-12-02): `tests/test_refill_loopback.py`
  drives `RefillState` with the learning envelope dict shape and checks the
  decision ACK shape (first chunk, replace-future, blocked cross-observation,
  horizon expiry, stopping, post-consume accept). 1 end-to-end scenario; no
  cross-repo import, executor wiring or hardware.
- D16/D41 ROKAE RT backend (2026-12-02): separate `RokaeRtBackend` under
  `JCHENG_ENABLE_ROKAE_RT` (default OFF). `start()` powers on, selects RT mode,
  executes the impedance/position plan, runs a 1 kHz callback that emits the
  latest pushed command and snapshots measured q/dq/tau; `push`, `hold`,
  `stop`/`emergency_stop` power off; `state()` falls back to the last NRT q0
  until the first RT sample, never zeros. Hardware evidence: 1 s hold,
  valid=127/quality=1, J1 ~−0.86°, then power off. No lease/authority or
  trajectory integration. `docs/ROKAE-RT-BACKEND.md`.
- R8a refill identity and replace-future state (2026-12-02):
  `jcheng_system_core/refill.py` binds a chunk to `observation_id`,
  `event_generation`, `observation_stamp` + `horizon_ms` and
  `continuous_refill`. It rejects stale generations, cross-observation
  generations, expired/too-long horizons, oversized chunks and refills during
  a terminal/stopping session. A continuous refill replaces only the
  unconsumed future and reports `replaced_steps`; the ACK carries the actual
  accepted step count. 12 tests; no executor wiring, no contract change, no
  hardware. `docs/REFILL.md`.
- D16/D41 ROKAE impedance sink + backend plan storage (2026-12-02):
  SDK-free `RokaeRtApi`/`RokaeImpedanceSink` seam, and
  `RokaeBackend::configure_impedance()` validates/stores the site plan without
  enabling RT. `start()` still refuses; diagnostics expose
  `impedance_configured`/`impedance_calls`. CTest `rokae_impedance_sink`; no
  SDK/RT/motion. `docs/ROKAE-IMPEDANCE-SINK.md`.
- R6 CAN health and non-blocking TX (2026-12-02): `jcheng_vendor/can_health.py`
  classifies bus-off, restart, RX overflow, TX would-block, short write and
  fatal errno into `ready/degraded/bus_off/failed`. TX is gated before the
  socket call; would-block returns immediately instead of retrying; fatal
  errors require a 0.25 s backoff and an explicit `PiperControlBus.reopen()`.
  A valid RX frame clears `degraded`; `PiperCanBridge.can_health` exposes the
  snapshot. 11 tests with injected socket errors; no hardware, and
  `CAN_RAW_ERR_FILTER`/kernel timestamps remain follow-ups.
  `docs/CAN-HEALTH.md`.

- R5 observation masks (2026-12-02): `jcheng_system_core/observation_mask.py`
  separates `available_chains` (observed), `required_chains`, `complete`
  (`required ⊆ available`) and `authorized_action_chains` (lease-authorized and
  observed). `blocked_action_chains` distinguishes "not allowed" from "not
  seen"; unknown/duplicate chains and non-arm scopes fail closed. This is the
  internal mock for C3; `docs/OBSERVATION-MASK.md` records the proposal and the
  rule that `complete` is not authorization. 10 tests; no contract change, no
  runtime wiring yet.
- D16/D41 RT impedance hardware probe (2026-12-02): optional ROKAE-only
  `rt_impedance_hold_probe` executes the repository plan/executor against the
  real RT controller, holds the current q0 for ~1 s, then `stopMove`/power off.
  Not built in the default CI and never automatic; field evidence J1 ~0.95° sag
  in 1 s at site stiffness. `docs/IMPEDANCE-HARDWARE-PROBE.md`.
- D19 execution identity/recovery primitives (2026-12-02): `ExecutionId`
  stores uint64 ids as canonical decimal TEXT (0..2^64-1) instead of SQLite
  INTEGER, and `assess_uncertain_lease_recovery()` requires exact record/
  execution ids, terminal + measured + quiet evidence, joint delta <=0.02 rad,
  no other open execution and a sha256 receipt. 8 tests; not wired to
  authority/storage yet. `docs/EXECUTION-IDENTITY.md`.
- D16/D41 impedance profile guard (2026-12-02): `robot-profile.v2`
  `ethernet_arm` `rokae_xcore` backends now validate `joint_impedance` at load
  — `confirmed=true`, 7-axis stiffness `>0` with J1–J4=3000 / J5–J7=300 Nm/rad
  ceilings, all-zero damping = controller default (otherwise strictly
  positive), `max_position_deviation_rad` in 2°–15°, filter 0 or 1–1000 Hz.
  Invalid profiles fail `RobotProfile.from_file`; `start_plan()` yields the
  ordered pre-`startMove` calls. 12 tests; no SDK, RT stream or motion.
  `docs/IMPEDANCE-GUARD.md`.
- D16/D41 C++ impedance start executor (2026-12-02): header-only
  `jcheng_rt_executor/impedance_executor.hpp` adds the `ImpedanceSink` seam and
  `execute_impedance_start_plan()`, which calls the sink in plan order and
  stops at the first failure with the step name. CTest `impedance_executor`
  (fake sink; site/damping/filter/position/failure/empty cases). No SDK, RT
  stream or motion. `docs/IMPEDANCE-EXECUTOR.md`.
- D16/D41 C++ impedance start plan (2026-12-02): header-only
  `jcheng_rt_executor/impedance_plan.hpp` validates the same 7-axis site rules
  and yields the ordered pre-`startMove` calls. CTest `impedance_plan`;
  standalone `g++ -std=c++17 -Wall -Wextra -Werror`. No SDK, RT stream or
  motion. `docs/IMPEDANCE-PLAN.md`.
- PiPER SERVO hardware evidence (2026-12-02): five supervised sessions on the
  Orin with the 0.7.0 gateway — 11/11 (or 6/6) setpoints `COMPLETED` at 10 Hz,
  the tick stayed `MOTION_ACTIVE`, and each operator stop latched with a
  measured-pose hold. Session 1: hold + `joint1` +0.01 rad; final
  `j1=j2=j3=0`. Session 2: hold + `joint1` +0.05 rad; final measured
  `j1=0.049375` (error 0.000625 rad). Session 3: `joint1`/`joint2`/`joint3`
  +0.05/+0.02/-0.02 rad; errors <0.0005 rad. Session 4: all six joints; errors
  <0.0004 rad. Session 5: `joint1` 0.01 rad/tick (0.1 rad/s); final 0.198863
  of the 0.198929 target (error 0.000066 rad). The first attempt was rejected
  `JOINT_LIMIT` before any motion (the teach pose was outside the v2
  envelope); an operator client must clamp. L5 evidence:
  `deploy/piper-cell/evidence/20261202_servo_minimum/`. Partial: no fused
  target, no 10–20 Hz closed loop and no speed calibration.
- R4 generation leases and classified stops (2026-12-02): `LeaseManager`
  binds every issued lease to the current `SafetyState` generation (initial 1)
  and rejects a lease whose generation no longer matches with the new
  `LEASE_GENERATION_STALE` code. Latch, reset and disarm bump the generation;
  reset never revives an old lease. Stale leases are pruned so they cannot
  block a post-reset acquisition, and `renew`/`note_heartbeat` fail closed.
  `SafetyState` now carries `safety_generation` plus `stop_kind`
  (`NONE/HOLD/CANCEL/CONTROLLED/PROTECTIVE/EMERGENCY`); a latched stop is the
  primary rejection even when its generation bump also made the lease stale.
  Streaming holds keep the slot quarantined until `HoldApplied`, and an
  ABORTED terminal reports the actual lease reason. `docs/SAFETY.md` adds the
  five stop terms and their mapping. Offline tests cover stop/reset
  invalidation, old-command rejection, legacy `generation=0` compatibility and
  the streaming quarantine.
- Adopted `jcheng-interfaces` v0.8.0 (2026-12-02): `configs/contract.yaml`,
  `locks/ecosystem.lock.yaml`, CI tag clones and docs move to
  `v0.8.0` / `a88d261` / `sha256:bbaf1edc…`. v0.8.0 carries the R4 generation
  and stop-kind fields. The consumer re-pins merged as applications #29
  (`3d3821d`), studio #33 (`b1a26d6`) and teleop #19 (`9c5aaa1`); the lock
  records those mains on `>=0.8,<0.9`.
- Adopted `jcheng-interfaces` v0.7.0 (2026-12-02): `configs/contract.yaml`,
  `locks/ecosystem.lock.yaml`, CI tag clones and docs move to
  `v0.7.0` / `63e21a0` / `sha256:6919c437…`. The lock pins the merged consumer
  mains (applications `24690b7`, studio `b570017`, teleop `c7109e1`) on
  `>=0.7,<0.8`. The AR5 profile now carries the site `rokae_xcore`
  `joint_impedance` backend block on both chains. The profile remains a
  description, not a motion authorization.
- Dual-arm streaming evidence alignment (2026-12-02): when a streaming plan
  targets one chain, the executor report carries only that chain's 7 measured
  joints. `MotionArbiter._complete_streaming` now merges those values back into
  the full robot state by joint name, so AR5 evidence keeps all 14 joints
  instead of replacing the state with a 7-value list. A width that cannot be
  aligned is not guessed; the full measured state is kept.
- Non-blocking PiPER `SERVO` executor (2026-12-02): `jcheng_vendor/piper_servo.py`
  adds `PiperServoExecutor`, which enables the joints and enters CAN mode once,
  sends later setpoints as one `JointCtrl` write with no settle, and owns
  feedback in `tick()` (bus read, `safety.update_state`, stop/lease/`ctrl_mode`/
  deviation/setpoint-timeout gates with a measured-pose hold and latch).
  `PiperDispatcher` routes `SERVO` to it and keeps trajectory/step/gripper on
  the existing executor, rejects cross-kind concurrency `MOTION_BUSY`, and
  makes `stop` reach whichever executor is active. `PiperStack.tick()` lets the
  servo tick own the bus read while a session is active; the gateway
  `TickThread` calls `stack.tick()` when present. The CAN bridge serializes
  concurrent readers (gateway poll vs servo tick) so one reader cannot steal
  feedback frames from the other. Limits: 20 servo commands/s
  per source, 20 requests/s gateway-wide (unchanged), a 10 Hz client design,
  a 0.05 rad per-tick cap and the 0.08 rad measured-start window. Offline
  tests cover one enable/CAN for 20 setpoints, the 10 Hz loop, lease loss,
  stop, `ctrl_mode`, deviation, rate limiting and the non-blocking HTTP path.
  No hardware motion; a supervised 10–20 Hz session remains.
- R3f feedback stamp gate (2026-12-02): the executor no longer substitutes
  `steady_now_ns()` for `JointFeedback.stamp_ns == 0`. A zero or repeated stamp
  cannot refresh the feedback watchdog; with `require_feedback=true` the node
  expires and reports FAULT. The read-only NRT path already used
  `StateReceiveTracker`; this closes the same rule at the ROS boundary. Two C++
  watchdog cases and one node test cover the regression.
- End-effector servo foundation (2026-12-02): the PiPER gateway/executor
  accepts the additive interfaces 0.7.0 `SERVO` kind (a bounded one-tick
  joint setpoint under the `pose` profile), `jcheng_system_core/servo.py`
  provides a ROS-free bounded Cartesian step with IK backtracking,
  workspace/table clearance and per-tick joint caps, and
  `deploy/piper-cell/servo_mve.py` runs a 10 Hz **dry-run** loop from a fused
  cell target and a measured/recorded state. Safety gates: duration
  0.05–0.5 s, per-tick step `min(0.5 rad/s * duration, 0.05 rad)`, the 0.08 rad
  start-state window, lease/deadman/stop latch. Tests cover the core, the
  dry-run CLI, the executor and the HTTP stack. No CAN write, no arm motion.
  The PiPER HTTP executor is blocking and rate-limited (5 commands/s), so the
  real 10–20 Hz hardware servo is the Phase 2 streaming executor; the runtime
  contract pin remains 0.6.0 until the Board tags interfaces 0.7.0.
  Evidence/docs: `docs/SERVO.md`.

### Fixed

- PiPER safety freshness and stop lifecycle (2026-12-02): the safety chain now
  derives freshness from per-field feedback receipt times (joints 1–6 + status)
  rather than from receipt or heartbeat time, validates every required
  timestamp individually (missing/NaN/±Inf/negative/future samples are not
  fresh) and returns independent snapshots to consumers, so a silent or
  partially frozen bus latches `STATE_STALE` (SYS-001/TD-0001). Stop records
  its request before the hold and gates execute/write admission
  (SYS-002/TD-0002); stop-hold guards cover reset/arm, `_aborted`/`_unknown`
  and the terminal result/evidence path, so reset cannot clear a stop while
  the measured hold runs. A stop outcome is window-aware, a non-`COMPLETED`
  stage fails the MVE run, and an out-of-envelope measured pose still receives
  a measured-pose hold. Offline tests only; `physical_stop=unverified` and stop
  latency remain open.
- Bounded idempotency admission (2026-12-02): duplicate or replayed execute
  requests can no longer start a second execution or overwrite a terminal
  result; keys are bound at admission, terminal/evidence failure paths keep the
  terminal state, and the streaming lifecycle shares the same
  admission/fallback guard. Offline tests; no contract change.
- Sim-bridge annotation resolution (2026-12-02): the runtime resolves
  `MotionCommand` at module import so the test-only simulation bridge no longer
  fails on a postponed annotation. No behaviour change.

### Changed

- Optional reset phrase and out-of-envelope arm targets (2026-12-02, owner
  decisions): `SafetyLimits.require_reset_confirm_phrase` defaults to `false`,
  and `/v1/safety/reset` accepts a missing phrase; the arm confirmation and
  checklist remain. Arm trajectory/`JOINT_STEP`/`HOME`/`SERVO` targets outside
  the profile envelope are clamped instead of rejected (`JOINT_LIMIT` remains
  for the gripper); non-finite values still fail with `INVALID_COMMAND`. The
  0.08 rad measured-start window, step/velocity/duration and workspace/table
  bounds are unchanged. Tests, the S8 conformance scenario and the replay
  fixture follow the new policy; no hardware access.

- AR5 profile right J7 soft limit (2026-12-02): corrected from ±0.84 to
  ±0.85 rad to match the ti5robot `hardware.conf` field patch of 2026-11-10
  (the right arm measured 0.84003 rad and execution bring-up rejected the
  start; hard limits remain ±0.87). The profile's `ar5_min.urdf` and both
  URDF-hash references were updated together. This is site truth, not a new
  motion authorization.

### Added

- R3f timing and measured-state qualification (2026-12-02): `RtTimingMonitor`
  produces one non-RT 1 s summary with measured callback rate, window/lifetime
  max gap, >1.5 ms/>2 ms/>5 ms gap counts, max callback execution time and the
  field warning policy. `MeasuredStateQualification` encodes the 750 ms
  post-RT-start measured-state gate (a pre-boundary sample never qualifies).
  Both are synthetic-time tested and do not start or move hardware.
- R3f qualification primitives (2026-12-02): `StateReceiveTracker` encodes the
  field rule that a vendor state read returning 0 is not a new sample (no
  restamp, retain until stale); the read-only ROKAE backend now uses it and
  reports `state_fresh`/`receive_misses`. `RtQualificationGate` encodes the
  bounded 100 ms warm-up / 250 ms window / >=90% callback rate / <=5 ms max
  gap gate that must pass before the arm is published READY. Both are
  synthetic-time tested and do not start or move hardware.
- R3e3d measured completion evidence (2026-12-02): `MeasuredCompletionTracker`
  ports the 3PI field rule that a plan-complete report is not a physical
  completion. With `require_measured_completion`, `StreamingSession` only
  writes `COMPLETED` on a new, healthy, in-tolerance measured sample with
  bounded velocity, dwell and (for already-in-tolerance targets) motion
  evidence; a frozen/stale/unknown sample never accumulates dwell and a
  timeout ends as `MOTION_OUTCOME_UNKNOWN`. `ExecutionReport` adds
  `measured_v`, `measured_valid_mask` and the executor-clock `now_ns`;
  provenance is the owner-authorized ti5robot R3.6.6 2026-11-10 field patch.
  Opt-in: the default path and the fake backend keep the previous behaviour.
- R3e3c streaming intake (2026-12-01): internal `SubmitStreamingPlan` service
  in `jcheng_rt_executor_msgs` and an opt-in `streaming_executor` runtime
  parameter. The ROS-free `StreamingPlanService` selects one 7-joint chain
  (required for the dual-AR5 14-joint profile), validates segment shape,
  continuity, joint limits and start-state distance, then hands the plan to the
  existing arbiter/session path. Lease, latch, admission and the single terminal
  remain with the arbiter; no hardware command is published on this path.
  Covered by 13 ROS-free service cases plus 2 node tests; the existing C++
  loopback still passes.
- Adopted `jcheng-interfaces` v0.6.0 (2026-12-01): `configs/contract.yaml`,
  `locks/ecosystem.lock.yaml`, CI tag clones and docs move to
  `v0.6.0` / `29fc545` / `sha256:60e9afd2…`. The lock pins the merged consumer
  mains (applications `f225491`, studio `ced544b`, teleop `a84b4e5`) on
  `>=0.6,<0.7`. `PROFILE_KINDS` accepts `ethernet_arm`, and
  `configs/robots/ar5/` adds the site-derived dual-AR5 profile plus its minimal
  kinematic URDF. The profile is a description, not a motion authorization.

- Measured place-slot target for the PiPER cell (2026-12-01):
  `deploy/piper-cell/targets/place_slot_20261201.json` records the
  seated-tray slot `(0.19908, 0.00044)` m, yaw `0.973 deg`, rim height
  4.8 mm. It is +6.9 mm x / +14.1 mm y from the old touch-fit default
  `(0.2060, 0.0145)` and is passed with `--place-target`; the CLI default is
  not to be used for this fixture. The measurement is in
  `jcheng-perception/evidence/slot_target_20261201/` (Partially verified: one
  seated image; the fresh empty-fixture check shows the base had not moved at
  the pixel level). The PiPER-cell README also records the SDK-by-serial
  capture path: on the two-Orbbec host the 335L colour can enumerate as a
  BA81 raw `/dev/video10` node, so the cell uses `depth_capture.py --serial`
  plus `box_target.py --image` rather than `--device`.

- ROKAE xCore read-only backend (2026-12-01): `RokaeBackend` connects, reads
  NRT joint position/velocity/torque and disconnects; `rokae_readonly_probe` is
  a standalone probe gated by `JCHENG_ENABLE_ROKAE`. Verified on ti5robot
  against both `AR5-5_0.8L/R-W4C1C5` controllers (SDK 0.7.1.ar_10, joint state
  read, no power or motion). `start`/`push`/`hold` remain disabled until the
  realtime slice is implemented and qualified.

- Depth target source for the PiPER-cell MVEs (2026-12-01):
  `deploy/piper-cell/target_source.py` parses a perception target with
  `--target-source colour|depth` and applies a fail-closed footprint gate to
  depth payloads (`depth_top_rectangle` frame, 50..300 mm footprint,
  5..150 mm height, `fill >= 0.50`, `boundary_rms_mm <= 25`, known
  `yaw_source`, centre inside the cell window, optional
  `--box-length/--box-width` size check). `grasp_mve.py` and
  `transport_mve.py` use it; the colour path is unchanged and the depth path
  never falls back to a seed or CLI pose. A real-gateway
  `grasp_mve.py --stage run --dry-run` with a depth target planned all seven
  segments (52.4 s, no motion); `transport_mve.py` planned its hover and the
  gateway refused the validate with `SAFETY_STOP_LATCHED` (teach mode), as
  expected. The opaque board is rejected by the boundary gate. The 128 x 86 mm
  reagent tray was placed later: its depth payload is rejected by the size
  gate (the translucent top returns only the internal compartment grid) and
  the colour target plans the same seven segments. Evidence:
  `deploy/piper-cell/evidence/20261201_depth_target_dry_run/`; perception
  evidence PR #38.

- R3 timed-segment executor (2026-12-01): `ros2_ws/src/jcheng_rt_executor`
  is a ROS-free, SDK-free C++17 core behind the D12-C hybrid boundary. It owns
  only the physical execution state (one-ahead preload, exact-start promotion,
  underrun hold, HOLD/epoch fence, no RT debt repayment) and never leases,
  admits or writes a terminal result. R3c adds `jcheng_rt_executor_msgs`
  (domain-41 internal messages), a thin rclcpp lifecycle node with a 1 kHz wall
  timer and fake backend, and a fail-closed feedback watchdog. R3d replaces
  cubic with quintic (q/v/a endpoints), carries `a0`/`a1` in `Segment` and the
  domain-41 message, and adds a sampled limit envelope (joint range, |v|, |a|)
  plus plan time/position continuity checks. R3e adds the ROS-free
  `jcheng_system_core.streaming_session` (plan epoch, hold request/ack, single
  terminal `COMPLETED/ABORTED/FAULT/UNKNOWN`) and a `completed` flag on
  `ExecutionReport`. 12 core + 4 watchdog + 8 quintic/limit C++ cases and 11
  Python session cases pass; a loopback smoke verified plan -> report
  (`state=1`) and hold -> `state=2`, `hold_applied_epoch=2`. R3e2 adds a
  test-only rclpy loopback (`tests_ros/test_streaming_loopback.py`): a real C++
  node and `StreamingSession` complete a plan and abort on hold. R3f adds a
  `Backend` seam and `FakeBackend`; the node pushes each sampled command and
  uses the backend state, with push failure or an unhealthy backend forcing
  HOLD/FAULT. `docs/ROKAE-BACKEND.md` maps the donor xCore sequence and its
  gaps; the real backend waits for xCoreSDK 0.7.1.ar_10. R3e3 adds optional
  node-side limit parameters (`q_min`/`q_max`/`v_max`/`a_max`) and a production
  integration design (`docs/MOTIONARBITER-INTEGRATION.md`); no production
  runtime path is changed. R3e3a extracts the rclpy `RosExecutorPort` into
  `jcheng_runtime` and the loopback test uses it; the production node and
  `MotionArbiter` are still unchanged. A node-level limit smoke starts the
  executor with `q_min/q_max/v_max/a_max`: an out-of-range plan is rejected as
  FAULT and an in-range plan completes. R3e3b adds the arbiter streaming slot:
  `start_streaming` reuses lease/latch/validation, `tick` writes the single
  terminal from the session outcome, and `stop` waits for the hold ack; 6 mock
  cases cover completion, lease loss, stop/ack/timeout, fault and busy.
  No vendor SDK, hardware or production runtime/VLA wiring is included yet; the
  wall timer is a smoke path, not an RT guarantee.

- Pick/place session tooling (2026-12-01): `deploy/piper-cell/grasp_mve.py`
  accepts the perception target JSON (`--box-target`/`--place-target`), runs
  `recover -> pick -> place` as one supervised `run` stage, plans pick/place/run
  from the measured state in `--dry-run`, and writes per-call
  plan/validate/execute timings with `--report`. The cell -> base rotation is
  applied explicitly instead of assuming the measured identity rotation. Tests
  cover the rotation composition, target top-face validation, stage order and
  the report shape. The first supervised trial (2026-12-01) completed one
  grasp, transport, seat and release with bus-verified motions
  (`deploy/piper-cell/evidence/20261201_pick_place/`); a later tray retry
  picked and lifted but did **not** seat or align
  (`deploy/piper-cell/evidence/20261201_tray_retry_pick_place/`). Neither is a
  repeatability or accuracy result.
- Transport hover repeatability (2026-12-01): ten supervised hovers completed
  10/10; bus-FK ε p95 was 0.690 mm and the ε + camera η-repeat p95 was 0.72 mm.
  This is servo/camera repeatability, not a grasp or cell-accuracy result
  (`deploy/piper-cell/evidence/20261201_transport_repeat10/`).

- PiPER supplementary external stop (2026-12-01, non-certified): the host now
  labels `arm_status=0x01` from an external CAN `0x150=0x01` physical E-stop as
  `supplementary stop (non-certified, not a safety function)`, latches
  `SAFETY_FAULT` with that message, aborts motion, and keeps recovery manual.
  It never auto-sends `0x150=0x02` (which can replay the pending target) or
  `0x471`. Offline tests only; the 2026-11-29 hardware stop test measured about
  34° of sag on j4/j5. This is not an ISO 13850 E-stop and carries no
  certification. Tests: `tests/test_piper_supplementary_stop.py`,
  `tests/test_piper_gateway_stack.py`, `tests/test_piper_executor.py`,
  `tests/test_piper_control.py`.
- PiPER `JOINT_STEP` support (2026-11-30): `PiperTrajectoryExecutor` accepts a
  `JOINT_STEP` (profile `step` or `pose`) in addition to `JOINT_TRAJECTORY`.
  The step's start is the measured pose read after enable/CAN mode and its
  single target is applied at `duration_s`; validation still goes through
  `HardwareAuthority.validate_arm` (contract, lease, armed, state, joint limits,
  step/profile duration and the start-state window). `GRIPPER` stays rejected
  because the PiPER bridge never enables motor 7. The domain-41 runtime action
  goal now accepts `JOINT_STEP` too. This makes the Studio M2b intent path
  usable on the PiPER arm. Note: the safety supervisor's
  `start_state_max_distance_rad` (0.08 rad) applies to a step target, so a
  single step is effectively capped at 0.08 rad even though the profile's
  `max_step_rad` is 0.35. Tests: `tests/test_piper_executor.py`.
  Hardware note: one real 3.0 s step was validated and started on the Orin, then
  aborted by the Studio's then-fixed 2 s execute timeout (fixed in
  `jcheng-studio` #23); the lease release mid-motion drove the executor's
  quick-stop path and the arm left the envelope. The successful run on
  2026-12-01 used the clamp below: j1 +0.05 rad over 3.0 s, `COMPLETED` with
  bus verification. The clamp is in this same change.
- Cartesian-to-joint planner and cell-target transport MVE client (2026-11-30):
  `jcheng_system_core.kinematics` plans a bounded measured-to-goal line with
  IK fail-closed and a local base-frame workspace/table guard;
  `deploy/piper-cell/transport_mve.py` turns a top-camera planar target into a
  base-frame TCP hover goal, acquires an arm lease, validates through
  `/v1/motion/validate` and executes only with `--execute` plus the
  `I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT` phrase. The gateway round trip is
  tested against the in-process `PiperStack` with a fake bridge; no hardware
  session has run. Tests: `tests/test_kinematics.py` (10),
  `tests/test_transport.py` (9). Docs: `docs/TRANSPORT-MVE.md`.
- Post-execute bus TCP error (2026-11-30): after an execute the transport client
  re-reads the measured state and prints the bus-FK TCP distance to the planned
  goal in millimetres, with `truth`/`fresh`; a state read failure is reported and
  does not mask the execute outcome.
- Deployed stop-fix check (2026-11-30): the supervised-session checklist now
  requires `def piper_hold_pose` in the deployed `hardware_authority.py`. The
  2026-11-30 Orin deployment copy printed 0 (old quick-stop + re-send-target
  path), so it must be redeployed, rebuilt and restarted before arming.
- Domain-42 state relay (2026-11-30): new ROS-free
  `jcheng_system_core.state_relay` config parser and the
  `jcheng_telemetry` console script `jcheng_state_relay`, which copies
  `/jcheng/telemetry/state` (`RobotState`) from the telemetry domain (0 in
  readonly mode, 41 on the M5 privileged plane) to the capability domain 42
  with two `rclpy` contexts in one process. Header stamp, seq, `truth` and
  `verification` are unchanged; a `commanded`/`timed` sample is never
  relabeled and non-measured truth is logged once. The sink must be 42, the
  source must be 0 or 41, and validation happens before any DDS context is
  created. `configs/domains.yaml` records the process as the explicit bridge
  `jcheng_state_relay: [0, 41, 42]`. 6 ROS-free config tests and 3 local Jazzy
  two-context tests (41 -> 42) pass; real deployment is Unverified.
- Skill-intent intake (2026-11-30): the `jcheng_runtime` subscribes to
  `/jcheng/intent/skill` (best effort depth 1), validates the v0.5.0
  `SkillIntent`, resolves the active arm lease (the policy holds none), samples
  the chunk into bounded `JOINT_STEP`s through the arbiter and aborts on
  `/safety_stop`. `skill_allowed_models` is a comma-separated policy-card hash
  allow-list; empty rejects all. No hardware path.

### Changed

- Adopted `jcheng-interfaces` v0.5.0 (`SkillIntent`): the contract config, lock,
  CI tag clones and docs move to v0.5.0 / `sha256:d2185f40…`; the lock pins
  applications `422ac42a`, studio `c420a8d`, teleop `b0c3da0` on `>=0.5,<0.6`.

### Fixed

- PiPER pick lift gate (2026-12-01): `grasp_mve.py --stage pick/run` now
  refuses to lift unless the `0x2A8` close feedback is inside
  `--close-good-min`..`--close-good-max` (default 57.0..59.5 mm travel). A
  missing or out-of-band close opens the jaws and retreats without lifting.
  The 2026-12-01 retry closed at 54.1 mm (and an earlier attempt at 47.1 mm),
  lifted, jammed and sagged the arm; 58.1 mm is the reference good grasp.
  Tests: `test_close_travel_parses_the_gripper_feedback`,
  `test_close_travel_gate_is_fail_closed`. This gate prevents the trigger;
  the lift-abort stop/hold path remains a platform limitation (no brake, the
  controller can leave CAN and the hold frames are then ignored).
- PiPER executor motion evidence (2026-12-01): a terminal result after approval
  (`COMPLETED`, `ABORTED`, `UNKNOWN`) now writes a `motion` record to the
  stack's `EvidenceStore` and carries `evidence_id`; a pre-motion `REJECTED`
  writes nothing. The gateway evidence JSONL was 0 lines on the M2b real step
  because the executor never called `record_motion`. Tests:
  `test_completed_motion_writes_evidence`, `test_unknown_motion_writes_evidence`,
  `test_aborted_motion_writes_evidence`,
  `test_rejected_motion_writes_no_evidence`. The deployed Orin copy needs a
  rebuild/restart before the next real run.
- PiPER mid-motion lease loss holds instead of quick-stopping (2026-12-01): the
  no-state `_unknown` path used to send the vendor quick stop directly, which
  drops position control and can let the unbraked arm sag out of the envelope
  (2026-11-30 incident). It now re-reads the bus and holds at the measured
  pose; `piper_quick_stop` is only the fallback when the read or the hold
  fails. Test: `test_lease_loss_mid_motion_holds_instead_of_quick_stop`.
  Verified on hardware: a deliberate lease release mid-step left the firmware
  in CAN mode / `arm_status=0x00` with a stable pose
  (`e2e/reports/20261201_piper_lease_loss_hold/`).
- PiPER `JOINT_STEP` start clamp (2026-12-01): the executor clamps the step's
  measured start and target to the profile joint limits before interpolation.
  Without it, a start left just outside the envelope (j2 < 0, j3 > 0) made the
  firmware clamp every interpolated target; the measured pose then deviated
  from the commanded one by 0.56° (> the 0.5° tolerance) and the step latched
  `UNKNOWN`. Tests: `tests/test_piper_executor.py`. Verified by a supervised
  3.0 s step (`COMPLETED`, bus verified) in `jcheng-studio`
  `evidence/20261201_piper_m2b_step/`.
- Transport target parsing (2026-11-30): the perception client reports the
  **median centre** over samples but the **best-frame transform**, so the
  transport target parser now allows a 5 mm sanity bound instead of requiring
  bit equality. Found by a live camera-only capture on the Orin; no motion.
- PiPER stop path (2026-11-29, offline fix; hardware validation pending):
  `PiperTrajectoryExecutor.stop` now holds at the **measured** pose
  (`piper_hold_pose`, 0.5 s of `JointCtrl`) instead of sending
  `0x150 emergency_stop=0x01`. The 2026-11-29 in-flight test showed the
  e-stop path puts the controller into EMERGENCY_STOP/STANDBY and the arm
  sagged ~34° on j4/j5; a later `emergency_stop=0x02` replayed the pending
  target. The vendor quick stop is now a fallback only when feedback is
  unavailable. `PiperStack.sync_state` latches `SAFETY_FAULT` on a
  non-normal `arm_status` or unexpected `ctrl_mode`, so `/v1/safety` no
  longer shows `DISARMED` for an e-stopped arm. Mock tests cover
  hold-at-measured, the fallback, the kind gate and the fault latch.
  Failure evidence:
  `deploy/piper-cell/evidence/20261129_stop_path_failure/`.
- PiPER HTTP gateway deployment on the Orin (2026-11-29): the run script now
  executes `python3 -m jcheng_vendor.piper_gateway_node` from source with
  `jcheng_vendor` on `PYTHONPATH` instead of `ros2 run`, because the package's
  colcon metadata depends on the ArmPi-only `jcheng_hardware` that the PiPER
  gateway never imports. The unit runs as `ckw` with `HOME=/home/ckw` (rclpy
  logging failed as root without HOME), and the installer checks the separate
  `jcheng-interfaces` install (`JCHENG_INTERFACES_WS`). Verified on the Orin:
  unit `active` and `disabled`, `/v1/health` 200, `DISARMED`, `/v1/state`
  fresh measured joints, both `tx_packets` unchanged; evidence in
  `deploy/piper-cell/evidence/20261129_gateway_start/`. No motion.

### Added

- First system-layer supervised PiPER trajectory on hardware (2026-11-29):
  through the HTTP gateway, after `arm` + lease, `POST /v1/motion/execute`
  ran `joint2` 0 → +0.02 rad → 0 over 2.0 s. Result `COMPLETED`,
  `bus_verified=true`, measured back to start; `can_follower1` tx
  56380 → 56513, `can_leader1` 125 unchanged; disarmed and stopped afterwards.
  This is partially verified P3 3c evidence, not the exit: no pick-and-place,
  no stop-latency test, no gripper and no domain-41 runtime. Evidence:
  `deploy/piper-cell/evidence/20261129_system_trajectory/`.
- R38 small-range calibration evidence (2026-11-29): operator-side follower
  runs at `j2 ±2°`, `j3 ∓2°` and `j4 ±2°` tracked 1:1 with settle errors
  0.003–0.084°, returning to a shared zero. This **revises** the earlier
  vendor-zero-offset inference: the `j2=-2.397`/`j3=+1.836` rest pose was
  outside the URDF command envelope, so the firmware clamp moved it to 0. The
  envelope and confirmation-token guards both refused the malformed steps
  without sending frames. Joint extremes, velocity/acceleration at speed and
  the gripper remain unmeasured; R38 is partially resolved. Evidence:
  `deploy/piper-cell/evidence/20261129_r38_calibration/`.
- P3 3c PiPER HTTP gateway process and manual-start deploy (offline): new
  `jcheng_vendor/piper_gateway_node.py` (`jcheng_piper_gateway` console
  script) serves the merged `PiperStack` on `127.0.0.1:8768`. It refuses to
  start without `enable_motion:=true` and a token, starts `DISARMED`, and
  fails closed if the first bus read fails. `deploy/piper-cell/` gains
  `piper-gateway.service`, `piper-gateway-run.sh` and
  `install-piper-gateway.sh`; the installer writes a root-only token file,
  never enables the unit at boot, and requires `--start` for an
  operator-authorized session. `deploy/piper-cell/README.md` records the
  read-only/gateway split and the 2026-11-29 command-envelope evidence.
  Tests: `tests_ros/test_piper_gateway_node.py` (4). No hardware run; the
  stop is a software quick stop plus hold, not an e-stop.
- P3 3c PiPER domain-41 DDS runtime (offline): new
  `jcheng_vendor/piper_runtime_node.py` (`jcheng_piper_runtime` console
  script). It serves the `ExecuteMotion` action and the authority/safety
  services over `PiperStack` on the pinned follower channel, evaluates the
  `vendor_gate` before creating the privileged surface, rejects non-trajectory
  goals, binds the lease holder from `lease_id` (the DDS command has no holder
  field) and returns `UNKNOWN_KIND` for a step in `validate`. `PiperGatewayHardware`
  gains the `read_bus` shape and `PiperTrajectoryExecutor` gains `active` plus
  a local `validate` kind gate. Tests:
  `tests_ros/test_piper_runtime.py` (5) and one non-ROS validate test. No
  launch/unit, deploy or hardware run; the DDS gate stays denied by default.
- P3 3c PiPER HTTP gateway stack (offline): new
  `jcheng_vendor/piper_stack.py` with `PiperStack` and
  `PiperGatewayHardware`, composing `PiperCanBridge`, the trajectory executor,
  safety, leases, guard and evidence into the object surface `GatewayApp`
  already consumes. `/v1/motion/validate` and `/v1/motion/execute` now accept
  a `JOINT_TRAJECTORY` over the existing HTTP shape; `/v1/motion/stop` returns
  `request_accepted` / `physical_stop=unverified`. `PiperStack.arm/lease/
  command` mirror `VendorStack`, and a revoked lease calls the PiPER stop hook.
  Tests: `test_piper_gateway_stack.py` (health, validate, execute, stop,
  state). Still no ROS node, DDS domain, deploy unit or hardware run; the
  domain-41 `ExecuteMotion` node binding is the next increment.
- P3 3c PiPER follower bridge (offline): new
  `jcheng_vendor/piper_bridge.py` with `PiperCanBridge`, a follower-only
  adapter from `PiperControlBus` to the executor protocol. It refuses any
  channel whose pinned role is not `follower`, delegates enable/mode/targets/
  hold/quick-stop under a send lock and caches the last complete feedback
  state. `PiperTrajectoryExecutor` gains `validate`, `tick` and `stop` for the
  HTTP gateway surface; `stop` latches safety and returns
  `request_accepted` / `physical_stop=unverified`. Tests:
  `test_piper_bridge.py` plus two executor tests. Still no node, DDS, deploy
  or hardware change.
- P3 3c PiPER trajectory core (offline): new
  `jcheng_vendor/piper_control.py` (big-endian protocol v2 encoders for
  0x150/0x151/0x155-0x157/0x471 and a SocketCAN bus with a hard send
  allowlist; no gripper frame) and `jcheng_vendor/piper_executor.py` (ROS-free
  `JOINT_TRAJECTORY` executor with validation through `HardwareAuthority`,
  per-frame contract/safety/lease gating, per-point CAN confirmation, ABORTED
  stop and a `MOTION_OUTCOME_UNKNOWN` latch). `HardwareAuthority` gains
  `piper_enable_joints`, `piper_enter_can_mode`, `piper_send_joint_targets`,
  `piper_hold` and `piper_quick_stop`; the per-frame gate deliberately skips
  trajectory geometry because `SafetySupervisor.validate`'s start-distance
  check would reject a moving arm. `docs/PIPER-EXECUTOR.md` records the
  authority path, outcome table, safety case and integration plan. Tests:
  `test_piper_control.py`, `test_piper_executor.py`. Offline only: no node,
  DDS, deploy or hardware change; profile limits remain simulation-only and
  R38 (vendor zero vs URDF envelope) is still open.
- R11 authority hardening (offline): `jcheng_system_core/hardware_authority.py`
  is the single logical hardware exit. It owns the bridge and checks
  contract, lease/holder/scope, deadman, stop latch, guard and limits before
  `execute_arm`, `submit_base`, `stop` or `status`; unknown state fails closed.
  `jcheng_vendor.executor.HardwareExecutor` now validates and writes through
  it (HTTP behaviour unchanged). `authority.py` gains holder-validated
  renew/release, `deadman_ms` tracking via `note_heartbeat`/`check`,
  `SAFETY_HEARTBEAT_MISSING` rejection, and a revoke stop hook wired in the
  vendor stack/node. `gateway.py` requires `holder`/`client_id` for lease
  DELETE/renew (403 on missing/mismatch) and exempts `/v1/motion/stop` from the
  motion rate limit so stop stays reachable after rate limiting or lease
  expiry. New ROS-free `base.py` (BaseIntent/BaseCommand state machine,
  DISABLED/IDLE/ARMED/MOVING/STOP_LATCHED/FAULT, default-off, configurable but
  unverified 200 ms intent timeout) and `watchdog.py` (independent heartbeat
  watchdog core with latched trip and stop callback). New pure
  `vendor_gate.py` denies DDS `ExecuteMotion` unless
  `JCHENG_ALLOW_DDS_EXECUTE=1`, domain 41, SROS2 enforced and the expected
  topic; `jcheng_vendor/node.py` evaluates it before creating the retained
  ActionServer. Tests: `test_hardware_authority.py`, `test_lease_holder.py`,
  `test_base_authority.py`, `test_watchdog.py`, `test_dds_gate.py`.
  `docs/AUTHORITY-HARDENING.md`. Offline only: no hardware, ROS, DDS or
  `deploy/` change; 200/300 ms values are provisional and unverified.
- R11 base intake (offline): new `jcheng_base` package with a thin,
  `enabled=false`-by-default node on `/jcheng/intent/base` (domain 42). It
  accepts exactly the mobile provisional envelope
  `jcheng.mobile.base_intent.v1` (`schema`, `lease_id`, `holder`,
  `command_id`, `seq`, `stamp_ns`, `frame`, nested `linear`/`angular`,
  `duty_limit`) and rejects unknown schema/frame, flat/legacy shapes, bad
  JSON, stale/future `stamp_ns`, bad lease/holder/scope and latched stops.
  `jcheng_system_core/base_intake.py` holds the ROS-free parser/gate; the
  node's default `UnavailableBaseBridge` refuses every motor-speed write
  instead of fabricating one. No launch file enables it and `deploy/` is
  untouched. Tests: `tests/test_base_intake.py` (21). The envelope is
  repo-local and test-only, not a `jcheng-interfaces` contract.
- R10 hardware gateway deployment: `deploy/armpi-ultra` gains a
  `jcheng-gateway-vendor.service` unit, run script and installer for the
  hardware-backed `/v1` gateway on loopback 8766. The vendor gateway startup
  now defers the first bus read until the executor spins, so it no longer
  deadlocks in `__init__`. The unit is manual-start only, starts `DISARMED`
  and needs a lease; it is never enabled at boot.
  `docs/R10-GATEWAY-20261127.md`; live `/v1` evidence in
  `deploy/armpi-ultra/evidence/20261127-r10/`. No motion command was sent.
- M6 streaming runtime: `jcheng_runtime` accepts `streaming:=true` and builds
  `TeleopIntake(streaming=True, step_period_s=0.05)`. The 20 Hz timer opens one
  arbiter session, publishes frames with `stream` and closes on the neutral
  frame. `tools/teleop_stream_probe.py` drives a 5-joint script; on the mock
  stack all five joints moved ±0.33 rad, and through the domain-43 simulation
  bridge they moved ±0.179 rad (plant lag), with no step warning or latch.
  Evidence: `e2e/reports/20261127_streaming_runtime/`. Mock/simulation only; no
  vendor write.
- M6 streaming intake: `TeleopIntake(streaming=True)` opens one arbiter
  session (`start`), publishes frames with `stream`, and closes on
  deadman/timeout (`finish`) or explicit stop (latched). 20 Hz test: 10 atomic
  frames, release clears without latching, lease revoke aborts/latches.
  `tests/test_streaming_mock.py` (8 tests). Not wired into the ROS runtime.
- M6 arbiter streaming session: `MotionArbiter.stream(command)` publishes
  further frames into a session opened by `start` and closed by
  `finish`/`stop`; every frame re-validates lease/stop/limits/rate, a rejected
  frame aborts terminally, lease loss latches. `tests/test_streaming_arbiter.py`
  (5 tests: frames→COMPLETED, lease revoke, stop, JOINT_LIMIT, no session).
  Mock only; runtime/vendor supervisor not wired.
- M6 atomic stream packing: `jcheng_hardware/streaming.py`
  (`pack_arm_stream`) converts every arm joint to a pulse in mapping order and
  rejects partial/extra/non-finite/out-of-range frames and durations outside
  0.02–0.5 s; `VendorBridge.send_stream` publishes that frame in one
  `ServosPosition` message. `tests/test_stream_pack.py` (10 tests). The
  supervisor loop and vendor-stack exercise remain.
- M6 mock streaming bridge: `jcheng_system_core/streaming.py`
  (`MockStreamingBridge`) records one atomic multi-joint `StreamingFrame` per
  `JOINT_STEP`/`HOME`, with tests for the full-joint frame, deadman release,
  lease revoke, stop latch and a single-joint step that is not a stream.
  `TeleopIntake.last_tick_s` now anchors on the actual tick time instead of
  adding the period (drift/skip found by the cadence test). Evidence:
  `e2e/reports/20261127_streaming_mock/`. Mock only; a runtime supervisor is
  not wired and no vendor write has been made.
- R5: `StopResult` now emits `confirmation` and `physical_stop`; the HTTP
  `StopResponse` carries them. A mock stop that completes an active session as
  `ABORTED` is `backend_confirmed`; an idle stop, or the vendor executor's
  stop-before-terminal path, is `request_accepted`. `physical_stop` is always
  `unverified`. The system contract pin and lock now pin the signed interfaces
  `v0.2.0` tag and hash. Tests: `tests/test_stop_confirmation.py`,
  `tests/test_vendor_executor_c2p.py`.
- R10: `jcheng_vendor/gateway_node.py` and
  `jcheng_bringup/launch/gateway_vendor.launch.py`: a ROS process that owns the
  vendor bridge, requires `enable_motion:=true` and a token, performs an
  initial bus read before serving, polls the bus at about 0.25 s, serves
  `GatewayApp` over HTTP, runs `arbiter.tick`, and routes `/safety_stop` to the
  executor stop. Humble build with the real vendor message definitions passed
  (16 packages, `pytest`, `tests_ros`, M5.2 gate); launch against the live
  vendor stack and hardware C1–C5 remain. A 2026-11-27 read-only precheck found
  8765 reachable but 8766 closed, motion telemetry missing, and the `pi` SSH
  restricted to time sync, so R10 was not deployed; no motion was sent and the
  vendor container was not restarted. Evidence:
  `e2e/reports/20261127_robot_precheck/`.
- R9: `jcheng_vendor.gateway_stack.VendorStack` composes the M5.2
  `HardwareExecutor` with the HTTP `GatewayApp`; `VendorGatewayHardware`
  adapts the read surface, and `mode="hardware"` / `capabilities=("hardware",)`
  replace the hard-coded mock advertisement. `MockStack` keeps the mock mode.
  Offline `tests/test_vendor_gateway_stack.py` drives `/v1/motion/execute` to a
  bus-verified `COMPLETED`. The ROS process that owns `VendorBridge` and polls
  the bus is still required.
- R8: `jcheng_vendor.executor.HardwareExecutor` now orders the bridge send and
  the stop under the same `_active_lock`. A stop accepted before the send
  publishes no command; a stop after the send orders its hold after the write.
  `tests/test_vendor_executor_c2p.py` covers both interleavings and a normal
  bus-verified completion. Evidence:
  `e2e/reports/20261126_vendor_executor_c2p/`.
- R7 offline finding against the deployed `armpi_debug_gateway`:
  `tools/deployed_guard_race_probe.py` reproduces a lost stop between
  `MotionGuard.validate()` and `start()`; the command can then complete. No
  ROS or hardware is used. Evidence:
  `e2e/reports/20261126_deployed_guard_race/`. The frozen baseline is not
  edited; the chosen target is the M5.2 executor (R8/R9), so this remains a
  legacy-gateway risk.
- `jcheng_system_core.teleop.TeleopIntake`: mock/system-side teleoperation
  intake. It validates contract, lease, sequence, deadman, stamp and mode,
  holds the latest setpoint, and converts it at a bounded period into a
  multi-joint `JOINT_STEP` through the existing `MotionArbiter` lease, safety,
  publisher guard and evidence path. Deadman/timeout are non-latching aborts;
  explicit stop latches. Mock only; no vendor or hardware path.
- `tests/test_teleop.py`: seven L2 tests for step, missing lease, sequence,
  deadman release, timeout, explicit stop and unsupported Cartesian mode.
- `jcheng_runtime` teleop subscriber: `/jcheng/intent/teleop` (best-effort,
  depth 1) converts `TeleopCommand` to `TeleopSample`; the 20 Hz runtime timer
  drives the intake. `tests_ros/test_teleop_runtime.py` adds three ROS tests.
- `jcheng_runtime/sim_bridge.py`: test-only `RosSimHardwareBridge` from the
  system mock hardware port to `/sim/joint_command`/`/sim/joint_states` on
  domain 43. `sim_bridge:=true` enables it; no hardware path.
- `tools/teleop_sim_probe.py` and `e2e/reports/20261126_teleop_sim/`: ArmPi
  L3 probe (teleop -> intake -> simulation bridge), arm joint1 0 -> 0.205 rad;
  domain 43, test-only.
- `docs/TELEOP-INTAKE.md`: M2 scope, limits and open items.
- `e2e/reports/20261126_teleop_humble/`: Humble container build and tests
  (`tests` 45 pass, `tests_ros` 12 pass).
- `e2e/reports/20261126_teleop_sim_gate2/`: Gate-2 L3 probe, both joints
  moved to about ±0.501 rad; domain 43, test-only.
- `e2e/reports/20261126_teleop_domain42/`: canonical-domain L3 for Gate-2.
  Runtime/teleop on domain 42; `RosSimHardwareBridge` in a separate domain-43
  context; both joints moved to about ±0.125 rad.
- Optional `servo_id`/`gripper`/`workspace`/`table_plane` profile fields and
  simulation-only Gate-2 and PiPER X profiles; `MockStack.build(robot=...)` and
  the runtime `robot` parameter select them. `tests/test_teleop.py` covers
  two-joint and six-joint steps. Gate-2 L3 moves both joints to about ±0.501 rad;
  PiPER X L3 is still not proven and v1 is not canonical for a CAN arm.
- Read-only `/jcheng/telemetry/state` tap in `jcheng_runtime`: a `RobotState`
  at the 20 Hz tick, published next to the safety topic for capability
  consumers. The mock backend is relabelled `commanded`/`timed` because its
  fixture claims `measured`/`bus` to exercise the safety path; the simulation
  bridge keeps `measured`/`simulated`. `tests_ros/test_teleop_runtime.py` adds
  label and field tests. Test-only; not the production telemetry node.
- `e2e/reports/20261126_teleop_state_telemetry/`: label matrix, tests and the
  teleop capture consumer evidence.

- `tools/concurrency_probe.py`: P0 probes C1–C5 plus a stop/execute stress
  loop against the real mock gateway application and `MockStack`, with a
  harness-only settle window. Loopback only; no hardware.
- `e2e/reports/20261126_concurrency_probe/`: raw probe report and findings.
  C2 fails: one intent produced both `ABORTED` and `COMPLETED`, and the cached
  result was overwritten to `COMPLETED`; lease revoke/expiry during a motion
  was not enforced.
- `docs/EXECUTION-MODEL-REVISION.md`: proposed single-writer session state
  machine, once-only terminal result, stop path, tick thread and stop
  confirmation levels. Proposal only; no code or contract change.
- `e2e/reports/20261126_concurrency_probe_r2/`: re-run evidence after R1–R4.
  C1–C5, C5b and the 30-iteration stop/execute stress loop pass; C2 produces
  one `ABORTED` terminal and lease loss produces `LEASE_REVOKED`/`LEASE_EXPIRED`.
- `TickThread` in the gateway process: 20 Hz `sync_state` plus `arbiter.tick`.
- Read-only WebSocket stream at `GET /v1/ws/state` on both the mock and
  read-only gateways. The stdlib HTTP handlers upgrade to RFC 6455 with Bearer
  authentication and send one `hello` then `state`/`safety` envelopes at about
  10 Hz (`jcheng-ws.v1.json`). Ping/pong and close are handled; there is no
  lease, motion, event or write path. No new runtime dependency; six tests
  cover both gateways, auth, upgrade rejection and ping.
- `scripts/humble_ci.sh`: local Humble build/test wrapper (m3, m4, m5-mock,
  m5-vendor, m6) in the `armpi-humble-moveit` image, with a disposable
  workspace copy. CI remains the artifact authority.
- `deploy/armpi-ultra/`: runtime spec, flatten/publish scripts, image lock and
  the 2026-11-25 acceptance. Published
  `ghcr.io/jcheng-robotics/armpi-ultra:20261125` (`linux/arm64`, 7.1 GB,
  digest `sha256:d4e6f3901f1c43e08f4018ff7f7b55dec21b2955dba8b98404a440a1f89df15f`);
  20 ROS nodes / 60 topics were unchanged and the container survived a host
  reboot.
- `jcheng_hardware/readonly.py`: a read-only bus bridge with strictly
  increasing servo IDs, 0–1000 pulse validation and no publish/write API.
- `jcheng_telemetry`: telemetry cache with a `measured`/`commanded`
  distinction, read-only safety view, read-only HTTP gateway, preflight,
  evidence and a short mock probe.
- `readonly.launch.py`: starts only the telemetry node; no vendor container or
  motion node.
- Domain 0/41/42/43 configuration, CycloneDDS unicast templates and read-only
  allow/deny lists.
- `scripts/check_m3_gate.sh` (frozen M3 package set) and
  `scripts/check_m4_readonly.sh`; CI job `m4-readonly`.
- `jcheng_runtime`: M5.1 ROS service/action transport with lease, safety,
  validation and stop latch; uses `MockStack` only.
- `tests_ros` (5 tests) and `scripts/check_m5_mock.sh`; CI job `m5-mock`.
- `jcheng_vendor` and `motion_vendor.launch.py`: the single `/servo_controller`
  publisher, single-joint/gripper execution, `GetBusServoState` verification and
  stop latch/hold.
- `jcheng_moveit` plan-only goal construction/validation (M6 S17), rejecting
  execute/trajectory requests; verified against real MoveIt 2.5.10 on
  2026-11-25 (`SUCCESS`, 8-point plan, no controller servers).
- `tools/replay_g8.py` and `tests/test_replay.py` (M6 S13); replay validation
  latency mean 0.0166 ms, p95 ≤0.0352 ms over 21 commands.

### Changed

- R11 breaking client changes: `POST /v1/leases` defaults to
  `deadman_required=true` and rejects an explicit false unless the server
  opted out; `POST /v1/motion/execute` requires a `holder` matching the lease;
  `DELETE /v1/leases/{id}` and `POST /v1/leases/{id}/renew` require `holder` or
  `client_id` (body or query). Missing/mismatched holders return 403/422 as
  applicable. Stop responses and motion success payloads are unchanged.
- M4/M5 motion target (2026-11-26): the `jcheng_system_core` gateway with the
  M5.2 `jcheng_vendor` hardware executor. The frozen `armpi_debug_gateway` is
  legacy and not the motion authority; its R7 race is recorded but not fixed.
- R5 is merged as a contract proposal in `jcheng-interfaces` (#8):
  `StopResponse` would add `confirmation` (request accepted / backend
  confirmed) and `physical_stop: unverified`. No schema, tag or contract hash
  change yet.
- `MotionArbiter` now has a single terminal writer and a session lock:
  `_complete_once` is the only place a result and its idempotency entry are
  written; `stop()` completes `ABORTED` but keeps the session active until the
  execute thread exits; `finish()` re-checks the lease before `COMPLETED`;
  `start()` publishes under the lock. C2/C5/C5b now pass on the mock.
- `LeaseManager` is locked and distinguishes `LEASE_REVOKED` from
  `LEASE_EXPIRED`; `SafetySupervisor` transitions are locked.
- The gateway process runs a 20 Hz `TickThread` (`sync_state` + `arbiter.tick`);
  the runtime timer no longer holds the outer lock across `tick`.
- `jcheng_runtime` no longer holds its outer lock across `execute`, `cancel`,
  `/safety_stop` or `tick`; an action cancel can reach the arbiter during a
  motion.
- The roadmap records that the P0 blocker is resolved on the mock and M3 is
  unblocked; the deployed gateway and R5 remain open.
- Gripper completion now follows the baseline semantics: timed completion plus
  bus evidence plus direction/minimum displacement, without an exact pulse
  requirement; the arm keeps the ±8 pulse tolerance.
- Recorded the three pre-fix gripper attempts that latched `UNKNOWN` under the
  exact ±8 pulse criterion (170→183, 194→207, 640→620/619). The timed semantics
  above supersede them; the accepted run is 183→645 close and 647→183 open.
- The bus default rate is 4 Hz; the gateway token is read from the environment;
  shutdown no longer calls `rclpy.shutdown` twice.

### Fixed

- R11 QA authority gaps: lease issuing now requires deadman by default
  (`deadman_required=true`, 300 ms provisional; `deadman_ms=0` rejected), with
  opt-out only through `allow_deadman_opt_out=True`; motion checks reject a
  missing holder with `NOT_LEASE_HOLDER` (legacy only through
  `require_holder=False`); the vendor node gates all `/jcheng/authority/*`
  services and `/jcheng/safety/arm|disarm|reset` behind the same
  `vendor_gate` as `ExecuteMotion` (read-only validate/get_state/capabilities
  remain); `BaseAuthority.tick` now zeroes and latches when the shared safety
  stop or an unknown safety state is seen, even without a base intent.
- R11 base intake unified lease: `BaseIntake` no longer accepts a second
  process-local lease authority. It requires an injected `LeaseView` (or an
  existing `BaseAuthority` whose view it reuses); `GatewayLeaseView` delegates
  live checks to the same `LeaseManager` the gateway uses, so a gateway-issued
  lease is accepted and a lease from a separate manager is rejected. The ROS
  node adds `lease_source=gateway|none` (default `none`), never constructs a
  `LeaseManager`, and fails closed with `RejectAllLeaseView` when no in-process
  shared view is configured. Cross-process lease sharing remains a deployment
  decision and is not implemented.
- The previous gateway's `measured` field was a command cache
  (`/controller_manager/servo_states`) and differed from the real bus by up to
  387 pulses; the read-only path now uses an independent `GetBusServoState`
  read.

## [0.1.0] — 2026-11-23

M3 mock stack.

### Added

- Pure-Python `jcheng_system_core`: safety state machine, leases, arbitration,
  mock hardware, guard, HTTP gateway, evidence and S1–S17 scenarios.
- Nine ROS packages: core, safety, authority, motion, hardware, gateway, guard,
  testkit and bringup.
- `locks/ecosystem.lock.yaml` and `verify_lock.py`, pinning interfaces v0.1.0.
- Humble `m3-mock` CI and a mock-only repository gate.

## Version policy

The system version is independent of the contract version. `major` signals an
incompatible API/lease/safety change, `minor` a new capability or profile, and
`patch` a defect or documentation fix.

# Acceptance report — jcheng-system

> Status: **inconclusive** as of 2026-12-16 for the v0.3.0 evidence set. The
> dated L5 evidence was produced on `jcheng-interfaces` v0.8.0; main now pins
> v0.9.0 and no L5 session has been run on v0.9.0.
> Operator: JerichoCheng. Reviewer: pending.
> Scope: M3 mock stack, M4 read-only integration, M5.1 mock transport,
> M5.2 supervised hardware motion, M6 offline replay/plan-only, the real MoveIt
> plan-only check, the ArmPi Ultra image rebuild/publish, the gateway
> `/v1/ws/state` path, the teleop intake, the skill-intent intake, the
> domain-42 state relay, the Cartesian planner/transport MVE client, and the
> fixed-cell PiPER X read-only/gateway/stop-path/`JOINT_STEP` bring-up. The
> 2026-12-01 additions are the supervised pick/place trial, the failed tray
> retry, the 10-trial transport hover, the depth-target dry run, the close/lift
> gate, the mid-motion lease-loss hold, the read-only ROKAE xCore AR5 backend,
> the AR5 dual-arm profile and the offline R3 streaming executor. The
> 2026-12-02 additions are the five supervised 10 Hz SERVO sessions, the
> one-run two-view fused servo, the R4 generation leases and classified stops,
> the safety-freshness/stop-lifecycle hardening, the optional reset phrase, the
> out-of-envelope arm clamp, bounded idempotency admission, R3e3c/R3e3d/R3f and
> the D19/R5/R6/R8 and ROKAE impedance/RT primitives (all offline/mock unless
> the session is named as L5). The 2026-12-03 additions are the 10 Hz live SERVO
> session with the command clamp, the P5 in-process 20 Hz stream core and
> gateway host, the offline historical-experience regression harness, the
> terminal rate-limited stream frame and the operator jaw-centre offset
> (offline/mock unless the L5 session is named). The 2026-12-04/05 additions are
> the 0.5→0.8 deg joint-deviation abort with one supervised Orin session, the
> parameterised settle tolerance, the offline contact-aware soft seat and
> home-after-seat, and the VMR chassis bridge (read-only telemetry verified;
> twist executor built but never enabled).
> The completed gates pass; S14/G8 execution, S7/S9, teleop hardware,
> multi-joint trajectory execution, a repeatable supervised pick/place, stop
> latency, the PiPER domain-41 runtime, the 20 Hz in-process stream on hardware
> and the production streaming runtime
> have not run on hardware, so the system acceptance is not complete.
> No motion was sent by this documentation change.

## Main branch (2026-12-07)

Main now pins `jcheng-interfaces` v0.9.0 (`sha256:e2688e93…`) in [configs/contract.yaml](configs/contract.yaml) ([#162](https://github.com/JCHENG-Robotics/jcheng-system/pull/162), 2026-12-07). The repository CI passed on the updated main commit. The dated evidence below retains its original contract version and scope. RSH Generation-1 hardening merged in [#159](https://github.com/JCHENG-Robotics/jcheng-system/pull/159). Its [acceptance evidence](docs/RSH-20261206-G1-REPORT.md) is offline.

## Main branch (2026-12-10)

The 2026-12-06/07 window adds offline-only evidence; nothing here is L5.
Contact-tolerant probe moves report `BLOCKED` at the measured pose inside a
configured deviation window and keep the `UNKNOWN` latch otherwise (#156); the
ROS-free pick-and-place job runs over an injected motion port with no motion
authority of its own (#156); the OCU-E1 matrix passes 14/14 fault cases and a
500-cycle soak completes 520/520 with no fd or thread growth (#158); the
`JCR-MMR-002` rename is documentation only (#161). The offline suite is 686
passed (2026-12-10). Real-robot safety remains **not verified**; the RSH report
records that its cross-repository identity check ran pre-merge.

## Main branch (2026-12-11)

The ESS close-out ([#166](https://github.com/JCHENG-Robotics/jcheng-system/pull/166))
is offline/L0–L1 only. `locks/ecosystem.lock.yaml` now pins
`jcheng-applications`, `jcheng-studio` and `jcheng-teleop` at 0.9-range
commits, with the lock entries declaring `interfaces >=0.9,<0.10` and the v0.9.0
hash, while `jcheng-mobile` keeps a
truthful `>=0.8,<0.9` pin under an explicit `interfaces_waiver` (reason, scope,
evidence, null owner, review condition, `2027-06-30` expiry). The verifier
requires those fields, a concrete `sha256:` contract hash and valid ranges,
rejects null fields before coercion, matches the checkout against the entry, and
evaluates expiry with `--as-of` (invalid dates are errors). The full offline
suite is **696 passed** (local run 2026-12-11), the repository gate is OK and the
lock reports `LOCK OK`. The feature-maturity matrix stays advisory and no
feature is promoted. Real-robot safety remains **not verified**.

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

## 1. Acceptance layers

| Level | Name | Environment | Hardware |
|---|---|---|---|
| L0 | Contract / static | CI runner | No |
| L1 | Unit | CI runner | No |
| L2 | Mock integration | In-process | No |
| L3 | Mock end-to-end | Mock gateway/topics | No |
| L4 | Replay | Recorded data | No |
| L5 | Hardware | Robot | Yes |

## 2. Gate results

| Gate | Level | Result | Evidence |
|---|---|---|---|
| M3 scenario runner (S1–S17) | L3 | pass — 15 passed, 2 skipped, 0 required failures | `e2e/reports/m3-mock.json` |
| M3 pytest | L1 | pass — 16 tests | CI `m3-mock` |
| Gateway WebSocket `/v1/ws/state` | L2 | pass — 6 tests (mock + read-only gateways, auth, upgrade, ping) | `tests/test_gateway_ws.py` |
| M4 offline pytest | L1 | pass — 28 tests (27 pass, 1 conditional skip) | CI `m4-readonly` |
| Full offline pytest suite | L1 | pass — 699 tests (local run 2026-12-16) | `tests/`; `python3 -m pytest -q` |
| ROS transport pytest suite | L1–L2 | pass — 28 passed, 2 skipped (local Jazzy, 2026-11-30; interfaces v0.5.0 built) | `tests_ros/`; `python3 -m pytest -q tests_ros` |
| M4 read-only probe | L2 | pass — `writes=0`, measured samples > 0 | `e2e/reports/m4-readonly.json` |
| M4 hardware read-only | L5 | pass — 30 min, 1799/1799 `measured`, `writes=0` | `jcheng-manipulation/docs/ecosystem/evidence/m4-readonly-20261123/` |
| ArmPi Ultra image rebuild + publish | L5 | pass — 20 nodes / 60 topics identical, colour ~6.5 Hz, aligned depth ~3.9 Hz, reboot persistent | `deploy/armpi-ultra/docs/ACCEPTANCE-20261125.md` |
| M5.1 ROS transport | L2–L3 | pass — 5 tests | `tests_ros/`; CI `m5-mock` |
| M5.2 hardware motion | L5 | inconclusive — joint, gripper, stop, lease/limit rejection pass; S7/S9 not run | `jcheng-manipulation/docs/ecosystem/evidence/m52-final-20261124/` |
| PiPER SERVO sessions | L5 | Partially verified — five supervised sessions, 11/11 (or 6/6) setpoints `COMPLETED` at 10 Hz (joint1 +0.01/+0.05; joint1/2/3; all six joints; 0.1 rad/s joint1), final per-joint errors <0.0005 rad, tick `MOTION_ACTIVE`, stop latched; no fused target or speed calibration | `deploy/piper-cell/evidence/20261202_servo_minimum/` |
| M6 S13 replay | L4 | pass — 21/21 decisions; validate mean 0.0166 ms, p95 ≤0.0352 ms | `jcheng-manipulation/docs/ecosystem/evidence/m6-s13-20261124/` |
| M6 S17 plan-only | L1 | pass — construction and rejection tests | `tests/test_moveit_plan_only.py` |
| M6 S17 real MoveIt plan-only | L5 | pass — MoveIt 2.5.10, `SUCCESS`, 8-point plan, 0 controller servers, no command topics | `jcheng-manipulation/docs/ecosystem/evidence/m6-s17-20261125/` |
| ArmPi Ultra image rebuild | L5 | pass — 7.1 GB image preserves 20 nodes / 60 topics and survives reboot | `deploy/armpi-ultra/docs/ACCEPTANCE-20261125.md` |
| Teleop intake (system core) | L2 | pass — 7 tests (step, lease, sequence, deadman, timeout, stop, mode) | `tests/test_teleop.py` |
| Teleop ROS subscriber | L2 | pass — 3 tests (step, deadman release, safety stop) | `tests_ros/test_teleop_runtime.py` |
| State relay (domain 0/41 -> 42) | L1 | pass — 6 parser + 3 two-context tests (local Jazzy) | `tests/test_state_relay.py`; `tests_ros/test_state_relay.py`; `docs/STATE-RELAY.md` |
| Skill-intent intake core | L1–L2 | pass — 17 tests (validation, lease lookup, deadman, latch, clamping) | `tests/test_skill_intake.py`; `docs/SKILL-INTAKE.md` |
| Skill-intent runtime subscriber | L2 | pass — 6 tests_ros (teleop + skill); no hardware | `tests_ros/test_teleop_runtime.py` |
| Cartesian planner | L1 | pass — 10 tests (FK/IK, line sampling, workspace/table guards) | `tests/test_kinematics.py`; `docs/CARTESIAN-PLANNER.md` |
| Transport MVE client | L1–L2 | pass — 9 tests (registry/tool, hover goal, rejection, fake-bridge gateway round trip) | `tests/test_transport.py`; `docs/TRANSPORT-MVE.md` |
| Teleop simulation bridge (ArmPi/Gate-2) | L3 | pass — ArmPi joint1 0→0.205 rad; Gate-2 both joints ≈±0.125 rad on domain 42 | `e2e/reports/20261126_teleop_sim/`; `e2e/reports/20261126_teleop_sim_gate2/`; `e2e/reports/20261126_teleop_domain42/` |
| P0 concurrency probe C1–C5 | L3 | pass — zero double terminals; 30-iteration stop/execute stress | `e2e/reports/20261126_concurrency_probe_r2/` |
| PiPER X P2 read-only CAN | L5 | partial, read-only — 30 min, `tx_packets=0` on both channels, decoded joints match `piper_sdk` 0.6.2 | `e2e/reports/20261128_piper_readonly/` |
| Dual NERO CAN profile | L5 | partial, host configuration only — two driver re-binds restored both names, services and feedback frames; host reboot not tested; no CAN frame sent by the profile | `deploy/nero-cell/README.md`; `tests/test_nero_cell_can.py` |
| PiPER HTTP gateway start (Orin) | L5 | pass, read-only — unit `active`, `/v1/health` 200, `DISARMED`, fresh `/v1/state`, tx unchanged | `deploy/piper-cell/evidence/20261129_gateway_start/` |
| First system-layer PiPER trajectory | L5 | partial — joint2 0→+0.02→0 rad, `COMPLETED`, `bus_verified=true` | `deploy/piper-cell/evidence/20261129_system_trajectory/` |
| R38 small-range calibration | L5 | partial — j2/j3/j4 ±2° tracked 1:1, settle errors 0.003–0.084° | `deploy/piper-cell/evidence/20261129_r38_calibration/` |
| PiPER stop-path fix and fault latch | L1 | pass, mock — hold-at-measured, fallback, kind gate and `SAFETY_FAULT` tests; hardware validation pending | `tests/`; `deploy/piper-cell/evidence/20261129_stop_path_failure/` |
| PiPER `JOINT_STEP` executor and domain-41 goal | L1 | pass, mock — 14 executor tests + 6 tests_ros (step COMPLETED, validate, STEP_LIMIT, START_STATE, unknown joint, unsupported kind) | `tests/test_piper_executor.py`; `tests_ros/test_piper_runtime.py` |
| PiPER supervised pick/place MVE | L5 | pass — one trial: grasp, transport, seat, release; all motions `COMPLETED` with bus verification; no repeatability or accuracy claim | `deploy/piper-cell/evidence/20261201_pick_place/` |
| PiPER tray pick/place retry | L5 | **failed at place** — pick and lift completed, but the tray did not seat or align; no further attempt; the seating is open-loop | `deploy/piper-cell/evidence/20261201_tray_retry_pick_place/` |
| Measured place-slot target | L5 | partial — seated-tray slot `(0.19908, 0.00044)` m, yaw `0.973°`, rim 4.8 mm; +6.9 mm x / +14.1 mm y from the old default; perception's 2026-12-04 midline-anchored re-fit moves it to `(0.19905, 0.00248)` m (yaw unchanged); one seated image | `deploy/piper-cell/targets/place_slot_20261201.json`; `jcheng-perception/evidence/slot_target_20261201/` |
| Transport hover repeatability | L5 | pass — 10/10 hovers `COMPLETED`; bus-FK ε p95 0.690 mm; ε + camera η-repeat p95 0.72 mm; not a grasp | `deploy/piper-cell/evidence/20261201_transport_repeat10/` |
| Depth-target MVE dry run | L3 | pass, plan only — full seven-segment plan; no `/v1/motion/*` command; the translucent tray depth payload is rejected | `deploy/piper-cell/evidence/20261201_depth_target_dry_run/` |
| PiPER close/lift gate | L1 | pass, offline — lift is refused unless the close feedback is in the accepted band | `deploy/piper-cell/evidence/20261201_close_lift_gate/`; `tests/test_piper_executor.py` |
| PiPER mid-motion lease-loss hold | L5 | pass — one supervised run; hold at the measured pose, firmware stayed in CAN mode, no sag | `e2e/reports/20261201_piper_lease_loss_hold/` |
| ROKAE xCore read-only backend | L5 | partial, read-only — connects, reads NRT joint position/velocity/torque and disconnects on both AR5 controllers; no power or motion | `ros2_ws/src/jcheng_rt_executor/docs/ROKAE-BACKEND.md`; `configs/robots/ar5/` |
| R3 timed-segment streaming executor | L1–L2 | pass, offline/mock — 12 core + 4 watchdog + 8 C++ + 11 Python cases; loopback plan/hold smoke; production runtime unchanged | `ros2_ws/src/jcheng_rt_executor/`; `tests_ros/test_streaming_loopback.py` |
| R3e3c chain intake, R3e3d measured completion, R3f freshness/RT gates | L1–L2 | pass, offline/mock — chain-scoped `SubmitStreamingPlan` (13 service + 2 node cases), measured-completion tracker (16+5+1), timing/state/qualification primitives (15+16 C++ cases); no hardware stream | `tests/test_streaming_service.py`; `tests/test_streaming_session.py`; `ros2_ws/src/jcheng_rt_executor/` |
| PiPER safety freshness and stop lifecycle | L1 | pass, offline — per-field feedback receipt validation, stale/NaN/future rejection, stop-before-write ordering, stop-hold guards over reset/abort/unknown/terminal paths; no hardware stop latency | `tests/test_safety_freshness.py`; `tests/test_piper_stop_safety.py` |
| Bounded idempotency admission | L1 | pass, offline — duplicate/replayed execute cannot start a second execution or overwrite a terminal; no contract change | `tests/test_idempotency.py` |
| Optional reset phrase, out-of-envelope arm clamp | L1 | pass, offline — reset without a phrase by default; arm targets clamped, non-finite rejected, gripper limits retained; S8 scenario updated | `tests/test_safety.py`; `jcheng_testkit` S8 |
| D19 identity, R5 masks, R6 CAN health, R8 refill | L1 | pass, offline/mock — unit-tested primitives with no runtime wiring | `tests/test_execution_identity.py`, `test_observation_mask.py`, `test_can_health.py`, `test_refill*.py` |
| Two-view Cartesian servo (fused) | L5 | partial — 100/100 `COMPLETED`, median tick 0.1998 s (5.0 Hz), settled 0.84 mm / 0.16 deg; one run, producer average below 5 Hz, no grasp/place | `deploy/piper-cell/evidence/20261202_servo_fused/` |
| 10 Hz live SERVO with the command clamp | L5 | partial — run 1 (pre-fix) 61/62 then `STEP_LIMIT`; runs 2-3 300/300 each, pos_err p95 8.7 / 10.7 mm, tray moved 42-68 mm/s; run 4 (producer off) 150/150 at tick p95 102.2 ms; with the co-located producer tick p95 144-150 ms, so the 110 ms bound is not met; gateway evidence writer did not append | `deploy/piper-cell/evidence/20261203_servo_10hz/` |
| P5 in-process 20 Hz SERVO stream | L1 | pass, mock — ROS-free `ServoStream` core (9), setpoint sink, opt-in gateway host (10 lifecycle cases), arm+lease helper; no 20 Hz hardware run, acceptance pending | `tests/test_servo_stream.py`; `tests/test_piper_servo_host.py`; `docs/SERVO-STREAMING.md` |
| Historical-experience regression harness | L1 | pass, offline/mock — smoke/regression/full levels; external JCR-MMR-002 corpus, no DDS/device/vendor stack; not a production gate | `scripts/historical_regression.py`; `evidence/20261203_historical_regression/` |
| Rate-limited stream frame terminal, jaw-centre offset | L1 | pass, offline — a rate-limited streaming frame completes `ABORTED`; `--target-offset-cell-y` default 0.0 with test | `tests/test_stream_rate_limit_terminal.py`; `tests/test_grasp_mve.py` |
| VMR telemetry (read-only) | L5 | pass, read-only — odom/pose/battery/diagnostics/points live on the Orin; two active chassis exceptions; no TF by default; no motion | `docs/VMR-BRIDGE.md`; `ros2_ws/src/jcheng_vmr_bridge/` |
| VMR gated twist executor and base bridge | L1–L2 | built, never enabled — guard 6/6 on x86 and Orin; 4 bridge tests; opt-in accept-path probe; executor `enabled=false`, no SDK/twist call | `ros2_ws/src/jcheng_vmr_bridge/`; `tests_ros/test_base_bridge.py`; `docs/VMR-BRIDGE.md` |
| Joint-deviation abort 0.8 deg | L5 | partial, one supervised session — recover 8 s, close 56.3 mm (gate 56.0-59.5), lift `COMPLETED`; no evidence bundle or repeat | commit #152; no evidence directory |
| Parameterised settle tolerance | L1 | pass, offline — stack/gateway default 0.5, executor class default 0.8, non-positive rejected, env override covered | `tests/test_piper_gateway_stack.py`; `tests/test_piper_executor.py`; `docs/SAFETY.md` |
| Contact-aware soft seat / home-after-seat | L1 (code only) | **not validated** — `--soft-seat`/`--home-after-seat` implemented; no unit test, no hardware run, no torque control | `deploy/piper-cell/grasp_mve.py` |
| Deployed gateway stop-fix check | L0 | **finding, open** — the 2026-11-30 Orin deployment copy printed 0 for `def piper_hold_pose`; redeploy/rebuild/restart required before arming | `docs/TRANSPORT-MVE-SESSION.md` |

## 3. Verified claims

### M3 — mock stack (2026-11-23)

- `jcheng_testkit` S1–S17: 15 passed, 2 skipped, 0 required failures; S13 and
  S17 were the planned skips.
- 16 `pytest` tests; Humble `m3-mock` built interfaces + 9 system packages.
- `verify_lock.py`: interfaces v0.1.0, contract hash and profile hash match the
  remote tag.
- No non-`jcheng_hardware` publisher; stop, stale state, limits, workspace,
  table, guard and bus failures reject or latch.

### Gateway WebSocket `/v1/ws/state` (2026-11-26)

- Both the mock and read-only gateways upgrade `GET /v1/ws/state` to RFC 6455
  with Bearer authentication.
- The server sends one `hello` envelope and then `state`/`safety` envelopes at
  about 10 Hz using `jcheng-ws.v1.json`; client ping returns pong and client
  close ends the stream.
- Six tests cover the mock and read-only streams, missing-token rejection,
  non-upgrade rejection and ping/pong; no hardware and no new dependency.
- The stream has no lease, motion, event or write path.

### M4 — read-only, offline (2026-11-23)

- 28 `pytest` tests pass (one conditional skip), including read-only cache,
  bridge, gateway, preflight, evidence and the short probe.
- `jcheng_readonly_probe`: `writes=0`, `measured_samples>0`, preflight
  `ok=true`.
- `scripts/check_m4_readonly.sh`: no command publisher, no write service, no
  device path.

### M4 — read-only, hardware (2026-11-23)

- 30 minutes (1798 s): **1799/1799 samples `truth=measured`,
  `verification=bus`, `writes=0`, `ok=true`**.
- Independent `GetBusServoState` readings match the new node item by item. The
  old gateway's `measured` was `/controller_manager/servo_states` (a command
  cache) and differed from the real bus by up to 387 pulses; M4 uses the
  independent bus read as the reference.
- Domain 42 sees only `/parameter_events` and `/rosout`; no vendor command
  topic.
- `/jcheng/telemetry/state` has one publisher, `jcheng_telemetry`; no command
  publisher exists.
- The camera `/depth_cam/rgb/image_raw` had no publisher at the time; `/tf` was
  healthy; `/tf_static` TRANSIENT_LOCAL QoS was not yet adapted.
- No motion command was sent; the vendor container was not restarted.

### M5.1 — mock ROS transport (2026-11-24)

- 5 `tests_ros` pass: service round-trip, lease, safety arm, stop latch, action
  completion with bus confirmation.
- `scripts/check_m5_mock.sh` passes: runtime uses `MockStack` only; no vendor
  command publisher, no write service, no device path.
- `m5-mock` builds interfaces + 11 system packages and runs `pytest` and
  `tests_ros`.
- No robot connected, no motion command.

### M5.2 — supervised hardware (2026-11-24, core)

- Preconditions: `DISARMED` → `ARMED_IDLE`, lease granted,
  `ValidateMotion=approved`.
- joint1 +0.05 rad: `COMPLETED`, `bus_verified=true`; bus 505 vs target 512
  (7 pulses, tolerance 8).
- Gripper close 183→645 (target 700) and open 647→183 (target 170): both
  `COMPLETED`, `bus_verified=true`. The gripper uses the baseline semantics:
  timed completion + bus evidence + direction/minimum displacement, without an
  exact pulse requirement.
- History: three earlier attempts under the exact ±8 pulse criterion latched
  `UNKNOWN` (170→183, 194→207, 640→620/619); see
  [M5 scope](docs/M5-SCOPE.md) and `docs/ACCEPTANCE.zh-CN.md`.
- Stop: `ABORTED`/`STOP_LATCHED`, hold 0.266 ms, client 48.4 ms. After the stop
  the action server no longer exists and new commands are rejected.
- No lease → `NO_LEASE`; out of limit → `JOINT_LIMIT`; both rejected.

### M6 — offline (2026-11-24)

- `g8_acceptance_20261123/g8_run.json`: 11/11 commands have the same decision.
- `studio_g8_fast/20261121/run2.json`: 10/10 commands agree.
- The only limit difference is the profile's four-decimal rounding versus the
  baseline value (max 5.9e-5 rad); replay boundary normalization is ≤1e-3 rad
  and recorded. Runtime safety checks were not modified.
- `tests/test_replay.py` passes synthetic valid/invalid cases.
- `jcheng_moveit/plan_only.py` constructs and validates `plan_only=true` and
  rejects execute/trajectory; `tests/test_moveit_plan_only.py` passes.
- Validation latency over the 21 replayed commands: mean 0.0166 ms,
  p95 ≤0.0352 ms, max 0.0352 ms.
- No motion was executed.

### M6 — real MoveIt plan-only (2026-11-25)

- MoveIt 2.5.10 arm64 (`ros-humble-moveit-ros-move-group`) with the vendor
  `armpi_ultra_moveit_config` 0.3.0 on the ArmPi container; domain 42,
  CycloneDDS, OMPL RRTConnect.
- `move_group.launch.py allow_trajectory_execution:=false`; no controller
  manager was started.
- One `MoveGroup` goal (`group=arm`, start supplied, target `joint1=0.10`,
  `plan_only=true`) returned `SUCCESS`, 8 trajectory points, planning time
  0.050016 s.
- No execution path: `/arm_controller` and `/gripper_controller`
  FollowJointTrajectory actions had 0 servers, no command topics existed, and
  no `/execute_trajectory` goal was sent.
- The vendor config requests TRAC-IK; no arm64 package exists, so the local
  copy uses KDL with `position_only_ik=true` (original preserved as
  `kinematics.yaml.trac-ik`). This is a local config adaptation, not a
  repository change.
- Evidence: `jcheng-manipulation/docs/ecosystem/evidence/m6-s17-20261125/`.
- No robot motion command was sent.

### PiPER X — read-only and gateway bring-up (2026-11-28/29)

- P2 read-only: 30 min of passive CAN on both fixed-cell channels,
  `tx_packets=0` for the whole window, no bus errors, decoded joints match
  `piper_sdk` 0.6.2 byte for byte. No enable, motion, DDS or camera. This is not
  a P3 claim.
- Gateway start: `jcheng-piper-gateway.service` (manual start, loopback 8768,
  domain 41) was `active`, `/v1/health` returned 200, `/v1/state` showed fresh
  measured joints, safety was `DISARMED`, and both `tx_packets` counters were
  unchanged. No arm, lease or motion command. The unit is `disabled` at boot.
- First system-layer trajectory: after arm + lease, `POST /v1/motion/execute`
  ran `joint2` 0 → +0.02 rad → 0 over 2.0 s. Result `COMPLETED`,
  `bus_verified=true`, measured back to start; `can_follower1` tx 56380 → 56513,
  `can_leader1` unchanged at 125. Disarmed and stopped afterwards. One arm, one
  trajectory; no pick-and-place, stop-latency test, gripper or DDS runtime.
- R38: operator-side follower runs at `j2 ±2°`, `j3 ∓2°`, `j4 ±2°` tracked 1:1
  with settle errors 0.003–0.084°, returning to a shared zero. This revises the
  earlier vendor-zero-offset inference: the rest pose was outside the URDF
  command envelope and the firmware clamped it. The envelope and
  confirmation-token guards refused the malformed steps without sending frames.
- Stop path: the 2026-11-29 in-flight test showed `0x150 emergency_stop=0x01`
  put the controller into EMERGENCY_STOP/STANDBY and the arm sagged about 34° on
  j4/j5. The executor now holds at the measured pose (`piper_hold_pose`, 0.5 s)
  and uses the vendor quick stop only as a fallback; `PiperStack.sync_state`
  latches `SAFETY_FAULT` on a non-normal `arm_status` or unexpected `ctrl_mode`.
  Mock tests cover the behaviour; hardware validation is pending.

### State relay to the capability plane (2026-11-30)

- `jcheng_state_relay` copies `RobotState` from domain 41 to domain 42 with two
  rclpy contexts; the copy keeps header stamp, seq, `truth` and `verification`
  unchanged (no relabel, no re-stamp). 6 ROS-free config tests and 3 local
  Jazzy two-context tests pass; a non-42 sink or a source outside 0/41 is
  rejected before any DDS context is created.
- **Unverified:** the real Pi/laptop topology, CycloneDDS discovery, timing at
  10 Hz and a systemd unit. No hardware session was involved.

### PiPER `JOINT_STEP` and transport MVE (2026-11-30)

- `PiperTrajectoryExecutor` accepts `JOINT_STEP` in addition to
  `JOINT_TRAJECTORY`. Validation runs the same `HardwareAuthority.validate_arm`
  gate; execution resolves the step to a measured-start, single-target move at
  `duration_s` and keeps the per-frame bus confirmation. `GRIPPER` remains
  `UNKNOWN_KIND`. The domain-41 runtime goal handler accepts `JOINT_STEP` too.
  14 executor tests and 6 tests_ros pass on the mock.
- **Hardware: one clean step (2026-12-01).** The earlier 3.0 s step was aborted
  by the Studio's then-fixed 2 s execute timeout; the Studio released the lease
  mid-motion and the unbraked arm sagged outside the envelope. After the fix,
  one supervised 3.0 s `JOINT_STEP` completed with `bus verified final target`
  (`jcheng-studio/evidence/20261201_piper_m2b_step/`). It is one run, not a
  repeatability or stop-latency series.
- `jcheng_system_core.kinematics` (10 tests) and the transport client (9 tests)
  pass offline. The gateway round trip uses `PiperStack` with
  `FakePiperBridge`; the target parser accepts the median centre within 5 mm.
- **Unverified before 2026-12-01:** every real transport/hover, the post-execute
  bus TCP error against a real arm, and the cell/tool verification labels (cell
  partially verified, tool unverified). The 2026-12-01 hover and pick/place
  sessions partially close the hover measurement; see the next section.

### PiPER supervised 2026-12-01 evidence

- **Transport hover:** 10/10 supervised hovers completed. Bus-FK ε p95 was
  0.690 mm; the ε + camera η-repeat p95 was 0.72 mm. This is repeatability of a
  hover, not a grasp, cell accuracy or transport result.
- **Pick/place:** one supervised trial completed one grasp, transport, seat into
  the printed frame and release, with bus-verified motions
  (`deploy/piper-cell/evidence/20261201_pick_place/`). The trial found and fixed
  a cell-to-base inversion and an HTTP timeout/lease bug.
- **Tray retry:** **failed at the place** — pick and lift completed, but the
  tray did not seat or align; the seat is open-loop and the operator confirmed
  the failure (`deploy/piper-cell/evidence/20261201_tray_retry_pick_place/`).
- **Depth target dry run:** a seven-segment plan was generated from a depth
  payload with no `/v1/motion/*` command; the translucent tray depth payload is
  rejected by the size gate (`deploy/piper-cell/evidence/20261201_depth_target_dry_run/`).
- **Lease loss:** a deliberate mid-step lease release held at the measured pose
  with the firmware in CAN mode, not a quick stop
  (`e2e/reports/20261201_piper_lease_loss_hold/`).
- **ROKAE xCore:** read-only joint state was read on both AR5 controllers; no
  power or motion. The AR5 dual-arm profile is a description only.

### Offline additions 2026-12-06/07 (L1–L2)

- **Contact-tolerant probe / classified `BLOCKED`:** inside a configured
  `contact_max_deg` window a blocked `contact_tolerant` move reports `BLOCKED`
  with the measured pose and holds there without a stop latch; with the window
  disabled it still latches `UNKNOWN`, and no measured state fails closed.
  Covered by `tests/test_piper_executor.py`. Not run on hardware.
- **ROS-free pick-and-place job:** `jcheng_system_core/jobs.py` drives the
  proven sequence over an injected port; `tests/test_jobs.py` uses a fake port
  and no device or DDS. The job holds no motion authority of its own.
- **OCU-E1 fault matrix and soak:** 14/14 fault cases pass on the in-process
  `MockStack`; the 500-cycle soak completed 520/520 with no fd or thread
  growth. Six pre-existing safety gaps are recorded and unchanged
  (`docs/ocu/E1-FAULT-INJECTION.md`, `evidence/20261206_ocu_faults/`). No DDS,
  device, hardware e-stop or new motion path; the software latch is not an
  emergency stop.
- **RSH Generation-1:** merged in #159 with offline regression coverage
  (`tests/test_rsh0*.py`, `scripts/rsh_safety_regression.py`). The hardware
  safety-feedback interface is unconnected and real-robot safety is unverified.
- **Naming:** the `JCR-MMR-002` rename in docs, evidence and URDF provenance
  comments is documentation only.

## 4. Not verified

| Item | Reason | Risk |
|---|---|---|
| S7 stale-state injection | Not run on hardware | Stale state may not be rejected as designed |
| S9 runtime unauthorized publisher | Not implemented (2027-01-01) | A foreign hardware publisher is not detected |
| Trajectory execution via MoveIt | Plan-only was requested; no controller server exists | Execution integration is unproven |
| Pose/Cartesian goals and obstacles | Only one joint-space goal was planned | Planner behavior may differ for other goals |
| S14 hardware base | Not run | Base intent path unproven |
| Full G8 re-run | Not run | End-to-end system path unproven |
| Domain 0 → 41/42 bridge | Not implemented | Capabilities cannot consume telemetry without joining domain 0 |
| `/tf_static` TRANSIENT_LOCAL QoS | Not adapted | Static transforms may be missed |
| Unattended operation | Requires an operator; vendor restart moves the arm | Not suitable for unattended motion |
| Teleop hardware / PiPER X L3 | Only mock and domain-43 simulation bridge paths exist | No teleop hardware or PiPER X claim |
| PiPER domain-41 DDS runtime | Authored offline; no launch, unit, deploy or hardware run | The DDS `ExecuteMotion` surface is unproven |
| PiPER multi-joint / repeatable pick-and-place | One supervised pick/place trial passed and a later tray retry failed at the seat; no repeatability, seating-verification or stop-latency measurement exists | The single pass is not a success rate; the failed retry shows the open-loop seat can miss |
| PiPER stop-path fix on hardware | Mock tests only; the deployed 2026-11-30 copy also lacked `piper_hold_pose` | The hold/fallback behaviour may differ on the controller |
| PiPER `JOINT_STEP` repeatability | One clean 3.0 s step completed on 2026-12-01; no repeat or stop-latency series | The step path has one positive hardware record, not a rate |
| Transport MVE full sequence | 10/10 supervised hovers and a dry run passed; no supervised full transport with stop-latency | The hover, cell/tool transforms and bus TCP error are only partially proven |
| PiPER seating verification | The place is open-loop; the 2026-12-01 tray retry did not seat and was confirmed only by the operator | A success cannot be detected without an operator or a sensor |
| Domain-42 state relay deployment | Local Jazzy two-context test only | DDS discovery and timing on the real cell are unproven |
| R3 streaming executor production path | Offline/mock only; the production runtime and `MotionArbiter` path are unchanged | Multi-joint streaming and RT behaviour are unproven |
| R3e3d measured-completion and R3f gates on hardware | Synthetic/offline cases only; no hardware stream | The measured-completion and RT-qualification gates are unproven on a real controller |
| PiPER stop latency and physical stop | The stop lifecycle is unit-tested, but no latency series or physical-stop test exists; `physical_stop=unverified` | Stop timing and the unbraked arm behaviour remain unknown |
| D19/R5/R6/R8 runtime wiring | Primitives are unit-tested; none is connected to the runtime/arbiter | Identity, masks, CAN-health gating and refill are not enforced in production |
| SERVO closed loop and repeatability | Five 10 Hz sessions, one fused 5 Hz run and the two 10 Hz live tracking runs; the tick p95 is 144-150 ms with the co-located producer and the wrist metric is 21-69 mm across poses | No closed-loop rate, accuracy series or repeatability claim; the wrist stays advisory |
| P5 20 Hz stream on hardware | Only the offline/mock core and gateway host exist; no sustained 20 Hz session has run | In-process stream timing, p95 tick and clean-stop behaviour are unproven |
| Rate-limited stream `ABORTED` on hardware | Unit-tested only | No hardware stream has exercised the terminal path |
| Historical regression as a production gate | Mock-only harness over an external corpus; no real device or vendor stack | It is a regression aid, not an acceptance gate |
| R38 joint extremes, velocity/acceleration, gripper | Not measured | Profile limits stay simulation-only |

## 5. Limitations

- M3 evidence is mock; M4 is read-only; M5.2 core motions, the S17 real
  plan-only check and the PiPER gateway/trajectory runs are the hardware
  results.
- The PiPER trajectory evidence is one 0.02 rad joint move, one supervised
  single-trial pick/place, one failed tray retry and ten hover repeats; there is
  no repeatable pick/place, seating verification or stop-latency series.
- R38 remains partial: joint extremes, velocity/acceleration at speed and the
  gripper are unmeasured, so the `piper_x` limits are simulation-only.
- The PiPER stop is a software hold/quick stop, not an e-stop; the 2026-11-29
  failure showed the vendor e-stop path can sag the arm, and the 2026-11-30
  deployed copy still needs the stop-fix redeploy.
- The PiPER `JOINT_STEP` path has one clean 3.0 s hardware step; it is not a
  repeatability or stop-latency result, and the deployed copy must be rebuilt
  with the current fix before the next run.
- The transport MVE has 10/10 hover repeats and a depth-target dry run; a full
  supervised transport with a verified seat has not run, the cell transform is
  partially verified and the tool is unverified.
- The 2026-12-01 pick/place trial found and fixed a cell-to-base inversion and a
  timeout/lease bug; the fix is covered by a regression assertion, but the
  session is not a metrology result.
- The measured place-slot target is a single seated image (partially verified);
  it explains the old target offset but is not a repeated fixture measurement.
- R3 streaming is offline/mock only; the production runtime and arbiter path are
  unchanged.
- S17 used KDL rather than the vendor's TRAC-IK because no arm64 TRAC-IK package
  exists; the planning result is real, but the IK plugin differs from the vendor
  configuration.
- S7/S9 residuals remain open.
- The telemetry runs in vendor domain 0; domain isolation is not yet complete.
- No e-stop, brake, independent encoder or self-collision model.
- The base is open-loop with no odometry.
- The repository is MIT; third-party redistribution obligations are not yet
  verified.

## 5.1 Post-acceptance note — skill-intent intake and contract pins (2026-12-01)

`jcheng-interfaces` v0.7.0 (SERVO + ethernet_arm backend/impedance) is pinned in
`configs/contract.yaml`, the lock and the CI tag clones. The `jcheng_runtime`
now subscribes to `/jcheng/intent/skill`, validates the proposal, resolves the
active arm lease (the policy holds none) and converts the chunk into bounded
`JOINT_STEP`s through the arbiter. This is a mock/simulation path: the
domain-42 state relay exists (`docs/STATE-RELAY.md`) and the camera relay is in
`jcheng-perception` (`docs/RELAY.md`), but neither is deployed on a real cell
and the learning node's camera-key binding is a deployment decision. Any
hardware session remains out of scope, and the acceptance status stays
`inconclusive` for hardware. The runtime and the deployed gateway must be
restarted from the v0.7.0 code; the lock pins applications `24690b77`, studio
`b5700179` and teleop `c7109e18`.

## 5.2 Post-acceptance note — R4 generation leases and stop kinds (2026-12-02)

`jcheng-interfaces` **v0.8.0** (tag `v0.8.0`, commit `a88d2617`) is pinned in
`configs/contract.yaml`, the lock and the CI tag clones. It adds
`ControlLease.generation`, `SafetyState.safety_generation`/`stop_kind` and the
`LEASE_GENERATION_STALE` code. The system binds every lease to the safety
generation at issuance; latch/reset/disarm increment it, so a reset never
revives an older lease and the client must re-acquire. `docs/SAFETY.md`
documents the five stop terms (HOLD/CANCEL/CONTROLLED/PROTECTIVE/EMERGENCY).
This slice is offline/mock only: no SDK, no RT start and no hardware session.
The acceptance status remains `inconclusive` for hardware. The lock pins
applications `3d3821d`, studio `b1a26d6` and teleop `9c5aaa1`.

## 5.2 Post-acceptance note — two-view fused Cartesian servo (2026-12-02)

`deploy/piper-cell/servo_cartesian_session.py --live` closed a supervised
fused-target servo loop on the Orin (contract 0.7.0, gateway source-run,
perception PR #50 squash `7108efe`). One run: 100/100 `SERVO` setpoints
`COMPLETED` at a median 0.1998 s tick (5.0 Hz, mean 0.2001 s), settling at
0.84 mm / 0.16 deg with the two-view weights top 0.30 / wrist 0.70; the
safety was `MOTION_ACTIVE` throughout and a clean `/v1/motion/stop` left
`STOP_LATCHED`. A second probe at 2.0 deg/tick hit `STEP_LIMIT` on tick 66
(0.052 rad > 0.050 rad), so the next session uses 1.8 deg/tick. The producer's
average update rate stayed below 5 Hz under client load, the wrist position
still uses the four-corner plane fallback, and no grasp, place or seated-place
success is claimed. This is one run, not a repeatability result; the system
acceptance stays `inconclusive` for hardware. Evidence:
`deploy/piper-cell/evidence/20261202_servo_fused/`.

## 5.3 Post-acceptance note — 2026-12-02 safety and execution hardening

The 2026-12-02 hardening wave is **offline/mock only** unless stated. It adds:

- generation-bound leases and five classified stop kinds (`HOLD`, `CANCEL`,
  `CONTROLLED`, `PROTECTIVE`, `EMERGENCY`) on contract v0.8.0, with
  `LEASE_GENERATION_STALE` rejecting any pre-stop/pre-reset lease;
- per-field feedback freshness in the safety chain (joints 1–6 + status),
  with missing/NaN/±Inf/negative/future samples treated as unverifiable and a
  silent or partially frozen bus latching `STATE_STALE`;
- stop-before-write ordering and stop-hold guards covering reset/arm, the
  `_aborted`/`_unknown` holds and the terminal result/evidence path, plus
  honest, window-aware stop outcome reporting;
- bounded idempotency admission so a duplicate or replayed execute cannot start
  a second execution or overwrite a terminal;
- an optional reset confirmation phrase (default off) and an out-of-envelope
  clamp policy for arm targets (`JOINT_LIMIT` remains for the gripper);
- R3e3d measured completion and R3f freshness/RT-qualification primitives, and
  the D19/R5/R6/R8 offline primitives, none wired to the production runtime.

These close SYS-001/SYS-002 (TD-0001/TD-0002) at the unit level only. The
physical stop, stop latency, the RT loop and every D19/R5/R6/R8 runtime wiring
remain **Unverified**, so the system acceptance stays `inconclusive`.

## 5.4 Post-acceptance note — P5 in-process stream and 10 Hz live SERVO (2026-12-03)

The 2026-12-03 SERVO work is **partially verified on hardware** for the 10 Hz
HTTP client and **offline/mock only** for the in-process 20 Hz host.

- `deploy/piper-cell/servo_cartesian_session.py` now releases its lease in the
  `finally`, paces requests below the 20 req/s cap (`--max-requests-per-second`,
  default 18) with bounded retries for `429/502/503/504`, and clamps every
  setpoint against the last commanded target (`--max-command-delta-deg`, default
  2.5 deg). The next tick's `current` comes from the bus-verified
  `measured_positions`.
- One supervised 10 Hz session on the Orin: run 1 (pre-fix) completed 61/62
  setpoints and tripped `REJECTED STEP_LIMIT 0.064 rad > 0.050` at tick 62 when
  the moving target first saturated the 2 deg step. Runs 2 and 3 completed
  300/300 each with pos_err p95 8.7 / 10.7 mm while the operator moved the tray
  at 42-68 mm/s. Run 4 (producer off) completed 150/150 at tick p50 100.0 /
  p95 102.2 ms; with the 10 Hz top producer co-located on the Orin the tail is
  144-150 ms, so the <= 110 ms bound is met by the client + gateway path alone
  and **not** with the co-located producer. The gateway evidence writer did not
  append (`evidence_id` empty); the client JSONL is the primary record.
  Evidence: `deploy/piper-cell/evidence/20261203_servo_10hz/`.
- The P5 core (`jcheng_system_core.servo_stream`), the in-process
  `PiperServoStreamSink`, the opt-in `PiperServoStreamHost` and the
  `servo_stream_lease.py` arm+lease helper are unit-tested (9 + 10 cases). The
  host never arms or leases; it stops latched on a lost lease, a latched safety,
  a refused setpoint or an exhausted hold budget. No 20 Hz hardware run exists
  and the P5 acceptance (sustained 20 Hz >= 60 s, p95 tick <= 60 ms, zero
  STEP_LIMIT/timeout rejections, clean stop) is pending.
- Also offline/mock: the historical-experience regression harness
  (`scripts/historical_regression.py`, smoke/regression/full over an external
  JCR-MMR-002 corpus, never joins DDS or opens a device), the terminal `ABORTED` result
  for a rate-limited streaming frame, and the explicit operator jaw-centre
  offset (`grasp_mve.py --target-offset-cell-y`, default 0.0).
- The system acceptance stays `inconclusive` for hardware: the physical stop,
  stop latency, the 20 Hz in-process stream and every D19/R5/R6/R8 runtime
  wiring remain **Unverified**.

## 5.5 Post-acceptance note — 0.8 deg abort, settle parameter and VMR bridge (2026-12-04/05)

This wave is **one supervised hardware session** for the joint-deviation abort
and **offline/mock or read-only** for everything else.

- The executor's joint-deviation abort moved from 0.5 to 0.8 deg. A grasp
  pre-position that reached its final target (max position error 0.01 mm) read
  exactly 0.50 deg and was reported `MOTION_OUTCOME_UNKNOWN`, aborting every
  pick. With 0.8 deg a supervised Orin session completed recover (8 s step), a
  56.3 mm close travel (gate 56.0-59.5 mm) and a `COMPLETED` lift. The session
  did not commit an evidence directory; it is one session, not a repeat.
- The tolerance is a parameter, not a constant. `PiperStack.build()` and the
  gateway take `settle_tolerance_deg` (reviewed default **0.5**; non-positive
  rejected); the `PiperTrajectoryExecutor` class default is **0.8**;
  `JCHENG_PIPER_SETTLE_TOLERANCE_DEG` is a supervised-session override. Raising
  it on site needs its own measured evidence (`docs/SAFETY.md`).
- The grasp MVE gained `--soft-seat` (small joint moves toward the seat,
  retreat without releasing if a step is not `COMPLETED`, read as contact) and
  `--home-after-seat` (lift to z=0.20, then one `JOINT_TRAJECTORY` back to the
  measured session-start pose or `--home-joints`, duration <= 29 s). This is
  contact-aware compliance, **not** torque control; it is implemented in code
  with no new unit test and no hardware run.
- `jcheng_vmr_bridge` adds read-only VMR telemetry (verified live on the Orin:
  odom, map pose, battery, diagnostics, laser points; SDK stamps ~39 s behind
  the host, so the bridge stamps at receipt) and a gated twist executor. The
  executor is disabled by default, adds bounds/frame/300 ms deadman, and never
  made a speed or twist call. The pure guard passes 6/6 on x86 and on the Orin.
  An opt-in domain-42 accept-path probe validates a 0.05 m/s twist and a zero
  stop with the in-process lease manager; the executor is not started.
- Owner decision 2026-12-04: mobile owns Nav2 and the TF tree; the chassis is
  the executor and its own map navigation is not used for autonomous goals.
  `vmr_telemetry.launch.py` defaults to no TF.
- The system acceptance stays `inconclusive` for hardware: the enabled VMR
  executor, a soft-seat repeat, the 20 Hz in-process stream, stop latency and
  every D19/R5/R6/R8 runtime wiring remain **Unverified**.

## 6. Sign-off

| Role | Name | Date |
|---|---|---|
| Operator (ArmPi/M6 acceptance) | JerichoCheng | 2026-11-25 |
| Operator (PiPER bring-up evidence) | JerichoCheng | 2026-11-29 |
| Operator (PiPER pick/place, hover and lease-loss evidence) | JerichoCheng | 2026-12-01 |
| Operator (10 Hz live SERVO evidence) | JerichoCheng | 2026-12-03 |
| Reviewer | pending | — |

## 7. Machine-readable report

None. Per-run reports, when produced, must validate against
`jcheng-interfaces/schemas/acceptance-report.v1.schema.json`.

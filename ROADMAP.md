# jcheng-system roadmap

> Status: **v0.3.0 release candidate** (on `jcheng-interfaces` v0.8.0) as of 2026-12-06. M4
> read-only, M5.2 core motion, M6 S13 and S17 real MoveIt, the teleop intake and
> the test-only simulation bridge are verified on the mock/simulation. The ArmPi
> Ultra platform is **Frozen** as of 2026-11-28 (ADR-0007), so S14 and full G8
> will not start. The fixed-cell PiPER X path adds an offline domain-41 runtime,
> a manual-start HTTP gateway verified read-only on the Orin, a first supervised
> system-layer trajectory (0.02 rad, partially verified), partial R38 small-range
> calibration and an offline stop-path fix. On 2026-12-01 one supervised
> single-trial pick/place sequence completed (grasp, transport, seat, release);
> a later tray retry did not seat and is recorded as failed. A 10-trial
> transport hover completed 10/10 (bus-FK ε p95 0.690 mm; ε + camera η-repeat
> p95 0.72 mm), and a mid-motion lease release held at the measured pose. The
> depth-target dry run planned all seven segments without motion. The skill-intent
> intake, the domain-42 state relay and the Cartesian planner/transport MVE
> client are implemented and mock/local-Jazzy tested but not deployed. The PiPER
> `JOINT_STEP` executor is mock-verified and one supervised 3.0 s step completed
> with bus verification. On 2026-12-02 five supervised 10 Hz SERVO sessions
> (one to six joints, up to 0.1 rad/s) completed 11/11 (or 6/6) setpoints with
> per-joint errors below 0.0005 rad, and one two-view fused servo run completed
> 100/100 setpoints at a median 5.0 Hz tick, settling at 0.84 mm / 0.16 deg
> (one run, producer below 5 Hz). On 2026-12-03 the SERVO client was hardened
> (lease release on exit, request pacing with bounded retries, a clamp against
> the last commanded target): the pre-fix 10 Hz run tripped `STEP_LIMIT` at tick
> 62 (61/62), while runs 2-3 completed 300/300 setpoints on a hand-moved tray
> with pos_err p95 8.7 / 10.7 mm. Tick p95 was 144-150 ms with the co-located
> 10 Hz top producer and 102.2 ms without it, so the 110 ms bound holds only
> without the co-located producer. The P5 in-process 20 Hz stream (ROS-free
> core, in-process setpoint sink, opt-in gateway host and arm+lease helper) is
> implemented and mock-tested; no 20 Hz hardware run exists and the P5
> acceptance is pending. The same day added an offline historical-experience
> regression harness, a terminal `ABORTED` for a rate-limited stream frame and
> an operator jaw-centre offset for the grasp MVE. On 2026-12-04 the
> joint-deviation abort moved from 0.5 to 0.8 deg after a completed pre-position
> read exactly 0.50 deg, and a supervised Orin session then completed recover, a
> 56.3 mm close and lift; the settle tolerance is now a `settle_tolerance_deg`
> parameter (reviewed 0.5 on the stack/gateway, 0.8 on the executor class, with
> an environment override for supervised runs), and the grasp MVE gained
> contact-aware `--soft-seat`/`--home-after-seat` (offline only). The VMR AMR
> bridge adds read-only telemetry verified live on the Orin plus a gated twist
> executor that is built, disabled by default and never commanded; owner
> decision 2026-12-04 gives Nav2/TF to mobile, with the chassis as executor.
> The 2026-12-02 wave added R4
> generation-bound leases
> with five classified stop kinds, stale/partial-feedback rejection in the
> safety chain, stop-before-write ordering, stop-lifecycle guards, an optional
> reset phrase and an out-of-envelope clamp policy for arm targets. The R3
> streaming executor is offline-only (core, R3e3c chain intake, R3e3d measured
> completion, R3f freshness/RT-qualification), the ROKAE xCore AR5 backend is
> read-only with an impedance plan/sink seam and an RT backend behind
> `JCHENG_ENABLE_ROKAE_RT`, and the AR5 dual-arm profile is a description, not a
> motion authorization. D19 execution identity, R5 observation masks, R6 CAN
> health and R8 refill are offline/mock primitives. Teleop hardware and the
> S7/S9 residuals remain unverified.

## Main branch (2026-12-07)

Main now pins `jcheng-interfaces` v0.9.0 (`sha256:e2688e93…`) in [configs/contract.yaml](configs/contract.yaml) ([#162](https://github.com/JCHENG-Robotics/jcheng-system/pull/162), 2026-12-07). Existing release and hardware evidence keeps its original scope. RSH Generation-1 hardening merged in [#159](https://github.com/JCHENG-Robotics/jcheng-system/pull/159). Its [acceptance evidence](docs/RSH-20261206-G1-REPORT.md) is offline.

## Main branch (2026-12-10)

The 2026-12-06/07 window is offline only: no DDS, device, CAN, serial, servo or
hardware motion. It adds the contact-tolerant probe window and classified
`BLOCKED` outcome (#156), the ROS-free pick-and-place job over an injected
motion port (#156), the OCU-E1 fault-injection matrix and 500-cycle soak
(#158, 14/14 cases, 520/520 soak cycles), the `JCR-MMR-002` naming rename
(#161) and the RSH Generation-1 merge (#159). The offline suite is 686 passed
(2026-12-10). None of these changes the hardware matrix: real-robot safety,
physical stop latency, S7/S9 and every supervised-motion claim keep their
earlier status. The RSH report still states that its cross-repository identity
check ran pre-merge and that `REAL-ROBOT SAFETY VERIFIED = NO`.

## Main branch (2026-12-11)

ESS close-out ([#166](https://github.com/JCHENG-Robotics/jcheng-system/pull/166)),
offline only: the ecosystem lock now pins `jcheng-applications`, `jcheng-studio`
and `jcheng-teleop` at 0.9-range commits and records `interfaces >=0.9,<0.10`
for them, and keeps
`jcheng-mobile` behind at its truthful `>=0.8,<0.9` pin under an explicit
`interfaces_waiver` instead of overclaiming 0.9. `tools/verify_lock.py` now
requires a waived entry to carry reason, scope, evidence, review condition,
expiry condition, a present owner and a concrete contract hash, rejects null
fields before coercion, checks the checkout against the entry, and evaluates
waiver expiry with `--as-of` (an invalid date is an error). The full offline
suite is 696 passed (2026-12-11); the repository gate is OK and the lock reports
`LOCK OK`. The feature-maturity matrix remains advisory; nothing is promoted and
the hardware matrix is unchanged (real-robot safety, physical stop latency,
S7/S9 and every supervised-motion claim keep their earlier status).

## Main branch (2026-12-16)

The HTTP gateway holder fix ([#168](https://github.com/JCHENG-Robotics/jcheng-system/pull/168)),
offline only: `POST /v1/motion/validate` and `POST /v1/motion/execute` bind an
absent `holder` from `lease_id` before validation, matching the DDS runtime
node and the v0.9 `MotionCommand` schema (no `holder` property, additional
properties forbidden). `LeaseManager` still requires a holder, an explicit
mismatched holder fails with `NOT_LEASE_HOLDER`, and `require_holder` stays
enabled. The gap was found by a jcheng-studio v0.13 supervised replay preflight
against the deployed v0.8.0 gateway; the System test run did not exercise
ROS/DDS or hardware. See the separate Studio integration evidence below.
Regression tests are in `tests/test_lease_holder.py` and
`tests/test_piper_gateway_stack.py`; the full offline suite is 699 passed
(2026-12-16), the repository gate is OK and the lock reports `LOCK OK`. The
hardware matrix is unchanged: real-robot safety, physical stop latency, S7/S9
and every supervised-motion claim keep their earlier status.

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

## Current state

| Item | State | Evidence |
|---|---|---|
| M3 mock core and S1–S17 | Complete (2026-11-23) | `e2e/reports/m3-mock.json` |
| M4 read-only telemetry | Complete (2026-11-23) | 1799/1799 `measured`, `writes=0` |
| M5.1 mock ROS transport | Complete (2026-11-24) | 5 `tests_ros`; CI `m5-mock` |
| M5.2 supervised joint/gripper | Complete, core (2026-11-24) | joint1 505 vs 512; gripper 183→645 / 647→183 |
| M6 S13 replay | Complete (2026-11-24) | 21/21 decisions; validation latency mean 0.0166 ms, p95 ≤0.0352 ms |
| M6 S17 plan-only | Complete, offline (2026-11-24) | `test_moveit_plan_only.py` |
| M6 S17 real MoveIt plan-only | Complete (2026-11-25) | `SUCCESS`, 8-point plan, 0 controller servers, no command topics; `docs/M6-SCOPE.md` |
| ArmPi Ultra runtime image | Complete (2026-11-25) | `armpi-ultra:flatten-20261125`, 7.1 GB; `deploy/armpi-ultra/docs/ACCEPTANCE-20261125.md` |
| M6 S14 base / full G8 | Not started — ArmPi platform `Frozen` 2026-11-28; will not start | — |
| Teleoperation intake core + ROS subscriber + test-only simulation bridge (ArmPi, Gate-2; PiPER X core) | Complete, mock/simulation only (2026-11-26); domain-42 Gate-2 L3 and Humble build/tests pass | `tests/test_teleop.py`; `tests_ros/test_teleop_runtime.py`; `e2e/reports/20261126_teleop_sim/`; `e2e/reports/20261126_teleop_humble/`; `docs/TELEOP-INTAKE.md` |
| Skill-intent intake (M3) | Complete, mock/simulation only (2026-11-30): ROS-free core + Jazzy runtime subscriber; domain-42 state relay added (not deployed), camera relay in `jcheng-perception`; no hardware | `tests/test_skill_intake.py` (17); `tests_ros/test_teleop_runtime.py` (6); `docs/SKILL-INTAKE.md`; `docs/STATE-RELAY.md` |
| Domain-42 state relay | Complete, local Jazzy only (2026-11-30) | `tests/test_state_relay.py` (6), `tests_ros/test_state_relay.py` (3); `docs/STATE-RELAY.md`; deployment Unverified |
| Cartesian planner and cell-transport MVE client | Complete, offline (2026-11-30) | `tests/test_kinematics.py` (10), `tests/test_transport.py` (9); fake-bridge gateway round trip; no hardware session; `docs/TRANSPORT-MVE.md` |
| PiPER X P2 read-only CAN profile | Partially verified (2026-11-28) | 30 min passive, `tx_packets=0`, decoded joints match `piper_sdk` 0.6.2; `e2e/reports/20261128_piper_readonly/` |
| PiPER trajectory core, follower bridge, HTTP stack | Complete, offline (2026-11-29) | `jcheng_vendor/piper_control.py`, `piper_executor.py`, `piper_bridge.py`, `piper_stack.py`; unit tests |
| PiPER HTTP gateway on the Orin | Verified, read-only (2026-11-29) | unit `active`, `/v1/health` 200, `DISARMED`, tx unchanged; `deploy/piper-cell/evidence/20261129_gateway_start/` |
| First system-layer supervised PiPER trajectory | Partially verified (2026-11-29) | joint2 0→+0.02→0 rad, `COMPLETED`, `bus_verified=true`; `deploy/piper-cell/evidence/20261129_system_trajectory/` |
| Supervised PiPER pick/place MVE (single trial) | Passed (2026-12-01, one trial) — grasp, transport, seat and release; all motions `COMPLETED` with bus verification | `deploy/piper-cell/evidence/20261201_pick_place/` |
| Tray pick/place retry | **Failed at place (2026-12-01)** — pick/lift succeeded, but the tray did not seat or align; no further attempt | `deploy/piper-cell/evidence/20261201_tray_retry_pick_place/` |
| Measured place-slot target | Partially verified (2026-12-01) — seated-tray slot `(0.19908, 0.00044)` m, yaw `0.973°`, rim 4.8 mm; +6.9 mm x / +14.1 mm y from the old touch-fit default, which must not be used for this fixture. Perception's 2026-12-04 midline-anchored re-fit moves it to `(0.19905, 0.00248)` m (yaw unchanged), still one seated image | `deploy/piper-cell/targets/place_slot_20261201.json`; `jcheng-perception/evidence/slot_target_20261201/` |
| Transport hover repeatability (10 trials) | Passed (2026-12-01) — 10/10 `COMPLETED`; bus-FK ε p95 0.690 mm, ε + camera η-repeat p95 0.72 mm | `deploy/piper-cell/evidence/20261201_transport_repeat10/` |
| Depth-target MVE dry run | Verified, plan generation only (2026-12-01) — full seven-segment plan; no motion; the translucent tray depth payload is rejected by the size gate | `deploy/piper-cell/evidence/20261201_depth_target_dry_run/` |
| PiPER close/lift gate | Implemented, offline (2026-12-01) — lift is refused unless the close feedback is in band | `deploy/piper-cell/evidence/20261201_close_lift_gate/` |
| ROKAE xCore read-only backend and AR5 profile | Read-only verified (2026-12-01) — NRT joint state read on both AR5 controllers, no power or motion; `start`/`push`/`hold` disabled; AR5 dual-arm profile and URDF added | `ros2_ws/src/jcheng_rt_executor/docs/ROKAE-BACKEND.md`; `configs/robots/ar5/` |
| PiPER SERVO sessions | Verified, five supervised 10 Hz L5 sessions (2026-12-02) — 11/11 (or 6/6) setpoints `COMPLETED`, per-joint error <0.0005 rad, stop latched with a measured-pose hold | `deploy/piper-cell/evidence/20261202_servo_minimum/` |
| Two-view fused Cartesian servo | Partially verified, one L5 run (2026-12-02) — 100/100 setpoints, median 5.0 Hz tick, settled 0.84 mm / 0.16 deg; producer <5 Hz; no grasp or repeat | `deploy/piper-cell/evidence/20261202_servo_fused/` |
| 10 Hz live SERVO with the command clamp | Partially verified, one L5 session (2026-12-03) — runs 2-3 completed 300/300 setpoints each with pos_err p95 8.7 / 10.7 mm on a hand-moved tray; tick p95 144-150 ms with the co-located producer, 102.2 ms without; the pre-fix run tripped `STEP_LIMIT` at 61/62 | `deploy/piper-cell/evidence/20261203_servo_10hz/` |
| P5 in-process 20 Hz SERVO stream | Complete, offline/mock (2026-12-03) — ROS-free `ServoStream` core, in-process setpoint sink, opt-in `PiperServoStreamHost` in the gateway, arm+lease helper; no 20 Hz hardware run, acceptance pending | `tests/test_servo_stream.py` (9); `tests/test_piper_servo_host.py` (10); `docs/SERVO-STREAMING.md` |
| Historical-experience regression harness | Complete, offline/mock (2026-12-03) — smoke/regression/full levels over the external JCR-MMR-002 corpus; mock only, not a production gate | `scripts/historical_regression.py`; `evidence/20261203_historical_regression/` |
| Rate-limited stream frame terminal / jaw-centre offset | Complete, offline (2026-12-03) — a rate-limited streaming frame now returns `ABORTED`; `grasp_mve.py --target-offset-cell-y` is explicit and test-covered | `tests/test_stream_rate_limit_terminal.py`; `tests/test_grasp_mve.py` |
| VMR read-only telemetry | Verified, read-only (2026-12-03) — odom, chassis pose, battery, diagnostics and laser points live on the Orin; two active chassis exceptions; no TF by default (mobile owns it) | `docs/VMR-BRIDGE.md`; `ros2_ws/src/jcheng_vmr_bridge/` |
| VMR gated twist executor | Built, never enabled (2026-12-03/04) — disabled by default, bounds/frame/300 ms deadman, pure guard 6/6 on x86 and Orin; no SDK or chassis motion | `ros2_ws/src/jcheng_vmr_bridge/`; `tests_ros/test_base_bridge.py`; accept-path probe |
| Joint-deviation abort 0.8 deg / settle tolerance parameter | Verified in one supervised Orin session (2026-12-04) / verified offline — recover, 56.3 mm close and lift `COMPLETED`; `settle_tolerance_deg` on stack/gateway (reviewed 0.5) and executor class (0.8), env override | commit #152; `tests/test_piper_gateway_stack.py`; `tests/test_piper_executor.py`; `docs/SAFETY.md` |
| Contact-aware soft seat / home-after-seat | Implemented, offline only (2026-12-04) — small-step descent with retreat on a non-`COMPLETED` step, then optional lift and return to the session start; no hardware validation | `deploy/piper-cell/grasp_mve.py` |
| Safety hardening (R4 leases, freshness, stop lifecycle) | Verified, offline/mock (2026-12-02) — generation-bound leases, five stop kinds, per-field feedback validation, stop-before-write and stop-hold guards, optional reset phrase, out-of-envelope arm-target clamp | `tests/test_generation_leases.py`; `tests/test_safety_freshness.py`; `tests/test_piper_stop_safety.py`; `docs/SAFETY.md`; hardware stop latency Unverified |
| RSH Generation-1 hardening | Complete, offline/mock (2026-12-06); **merged in #159** — fail-closed reset, measured-state trust, DDS `enable_motion`, shutdown revoke, durable ledger, hardware-safety interface (unconnected) | `tests/test_rsh0*.py`; `scripts/rsh_safety_regression.py`; `docs/RSH-20261206-G1-REPORT.md`; real-robot safety Unverified |
| Contact-tolerant probe moves and classified `BLOCKED` | Verified, offline/mock (2026-12-06) — `contact_tolerant` + `contact_max_deg` window; in-window block reports `BLOCKED` at the measured pose without a latch; out-of-window/no-state still latches `UNKNOWN`; `grasp_mve._soft_seat` insert loop | `tests/test_piper_executor.py`; `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_executor.py`; hardware Unverified |
| ROS-free pick-and-place job over a motion port | Verified, offline (2026-12-06) — injected port, no motion authority of its own; every command still passes arbiter/lease/limits/latch | `jcheng_system_core/jobs.py`; `tests/test_jobs.py` |
| OCU-E1 fault injection and soak | Verified, offline/mock (2026-12-06) — 14/14 fault cases, 500-cycle soak 520/520, no fd/thread growth; six pre-existing gaps recorded, unchanged | `tests/test_ocu_faults.py`; `scripts/ocu_fault_matrix.py`; `docs/ocu/E1-FAULT-INJECTION.md`; `evidence/20261206_ocu_faults/`; no DDS/device/hardware e-stop |
| JCR-MMR-002 naming in AR5 docs/evidence | Complete, documentation only (2026-12-07) — docs, evidence, URDF provenance and execution-identity module; no behaviour change | #161 |
| D19 identity, R5 masks, R6 CAN health, R8 refill | Complete, offline/mock (2026-12-02) | `tests/test_execution_identity.py`, `test_observation_mask.py`, `test_can_health.py`, `test_refill*.py`; no runtime wiring |
| ROKAE D16/D41 impedance and RT backend | Offline/read-only, gated (2026-12-02) — profile guard, start plan/executor, sink seam, RT backend behind `JCHENG_ENABLE_ROKAE_RT`; 1 s field hold only | `docs/IMPEDANCE-PLAN.md`, `IMPEDANCE-EXECUTOR.md`, `IMPEDANCE-GUARD.md`, `ROKAE-IMPEDANCE-SINK.md`, `ROKAE-RT-BACKEND.md` |
| R38 small-range calibration | Partially verified (2026-11-29) | j2 ±2°, j3 ∓2°, j4 ±2° tracked 1:1, settle 0.003–0.084°; extremes/velocity/gripper unmeasured; `deploy/piper-cell/evidence/20261129_r38_calibration/` |
| PiPER domain-41 DDS runtime | Complete, offline (2026-11-29) | `tests_ros/test_piper_runtime.py` (6); no launch, unit, deploy or hardware run |
| PiPER stop path (hold at measured pose) | Fixed offline, hardware validation pending (2026-11-29) | `deploy/piper-cell/evidence/20261129_stop_path_failure/`; mock hold/fallback/fault tests |
| PiPER supplementary external stop | Implemented offline, non-certified (2026-12-01) — labels `arm_status=0x01`, latches `SAFETY_FAULT` and never auto-sends `0x150=0x02`/`0x471`; no hardware or external-controller test | `deploy/piper-cell/evidence/20261201_supplementary_stop/` |
| PiPER `JOINT_STEP` executor | Complete, mock-verified (2026-11-30) | `tests/test_piper_executor.py` (14), `tests_ros/test_piper_runtime.py` (6); one supervised 3.0 s step completed with bus verification on 2026-12-01 |
| PiPER mid-motion lease-loss hold | Verified on hardware (2026-12-01, one supervised run) — holds at the measured pose, firmware stays in CAN mode | `e2e/reports/20261201_piper_lease_loss_hold/` |
| Deployed gateway stop-fix check | Finding, open (2026-11-30) | Orin deployment copy lacked `piper_hold_pose`; redeploy/rebuild/restart before any motion; `docs/TRANSPORT-MVE-SESSION.md` |
| R3 timed-segment streaming executor | Complete, offline/mock (2026-12-02) — ROS-free core, quintic segments, limit envelope, streaming session and arbiter slot; R3e3c chain-scoped `SubmitStreamingPlan`, R3e3d measured completion, R3f state-freshness/timing gates | `ros2_ws/src/jcheng_rt_executor/`; `tests/test_streaming_service.py`; `tests_ros/test_streaming_loopback.py`; no production runtime or hardware |
| S7 stale-state injection, S9 runtime publisher | Not verified | — |

### P0 execution-model blocker — resolved on the mock (2026-11-26)

The original probe failed C2: a stop during an in-flight execute produced two
terminal results and a late `COMPLETED`, and lease loss during a motion was not
enforced. After R1–R4 (single terminal writer, stop path, lease checks, tick
thread, runtime cancel path), the re-run passes C1–C5, C5b and a 30-iteration
stop/execute stress loop with zero double terminals. Evidence:
[`e2e/reports/20261126_concurrency_probe_r2/`](e2e/reports/20261126_concurrency_probe_r2/README.md).
Original failure:
[`e2e/reports/20261126_concurrency_probe/`](e2e/reports/20261126_concurrency_probe/README.md).
`jcheng-applications` M3 is **unblocked** on the mock. CI run
[45748815799](https://github.com/JCHENG-Robotics/jcheng-system/actions/runs/45748815799)
passed `m1-gate`, `m3-mock`, `m4-readonly`, `m5-mock`, `m5-vendor` and
`m6-replay` on the merged commit.

R5 (`StopResult` confirmation levels) is implemented as an additive v0.2.0
schema in `jcheng-interfaces`; the signed `v0.2.0` tag is verified and the
system contract/lock pins matched it at the time. The lock now pins
`jcheng-interfaces` v0.9.0 (`sha256:e2688e93…`). The deployed legacy
`armpi_debug_gateway` is not the motion target; see the target decision below.

R7 (2026-11-26) is an offline finding against that deployed gateway: a stop
that arrives between `MotionGuard.validate()` and `start()` is lost, and the
command can then complete. The frozen baseline is not edited; its guard stop
is also not a latch. Evidence:
[`e2e/reports/20261126_deployed_guard_race/`](e2e/reports/20261126_deployed_guard_race/README.md).

**Target decision (2026-11-26):** the M4/M5 motion target is the
`jcheng_system_core` gateway with the M5.2 `jcheng_vendor` hardware executor,
not the frozen `armpi_debug_gateway`. R8 fixed the executor's C2p send/stop
window offline: send and stop share `_active_lock`, so a stop before the send
publishes no command. Evidence:
[`e2e/reports/20261126_vendor_executor_c2p/`](e2e/reports/20261126_vendor_executor_c2p/README.md).
The deployed legacy gateway's R7 race remains a documented risk but is not on
the chosen path. R9 composes the M5.2 executor behind the HTTP `GatewayApp`
(`VendorStack`, `mode="hardware"`) and proves `/v1/motion/execute` offline. R10
adds the ROS gateway node and launch (token + `enable_motion` gate, initial bus
read, 0.25 s poll, HTTP + tick); the Humble build with real vendor message
definitions passed (16 packages, tests, M5.2 gate), but it has not been launched
against the live vendor stack or hardware. A 2026-11-27 read-only precheck
found the robot reachable on 8765 (aux camera/TF) but 8766 closed, no
battery/joint/measured telemetry, and the `pi` SSH restricted to time sync
(no shell/SFTP), so R10 could not be deployed. A hardware C1–C5 session
remains; if the deployed legacy gateway is ever used, it needs the atomic
dispatch fix and C1–C5 as well.

## Milestones

| Milestone | Scope | State | Exit criterion | Evidence |
|---|---|---|---|---|
| M1 | Repository skeleton and scope | Complete (2026-11-23) | Skeleton only | `docs/M1-SCOPE.md` |
| M3 | Mock stack, 9 packages, S1–S17, lockfile | Complete (2026-11-23) | Required failures = 0 | `docs/M3-SCOPE.md` |
| M4 | Read-only bridge, gateway, domain config | Complete (2026-11-23) | 30 min, `writes=0` | `docs/M4-SCOPE.md` |
| M5.1 | Mock ROS services/actions, lease, safety, stop latch | Complete (2026-11-24) | 5 ROS tests; `m5-mock` | `docs/M5-SCOPE.md` |
| M5.2 | Supervised hardware joint and gripper | Complete, core (2026-11-24) | `COMPLETED` + `bus_verified`; stop latches | `docs/M5-SCOPE.md` |
| M6 | Replay and MoveIt plan-only | In progress — S13 21/21 and S17 real pass; S14 base and full G8 blocked by the ArmPi freeze; the R3 streaming executor is now offline/mock only | `docs/M6-SCOPE.md`; `ros2_ws/src/jcheng_rt_executor/` |
| M7 | Integrated capability through the system API | In progress — teleop intake (L2), skill-intent intake (L2) and the test-only ArmPi/Gate-2 simulation bridge (L3) pass on the mock; deployed relay, learning node and hardware pending | A capability passes L3 and supervised L5 | `docs/TELEOP-INTAKE.md`; `docs/SKILL-INTAKE.md`; `docs/STATE-RELAY.md`; `e2e/reports/20261126_teleop_sim/` |
| M7.1 | Fixed-cell PiPER X bring-up (P2 read-only, P3 3c gateway, SERVO) | In progress — read-only run, one system-layer trajectory, one supervised single-trial pick/place pass, five 10 Hz SERVO sessions and one fused 5 Hz run; the tray retry failed at the seat; stop-latency is not measured; R38 partial; domain-41 runtime and streaming executor are offline/mock only | A repeatable supervised pick-and-place with seating verification and stop-latency evidence | `deploy/piper-cell/evidence/`; `deploy/piper-cell/README.md`; `docs/TRANSPORT-MVE.md`; `docs/SERVO.md` |
| M7.2 | VMR AMR base bridge | In progress — read-only telemetry verified on the Orin; gated twist executor built and disabled; no chassis motion or enabled session; mobile owns Nav2/TF | An authorized enabled session with measured stop distance and lease/deadman evidence | `docs/VMR-BRIDGE.md`; `ros2_ws/src/jcheng_vmr_bridge/`; `tests_ros/test_base_bridge.py` |
| M8 | System v1.0 with safety case and lockfile freeze | Planned | All gates green; no open residual | — |

## Next

1. **Confirm the deployed gateway matches the hardened stop path.** The
   2026-11-30 Orin copy lacked `piper_hold_pose`; later supervised sessions
   (lease-loss hold, SERVO stop) exercised a rebuilt gateway, but a dedicated
   stop-latency and fallback/fault session is still owed. Redeploy from current
   main and record it before any further motion.
2. **Repeat the pick/place with seating verification.** The 2026-12-01 single
   trial passed, but the later tray retry did not seat. Add a seating check
   (sensor or camera confirmation), re-measure the frame pose and run a
   supervised repeat before claiming any success rate. The clean 3.0 s
   `JOINT_STEP` already passed on 2026-12-01.
3. **Run the transport MVE supervised session.** The 10/10 hover repeatability
   and the depth-target dry run are done; the next supervised step is a full
   pick/place with the confirmation phrase, stop-latency measurement and a
   verified seat. A hover is not a transport or a grasp.
4. **Close the SERVO loop on hardware.** Five 10 Hz open-loop sessions, one
   fused 5 Hz run and the 2026-12-03 10 Hz live tracking runs exist; the tick
   p95 is 144-150 ms with the co-located top producer (102.2 ms without it) and
   the wrist two-view residual is 21-69 mm across poses, so the wrist stays
   advisory and top-primary stands. Run the P5 in-process 20 Hz host on hardware
   and record the acceptance (sustained 20 Hz >= 60 s, p95 tick <= 60 ms, zero
   STEP_LIMIT/timeout rejections, clean stop) before claiming a closed loop.
5. **Finish R38.** Small-range 1:1 tracking is measured; joint extremes,
   velocity/acceleration at speed and gripper direction/stroke/effort remain
   unmeasured. Keep the profile simulation-only until then.
6. **Deploy the capability-plane prerequisites.** The domain-42 state relay is
   local-Jazzy tested but not deployed; the camera relay and learning node are
   in `jcheng-perception`/`jcheng-learning`, and the learning camera-key binding
   must be decided before an end-to-end skill intent.
7. **Review and qualify the streaming executor.** R3e3c/R3e3d/R3f are
   implemented offline, but the production runtime and `MotionArbiter` path are
   unchanged and no hardware run exists. Qualify the RT loop, hold/epoch fence,
   measured-completion gate and limits before enabling multi-joint streams.
8. **Wire the offline primitives.** D19 execution identity, R5 observation
   masks, R6 CAN health and R8 refill are unit-tested but not connected to the
   runtime/arbiter; decide which enter the v1.0 path.
9. **Finish M5.2 residuals.** Run S7 stale-state injection and S9 runtime
   publisher detection in a supervised session on the remaining platform.
10. **Maintain the deployed units and images.**
    `deploy/armpi-ultra/container/image.lock` records the 2026-11-25 image
    digest; the PiPER gateway unit stays manual-start and disabled at boot.
11. **Qualify the VMR base path and the soft seat on hardware.** The VMR
    telemetry is read-only verified; enabling the twist executor needs a
    separate operator decision, an empty floor, a reachable physical e-stop and
    a measured stop distance. The soft-seat/home-after-seat descent and the
    0.8 deg abort need a supervised repeat with recorded evidence, not just the
    single 2026-12-04 session.

## Out of scope

- Runtime dependency on L3 capabilities or L4 applications.
- A second hardware publisher outside the bridge.
- Automatic restart of the vendor container; the boot sequence moves the arm.
- Functional-safety certification; no e-stop, brake, independent encoder or
  self-collision model.

## Dependencies

- `jcheng-interfaces` v0.9.0, contract hash
  `sha256:e2688e9370382127d5886f3d50bfae37caed244a1eb8ce24cf27e94be44cd74f`.
- `locks/ecosystem.lock.yaml` pins interfaces, the contract hash and the module
  versions; `piper_x` is a v2 profile.
- Every L5 gate requires separate, explicit operator authorization.

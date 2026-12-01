# jcheng-system roadmap

> Status: **v0.3.0-dev0** (on `jcheng-interfaces` v0.6.0) as of 2026-12-01. M4
> read-only, M5.2 core motion, M6 S13 and S17 real MoveIt, the teleop intake and
> the test-only simulation bridge are verified on the mock/simulation. The ArmPi
> Ultra platform is **Frozen** as of 2026-11-28 (ADR-0007), so S14 and full G8
> will not start. The fixed-cell PiPER X path adds an offline domain-41 runtime,
> a manual-start HTTP gateway verified read-only on the Orin, a first supervised
> system-layer trajectory (0.02 rad, partially verified), partial R38 small-range
> calibration and an offline stop-path fix. The skill-intent intake, the
> domain-42 state relay and the Cartesian planner/transport MVE client are
> implemented and mock/local-Jazzy tested but not deployed. The PiPER
> `JOINT_STEP` executor is mock-verified; one supervised real step was aborted
> mid-motion and the physical recovery is pending. Teleop hardware and the
> S7/S9 residuals remain unverified.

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
| First system-layer supervised PiPER trajectory | Partially verified (2026-11-29) | joint2 0→+0.02→0 rad, `COMPLETED`, `bus_verified=true`; no pick-and-place/stop latency/gripper; `deploy/piper-cell/evidence/20261129_system_trajectory/` |
| R38 small-range calibration | Partially verified (2026-11-29) | j2 ±2°, j3 ∓2°, j4 ±2° tracked 1:1, settle 0.003–0.084°; extremes/velocity/gripper unmeasured; `deploy/piper-cell/evidence/20261129_r38_calibration/` |
| PiPER domain-41 DDS runtime | Complete, offline (2026-11-29) | `tests_ros/test_piper_runtime.py` (6); no launch, unit, deploy or hardware run |
| PiPER stop path (hold at measured pose) | Fixed offline, hardware validation pending (2026-11-29) | `deploy/piper-cell/evidence/20261129_stop_path_failure/`; mock hold/fallback/fault tests |
| PiPER `JOINT_STEP` executor | Complete, mock-verified (2026-11-30) | `tests/test_piper_executor.py` (14), `tests_ros/test_piper_runtime.py` (6); one real 3.0 s step aborted mid-motion, physical recovery pending |
| Deployed gateway stop-fix check | Finding, open (2026-11-30) | Orin deployment copy lacked `piper_hold_pose`; redeploy/rebuild/restart before any motion; `docs/TRANSPORT-MVE-SESSION.md` |
| M6 multi-joint streaming executor | Proposal only (2026-11-26); read-only vendor probe recorded (2026-11-27) | `docs/proposals/STREAMING-EXECUTOR.md`; `e2e/reports/20261127_streaming_probe/` |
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
`jcheng-interfaces` v0.6.0 (`sha256:60e9afd2…`). The deployed legacy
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
| M6 | Replay and MoveIt plan-only | In progress — S13 21/21 and S17 real pass; S14 base and full G8 blocked by the ArmPi freeze; multi-joint streaming is a proposal only | `docs/M6-SCOPE.md`; `docs/proposals/STREAMING-EXECUTOR.md` |
| M7 | Integrated capability through the system API | In progress — teleop intake (L2), skill-intent intake (L2) and the test-only ArmPi/Gate-2 simulation bridge (L3) pass on the mock; deployed relay, learning node and hardware pending | A capability passes L3 and supervised L5 | `docs/TELEOP-INTAKE.md`; `docs/SKILL-INTAKE.md`; `docs/STATE-RELAY.md`; `e2e/reports/20261126_teleop_sim/` |
| M7.1 | Fixed-cell PiPER X bring-up (P2 read-only, P3 3c gateway) | In progress — read-only run and one system-layer trajectory pass; R38 partial; stop-path fix pending hardware and the deployed copy needs redeployment; domain-41 runtime and `JOINT_STEP` offline/mock only; transport MVE offline | A supervised pick-and-place with stop-latency and gripper evidence | `deploy/piper-cell/evidence/`; `deploy/piper-cell/README.md`; `docs/TRANSPORT-MVE.md` |
| M8 | System v1.0 with safety case and lockfile freeze | Planned | All gates green; no open residual | — |

## Next

1. **Redeploy the gateway with the stop fix, then validate it on hardware.**
   The 2026-11-30 Orin deployment copy still lacks `piper_hold_pose`. Redeploy,
   rebuild and restart, then confirm hold, fallback and fault reporting in a
   supervised session before any further motion.
2. **Recover the arm and run one clean `JOINT_STEP`.** The first supervised
   3.0 s step was aborted mid-motion by the Studio's then-fixed 2 s execute
   timeout; the lease release drove the quick-stop path and the arm left the
   envelope. Reposition and support the arm, then re-run one step with the fixed
   Studio timeout before enabling any transport or intent path.
3. **Run the transport MVE supervised session.** Follow
   `docs/TRANSPORT-MVE-SESSION.md`: stop-path check, camera target, offline
   plan/validate, then one hover with the confirmation phrase. A hover is not a
   transport or a grasp.
4. **Finish R38.** Small-range 1:1 tracking is measured; joint extremes,
   velocity/acceleration at speed and gripper direction/stroke/effort remain
   unmeasured. Keep the profile simulation-only until then.
5. **PiPER supervised pick-and-place.** After R38 and the stop fix: one
   pick-and-place through the HTTP gateway, with stop-latency and gripper
   evidence. The domain-41 DDS runtime still needs a launch/unit before it can
   be used.
6. **Deploy the capability-plane prerequisites.** The domain-42 state relay is
   local-Jazzy tested but not deployed; the camera relay and learning node are
   in `jcheng-perception`/`jcheng-learning`, and the learning camera-key binding
   must be decided before an end-to-end skill intent.
7. **Review the streaming executor proposal.** The only hardware executor
   accepts a single-joint `JOINT_STEP` at ~5 commands/s, so multi-joint teleop
   cannot stream. Implement the privileged joint-vector stream, reduce the M6
   scope to single-joint steps, or block it explicitly.
8. **Finish M5.2 residuals.** Run S7 stale-state injection and S9 runtime
   publisher detection in a supervised session on the remaining platform.
9. **Maintain the deployed units and images.**
   `deploy/armpi-ultra/container/image.lock` records the 2026-11-25 image
   digest; the PiPER gateway unit stays manual-start and disabled at boot.

## Out of scope

- Runtime dependency on L3 capabilities or L4 applications.
- A second hardware publisher outside the bridge.
- Automatic restart of the vendor container; the boot sequence moves the arm.
- Functional-safety certification; no e-stop, brake, independent encoder or
  self-collision model.

## Dependencies

- `jcheng-interfaces` v0.6.0, contract hash
  `sha256:60e9afd29a19fcc67318350b92287a38aca8ec26da2e4d7a7f4e800eacef48cb`.
- `locks/ecosystem.lock.yaml` pins interfaces, the contract hash and the module
  versions; `piper_x` is a v2 profile.
- Every L5 gate requires separate, explicit operator authorization.

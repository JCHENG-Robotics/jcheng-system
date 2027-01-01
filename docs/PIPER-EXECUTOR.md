# PiPER X trajectory executor — offline core (P3 3c)

> Status: **offline core + bridge + HTTP gateway stack + domain-41 runtime
> node + executable HTTP gateway + manual-start deploy unit + mock/ROS tests +
> non-certified supplementary-stop label**, 2026-12-01. The HTTP gateway has
> run supervised hardware sessions on the Orin (2026-11-29 trajectory;
> 2026-12-01 lease-loss hold, JOINT_STEP and a single pick/place with the
> gripper). It is still manual-start, not enabled at boot, and no hardware
> motion is authorized by this document; each session needs separate operator
> approval. The operator-side adapter has a separate, already-run hardware
> prototype (`~/Projects/orin-ecosystem-deploy-2026-11/piper/piper_adapter`).

## 1. What this change adds

| File | Role |
|---|---|
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_control.py` | Write-side protocol: frame encoders and a SocketCAN send/receive bus with a hard CAN-ID allowlist |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_executor.py` | ROS-free `JOINT_TRAJECTORY` executor with per-point CAN confirmation and outcome semantics |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_bridge.py` | Follower-only `PiperCanBridge`: adapts `PiperControlBus` to the executor protocol and caches the last feedback state |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_stack.py` | HTTP gateway composition root: `PiperStack` / `PiperGatewayHardware` over `GatewayApp` |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_supplementary_stop.py` | Host-side label for the non-certified external `0x150` stop; sends no frames |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_gateway_node.py` | Executable HTTP gateway process (`jcheng_piper_gateway`): token + `enable_motion` + `can_interface` gate, loopback only, `DISARMED` at start |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_runtime_node.py` | Domain-41 DDS runtime: `ExecuteMotion` action + authority/safety services over `PiperStack`, gated by `vendor_gate` |
| `deploy/piper-cell/piper-gateway*.{service,sh}` | Manual-start unit, run script and installer; never enabled at boot |
| `jcheng_system_core/hardware_authority.py` | PiPER write helpers; the bridge stays reachable only through the authority |
| `tests/test_piper_*.py`, `tests_ros/test_piper_runtime.py`, `tests_ros/test_piper_gateway_node.py` | Golden-frame, allowlist, execution, stop, deviation, bridge, HTTP-route, DDS-node and gateway-process tests |

`piper_readonly.py` stays receive-only. The gripper (0x159) is deliberately
absent from the allowlist: this increment controls the six arm joints only.

## 2. Authority path

```text
MotionCommand(JOINT_TRAJECTORY)
   │
   ├─ HardwareAuthority.validate_arm        (once: contract, lease, deadman,
   │                                         stop latch, guard, safety limits)
   ├─ safety.begin_motion()
   ├─ authority.piper_enable_joints         (motors 1-6 only)
   ├─ authority.piper_enter_can_mode
   ├─ authority.piper_send_joint_targets    (every frame: contract, safety
   │                                         state/latch, lease)
   ├─ feedback read + safety.update_state
   ├─ per-point settle (bus confirmed)
   └─ safety.end_motion()  →  COMPLETED
```

The per-frame gate intentionally does **not** re-run the full trajectory
validation. `SafetySupervisor.validate` checks the command's first point
against the current measured pose; once the arm has moved beyond
`start_state_max_distance_rad` that check would reject its own trajectory.
The per-frame gate therefore re-checks only what can change during motion:
contract, stop latch/safety state and the lease.

The stop path holds at the **measured** pose: `piper_hold_pose` streams
`JointCtrl` for 0.5 s without a lease. The vendor quick stop
(`0x150 emergency_stop=0x01`) is only a fallback when feedback is
unavailable; the 2026-11-29 hardware test proved it is not a hold and can let
the arm sag.

## 3. Wire protocol

`piper_sdk` 0.6.2, protocol v2, big-endian, classic CAN, 8 data bytes.

| CAN ID | Meaning | Layout |
|---|---|---|
| `0x150` | motion control 1 / quick stop | `emergency_stop, track_ctrl, drag_teach, 0…` |
| `0x151` | motion control 2 | `ctrl_mode, move_mode, speed_pct, mit_mode, residence, install, 0, 0` |
| `0x155` | joints 1-2 | two int32, 0.001 deg |
| `0x156` | joints 3-4 | two int32, 0.001 deg |
| `0x157` | joints 5-6 | two int32, 0.001 deg |
| `0x471` | motor enable | `motor, 0x02 enable, 0…` for motors 1-6 |

Any other ID is refused by `PiperControlBus.send_frame`. There is no
parameter write, no `MasterSlaveConfig`, no teach-mode command and no gripper
frame.

## 4. Execution flow

1. Validate the command once through `HardwareAuthority.validate_arm`.
2. `safety.begin_motion()`; reject if the system is not armed.
3. Enable joint motors 1-6 and enter CAN/MOVE J mode.
4. Read a complete feedback state; refresh `SafetySupervisor`.
5. Send the measured pose as the first target (no jump).
6. Interpolate each trajectory segment at the executor rate (default 20 Hz),
   sending every frame through the authority's per-frame gate.
7. After each frame, read feedback, refresh safety and compare every joint to
   the commanded target. A deviation above the tolerance (default 0.5 deg), a
   lost lease or another per-frame rejection latches `MOTION_OUTCOME_UNKNOWN`.
   With no frame state the executor re-reads the bus and holds at the measured
   pose; the vendor quick stop is only the fallback when the read or the hold
   fails.
8. After each trajectory point, settle until the bus-confirmed pose is within
   tolerance.
9. Hold the final target, `safety.end_motion()`, return `COMPLETED` with
   `bus_verified=true`.

## 5. Outcomes

| Outcome | When | Bus verified |
|---|---|---|
| `COMPLETED` | final target confirmed by feedback | yes |
| `ABORTED` | software stop accepted before/while sending | no |
| `UNKNOWN` | missing/stale feedback, joint deviation, settle miss, fault after enable | no; `MOTION_OUTCOME_UNKNOWN` latched |
| `REJECTED` | validation, profile, lease or rate limit fails before enable | no |

An `UNKNOWN` result must be cleared only after a fresh bus read confirms the
actual pose; this core does not auto-clear.

Every terminal result produced after `HardwareAuthority.validate_arm` approved
the command (`COMPLETED`, `ABORTED`, `UNKNOWN`) is written to the stack's
`EvidenceStore` as a `motion` JSONL record when an evidence path is configured;
`REJECTED` writes nothing. The record carries the request, the validation
report, the result and its observation, and the result's `evidence_id`.
Before 2026-12-01 the executor never called `record_motion`, so the gateway
evidence file stayed at 0 lines during the M2b real step; the deployed Orin
copy must be rebuilt/restarted to pick this up.

## 6. Safety case (this increment)

- The system layer remains the only motion authority; the bridge is not
  reachable from a caller except through `HardwareAuthority`.
- The leader channel is never referenced; the executor is follower-only.
- Enabling is per-motor 1-6; motor 7 (gripper) is never enabled or commanded.
- Every frame is followed by a feedback read; completion is not based on time.
- A stop or a mid-motion lease loss does not require a lease and holds at the
  measured pose; the vendor quick stop is only the fallback when the bus read
  or the hold fails. Verified on hardware 2026-12-01 with a deliberate
  mid-step lease release: the firmware stayed in CAN mode / `arm_status=0x00`
  and the pose was stable (`e2e/reports/20261201_piper_lease_loss_hold/`).
- The software stop is **not** a physical e-stop. The platform has no brake,
  encoder or self-collision model; the hold is a firmware position hold, not a
  brake.
- The profile limits are the URDF values and remain simulation-only. R38 is
  **partially resolved**: the 2026-11-29 small-range calibration measured a
  shared command/feedback zero and 1:1 tracking on j2/j3/j4 (errors
  0.003–0.084°), so the earlier `j2=-2.397`/`j3=+1.836` rest pose was an
  out-of-envelope pose pulled to 0 by the firmware, not a zero offset. Joint
  extremes, velocity/acceleration at speed and the gripper remain unmeasured;
  a pose outside the command envelope is still pulled to the limit by the
  first `JointCtrl`.

### 6.1 Stop path revision (2026-11-29, hardware-failed, fix offline)

The in-flight stop test sent `0x150 emergency_stop=0x01` plus a `JointCtrl`
hold. The controller entered `arm_status=1` EMERGENCY_STOP / `ctrl_mode=0`
STANDBY and the arm sagged about 34° on j4/j5; `bus_stable_ms=None`. A later
`emergency_stop=0x02` cleared the e-stop but replayed the pending target
(34.455° in 0.6 s), and a raw `JointCtrl` from an out-of-envelope pose
disabled all motors. The HTTP stop response was 1.27 ms, but that is only the
software path, not a controlled stop.

The fix:

- `stop` holds at the **measured** pose (`piper_hold_pose`, 0.5 s of
  `JointCtrl`) before latching safety;
- the vendor quick stop is a fallback only when feedback is unavailable;
- `PiperStack.sync_state` latches `SAFETY_FAULT` on a non-normal `arm_status`
  or an unexpected `ctrl_mode`;
- mock tests cover hold-at-measured, the feedback-loss fallback, the
  non-trajectory kind gate and the arm-fault latch.

Hardware validation is pending arm recovery. Evidence:
`deploy/piper-cell/evidence/20261129_stop_path_failure/`.

### 6.2 Supplementary external stop (2026-12-01, non-certified)

An external physical E-stop may be wired to a controller that sends CAN
`0x150` with `emergency_stop=0x01` at 20–50 Hz. The arm reports
`arm_status=0x01` on `0x2A1`. The host does not send the stop; it labels the
state and latches it:

- `piper_supplementary_stop.py` owns the fixed label
  `supplementary stop (non-certified, not a safety function)`.
- `PiperStack.sync_state` latches `SAFETY_FAULT` with that message and raises.
  A generic non-normal `arm_status` still uses the plain fault message.
- `PiperTrajectoryExecutor._read` raises `SAFETY_FAULT` with the same message;
  the no-state `_unknown` path then holds if possible and falls back to the
  `0x150=0x01` quick stop only when the hold fails.
- The host deliberately has no `0x150=0x02` or `0x471` auto-path. `0x02` can
  replay the pending target (34.455° in 0.6 s on 2026-11-29); recovery is
  manual: release the button, clear the pending target, send `0x02`, verify
  `arm_status=0`, send `0x471` to enable, then re-arm.

Why it is not certified:

- ISO 13850 / IEC 60204-1 require an E-stop to be a category 0 or category 1
  stop; category 2 is not permitted. `0x150` is a damping stop, not a
  controlled stop to standstill, and it does not remove power.
- The arm has no brakes, no STO, no dual-channel safety input and no
  safety-rated position/velocity monitor. The 2026-11-29 in-flight test
  measured about 34° of sag on j4/j5.
- A safety relay or certified button can be a component of a certified
  circuit, but it cannot make this firmware response a safety function. The
  host record therefore stays `non-certified`; a certification claim needs a
  separate, scoped evidence record.

External controller requirements (supplementary channel only):

- Standard 11-bit `0x150`, DLC 8, data `01 00 00 00 00 00 00 00`, 1 Mbps.
- Latching E-stop with N.C. contacts; repeated `0x01` frames while latched.
- Never send `0x02` or `0x471`; never auto-reset.
- Independent supply and watchdog; check the CAN termination before adding a
  third node.

## 7. Not in this change

- ~~No hardware validation of the hold-at-measured stop; the arm is in
  e-stop/disabled after the failed test.~~ Updated 2026-12-01: the
  hold-at-measured stop was hardware-validated on a small move
  (`e2e/reports/20261201_piper_lease_loss_hold/`) and in the pick/place trial;
  it remains a software hold, not an e-stop, and no ms latency bound is
  measured.
- The vendor `emergency_stop=0x02` resume is never used by the executor;
  clearing a still-pending target before a resume remains a manual recovery
  step.
- No hardware test or certification of the supplementary external stop; the
  offline tests only prove the host label/latch and the absence of an auto
  `0x02`/`0x471` path.
- No gripper trajectory, multi-chain addressing or MoveIt execution. A single
  `GRIPPER` position command is supported on the HTTP gateway (2026-12-01);
  the DDS runtime still rejects it.

## 8. Integration plan

1. **Done in this change:** `PiperCanBridge` wraps `PiperControlBus` and
   implements `enable_joints`, `enter_can_mode`, `send_joint_targets`,
   `read_state`, `hold`, `quick_stop`; it refuses any channel whose pinned role
   is not `follower`. `PiperTrajectoryExecutor` also exposes `validate`,
   `tick` and `stop` for the HTTP gateway surface; `stop` latches safety and
   returns `request_accepted` / `physical_stop=unverified`.
2. **Done in this change (HTTP gateway):** `PiperStack.build` composes the
   profile, contract, safety, lease manager, `PiperGatewayHardware` and the
   executor into the object surface `GatewayApp` consumes. The existing
   `/v1/motion/validate` and `/v1/motion/execute` now accept a
   `JOINT_TRAJECTORY` without a new HTTP shape; the read-only `/v1` gateway is
   untouched. Still missing: the ROS node binding.
3. **Done in this change (domain 41):** `PiperRuntimeNode` serves the
   `ExecuteMotion` action and the authority/safety services over
   `PiperStack`. The DDS gate is evaluated before the privileged surface is
   created; a denied gate leaves `validate`/`get_state`/`capabilities` only.
   The DDS `MotionCommand` has no holder field, so the node binds the lease
   holder from `lease_id` before validation, keeping `require_holder=True`.
   `JOINT_STEP` is supported since 2026-11-30: the executor validates it
   through `HardwareAuthority.validate_arm` and resolves it to a
   measured-start, single-target move at `duration_s`. The DDS runtime still
   rejects `GRIPPER` (`UNKNOWN_KIND`); the HTTP gateway executor accepts a
   single `0x159` gripper command since 2026-12-01 (the gripper status byte
   enables motor 7).
   The safety supervisor's start-state window (0.08 rad) also bounds one step
   even though the profile allows `max_step_rad: 0.35`. Since 2026-12-01 the
   executor clamps the step's measured start and target to the profile joint
   limits before interpolating: a start just outside the envelope (j2 < 0,
   j3 > 0) would otherwise be clamped by the firmware while the commanded
   interpolation still ran outside it, tripping the 0.5° per-frame tolerance.
   A supervised 3.0 s step with the clamp completed with bus verification.
   Since 2026-12-02 the safety supervisor no longer vetoes an out-of-envelope
   target or trajectory point; the existing step/servo clamp remains the
   hardware boundary for those kinds (a trajectory point is sent as given),
   and the step/velocity/duration and 0.08 rad start-state windows still
   apply.
4. **Done in this change (HTTP process/deploy):** `PiperGatewayNode`
   (`jcheng_piper_gateway`) serves the stack on loopback and refuses to start
   without `enable_motion:=true`, a token and an explicit `can_interface`. `deploy/piper-cell/` gains a
   manual-start unit, run script and installer; the installer never enables
   the unit at boot, and the stack starts `DISARMED`. On the Orin the unit
   runs `python3 -m jcheng_vendor.piper_gateway_node` from source because the
   package's colcon metadata pulls the ArmPi-only `jcheng_hardware`; the unit
   runs as `ckw` with `HOME` set for rclpy logging. Verified 2026-11-29:
   active unit, `/v1/health` 200, `DISARMED`, both `tx_packets` unchanged
   (`deploy/piper-cell/evidence/20261129_gateway_start/`). Still missing: a
   systemd/SROS2 binding for the domain-41 `PiperRuntimeNode`, and the
   operator-console stop surface.
5. **Partially done (2026-11-29):** small-range j2/j3/j4 ±2° calibration
   measured a shared zero and 1:1 tracking (errors 0.003–0.084°); evidence in
   `deploy/piper-cell/evidence/20261129_r38_calibration/`. Still needed before
   a supervised hardware trajectory: joint extremes, velocity/acceleration at
   speed, the gripper, and a per-unit calibration record.
6. **Partially done (2026-11-29):** the first system-layer supervised
   trajectory on hardware ran through the HTTP gateway: `joint2`
   0 → +0.02 rad → 0 over 2.0 s, `COMPLETED`, `bus_verified=true`, measured
   back to the start; evidence in
   `deploy/piper-cell/evidence/20261129_system_trajectory/`. The in-flight stop
   test **failed** and is under repair; see section 6.1 and
   `deploy/piper-cell/evidence/20261129_stop_path_failure/`. Updated
   2026-12-01: the hold-at-measured stop is hardware-validated on a small move,
   a single supervised pick-and-place ran with the gripper, and the domain-41
   runtime node exists. Still missing: repeatability, force/slip, place
   metrology, a measured stop-latency bound and a deployed domain-41 runtime.

## 9. Tests

- `test_motor_enable_layout`, `test_joint_pair_big_endian`,
  `test_motion_ctrl_1_layout`, `test_motion_ctrl_2_layout`: golden bytes.
- `test_send_allowlist_refuses_gripper_and_unknown_ids`: no 0x159/0x2A1 write.
- `test_trajectory_completes_with_bus_verification`: mock bridge, real
  authority/safety, `COMPLETED`.
- `test_stop_after_frames_aborts`: stop during frames, `ABORTED`, quick stop.
- `test_joint_deviation_latches_unknown`: stalled feedback latches
  `MOTION_OUTCOME_UNKNOWN`.
- `test_missing_lease_rejects_before_any_frame`: no bridge write without a
  lease.
- `test_completed_motion_writes_evidence`, `test_unknown_motion_writes_evidence`,
  `test_aborted_motion_writes_evidence`: a terminal result writes one `motion`
  JSONL record with its `evidence_id`; `test_rejected_motion_writes_no_evidence`
  proves a pre-motion reject writes nothing.
- `test_piper_bridge.py`: leader channel refused, follower frames delegated,
  last feedback cached, close idempotent.
- `test_piper_gateway_stack.py`: health advertises hardware, validate approves
  a trajectory, execute reaches the executor over the HTTP handler, stop
  returns `request_accepted` / `unverified`, `/v1/state` reports measured
  joints.
- `tests_ros/test_piper_runtime.py`: goal accepts a trajectory and rejects a
  joint step, validate/execute a trajectory, `UNKNOWN_KIND` for a step,
  `/safety_stop` latches, capabilities do not claim `/servo_controller`.
- `tests_ros/test_piper_gateway_node.py`: refuses to start without the motion
  flag, token or CAN interface, serves `/v1/health` on loopback, and executes a trajectory
  through the node's `GatewayApp`.
- `test_validate_exposes_the_authority_report` and
  `test_operator_stop_latches_safety_and_reports_unverified`: gateway surface.

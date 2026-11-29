# PiPER X trajectory executor — offline core (P3 3c)

> Status: **offline core + follower bridge + HTTP gateway stack + mock tests**,
> 2026-11-29. Not wired to a ROS node, DDS domain, deploy unit or hardware. No
> hardware motion is authorized by this document. The operator-side adapter has
> a separate, already-run hardware prototype
> (`~/Projects/orin-ecosystem-deploy-2026-11/piper/piper_adapter`).

## 1. What this change adds

| File | Role |
|---|---|
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_control.py` | Write-side protocol: frame encoders and a SocketCAN send/receive bus with a hard CAN-ID allowlist |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_executor.py` | ROS-free `JOINT_TRAJECTORY` executor with per-point CAN confirmation and outcome semantics |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_bridge.py` | Follower-only `PiperCanBridge`: adapts `PiperControlBus` to the executor protocol and caches the last feedback state |
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_stack.py` | HTTP gateway composition root: `PiperStack` / `PiperGatewayHardware` over `GatewayApp` |
| `jcheng_system_core/hardware_authority.py` | PiPER write helpers; the bridge stays reachable only through the authority |
| `tests/test_piper_control.py`, `test_piper_executor.py`, `test_piper_bridge.py`, `test_piper_gateway_stack.py` | Golden-frame, allowlist, execution, stop, deviation, bridge and HTTP-route tests |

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

The stop path calls `piper_quick_stop` (0x150 `emergency_stop=0x01`) and
`piper_hold` without a lease, so a stop never becomes unreachable.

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
   the commanded target. A deviation above the tolerance (default 0.5 deg)
   latches `MOTION_OUTCOME_UNKNOWN` and sends the quick stop.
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

## 6. Safety case (this increment)

- The system layer remains the only motion authority; the bridge is not
  reachable from a caller except through `HardwareAuthority`.
- The leader channel is never referenced; the executor is follower-only.
- Enabling is per-motor 1-6; motor 7 (gripper) is never enabled or commanded.
- Every frame is followed by a feedback read; completion is not based on time.
- A stop does not require a lease and sends the vendor quick stop plus hold.
- The software stop is **not** a physical e-stop. The platform has no brake,
  encoder or self-collision model; stop latency is not measured on hardware in
  this change.
- The profile limits are the URDF values and remain simulation-only. R38
  (vendor zero vs URDF zero, and the firmware target clamp) must be resolved by
  calibration before a hardware run: a measured pose outside the command
  envelope is pulled to the limit by the first `JointCtrl`.

## 7. Not in this change

- No ROS node, gateway route, DDS domain, deploy unit or service change.
- No `PiperCanBridge` binding of `PiperControlBus`; only the protocol and the
  executor core are here.
- No hardware run, no calibration record, no evidence beyond unit tests.
- No gripper trajectory, no multi-chain addressing, no MoveIt execution.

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
3. **Next:** a `PiperRuntimeNode` on domain 41 serving the `ExecuteMotion`
   action and the lease/safety services. The IDL and
   `jcheng_runtime.conversions.command_to_core` already carry
   `JointTrajectory`, so this is a node/composition change, not a contract
   change. It must reuse `PiperStack` and keep the DDS gate fail-closed.
4. Wire the operator stop to `piper_quick_stop` and publish the stop
   confirmation level; the HTTP route already returns
   `request_accepted` / `unverified`.
5. Calibrate the vendor zero against the URDF envelope (R38) and record the
   per-unit calibration before any supervised hardware trajectory.
6. Run a supervised single-arm trajectory with a cleared cell and per-session
   authorization; record bus-verified evidence and stop latency.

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
- `test_piper_bridge.py`: leader channel refused, follower frames delegated,
  last feedback cached, close idempotent.
- `test_piper_gateway_stack.py`: health advertises hardware, validate approves
  a trajectory, execute reaches the executor over the HTTP handler, stop
  returns `request_accepted` / `unverified`, `/v1/state` reports measured
  joints.
- `test_validate_exposes_the_authority_report` and
  `test_operator_stop_latches_safety_and_reports_unverified`: gateway surface.

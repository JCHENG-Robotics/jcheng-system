# End-effector servo (Phase 1 dry-run, Phase 2 non-blocking core)

The PiPER cell's pick/place chain is open-loop: the last supervised place ended
on the rim, and a retry's lift jam came from a bad pick `y`. This page records
the Phase 1 servo foundation (a `SERVO` joint-setpoint intent, a ROS-free
bounded Cartesian controller and a dry-run CLI) and the Phase 2 non-blocking
PiPER executor. Neither moves the arm in this repository's tests.

Status: **Partially verified** (offline core, dry-run, mock 10 Hz loop, one
supervised minimum hardware session and one supervised 5 Hz two-view fused
closed loop on 2026-12-02; no sustained 10–20 Hz loop). The larger hardware
session still needs an explicit operator authorization and a stop-path check.

## Contract

`MotionCommand.kind = "SERVO"`, `profile = "pose"`.

- Payload: `joint_names`, `target_positions`, `duration_s`,
  `max_velocity_rad_s` (the existing step fields; no new wire fields).
- It is a **bounded one-tick joint setpoint**, not a raw bus-servo/register
  command. The client owns the Cartesian-to-joint mapping.
- Safety gates (system): duration `0.05..0.5 s`; per-tick joint step
  `<= min(0.5 rad/s * duration, 0.05 rad)`; the existing 0.08 rad start-state
  window; `verify_bus` required; lease, holder, deadman and stop latch apply.

The 0.7.0 interfaces contract adds the kind. The Board tagged it (`v0.7.0`,
commit `63e21a0`, manifest `sha256:6919c437…`) and the system now pins 0.7.0
in `configs/contract.yaml` and the lock; the Phase 1 code already accepted the
additive kind.

## Control law

`jcheng_system_core/servo.py`:

- `target_tcp_from_cell(position, yaw, cell_from_base, standoff_m)`: a top-down
  tool pose (`tool_rotation_cell`, the same jaw convention as `grasp_mve`) at a
  table-normal standoff above the fused cell target.
- `compute_step(current_joints, target_tcp, chain, tool, limits, workspace,
  config)`: FK the current TCP, clamp the Cartesian/rotation step, solve IK at
  the next pose, and **backtrack** the step (1.0, 0.75, 0.5, 0.35, 0.25, 0.15)
  until the per-tick joint cap fits. The target and every next position are
  checked against the workspace box and table clearance; IK misses fail closed.
- The result is a `ServoStep` (joint setpoints, duration, remaining position /
  rotation / yaw errors, joint step, IK residual, converged).

A real session starts from a top-down approach pose. The dry-run from the
2026-11-30 touch point A reaches a 5 cm hover in 4 ticks with joint steps
<= 2.95 deg (see `tests/test_servo_mve.py`).

## Dry-run

```bash
python3 deploy/piper-cell/servo_mve.py \
  --target /tmp/servo_target.json \
  --state-json /tmp/measured_state.json \
  --cell ../jcheng-perception/config/cell_piper_x.yaml \
  --standoff-m 0.05 --max-ticks 100 \
  --report /tmp/servo_dry_run.json
```

- The target is a `servo_target.v1` JSON in the cell frame (`position`,
  `yaw_deg`) from the perception fusion CLI.
- The state is a recorded JSON (`joint_names` + `positions`) or a read-only
  gateway state (`--gateway` + `--token-file`).
- The loop prints per-tick position/rotation/yaw errors and joint steps and
  writes a `jcheng.system.servo_dry_run.v1` report.
- `--execute` is refused in Phase 1 by design.

## Phase 2 non-blocking executor (offline)

`jcheng_vendor/piper_servo.py` adds `PiperServoExecutor` and
`PiperDispatcher`. The ordinary trajectory executor remains blocking; only the
`SERVO` kind uses the streaming path.

- **First setpoint:** full `HardwareAuthority.validate_arm` (contract, lease,
  holder, deadman, armed state, measured freshness, the 0.08 rad start-state
  window and the per-tick step), then `enable_joints`, `enter_can_mode`, one
  bus read, `safety.update_state`, `safety.begin_motion`, and the first
  `JointCtrl` write. Enable and CAN happen exactly once per session.
- **Later setpoints:** one `piper_send_joint_targets` write and an immediate
  return. There is no interpolation, settle or final verification; `tick()`
  owns feedback. The target is built from the **last commanded target**, not
  the lagging measured pose. A setpoint above the per-tick limit is rejected
  `STEP_LIMIT` without ending the session.
- **`tick()`:** reads the bus with a short timeout, updates
  `safety.update_state`, and terminates on a stop latch, lease loss,
  `ctrl_mode` outside standby/CAN, arm fault, a missing/stale read, a setpoint
  timeout (`0.5 s` default; the 300 ms lease deadman normally trips first) or
  a measured-vs-commanded deviation above `0.08 rad`. Termination sends a
  measured-pose hold and latches `MOTION_OUTCOME_UNKNOWN` or `SAFETY_FAULT`; a
  stop already latched by the operator is `ABORTED` without a second latch.
- **`PiperDispatcher`:** sends `SERVO` to the servo executor and
  trajectory/step/gripper to the existing executor. While a servo session is
  active, a non-servo command is rejected `MOTION_BUSY` (and the reverse), so
  the two paths cannot drive the same arm under one safety state. `stop()`
  reaches whichever executor is active; the shared safety latch covers both.
- **`PiperStack.tick()`:** while a servo session is active it lets the servo
  tick own the bus read and the safety update; otherwise it keeps the existing
  blocking `sync_state` + arbiter tick. The gateway `TickThread` calls
  `stack.tick()` when the stack provides it.

Rate limits: the servo source is limited to **20 commands/s** (the gateway's
global 20 requests/s per token is unchanged); the client is designed for
**10 Hz**. Each tick is bounded to `min(0.5 rad/s * duration, 0.05 rad)`. The
first setpoint also keeps the existing 0.08 rad measured-start window.

HTTP result semantics: the first accepted setpoint returns `COMPLETED` with
`bus_verified=true` (it read the bus before the write); later setpoints return
`COMPLETED` with `bus_verified=false` and the message "servo setpoint accepted;
tick owns feedback". A terminal tick failure is reported through the safety
state and the next setpoint is rejected. Streaming setpoints are not written
to the evidence store; a session-start result is not a motion-completion
claim.

Offline tests (`tests/test_piper_servo.py`) cover: 20 setpoints with one
enable/CAN, a 10 Hz loop with ticks between setpoints, lease-deadman loss,
operator stop, `ctrl_mode` change, joint deviation, the 20/s source limit, the
first-setpoint step/start window, active-stream validation, the non-blocking
HTTP path (no reads on later setpoints) and dispatcher busy serialization.

## Hardware evidence

`deploy/piper-cell/evidence/20261202_servo_minimum/` records five supervised
sessions on the Orin (contract 0.7.0, one operator, cell cleared). Session 1:
11/11 setpoints `COMPLETED` at 10 Hz, hold + `joint1` +0.01 rad; the final
measured pose was `j1=j2=j3=0`. Session 2: 11/11, hold + `joint1` +0.05 rad;
final `j1=0.049375` (error 0.000625 rad). Session 3: 11/11,
`joint1`/`joint2`/`joint3` +0.05/+0.02/-0.02 rad; errors below 0.0005 rad.
Session 4: 11/11, all six joints; errors below 0.0004 rad. Session 5: 6/6,
`joint1` 0.01 rad/tick (0.1 rad/s); final `0.198863` of the 0.198929 target
(error 0.000066 rad). No session hit a tick deviation latch. The first attempt
was rejected `JOINT_LIMIT` before any motion because the teach-pose target was
outside the v2 envelope; since 2026-12-02 the executor clamps such a target
instead of vetoing it, and the control law also clamps its converged setpoint.
This is **not** a fused-target or 10–20 Hz closed-loop result;
the evidence README lists the limitations.

The fused-target follow-up
(`deploy/piper-cell/servo_cartesian_session.py --live`, evidence
`deploy/piper-cell/evidence/20261202_servo_fused/`) ran one supervised
100-tick loop at 5 Hz: 100/100 setpoints `COMPLETED`, median tick 0.1998 s,
settled 0.84 mm / 0.16 deg, two-view weights top 0.30 / wrist 0.70. A
2.0 deg/tick probe hit `STEP_LIMIT` (0.052 rad) on tick 66, so 1.8 deg/tick is
the next setting. The producer's average rate stayed below 5 Hz under client
load, so this is not the sustained 10–20 Hz result; it is one run.

## Remaining hardware work

The real-time path still needs:

- the supervised 10–20 Hz fused-target session and an expanded-envelope /
  speed calibration (2026-12-02 has one minimum 10 Hz joint1 session and one
  5 Hz two-view fused loop; neither is a sustained 10–20 Hz result);
- a dual-camera fused target at 10–20 Hz (perception Phase 2);
- hardware tuning of `speed_pct` and the deviation/timeout windows (the
  defaults here are design values, not hardware measurements).

# End-effector servo (Phase 1, offline/dry-run)

The PiPER cell's pick/place chain is open-loop: the last supervised place ended
on the rim, and a retry's lift jam came from a bad pick `y`. This page records
the Phase 1 servo foundation: a `SERVO` joint-setpoint intent, a ROS-free
bounded Cartesian controller, and a dry-run CLI. It does **not** move the arm.

Status: **Partially verified** (offline core + dry-run; no hardware servo).
The current PiPER HTTP executor is a blocking, measured-start step executor
(20 Hz internal interpolation, 5 commands/s per source, 0.08 rad start window),
so a real 10–20 Hz hardware servo is the Phase 2 streaming executor. Phase 1
validates the contract, control law and target path at a simulated 10 Hz.

## Contract

`MotionCommand.kind = "SERVO"`, `profile = "pose"`.

- Payload: `joint_names`, `target_positions`, `duration_s`,
  `max_velocity_rad_s` (the existing step fields; no new wire fields).
- It is a **bounded one-tick joint setpoint**, not a raw bus-servo/register
  command. The client owns the Cartesian-to-joint mapping.
- Safety gates (system): duration `0.05..0.5 s`; per-tick joint step
  `<= min(0.5 rad/s * duration, 0.05 rad)`; the existing 0.08 rad start-state
  window; `verify_bus` required; lease, holder, deadman and stop latch apply.

The 0.7.0 interfaces contract adds the kind; the system Phase 1 code accepts it
while the runtime still pins the released 0.6.0 contract. The re-pin to 0.7.0
happens after the Board tags it.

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

## Phase 2 (not implemented)

The real-time path needs a non-blocking PiPER servo executor: enable/CAN once,
apply setpoints at the servo rate without a per-command settle, read the bus
asynchronously, and keep the same lease/deadman/stop/limits. The existing
`StreamingSession` state machine and `jcheng_rt_executor` are the starting
points; the PiPER bridge needs its own non-blocking backend. Phase 2 also needs
the dual-camera fused target at 10–20 Hz and a supervised hardware session with
a stop-path check and explicit operator authorization.

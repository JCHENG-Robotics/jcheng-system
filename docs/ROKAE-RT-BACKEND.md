# ROKAE RT backend (D16/D41, R7 slice)

Status: opt-in `RokaeRtBackend`; hardware-verified for a 1 s fixed-position
hold. Not a production motion authority: no lease/authority, trajectory or
dual-arm integration. Provenance: A16 D16/D41; `impedance_plan`/executor/sink;
hardware evidence 2026-12-02.

## Build

Default OFF; the read-only `RokaeBackend` is unchanged.

```bash
colcon build --packages-select jcheng_rt_executor \
  --cmake-args -DJCHENG_ENABLE_ROKAE=ON -DJCHENG_ENABLE_ROKAE_RT=ON \
  -DROKAE_SDK_ROOT=/home/ti5robot/Owner-Teleop/xCoreSDK-0.7.1.ar_10/librokae-v0.7.1.ar_10
```

## Behaviour

- `configure_impedance(config)` validates and stores the plan; without it,
  `start()` uses the position plan.
- `start()`: automatic mode → power on → RT mode (`autoPwrOffOnRtChange=false`)
  → read q0 → `startReceiveRobotState(1 ms, q_m/dq_m/tau_m)` → control loop
  (callback returns the latest target; `useStateDataInLoop=true`) → execute the
  plan (`setJointImpedance`, threshold, `startMove`) → `startLoop(false)`.
- `push(command)` stores the target q (v/a ignored); `hold()` re-targets the
  measured q; `stop()`/`emergency_stop()` stop loop/move and power off.
- `state()` returns the measured RT q/dq/tau with `valid_mask=0x7F`,
  `quality=1`; before the first sample it returns the last NRT q0, never zeros.
- `disconnect()` stops and disconnects.

## Hardware evidence (left arm, 2026-12-02)

`started valid=127`, 1 s hold `valid=127 quality=1`, `delta_deg J1 −0.86°,
J4 +0.10°`, others ≤0.001°; `stop` → `power=off/idle`.

Three consecutive holds drift J1 ~1° each (site stiffness 100/80, damping
default); return to baseline with an NRT small step before the next RT run.

## Not done

- No `ControlLease`/authority/safety generation integration; the executor still
  owns admission and terminal results.
- No trajectory, multi-axis, dual-arm, payload/contact or fault-injection.
- No node parameter wiring for `configure_impedance`; the tool constructs it.

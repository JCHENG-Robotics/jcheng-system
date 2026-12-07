# RT impedance hardware probe (D16/D41)

Status: optional ROKAE-only tool; not built in the default CI, no automatic
motion. Provenance: A16 D16/D41; `impedance_plan.hpp` / `impedance_executor.hpp`;
field probe evidence 2026-12-02.

## Purpose

Execute the **repository's** impedance start plan against the real ROKAE RT
controller, hold the current joint position for a short bounded time, then stop.
This validates the plan order, `ImpedanceSink` mapping and the SDK call path;
it is not a trajectory or a precision-hold claim.

## Build

```bash
# On the robot, with xCoreSDK 0.7.1.ar_10
colcon build --packages-select jcheng_rt_executor \
  --cmake-args -DJCHENG_ENABLE_ROKAE=ON \
  -DROKAE_SDK_ROOT=/home/ti5robot/Owner-Teleop/xCoreSDK-0.7.1.ar_10/librokae-v0.7.1.ar_10
```

The target is `rt_impedance_hold_probe` (installed under
`lib/jcheng_rt_executor`). It uses only the SDK + the two header-only modules.

## Behaviour

1. Connect, `OperateMode::automatic`, power on, read `q0`.
2. Switch to `RtCommandMode` with `autoPwrOffOnRtChange=false`.
3. `setControlLoop` returns a fixed `q0`; `cycles>=1000` calls `setFinished()`
   (~1 s at 1 kHz).
4. `execute_impedance_start_plan` with site stiffness
   `100,100,100,80,80,80,80` and deviation `0.0698` (damping all-zero and filter
   0 are omitted, matching the field rules).
5. `startLoop(true)`, then `stopMove`, NRT, read `q1`, power off, disconnect.

Any exception calls `stopLoop`/`stopMove` where possible; the caller should still
have a physical e-stop.

## Evidence (left arm, 2026-12-02)

```text
execute_impedance_start_plan ok
loop finished cycles=1000
stopMove ok
delta_deg: -0.95153 -0.00003 -0.00076 +0.18136 +0.00141 +0.00016 -0.00055
```

J1 sagged ~0.95° in 1 s at site stiffness; within the 4° threshold, no fault.
Two consecutive holds drift J1 down ~1° each; return with an NRT small step before
the next RT run.

## Not done

- No trajectory, multi-axis coupling, payload or contact test.
- No JCHENG `RokaeBackend::start()` integration; this tool is a hardware probe,
  not the production executor.
- JCR-MMR-002 bridge and `control.sock` are separate; this tool talks to ROKAE directly.

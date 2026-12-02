# Impedance profile guard (D16/D41)

Status: profile-load validation landed on `feat/d41-impedance-profile-guard`.
No SDK, no RT stream, no motion authorization. Provenance: A16 D16/D41;
`phase1-d41` MVE (11 tests); field rules in
`RESS_0.8.6/{rokae_config.hpp, hardware_assembly.cpp}`.

## Why

The AR5 profile carries the site `backend.impedance` block, but the loader used
to accept any mapping. An unconfirmed or out-of-range block must fail before a
runtime can ever reach `startMove(RtControllerMode::jointImpedance)`.

## Rules (`jcheng_system_core.impedance`)

For `kind: ethernet_arm`, `backend.type: rokae_xcore`,
`control_mode: joint_impedance`:

| Rule | Reject reason |
|---|---|
| `confirmed` must be `true` | `IMPEDANCE_UNCONFIRMED` |
| 7-axis stiffness, finite, `> 0`; J1–J4 ≤3000, J5–J7 ≤300 Nm/rad | `IMPEDANCE_LENGTH`, `IMPEDANCE_STIFFNESS`, `IMPEDANCE_STIFFNESS_CEILING` |
| damping all-zero = controller default; otherwise 7 finite values `> 0` | `IMPEDANCE_DAMPING` |
| `max_position_deviation_rad` in `[2°,15°]` | `IMPEDANCE_DEVIATION` |
| filter `0` or in `[1,1000]` Hz | `IMPEDANCE_FILTER` |
| impedance block present | `IMPEDANCE_MISSING` |
| known `control_mode` | `IMPEDANCE_MODE` |

`joint_position` ignores the impedance block; non-`ethernet_arm` kinds and
non-`rokae_xcore` backends are not changed.

## Start plan

`start_plan(config)` returns the ordered calls a backend must issue before
`startMove`:

1. `setJointImpedance(stiffness)`
2. `setJointImpedanceDamp(damping)` — only when damping is not all-zero
3. `setFcJntPosSafetyThreshold(deviation)`
4. `setFilterFrequency(hz)` — only when hz > 0
5. `startMove("joint_impedance")`

The site profile resolves to stiffness `100,100,100,80,80,80,80`, damping all
zero (no damp call), deviation `0.0698`, filter `0`, `confirmed=true`.

## Tests

`tests/test_impedance.py` (12) covers the site profile/plan, unconfirmed,
both stiffness ceilings, damping, deviation, filter, missing block, wrong
length, position-mode bypass, unknown mode, and non-ethernet bypass.
Full suite remains green.

## Not done

- C++ `jcheng_rt_executor` has not been changed; it still has no impedance
  start path. Wiring `start_plan` into the ROKAE backend needs the RT path and
  a separate supervised hardware authorization.
- L2 non-RT force control and L3 collision `StopLevel::suppleStop` remain
  reference-only; L3 is only active in position control.

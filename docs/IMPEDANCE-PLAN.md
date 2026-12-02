# Impedance start plan (C++)

Status: header-only plan + CTest; no SDK, no RT stream, no motion authority.
Provenance: A16 D16/D41; Python guard `jcheng_system_core/impedance.py`;
field rules in `RESS_0.8.6` (`rokae_config.hpp`, `hardware_assembly.cpp`).

## API

`include/jcheng_rt_executor/impedance_plan.hpp`:

- `ImpedanceConfig` — 7-axis stiffness/damping, deviation, filter, `confirmed`.
- `validate_impedance(config)` — stable `ImpedanceError`:
  `kMode`, `kUnconfirmed`, `kStiffness`, `kStiffnessCeiling`, `kDamping`,
  `kDeviation`, `kFilter`.
- `build_impedance_start_plan(config, *validation)` — ordered calls:
  1. `kSetJointImpedance`
  2. `kSetJointImpedanceDamp` — only when damping is not all-zero
  3. `kSetFcJntPosSafetyThreshold`
  4. `kSetFilterFrequency` — only when filter > 0
  5. `kStartMove` with mode `kJointImpedance`

Position mode returns a single `kStartMove` with `kJointPosition`.

## Rules

Same as the Python guard: `confirmed=true`; stiffness finite/`>0` with
J1–J4 ≤3000 and J5–J7 ≤300 Nm/rad; damping all-zero = controller default,
otherwise strictly positive; deviation 2°–15°; filter 0 or 1–1000 Hz.

## Tests

`test/test_impedance_plan.cpp` (CTest `impedance_plan`) covers the site plan,
damping/filter calls, unconfirmed, stiffness/ceilings, damping, deviation,
filter, position mode, and error names. Standalone check:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_impedance_plan.cpp
```

## Not done

- `RokaeBackend::start()` still returns false (read-only slice); the plan is not
  wired to `setJointImpedance` / `startMove`. Wiring it needs the RT path and a
  separate supervised hardware authorization.
- The profile → C++ config plumbing is also not wired; the Python loader guard
  (#112) rejects unsafe profiles before that path exists.

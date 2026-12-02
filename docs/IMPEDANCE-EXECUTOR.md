# Impedance start executor (C++)

Status: header-only ordered executor + CTest; fake sink only. No SDK, RT
stream or motion authority. Provenance: A16 D16/D41; `impedance_plan.hpp`
(#113); Python guard (#117).

## API

`include/jcheng_rt_executor/impedance_executor.hpp`:

- `ImpedanceSink` — backend seam with five methods:
  `set_joint_impedance`, `set_joint_impedance_damp`,
  `set_fc_jnt_pos_safety_threshold`, `set_filter_frequency`, `start_move`.
- `execute_impedance_start_plan(plan, sink, *error)` — calls the sink in plan
  order and stops at the first failure. No later call is attempted; the error
  names the failing step.

This is the exact sequence a `RokaeBackend` start path must issue before
`startMove(RtControllerMode::jointImpedance)`:

1. `setJointImpedance`
2. `setJointImpedanceDamp` — only when damping is not all-zero
3. `setFcJntPosSafetyThreshold`
4. `setFilterFrequency` — only when filter > 0
5. `startMove(joint_impedance)`

Position mode has a single `startMove(joint_position)`.

## Tests

`test/test_impedance_executor.cpp` (CTest `impedance_executor`): site order,
damping/filter order, position mode, first-failure stop at each step, damping
failure before threshold, and empty-plan rejection. Standalone:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_impedance_executor.cpp
```

## Not done

- No `RokaeBackend` implementation of `ImpedanceSink` yet; no SDK calls, no RT
  start, no hardware. That mapping needs the vendor SDK and a separate
  supervised hardware authorization.

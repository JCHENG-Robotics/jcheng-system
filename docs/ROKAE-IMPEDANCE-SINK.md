# ROKAE impedance sink and backend configuration (D16/D41)

Status: SDK-free seam + backend plan storage; **no RT start or motion**. The
read-only `RokaeBackend::start()` still returns false. Provenance: A16
D16/D41; `impedance_plan.hpp`/`impedance_executor.hpp`; hardware probe #126.

## What landed

- `RokaeRtApi`: five-method seam (`set_joint_impedance`,
  `set_joint_impedance_damp`, `set_fc_jnt_pos_safety_threshold`,
  `set_filter_frequency`, `start_move`).
- `RokaeImpedanceSink`: forwards an `ImpedanceSink` plan to a `RokaeRtApi`.
  Ordering and first-failure behavior stay in
  `execute_impedance_start_plan()`.
- `RokaeBackend::configure_impedance(config, error)`: validates through
  `build_impedance_start_plan()` and stores the plan; invalid configs fail with
  `IMPEDANCE_*` reasons. `impedance_configured()` / `impedance_plan()` expose it
  for diagnostics.
- `start()` still refuses: the message now says the impedance plan is ready but
  RT start is not enabled.
- `diagnostics()` includes `impedance_configured` and `impedance_calls`.

## Tests

`test/test_rokae_impedance_sink.cpp` (CTest `rokae_impedance_sink`) uses a fake
`RokaeRtApi`: site order, damping/filter forwarding, position mode, failure
propagation at each step, empty-plan rejection. Standalone:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/test_rokae_impedance_sink.cpp
```

## Why not the SDK adapter here

The SDK-dependent `RokaeRtSink` lives in the hardware probe
(`rt_impedance_hold_probe`, PR #126), where it is compiled against xCoreSDK and
exercised on the target. This header keeps the production code SDK-free so the
default/CI build can test the seam.

## Not done

- No `RokaeBackend::start()` power-on/RT/loop/push implementation.
- No SDK adapter in the production library; no trajectory, dual-arm or payload.
- `configure_impedance()` is not wired to executor/node parameters yet.

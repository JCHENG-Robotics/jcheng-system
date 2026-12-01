# jcheng_rt_executor

R3 of the D12-C hybrid boundary: the ROS-free executor core, its domain-41
messages, and a thin rclcpp lifecycle node. Leases, safety, admission and
terminal results stay in the Python control plane; this package only executes
admitted plans and reports.

## What is here

| Path | Purpose |
|---|---|
| `include/jcheng_rt_executor/executor_core.hpp` | Segment / Command / `ExecutorCore` |
| `include/jcheng_rt_executor/feedback_watchdog.hpp` | fail-closed feedback watchdog |
| `include/jcheng_rt_executor/limit_envelope.hpp` | sampled joint/velocity/acceleration envelope |
| `include/jcheng_rt_executor/backend.hpp` | `Backend` seam + `FakeBackend` |
| `include/jcheng_rt_executor/rokae_backend.hpp` | optional read-only ROKAE xCore backend |
| `src/rokae_backend.cpp` | connect / NRT read / disconnect (no power, no RT) |
| `tools/rokae_readonly_probe.cpp` | standalone read-only target probe |
| `test/test_backend.cpp` | 4 fake-backend cases |
| `docs/ROKAE-BACKEND.md` | xCore mapping and gaps (design only) |
| `src/executor_node.cpp` | lifecycle node: plan/hold/feedback in, report/heartbeat out |
| `test/test_executor_core.cpp` | 12 core cases, incl. a 60 s streaming run |
| `test/test_feedback_watchdog.cpp` | 4 watchdog cases |
| `test/test_limit_envelope.cpp` | 8 quintic + limit-envelope cases |
| `../jcheng_rt_executor_msgs/` | internal domain-41 messages (not a public contract) |

## What it implements

- one-ahead preload: at most one prepared successor, promoted at its exact start;
- underrun fail-closed: hold the endpoint, zero velocity, no time catch-up;
- HOLD/epoch barrier: `hold(epoch)` drops the prepared successor, freezes output,
  zeroes velocity and records `hold_applied_epoch`;
- no RT debt repayment: a late callback advances at most `max_debt_cycles`;
- epoch fence: a plan is accepted only with a strictly newer epoch;
- refill: `append(epoch, segments)` extends the future without touching the cursor;
- completion: the core reports it; it never writes a public terminal result;
- quintic Hermite (q/v/a endpoints) in the core;
- a sampled limit envelope (joint range, |v|, |a|) plus plan time/position
  continuity checks, as a defence-in-depth second check;
- feedback watchdog: no feedback is expired (fail-closed), and expiry forces a
  HOLD/FAULT in the node when `require_feedback=true`;
- backend seam: the node pushes the sampled command to a `Backend` and reports
  its state; `FakeBackend` is the default, and a push failure or unhealthy
  backend forces HOLD/FAULT;
- optional `RokaeBackend` read-only slice: `connect`, NRT `jointPos/jointVel/
  jointTorque`, `disconnect`; verified on ti5robot against both
  `AR5-5_0.8L/R-W4C1C5` controllers. `start/push/hold` intentionally return
  false until the realtime slice is implemented and qualified.

## Node interface (domain 41, internal)

| Direction | Topic | Type |
|---|---|---|
| in | `~/plan` | `jcheng_rt_executor_msgs/ExecutionPlan` |
| in | `~/hold` | `jcheng_rt_executor_msgs/HoldCommand` |
| in | `~/feedback` | `jcheng_rt_executor_msgs/JointFeedback` |
| out | `~/report` | `jcheng_rt_executor_msgs/ExecutionReport` |
| out | `~/heartbeat` | `jcheng_rt_executor_msgs/Heartbeat` |

Parameters: `require_feedback` (default false in fake mode), `feedback_timeout_ms`
(default 20), `report_divider` (10 → 100 Hz), `heartbeat_divider` (100 → 10 Hz),
`backend` (default `fake`; `rokae` requires the SDK build). Optional limits:
`q_min`/`q_max` (7 doubles each), `v_max`, `a_max`; all empty/0 disables the
C++ check, and a partial set fails configure.

## What it deliberately does not do

- No vendor SDK, xCore, CAN or hardware in the default build. The backend is fake.
- The ROKAE read-only backend is opt-in (`JCHENG_ENABLE_ROKAE=ON`); it never
  powers the arm or starts the 1 kHz loop.
- No realtime `RokaeBackend` yet: `start`, `push`, `hold` and `emergency_stop`
  are not enabled. The realtime slice still waits for target qualification.
- No real 1 kHz guarantee: the node uses an rclcpp wall timer. The measured
  `rt_max_gap_us` in the smoke run was ~1.2 ms, which is why this is a smoke
  node, not the RT path.
- No lease, safety latch, admission or terminal writer (Python owns these).
- The node does not enforce the limit envelope yet; Python admission remains the
  authority and the C++ check is defence-in-depth (R3e).
- No production runtime service wiring yet (R3e3c).
- In fake mode `measured_q` is the last commanded position with quality 0; the
  ROKAE read-only backend reports NRT measured state with quality 1.

## Build and test

```bash
g++ -std=c++17 -Iinclude test/test_executor_core.cpp -o /tmp/test_executor_core
/tmp/test_executor_core

colcon build --base-paths ros2_ws/src --packages-select jcheng_rt_executor_msgs jcheng_rt_executor
colcon test --packages-select jcheng_rt_executor_msgs jcheng_rt_executor
colcon test-result --verbose
```

Optional read-only ROKAE build (xCoreSDK 0.7.1.ar_10 on the target):

```bash
colcon build --base-paths ros2_ws/src --packages-select jcheng_rt_executor \
  --cmake-args -DJCHENG_ENABLE_ROKAE=ON \
               -DROKAE_SDK_ROOT=/path/to/librokae-v0.7.1.ar_10
# or compile the standalone probe directly on the target:
#   g++ -std=c++17 -DJCHENG_HAVE_ROKAE -Iinclude \
#       -I$ROKAE_SDK_ROOT/include -I$ROKAE_SDK_ROOT/external -I/usr/include/eigen3 \
#       tools/rokae_readonly_probe.cpp src/rokae_backend.cpp \
#       -L$ROKAE_SDK_ROOT/lib/Linux/aarch64 \
#       -Wl,--start-group -l:libxCoreSDK.so.0.7.1 -lxMateModel -lorocos-kdl -Wl,--end-group \
#       -lpthread -Wl,-rpath,$ROKAE_SDK_ROOT/lib/Linux/aarch64 -o rokae_readonly_probe
```

Loopback smoke (isolated domain):

```bash
export ROS_DOMAIN_ID=77
ros2 run jcheng_rt_executor executor_node &
ros2 lifecycle set /jcheng_rt_executor configure
ros2 lifecycle set /jcheng_rt_executor activate
ros2 topic echo /jcheng_rt_executor/report
# publish an ExecutionPlan with executor_epoch=1, then a HoldCommand with epoch=2
```

## Design constraints

1. The core never calls a vendor API, allocates in a hot path, or logs.
2. `submit` assumes the caller has already admitted the plan; the core only
   enforces the epoch fence.
3. The node reports; it never decides `COMPLETED`.
4. A future vendor backend replaces the fake tick source; the core and the
   Python boundary stay unchanged.

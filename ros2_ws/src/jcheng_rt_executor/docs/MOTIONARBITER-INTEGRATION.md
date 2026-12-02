# Production integration — StreamingSession into the system runtime

Status: **R3e3c implemented (mock/fake backend only)**. `MotionArbiter` owns the
streaming slot and `StreamingPlanService` (system core) owns chain-scoped
admission. No hardware command publisher is added.

> 2026-12-01 update: R3e3b (`start_streaming` / streaming `tick` / streaming
> `stop`) and R3e3c are implemented. The AR5 dual-arm profile has two 7-joint
> chains, so `SubmitStreamingPlan` selects a chain and rejects a profile whose
> chain is not exactly 7 joints indexed 1..7. See `docs/STREAMING-SERVICE.md`.

## 1. Current pieces

| Piece | Location | Owns |
|---|---|---|
| `RuntimeNode` | `jcheng_runtime/node.py` | ROS services/actions, `ExecuteMotion` |
| `MotionArbiter` | `jcheng_system_core/motion.py` | admission, lease check, single terminal writer |
| `LeaseManager` / `SafetySupervisor` | system core | authority, latch, limits |
| `StreamingSession` | system core (R3e) | plan epoch, hold ack, single terminal decision |
| `jcheng_rt_executor` | C++ node, domain 41 | physical cursor, 1 kHz sampling |
| `jcheng_rt_executor_msgs` | system-local | internal plan/report messages |

## 2. Proposed shape

```text
public caller (domain 42)
  └─ ExecuteMotion (unchanged for discrete commands)
       └─ RuntimeNode / MotionArbiter
            └─ StreamingController (new, in jcheng_runtime)
                 ├─ LeaseManager + SafetySupervisor (admission)
                 ├─ StreamingSession (system core)
                 └─ RosExecutorPort (new, rclpy)
                      ├─ publish ExecutionPlan / HoldCommand on 41
                      └─ subscribe ExecutionReport / Heartbeat on 41
                           └─ jcheng_rt_executor (C++, domain 41)
```

The public contract does **not** change in the MVE. A streaming plan enters the
runtime through an internal service/action on domain 41 (or an in-process call
from a future VLA/teleop adapter), not through a new public message.

## 3. State ownership

| Fact | Owner |
|---|---|
| lease / holder / TTL | `LeaseManager` |
| safety latch / generation | `SafetySupervisor` |
| admission of a plan | `MotionArbiter` |
| plan epoch, hold request/ack, terminal decision | `StreamingSession` |
| physical queue/cursor/underrun | C++ `ExecutorCore` |
| terminal write to callers | `MotionArbiter._complete_once` |
| measured feedback | C++ backend (quality-labelled) |

Rules:

1. `StreamingSession` never writes a public terminal; it returns an outcome and
   the arbiter writes it exactly once.
2. `MotionArbiter` gains a streaming slot, but must not keep a second copy of
   the C++ cursor. It tracks only the logical session and terminal.
3. `RosExecutorPort` is a transport adapter; it holds no state beyond the
   publishers/subscriber.

## 4. Flow

1. Caller submits a streaming plan to the runtime (internal service for MVE).
2. `MotionArbiter` checks lease, latch, limits and the single-active rule.
3. `StreamingController` builds `PlanSegment`s and calls
   `StreamingSession.plan(segments, start_time_ns)`.
4. `RosExecutorPort` publishes `ExecutionPlan`; the C++ node admits it against
   its epoch fence and executes.
5. Reports feed `StreamingSession.on_report`; `completed` → COMPLETED.
6. Stop: `MotionArbiter.stop` → `StreamingSession.hold` → C++ `HoldCommand` →
   report `hold_applied_epoch` → arbiter writes ABORTED.
7. Hold ack timeout (50 ms) → `StreamingSession.poll` → UNKNOWN; the arbiter
   must not report "stopped" without the ack.

## 5. Contract impact

| Change | MVE | Later |
|---|---|---|
| Public `jcheng-interfaces` | none | only if a second consumer needs a streaming surface |
| Internal msgs | stay in `jcheng_rt_executor_msgs` | promote only on a second consumer |
| `ExecuteMotion` shape | unchanged | a new `kind` or action would be a proposal |
| `MotionCommand` | unchanged | `TIMED_STREAM` needs an interfaces proposal |

## 6. Failure and stop

| Failure | Behaviour |
|---|---|
| C++ process dies | `StreamingSession` sees no reports; heartbeat loss → UNKNOWN; arbiter latches |
| Python process dies | C++ sees plan silence; the feedback watchdog (if enabled) holds/faults |
| DDS loss | same as the corresponding process loss; no silent "completed" |
| Backend push fails | C++ reports FAULT; session → FAULT |
| Undefined/unknown state | UNKNOWN, never COMPLETED |

## 7. Phases

| Phase | Work | Gate |
|---|---|---|
| R3e3a | extract `RosExecutorPort` from the loopback test into `jcheng_runtime` | existing loopback still passes |
| R3e3b | add `StreamingController` with a fake port | offline Python tests |
| R3e3c | add the internal runtime service and arbiter streaming slot | implemented: 13 service cases, 2 node cases, loopback pass; no hardware |
| R3e3d | wire limit envelope parameters and evidence | sim, then supervised hardware |

## 8. Acceptance

- One terminal per streaming session; late reports cannot overwrite it.
- Stop without an ack is UNKNOWN, not ABORTED.
- No second state source: the C++ cursor is the only physical cursor.
- No public contract change in the MVE.
- Existing discrete `ExecuteMotion` behaviour is unchanged.

## 9. Non-goals

- No VLA/teleop producer in this phase.
- No vendor SDK or hardware.
- No change to `ExecuteMotion` semantics or `jcheng-interfaces` in the MVE.

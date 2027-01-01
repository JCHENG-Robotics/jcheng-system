# OCU-E1 — fault injection, safety invariants and soak

> Offline, in-process `MockStack` only. No DDS, device, CAN, servo or hardware
> e-stop is involved. The software stop latch is not an emergency stop.

## 1. Harness

`jcheng_system_core.faults` exercises the existing `ExecuteMotion` path:
`MotionArbiter` → lease/authority → safety → publisher guard → `MockHardwareBridge`.
It adds no motion origin and no backend. `LatencyBridge` and `RaisingBridge`
subclass the mock bridge for fault injection only.

Run:

```bash
python3 scripts/ocu_fault_matrix.py --cycles 500
```

Outputs: `evidence/20261206_ocu_faults/fault-matrix.json`, `soak.json`.

## 2. Cases and invariants

| Case | Injected fault | Invariant asserted | Result |
|---|---|---|---|
| unauthorized_motion | no lease | rejected, zero publishes | pass |
| stale_state | clock past freshness | `STOP_LATCHED`, next motion rejected | pass |
| duplicate_command | same idempotency key twice | one publish, same intent | pass |
| out_of_order_message | teleop seq 2 then 1 | second rejected, `last_seq` unchanged | pass |
| communication_latency | clock advances 1 s during publish | no `COMPLETED`; heartbeat/latency abort | pass |
| device_disconnect | mock bus failure | `UNKNOWN`, latch, follow-up rejected | pass |
| backend_error | publish raises | `UNKNOWN`, latch | pass |
| illegal_transition | `begin_motion` while disarmed | rejected, remains disarmed | pass |
| motion_conflict | start active, execute second | second `REJECTED`, one publish | pass |
| resource_contention | two concurrent starts | exactly one active, one rejected | pass |
| task_cancel | stop during active motion | `backend_confirmed`, latch, follow-up rejected | pass |
| emergency_stop | `StopKind.EMERGENCY` | latch survives `tick`, no auto-recovery | pass |
| process_crash | rebuild the stack | restart disarmed, old lease rejected | pass |
| exception_authority | publish exception | `UNKNOWN`, latch, no authority expansion | pass |

14/14 cases pass on the mock stack.

## 3. Soak

| Metric | Value |
|---|---|
| Cycles | 500 + 20 warm-up |
| Outcomes | 520 `COMPLETED` |
| Memory delta | ~2.7 MB (bounded by the 8 MB check) |
| File descriptors | no growth |
| Threads | no growth |
| Stop/cancel | none in the nominal soak |

The memory delta includes the process-local evidence and idempotency stores;
the idempotency cache is bounded at 1024 entries and this soak stays below it.
A 500-cycle mock soak is not evidence of robot-long-run stability.

## 4. Findings not fixed in this workstream

These are real gaps observed while building the harness. They are reported, not
silently changed, because each touches safety semantics or a governed contract:

1. `SafetySupervisor.reset(bus_ok=True)` defaults to true and
   `RuntimeNode._reset` passes true unconditionally, so the ROS mock path can
   clear a bus-unknown latch without a fresh bus check.
2. `MotionCommand.require_measured_state` is client-settable; validation only
   enforces it when true.
3. `VendorRuntimeNode` and `PiperRuntimeNode` do not expose an `enable_motion`
   parameter equivalent to the HTTP gateways; they rely on the DDS gate.
4. Gateway shutdown paths stop the tick/server but do not call `arbiter.stop()`;
   a process exit relies on the supervisor and the next startup's disarmed
   state.
5. The platform has no hardware e-stop, brake or self-collision model; the
   emergency case is a software latch.
6. The idempotency cache is process-local; a restart forgets prior terminal
   results. (It also rejected new keys when full until 2027-01-01; it now evicts
   the oldest finished entry.)

## 5. What this proves and does not prove

**Proves (mock only):** the listed invariants hold on the in-process stack, a
failure is terminal, a cancel/stop latches, and the tested resources do not
grow over 500 cycles.

**Does not prove:** DDS timing, real servo/CAN disconnect behaviour, hardware
stop latency, multi-process crash recovery, or safety on the robot. Those
require a separately authorized hardware session.

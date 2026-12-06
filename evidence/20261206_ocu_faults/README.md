# OCU system fault-injection evidence — 2026-12-06

> Offline mock stack only. No DDS, device, servo or hardware e-stop. The
> software stop latch is not an emergency stop.

- fault matrix: 14/14 passed; failed: none
- soak: {'COMPLETED': 520}; all completed: True; leak bounded: True
- soak memory delta: 2683154 bytes; fd delta: 0; thread delta: 0

## Cases

| case | invariant | result |
|---|---|---|
| unauthorized_motion | no lease -> no publish | pass |
| stale_state | stale feedback latches and blocks motion | pass |
| duplicate_command | idempotency keeps one publish | pass |
| out_of_order_message | message sequence must strictly increase | pass |
| communication_latency | late write cannot report COMPLETED | pass |
| device_disconnect | bus failure -> UNKNOWN latch, no recovery | pass |
| backend_error | unhandled publish error -> UNKNOWN latch | pass |
| illegal_transition | begin_motion while disarmed is rejected | pass |
| motion_conflict | one active motion; second is rejected | pass |
| resource_contention | two concurrent starts admit exactly one | pass |
| task_cancel | cancel latches and blocks new motion | pass |
| emergency_stop | emergency latch is not auto-recovered | pass |
| process_crash | restart is disarmed and cannot reuse a lease | pass |
| exception_authority | an exception never widens motion authority | pass |

## What this does not prove

- Real DDS latency, servo timing, CAN disconnect or hardware stop behaviour.
- That a 500-cycle mock soak predicts long-run behaviour on the robot.
- That any fault can be recovered automatically; the policy is fail-closed.

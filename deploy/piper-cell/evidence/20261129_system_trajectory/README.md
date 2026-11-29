# 2026-11-29 — first system-layer supervised trajectory (PiPER, HTTP gateway)

> Evidence class: system gateway bring-up, one arm, one trajectory. This is
> **partially verified** P3 3c evidence, not the P3 exit: no pick-and-place,
> no stop-latency measurement, no DDS runtime. It is the first time the
> system gateway, lease, safety supervisor and PiPER executor moved the
> follower on hardware.

## Setup

| Item | Value |
|---|---|
| Host | AGX Orin `192.168.10.101`, user `ckw` |
| Gateway | `jcheng-piper-gateway.service`, manual start, loopback 8768 |
| Source | `jcheng-system` `f797d9f` + the merged evidence change `14152f8` |
| Contract | 0.3.0, hash `sha256:8bc92d18…` |
| Profile | `piper_x` v2, hash `sha256:65bc9254…` |
| Second writers | `piper_web`/`piper-capture` stopped; no other CAN writer |
| Arm state | enabled, CAN mode, holding; no motion before the command |

## Flow

1. `GET /v1/health` and `/v1/state`; state fresh and measured.
2. `POST /v1/safety/arm` with `operator_id=owner`, checklist
   `manual-system-trajectory-20261129`, phrase
   `I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT` → `ARMED_IDLE`.
3. `POST /v1/leases` holder `owner`, scope `arm`, exclusive, TTL 120 s,
   deadman 30 s → `lease-7ec0138cb9bf`.
4. `POST /v1/motion/validate` → `approved: true`, 3 points, 2.0 s.
5. `POST /v1/motion/execute` with `Idempotency-Key:
   piper-system-first-20261129`.
6. `POST /v1/safety/disarm`, then `systemctl stop jcheng-piper-gateway`.

## Trajectory

`joint2` 0 → +0.02 rad (≈ +1.146°) → 0 over 1 s per segment; all other joints
held. The command is [command.json](command.json); the validation is
[validate.json](validate.json).

## Result

| Check | Result |
|---|---|
| Execute HTTP status | 200 |
| Outcome | `COMPLETED` |
| Message | `bus verified final target` |
| `bus_verified` | true |
| Final `j2` | 0.0 rad (back to start) |
| Safety after execute | `ARMED_IDLE`, `stop_latched=false` |
| Safety after disarm | `DISARMED`, `stop_latched=false` |
| `can_follower1 tx_packets` | 56380 → 56513 (+133) |
| `can_leader1 tx_packets` | 125 before and after; not written |
| Unit after stop | `inactive`, `disabled`, 8768 closed |

The execute response is [execute.json](execute.json); the final measured state
is [state_after.json](state_after.json); the disarm response is
[disarm.json](disarm.json); counters are in [tx.json](tx.json).

## Limits

- One 2 s trajectory on one arm; no pick-and-place and no object.
- No stop-latency measurement and no in-flight stop test.
- No extreme joint range, velocity or acceleration test.
- No gripper command.
- HTTP gateway only; the domain-41 `PiperRuntimeNode` was not exercised.
- The software stop is not a physical e-stop.

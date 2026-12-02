# PiPER SERVO hardware sessions — 2026-12-02

Status: **Partially verified** (five supervised hardware sessions). Evidence
class **L5** (robot, bus-measured). This is not a certification, an e-stop test
or a fused-target servo run.

## Scope

Five operator-authorized, supervised sessions of the Phase 2 non-blocking
`SERVO` path on the fixed-cell PiPER X follower:

- gateway: new source tree on the Orin (`~/jcheng-system-servo-20261202`), built
  from `main` + PR #104, contract 0.7.0;
- **session 1** (minimum): 10 Hz, 11 setpoints, hold + `joint1` +0.01 rad;
- **session 2** (tracking): 10 Hz, 11 setpoints, hold + `joint1` +0.05 rad
  (`0.005 rad` per tick);
- **session 3** (multi-joint): 10 Hz, 11 setpoints, hold + `joint1` +0.05,
  `joint2` +0.02 and `joint3` -0.02 rad (`0.005/0.002/0.002 rad` per tick);
- **session 4** (all six joints): 10 Hz, 11 setpoints, hold + `joint1` +0.05,
  `joint2` +0.02, `joint3` -0.02, `joint4` +0.03, `joint5` +0.02 and
  `joint6` -0.03 rad;
- **session 5** (velocity): 10 Hz, 6 setpoints, hold + `joint1` 0.01 rad/tick
  (0.1 rad/s) for 5 ticks;
- each session ends with `POST /v1/motion/stop` (software measured-pose hold +
  safety latch).

No gripper, no wrist camera, no fused target, no tray task, no 10–20 Hz
closed-loop controller.

## Setup

| Item | Value |
|---|---|
| Robot | PiPER X follower, `can_follower1`, Orin `ckw@192.168.5.31` |
| Gateway | loopback `127.0.0.1:8768`, started `DISARMED`, token in a 0600 file |
| Source | Orin `~/jcheng-system-servo-20261202`; `main` + PR #104 (`040d30b` at session time) |
| Contract | 0.7.0, `sha256:6919c4379548096dfa3b7e605d1ce1a79225f195e26a61b6cf1b9b14a7e2ebc0` |
| Profile hash | `sha256:58d81c1ca03bd9e3996c830daa3fc2f06811cb66111cd2906129960539e688b0` |
| Safety config hash | `sha256:e36f6e5035c1d5b69b415476f10283cc62489027321fd836f472e39c4c068367` |
| Operator | JerichoCheng; workspace cleared and the operator at the physical power/stop |

The gateway ran from source with `jcheng_vendor` and `jcheng_system_core` on
`PYTHONPATH` (the old `~/jcheng-system` install was not modified). The session
client was operator-side (`servo_session/servo_stream_session.py`, not a
runtime component); it armed, acquired an arm lease, streamed setpoints,
polled safety and always requested the stop.

## Pre-session state

- `can_follower1` up; the arm was powered and streaming feedback
  (`arm_status=0`, `err_code=0`, about 1000 frames/s).
- The arm was in the teach pose: `ctrl_mode=0x02` (teach), `teach_status=2`,
  `j2=-0.46 deg`, `j3=1.105 deg` (both just outside the v2 envelope).
- `0x150 drag_teach=0` + `0x471` motor enable + `0x151`
  (`ctrl_mode=CAN`, `move_mode=joint`, `speed_pct=10`) cleared teach:
  `teach_status=0`, `ctrl_mode=0` (standby, accepted by the gateway), no fault.
- The gateway then started `DISARMED` and reported contract 0.7.0; the tick
  updated the measured state before arming.

## First attempt — fail-closed, no motion

The first setpoint used the raw measured pose as its target. The safety
supervisor checks the command target against the profile envelope **before**
the executor clamps a measured start, and rejected it:

```
REJECTED  JOINT_LIMIT  joint2 outside limits
```

No enable/CAN and no motion setpoint were sent. The session client then
requested the software stop; the gateway sent a measured-pose hold and latched
`SAFETY_STOP_LATCHED`. The operator reset with
`I_HAVE_VERIFIED_THE_BUS_AND_CLEARED_THE_STOP`.

Lesson: an operator client must emit targets inside the profile envelope. The
Phase 1/2 control law does; the raw teach pose did not. The safety check is
correctly fail-closed.

## Session 1 — minimum stream

The client clamped the base pose to the v2 envelope (`joint2=0`,
`joint3=0`; 0.019 rad from the measured pose, inside the 0.05 rad step and
0.08 rad start windows). Results:

| Item | Result |
|---|---|
| Setpoints | 11 / 11 `COMPLETED` |
| First setpoint | `bus_verified=true`; later setpoints `bus_verified=false` (tick owns feedback) |
| Tick safety | `MOTION_ACTIVE` throughout; no latch during the stream |
| End | `/v1/motion/stop` accepted; `STOP_LATCHED`; measured-pose hold sent |
| Final measured pose | `j1=0, j2=0, j3=0` rad; `j4=0.118386`, `j5=-0.080058`, `j6=0.208061` rad |
| Motion | first frame: j2 +0.46 deg, j3 -1.10 deg to the envelope edge; joint1 +0.01 rad over 10 ticks |

The first frame's clamp motion was expected and announced before the run. The
software stop is a measured-pose hold, **not** an e-stop; the platform has no
e-stop, brake, independent encoder or self-collision model.

## Session 2 — joint1 0.05 rad tracking

After the session-1 stop, the operator reset with the bus phrase and the client
armed a new lease. The arm was already inside the envelope
(`j1=j2=j3=0`), so the client's base clamp was a no-op.

| Item | Result |
|---|---|
| Setpoints | 11 / 11 `COMPLETED` at 10 Hz |
| Targets | tick 1 hold at 0; ticks 2–11 `joint1` 0.005 … 0.05 rad (`0.005 rad` per tick) |
| First setpoint | `bus_verified=true`; later setpoints `bus_verified=false` |
| Tick safety | `MOTION_ACTIVE` throughout; no latch during the stream |
| End | `/v1/motion/stop` accepted; `STOP_LATCHED`; measured-pose hold sent |
| Final measured pose | `j1=0.049375` rad (target 0.05; error 0.000625 rad); `j2=j3=0`; `j4=0.118386`, `j5=-0.080058`, `j6=0.208061` rad |

This is the first measured joint-space tracking check of the non-blocking path:
the follower reached 0.0494 of the 0.05 rad target at `speed_pct=10` without a
tick deviation latch. It is still one joint, one direction, one speed.

## Session 3 — multi-joint

After the session-2 stop, the operator reset with the bus phrase and the client
armed a new lease. The arm started at `j1=0.049375`, `j2=j3=0` (inside the
envelope).

| Item | Result |
|---|---|
| Setpoints | 11 / 11 `COMPLETED` at 10 Hz |
| Targets | tick 1 hold at the start pose; ticks 2–11 add `joint1` +0.005, `joint2` +0.002, `joint3` -0.002 rad per tick |
| Target end pose | `j1=0.099375`, `j2=0.02`, `j3=-0.02` rad |
| First setpoint | `bus_verified=true`; later setpoints `bus_verified=false` |
| Tick safety | `MOTION_ACTIVE` throughout; no latch during the stream |
| End | `/v1/motion/stop` accepted; `STOP_LATCHED`; measured-pose hold sent |
| Final measured pose | `j1=0.098890` (error 0.000485), `j2=0.020071` (error 0.000071), `j3=-0.019670` (error 0.000330) rad; `j4/j5/j6` unchanged |

This is the first multi-joint stream through the non-blocking path; all three
tracking errors were below 0.0005 rad. It is still one direction, one speed and
one operator.

## Session 4 — all six joints

After the session-3 stop, the operator reset and the client armed a new lease.

| Item | Result |
|---|---|
| Setpoints | 11 / 11 `COMPLETED` at 10 Hz |
| Targets | tick 1 hold; ticks 2–11 add `joint1` +0.005, `joint2` +0.002, `joint3` -0.002, `joint4` +0.003, `joint5` +0.002, `joint6` -0.003 rad per tick |
| Target end pose | `j1=0.148890`, `j2=0.040071`, `j3=-0.039670`, `j4=0.148386`, `j5=-0.060058`, `j6=0.178061` rad |
| Tick safety | `MOTION_ACTIVE` throughout; no latch |
| End | `/v1/motion/stop` accepted; `STOP_LATCHED`; measured-pose hold sent |
| Final measured pose | `j1=0.148929` (+0.000039), `j2=0.040247` (+0.000176), `j3=-0.039532` (+0.000138), `j4=0.147986` (-0.000399), `j5=-0.059743` (+0.000316), `j6=0.178024` (-0.000037) rad |

All six tracking errors were below 0.0004 rad.

## Session 5 — velocity probe

After the session-4 stop, the operator reset and the client armed a new lease.
This run doubled the joint1 rate to 0.01 rad/tick (0.1 rad/s) for five ticks.

| Item | Result |
|---|---|
| Setpoints | 6 / 6 `COMPLETED` at 10 Hz |
| Targets | tick 1 hold at 0.148929; ticks 2–6 `joint1` 0.158929 … 0.198929 rad |
| Tick safety | `MOTION_ACTIVE` throughout; no deviation latch |
| End | `/v1/motion/stop` accepted; `STOP_LATCHED`; measured-pose hold sent |
| Final measured pose | `joint1=0.198863` rad (target 0.198929; error 0.000066 rad); other joints unchanged (j5 measured 0.00075 rad above its command, a small uncommanded drift) |

The follower tracked 0.1 rad/s with a 0.000066 rad error. This is one velocity
point, not a speed/acceleration calibration.

## Files

- `session.jsonl` — session-1 operator client log: every arm/lease/execute/
  stop request and response, one JSON object per line. The client does not log
  the gateway token.
- `final-state.json` — `/v1/state` after the session-1 stop (bus-measured).
- `final-safety.json` — `/v1/safety` after the session-1 stop (`STOP_LATCHED`).
- `session-joint1-005.jsonl` — session-2 operator client log.
- `final-state-joint1-005.json` — `/v1/state` after the session-2 stop;
  `joint1=0.049375` rad.
- `final-safety-joint1-005.json` — `/v1/safety` after the session-2 stop.
- `session-multijoint.jsonl` — session-3 operator client log.
- `final-state-multijoint.json` — `/v1/state` after the session-3 stop
  (`j1=0.098890`, `j2=0.020071`, `j3=-0.019670` rad).
- `final-safety-multijoint.json` — `/v1/safety` after the session-3 stop.
- `session-sixjoint.jsonl` — session-4 operator client log.
- `final-state-sixjoint.json` — `/v1/state` after the session-4 stop
  (all six joints; errors below 0.0004 rad).
- `final-safety-sixjoint.json` — `/v1/safety` after the session-4 stop.
- `session-velocity.jsonl` — session-5 operator client log.
- `final-state-velocity.json` — `/v1/state` after the session-5 stop;
  `joint1=0.198863` rad.
- `final-safety-velocity.json` — `/v1/safety` after the session-5 stop.
- `contract.json` — `/v1/contract` (0.7.0 and the profile hash).
- `gateway-session.log` — gateway startup log.

The gateway's `EvidenceStore` JSONL was empty for all five sessions: streaming
setpoints are not recorded individually, and no session ended with a terminal
motion failure. The stop results are in the `final-safety*.json` files and the
client logs.

## What this does and does not establish

Establishes (L5, five sessions):

- the Phase 2 `SERVO` executor accepts a stream through the HTTP gateway,
  enables/CAN once, returns later setpoints without a settle, and keeps the
  safety tick live;
- a 0.05 rad joint1 stream at 10 Hz reached 0.0494 rad measured with
  `speed_pct=10` and no tick deviation latch;
- a three-joint stream (`joint1`/`joint2`/`joint3`) tracked its end pose within
  0.0005 rad per joint with no tick deviation latch;
- an all-six-joint stream tracked its end pose within 0.0004 rad per joint;
- a 0.1 rad/s joint1 stream (0.01 rad/tick at 10 Hz) reached 0.198863 of the
  0.198929 rad target (error 0.000066 rad);
- the measured-pose stop hold and safety latch work on this firmware/pose;
- the gateway runs the 0.7.0 contract on the Orin.

Does **not** establish:

- a 10–20 Hz fused-target closed loop or any Cartesian servo tracking;
- speed/acceleration/limit calibration beyond the tested 0.1 rad/s;
- gripper/wrist/tray behavior, a larger workspace envelope, other
  joint/velocity combinations or the tray task;
- a physical e-stop or certification claim.

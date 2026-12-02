# PiPER SERVO minimum hardware session — 2026-12-02

Status: **Partially verified** (one supervised hardware session). Evidence class
**L5** (robot, bus-measured). This is not a certification, an e-stop test or a
fused-target servo run.

## Scope

One operator-authorized, supervised minimum session of the Phase 2
non-blocking `SERVO` path on the fixed-cell PiPER X follower:

- gateway: new source tree on the Orin (`~/jcheng-system-servo-20261202`), built
  from `main` + PR #104, contract 0.7.0;
- setpoint stream: 10 Hz, 11 setpoints, `duration_s = 0.1`;
- first setpoint: hold at the measured pose, clamped to the piper_x v2 profile
  envelope;
- later setpoints: `joint1` +0.001 rad per tick (total +0.01 rad);
- end: `POST /v1/motion/stop` (software measured-pose hold + safety latch).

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

## Second attempt — minimum stream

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

## Files

- `session.jsonl` — operator client log: every arm/lease/execute/stop request
  and response, one JSON object per line. This is the primary evidence; the
  client does not log the gateway token.
- `final-state.json` — `/v1/state` after the stop (bus-measured, fresh).
- `final-safety.json` — `/v1/safety` after the stop (`STOP_LATCHED`).
- `contract.json` — `/v1/contract` (0.7.0 and the profile hash).
- `gateway-session.log` — gateway startup log.

The gateway's `EvidenceStore` JSONL was empty for this session: streaming
setpoints are not recorded individually, and the session ended without a
terminal motion failure. The stop result is in `final-safety.json` and the
client log.

## What this does and does not establish

Establishes (L5, one session):

- the Phase 2 `SERVO` executor accepts a stream through the HTTP gateway,
  enables/CAN once, returns later setpoints without a settle, and keeps the
  safety tick live;
- the measured-pose stop hold and safety latch work on this firmware/pose;
- the gateway runs the 0.7.0 contract on the Orin.

Does **not** establish:

- a 10–20 Hz fused-target closed loop or any Cartesian servo tracking;
- speed/acceleration/limit calibration (`speed_pct=10` and the deviation and
  timeout windows are design values);
- gripper/wrist/tray behavior, a larger workspace envelope or repeated
  sessions;
- a physical e-stop or certification claim.

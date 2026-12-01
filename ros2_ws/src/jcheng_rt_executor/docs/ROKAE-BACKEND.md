# ROKAE xCore backend — mapping and gaps (design only)

The donor repository is the same dual-AR5 hardware that this ecosystem plans
(user-confirmed 2026-12-01). This note maps its xCore call sequence onto the
`Backend` interface in `backend.hpp`.

**Status 2026-12-01**: the read-only slice (`RokaeBackend` +
`rokae_readonly_probe`) is implemented and was compiled and run on ti5robot
against both arms (`AR5-5_0.8L-W4C1C5`, `AR5-5_0.8R-W4C1C5`, controller
`3.2.1.C224.20260731`, xCoreSDK `0.7.1.ar_10`). It connects, reads NRT joint
state and disconnects; no power, no motion. The realtime slice
(`start`/`push`/`hold`) remains a design until target qualification.

## Interface mapping

| `Backend` method | Donor xCore sequence | Notes |
|---|---|---|
| `connect` | `rokae::ArRobot(remote_ip, local_ip)`; `robotInfo().joint_num == 7`; NRT `jointPos/jointVel/jointTorque` | read-only connect stops here; it does **not** call `setOperateMode`/`powerOn`. The donor's power/operate sequence belongs to the realtime slice. |
| `start` | `setRtNetworkTolerance(20%)`; `setMotionControlMode(RtCommand, autoPowerOff=false)`; `getRtMotionController()`; `setFilterLimit`; `startReceiveRobotState(1/2/4/8 ms)`; `setControlLoop(cb, prio, false)`; `startMove(...)`; `startLoop()` | donor uses a fixed 1 kHz period; `startMove`/`startLoop` return codes are unchecked in the donor and must be checked here |
| `push` | push a `Command` into the RT ring; the 1 kHz callback samples quintic and builds `JointPosition` | no allocation, no locks, no ROS calls in the callback |
| `state` | seqlock-style mailbox: `q`, `dq`, `tau`, `q_c`, `dq_c`, `tau_c`, `tcp` | timestamp is the host monotonic sample time; quality is explicit |
| `hold` | vendor hold/stop path; keep the last measured pose, zero velocity | donor has no timeout around `stopLoop`/`stopMove`; add one |
| `emergency_stop` | vendor stop + power off | not a certified E-stop; never describe it as one |
| `healthy` | realtime loop running and no vendor motion error | the donor's state thread polls `hasMotionError()` |
| qualification | 100 ms warmup -> reset window -> 250 ms stable -> callback >= 90% and max gap <= 5 ms | same numbers as R364; target evidence still required |

## Gaps to fix relative to the donor

1. **Feedback watchdog** — the donor's 1 kHz callback never re-reads measured
   feedback. `FeedbackWatchdog` (this package) must be fed by the backend state
   thread and force HOLD/FAULT on expiry.
2. **Unchecked SDK returns** — `startMove`, `startLoop` and the stop calls in
   the donor are unchecked or unbounded. The backend must return a status and
   be bounded.
3. **Site limits** — the donor's commissioned `config/hardware/hardware.conf`
   is site-gitignored and absent from the snapshot. Limits must come from this
   ecosystem's `robot-profile`/site commissioning, not from the donor template.
4. **Site overlay loosening** — the donor's site overlay widens limits; this
   ecosystem must keep `stricter_wins`.
5. **Topology** — left/right AR5 have separate IPs; whether they are one
   dual-arm controller or two controllers is still unconfirmed. Do not assume a
   shared barrier; activation is by absolute start time per arm.

## Build plan

```cmake
option(JCHENG_ENABLE_ROKAE "Build the ROKAE xCore backend" OFF)
if(JCHENG_ENABLE_ROKAE)
  # find librokae-v0.7.1.ar_10, add rokae_backend.cpp, define JCHENG_HAVE_ROKAE
endif()
```

Node parameter `backend`:

- `fake` (default): `FakeBackend`, no SDK, quality 0.
- `rokae`: only available when built with the SDK; otherwise configure fails
  with a clear error, never silently falls back.

## Acceptance before any powered motion

1. Target build with the SDK on Humble/aarch64; no source-tree substitution.
2. Read-only connect: 30 min, `writes=0`, state matches the vendor tool.
3. RT qualification: 250 ms window, callback >= 90%, max gap <= 5 ms.
4. One supervised, tiny joint step with bus confirmation and measured stop.
5. The Python `StreamingSession` sees `completed` / `ABORTED` only after the
   backend evidence, never from a timeout guess.

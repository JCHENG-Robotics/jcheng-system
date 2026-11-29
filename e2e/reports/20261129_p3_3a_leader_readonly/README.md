# P3 3a — PiPER leader SDK read-only run (2026-11-29)

> Status: **Partially verified** (read-only only). `piper_sdk` 0.6.2 read joint
> feedback from `can_leader1` for 60 s with **zero transmitted frames** on the
> leader bus: no enable call, no motion command and no `piper_init` queries.
> The leader was stationary for the whole window, so this proves read liveness,
> not motion tracking. This is not a P3 claim.

Platform decision: `jcheng-design` `docs/ecosystem/17-platform-pivot.md` and
ADR-0007 (fixed cell, PiPER X production arm, leader read-only). Predecessor:
[`20261128_piper_readonly/`](../20261128_piper_readonly/README.md).

## 1. Environment

| Item | Value |
|---|---|
| Host | AGX Orin, `192.168.10.101`, user `ckw` |
| OS / kernel | Ubuntu, `6.8.12-1029-tegra` (up 17 h at run time) |
| Interface | `can_leader1`, bitrate 1 000 000, sample-point 0.750, `ERROR-ACTIVE` |
| SDK | `piper_sdk` 0.6.2, Python 3.12 (`/opt/miniforge3/envs/lerobot`) |
| Window | 2026-11-29, 60 s, 10 Hz sampling |

## 2. Method

- `C_PiperInterface_V2("can_leader1", judge_flag=True, can_auto_init=True)`:
  `judge_flag` only runs `ip` socket/bitrate checks and `can_auto_init` only
  opens the SocketCAN bus.
- `ConnectPort(piper_init=False, start_thread=True)`: the read thread only calls
  `ReadCanMessage()`.
- **Source finding:** `ConnectPort` defaults to `piper_init=True`, which calls
  `PiperInit()` and *sends three query frames* (`SearchAllMotorMaxAngleSpd`,
  `SearchAllMotorMaxAccLimit`, `SearchPiperFirmwareVersion`). A read-only leader
  adapter must pass `piper_init=False`; this run did.
- Getters used: `GetArmJointMsgs`, `GetArmGripperMsgs`, `GetArmStatus`,
  `GetArmEnableStatus`, `GetPiperFirmwareVersion` (state reads only).
- `tx_packets` for `can_leader1` sampled before construction, after connect and
  after disconnect.

## 3. Result

```text
samples:            600 at 10 Hz (599 valid; the first sample preceded the first frame)
tx_packets:         112 before -> 112 after connect -> 112 after disconnect
tx_delta:           0
rx_delta:           139 461 frames in 60 s
joints (mdeg):      [157, -2637, 2768, 34979, 0, 9968], span 0 on all six
gripper (mdeg):     0, effort 0 throughout
enable flags:       [False, False, False, False, False, False]
status:             Control Mode STANDBY(0x0); Arm Status NORMAL(0x0);
                    Mode Feed MOVE_P(0x0); Teach Status DISABLED(0x0);
                    Error Code 0; no joint limit or communication flags
firmware raw:       -1199
```

## 4. Limitations and observations

- The leader was **stationary** and in **STANDBY with teach mode DISABLED**, not
  the `0x02 teaching` mode recorded on 2026-11-28. Teach mode must be re-enabled
  on the arm before a capture run; that is an operator action.
- Because the arm did not move, this run does not measure tracking latency or
  accuracy. The 2026-11-28 P2 run exercised leader motion with the independent
  parser and SDK-parity decoding.
- The gripper reported 0 mdeg / 0 effort for the whole window.
- `can_follower1` carried a historical `tx_packets=52 310` since boot (delta 0
  over a 3 s idle check, no process holding the bus at run time). Origin not
  identified; this is an R31 (dual-authority) observation, not a finding about
  this run. The follower bus was not touched.

## 5. Files

- `summary.json` — machine-readable result, counters and method.
- `leader_1hz.jsonl` — 1 Hz downsample (60 rows: `t_s`, `joints_mdeg`,
  `gripper_mdeg`). The full 10 Hz log stayed on the Orin.

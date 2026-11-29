# 2026-11-29 — PiPER HTTP gateway start on the Orin (read-only)

> Evidence class: deployment bring-up. **No arm, no lease, no motion command**
> was sent. The gateway was started manually, verified `DISARMED`, and stopped.
> The token is not recorded in this directory.

## Host and source

| Item | Value |
|---|---|
| Host | AGX Orin `192.168.10.101`, user `ckw` |
| Source | `jcheng-system` `origin/main` `aeed38b` (merge of PR #52) |
| Interfaces | `jcheng-interfaces` `v0.3.0` (`9b643e2`), contract hash `8bc92d18…` |
| ROS | `/opt/ros/jazzy` |
| CAN | `can_follower1` UP, 1 Mbps |

## Build and install

1. `jcheng_interfaces` built in `~/jcheng-interfaces` (29.0 s).
2. `jcheng_system_core` and `jcheng_runtime` built in `~/jcheng-system`.
3. `jcheng_vendor` is **run from source** (`python3 -m
   jcheng_vendor.piper_gateway_node`): its colcon metadata depends on the
   ArmPi-only `jcheng_hardware` package, which the PiPER gateway never imports.
4. `install-piper-gateway.sh` installed the unit, the run script and a 0600
   token file. The unit remained `disabled`; it was started manually.

The first systemd start failed because the unit ran as root without `HOME`
and rclpy could not create its log directory. The unit now runs as `ckw` with
`HOME=/home/ckw`; the second start was active and served HTTP.

## Verified output

| Check | Result |
|---|---|
| `systemctl is-enabled` | `disabled` |
| `systemctl is-active` | `active` while serving |
| `/v1/health` | 200, contract 0.3.0, `DISARMED`, capabilities `["hardware"]` |
| `/v1/safety` | `DISARMED`, `stop_latched=false` |
| `/v1/state` | fresh, truth `measured`, verification `bus`, six joints |
| `can_follower1 tx_packets` | 54860 before and after; unchanged |
| `can_leader1 tx_packets` | 125 before and after; 2 s stable |

Measured joints (rad): `j1 0.092031`, `j2 0.0`, `j3 0.0`, `j4 0.604128`,
`j5 0.033667`, `j6 0.235009`.

## Second-writer warning

`piper_web` / `piper-capture` was running on the Orin (`piper_web.py --arms
left`, port 8081) during this check. It opens the follower channel too. The
gateway cannot detect another CAN writer; `tx_packets` is the only tell. Stop
that stack before an armed session.

`can_leader1` tx moved from 112 (06:22) to 125 (06:41); it was stable at 125
during this check. The origin of those 13 historical frames was not identified.
The gateway only opens `can_follower1`; it did not write the leader.

## Stop

The unit was stopped manually and `reset-failed` cleared the earlier
root-rclpy failure: `inactive`, `disabled`, no listener on 8768, and both
`tx_packets` counters unchanged.

## Files

| File | Content |
|---|---|
| `health.json` | `/v1/health` response (no token) |
| `safety.json` | `/v1/safety` response |
| `state.json` | `/v1/state` response |

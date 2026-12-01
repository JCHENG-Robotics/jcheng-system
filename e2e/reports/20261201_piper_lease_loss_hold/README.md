# PiPER X mid-motion lease loss → hold (not quick stop) — 2026-12-01

> Status: **Verified (L5, one supervised run)**. A 3.0 s `JOINT_STEP` was
> started through the Studio M2b path with an explicit operator lease; the lease
> was released deliberately at +1.2 s. The executor's per-frame lease gate
> rejected the next frame, the no-state `_unknown` path re-read the bus and held
> at the measured pose. The firmware stayed in CAN mode / normal status and the
> arm did not sag or leave the envelope. The previous path (vendor quick stop)
> had left the arm in emergency stop and outside the envelope on 2026-11-30.
> A software stop is still not a physical e-stop.

Backend: [`piper_executor._unknown`](../../ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_executor.py).
Change: `fix/piper-unknown-hold-20261201` (this report).

## 1. Authorization

- The owner was next to the arm and explicitly authorized this supervised
  hardware test; the cell was clear and the power cutoff reachable.
- The operator armed with
  `I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT`.
- The lease was acquired by the operator CLI (`tools/piper/session.py lease`,
  holder `jericho`, 60 s TTL / 30 s deadman) and released deliberately mid-run
  through the gateway `DELETE /v1/leases/{id}` (operator action, not a Studio
  fail-safe).

## 2. Environment

| Item | Value |
|---|---|
| Host | AGX Orin `192.168.5.31`, `can_follower1` follower, 1 Mbps |
| Gateway | `jcheng_vendor.piper_gateway_node`, source run, `127.0.0.1:8768`, `enable_motion:=true`, contract v0.5.0 `sha256:d2185f40…`, starts `DISARMED` |
| System | `main` `5827a91` plus this change (deployed to the Orin snapshot); `JOINT_STEP` + start clamp included |
| Studio | `main` `d9c49a3` (M2b intent, system intent opt-in), private backend `127.0.0.1:8134` |
| Other writers | none; capture service not running |

## 3. Method

1. Arm; acquire an explicit lease `lease-154e93a49bb6` (holder `jericho`).
2. Start `POST /api/session/intent/joint` in a background thread:
   `joint1`, target = measured + 0.05 rad, `duration_s=3.0`,
   `max_velocity_rad_s=0.35`, the explicit lease in the request.
3. At +1.2 s release the lease via `DELETE /v1/leases/lease-154e93a49bb6`.
4. Collect the intent result, the system safety state and two receive-only bus
   samples 1 s apart (`ctrl_mode`, `arm_status`, `err_code`, joint degrees).

## 4. Result

| Item | Value |
|---|---|
| Start j1 | 0.0371 rad (2.13°) |
| Target j1 | 0.0871 rad (4.99°) |
| Release | +1.2 s, `released: true` |
| Intent | HTTP 200, `UNKNOWN`, `MOTION_OUTCOME_UNKNOWN`, message `lease is not active`, `bus_verified=false` |
| Pose after the abort | j1 0.0544 rad (3.12°, held mid-step); j2/j3 0; j4 0.0519, j5 −0.0586, j6 0.0255 rad unchanged |
| Bus sample 1 (1 s later) | `ctrl_mode=0x01` (CAN), `arm_status=0x00`, `err_code=0x0000`, `[3.12, 0.0, 0.0, 2.97, −3.36, 1.46]°` |
| Bus sample 2 (2 s later) | identical |
| Safety | `STOP_LATCHED` with the lease violation; firmware normal (no emergency stop) |
| Recovery | `/v1/safety/reset` with `I_HAVE_VERIFIED_THE_BUS_AND_CLEARED_THE_STOP` → `DISARMED`, stop not latched |

The two identical samples and the normal `arm_status` show the hold path held
the arm at the measured pose; there was no quick stop, no sag and no envelope
departure. By contrast, the 2026-11-30 lease-release/quick-stop run ended with
`arm_status=0x01` and the arm outside the envelope (see
`jcheng-studio/evidence/20261130_piper_stop_measurement/` and
`docs/PIPER-EXECUTOR.md`).

## 5. Claims

| Claim | Class | Reference |
|---|---|---|
| A mid-motion lease loss enters `_unknown` without a state; the executor re-reads the bus and holds at the measured pose instead of sending `0x150 emergency_stop=0x01` | L5 (real gateway) | this run |
| The firmware stays in CAN mode with `arm_status=0x00` and the pose is stable after the abort | L5 (real gateway) | two bus samples |
| The quick stop is now only the fallback when the bus read or the hold fails | L2 (mock) | `tests/test_piper_executor.py::test_lease_loss_mid_motion_holds_instead_of_quick_stop` |

## 6. Known gaps

- One run only, one joint; not a repeatability claim.
- The bus-read and hold-failure fallback to `piper_quick_stop` was not exercised
  on hardware (it needs a concurrent feedback failure).
- The hold sends the measured pose (`JointCtrl` ×3); it is a firmware position
  hold, not a brake and not an e-stop.
- The gateway evidence JSONL is still empty (the executor does not call
  `record_motion`); the observables above came from the execute response, the
  gateway `/v1` state/safety and the receive-only bus read.

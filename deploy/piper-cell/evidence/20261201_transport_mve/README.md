# Transport MVE hover — 2026-12-01

> **Status: PASS (single supervised hover).** This is a hover 5 cm above the
> board, not a grasp and not a full transport. The physical e-stop is absent;
> the software stop is not an e-stop.

## Authorization

| Field | Value |
|---|---|
| Operator | jericho (on site, confirmed per-session) |
| Authorization | stop-path check + pre-position + transport hover |
| Session (UTC) | 2026-12-01 02:10–02:19 |
| Cell cleared / arm supported | yes (camera frame checked before motion) |

## Environment

| Field | Value |
|---|---|
| System tree | `/home/ckw/jcheng-system` (main `4018356`; source-run gateway) |
| Gateway | `piper_gateway_node` PID 5706, loopback 8768, `DISARMED` at start |
| Contract / profile hash | `0.5.0` / `sha256:d2185f40…` / `sha256:65bc9254…` |
| State | `truth=measured`, `fresh=true` |
| Cell registry | `cell_piper_x_20261130` (`cell -> base_link`: Partially verified) |
| Tool | `tcp_left` 150 mm (Unverified: jaw axis unmeasured) |
| Top camera | Gemini 335L, `/dev/video6`, 640x480 MJPG |

## Stop-path check (first motion; PASS)

- Command: joint1 +1 deg over 2.0 s, no other joint changed; `moveit` profile.
- Stop: `POST /v1/motion/stop` at ~0.8 s. Response: **`measured pose hold sent`**
  (`physical_stop=unverified`).
- Execute outcome: `ABORTED` / `SAFETY_STOP_LATCHED`.
- Pose: joint1 moved **+0.339 deg**, other joints **0.0 deg**, hold drift over
  0.6 s **0.0 deg**. No sag, no fault.

## Target

- Board 11x8 / 17 mm, flat on the table, cell centre
  `(0.4350, 0.0046, 0.0103)` m, reprojection **0.179 px**, 15 samples,
  spread p95 **0.086 mm**, stamp `2026-12-01T02:13:26Z`.
- The placed board was detected with the perception `cell_target.py` staged at
  `/tmp/cell_target_run` on the Orin; no camera or arm was controlled by that
  tool.

## Pre-position (joint-space; COMPLETED)

The measured start had a **horizontal tool axis** (TCP `(0.244, 0.036, 0.216)`,
axis `(0.986, 0.162, 0.035)`), from which no top-down hover is IK-feasible
(tested cell x=0.28–0.435). A joint-space pre-position was therefore executed
first:

- `q_start = (0.1104, 0, 0, 0.0517, -0.0583, 0.0255)` after the stop reset;
- `q_pre = (0.0045, 1.6808, -1.4405, 1.4264, 0.0082, 0.0262)`, TCP
  `(0.34, 0, 0.12)`;
- 29 points, 28.01 s at 0.06 rad/s, all joints inside the profile limits;
- validate approved; execute **`COMPLETED`**; final joints
  `[0.0056, 1.6808, -1.4405, 1.4281, 0.0074, 0.0255]`.

## Transport hover (COMPLETED)

- Start TCP `(0.3402, 0.0005, 0.1201)` -> goal `(0.3788, 0.0054, 0.0709)`
  (5 cm above the board face, current top-down orientation kept).
- Plan: 9 points, 2.68 s at 0.06 rad/s, max IK residual **0.075 mm / 0.000 deg**;
  validate **approved**.
- Execute: **`COMPLETED`**, `bus_verified=true`, message
  `bus verified final target`; measured final joints
  `[0.0169, 1.8410, -1.4734, 1.2978, 0.0074, 0.0377]`.
- Post-execute bus-FK TCP error vs the goal: **0.35 mm** (`measured`/`fresh`).
- Safety: `ARMED_IDLE`, no violations; then disarmed by the operator.

## Defect found and fixed

- The client passed a `ContractVersion` to `GatewayClient.acquire_lease`, which
  called `dict(contract)` and raised `TypeError`; no motion command was sent.
  Fixed in `jcheng_system_core.transport` (`_contract_payload` accepts an
  object with `to_dict()` or a mapping) and covered by the gateway round-trip
  test. The deployed Orin source was hot-patched before the successful run
  (`transport.py.bak-stopcheck` remains next to it).

## Gaps

- A hover is not a grasp or a transport; the gripper jaw axis and effort remain
  unmeasured, so no grasp is claimed.
- `cell -> base_link` is Partially verified (design datum replays the four
  touch points at 10.6 mm max); the 0.35 mm is the FK/IK endpoint against the
  commanded goal, not an absolute-accuracy claim.
- One trial only; Eq. 12 (`ε + η + ||δ||₂ <= r`) needs repeated transports,
  an independent η and a handoff target.
- The pre-position is a large joint-space motion (~28 s); a production client
  should plan it as a first-class stage with its own workspace/path checks.

## Correction (2026-12-01)

`plan_transport` was fixed after the pick-and-place trial: it applied the cell
transform in the wrong direction, so this hover's goal was displaced by
`(112 mm, 0, −21.16 mm)` in base_link. The reported epsilon (bus-FK vs the
planned goal) remains valid servo repeatability; the hover did not validate the
cell mapping. See `../20261201_pick_place/README.md`.

# Transport hover repeatability (10 trials) — 2026-12-01

> **Status: 10/10 hovers COMPLETED; ε and η-repeat measured.** This is a
> repeatability run, not a grasp or a full transport. No gripper command was
> sent (the PiPER system path has none).

## Authorization and environment

| Field | Value |
|---|---|
| Operator | jericho, on site, per-session authorization for the 10 hovers |
| Session (UTC) | 2026-12-01 ~02:20–02:24 |
| Cell cleared | yes (camera frame checked; operator outside the hover path) |
| Deployed tree | `/home/ckw/jcheng-system` (source snapshot `4018356` + the inline lease hotfix; repo main `f4c02ac` has the formal fix) |
| Gateway | source-run `piper_gateway_node` PID 17379, started 10:21:47 local, loopback 8768, `DISARMED` at end |
| Contract / profile hash | `0.5.0` / `sha256:d2185f40…` / `sha256:65bc9254…` |
| State | `truth=measured`, `fresh=true` |
| Cell registry | `cell_piper_x_20261130` (`cell -> base_link`: Partially verified) |
| Tool | `tcp_left` 150 mm (Unverified: jaw axis unmeasured) |
| Camera | Gemini 335L, `/dev/video6`, 640x480 MJPG |

## Protocol

1. Board (11x8 / 17 mm) static on the table; each trial re-captured 15 frames
   with `jcheng-perception/scripts/cell_target.py` (staged at
   `/tmp/cell_target_run`).
2. Goal = captured centre + 5 cm along the board normal + a per-trial cell-frame
   offset: `(±1, 0)`, `(0, ±1)`, `(±0.7, ±0.7)`, `(±0.4, 0)` cm.
3. `plan_transport` (8 steps, 0.06 rad/s) -> gateway validate -> execute ->
   post-state bus-FK TCP error (ε). The script is `repeat_hover.py` here.

## Results (10/10 COMPLETED, all `bus_verified`)

| Trial | Offset (cm) | ε (mm) |
|---|---|---|
| 1 | (+1.0, 0) | 0.244 |
| 2 | (−1.0, 0) | 0.476 |
| 3 | (0, +1.0) | 0.241 |
| 4 | (0, −1.0) | 0.404 |
| 5 | (+0.7, +0.7) | 0.231 |
| 6 | (−0.7, −0.7) | 0.504 |
| 7 | (+0.7, −0.7) | 0.432 |
| 8 | (−0.7, +0.7) | 0.842 |
| 9 | (+0.4, 0) | 0.345 |
| 10 | (−0.4, 0) | 0.268 |

| Metric | Value |
|---|---|
| ε (bus-FK TCP vs commanded goal) | mean **0.399 mm**, std 0.186, p95 **0.690**, max **0.842** |
| η repeat (10 captured centres) | 3D RMS **0.020 mm**, p95 0.033, max 0.034; axis std 0.011 / 0.004 / 0.018 mm |
| Within-capture spread p95 | mean 0.091 mm, max 0.116 mm; capture RMS 0.181/0.184 px |
| Plan residual | mean 0.008 mm, max 0.012 mm |
| Duration | mean 1.00 s, max 1.70 s |
| ε + η repeat, p95 | **0.72 mm** (v0 threshold 20–30 mm) |

## What η is and is not

`eta_repeat` is the **static-board camera repeatability** (sensor + PnP noise
floor). It is not the absolute object-localization error: that is bounded by
the cell chain (`cell -> top` plane 0.29 mm; `cell -> base` design-datum replay
10.6 mm max, Partially verified). For an Eq. 12 handoff budget use ε plus the
chain-bounded η, not the 0.02 mm repeatability alone. A real object detector
will add its own η.

## Why the grasp was not executed

The system path cannot close the PiPER gripper, and the board is not a grasp
target:

- `jcheng_vendor/piper_control.py` states the gripper (`0x159`) is deliberately
  absent and motor 7 is never enabled; the PiPER profile has **no gripper**, so
  the gateway cannot issue a `GRIPPER` command. The vendor capture stack
  (`piper_web`) can close the gripper, but it is a separate CAN writer and not
  the system motion origin.
- The board is **9 mm thick**, below the gripper's **25.4 mm** minimum closed
  gap (`open 126.53 mm`); it cannot be grasped even with a working gripper.
- A real grasp needs: a system gripper profile + executor path (safety review),
  the jaw-axis/effort measurement (the 150 mm tool is Unverified), a graspable
  object >25.4 mm thick with a measured pose, and a supervised
  approach/close/lift plan with the stop path.

## Gaps

- Ten small hovers around one static board; no object detection, no grasp, no
  handoff.
- The absolute η is chain-bounded (10.6 mm `cell -> base` design replay).
- The deployed tree predates repo main's formal lease fix; it carries the
  inline hotfix (the batch used it).

## Correction (2026-12-01, after the pick-and-place trial)

`plan_transport` applied the cell transform in the wrong direction
(`T_cell_base @ p_cell` instead of `inv(T_cell_base) @ p_cell`). Every goal in
`results.json` is therefore displaced by `(112 mm, 0, −21.16 mm)` in base_link
(2 x the cell-to-base translation). The arm flew the planned path, so:

- **epsilon (bus-FK vs planned goal) is still a valid servo repeatability
  measurement** (0.399 mm mean over the ten trials);
- **the ten hovers were ~112 mm behind and ~21 mm above the intended points**,
  so this batch does **not** validate the cell mapping or the target η.
  The first pick-and-place trial (`../20261201_pick_place/`) is the first
  end-to-end cell -> base -> arm check (box seated in the frame within a few
  millimetres by image).
- The fix and its regression assertion are in
  `jcheng_system_core/transport.py` / `tests/test_transport.py`.

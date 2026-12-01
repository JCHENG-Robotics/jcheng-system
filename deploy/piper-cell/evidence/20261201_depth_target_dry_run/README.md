# Depth target -> transport MVE dry-run — 2026-12-01

> **Status: Verified (plan generation and target gating only).** The MVE
> consumed a `depth_target.py` payload with `--target-source depth`, passed
> the fail-closed footprint gate, read the real gateway state and produced the
> complete seven-segment pick/place plan. It sent **no** `/v1/motion/*`
> command. A real `transport_mve.py` validate was also attempted: the gateway
> planned the hover and then **refused** the command with
> `SAFETY_STOP_LATCHED` (the arm is in teach mode), which is the correct
> fail-closed response. No arm motion occurred in this session.

## 1. Environment

| Item | Value |
|---|---|
| Client host | operator laptop, checked out `jcheng-system` branch `feat/depth-target-mve-20261201` |
| Robot host | AGX Orin, `ckw@192.168.5.31`; gateway on `127.0.0.1:8768` reached through an SSH tunnel |
| Gateway | `piper_gateway_node`, PID 318591, source-run from `/home/ckw/jcheng-system` |
| Contract / profile hash | `0.5.0` / `sha256:d2185f40…` / `sha256:58d81c1c…` |
| State | `truth=measured`, `fresh=true`; joints `[-1.91, 66.07, -63.30, 56.00, 4.40, 0.34]` deg |
| Safety state | `STOP_LATCHED` (PiPER `ctrl_mode=0x02` teach mode); no reset or teach clear was attempted |
| Cell registry | `jcheng-perception/config/cell_piper_x.yaml` (`cell_piper_x_20261130`) |

The tunnel only forwards the loopback gateway port; the MVE ran on the
laptop against the real gateway and the real bus-measured state.

## 2. Target

The 128 x 86 mm reagent tray was **not in the cell** at 09:39Z (the scene
held the translucent lidded box and the calibration board). The depth target
below is the available object; it exercises the same payload, gate and
planner path. The tray was placed later; §2's follow-up records that its
depth payload is rejected and the colour target plans the same chain.

`depth_target_box_1201.json` (from the 2026-12-01 top-camera capture):

| Field | Value |
|---|---|
| `center_m` | `(0.2787, 0.2225, 0.0366)` m |
| `yaw_deg` / `yaw_source` | 10.04 / `side_wall` |
| `dimensions_m` | 110.7 x 72.7 mm (visible lid) |
| `height_m` | 36.6 mm |
| `fill` / `boundary_rms_mm` | 0.89 / 17.0 |
| `wall_span_mm` / `wall_rms_mm` | 113.2 / 1.2 |

No colour seed, no 128 x 86 size prior and no recorded tray pose was used.

The fail-closed gate accepts this payload and rejects the opaque board
(`depth_target_board_1201.json`: 251 x 201 mm, boundary RMS 45.2 mm) with
`depth target boundary RMS 45.2 mm exceeds the 25.0 mm gate` before any
gateway call (`reject_board.log`).

### Tray follow-up (10:14 UTC)

The 128 x 86 mm reagent tray was placed after the box dry-run. Its top is
**transparent in the depth band**: the tray-ROI payload
(`tray_depth_target_1201.json`) returns the internal compartment grid
(54.5 x 38.6 mm at 17.7 mm, `yaw_source=top_edge`), and the same gate rejects
it with
`depth target size 0.054 x 0.039 m is outside [0.050, 0.300]` before any
gateway call (`reject_tray_depth.log`). The tray is not a depth target; the
perception evidence is `evidence/depth_tray_20261201/` (PR #38).

The tray's colour known-rectangle target (`tray_colour_target_1201.json`:
centre `(0.3482, -0.0052)` m, yaw `2.05 deg`, edge RMS 0.66 mm) plans the
same seven segments through the colour path
(`grasp_run_tray_colour_dry_run.*`, 52.7 s), no motion. That is the colour
fallback, not a depth result.

## 3. Seven-segment dry-run

```bash
python3 deploy/piper-cell/grasp_mve.py --stage run --dry-run \
  --gateway http://127.0.0.1:8768 --token-file /tmp/p2-token \
  --cell .../jcheng-perception/config/cell_piper_x.yaml \
  --box-target depth_target_box_1201.json --target-source depth \
  --report grasp_run_depth_dry_run.json
```

Start joints `[-1.91, 66.07, -63.30, 56.00, 4.40, 0.34]` deg. No command was
sent (`--dry-run` plans from the measured state only).

| Segment | Goal base (m) | Duration (s) | Points | Max IK error (mm) |
|---|---|---:|---:|---:|
| pre-position | `(0.3347, 0.2225, 0.0894)` | 7.54 | 11 | 0.004 |
| descend | `(0.3347, 0.2225, -0.0036)` | 7.69 | 9 | 0.226 |
| lift | `(0.3347, 0.2225, 0.0894)` | 6.14 | 7 | 0.395 |
| place hover | `(0.2620, 0.0145, 0.0894)` | 10.05 | 11 | 0.002 |
| pre-insert | `(0.2620, 0.0145, 0.0084)` | 10.48 | 7 | 0.371 |
| seat | `(0.2620, 0.0145, -0.0036)` | 3.25 | 6 | 0.012 |
| retreat | `(0.2620, 0.0145, 0.0894)` | 7.27 | 6 | 0.492 |

Total planned motion **52.4 s**; planning **0.20 s**. The place target is the
CLI default (the registered frame pose); it was not re-measured.

## 4. Real gateway validate (fail-closed)

```bash
python3 deploy/piper-cell/transport_mve.py --target depth_target_box_1201.json \
  --target-source depth --cell .../cell_piper_x.yaml \
  --gateway http://127.0.0.1:8768 --token-file /tmp/p2-token
```

The depth target parsed and the transport plan was generated (9 points,
8.49 s, max IK error 0.014 mm). The gateway then returned
`validate: approved=False SAFETY_STOP_LATCHED` with `violations: ['safety stop
is latched']`; the lease was released and no execute was attempted. Clearing
teach mode / resetting the latch needs a supervised operator session and was
deliberately not done here.

## 5. Limitations

- The depth-target dry-run uses the lidded box. The 128 x 86 mm tray's own
  depth measurement failed (translucent top, internal grid only); the gate
  rejects it and the colour target is the fallback.
- The visible top face is 110.7 x 72.7 mm (the lid), smaller than the box's
  outer 114 x 75 mm; the gate uses the measured footprint, not a size prior.
- `--grasp-z 0.007` and the place pose remain operator defaults. This is a
  plan check, not a grasp attempt or an accuracy claim.
- The real gateway validate is refused while the stop is latched; the depth
  target source itself parsed, passed the gate and planned. An approved
  validate needs a supervised reset/teach clear first.
- No motion command, no arm motion, no CAN frame in this session.

## 6. Files

| File | Content |
|---|---|
| `depth_target_box_1201.json` | depth top-face payload consumed by the MVE |
| `grasp_run_depth_dry_run.json` | seven-segment plan + target metadata + timings |
| `grasp_run_depth_dry_run.log` | CLI output of the dry-run |
| `transport_validate_depth.log` | real gateway validate attempt (refused, stop latched) |
| `depth_target_board_1201.json` | opaque-board payload used for the fail-closed check |
| `reject_board.log` | board rejection (boundary RMS gate) |
| `tray_depth_target_1201.json` | tray-ROI depth payload (internal grid) |
| `reject_tray_depth.log` | tray rejection (footprint size gate) |
| `tray_colour_target_1201.json` | seeded colour tray target (fallback) |
| `grasp_run_tray_colour_dry_run.*` | colour-path seven-segment plan (no motion) |
| `gateway_state.json` / `gateway_contract.json` | measured state and contract at the dry-run |

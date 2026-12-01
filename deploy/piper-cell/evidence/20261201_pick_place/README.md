# Pick-and-place MVE — 2026-12-01

> **Status: PASS (supervised).** One grasp, one transport, one seat into the
> printed frame, one release. The software stop is **not** an e-stop; the
> platform has no e-stop, brake or self-collision model. This is a single
> supervised trial, not a repeatability or accuracy claim.

## Authorization and environment

| Field | Value |
|---|---|
| Operator | jericho, on site, per-session authorization for the full pair |
| Session (UTC) | 2026-12-01 ~05:30–05:43 |
| Cell cleared | yes (camera frame checked; one bystander at the table edge outside the path) |
| Deployed tree | `/home/ckw/jcheng-system` (main snapshot + inline `send_gripper` hotfix) |
| Gateway | `piper_gateway_node`, loopback 8768, source-run after a teach-mode clear |
| Contract / profile hash | `0.5.0` / `sha256:d2185f40…` / `sha256:58d81c1c…` |
| State | `truth=measured`, `fresh=true` |
| Cell registry | `cell_piper_x_20261130` (`cell -> base_link`: Partially verified) |
| Tool | `tcp_left` 150 mm (Unverified: jaw axis measured at the touch pose only) |
| Top camera | Gemini 335L, `/dev/video6`, 640x480 MJPG |

The arm started in **teach mode** (`ctrl_mode=0x02`, safety `STOP_LATCHED` from
the hand-guided frame touch). Teach mode was cleared with one bare `0x151`
(`ctrl_mode=CAN`, `speed_pct=10`) with the gateway stopped, then the gateway
was restarted with the previous process environment.

## Objects

- **Box**: white translucent compartment tray, operator dimensions 128 x 86 mm,
  height ~17 mm. Top face measured by the top camera at cell
  `(0.2094, 0.1288)` m, yaw `~1.5 deg`, top z `~0.017` m. The gripper stalled
  at a jaw travel of 58.1 mm, i.e. a gap of ~84.5 mm (gap = 25.4 mm +
  travel * 101.13/99.5), so the physical width is ~84.5–86 mm or the walls
  flex under 1 N.m.
- **Frame**: printed black frame with a 128 x 86 mm inner pocket, rim top
  z = 4.8 mm. Inner centre from the 2026-12-01 four-corner touch fit:
  cell `(0.2060, 0.0145)` m, yaw `0.63 deg` (corner-3 residual ~7 mm along the
  long side; the short (86 mm) side is consistent to 0.6 mm).

The box pose is **operator-supplied** from the top-camera measurement; the MVE
does not run a closed-loop visual correction.

## Sequence (gateway validate -> execute, all `COMPLETED`)

Commands were built by `deploy/piper-cell/grasp_mve.py` (JOINT_STEP /
JOINT_TRAJECTORY / GRIPPER); the gateway validated and executed every one.

| Step | Goal (cell, m) | Result |
|---|---|---|
| envelope recovery (`j2=2, j3=-2 deg` step) | — | COMPLETED after one retry (see defect 3) |
| jaws open | 0.0995 m | COMPLETED, 0x2A8 feedback 98.0 mm travel |
| pre-position | (0.2094, 0.1288, 0.100) | COMPLETED, max position error 0.21 mm |
| descend (jaws open) | (0.2094, 0.1288, 0.007) | COMPLETED, 0.25 mm |
| **close 1 N.m** | travel 0 | COMPLETED, feedback 58.1 mm travel |
| lift | (0.2094, 0.1288, 0.100) | COMPLETED, 0.44 mm |
| place hover | (0.2060, 0.0145, 0.100) | COMPLETED, 0.26 mm |
| pre-insert | (0.2060, 0.0145, 0.019) | COMPLETED, 0.37 mm |
| rim level | (0.2060, 0.0145, 0.012) | COMPLETED, 0.00 mm |
| **seat** | (0.2060, 0.0145, 0.007) | COMPLETED, 0.00 mm |
| **open** | 0.0995 m | COMPLETED, feedback 99.1 mm travel |
| retreat | (0.2060, 0.0145, 0.100) | COMPLETED, 0.50 mm |

Final state: joints `[3.19, 81.18, -59.11, 73.0, 0.0, 2.54] deg`, safety
`DISARMED` after the operator disarm. The final top-camera frame
(`after_place.png`, overlay in `after_place_overlay.png`) shows the box seated
inside the frame; the imaged box top face matches the projected 128 x 86 mm
frame/box quads within a few pixels (a ~2–3 mm bound, not a metrology value).

## Defects found and fixed in this trial

1. **Cell-to-base inversion in `plan_transport` (fixed).** The goal was
   computed as `T_cell_base @ p_cell` instead of `inv(T_cell_base) @ p_cell`,
   so every transport goal was displaced by 2 x (56 mm, 0, −10.58 mm) =
   (112 mm, 0, −21.16 mm). The 2026-12-01 hover evidence measured epsilon
   against the *planned* goal, so those numbers are valid servo repeatability
   but they do **not** validate the cell mapping. Fixed in
   `jcheng_system_core/transport.py` with a regression assertion; this
   pick-and-place is the first end-to-end check of the cell -> base -> arm
   mapping.
2. **HTTP client timeout vs motion duration (fixed in the tool).** The default
   `GatewayClient` timeout is 10 s; a 27 s trajectory timed out, the tool's
   `finally` released the lease while the arm was still moving, and the
   lease-loss stop hook held the arm mid-path (`STOP_LATCHED`, "lease is not
   active"). The hold-at-measured path worked: the arm held exactly
   (0.0 deg drift over 2 s) with no sag. The tool now uses a 180 s timeout.
3. **j5 startup tracking.** A trajectory that ramps the wrist at ~5.5 deg/s
   trips the executor's 0.5 deg per-tick deviation check on the first ticks
   (the wrist servo lags ~0.1 s at motion start). A 10 deg wrist move at
   3.3 deg/s tracks cleanly; the pre-position was slowed to 0.055 rad/s
   (~3.1 deg/s on the fastest joint). The first envelope step also returned
   UNKNOWN (start 1.09 deg outside) and needed one retry after the arm had
   been pulled into the envelope.
4. **Safety step start-distance.** A single-joint `JOINT_STEP` is limited to
   `start_state_max_distance_rad = 0.08 rad` (4.58 deg); a 10 deg wrist move
   must be sent as a two-point `JOINT_TRAJECTORY`.

## Limitations

- One trial, one object, one placement; no repeatability, no force or slip
  measurement, no e-stop.
- The seat clearance was not measured sub-millimetre; the image overlay bounds
  the box-to-frame offset to a few millimetres. The box width (~84.5–86 mm)
  versus the touched pocket (86 mm nominal) leaves little margin.
- The box pose, the frame pose and the detection residual are all
  `Partially verified`; the jaw axis was inferred from the URDF mount
  (flange +x) and matched the touch pose (+/- 1 deg), not measured directly.
- The top-camera box detection in this session is a scratch prototype; the
  reusable perception-side detector and its tests are the next deliverable.

# Cell-frame TCP control probe — 2026-12-01 (supervised)

> **Status: In progress — one supervised session.** The documented stop-path
> check and the joint-level tracking are **Verified**. The tool-length /
> table-z bound is **Partially verified** (~2 mm); the absolute TCP xy is
> **Inconclusive** (a ~10 mm bound) because the physical gripper is a
> splaying two-finger mechanism and the top-camera fingertip silhouette is
> not a TCP gauge. One grid pose and one touch point; no repeatability,
> accuracy, force or stop-latency claim. The software stop is not an e-stop.

## 1. Authorization and environment

| Field | Value |
|---|---|
| Operator | jericho, on site, per-session authorization (teach clear, recover, grid, touch-off) |
| Session (UTC) | 2026-12-01 ~11:10–11:31 |
| Cell | tray and printed frame left in place (operator choice); the probe region was the clear table right of the frame |
| Host | AGX Orin, `ckw@192.168.5.31`; gateway source-run at `127.0.0.1:8768` |
| Gateway | `piper_gateway_node` PID 627636, restarted from the previous process environment after the teach clear |
| Contract / profile | `0.5.0` / `sha256:d2185f40…` / `sha256:58d81c1c…` |
| Cell registry | `cell_piper_x_20261130` (`cell -> base_link`: Partially verified) |
| Tool | `tcp_left` 150 mm (Unverified) |
| Top camera | Gemini 335L serial `CP2C8630023G`, 640x480 colour through the Orbbec SDK |
| Probe script | `tcp_probe.py` (this directory; it never opens the CAN bus) |

Camera note: with the wrist Gemini 305 also plugged, the top 335L colour node
is no longer `/dev/video6`; the 335L enumerates as `/dev/video8..11` and its
colour stream is raw BA81 on `/dev/video10`, which plain `cv2.VideoCapture`
does not demosaic. Capture by serial through the Orbbec SDK instead.

## 2. Sequence (UTC)

1. **Teach clear (11:10).** Gateway stopped; one `0x150 drag_teach=0` and one
   `0x151` (`ctrl_mode=CAN`, `speed_pct=10`) on `can_follower1`; `0x2A1` then
   read `ctrl_mode=0x01`, `teach_status=0`. Gateway restarted with the
   previous process environment (`DISARMED`, `truth=measured`, `fresh=true`).
2. **Stop-path check (11:17).** `joint1 +1.0 deg` over 2.0 s, `POST
   /v1/motion/stop` at 0.8 s: **PASS** — j1 moved +0.353 deg, other joints
   0.0 deg, hold drift 0.0 deg over 0.6 s; outcome `ABORTED` /
   `SAFETY_STOP_LATCHED` (`stop_result.json`).
3. **Recover.** `j2=+2, j3=-2 deg` over 8 s returned `UNKNOWN` (joint
   deviation 1.17 deg > 0.5 deg) and latched, the same behaviour as the tray
   retry. `j2=+0.5, j3=-0.8 deg` over 8 s COMPLETED; jaws opened to a
   feedback travel of 99.2 mm.
4. **Grid pose 1** `(0.260, -0.170, 0.100)` m, tool down, jaw axis on cell
   -y. The first attempt at 0.10 rad/s returned `UNKNOWN` (deviation during
   the 17.4 s orientation change); at 0.07 rad/s it COMPLETED (22.3 s) with
   bus-FK error **0.206 mm** and final joints
   `[-28.283, 100.382, -81.343, 75.901, 0.0, -28.222]` deg
   (`grid_pose1.json`, `grid_pose1.png`).
5. **Jaw geometry check (11:22).** With the arm parked at the grid pose the
   jaws were closed (feedback 0.2 mm) and reopened (99.2 mm), one capture
   each. The two fingers swing inward/outward about a pivot: this is a
   **splaying** two-finger mechanism, not a parallel slide
   (`jaws_open_before.png`, `jaws_closed.png`, `jaws_open_after.png`).
6. **Touch-off at `(0.300, -0.120)` m (11:25–11:28).** From z=0.062 down in
   23 steps of 1.5–5 mm at 0.02–0.03 rad/s (`touch_descent.json`). Every
   step COMPLETED; at FK TCP z=0.0017 m the lowest gripper point was still
   about 2 mm above the table (no deviation trip). The arm was then
   retracted to z=0.099 and disarmed (`touch_near_contact.json`,
   `touch_near_contact.png`).
   A first touch point at `(0.300, -0.020)` was abandoned: the +y fingertip
   window overlapped the printed frame's rim, whose pixel does not move with
   the arm (`touch_point_030_-002.json`).

## 3. Results

| Item | Result | Evidence |
|---|---|---|
| Stop-path hold | **PASS** (j1 +0.353 deg, hold drift 0.0 deg) | `stop_result.json` |
| Joint tracking at the grid pose | bus-FK ε **0.206 mm** | `grid_pose1.json` |
| Tool-length / table-z bound | lowest gripper point within ~2 mm of the registered TCP plane at the touch point | `touch_descent.json` |
| Physical gripper geometry | splaying fingers (open/close sweeps ~100 mm at the tips) | `jaws_*.png` |
| Absolute TCP xy at the touch point | FK `(0.306, -0.122)` m; camera tip reading `(0.322, -0.108)` m, i.e. a ~10 mm bound with the silhouette bias, **Inconclusive** at mm level | `touch_near_contact.json` |

`touch_near_contact.png` is the raw near-contact frame; the recorded tip
pixels are in `touch_near_contact.json` (the left blob may be the gripper
body corner rather than a fingertip; the right blob is a fingertip).

## 4. Findings and defects

1. **The physical gripper splays.** The open/close captures show the fingers
   swinging about a pivot. The parallel-jaw gap model
   (`25.4 + travel * 101.13 / 99.5`) and the flat, parallel-finger drawing
   are not verified at full open.
2. **The top-camera fingertip silhouette is not a TCP gauge.** The detected
   bottom edge carries the finger front-edge bias and a splay ambiguity; the
   two detected points can be different structures (finger tip vs body
   corner). A gripper-mounted fiducial or a touch gauge is needed for
   mm-level absolute xy.
3. **Recover limit.** The `(j2=+2, j3=-2 deg, 8 s)` step trips the 0.5 deg
   deviation guard (1.17 deg) as it did on 2026-12-01 in the tray retry; the
   `(0.5, -0.8)` step is the working value.
4. **Deviation guard vs velocity.** A large orientation change at 0.10 rad/s
   trips the guard; 0.07 rad/s completed the same move.
5. **Camera node mapping.** With both Orbbec cameras attached the 335L colour
   node moved and its stream is raw BA81; the SDK-by-serial path is the
   working capture path.

## 5. What this does not establish

- No repeatability across poses, no force/slip, no stop-latency, no DDS
  runtime evidence.
- No claim about where the 2026-12-01 tray place error came from. The
  open-loop place frame pose (CLI default) and the tray yaw at release are
  still the leading candidates; the arm tracked its commands to 0.2 mm in
  this session.
- The `tcp_left` tool offset stays **Unverified**: the touch-off bounds the
  vertical chain only.

## 6. Files

| File | Content |
|---|---|
| `tcp_probe.py` | Operator-side probe: stop check, grid pose, jaw capture, touch-off step |
| `stop_result.json` | Stop-path check record |
| `grid_pose1.json`, `grid_pose1.png` | Grid pose 1 (0.07 rad/s) result and frame |
| `grid_pose1_010rads_unknown.json` | The 0.10 rad/s attempt that tripped the deviation guard |
| `jaws_result.json`, `jaws_*.png` | Jaw close/open feedback and three captures |
| `touch_descent.json` | 23 descent steps at `(0.300, -0.120)` |
| `touch_near_contact.json`, `touch_near_contact.png` | Near-contact state and frame |
| `touch_point_030_-002.json` | Abandoned touch point where the frame rim entered the window |

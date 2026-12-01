# Pick/place chain — full-run dry-run on the Orin against the real gateway

> **Status: Verified (plan generation only).** `grasp_mve.py --stage run
> --dry-run` read the real gateway state and produced the complete seven-segment
> plan with a timing report. The MVE sent **no** `/v1/motion/*` command.
> This is not a pick/place execution, repeatability or accuracy result.
>
> The same chain also ran on a **moved tray placement with no operator seed**:
> the perception whole-table search (`box_target.py` without `--expected`)
> produced the target JSON, and the MVE planned all seven segments from it
> (15:12 UTC, below). The tray moved about 85 mm in y during the session.
>
> The session also needed a supervised envelope recovery to obtain a legal
> start pose. That recovery did command real motion (j2 +0.82 deg, j3 -1.0 deg
> over 8 s) and is recorded separately below; it is not part of the dry-run
> claim. The platform has no e-stop, brake or self-collision model.

## Environment

| Field | Value |
|---|---|
| Host | AGX Orin, `ckw@192.168.5.31` |
| Gateway | `piper_gateway_node`, PID 318591, `127.0.0.1:8768`, source-run from `/home/ckw/jcheng-system` |
| Contract | `0.5.0`, hash `sha256:d2185f40…` |
| Profile hash | `sha256:58d81c1c…` |
| State | `truth=measured`, `verification=bus`, `fresh=true` |
| Cell registry | `/tmp/cell_piper_x.yaml`, sha256 `74ec5a7b…` (matches `jcheng-perception/config/cell_piper_x.yaml`) |
| Code under test | `jcheng-system` branch `feat/pick-place-target-main-20261201` (grasp_mve.py sha256 `3b0d1359…`), staged at `~/p1-verify-20261201/jcheng-system` |
| Deployed old copy | `~/jcheng-system/deploy/piper-cell/grasp_mve.py` sha256 `7675f998…` (pre-target-parser; not used) |

The staged tree carries the `CellTarget` parser, the `--report` timing report
and the cell -> base inversion fix. The deployed copy is older and does not
accept `--box-target` or `--report`, so it was deliberately not used.

## Session sequence

All timestamps UTC, 2026-12-01.

1. **First dry-run fails closed (06:46:09).** Measured start
   `j2 = -0.007208 rad (-0.413 deg)`, `j3 = +0.011292 rad (+0.647 deg)`;
   teach mode (`ctrl_mode=0x02`), safety `STOP_LATCHED`. The planner refused
   before any plan:
   `KinematicsError: start: joint2=-0.0072 rad is outside [0.0000, 3.1416]`.
   Report `grasp_run_dry_run.json`. No motion command was sent.
2. **Teach-mode clear (operator-confirmed clear workspace).** The gateway was
   stopped (SIGTERM, exit after ~1.5 s, port 8768 free). One bare `0x151`
   (`ctrl_mode=CAN`, `speed_pct=10`) was sent on `can_follower1` with the
   gateway stopped. Feedback: `ctrl_mode=1 (CAN)`, `arm_status=0`, joints
   unchanged within 0.01 deg. No clamp motion.
3. **Gateway restart (06:52:19).** Restarted with the same token and
   `JCHENG_ROOT`; `/v1/health` `ok` after 3 s, `DISARMED`, no violations.
4. **Recover attempt 1 (06:52:30, 2 s step).** Targets `j2=+0.5 deg`,
   `j3=-0.8 deg`, 2 s. Validate `OK`; execute `UNKNOWN` after 207 ms:
   `joint deviation 0.59 deg exceeds 0.5 deg` (j4 moved while the shoulder was
   nudged). The safety stop latched. Final
   `j2=-0.01 deg`, `j3=+0.18 deg` (still just outside). Report
   `grasp_recover.json`.
5. **Recover attempt 2 (06:53:10, 8 s step).** Reset accepted, armed, targets
   `j2=+0.4 deg`, `j3=-0.6 deg`, 8 s. Execute `COMPLETED` (bus-verified final
   target). Final `j2=+0.41 deg`, `j3=-0.54 deg`. A gripper command at the
   existing closed position completed as a no-op. The system was then
   disarmed (`DISARMED`). Report `grasp_recover2.json`.
6. **Full-chain dry-run (06:53:28, 0.84 s).** Command:

   ```bash
   python3 deploy/piper-cell/grasp_mve.py --stage run --dry-run \
     --cell /tmp/cell_piper_x.yaml \
     --token-file ~/p1-verify-20261201/token \
     --box-target ~/p1-verify-20261201/box_target_live_offset.json \
     --report ~/p1-verify-20261201/grasp_run_dry_run2.json
   ```

   Start joints `[-4.57, 0.41, -0.54, 7.27, 2.26, -3.25] deg`. The target
   parser accepted the live detector JSON (`CellTarget`: centre/transform
   agreement, top-face normal) and resolved
   box `(0.249229, 0.214212)` m, yaw `-4.406 deg`; place `(0.2060, 0.0145)` m,
   yaw `0.63 deg` (CLI default). Exit 0. Report `grasp_run_dry_run2.json`.

## Planned segments

| Segment | Goal base (m) | Duration (s) | Plan time (ms) | Max IK error (mm) |
|---|---|---:|---:|---:|
| pre-position | `(0.3052, 0.2142, 0.0894)` | 17.94 | 124.5 | 0.438 |
| descend | `(0.3052, 0.2142, -0.0036)` | 7.83 | 47.8 | 0.226 |
| lift | `(0.3052, 0.2142, 0.0894)` | 6.28 | 36.0 | 0.399 |
| place hover | `(0.2620, 0.0145, 0.0894)` | 10.74 | 109.5 | 0.002 |
| pre-insert | `(0.2620, 0.0145, 0.0084)` | 10.48 | 35.6 | 0.371 |
| seat | `(0.2620, 0.0145, -0.0036)` | 3.25 | 30.3 | 0.012 |
| retreat | `(0.2620, 0.0145, 0.0894)` | 7.27 | 35.9 | 0.492 |

Total planned motion **63.8 s**; planning **0.42 s**; the dominant term is the
motion, not planning. The box goal base `x = 0.3052` is cell `x = 0.2492` plus
the registered 56 mm cell -> base translation, so the inversion fix is
exercised. The place base `x = 0.2620` matches the 2026-12-01 values.

## Any-placement chain — live search -> dry-run (07:12 UTC)

The tray was moved by the operator during the session: the 14:44 placement was
cell `(0.249229, 0.214212)` m, the 15:06-15:12 placement was about
`(0.2036, 0.1017)` m. The perception CLI's no-seed whole-table search ran on a
paired 640 x 480 frame:

```bash
python3 scripts/box_target.py \
  --image ~/p1-verify-20261201/top_live_search_1201.png --json \
  > ~/p1-verify-20261201/box_target_search_1201.json

python3 deploy/piper-cell/grasp_mve.py --stage run --dry-run \
  --cell /tmp/cell_piper_x.yaml \
  --token-file ~/p1-verify-20261201/token \
  --box-target ~/p1-verify-20261201/box_target_search_1201.json \
  --report ~/p1-verify-20261201/grasp_run_search_dry_run_1201.json
```

Search result (`box_target_search_1201.json`): centre
`(0.203574, 0.101732)` m, yaw `-1.035 deg`, search score `0.465`, edge RMS
`0.501 mm`, edge max `1.158 mm`, reprojection `0.215 px`, inliers `53/52`;
CLI `2.18 s` for the frame. No operator seed and no recorded-pose prior were
used.

| Segment | Goal base (m) | Duration (s) | Plan time (ms) | Max IK error (mm) |
|---|---|---:|---:|---:|
| pre-position | `(0.2596, 0.1017, 0.0894)` | 14.68 | 116.1 | 0.404 |
| descend | `(0.2596, 0.1017, -0.0036)` | 8.85 | 48.2 | 0.262 |
| lift | `(0.2596, 0.1017, 0.0894)` | 7.09 | 36.4 | 0.467 |
| place hover | `(0.2620, 0.0145, 0.0894)` | 5.79 | 59.7 | 0.149 |
| pre-insert | `(0.2620, 0.0145, 0.0084)` | 10.48 | 36.3 | 0.371 |
| seat | `(0.2620, 0.0145, -0.0036)` | 3.25 | 31.3 | 0.012 |
| retreat | `(0.2620, 0.0145, 0.0894)` | 7.27 | 36.5 | 0.492 |

Total planned motion **56.9 s**; planning **0.37 s**; the MVE exit code was 0
and `grasp_run_search_dry_run_1201.json` records the resolved targets. The box
goal base `x = 0.2596` is cell `x = 0.2036` plus the 56 mm cell -> base
translation. The dry-run again sent no motion command; the start pose is the
same recovered, legal pose (`j2=+0.41`, `j3=-0.54 deg`).

One 10-frame live search taken at 15:11 reported a 319 mm spread because the
operator was moving the tray between frames. The paired single-frame run above
is the clean target; multi-frame mode assumes a static tray.

## Findings

- **A dry-run from a teach-session rest pose fails closed.** The real measured
  pose can be outside the planner envelope (`j2 < 0`, `j3 > 0`); the MVE's
  `--dry-run` has no recover simulation, so it refuses. That is correct
  fail-closed behaviour, but a dry-run after hand-guiding needs a legal start
  pose (recover or hand reposition).
- **The 2 s recover step tripped the 0.5 deg/tick tracking tolerance on j4**
  (0.59 deg, 207 ms): the wrist drifted while the shoulder was nudged. The 8 s
  step completed. Size and rate-limit envelope recovery for the wrist lag; this
  is the same failure class as defect 3 in `../20261201_pick_place/README.md`.
- **The target handoff works end to end, including a moved placement.** The
  live detector JSONs passed `CellTarget` validation and the MVE derived the
  yaw from the transform: the 14:44 target `(0.249229, 0.214212)` and the
  15:12 no-seed search target `(0.203574, 0.101732)` both produced the seven
  segments. The chain is not tied to the recorded pick pose.
- **No motion was commanded by either dry-run.** The only motion in the session
  was the supervised recover and the no-op gripper command.

## Limitations

- The dry-run plans only: no `/v1/motion/validate`, no `/v1/motion/execute`, no
  validate/execute timings for the pick/place segments.
- The box targets are the perception detector's poses (`(0.249229, 0.214212)`
  from the offset-seed run and `(0.203574, 0.101732)` from the no-seed search).
  Both are `Partially verified`: the cell -> camera transform is
  `Partially verified` and no independent metrology was measured. The place
  target is still the operator-supplied 2026-12-01 frame pose.
- The start pose is close to the j2/j3 envelope limits (+0.41 / -0.54 deg).
  The plan is feasible from it, but repeatability at that boundary is not
  measured.
- A multi-frame live search assumes a static tray; one 10-frame run taken while
  the tray was being moved reported a 319 mm spread. Use `--frames 1` for a
  one-shot target.
- One session, two placements; both are plan-only. The gateway was left running
  and `DISARMED`; the follower is in CAN hold (not teach mode) at the recovered
  pose.

## Files

| File | Content |
|---|---|
| `grasp_run_dry_run.json` | First dry-run: fail-closed at `j2=-0.413 deg` |
| `grasp_run_dry_run.log` | First dry-run log/traceback |
| `grasp_recover.json` | Recover attempt 1: 2 s step, UNKNOWN / stop latched |
| `grasp_recover.log` | Attempt 1 log |
| `grasp_recover2.json` | Recover attempt 2: 8 s step, COMPLETED |
| `grasp_recover2.log` | Attempt 2 log |
| `grasp_run_dry_run2.json` | Full-chain dry-run report (seven plan timings) |
| `grasp_run_dry_run2.log` | Full-chain dry-run log |
| `box_target_search_1201.json` | No-seed search target (15:12 placement) |
| `grasp_run_search_dry_run_1201.json` | Any-placement dry-run report (seven plan timings) |
| `grasp_run_search_dry_run_1201.log` | Any-placement dry-run log |
| `gateway_contract.json` | `/v1/contract` before recovery |
| `gateway_state.json` | `/v1/state` before recovery (`j2=-0.412 deg`) |
| `gateway_restart.log` | Gateway restart log (source-run, DISARMED) |

The live target JSON and frame are in
`jcheng-perception/evidence/box_detector_20261201_live/`.

## Next

1. Repeat the no-seed search -> dry-run over at least five placements and
   measure one placement independently (touch points) before treating the
   target poses as hardware-verified.
2. Re-run `--stage run --dry-run` from a normal, cell-cleared rest pose and
   compare the plan timings (this run started near the envelope boundary).
3. Only after a separate, explicit per-session operator authorization, run
   `--stage run --execute --report …` and record the actual
   validate/execute timings and bus result.
4. Do not treat this dry-run as pick/place accuracy or repeatability evidence.

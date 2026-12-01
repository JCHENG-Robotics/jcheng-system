# Pick/place chain — offline orchestration check, 2026-12-01

> **Status: offline only. Fake gateway, no camera, no CAN, no motion.** This
> bundle proves the data handoff from the perception target JSON through the
> MVE target parser and Cartesian planner to a complete seven-segment plan and
> a timing report. It is **not** a hardware result and does not claim that the
> chain ran on the arm.

## What ran

- Start state: the post-place measured pose from the 2026-12-01 supervised
  trial, fed to the in-process `PiperStack`/`FakePiperBridge`.
- Target: `jcheng-perception/evidence/box_detector_20261201/results.json`
  (cell `(0.20990, 0.12881)`, yaw `1.480 deg`), read through
  `grasp_mve.py --box-target`.
- Place target: the 2026-12-01 frame pose `(0.2060, 0.0145)` m, yaw
  `0.63 deg`.
- Command: `grasp_mve.py --stage run --dry-run --cell
  tests/fixtures/piper_cell.yaml --box-target ... --place-target ...`
  through the in-process gateway. `--dry-run` sends no `/v1/motion/*` command.
- The MVE's `--report` wrote `report.json`.

## Planned segments

The plan starts at joints `[3.19, 81.18, -59.11, 73.0, 0.0, 2.54] deg` and
uses the measured cell registry, the 150 mm TCP and the local workspace/table
guard:

| Segment | Goal base (m) | Duration (s) | Plan time (ms) | Max IK position error (mm) |
|---|---|---:|---:|---:|
| pre-position | `(0.2659, 0.1288, 0.0894)` | 3.96 | 30.0 | 0.261 |
| descend | `(0.2659, 0.1288, -0.0036)` | 8.64 | 24.4 | 0.250 |
| lift | `(0.2659, 0.1288, 0.0894)` | 6.92 | 17.9 | 0.445 |
| place hover | `(0.2620, 0.0145, 0.0894)` | 6.59 | 29.2 | 0.260 |
| pre-insert | `(0.2620, 0.0145, 0.0084)` | 10.48 | 18.2 | 0.371 |
| seat | `(0.2620, 0.0145, -0.0036)` | 3.25 | 14.8 | 0.012 |
| retreat | `(0.2620, 0.0145, 0.0894)` | 7.27 | 17.8 | 0.492 |

The seven plan calls take about **0.17 s total** on the dev host. The planned
motion time is about **47 s**; that is the dominant term, not planning.

`report.json` carries the resolved targets and every plan timing. The
`validate`/`execute` timing fields exist in the tool but are absent here
because `--dry-run` sends no command; they are populated on the next gateway
session.

## Reproduction

The same path is a test:

```bash
python3 -m pytest -q \
  tests/test_grasp_mve.py::test_offline_run_dry_run_plans_the_full_chain
```

The test builds the fake stack, writes equivalent box/place target JSONs,
runs `--stage run --dry-run` and asserts the seven plan entries. It is the
regression guard for the target parser, the cell -> base rotation and the
stage order.

## Limitations

- Fake bridge only: no `/v1/motion/validate`, no `/v1/motion/execute`, no CAN
  frame, no bus feedback.
- The start pose is a recorded pose replayed into the fake bridge, not a live
  measured state.
- The cell fixture is the repository test fixture; the real measured registry
  is in `jcheng-perception/config/cell_piper_x.yaml` and is what the Orin
  session will load.
- No camera capture and no live detector in this bundle.
- The plan is open-loop; it does not correct the box or frame pose.

## Next

1. Run the same `--stage run --dry-run` on the Orin against the real gateway
   (still no motion) and record the real measured state and `/v1/contract`.
2. Only after a separate, explicit operator authorization, run the supervised
   `--stage run --execute --report ...` and record the actual
   validate/execute timings and the bus result.

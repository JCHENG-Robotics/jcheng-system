# Pick lift gate on the gripper close travel — 2026-12-01

> **Status: offline fix + tests; the gate has not run on hardware.** The
> 2026-12-01 retry that motivated it is a failed grasp, not a gate test. The
> lift-abort stop/hold path remains a platform limitation; this record does
> not claim a physical stop or an e-stop.

## 1. Incident

Two picks on 2026-12-01 closed outside the good grasp band and were lifted
anyway. Both jammed and ended in a safety stop with a large arm sag:

| Attempt | Close feedback | Lift | Arm |
|---|---|---|---|
| first pick (successful trial) | 58.1 mm | COMPLETED | held; place reported seated (no independent seating sensor) |
| tray retry, attempt 1 | 47.1 mm | UNKNOWN | sagged ~98 deg to park |
| tray retry, retry 2 | 54.1 mm | UNKNOWN (deviation 21.88 deg) | sagged from the lift pose to `[-4.6, 3.8, 1.7, -0.8, 0.4, 13.7]` deg |

The retry 2 lift abort measured
`[0.3946, 1.6234, -0.8941, 0.9436, -0.6038, 0.3722]` rad
(`22.6, 93.0, -51.2, 54.1, -34.6, 21.3` deg): j1-j4 were still near the
descend pose and **j5 had back-driven 34.6 deg** against a ~0 deg target.
The tray was on the table; the close at 54.1 mm corresponds to a jaw gap of
about 80.4 mm against the 86 mm outer body, i.e. the fingers were about
2.8 mm inside each outer wall, gripping the top lip/rim rather than the
outer walls.

The top-camera pick target for that attempt was `y = 0.10963 m` from the
seeded edge fit (edge RMS 0.575 mm), while the colour mask gave `y = 0.117 m`
and the close implied a further ~2-3 mm error. The capture was taken with the
gripper parked above the frame near the tray, so a gripper-shadow bias is the
leading hypothesis; it was not measured independently, and the edge RMS does
not expose a systematic bias.

## 2. Root-cause chain

1. **Bad pick target**: a systematic y bias (arm/gripper shadow) put the
   fingers off the 86 mm outer width.
2. **Bad close**: the fingers closed onto the lip/rim (54.1 mm travel).
3. **No close gate**: `stage_pick` lifted on any `COMPLETED` close; the
   executor returns `COMPLETED` with the feedback angle even when the grasp
   is poor.
4. **Lift jam**: the lip grip pulled the tray against the table; the wrist
   j5 back-drove 21.88 deg and tripped the 0.5 deg deviation guard.
5. **Hold limitation**: `piper_executor._unknown` held at the measured pose
   for 3 frames (0.05 s apart) and did not check `ctrl_mode`. The controller
   left CAN (`ctrl_mode=0x02` in the health violations) and the unbraked arm
   sagged. The hold-at-measured is not a fault-mode hold; the vendor quick
   stop is not a hold either.

Steps 1-3 are the trigger and are fixable in the operator-side MVE. Steps 4-5
are the platform consequence; the stop-path check only covers the small-move
stop, not the lift-abort path.

## 3. Fix

`deploy/piper-cell/grasp_mve.py`:

- `_close_travel_mm(result)` parses `feedback angle <mm>` from the executor's
  GRIPPER result. A missing or non-finite value fails closed.
- `_close_travel_ok(travel, min, max)` accepts only an in-band close.
- `stage_pick` now gates the lift:
  - prints the close travel and the band;
  - on a missing or out-of-band close, opens the jaws and retreats to
    `--pre-z` **without lifting**, then returns a stage failure;
  - if the open fails, leaves the arm at the grasp pose for the operator.
- New options: `--close-good-min` (default 57.0 mm) and `--close-good-max`
  (default 59.5 mm). The band is in the executor's 0x2A8 feedback units.
  The good reference is 58.1 mm; 56.6 mm (which lifted but did not seat),
  54.1 mm and 47.1 mm are rejected.
- The report records a `gate` entry with `travel_mm`, `good_min_mm`,
  `good_max_mm` and `accepted`.

## 4. Tests

```bash
python3 -m pytest -q tests/test_grasp_mve.py
```

Result: **11 passed** (2026-12-01, Jazzy host). New coverage:
`test_close_travel_parses_the_gripper_feedback` and
`test_close_travel_gate_is_fail_closed` (band edges, 56.6/54.1/47.1/missing).

## 5. Not performed / not fixed

- No hardware run of the gate. The next supervised pick must confirm that a
  bad close opens and retreats with no lift.
- The pick y measurement is unchanged. The next session should capture the
  pick target with the arm parked away from the tray (no gripper shadow), or
  measure the tray relative to the gripper with the wrist camera, and confirm
  the close returns to the 57.0-59.5 mm band.
- `piper_executor._unknown` still holds for only 3 frames and does not check
  `ctrl_mode`; the controller's mode drop still causes a sag when a jam
  reaches the deviation guard. This is a platform limitation (no brake) and
  is not changed here. Add a 0x2A1 status log around aborts before the next
  hardware attempt.
- No claim that the gate replaces the stop path, the physical E-stop or a
  brake.

## 6. Related

- `deploy/piper-cell/README.md` §10 (pick/place MVE).
- `docs/PIPER-EXECUTOR.md` (stop path and the 2026-11-29 failure).
- `deploy/piper-cell/evidence/20261201_pick_place/` (the 58.1 mm reference
  grasp and place).
- `deploy/piper-cell/evidence/20261201_tray_retry_pick_place/` (47.1 mm and
  the sag).

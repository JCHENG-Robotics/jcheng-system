# Operator-measured cell targets

These files are measured targets, not runtime detector output. They are passed
explicitly to the PiPER-cell MVEs with `--box-target` / `--place-target`; the
MVE's `target_source.py` still validates `center_m`, the rigid transform and the
top-face normal before any gateway command.

| File | Use | Status |
|---|---|---|
| `place_slot_20261201.json` | place slot of the black fixture | Partially verified |

## `place_slot_20261201.json`

Measured from the operator-seated tray on 2026-12-01 with the top Gemini 335L
(serial `CP2C8630023G`) and the registered cell frame:

| Quantity | Value |
|---|---|
| Slot centre (cell) | `(0.19908, 0.00044, 0.0048)` m |
| Slot yaw | `0.973 deg` |
| Pocket | 128 x 86 mm, rim height 4.8 mm |
| Line-fit RMS | 0.53–0.84 mm (near/long/far) |

It is `+6.9 mm x` / `+14.1 mm y` from the old touch-fit CLI default
`(0.2060, 0.0145)` m, yaw `0.63 deg`; do not use that default for this
fixture. The measurement method, the seated image, the fresh empty-fixture
base-moved check and the line fits are in
`jcheng-perception/evidence/slot_target_20261201/` and
`jcheng-perception/docs/SLOT_TARGET.md`.

```bash
python3 deploy/piper-cell/grasp_mve.py --stage place --execute \
  --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT \
  --cell .../cell_piper_x.yaml \
  --place-target deploy/piper-cell/targets/place_slot_20261201.json
```

Status: **Partially verified** — one seated image, one fixture, no
repeatability. The supervised place with this target put the tray on the rim,
not seated; that residual is in the grasp/transport offset, not the slot pose.
Re-measure if the fixture, the top camera or the cell frame moves, and do not
run `--stage pick` / `run` unattended until the close-travel lift gate has
been validated on the hardware (see
`evidence/20261201_close_lift_gate/`).

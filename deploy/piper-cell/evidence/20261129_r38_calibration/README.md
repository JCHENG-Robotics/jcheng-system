# 2026-11-29 — R38 small-range calibration (operator-side)

> Evidence class: operator-side bring-up. **Partial R38 resolution**: the
> small-range command/feedback zero and 1:1 tracking were measured; the joint
> extremes, velocity/acceleration limits and the gripper were not.

## Setup

| Item | Value |
|---|---|
| Host | AGX Orin `192.168.10.101`, user `ckw` |
| Adapter | `piper_adapter` 0.1.0, `ConnectPort(piper_init=False)` |
| Channel | `can_follower1` (left, follower) |
| Authorization | owner confirmed "执行全量标定" in the ZCode session |
| Second writers | `piper_web` / `piper-capture` stopped for the session; gateway inactive |
| Start pose (mdeg) | `j1 5273, j2 0, j3 0, j4 34614, j5 1929, j6 13465` |
| End pose (mdeg) | `j1 5273, j2 0, j3 0, j4 34501, j5 1929, j6 13465` |

Each move was one joint, 2.0°, 1°/s, 10% speed; the other five joints held.
`tx_packets` moved `54860 -> 56380` over eight executed steps (two steps were
repeated); `can_leader1` stayed 125.

## Result

| Joint | Move | Start (mdeg) | Target | Settled | Error |
|---|---|---|---|---|---|
| j2 | +2.0° | -28 | 1972 | 1982 | 0.084° |
| j2 | -2.0° | 1982 | -18 | -11 | 0.018° |
| j3 | -2.0° | 0 | -2000 | -1967 | 0.033° |
| j3 | +2.0° | -1967 | 33 | 14 | 0.003° |
| j4 | -2.0° | 34614 | 32614 | 32564 | 0.062° |
| j4 | +2.0° | 32564 | 34564 | 34501 | 0.063° |

Command and feedback tracked 1:1 on all six joints (j1/j5/j6 were measured in
the earlier 2026-11-29 sequence). j4 ended 0.113° below its start; j2/j3
returned to 0.

## Findings

1. **No vendor-zero offset in this range.** The earlier P2 note inferred an
   offset from a rest pose `j2=-2.397`, `j3=+1.836`. That pose was outside the
   URDF command envelope (`j2 >= 0`, `j3 <= 0`); the firmware clamp moved the
   joints to 0 on the first `JointCtrl`. A shared zero, not a constant offset,
   explains the observation.
2. **The envelope guard worked.** A `j2 -2.0` step was refused because j2 was
   still 0 (target outside `[0,180]`); no frame was sent.
3. **The confirmation token guard worked.** In the first batch the positive
   moves used a token without the `+` sign (`MOVE ... j2 2.0`); all three were
   refused before enable, no frame was sent. The corrected batch used
   `MOVE ... j2 +2.0` and executed. This was a usage error, not a hardware
   fault.
4. **Small-range tracking is good:** settle errors 0.003–0.084°, within the
   0.5° tolerance.

## What R38 still needs

- Joint extremes and the real physical limits (this test stayed within ±2° of
  the current pose).
- Velocity and acceleration limits at speed.
- Gripper direction, stroke and effort (not moved in this session).
- A per-unit calibration record before a supervised hardware pick-and-place.

## Files

`j2_up.jsonl`, `j2_down.jsonl`, `j3_down.jsonl`, `j3_up.jsonl`,
`j4_down.jsonl`, `j4_up.jsonl` are the full tick logs from the corrected
sequence; `summary.json` is the extracted table above.

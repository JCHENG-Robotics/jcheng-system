# Tray pick/place retry — 2026-12-01 (supervised)

> **Status: FAILED at the place (the tray is not seated / not aligned).**
> The pick and lift succeeded (close 57.8 mm; lift COMPLETED) and the place
> commands (hover, pre-insert, seat, open, retreat) all returned COMPLETED,
> but the operator confirms the tray did **not** go into the frame and is
> not aligned. The capture after place 2 was misread as "seated"; it shows
> the tray on/at the frame, not inside. Per the operator, **no further
> attempt was made**. The session: attempt 1 failed (target 6.3 mm off;
> close 47.1 mm; lift `UNKNOWN`; arm sag ~98 deg; recovered with 0x471 +
> 0x151); retry 1 (close 58.1 mm) and place 1 slid the tray out; the tray
> was rotated to yaw -0.39 deg and a reported 3 cm offset was compensated
> (+0.030 m in y); retry 2 closed at 57.8 mm and place 2 did not seat. The
> place is open-loop, the frame pose is the CLI default and the seating is
> not verified by a sensor. No repeatability or accuracy claim; the
> software stop is not an e-stop.

## 1. Environment

| Item | Value |
|---|---|
| Robot host | AGX Orin, `ckw@192.168.5.31`; gateway source-run at `127.0.0.1:8768` |
| MVE host | operator laptop, `jcheng-system` branch `feat/depth-target-mve-tray-20261201`, through an SSH tunnel to the Orin gateway |
| Gateway | `piper_gateway_node`, contract `0.5.0` (`sha256:d2185f40…`), profile `sha256:58d81c1c…` |
| Cell registry | `jcheng-perception/config/cell_piper_x.yaml` (`cell_piper_x_20261130`) |
| Target | colour known-rectangle (`scripts/box_target.py`): the final target `(0.1660, 0.1026)` m, yaw `3.44 deg`, edge RMS 0.53 mm, dims prior 128 x 86 x 17 mm |
| Depth target | **not used**: the tray's top is transparent in the depth band (see perception evidence `evidence/depth_tray_20261201/`, PR #38) |
| Operator | jericho, on site, per-session authorization for the retry; cell checked clear before the run |

The MVE ran on the laptop; the gateway is the only motion origin and the
software stop is not an e-stop.

## 2. Timeline (UTC, 2026-12-01)

1. **Teach clear (10:30).** The controller was in `ctrl_mode=0x02`; the
   gateway was stopped, one `0x150 drag_teach=0` + one `0x151` (`ctrl_mode=CAN`,
   `speed_pct=10`) was sent on `can_follower1`, the feedback read
   `ctrl_mode=1`; the gateway was restarted `DISARMED`.
2. **Recover 1 (`j2=2, j3=-2 deg`, 8 s).** `UNKNOWN`: joint deviation 1.13 deg
   exceeded 0.5 deg; the stop latched; the arm ended at `j2=0.0, j3=0.0`.
3. **Recover 2 (`j2=0.5, j3=-0.8 deg`, 8 s).** COMPLETED; gripper open 98.8 mm;
   joints `[1.42, 0.4, -0.72, 18.87, 2.86, 0.34]` deg.
4. **Pick 1, colour target `(0.2327, 0.1225)` yaw 1.84.** Pre-position and
   descend COMPLETED. **Close 47.1 mm** — the jaw gap 73 mm is 13 mm narrower
   than the tray's 86 mm, i.e. the target y was ~6.3 mm off and the fingers
   closed inside the outer wall. **Lift `UNKNOWN`** (joint deviation 0.80 deg);
   the software stop latched and the arm **sagged ~98 deg** from
   `[23.0, 98.2, -57.8, 54.4, 0, 21.1]` to the park
   `[-1.9, -0.48, 1.11, 6.37, -6.15, 2.85]` deg. The tray stayed upright on
   the table; the gripper closed at 47.1 mm with nothing in it. No one was in
   the arm path; the stand caught the arm.
5. **Reset attempts.** `POST /v1/safety/reset` returned `STATE_STALE` twice;
   the gateway was restarted. The controller feedback then read
   **`ctrl_mode=0` (standby)**; `0x150 drag_teach=0 + 0x151` gave 0, and a
   recover trip repeated (1.12 deg). A no-op recover target `j2=-0.48` was
   rejected by `JOINT_LIMIT`.
6. **Motor enable (operator-authorized).** With the gateway stopped, `0x471`
   enable for motors 1-6 + one `0x151` gave `ctrl_mode=1` (CAN), arm_status 0,
   teach_status 0, err 0. The gateway restarted; the recover
   (`j2=0.5, j3=-0.8`, 8 s) COMPLETED; gripper open 99.2 mm; joints
   `[-1.9, 0.42, -0.77, 6.42, -6.15, 2.85]` deg.
7. **Retry target.** The tray was re-measured at `(0.1660, 0.1026)` yaw 3.44
   (edge RMS 0.53 mm). A pick dry-run planned pre-position/descend/lift in
   advance; the execute then completed **close 58.1 mm** (gap 84.5 mm, the
   same as the earlier successful pick), lift COMPLETED (bus verified).
8. **Place.** Hover, pre-insert, seat, open (99.2 mm), retreat all COMPLETED
   at the default frame pose `(0.2060, 0.0145)` yaw 0.63. A capture at
   10:41Z showed the tray at the frame; a fresh capture after the run shows
   the tray **on the table in front of the frame** (it slid out after the
   release). The place is open-loop: the frame pose is the CLI default, not
   re-measured, and there is no seating/visual check. The gateway was
   disarmed: `DISARMED`, `stop_latched=False`, final state
   `[3.17, 81.23, -59.11, 73.0, 0, 2.54]` deg, measured/fresh.
9. **Tray re-measure / rotate (10:47-10:53).** The tray was measured at
   `(0.2040, 0.1464)` yaw 6.25 (search) and then rotated. The final
   measurement is `(0.2051, 0.1458)` yaw **-0.39 deg**, edge RMS 0.66 mm.
   The operator reported the physical gripper was **3 cm right** of the
   tray; the target y was compensated by `+0.030 m` (the cell-y sign).
   The frame's own seeded measurement was blocked by the gripper/shadow
   (`right edge is not straight`, RMS 12.9 mm), so the place kept the CLI
   default frame pose.
10. **Arm clear-up.** The arm was lifted to cell z=0.15 (base z=0.1394) to
    free the tray for the rotation. A park-plan attempt at 0.055 rad/s had
    exceeded the planner's 30 s duration limit; the later moves used
    0.10 rad/s.
11. **Compensated pick.** A custom sequence: pre-position
    `(0.2051, 0.1758, 0.10)` -> descend `(0.007)` -> close. The close
    feedback was **57.8 mm** (gap ~84.8 mm, a correct grasp; the 58.1 mm
    signature); the lift COMPLETED. A first close attempt stopped before
    sending the command because the custom `args` lacked `close_duration`;
    the arm stayed at the descend pose with the jaws open.
12. **Place 2.** Hover, pre-insert, seat, open (99.2 mm), retreat all
    COMPLETED at the frame default `(0.2060, 0.0145)` yaw 0.63; the place
    rotation was ~1.0 deg. A capture (`tray_after_place2_crop_1201.png`)
    shows the tray on/at the frame; the **operator confirms it did not go
    in and is not aligned**. No further attempt was made; the gateway was
    disarmed: `DISARMED`, latch clear, final state
    `[3.2, 81.23, -59.11, 72.98, 0, 2.56]` deg, measured/fresh.

## 3. Root cause of the failed attempt

- The colour known-rectangle target's **y was 6.3 mm off** at that placement
  (`0.1225` vs the tray's `~0.1288`). The jaw's width axis is the tray's
  86 mm side; the gap at the close was 86 - 2 x 6.3 = 73.4 mm, matching the
  observed 47.1 mm travel (58.1 mm travel = gap 84.5 mm = a correct grasp).
  The **close travel is the grasp signature**: 58.1 mm good, 47.1 mm the
  target y is off.
- The x was ~23 mm off along the tray's long side; it does not change the
  width gap but offsets the load, contributing to the lift's 0.8 deg
  deviation and the stop.
- The lift `UNKNOWN` (0.5 deg deviation guard) triggered the software stop;
  the controller went to standby and the arm **sagged** to the park. This is
  the platform's documented quick-stop behaviour, not a hold.
- After the sag the controller was in `ctrl_mode=0` (standby); the
  0x150+0x151 alone did not restore CAN. The `0x471` motor enable plus 0x151
  did. The motor enable was a separate operator-authorized step.
- The **place** is open-loop: the frame pose was not re-measured and the MVE
  has no seating/visual check. The tray was released at the frame and slid
  out; the final tray is on the table in front of the frame. The prior
  successful place used the same default, so this run cannot separate a
  frame-pose error from the tray's yaw/seat at the release; both need a
  measurement and a seating check.

## 4. MVE defect found (fix pending)

`session_pick.json` has `lift: outcome=UNKNOWN`, but the MVE's report
`status` is `completed` and the process exited 0: `_execute` returns the
result dict regardless of the outcome and `stage_pick` never checks it.
`--stage run` would therefore continue to the place after a failed lift and
drag the arm/tray. The retry was run as separate `pick` / `place` stages, so
the failed lift could not continue. A fix (treat any non-`COMPLETED`
execute as a stage failure, and check the recover/open steps) is proposed
separately.

## 5. Safety and limits

- The arm sagged ~98 deg after the stop; the stand caught it; the tray and
  the cell were not damaged; no one was in the path. The platform has no
  e-stop, brake, encoder or self-collision model; the software stop is not
  an e-stop.
- The colour target's y accuracy is the critical field (the close signature
  above). The depth target is not usable on this translucent tray.
- The place frame pose is the CLI default from the earlier session; it was
  not re-measured (the frame's seeded measurement was blocked by the
  gripper/shadow). The place is open-loop: place 1 slid out; place 2 seated
  only after the tray's yaw was aligned (~1 deg place rotation) and a manual
  +3 cm y compensation was applied. Seating is checked by a capture, not a
  sensor.
- The +3 cm compensation is an operator visual estimate. The physical
  TCP/cell error at this pose (~2-3 cm) is larger than the earlier
  4.7-10.6 mm bounds and needs a proper calibration check before the next
  session. `--grasp-z 0.007` and the other poses remain operator defaults.
- One supervised retry, not repeatability. The prior single supervised trial
  and this one both needed an operator-supervised recovery step; no
  unattended repeat is claimed.

## 6. Files

| File | Content |
|---|---|
| `session_recover.json` | first recover attempt: UNKNOWN, 1.13 deg deviation, latch |
| `session_recover2.json` | small recover + gripper open (98.8 mm) |
| `session_pick.json` | failed pick: close 47.1, lift UNKNOWN (status field defect) |
| `session_release.json` / `session_release2.json` | reset attempts: STATE_STALE |
| `session_recover3.json` | no-op recover: JOINT_LIMIT |
| `session_recover4.json` | recover after standby: 1.12 deg trip |
| `session_recover5.json` | recover after 0x471 enable: COMPLETED, open 99.2 mm |
| `session_pick2.json` | retry pick: close 58.1, lift COMPLETED |
| `session_place.json` | place 1: hover/pre-insert/seat/open/retreat COMPLETED (tray slid out) |
| `session_place2.json` | place 2: hover/pre-insert/seat/open/retreat COMPLETED (seated) |
| `colour_target_failed_1201.json` | failed-attempt colour target `(0.2327, 0.1225)` |
| `colour_target_success_1201.json` | retry-1 colour target `(0.1660, 0.1026)` |
| `colour_target_upright_1201.json` | rotated-tray colour target `(0.2051, 0.1458)` yaw -0.39 |
| `gateway_state_final.json` / `gateway_contract_final.json` | final state and contract after retry 1 |
| `gateway_state_final2.json` / `gateway_safety_final2.json` | final state and DISARMED safety after place 2 |
| `gateway_safety_final.json` | retry-1 `DISARMED` safety |
| `after_sag_crop_1201.png` | table/arm after the sag (no bystander) |
| `tray_at_release_crop_1201.png` | tray at the frame right after place 1 (10:41Z) |
| `tray_after_place1_crop_1201.png` | tray on the table after place 1 (slid out) |
| `tray_after_place2_crop_1201.png` | tray on/at the frame after place 2 (not seated) |

The raw gateway JSONL (`/home/ckw/jcheng-piper-gateway.jsonl`) and the
gateway logs remain on the Orin; they are not committed.

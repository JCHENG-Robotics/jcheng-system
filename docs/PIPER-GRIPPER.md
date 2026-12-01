# PiPER gripper path (0x159, offline core)

> Status: **offline core implemented (2026-12-01); first supervised open/close
> ran in the 2026-12-01 pick/place trial.** Open reported 98.0/99.1 mm travel
> and close stalled at 58.1 mm travel with a 0x2A8 feedback frame. This is one
> trial: the command/feedback scale is not calibrated, effort is the fixed
> 1.0 N.m profile value, and there is no force or slip measurement. It is not
> a repeatable grasp claim.

## 1. Command path

- Profile `configs/robots/piper_x/profile.yaml`:
  `parallel_prismatic`, unit `m`, travel `0.0..0.0995`, closed `0.0`, open
  `0.0995`, velocity `0.05`, effort `effort_nm: 1.0` (vendor range 0..5 N.m).
  The physical gap is closed **25.4 mm** / open **126.53 mm**.
- `jcheng_vendor/piper_control.py`: `0x159` frame, big-endian
  `>iHBB`: int32 angle (0.001 mm travel, 0..99500), uint16 effort
  (0.001 N.m, 0..5000), uint8 status (0x01 enable), uint8 set_zero.
  Motor 7 is still never enabled through `0x471`; the gripper status byte
  enables it.
- `piper_bridge.py` / `piper_executor.py`: a `GRIPPER` command
  (`profile: gripper`, `gripper.position_rad` in metres, `duration_s`,
  `verify_bus: true`) sends one `0x159` target with the profile effort and then
  verifies the `0x2A8` feedback frame. The result message carries the target
  and the feedback angle.
- The gateway `/v1/motion/execute` accepts the kind through the same arbiter;
  the executor's local kind check now allows `GRIPPER`.

## 2. Lease scope

`HardwareAuthority.scope_for_kind("GRIPPER")` is **`gripper`**: a gripper
command needs a gripper-scope lease, not the arm lease. The
`GatewayClient.acquire_lease(..., scope="gripper")` parameter exists; the
Studio/MVE arm leases do not cover a gripper command.

## 3. Verification limit

The executor verifies that a `0x2A8` gripper frame arrived after the command
and reports its angle; it does **not** yet claim a position match. The command
angle unit (0.001 mm travel) and the feedback field unit/scale must be
calibrated on the real gripper before tightening the tolerance. The 2026-12-01
trial showed the feedback frame arrives and reported a stalled 58.1 mm travel
on the box; it did not establish a scale or a grip-force bound. The first
close should use the **lowest** effort that grips, with no object, cell clear,
and the stop path available.

## 4. Physical grasp envelope (the 86 x 128 mm box)

- The jaw opening is 25.4–126.53 mm, so the 86 x 128 mm box can only be grasped
  across its **86 mm** side; the 128 mm side exceeds the maximum opening by
  1.5 mm. The 128 mm length runs along the fingers.
- The box height is not fixed: a top-down grasp needs the box **top** pose.
  `cell_target.py` detects only the 11x8 chessboard. A reusable known-rectangle
  detector now exists offline in `jcheng-perception`
  (`known_rectangle.py` / `scripts/box_target.py`, 2026-12-01); live camera
  integration and its independent accuracy check remain open.
- The black frame's inner pocket matches 86 x 128 mm; a snug fit needs the
  frame pose in the base frame or a vision-relative place (the cell chain's
  absolute design-datum replay is 10.6 mm; the relative repeatability is
  0.7 mm).

## 5. Tests

`tests/test_piper_control.py` (frame layout/range/allowlist),
`tests/test_piper_executor.py` (gripper close COMPLETED + feedback, out-of-range
rejection, validate), `tests/test_config.py` (profile gripper), plus the full
ROS-free suite and the repo gate.

# Fixed-cell PiPER X deployment profile (P2 read-only + P3 3c gateway)

Status: **P2 read-only verified; P3 3c HTTP gateway verified read-only on the
Orin and used for one 0.02 rad supervised trajectory and one supervised
pick-and-place (2026-12-01, one grasp/place, not a repeatability claim).
Multi-joint repeatability, force/slip, place metrology, stop-latency and the
domain-41 DDS runtime remain unrun.** The
CAN profile brings up the two USB-CAN
channels. The P2 read-only backend sends no CAN frame and joins no DDS. The
P3 3c gateway is a separate, manual-start unit that can command the follower
only after an operator arm + lease; it starts `DISARMED` and is never enabled
at boot. The leader never receives a command frame. The read-only backend is
[`jcheng_vendor.piper_readonly`](../../ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_readonly.py);
the gateway is
[`jcheng_vendor.piper_gateway_node`](../../ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_gateway_node.py).

Platform record: `jcheng-design` checkout, `docs/ecosystem/17-platform-pivot.md`
and ADR-0007 (fixed cell, PiPER X production execution arm, leader read-only).

## 1. Host

| Item | Value |
|---|---|
| Host | AGX Orin, `192.168.10.101` |
| OS | Ubuntu 24.04.5 LTS, kernel `6.8.12-1029-tegra` |
| Image | JetPack 7.2.2 (L4T 39.2.2), flashed to NVMe on 2026-11-28 |
| CAN driver | in-kernel `gs_usb`; no userspace pyusb probe needed |
| ROS | `/opt/ros/jazzy` (host toolchain, not used by this profile) |

## 2. Channels

Both adapters are bytewerk candleLight `1d50:606f`. The udev rule pins the
interface name to the adapter serial, so enumeration order does not matter.

| Arm | Role | Adapter serial | USB path | Interface |
|---|---|---|---|---|
| Right | leader, teach input only | `002900324148570B20343133` | `1-4.4.3` | `can_leader1` |
| Left | follower, motion output | `0042001F4648571220363032` | `1-4.4.4` | `can_follower1` |

Owner confirmation (2026-11-28): the right arm is the teach arm, the left arm
is the follower. Hand-move test: moving the right arm changed only
`can_leader1` joints; `can_follower1` stayed byte-identical.

Observed firmware state at rest on 2026-11-28:

| Channel | `ctrl_mode` (0x2A1 byte 0) | Motion |
|---|---|---|
| `can_leader1` | `0x02` teaching | free to hand-guide |
| `can_follower1` | `0x01` CAN control, `MOVE J` | holds position |

## 3. Install

Copy the two files and enable the oneshot unit:

```bash
sudo install -m 0644 99-piper-can.rules /etc/udev/rules.d/99-piper-can.rules
sudo install -m 0644 piper-can-up.service /etc/systemd/system/piper-can-up.service
sudo udevadm control --reload-rules
sudo systemctl daemon-reload
sudo systemctl enable --now piper-can-up.service
```

If the adapters were already enumerated under the kernel names, re-trigger the
rename (`udevadm trigger --subsystem-match=net --action=add`) or re-plug them.
Do not reload `gs_usb` while another process holds the interfaces.

Verify:

```bash
ip -details -s link show can_leader1
ip -details -s link show can_follower1
```

Expected: `state ERROR-ACTIVE`, `bitrate 1000000`, `sample-point 0.750`.

## 4. Read-only invariants (P2 profile)

- No enable, no torque, no motion command, no parameter write is sent by this
  profile or by `piper_readonly`. The P3 3c gateway below is a separate
  manual-start unit, not part of the CAN profile.
- The dynamic name is pinned by serial, so a swapped cable cannot silently
  turn the leader into the commanded arm.
- The follower is the only arm a motion backend may command. The leader must
  never receive a command frame; `piper_readonly` treats both channels as
  input, and `PiperCanBridge` refuses a channel whose role is not `follower`.
- Passive reading does not move either arm. `tx_packets` on both interfaces
  stays unchanged; see the evidence report.

## 5. Feedback frames

Vendor protocol v2, big-endian (matches `piper_sdk` 0.6.2):

| CAN ID | Content |
|---|---|
| `0x2A1` | status: ctrl_mode, arm_status, mode_feed, teach_status, motion_status, trajectory_num, err_code u16 |
| `0x2A5` / `0x2A6` / `0x2A7` | joint pairs 1-2 / 3-4 / 5-6, two int32, unit 0.001 deg |
| `0x2A8` | gripper angle int32 (0.001 deg), effort int16, status u8 |

The follower channel additionally emits `0x1C0`-`0x1C3` all-zero frames at
about 5 Hz. They originate from the arm itself, not from the host.

## 6. Calibration caveat (R38, partially resolved)

The earlier P2 note inferred a vendor-zero offset from a rest pose
(`j2=-1.891`, `j3=+2.516`). The 2026-11-29 small-range calibration **does not
support a zero offset**: commanding j2/j3/j4 by ±2° tracked 1:1 and returned
to the same zero, with settle errors 0.003–0.084°. The rest pose was outside
the URDF command envelope, so the firmware clamp explains the earlier
reading. Do not use URDF limits as proven physical bounds until the extremes
are measured; the simulation profile stays simulation-only. This is risk R38
in the pivot record.

**2026-11-29, command-side evidence:** the firmware also clamps CAN targets to
the URDF envelope. The follower rested at `j2=-2.397`, `j3=+1.836`; a
`j1 +2 deg` step sent "hold" values for j2/j3, but the firmware pulled them to
0 (2.4/1.8 deg of collateral motion). Any CAN move therefore needs the whole
measured pose inside the envelope (`j2 >= 0`, `j3 <= 0`, 0.25 deg tolerance at
a limit); otherwise reposition by hand with torque off first. The executor
refuses an out-of-envelope pose.

Small-range calibration evidence:
[`evidence/20261129_r38_calibration/`](evidence/20261129_r38_calibration/)
(operator-side first-motion evidence:
`piper_adapter/evidence/20261129_first_motion/` in the operator deploy tree).
Still unmeasured: joint extremes, velocity/acceleration at speed, and the
gripper direction/stroke/effort.

### Offline tool clearance and feedback review

[The review script](../../scripts/piper_offline_review.py) reads saved data
only. It emits sample counts, heights and warnings. It does not acquire a
lease, produce a trajectory or grant permission to move. From the repo root,
provide a measured cell registry with both wrist and TCP transforms, a saved
receive-only JSONL window and one proposed single-axis endpoint in degrees.

```sh
python3 scripts/piper_offline_review.py --cell "$CELL" --samples "$WINDOW" \
  --joint "$JOINT" --end-deg "$END_DEG"
```

- The window starts with a `begin` event and ends with `end`. All rows have
  elapsed seconds and a host TX counter. The intervening `bus` events carry
  six ordered millidegree readings, raw gripper feedback, status, drive flags,
  observed control counters and maximum feedback age. The [fixture
  builder](../../tests/test_piper_offline_review.py) shows the exact fields.
  The screen reports transient motion even when the final pose matches the
  first. It cannot explain changes between disconnected observation windows.
- Optional `--survey` takes JSON with the registry's `cell_id`, frame `cell`,
  units `mm` and an `obstacles` array. Each box requires a unique `name` and
  three-element `lower` and `upper` corners. The names `support` and `cables`
  are tracked for missing coverage. Box overlap indicates a possible hazard.
  Supplied data is unverified. Do not fabricate coordinates for missing objects.
- Optional `--inference` reads a single historical 50 × 7 inference audit
  with one `observation` and one `verified` event. This compares the recorded
  input against the new pose and flags invalid counts. Historical observations
  never qualify for execution.
- The generic [Gemini 305 dimensions](https://www.orbbec.com/gemini-305/)
  and the measured 150 mm tool offset only support a sensitivity check.
  The nominal housing uses the [RGB reference and drawing, pp. 28–29 and
  44](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/8888/Orbbec_Gemini-305-Datasheet.pdf#page=44).
  The larger proxy preserves uncertainty about the installed camera.
  The finger proxy spans the inner jaw radius at full opening and excludes
  exterior material. The table plane extends to infinity. Mesh self-collision,
  fixtures, moving cables, bracket, braking and continuous path clearance
  require additional evaluation. The simulation profile still applies.
  A successful script run only indicates that an analysis was computed.

## 7. P3 3c HTTP gateway (manual start)

`piper-gateway.service` serves `/v1/motion/*` on `127.0.0.1:8768` over the
follower-only PiPER stack. It is **not** part of the read-only CAN profile and
is never enabled at boot.

- Starts `DISARMED`; a motion needs an explicit arm, a lease and an
  `Idempotency-Key`. The PiPER stack handles `JOINT_TRAJECTORY`,
  `JOINT_STEP`, `GRIPPER` and `SERVO` subject to its configured gates.
- Before enabling a single-axis step, the executor compares the fresh bus
  pose against the measurement captured immediately before admission. A shift
  over 0.1° on any joint, a larger displacement or a change over 20% in the
  intended displacement rejects the step. This check covers that admission
  interval only. A later command needs a separate review of the start pose.
- For a single-axis `JOINT_STEP`, the absolute settle tolerance can exceed
  the entire step. The executor also checks that the measured displacement
  matches the requested displacement within 20% and that status and joint
  samples postdate the last target write. A step that rounds to zero at bus
  resolution is rejected before setup.
- For single-axis steps up to 0.5°, the executor additionally requires an
  unclamped start and fresh, unchanged gripper feedback. It checks for
  reversal, overshoot beyond 20%, and drift over 0.1° in any other axis.
  It does not repeat the target during settling. The [fake-bridge
  tests](../../tests/test_piper_step_verification.py) cover ignored targets
  and stale feedback. These checks do not establish physical joint limits,
  collision clearance or hardware stopping performance.
- The token is generated into `/etc/jcheng-piper/gateway.env` (0600). The unit
  runs as `ckw` with `HOME=/home/ckw` (rclpy needs a real log directory); the
  process is on domain 41 but joins no capability/vendor motion graph, and the
  HTTP server is loopback-only.
- The stop holds at the measured pose (`JointCtrl`); the vendor quick stop
  (`0x150=0x01`) is only the feedback-loss fallback. It is not a physical
  e-stop. R38 calibration is still required before a supervised hardware run.
- The installer does **not** start or enable the unit by default.
- **Second-writer warning:** stop the `piper_web` / `piper-capture` tmux
  process before an armed session. It opens the follower channel too; the
  gateway has no way to detect another CAN writer, and the `tx_packets` counter
  is the only tell.

```bash
# build interfaces and the runtime packages (jcheng_vendor runs from source)
source /opt/ros/jazzy/setup.bash
(cd ~/jcheng-interfaces && colcon build --base-paths ros2_ws/src --packages-select jcheng_interfaces)
cd ~/jcheng-system
source ~/jcheng-interfaces/install/setup.bash
colcon build --base-paths ros2_ws/src --packages-select jcheng_system_core jcheng_runtime

# install only
sudo ./install-piper-gateway.sh

# install + start in an operator-authorized session
sudo ./install-piper-gateway.sh --start

# health / state through an SSH tunnel
curl -s http://127.0.0.1:8768/v1/health
sudo systemctl status jcheng-piper-gateway.service
```

`jcheng_vendor` is deliberately run from source
(`python3 -m jcheng_vendor.piper_gateway_node`) because its colcon metadata
depends on the ArmPi-only `jcheng_hardware` package; the PiPER gateway never
imports it. The run script adds `$JCHENG_WS/ros2_ws/src/jcheng_vendor` to
`PYTHONPATH` and sources the interfaces install from `JCHENG_INTERFACES_WS`
(default `/home/ckw/jcheng-interfaces/install`). The default workspace path is
`/home/ckw/jcheng-system`; override with `JCHENG_WS` when installing.

Verified on the Orin 2026-11-29: unit `active` with `DISARMED`, `/v1/health`
200, `/v1/state` fresh measured joints, and `tx_packets` unchanged on both
channels. Evidence:
[`evidence/20261129_gateway_start/`](evidence/20261129_gateway_start/).

First system-layer supervised trajectory (2026-11-29): after an explicit
`arm` + lease, `POST /v1/motion/execute` ran a 3-point `joint2`
0 → +0.02 rad → 0 trajectory over 2.0 s. Result `COMPLETED`,
`bus_verified=true`, measured `j2` back to 0; `can_follower1` tx
56380 → 56513, `can_leader1` 125 unchanged. The unit was disarmed and
stopped afterwards. Evidence:
[`evidence/20261129_system_trajectory/`](evidence/20261129_system_trajectory/).
This was **partially verified** P3 3c evidence at the time. The later
2026-12-01 supervised trial adds one pick-and-place and the gripper path, but
there is still no repeatability, force/slip, stop-latency or DDS-runtime
evidence.

> **Stop path under repair (2026-11-29).** The in-flight stop test sent
> `0x150 emergency_stop=0x01`; the controller entered EMERGENCY_STOP/STANDBY
> and the arm sagged about 34° on j4/j5. A later `emergency_stop=0x02`
> cleared the e-stop but replayed the pending target, and a raw
> `JointCtrl` from an out-of-envelope pose disabled all motors. Do **not**
> use the gateway for motion until the hold-at-measured fix is
> hardware-verified. Evidence:
> [`evidence/20261129_stop_path_failure/`](evidence/20261129_stop_path_failure/).

> **Supplementary external stop (2026-12-01, non-certified).** An external
> physical E-stop may send `0x150=0x01` at 20–50 Hz; the host detects
> `arm_status=0x01` and latches `supplementary stop (non-certified, not a
> safety function)`. The arm can sag, and the host never auto-sends
> `0x150=0x02` or `0x471`. Recovery is manual; see
> `docs/PIPER-EXECUTOR.md` §6.2. This is not an ISO 13850 E-stop and carries
> no certification.

> **Current field wiring (2026-12-01, owner-stated).** The installed physical
> E-stop is a self-made red mushroom that cuts the 24V supply directly
> (twist to reset). It is not the CAN `0x150` path; there is no
> nameplate/rating and no safety relay/contactor, and the wiring is not
> verified. Pressing it removes power from the arm and gripper, and the
> unbraked arm can drop. Do not test at height or with a payload until the
> button and supply ratings are known.

> The vendor host `急停` button / `arm_status=0x01` state, teach/mode
> switching and motor enable/disable are software/mode stops, not safety
> E-stops. See `evidence/20261201_supplementary_stop/README.md` §6.1.

## 8. Rollback

```bash
sudo systemctl disable --now jcheng-piper-gateway.service
sudo systemctl disable --now piper-can-up.service
sudo ip link set can_leader1 down
sudo ip link set can_follower1 down
```

Rollback stops the host-side gateway and readers only. It does not change the
arm firmware state and does not touch any vendor container. A stopped gateway
does not disable torque on a held arm; use the vendor controls if the arm must
be released.

## 9. Transport MVE client (offline core)

`transport_mve.py` turns a top-camera cell target (from
`jcheng-perception/scripts/cell_target.py`), the measured cell registry and the
Cartesian planner into a bounded `JOINT_TRAJECTORY` and submits it through the
gateway. Default is plan-only; `--execute` needs the arm confirmation phrase.
The target may also be a depth top-face payload
(`jcheng-perception/scripts/depth_target.py --json`): pass
`--target-source depth` and the shared `target_source.py` parser applies the
fail-closed footprint gate (cell window, 50..300 mm footprint, 5..150 mm
height, fill >= 0.50, boundary RMS <= 25 mm) before any gateway call. The
colour path is unchanged. The first supervised hover ran on 2026-12-01
(post-state TCP error 0.35 mm; `evidence/20261201_transport_mve/`). See
[`../../docs/TRANSPORT-MVE.md`](../../docs/TRANSPORT-MVE.md).

The §7 stop-path warning still applies to any motion: the hold-at-measured fix
was hardware-verified on a small move on 2026-12-01 (joint1 +0.339°, hold drift
0.0°), but the stop remains software-only and is not an e-stop.

## 10. Pick/place MVE (operator-side)

`grasp_mve.py` plans the pre-position, descent, close, lift, place hover,
pre-insert, seat, release and retreat as gateway-validated
`JOINT_TRAJECTORY`/`JOINT_STEP`/`GRIPPER` commands. The first supervised trial
ran one grasp, one transport and one seat on 2026-12-01
([`evidence/20261201_pick_place/`](evidence/20261201_pick_place/)). It is one
trial, not a repeatability or accuracy claim.

- The pick stage refuses to lift unless the `0x2A8` close feedback is inside
  `--close-good-min`..`--close-good-max` (default 57.0..59.5 mm travel). A
  missing or out-of-band close opens the jaws and retreats without lifting.
  The 2026-12-01 retry closed at 54.1 mm (and an earlier attempt at 47.1 mm),
  lifted anyway, jammed and sagged the arm; 58.1 mm is the reference good
  grasp. See
  [`evidence/20261201_close_lift_gate/`](evidence/20261201_close_lift_gate/).

- `--box-target` and `--place-target` accept the perception target JSON
  (`jcheng_perception_core.known_rectangle` / `scripts/box_target.py`). The
  target `+x` is the long axis and the MVE derives the yaw from the transform;
  `center_m` and the transform must agree within 5 mm. The perception CLI can
  now search the whole table without an operator seed; on the two-Orbbec host
  capture with `depth_capture.py --serial CP2C8630023G` and pass
  `box_target.py --image color.png --json` (the 335L colour can enumerate as a
  BA81 raw `/dev/video10` node, so `--device` is a single-camera bench path).
  The 2026-12-01 paired search -> dry-run evidence is in
  [`evidence/20261201_pick_place_dry_run/`](evidence/20261201_pick_place_dry_run/).
- [`targets/place_slot_20261201.json`](targets/place_slot_20261201.json) is
  the 2026-12-01 seated-tray slot measurement: cell
  `(0.19908, 0.00044)` m, yaw `0.973 deg`, rim height 4.8 mm. Pass it with
  `--place-target`; it is +6.9 mm x / +14.1 mm y from the old CLI default
  `(0.2060, 0.0145)`, which must not be used for this fixture. Status:
  **Partially verified** (one seated image, no repeatability); the perception
  evidence is `jcheng-perception/evidence/slot_target_20261201/`. Re-measure
  if the fixture, the top camera or the cell frame moves.
- `--target-source depth` (with `--box-target`) accepts the top-camera depth
  payload (`scripts/depth_target.py --json`). `target_source.py` requires the
  `depth_top_rectangle` frame, a 50..300 mm footprint, a 5..150 mm height,
  `fill >= 0.50`, `boundary_rms_mm <= 25`, a known `yaw_source`, and the
  centre inside the cell window; a rejected target stops before the gateway
  and never falls back to the colour seed or a CLI pose.
  `--box-length/--box-width` optionally pin the expected tray size. The
  2026-12-01 depth-target dry-run (seven segments, no motion) is in
  [`evidence/20261201_depth_target_dry_run/`](evidence/20261201_depth_target_dry_run/).
- `--stage run` runs `recover -> pick -> place` as one supervised session;
  `--stage pick`/`place` remain available for staged sessions. `recover` keeps
  its existing behaviour: it resets a latched stop, arms the system, steps
  j2/j3 into the envelope and opens the jaws. `--dry-run` plans pick, place or
  the full run from the measured state and sends no command.
- `--report FILE` writes the per-call plan/validate/execute timings and the
  resolved targets. The execute timing includes the motion duration, so the
  HTTP round trip and the planned motion time are both visible.
- The cell -> base rotation is applied explicitly before planning. The
  measured registry rotation is identity today; the code no longer relies on
  that.

Every execution still needs the operator's separate per-session authorization,
a cleared cell and the `I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT` confirmation.
The software stop is not an e-stop; the platform has no brake, encoder or
self-collision model.

## 11. Cartesian servo client (operator-side, live fusion)

`servo_cartesian_session.py` reads one `servo_target.v1` cell-frame target and
the live measured state, runs the ROS-free `jcheng_system_core.servo` control
law and posts bounded `SERVO` pose setpoints through the gateway. `--live`
re-reads the target file every tick, so a perception producer
(`jcheng-perception/scripts/live_fused_target.py`) can refine it while the arm
moves. Use `--max-joint-step-deg 1.8`: 2.0 deg/tick leaves only 0.86 deg under
the gateway's 0.05 rad per-tick limit and hit `STEP_LIMIT` on 2026-12-02. The
client stops fail-closed on a rejected control-law step, a non-`COMPLETED`
setpoint or a latched safety, and always requests the software stop on exit.
The first fused run is [`evidence/20261202_servo_fused/`](evidence/20261202_servo_fused/):
100/100 `COMPLETED`, median tick 0.1998 s (5.0 Hz), settled 0.84 mm / 0.16 deg
with two-view weights top 0.30 / wrist 0.70. It is one supervised run, not a
repeatability claim, and the producer's average rate stayed below 5 Hz.

`servo_mve.py` remains the dry-run Phase 1 tool (it refuses `--execute`); this
client is the supervised Phase 2 session path. The §7 stop-path warning and the
per-session operator authorization apply unchanged.

# DexHand021 S — read-only CAN FD backend

> Status: **read-only, bench-tested on one unit (2026-12-07)**. No motion path.
> The hand is registered in `jcheng-devices` as `dexrobot.dexhand021s`
> (`JCR-EE-003`); this document describes the runtime reader that consumes it.

## 1. Why this exists

The vendor ships a Python SDK (`pyzlg_dexhand`, `dexhand_sdk_python`) that drives
the hand through a **ZLG ZCAN** dongle and assumes a 12-motor hand. This cell has
a **KCAN-USB X4** adapter and a three-finger, 8-DOF DexHand021 S, so the vendor
SDK does not apply. `jcheng_vendor.dexhand021s` speaks the vendor's CAN FD
frames directly over SocketCAN and publishes the decoded state.

Two facts found the hard way, both recorded in
`jcheng-devices/evidence/20261207_dexhand021s/README.md`:

1. the hand **acknowledges classic CAN 2.0 frames in hardware but ignores them
   in software**, so the interface must run in CAN FD mode;
2. the `kcan` driver **echoes our own transmit frames back to every socket**, so
   any reply filter must compare id+data against what was just sent.

## 2. What it sends

The hand stays silent until told to stream. Transmit is limited to three
non-motion frame kinds: clear error, the feedback-mode global setting, and a
holding-register read. There is no motion encoder in this package.

| Frame | Bytes | Purpose |
|---|---|---|
| clear error | `03 A4 00 00 00 00 00 00` | clears a latched fault that blocks responses |
| auto feedback on | `03 23 00 00 01 14 00 00` | switches the hand to periodic reporting |

`send_config()` refuses every other payload, and tests assert that every motion
mode frame (`0x04`/`0x05`/`0x06` on `Sys_id+0x100`) is rejected before the socket
is touched. A motion command must go through the lease/arbiter path, not through
the reader.

### Reading the identity registers

`Sys_id+0x00` holding-register reads (`0x00` admin mode, `0x01` board id, `0x02`
firmware, `0x03` reserved, `0x04` upgrade flag, `0x05` IAP flag) **only answer
while the auto-feedback stream is off**: at 25 Hz the read replies never get
through. `DexHand021SBus.read_identity()` handles that by switching the global
feedback mode to query (`0x23` write `0x02`), reading the six registers, and
restoring auto mode in a `finally` block. Bench result:
`board_id=1, firmware_version=27143 (0x6A07), upgrade_flag=0, iap_flag=0`.
The settings table addresses (`0x23`, `0x65`, `0x6D`) are write-only over CAN FD;
there is no read path for the configured protection temperature or current
limit.

## 3. What it publishes

`jcheng_dexhand021s` (ROS 2):

| Topic | Type | Content |
|---|---|---|
| `/dexhand021s/joint_states` | `sensor_msgs/JointState` | `finger1`, `finger2`, `finger3`, `rotation`; `position` from the angle sensor, `velocity` from motor speed; `effort` is intentionally empty (the frame carries current, not torque) |
| `/dexhand021s/state` | `std_msgs/String` (JSON) | board and motor temperatures, hall counts, speeds, currents, raw angle counts, touch points, freshness |

`jcheng_dexhand021s_json` prints the same JSON one object per line and needs no
ROS installation.

### Scale caveat

`position` uses the vendor's `data*100` claim: degrees = raw / 100. That scale
has **not** been checked against a physical angle on the bench unit, so the raw
counts are always published alongside and the JSON carries
`sensor_angle_scale_verified: false`. Do not close a control loop on `position`
until the scale and the per-finger zero are measured; treat it as telemetry.

## 4. Running it

```bash
# 1. interface: CAN FD, 1 Mbit/s arbitration at 80 %, 5 Mbit/s data at 75 %
sudo ip link set kcan3 type can bitrate 1000000 sample-point 0.8 \
    dbitrate 5000000 dsample-point 0.75 fd on
sudo ip link set kcan3 up

# 2. read, no ROS
jcheng_dexhand021s_json --interface kcan3 --rate 25

# 3. read, ROS 2
ros2 run jcheng_vendor jcheng_dexhand021s --ros-args -p interface:=kcan3
```

Parameters: `interface` (required), `sys_id` (default 1), `publish_rate_hz`
(50), `max_age_s` (0.5), `rearm_after_s` (1.0 — re-sends the config pair when
the stream stalls), `brs` (true), `require_touch` (false — the sensor is an
option in the product and some units ship without it; the bench unit has one).

## 5. Health semantics

* `stale` is computed from monotonic receipt times, never the wall clock.
* The **motor stream is required**; `touch` is optional unless
  `require_touch:=true`.
* `direction == 0xFFFF` on a touch point means **not in contact**, not "sensor
  missing". Pressing a fingertip on the bench unit produced directions 0..359
  and up to 20.0 N (the sensor's full scale); at rest every field is zero.
* `0x600` error frames are decoded to a finger mask and one of
  `current_fault`, `voltage_fault`, `temperature_fault`, `stall_or_overload`,
  `servo_hardware`; the last eight are kept in the JSON state.
* A unit whose firmware never answers at all still ACKs frames, so "ACK" is not
  a health signal — only received feedback is.
* **A locked-out hand keeps streaming and ACKing while ignoring every motion
  frame.** After repeated stall reports on the bench unit the hand answered
  `0x281`/`0x381` normally but did not move in modes `0x04`, `0x05` or `0x06`,
  with no `0x600` error. Only a power cycle recovered it. A consumer must treat
  "commanded but the angle did not change" as a fault, never "no error frame".

## 6. Not verified

* Angle-sensor scale and zero, per-finger travel limits.
* The `0x280` stream fields beyond temperature/hall/speed/current/angle
  (motor voltage and pressure were all zero on the bench unit).
* Any motion frame (`Sys_id+0x100`), the RS485/Modbus path and the camera.
* Unit serial — the reader names the model, not an instance.

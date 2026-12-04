# VMR AMR bridge

Status: **read-only telemetry verified on hardware (2026-12-03); motion
executor built but never enabled or commanded.**

The VMR chassis is reached over network RPC (`10.51.129.34:9000`), not CAN.
The bridge is the system-layer adapter between that RPC surface and the
ecosystem.

## Navigation authority (2026-12-04)

The owner chose **mobile-owned navigation**: the M10 + ICP/SLAM/Nav2 on the
Orin plan and publish base intent; the VMR chassis is the executor. The
chassis's own map navigation is not used for autonomous goals, and its
localization is a read-only cross-check topic. The SG1-SG4 safety scanner
inputs remain the chassis's low-level safety layer. Telemetry therefore does
not publish TF; `mobile_nav.launch.py` owns `map -> odom -> base_link`.

## Authority chain

```text
/jcheng/intent/base (mobile, domain 42)
  -> BaseIntake (schema/lease/freshness/seq checks)
  -> BaseAuthority (state machine, deadman, stop latch)
  -> HardwareAuthority (contract, lease, limits, safety state)
  -> base_sink_writer
  -> base_bridge=ros_twist: /jcheng/base/exec (TwistStamped)
  -> vmr_base_executor (bounds + deadman + enabled flag)
  -> VMR_setRobotTwist
```

- `jcheng_base` keeps `enabled=false` by default; no launch file enables it.
- `vmr_base_executor` keeps `enabled=false` by default; enabling is a separate
  operator decision. Even when enabled it only accepts the scoped exec topic.
- Two independent deadmen exist: the 200 ms system intent timeout (provisional)
  and the 300 ms executor deadman. The executor sends zero and closes the SDK
  velocity session on expiry, on a rejected command, and on shutdown.
- The executor does not validate the lease; it trusts the already-gated topic.
  Do not expose `/jcheng/base/exec` to any other publisher.

## Telemetry (read-only)

`vmr_telemetry` publishes on domain 42:

| Topic | Type | Notes |
|---|---|---|
| `/jcheng/chassis/odom` | `nav_msgs/Odometry` | 20 Hz at receipt; SDK stamp is not usable (see below) |
| `/jcheng/chassis/pose` | `PoseWithCovarianceStamped` | chassis self-localization, frame `map`, `status=0` |
| `/jcheng/chassis/battery` | `BatteryState` | 1 Hz |
| `/jcheng/chassis/diagnostics` | `DiagnosticArray` | active chassis exceptions + localization + SDK stamp offsets |
| `/jcheng/chassis/points` | `PointCloud2` | chassis processed laser points, base frame |
| `/tf` | TFMessage | **Not published by the telemetry launch**: mobile owns the TF tree. Only appears if `publish_tf`/`publish_map_odom` are enabled explicitly for a standalone comparison. |

### Measured facts (2026-12-03)

- odom ~40 Hz at the SDK callback, 20 Hz published; pose at 20 Hz.
- map pose `28.720 / -0.034 / 0.039`, localization `status=0`,
  `confidence=0.00`.
- laser callback ~29 Hz with 30-230 points per frame, empty `frame_id`, not a
  360 degree `LaserScan`.
- battery 51.2 V, 99%, `power_supply_status=4` (full/not charging).
- two persistent active exceptions: `module=2 code=2`, `module=83 code=3`.
- **SDK timestamps are ~39 s behind the host clock** and differ per stream.
  The bridge stamps at receipt and exposes `odom/loc/scan_offset_ms` in the
  `vmr_clock` diagnostic. Liveness uses receipt time, not SDK time.

## Verified integration (2026-12-03, Orin, no motion)

- `enabled=false` intake: synthetic envelope rejected with `DISABLED`; no
  `/jcheng/base/exec` message at all.
- `enabled=true`, `lease_source=none`: envelope rejected with `NO_LEASE`
  (`STOP_LATCHED`); the only exec message was a **zero twist** stop frame.
- `vmr_telemetry`, `vmr_base_executor` (disabled) and `jcheng_base_intake`
  ran together on domain 42; both SDK nodes connected to the same chassis
  RPC (`handle=0`) and all telemetry topics stayed live.
- The executor logged `DISABLED` and made no speed-factor or twist call.
- **Accepted path (in-process LeaseManager, no executor):** a valid envelope
  with the gateway lease reached the exec topic as `vx=0.05` (`state=MOVING`,
  `code=OK`); a stop produced a zero twist and `STOP_LATCHED`; after releasing
  the lease no non-zero twist was produced. Command used:
  `ROS_DOMAIN_ID=42 JCHENG_RUN_ACCEPT_PATH=1 python3 -m pytest -q
  tests_ros/test_base_accept_path.py`.
- This also exposed and fixed a real rclpy bug: the node logged acceptance and
  rejection from one source line with two severities, which rclpy rejects.

## Build

CI / x86 builds the guard only:

```bash
colcon build --packages-select jcheng_vmr_bridge
```

Robot build with the vendor SDK (arm64 22.04 library; works on 24.04):

```bash
colcon build --packages-select jcheng_vmr_bridge \
  --cmake-args -DJCHENG_ENABLE_VMR=ON \
               -DVMR_SDK_ROOT=$HOME/ckw/src/vendor/vmr_sdk
```

## Limits

- The SDK ships arm64 libraries for 20.04/22.04 only.
- No 360 degree lidar: the chassis point cloud cannot replace a `/scan` for
  Nav2/SLAM.
- The two active chassis exceptions are unresolved; the vendor code table was
  not found in the SDK.
- Any live motion requires separate operator authorization, a physical e-stop
  within reach, an empty floor and a measured stop distance.

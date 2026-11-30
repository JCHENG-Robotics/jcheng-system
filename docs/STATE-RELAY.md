# State relay (telemetry -> capability domain 42)

> Status: **implemented and locally tested (2026-11-30); not deployed.**
> The relay copies `RobotState` from the telemetry domain to domain 42. It is
> not a second telemetry source, has no motion authority and makes no hardware
> claim. Deployment on a real PiPER/ArmPi session is Unverified.

## 1. Purpose

`jcheng_telemetry` publishes `RobotState` on `/jcheng/telemetry/state` in the
telemetry domain: **0** in the deployed readonly mode, **41** on the M5
privileged plane. The M3 learning node subscribes on the capability domain
**42**. `jcheng_state_relay` bridges the two with two independent `rclpy`
contexts in one process.

## 2. Boundary

- Only `RobotState` on the configured topic (default
  `/jcheng/telemetry/state`) is copied. `header.stamp`, `seq`, `source`,
  `truth` and `verification` are unchanged.
- **No relabeling.** A `commanded`/`timed` sample stays `commanded`/`timed`;
  the learning core refuses anything that is not `measured`, so a stale bus
  read fails closed at the consumer.
- No decode, no derived state, no safety publication, no motion, no lease and
  no write service. The relay never joins the vendor command path.
- A non-measured truth is logged once as a warning; it is still forwarded so
  the consumer's own truth check is the single decision point.
- Read-only telemetry only. `/jcheng/telemetry/safety` is not relayed in this
  slice.
- Both sides use best-effort depth `qos_depth` (default 10), compatible with
  the reliable telemetry publisher and the best-effort learning subscriber.
  The process RMW applies to both contexts; run it with CycloneDDS next to the
  domain-42 consumer.

## 3. Configuration

`configs/state_relay.yaml`:

```yaml
source_domain_id: 0      # 0 in readonly mode; 41 on the M5 privileged plane
sink_domain_id: 42       # fixed
topic: /jcheng/telemetry/state
qos_depth: 10
```

`jcheng_system_core.state_relay.load_state_relay_config` validates before any
DDS context exists: `source_domain_id` is 0 or 41, `sink_domain_id` is 42,
`topic` is absolute and `qos_depth` is 1..100. A bad config exits 2 without
joining a domain. `configs/domains.yaml` records the process as the explicit
bridge `jcheng_state_relay: [0, 41, 42]`.

## 4. Run

```bash
source /opt/ros/jazzy/setup.bash     # the robot-bound lanes use Humble
source install/setup.bash
ros2 run jcheng_telemetry jcheng_state_relay --config configs/state_relay.yaml
```

The domain IDs come only from the config file; `ROS_DOMAIN_ID` is not read.
No systemd unit or deploy script is added yet.

## 5. Failure modes

| Condition | Behaviour |
|---|---|
| Telemetry node down / domain unreachable | No state on 42; the learning node's observation age expires and it refuses to propose |
| Bus read stale (telemetry falls back to `commanded`/`timed`) | Forwarded with its original labels; the learning core refuses it |
| Relay exits | Same as telemetry down on 42; no cached or fabricated state is published |
| Bad config | Exit 2 before any DDS context is created |

## 6. Verification

| Check | Command | Result |
|---|---|---|
| Config parser (ROS-free) | `python3 -m pytest tests/test_state_relay.py -q` | 6 passed |
| Two-context copy | `python3 -m pytest tests_ros/test_state_relay.py -q` | 3 passed |
| CI | `m5-mock` / `m5-vendor` build and run `tests_ros` | this PR |

The ROS test publishes a `RobotState` (stamp 1234.000567890, `truth=measured`,
`verification=bus`) on domain 41 and asserts the domain-42 copy has identical
fields and stamp. Another test asserts a source domain outside 0/41 (e.g. 43)
is rejected before any DDS context is created.

**Evidence class: L1** (local Jazzy, two domains). The real Pi/laptop topology,
CycloneDDS discovery, 10 Hz timing and systemd management are **Unverified**.

## 7. Relation to M3

The learning node needs a fresh `measured` state and two camera frames on
domain 42. The camera side is `jcheng_perception_relay` (domain 0 -> 42, frames
copied unchanged); the state side is this relay. With both running, the M3
policy sees only stamped, unmodified telemetry. It still holds no lease; the
system `SkillIntake` resolves the active arm lease and issues bounded
`JOINT_STEP` commands. The mock closed loop can run the runtime directly on 42
(the simulation bridge labels its state `measured`/`simulated`), so this relay
is the production measured/bus path, not a mock requirement.

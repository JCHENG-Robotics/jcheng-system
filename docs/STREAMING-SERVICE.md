# Streaming plan intake (R3e3c, internal)

`RuntimeNode` can expose an internal service for timed streaming plans when
`streaming_executor:=true`:

```text
/jcheng/motion/submit_streaming
  jcheng_rt_executor_msgs/srv/SubmitStreamingPlan
    string lease_id
    string holder
    string intent_id
    string source
    string chain_id
    uint64 start_time_ns
    jcheng_rt_executor_msgs/Segment[] segments
  ---
    bool accepted
    string message
```

The service is an internal domain-41 admission surface, not a public
`jcheng-interfaces` contract. It does not publish a hardware command.

## Chain rule

The C++ `ExecutorCore` is fixed at 7 joints. The AR5 profile has two chains and
14 joints, so the service selects one chain and requires exactly 7 joints
indexed 1..7:

- `chain_id` must name a profile chain; for a multi-chain profile it is
  required.
- A single-chain profile can omit it.
- A 5/6-joint profile (ArmPi, PiPER) is rejected before admission.

## Admission

The ROS-free `StreamingPlanService` checks:

- non-empty lease, intent and source; a positive monotonic `start_time_ns`;
- 7-wide `q0`/`q1` arrays (and 7-wide `v`/`a` when supplied), finite values;
- time-contiguous segments with exactly matching `q1 == next.q0`;
- `q` endpoints are clamped into the chain joint limits (an out-of-envelope
  start is accepted); endpoint `v`/`a` inside the profile caps;
- the first `q0` within `start_state_max_distance_rad` of the measured state;
- duplicate `source:intent_id` submissions and a still-active stream are
  rejected.

The arbiter's existing start-state gate also compares the final target with the
measured state (`start_state_max_distance_rad`, 0.08 rad by default), so this
MVE admits short segments. A longer streaming horizon needs the R3f envelope
work; do not widen that gate to make a plan pass.

It then builds a `JOINT_STEP` / `pose` `MotionCommand` from the last `q1` and
calls `MotionArbiter.start_streaming`. The arbiter keeps lease, latch,
validation, rate and the single public terminal; the `StreamingSession` keeps
plan epoch, hold ack and the logical terminal. The C++ executor keeps the
physical cursor.

## Epoch and termination

Each submission creates a new session with `initial_epoch` at or above the
previous session's epoch, so the C++ epoch fence never sees a reused plan.
`RuntimeNode._tick` already polls the arbiter; a normal report ends
`COMPLETED`, a stop with a hold ack ends `ABORTED`, and a missing ack times out
to `UNKNOWN` and latches safety.

A report from the 7-joint executor carries only the active chain's measured
joints. On completion the arbiter merges those values back into the full robot
state by joint name; the other chain keeps its last measured values. This keeps
dual-AR5 evidence at 14 joints. A report width that does not match the command
joints or the full state is not guessed.

## Verification

- `tests/test_streaming_service.py`: 13 mock cases (left/right chain, non-7
  profile, missing/unknown chain, width/continuity, invalid lease, duplicate,
  busy, epoch advance, hold ack, no-ack timeout).
- `tests_ros/test_streaming_service_node.py`: 2 node/wire cases on the AR5
  profile.
- `tests_ros/test_streaming_loopback.py`: existing C++ executor loopback still
  passes.

This is still a mock/fake-backend slice. It does not authorize hardware motion;
R3f realtime `start/push/hold` needs a separate supervised session.

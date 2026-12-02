# Cartesian planner (M6, ROS-free core)

> Status: **core implemented (2026-11-30), offline only.** No runtime node, no
> gateway `POSE` command and no hardware motion are added by this slice. The
> planner produces a `JOINT_TRAJECTORY`; the caller still owns the lease,
> intent, authorization and `ExecuteMotion`.

## 1. Purpose

GloVLA-style transport needs to turn a target `T_base_tcp` into joint
waypoints without adding a second motion origin. `jcheng_system_core.kinematics`
is a ROS-free forward/inverse kinematics and line-planning core:

- `forward` / `tcp_pose`: `T_base_tip` and the measured-tool TCP pose.
- `inverse`: damped-least-squares IK on the 6-DoF chain, clamped to the profile
  limits, fail-closed on non-convergence.
- `plan_pose` / `plan_line`: one pose or a straight TCP line sampled into IK
  waypoints, with workspace/table checks and velocity-bounded segment times.
- `JointPlan.to_trajectory()`: the contract `JointTrajectory` the caller
  submits through `/v1/motion/execute`.

## 2. Inputs the caller owns

| Input | Why |
|---|---|
| `T_base_tcp` | The target in `base_link`; a client converts a `cell` target with the measured `T_cell_base`. |
| `tool` | The measured `flange_link -> tcp` transform (the PiPER cell uses 150 mm). It is a per-cell asset, not a system constant. |
| `workspace` | A base-frame box plus optional table plane/clearance. The PiPER profile has no workspace (simulation-only), so Cartesian plans fail closed until the caller supplies measured bounds. |
| `max_velocity_rad_s` | The planning velocity; must stay below the profile limit. The default 0.25 rad/s is conservative. |
| measured `start` joints | The planner clamps a start just outside the profile limits; the first waypoint is that clamped start and the safety start-state distance check bounds the offset. The caller must use the same bus-measured state it submits against. |

## 3. Chain and limits

`configs/robots/piper_x/kinematics.yaml` holds the six joint origins derived
from `agx_arm_urdf@680fa925` (the hash pinned in `profile.yaml`). It reproduces
the four 2026-11-30 cell touch points to <= 0.31 mm with the 150 mm tool. The
joint limits are the URDF values from `profile.yaml` and remain **planning
bounds, not proven physical limits**: the extremes are unmeasured
(`deploy/piper-cell/README.md`). The planner clamps seeds, IK solutions and an
out-of-envelope measured start to those limits. Since 2026-12-02 the safety
supervisor checks finiteness and rates but no longer vetoes joint-envelope
points; the executor clamps step/servo targets before sending.

## 4. Fail-closed rules

- Non-rigid target rotation, non-finite values. (An out-of-envelope measured
  start is clamped into the profile limits, not rejected.)
- Target outside the workspace box or below the table clearance.
- IK residual above the tolerance (default 0.5 mm / 0.5 deg) - no "closest
  effort" fallback.
- Plan duration over 30 s (the safety limit).
- A workspace is required; there is no default box.

## 5. Tests

`tests/test_kinematics.py` (10): chain/profile consistency, FK against the four
touch points, IK round-trip, bounded line plan (times, velocity, joint order),
determinism, workspace/table/rigid/unreachable/limit-start rejection, duration
limit, and a planned trajectory that passes `SafetySupervisor.validate` with a
measured state.

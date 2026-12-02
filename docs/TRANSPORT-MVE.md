# Transport MVE client (offline core)

> Status: **offline core and operator client implemented (2026-11-30); one
> supervised hover ran on 2026-12-01.** That hover used an inverted cell
> transform, so its 0.35 mm result is servo repeatability, not target
> accuracy. The inverse mapping is fixed and the first end-to-end cell check
> is the 2026-12-01 pick/place evidence. A repeatable transport is still open.

## 1. Purpose

This is the first end-to-end consumer of the measured cell chain and the
Cartesian planner: a top-camera planar target becomes a base-frame TCP goal,
the planner turns it into a bounded `JOINT_TRAJECTORY`, and the system gateway
validates and (when explicitly asked) executes it.

The target JSON comes from `jcheng-perception/scripts/cell_target.py`; the cell
registry is the measured `config/cell_piper_x.yaml` (read as data, not
imported). No vendor topic, device, DDS domain or second motion origin is
added.

The target may also be a top-camera depth payload
(`jcheng-perception/scripts/depth_target.py --json`). Pass
`--target-source depth`: the shared `deploy/piper-cell/target_source.py`
requires the `depth_top_rectangle` frame and applies the fail-closed footprint
gate (cell window, 50..300 mm footprint, 5..150 mm height, `fill >= 0.50`,
`boundary_rms_mm <= 25`, known `yaw_source`) before any gateway call. A
rejected payload stops the client; it never falls back to a colour seed or a
CLI pose. The colour path is unchanged.

## 2. Flow

1. Load the cell registry, profile and kinematic chain.
2. Read the target (`center_m`, `transform`, `stamp`) in the cell frame.
3. Compose `T_cell_base` and the `flange_link -> tcp` tool from the registry.
4. Goal = target centre lifted by `--clearance-m` along the target normal; the
   goal rotation is the **current** TCP rotation (v0 does not command the
   gripper yaw).
5. Check the start and segment against a local base-frame workspace box plus
   the cell table plane; plan a sampled straight line with
   `plan_line` (velocity-bounded, IK fail-closed).
6. Offline: print the plan. Online: GET `/v1/contract` and `/v1/state`
   (measured truth required), acquire an arm lease, POST
   `/v1/motion/validate`, and only with `--execute --confirm
   I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT` POST `/v1/motion/execute` with the
   `Idempotency-Key`.

## 3. Safety boundaries

- The script never arms the gateway; the operator arms through the standard
  flow. `--execute` additionally requires the arm confirmation phrase.
- The planner clamps an out-of-envelope measured start into the profile
  limits, so the first trajectory point is that clamped start and the
  start-state-distance check bounds the offset; the gateway still re-validates
  every point, the lease, the deadman and the stop latch.
- Since 2026-12-02 the profile envelope is a clamp boundary, not a veto; the
  planner's IK still clamps every waypoint to the limits.
- The cell `cell -> base_link` edge is `Partially verified` and the tool is
  `Unverified` (jaw axis unmeasured). The v0 move is a hover, not a grasp.
- The workspace box is a local planner guard around the segment, not a cell
  safety envelope; the table plane comes from the measured registry.
- The target is advisory perception. A stale target stamp is printed; the
  operator decides whether to re-measure before the session.
- The goal keeps the **current TCP orientation**, so the start must already be
  top-down. A horizontal/folded start cannot reach the hover (2026-12-01: the
  tool axis was `(0.986, 0.162, 0.035)` and cell x=0.28–0.435 all failed);
  execute a joint-space pre-position to a top-down pose first.
- The hold-at-measured stop path was hardware-verified on a small move on
  2026-12-01 (joint1 +0.339°, other joints 0.0°, hold drift 0.0°). A supervised
  session still runs the stop-path check first, and the software stop is not an
  e-stop.

## 4. Commands

```bash
# offline plan (no gateway, no motion)
python3 deploy/piper-cell/transport_mve.py \
  --target /tmp/target.json \
  --cell ~/jcheng-perception/config/cell_piper_x.yaml \
  --start-joints 0.663 107.141 -68.033 56.387 0.468 1.908

# gateway validate (no motion)
python3 deploy/piper-cell/transport_mve.py \
  --target /tmp/target.json \
  --cell ~/jcheng-perception/config/cell_piper_x.yaml \
  --gateway http://127.0.0.1:8768 --token-file ~/.config/jcheng/piper-token

# supervised move
python3 deploy/piper-cell/transport_mve.py ... \
  --gateway http://127.0.0.1:8768 --token-file ~/.config/jcheng/piper-token \
  --execute --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT
```

## 5. Tests

`tests/test_transport.py` (9): registry compose/tool + non-rigid rejection,
target consistency, the hover goal and plan, downward-target/table/missing-tool
rejection, the **gateway round trip** (contract, measured state, lease,
validate, execute through `PiperStack`/`FakePiperBridge`), and the offline CLI.

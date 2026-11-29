# V2 robot-profile mock scenario run — 2026-11-29

> Mock/offline evidence only. No hardware, no DDS and no motion were involved.
> This run closes the P1 exit item "mock 用 v2 profile 跑 S1–S12" from
> `docs/ecosystem/17-platform-pivot.md` §6.

## Command

```bash
PYTHONPATH=ros2_ws/src/jcheng_system_core \
  python3 -m jcheng_system_core.scenarios --root . --robot piper_x \
  --out e2e/reports/20261129_v2_mock_scenarios/scenarios.json
```

- Robot profile: `configs/robots/piper_x/profile.yaml`, `schema_version: 2`,
  `kind: can_arm`, joints `index` 1..6, no workspace, no table plane, no base.
- Contract: `jcheng-interfaces` `v0.3.0`, `sha256:8bc92d18…5d3358`.

## Result

- **14 passed, 3 skipped, 0 failed; required failures 0.**
- Required set for this profile: S1–S12, S15, S16 (all pass).
- S13 (baseline replay) and S17 (MoveIt plan-only) remain out of M3.
- S14 (base pulse) is skipped by design: a fixed-cell profile has no `base`
  profile, so the chassis lane is not applicable and is excluded from the
  required set for this robot.
- S8 on this profile derives the joint-limit target from the loaded profile and
  treats the missing table plane as a fail-closed `WORKSPACE` veto instead of
  expecting `TABLE_CLEARANCE`.

The same run is enforced by `tests/test_scenarios.py::test_required_mock_scenarios_on_v2_profile`.

## Files

- `scenarios.json` — full machine-readable report (`robot`, `required`,
  per-scenario status, summary).

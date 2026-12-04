# PiPER X mainline readiness — 2026-12-03

> Read-only review. No robot was started and no motion is authorized by this
> document. The software stop is not an e-stop; the platform has no brake,
> encoder or self-collision model.

## 1. Current mainline

`jcheng-system` main includes the PiPER gateway/read-only profile, the stop-path
fix, `JOINT_STEP`/`JOINT_TRAJECTORY`/`GRIPPER` execution, the Cartesian
transport client, the observation-bound refill state, idempotency hardening and
the F5-05 terminal fix. `jcheng-perception` main includes the top/wrist servo
producer, pose tracker and fused shadow runs.

| Capability | Status | Evidence |
|---|---|---|
| Read-only CAN, serial-pinned channels | Verified (L5, partial) | `deploy/piper-cell/evidence/20261129_*` |
| Stop holds at measured pose | Verified on small moves; abort path still risky | `20261201_tcp_probe/stop_result.json`; memory: 2026-12-01 sag cases |
| JOINT_TRAJECTORY gateway execution | Verified on supervised moves | `20261201_pick_place/`, `20261201_tray_retry_pick_place/` |
| Gripper open/close feedback | Verified presence; scale/effort not calibrated | `docs/PIPER-GRIPPER.md` |
| Close-travel gate | In main; tray band 57.0–59.5 mm | `deploy/piper-cell/grasp_mve.py` |
| Pick | One good grasp after operator jaw offset; repeatability open | `20261201_tray_retry_pick_place/` |
| Place | Not seated; ~5 mm residual / tray shift | same |
| Cell → base chain | Partially verified (design datum; 4-point RMS 4.7 mm / LOO 8.83 mm) | `docs/CELL_FRAME.md`, memory |
| TCP tool (150 mm) | Unverified; jaw axis inferred from URDF and touch pose | `20261201_tcp_probe/` |
| Two-camera servo | 5 Hz fused client 100/100 COMPLETED; 10–20 Hz blocked | perception PRs #50/#54/#56/#57, memory |
| Wrist depth | Usable only with grid/footprint gates; tray depth unreliable | `docs/DEPTH_TARGET.md` |
| Domain-41 DDS runtime | Authored; not a production deployment | `ACCEPTANCE.md` |

## 2. Offline fixes made in this review

1. **Operator jaw-centre offset.** `grasp_mve.py` now exposes
   `--target-offset-cell-y` (default 0.0). The 2026-12-02 session needed
   `+0.030 m` in cell y to centre the jaws; it is now explicit and test-covered
   instead of a manual edit. Default 0.0 preserves the old behavior.
2. **Close gate confirmed present in main.** The pick refuses to lift when the
   0x2A8 close travel is missing or outside 57.0–59.5 mm; it opens and retreats.
   This matches the 2026-12-02 observation (58.1/57.8 good, 47.1 bad).
3. **Regression harness** `scripts/historical_regression.py` and
   `docs/HISTORICAL-REGRESSION.md` now provide offline smoke/regression/full
   levels for the streaming path.
4. This status document records the mainline evidence links so the stale
   2026-11-29 acceptance page is not read alone.

## 3. Known blockers (not fixed offline)

- Place is open-loop; the box can slide in the jaws after lift and not seat.
  A lift-slip check or a post-lift visual re-measure is required.
- TCP tool length and jaw axis are not metrologically verified.
- The top-camera two-view disagreement at the hover pose was 55–63 mm; the
  fusion gate is not yet a runtime admission rule.
- Wrist depth is not reliable for the tray; colour plus geometry remains the
  working path.
- Domain-41 DDS runtime and stop latency on hardware are unproven.
- Expired leases require an operator DELETE; there is no automatic cleanup.
- A stopped/latched safety state is `read_only`/`blocked`, not `degraded`; the
  operator must reset explicitly.

## 4. Real-robot acceptance checklist (not authorization)

- [ ] Board/operator gives a new per-session motion authorization.
- [ ] Cell cleared; no bystander in the workspace; arm supported where needed.
- [ ] Gateway on the deployed main; `truth=measured`, `fresh=true`, contract
      and profile hashes match the client.
- [ ] `piper_web`/capture stopped; only one CAN writer.
- [ ] Stop-path check passes (hold at measured, no sag) before any transport.
- [ ] Close-travel gate observed; bad close → open/retreat, no lift.
- [ ] Place checked visually after release; do not call a non-seated place a
      success.
- [ ] Record outcome, bus state, evidence path and any deviation; disarm.

## 5. Verdict

**Offline-ready for a supervised session, not production-ready.** The gateway,
execution, close gate and stop path have real evidence; place accuracy, TCP
metrology, slip, stop latency and the DDS runtime remain open. No motion is
authorized by this review.

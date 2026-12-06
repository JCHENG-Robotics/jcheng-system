# RSH-20261206-G1 — Runtime Safety Hardening, Generation 1

> **Offline only. No real robot motion. No hardware E-stop was tested.**
> Every result in this report comes from the in-process `MockStack`, the
> application layer, and pure-Python gate/ledger modules. Nothing here is a
> functional-safety certification, and nothing here authorizes deployment.

- Task: RSH-20261206-G1
- Predecessor: OCU-20261206-G1
- Base commits: `jcheng-system@af7952a`, `jcheng-applications@e14ff8f`,
  `jcheng-interfaces@494a1eb`
- Work branches: `rsh/g1-safety-20261206`,
  `rsh/g1-contract-20261206`, `rsh/g1-contract-identity-20261206`
- Date: 2026-12-06

---

## A. Executive Summary

### Confirmed and fixed (offline)

| ID | Confirmed defect | Severity | Status |
|---|---|---|---|
| RSH-01 | `SafetySupervisor.reset(bus_ok=True)` defaulted to optimistic; `RuntimeNode._reset` passed `bus_ok=True` unconditionally; the check only applied when `unknown_latched` | P0 | Fixed + tested |
| RSH-02 | `MotionCommand.require_measured_state` is client-settable and validation honoured it, so a caller could skip the bus-measured requirement | P0 | Fixed + tested |
| RSH-03 | `VendorRuntimeNode` / `PiperRuntimeNode` exposed the privileged DDS surface on the environment gate alone, unlike the HTTP gateways' `enable_motion` flag | P0 | Fixed + tested |
| RSH-04 | `GatewayServer.stop()` closed only the socket and tick thread; it never stopped an active motion or revoked authority | P0 | Fixed + tested |
| RSH-05 | No hardware safety-feedback interface existed; the only E-stop was a software latch | P0 | Offline interface + fail-closed gate; hardware **NOT VERIFIED** |
| RSH-06 | Idempotency was process-local; a restart forgot terminal results and could re-dispatch | P1 | Durable ledger + restart/orphan handling |
| RSH-07 | `jcheng-applications` pinned contract minor 6 while its own range was `>=0.8,<0.9`; `jcheng-interfaces` `PACKAGE_VERSION` lagged `VERSION`/tag | P1 | Reconciled + tested |

### Corrected OCU claims (evidence-based)

- **RSH-02 scope.** The confirmed issue is *not* that an arbitrary client can
  write the trusted measured state through a public API. The HTTP gateway only
  exposes `GET /v1/state`; the DDS vendor nodes read the bus themselves. The
  real, reproducible defect is the client-settable `require_measured_state`
  flag, which is now server-enforced. The broader "client sets measured state"
  claim is **not confirmed** at the audited boundaries.
- **RSH-07 is partly a false alarm.** The applications `contract_hash`
  (`sha256:bbaf…`) **does** match the authoritative
  `jcheng-interfaces/interface_manifest.json`. The defect was the *second*
  version fact (minor 6) contradicting the declared range. The hash itself was
  correct and was not changed.

### Not fixed / out of scope

- Real hardware E-stop, brake, STO, safety relay and physical stop distance:
  **BLOCKED** (requires an authorized lab session).
- Physical stop confirmation from software: **impossible**; `physical_stop` is
  always reported `unverified`.
- 1,000-cycle mock soak is not evidence of long-run robot stability.
- ROS (`tests_ros`) suites were not executed in this environment (no ROS
  installation); only the pure-Python suites were run.

### Residual risk (summary)

Unknown-outcome commands can still be physically ambiguous; the ledger refuses
to blind-retry them, but human reconciliation is required. The DDS gate still
depends on SROS2 configuration being correct. The mock's `bus_health()` is an
explicit fake, not a real bus probe.

---

## B. Finding Closure Matrix

| ID | Initial | Root cause | Mitigation | Final branch/commit | Tests | Offline closure | Hardware verification | Residual risk |
|---|---|---|---|---|---|---|---|---|
| RSH-01 | Confirmed | optimistic default + unconditional runtime value + narrow unknown-only check | tri-state `bus_health`, positive confirmation for every latched reset, `bus_health_ok()` used by runtime/gateway, vendor stacks track verified reads | `rsh/g1-safety-20261206` | `test_rsh01_*` (8) | CLOSED | NOT VERIFIED | fake bus in mock |
| RSH-02 | Confirmed | client-controlled requirement flag | unconditional measured-truth check for all non-base kinds | same | `test_rsh02_*` (4) | CLOSED | NOT VERIFIED | base open-loop exempt by design |
| RSH-03 | Confirmed | env-only DDS gate | `apply_enable_motion` + `enable_motion` param (default false) in both nodes and launch | same | `test_rsh03_*` (3) | CLOSED | NOT VERIFIED | SROS2 config correctness |
| RSH-04 | Confirmed | stop closed only sockets | `MotionArbiter.shutdown`, `GatewayApp.shutdown`, idempotent server stop, SIGTERM | same | `test_rsh04_*` (5) | CLOSED | NOT VERIFIED | crash/kill/power-loss not covered |
| RSH-05 | Interface absent | no hardware safety contract | `safety_feedback.py`, fail-closed gate, supervisor integration | same | `test_rsh05_*` (7) | INTERFACE READY | NOT VERIFIED | no real safety chain |
| RSH-06 | Confirmed | process-local cache | `durable_ledger.py`, fsync JSONL, orphan→UNKNOWN, refuse dispatch on storage failure | same | `test_rsh06_*` (6) | CLOSED (software) | N/A | no exactly-once physical claim |
| RSH-07 | Confirmed (partial misreport) | duplicate version facts | range parsed from `INTERFACES_RANGE`, fixtures reconciled, interfaces version fixed | `rsh/g1-contract-20261206`, `rsh/g1-contract-identity-20261206` | `test_rsh07_*` (5) + interfaces (1) | CLOSED | N/A | contract governance still manual |

---

## C. Safety Invariant Matrix

| ID | Requirement | Implementation | Verification | Result | Evidence level | Limitation |
|---|---|---|---|---|---|---|
| RSH-INV-001 | Unknown/unhealthy bus health must not clear a latch | `bus_health.py`, `SafetySupervisor.reset` | `test_rsh01_*` | PASS | offline-unit | mock bus |
| RSH-INV-002 | Client flag cannot skip measured state | `SafetySupervisor.validate` | `test_rsh02_*` | PASS | offline-unit | mock truth |
| RSH-INV-003 | All motion passes one authorization gate | `LeaseManager`, `HardwareAuthority`, `vendor_gate` | `test_rsh03_*`, `test_hardware_authority.py` | PASS | offline-unit | one process |
| RSH-INV-004 | Shutdown revokes motion authority | `MotionArbiter.shutdown`, `GatewayServer.stop` | `test_rsh04_*` | PASS | offline-unit | graceful paths only |
| RSH-INV-005 | Unknown hardware safety feedback must not authorize motion | `safety_feedback.py`, `SafetySupervisor` | `test_rsh05_*` | PASS | offline-interface | no real device |
| RSH-INV-006 | Unknown outcome must not trigger blind re-execution | `DurableCommandLedger`, `_admit_locked` | `test_rsh06_*` | PASS | offline-unit + restart | storage is local file |
| RSH-INV-007 | Incompatible/unknown contract must not authorize motion | `ContractVersion.mismatch`, `contract_in_range` | `test_rsh07_*` | PASS | offline-unit | hash is authoritative |
| RSH-INV-008 | Restart must not restore old authorization | safety generation + fresh stack | `test_rsh04_*`, regression | PASS | offline-unit | process restart only |
| RSH-INV-009 | Offline backend must not auto-switch to hardware | `MockStack` backend selection | `test_rsh_safety_regression.py` | PASS | offline-unit | no auto-switch code exists |
| RSH-INV-010 | Releasing E-stop must not auto-resume motion | latch + generation | `test_rsh_safety_regression.py` | PASS | offline-unit | software latch only |
| RSH-INV-011 | Reset must not implicitly authorize motion | `reset` → DISARMED + generation bump | `test_rsh01_*` | PASS | offline-unit | mock |
| RSH-INV-012 | Stop failure must never be reported as safe | `GatewayServer.stop` failure shape | `test_rsh04_*` | PASS | offline-unit | no real stop |
| RSH-INV-013 | DDS needs per-run operator opt-in | `apply_enable_motion` | `test_rsh03_*` | PASS | offline-unit | SROS2 not exercised |
| RSH-INV-014 | Restart must not forget terminal command identity | `DurableCommandLedger` | `test_rsh06_*` | PASS | offline-unit + restart | single-host file |
| RSH-INV-015 | Software E-stop is not a physical stop | `SafetyFeedback.to_dict` | `test_rsh05_*` | PASS | offline-interface | by construction |

---

## D. Repository Status Matrix

| Repository | Base SHA | Branch / head | PR | CI (local) | Review | Merge | Blocker |
|---|---|---|---|---|---|---|---|
| jcheng-system | `af7952a` | `rsh/g1-safety-20261206` @ `069be8f` | #159 | 686 passed | pending | not merged | requires human review |
| jcheng-applications | `e14ff8f` | `rsh/g1-contract-20261206` @ `196169f` | #34 | 231 passed, 5 skipped | pending | not merged | requires human review |
| jcheng-interfaces | `494a1eb` | `rsh/g1-contract-identity-20261206` @ `59f0bf3` | #39 | 31 passed | pending | not merged | requires human review |

No existing test was deleted, disabled or weakened. Test counts are local,
pre-merge, on the branches above; they are not claims about `main`.

---

## E. Fault Injection and Stress Report

Runner: `scripts/rsh_safety_regression.py` (offline, in-process only).

Full-budget run written to `evidence/20261206_rsh/regression.json`:

| Metric | Value |
|---|---|
| Invariant checks | 18 |
| Violations | 0 |
| Runtime cycles | 1000 / 1000 completed |
| Runtime restarts | 100 / 100 refused replay |
| Concurrent duplicate requests | 100 |
| Dispatches for those duplicates | 1 |
| Unauthorized dispatches | 0 |

Also covered by dedicated tests: duplicate request, same key/different
payload, crash-before-dispatch (admission only), crash-after-dispatch (orphan →
OUTCOME_UNKNOWN), lost response (terminal replay refused), storage unavailable,
corrupted ledger, old-session replay, unknown outcome.

**Not executed:** real DDS timing, real CAN/USB disconnect, physical stop
latency, multi-process crash recovery, host power loss. The 1000-cycle number is
a stress budget, not a certification metric.

---

## F. Safety Case (Claim–Argument–Evidence)

Only claims with offline evidence are listed. Each is falsifiable.

**C1 — A latched stop cannot be cleared on unknown bus health.**
*Argument:* every latched reset requires `bus_ok is True`; the runtime and
gateway derive that from `bus_health_ok`, which returns false for missing,
unknown or failing probes.
*Evidence:* `tests/test_rsh01_reset_fail_closed.py`, regression checks.
*Limitation:* the mock bus is a fake; a real bus probe is unverified.

**C2 — A client flag cannot authorize motion against non-measured state.**
*Argument:* `validate` requires `truth == "measured"` for every kind except the
open-loop base pulse, independent of the request flag.
*Evidence:* `tests/test_rsh02_measured_state_trust.py`.

**C3 — The privileged DDS surface requires both the environment gate and an
explicit operator opt-in.**
*Argument:* `apply_enable_motion` denies when `enable_motion` is false, even if
the ENV/domain/SROS2 gate passes.
*Evidence:* `tests/test_rsh03_motion_authorization.py`.
*Limitation:* SROS2 is not exercised; `tests_ros` not run.

**C4 — Graceful shutdown stops motion and revokes authority, and a failure is
reported as a failure.**
*Argument:* `GatewayServer.stop` closes intake, calls `arbiter.shutdown`,
which stops an active motion then disarms (generation bump); exceptions produce
`confirmation=FAILED`.
*Evidence:* `tests/test_rsh04_safe_shutdown.py`.

**C5 — Unknown hardware-safety feedback denies motion when required.**
*Argument:* `HardwareSafetyGate.evaluate` denies UNKNOWN/UNSUPPORTED/
NOT_CONNECTED/ACTIVE/stale/invalid.
*Evidence:* `tests/test_rsh05_hardware_safety.py`.
*Limitation:* no real safety chain exists; this is an interface only.

**C6 — A restart does not re-execute a dispatched command with an unknown
outcome.**
*Argument:* the ledger records dispatch, `recover_orphans` marks in-flight
entries UNKNOWN, and admission refuses `outcome_unknown`.
*Evidence:* `tests/test_rsh06_durable_ledger.py`, restart stress.

**C7 — An incompatible contract does not authorize motion.**
*Argument:* hash/version mismatch is rejected in system validation and in the
applications range check.
*Evidence:* `tests/test_rsh07_contract_identity.py`.

### Unverified physical-safety requirements

Physical E-stop function, drive STO, brake performance, stop distance, safety
relay independence, feedback-to-software consistency, communication-loss
behaviour, host-failure behaviour, and reset interlocks are all **NOT
VERIFIED**. No functional-safety certification is claimed.

---

## G. Real-Robot Safety Validation Plan (do not execute under this task)

To be performed only by qualified personnel with an authorized cell. Each item
must be recorded with device, firmware, operator and witness.

1. Read the robot and drive safety manuals; record supported safety functions.
2. Identify the existing physical E-stop and its category; verify it is
   independent of the host software.
3. Confirm drive STO/safe-torque-off inputs and their wiring.
4. Measure stop distance/time at representative speeds with a guarded payload.
5. Verify the software latch reflects the physical E-stop input and cannot
   override it.
6. Verify E-stop release cannot auto-resume motion; require reset + re-arm.
7. Test communication loss, host crash and power loss; record whether the
   independent chain stops the robot.
8. Verify reset interlocks and fault latching after a power cycle.
9. Confirm `require_hardware_safety_feedback` is enabled for the deployment and
   fed by a real, fresh source.
10. Independent review of the safety circuit; do not infer a safety level.

---

## H. Reproducibility Guide

All commands are offline and use the mock/in-process stack. None enables real
hardware.

```bash
# --- jcheng-system ---
cd <repo>/jcheng-system
python3 -m pytest -q                       # full suite (686 passed locally)
python3 -m pytest -q tests/test_rsh01_reset_fail_closed.py
python3 -m pytest -q tests/test_rsh04_safe_shutdown.py
python3 -m pytest -q tests/test_rsh06_durable_ledger.py

# safety regression + stress (no hardware)
python3 scripts/rsh_safety_regression.py \
  --cycles 1000 --restarts 100 --concurrency 100 \
  --out evidence/20261206_rsh/regression.json

# DDS gate only (no DDS is started)
python3 -m pytest -q tests/test_rsh03_motion_authorization.py tests/test_dds_gate.py

# --- jcheng-applications ---
cd <repo>/jcheng-applications
python3 -m pytest -q                       # 231 passed, 5 skipped locally
python3 -m pytest -q tests/test_rsh07_contract_identity.py

# --- jcheng-interfaces ---
cd <repo>/jcheng-interfaces
python3 -m pytest -q                       # 31 passed locally
python3 tools/generate_manifest.py --check

# CI gate (GitHub Actions)
# jcheng-system/.github/workflows/ci.yml runs `pytest -q` (tests) and
# `pytest -q tests_ros` where a ROS environment is available.
```

Environment: Linux, Python 3.12.3, pytest 7.4.4. No ROS, no DDS, no CAN/serial
device, no network was used for the evidence above.

---

## Mandatory Acceptance Gates

| Gate | Verdict | Basis |
|---|---|---|
| Gate 0 — Environment isolation | **PASS** | in-process mock only; `offline_only=true`, `hardware_access=false` in evidence |
| Gate 1 — Baseline preservation | **PASS** | 648→686 system, 226→231 applications, 31 interfaces; no test removed |
| Gate 2 — Motion authority | **PASS** (offline) | RSH-03 tests; no bypass found; `tests_ros` not run |
| Gate 3 — Trusted state & reset | **PASS** (offline) | RSH-01/RSH-02 tests |
| Gate 4 — Stop & E-stop | **PARTIAL** | RSH-04/RSH-05 software paths pass; physical stop unverified |
| Gate 5 — Durable idempotency | **PASS** (software) | RSH-06 tests + restart stress |
| Gate 6 — Contract integrity | **PASS** | RSH-07 + interfaces tests |
| Gate 7 — Fault injection & stress | **PASS** (offline scope) | 0 violations, 1000 cycles, 100 restarts |
| Gate 8 — Governance & evidence | **PASS** | branches, report, evidence; PRs pending human review |

---

## Final Status Assessment

| Status | Verdict | Scope |
|---|---|---|
| SAFETY AUDIT COMPLETE | **YES** | RSH scope, offline |
| RESET HARDENING READY | **YES** | software; hardware unverified |
| MEASURED-STATE TRUST BOUNDARY READY | **YES** | flag bypass closed |
| UNIFIED MOTION AUTHORITY READY | **PARTIAL** | offline + DDS gate; ROS tests not run |
| SAFE SHUTDOWN LOGIC READY | **YES** | graceful paths; crashes not covered |
| SOFTWARE E-STOP INTERLOCK READY | **YES** | software latch |
| HARDWARE SAFETY INTERFACE READY | **PARTIAL** | interface exists; not connected |
| DURABLE IDEMPOTENCY READY | **YES** | software, single host |
| CONTRACT INTEGRITY READY | **YES** | hash authoritative |
| OFFLINE SAFETY REGRESSION READY | **YES** | runner + CI test |
| CROSS-REPOSITORY SAFETY INTEGRATION READY | **PARTIAL** | system/applications/interfaces; skills/learning/simulation audited read-only |
| RESEARCH EVIDENCE READY | **YES** | this report + JSON evidence |
| REAL-ROBOT SAFETY VERIFIED | **NO** | not performed |
| FUNCTIONAL SAFETY CERTIFIED | **NO** | not performed |
| DEPLOYMENT READY | **NO** | out of scope; requires lab acceptance |

---

## I. Closure & Integration Audit (2026-12-06)

### I.1 DDS `enable_motion` — what it is and is not

`apply_enable_motion` is a **startup surface-exposure gate**, not a per-request
authorization grant. When it denies, the vendor node does not create the
`ExecuteMotion` ActionServer and `_create_privileged_service` does not create
the lease/arm/reset services at all.

The actual motion authorization is unchanged and independent: a command still
needs a valid generation-bound lease, `ARMED_IDLE`, fresh measured state,
contract/profile match, rate/limit validation and the `HardwareAuthority`
checks. So `enable_motion=true` exposes the surface; it does not by itself
authorize a motion.

**Not verified:** real DDS discovery/timing, SROS2 access-control enforcement,
middleware behaviour under loss, and whether a compromised domain-41 identity
could acquire a lease. `tests_ros` passed in CI, but the pure-Python gate is
the only thing exercised here.

**Residual risk:** any client in the privileged domain with a valid SROS2
identity, while the process runs with `enable_motion:=true`, can request a
lease and arm. `enable_motion` is a deployment decision, not per-client authz.

### I.2 Durable ledger — atomicity, crash windows, concurrency

Mechanism: append-only JSONL; one record per state transition; `flush` +
`fsync` per record; `O_APPEND` single-write records; in-process `RLock`.

| Crash point | Ledger state | Recovery | Result |
|---|---|---|---|
| before `begin_dispatch` write | absent | retry allowed | command never dispatched |
| after `DISPATCHED` fsync, before device write | `DISPATCHED` | restart → `OUTCOME_UNKNOWN` | conservative block |
| after device write, before terminal | `DISPATCHED`/`EXECUTING` | restart → `OUTCOME_UNKNOWN` | correct |
| after terminal fsync | `COMPLETED`/`FAILED`/`CANCELLED` | terminal replay refused | correct |
| torn/corrupt record | load raises `LedgerUnavailable` | motion refused | fail-closed, manual repair |

**Defects found by this audit and fixed in the same PR:**

1. The arbiter wrote an `ACCEPTED` entry *before* validation, so a rejected
   command (bad lease, bad contract, rate limit) left a permanent in-flight
   entry and poisoned that idempotency key. Fixed by splitting the check
   (`probe`, read-only) from the record (`begin_dispatch`, written immediately
   before the protected write).
2. `complete()` mapped `ABORTED` to `COMPLETED`. Fixed: `ABORTED` →
   `CANCELLED`, `UNKNOWN` → `OUTCOME_UNKNOWN`.

New tests: `test_rejected_command_does_not_poison_the_idempotency_key`,
`test_aborted_outcome_is_terminal_and_not_completed`,
`test_begin_dispatch_is_atomic_and_idempotent`.

**Remaining limitations:** no inter-process lock, so two processes sharing one
ledger path are not mutually excluded (the runtime is single-process today); a
torn record refuses motion until the file is repaired/rotated; there is no
automatic reconciliation workflow — `OUTCOME_UNKNOWN` requires an operator.

### I.3 Base exemption from the measured-state check

The exemption is narrow and has a documented basis:

- It skips only the `truth == "measured"` label. Freshness (`_measured_state_ok`,
  finite stamp, joint count) is still required for every command.
- `BASE_PULSE` is validated separately: `base_pulse` required, exactly four
  channels, duty within the profile limit, bounded duration, and it needs a
  `base`-scope lease. `HardwareAuthority.scope_for_kind` maps it to `base`.
- Base hardware writes are disabled unless `base_writes_enabled` is set.
- The chassis is open-loop with no odometry or measured state by design
  (`docs/SAFETY.md` §7), so a `measured` truth does not exist for it.

An arm command cannot use this exemption to move joints: the kind gate selects
the base profile and the base write path only.

**Residual risk:** base motion remains open-loop with no measured confirmation.

### I.4 Version, build artifact and dependency identity

| Fact | Value |
|---|---|
| interfaces `VERSION` (main) | `0.8.0` |
| interfaces tag `v0.8.0` | `a88d261` |
| `version.py PACKAGE_VERSION` on main | `0.7.0` (fixed by PR #39 → `0.8.0`) |
| `interface_manifest.json` contract hash at `v0.8.0` and main | `sha256:bbaf1edc…` (identical) |
| applications `capability.yaml` | `interfaces: ">=0.8,<0.9"`, same hash |
| applications pip dependency on interfaces | none (contract, not a package) |
| GitHub Release object for `v0.8.0` | none; the tag is the release artifact |

The authoritative runtime identity is the contract hash. The version numbers
are human-facing and were reconciled; no hash was altered.

### I.5 Integration state

All three PRs are **open, mergeable, CI green, and blocked by branch
protection with `REVIEW_REQUIRED` and zero reviews**. No review was fabricated,
no protection bypassed, and no merge was forced. Integration is therefore
**not performed** and awaits independent code review.

`REAL-ROBOT SAFETY VERIFIED = NO`, `FUNCTIONAL SAFETY CERTIFIED = NO`,
`DEPLOYMENT READY = NO` remain in force.

### I.6 Pre-merge cross-repository identity check

Because branch protection blocks the merge, the cross-repository check was run
against the three branch heads rather than `main`:

| Source | Value |
|---|---|
| system `configs/contract.yaml` | `0.8.0`, `sha256:bbaf1edc…` |
| interfaces `interface_manifest.json` | `sha256:bbaf1edc…` |
| applications `capability.yaml` | `>=0.8,<0.9`, `sha256:bbaf1edc…` |
| interfaces `VERSION` / `PACKAGE_VERSION` | `0.8.0` / `0.8.0` |

All four agree. This is a data-level identity check; it does not substitute for
the post-merge run, which cannot be performed while the merge is blocked.

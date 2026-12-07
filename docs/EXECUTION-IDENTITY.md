# Execution identity and uncertain-lease recovery (D19)

Status: ROS-free primitives + tests; **not wired** to authority, storage or a
database yet. Provenance: A16 D19; JCR-MMR-002-Agent PROJECT_STATUS 4.5.4–4.5.5;
`phase1-d19` MVE (8 tests).

## Why

RESS returns `sequence_id` as uint64. The donor stored it in SQLite `INTEGER`
(max 2^63−1), so `2^63` raised `OverflowError`; `_update_record()` swallowed it,
the record stayed `submitting`, the lease became `uncertain`, and preflight
blocked on `motion_store`.

## Rules

- `ExecutionId`: canonical decimal TEXT in `0..2^64-1`; accepts int or decimal
  string, rejects bool/negative/`+`/fraction/empty/overflow. `to_text()` is the
  only storage/comparison/log form.
- `assess_uncertain_lease_recovery(evidence)`: requires exact `record_id` and
  `execution_id`, `lease_state="uncertain"`, terminal, measured completion,
  quiet, joint delta ≤0.02 rad (configurable), no other open execution under
  the lease, and a `sha256:` evidence receipt. Any failure is a stable reason
  (`RECORD_ID_MISSING`, `LEASE_NOT_UNCERTAIN`, `NOT_TERMINAL`,
  `NOT_MEASURED_COMPLETION`, `NOT_QUIET`, `JOINT_DELTA`,
  `OTHER_OPEN_EXECUTIONS`, `EVIDENCE_MISSING`).

## Tests

`tests/test_execution_identity.py` (8): uint64 boundaries, overflow/negative/
`+`/fraction/empty, bool, TEXT preserves 2^63, numeric ordering, full recovery
pass, every gate failure, non-finite delta, inclusive 0.02 rad threshold.

## Not done

- No migration of any existing column; no SQLite backup/transaction.
- No authority/lease integration; the module is a primitive for the next R4/D19
  step, not a second state source.
- Recovery is never automatic in CI or scripts; a real recovery needs an
  operator/transaction.

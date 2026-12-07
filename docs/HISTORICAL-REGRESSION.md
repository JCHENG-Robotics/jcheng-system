# Historical experience regression

> Offline regression capability over the immutable JCR-MMR-002 corpus. It uses the
> ROS-free `MockStack`/`MockStreamingBridge`; it never joins DDS, opens a device,
> loads a vendor stack or commands a real robot. It is **not** a production gate.

## Why

HXM-20261202 produced five runtime findings from historical trajectories. HXE
turns the validated ones into a repeatable offline suite so a later change to
the arbiter or streaming path can be checked against the same motion corpus.

## Levels

| level | corpus | cases | purpose |
|---|---|---|---|
| `smoke` | 1 episode | nominal continuation + operator stop | fast local check |
| `regression` | one episode per session (8) | all cases | pre-merge regression |
| `full` | all manifest episodes (32 in the recorded run) | all cases + full replay | stress/evidence run |

Cases: nominal continuation, rate limiting, duplicate idempotency key,
out-of-order skip/rewind, stale measured state, lease expiry, lease revoke,
operator stop and terminal semantics.

## Safety

- The stock 0.08 rad start-distance rule is kept. The harness time-scales and
  interpolates the historical motion so each step stays under it; it never
  raises the safety bound.
- The 16-joint `historical_bench` profile is a run-local test fixture, not a
  device profile. Raw trajectories are only replayed through the mock; they are
  never sent to an incompatible device.
- The external corpus manifest stays outside the repository. Evidence records
  episode ids, case outcomes and the manifest SHA-256 only.

## Run

```bash
python3 scripts/historical_regression.py \
  --repo . --corpus /path/to/corpus.json --level regression \
  --out /path/to/report.json
```

Corpus schema `jcheng.system.historical-corpus.v1`:

```json
{"schema": "jcheng.system.historical-corpus.v1",
 "joints": [{"name": "joint1", "lower": -3.0, "upper": 3.0}],
 "episodes": [{"id": "dataset/ep", "session": "dataset",
               "npz": "/external/ep.npz", "start": 0, "end": 500}]}
```

The `.npz` needs an `action` array with shape `(T, D)`; `source_ms` is optional.

## Evidence

`evidence/20261203_historical_regression/` records the three levels. The CI
fixture (`tests/test_historical_regression_fixture.py`) builds a synthetic
16-joint trajectory, so the harness itself is exercised without the external
corpus.

## Promotion

Promotion to a required gate needs a separate Board decision, a stable corpus
hash and a review of the runtime contract items (frame idempotency/ordering and
the 20 commands/s cap). This repository change does not enable such a gate.

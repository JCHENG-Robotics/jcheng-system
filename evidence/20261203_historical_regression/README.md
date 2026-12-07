# Historical experience regression — evidence 2026-12-03

Offline MockStack runs against the external JCR-MMR-002 corpus (HXM-20261202). No ROS,
DDS, hardware or real-robot motion. The corpus manifest is external and is not
committed; its SHA-256 is recorded in each report.

| level | episodes | nominal all COMPLETED | wall |
|---|---|---|---|
| smoke | 1 | yes | 0.2 s |
| regression | 8 (one per session) | yes | 1.4 s |
| full | 32 (four per session) | yes | 5.5 s |

Case results in `regression.json` / `full.json` include rate limiting, duplicate
key, out-of-order, stale state, lease expiry, lease revoke and operator stop.

Harness: `scripts/historical_regression.py`; CI fixture:
`tests/test_historical_regression_fixture.py`. This is evidence, not a mandatory
production gate.

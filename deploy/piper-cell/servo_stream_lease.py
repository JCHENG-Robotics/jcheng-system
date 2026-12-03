#!/usr/bin/env python3
"""Arm + lease helper for the in-process 20 Hz servo stream (P5).

The stream host (``piper_gateway_node`` with ``servo_stream_target`` set)
runs the control loop only while a lease held by ``--holder`` owns the arm
scope. This helper is the operator's admission step: it arms, acquires the
lease and renews it at ``--renew-hz`` until Ctrl-C, then releases it (the
stream sees the lease disappear and stops with a latched hold).

It never sends a setpoint and never moves the arm by itself.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))

from servo_cartesian_session import (  # noqa: E402
    CONFIRM_ARM,
    _get,
    _request,
)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8768")
    parser.add_argument("--token-file", required=True)
    parser.add_argument("--operator", default="operator")
    parser.add_argument("--holder", default="operator")
    parser.add_argument("--ttl-ms", type=int, default=30_000)
    parser.add_argument("--renew-hz", type=float, default=5.0)
    parser.add_argument("--checklist-hash", default="servo-stream-20261203")
    parser.add_argument("--duration-s", type=float, default=0.0,
                        help="0 = until Ctrl-C")
    args = parser.parse_args(argv)

    token = Path(args.token_file).read_text(encoding="utf-8").strip()
    if not token:
        raise SystemExit("empty gateway token")
    contract_payload = _get(args.url, token, "/v1/contract")
    contract = contract_payload["contract"]
    profile_hash = contract_payload["profile_hash"]
    arm = _request(args.url, token, "POST", "/v1/safety/arm", {
        "operator_id": args.operator,
        "checklist_hash": args.checklist_hash,
        "confirm_phrase": CONFIRM_ARM,
        "contract": contract,
        "profile_hash": profile_hash,
    })
    print("armed:", (arm.get("safety") or {}).get("state"))
    lease = _request(args.url, token, "POST", "/v1/leases", {
        "holder": args.holder,
        "scope": "arm",
        "mode": "exclusive",
        "priority": 100,
        "ttl_ms": args.ttl_ms,
        "deadman_required": True,
        "contract": contract,
    })
    lease_id = str(lease["lease_id"])
    print("lease:", lease_id, "deadman_ms:", lease.get("deadman_ms"))
    period = 1.0 / max(1.0, float(args.renew_hz))
    started = time.monotonic()
    try:
        while True:
            if args.duration_s > 0 and time.monotonic() - started >= args.duration_s:
                break
            _request(args.url, token, "POST",
                     f"/v1/leases/{lease_id}/renew",
                     {"holder": args.holder, "ttl_ms": args.ttl_ms,
                      "contract": contract})
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        released = _request(args.url, token, "DELETE",
                            f"/v1/leases/{lease_id}", {"holder": args.holder})
        print("released:", released)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

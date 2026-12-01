#!/usr/bin/env python3
"""Read-only monitor for the PiPER supplementary E-stop test.

This script **never** sends motion, stop, ``0x150=0x02`` or ``0x471``. It
polls the gateway's ``/v1/state`` and ``/v1/safety`` while an operator presses
the external physical E-stop, and writes a JSON record with the measured
joint sag and the safety latch.

Usage::

    JCHENG_PIPER_GATEWAY_TOKEN=... python3 supplementary_stop_monitor.py \
        --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT --duration 15

The operator must be at the physical button and the power cutoff. This is a
non-certified supplementary-stop test, not an ISO 13850 validation.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import time
import urllib.error
import urllib.request

BASE = "http://127.0.0.1:8768"
CONFIRM_PHRASE = "I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT"
SUPPLEMENTARY = "supplementary stop (non-certified"


def call(path: str, timeout: float = 3.0) -> dict:
    token = os.environ.get("JCHENG_PIPER_GATEWAY_TOKEN", "")
    request = urllib.request.Request(
        BASE + path,
        headers={"Authorization": f"Bearer {token}"},
    )
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.load(response)


def _max_delta(first: list[float], last: list[float]) -> list[float] | None:
    if not first or len(first) != len(last):
        return None
    return [abs(float(b) - float(a)) for a, b in zip(first, last)]


def _parse_candump(path: Path) -> dict[str, int]:
    """Count 0x150 0x01/0x02 and 0x471 frames in a candump log.

    This is informational. The script does not require a candump log and does
    not send CAN frames.
    """

    counts = {"150_01": 0, "150_02": 0, "471": 0}
    pattern = re.compile(
        r"\b(?:0x)?([0-9A-Fa-f]{3})\b.*?\[8\]\s+"
        r"([0-9A-Fa-f]{2}(?:\s+[0-9A-Fa-f]{2}){7})"
    )
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        match = pattern.search(line)
        if not match:
            continue
        can_id = match.group(1).upper()
        data = match.group(2).upper().split()
        if can_id == "150" and data[0] == "01":
            counts["150_01"] += 1
        elif can_id == "150" and data[0] == "02":
            counts["150_02"] += 1
        elif can_id == "471":
            counts["471"] += 1
    return counts


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--rate-hz", type=float, default=16.0)
    parser.add_argument(
        "--confirm",
        required=True,
        help=f"must equal {CONFIRM_PHRASE!r}",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("supplementary_stop_monitor.json"),
    )
    parser.add_argument(
        "--candump-log",
        type=Path,
        default=None,
        help="optional candump log to count 0x150/0x471 frames (read-only)",
    )
    parser.add_argument(
        "--expect-supplementary",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="exit 2 when the non-certified label never appears",
    )
    args = parser.parse_args()

    if args.confirm != CONFIRM_PHRASE:
        parser.error(f"--confirm must be {CONFIRM_PHRASE!r}")
    if not os.environ.get("JCHENG_PIPER_GATEWAY_TOKEN"):
        parser.error("JCHENG_PIPER_GATEWAY_TOKEN is required")
    if args.rate_hz <= 0 or args.duration <= 0:
        parser.error("--duration and --rate-hz must be positive")

    samples: list[dict] = []
    first_positions: list[float] | None = None
    last_positions: list[float] | None = None
    supplementary_at: float | None = None
    started = time.monotonic()
    period = 1.0 / args.rate_hz

    while True:
        elapsed = time.monotonic() - started
        if elapsed >= args.duration:
            break
        try:
            state = call("/v1/state")
            safety = call("/v1/safety")
        except (urllib.error.URLError, TimeoutError, OSError, ValueError) as exc:
            samples.append({"t": round(elapsed, 4), "error": str(exc)})
            time.sleep(period)
            continue

        positions = [float(value) for value in state.get("positions", [])]
        if first_positions is None and positions:
            first_positions = positions
        if positions:
            last_positions = positions
        violations = [str(item) for item in safety.get("violations", [])]
        codes = [str(item) for item in safety.get("violation_codes", [])]
        if supplementary_at is None and any(
            SUPPLEMENTARY in item for item in violations
        ):
            supplementary_at = elapsed
        samples.append(
            {
                "t": round(elapsed, 4),
                "positions": positions,
                "stop_latched": bool(safety.get("stop_latched", False)),
                "safety_state": str(safety.get("state", "")),
                "violation_codes": codes,
                "violations": violations,
            }
        )
        time.sleep(period)

    deltas = (
        _max_delta(first_positions, last_positions)
        if first_positions is not None and last_positions is not None
        else None
    )
    frames = _parse_candump(args.candump_log) if args.candump_log else None
    summary = {
        "samples": len(samples),
        "supplementary_at_s": None if supplementary_at is None else round(supplementary_at, 4),
        "stop_latched_final": bool(
            samples and samples[-1].get("stop_latched", False)
        ),
        "max_abs_delta_rad": None if deltas is None else [round(v, 6) for v in deltas],
        "candump_frames": frames,
        "warning": (
            "non-certified supplementary stop; not an ISO 13850 E-stop"
        ),
    }
    payload = {
        "schema_version": 1,
        "backend": BASE,
        "confirm": args.confirm,
        "duration_s": args.duration,
        "rate_hz": args.rate_hz,
        "summary": summary,
        "samples": samples,
    }
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"wrote {args.output}")
    if args.expect_supplementary and supplementary_at is None:
        print("FAIL: the non-certified supplementary label never appeared")
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Offline stop-measurement parser for E10 (draft, no hardware access).

Separates four event layers that must never be conflated:
  ui_trigger          operator/UI stop request
  gateway_accepted    gateway HTTP accepted (S1)
  backend_confirmed   backend/gateway confirmed (S2)
  physical_stop       independent instrument view of motion stop (S3)

Each event has a timestamp, clock id and source. Cross-clock durations require a
declared clock alignment; otherwise the trial is rejected as ``clock_unsynchronized``.
The parser reports per-trial latencies, rejects incomplete/out-of-order trials,
and aggregates max/p95/mean. A missing or insufficient sample set is reported as
``inconclusive``, never as a pass. The 100 ms bound is the platform-plan target;
the final start/end events, sample count and statistic are frozen with the site
and independent QA before E10.
"""

from __future__ import annotations

import argparse
import json
import math
import sys

EVENTS = ("ui_trigger", "gateway_accepted", "backend_confirmed", "physical_stop")
DURATIONS = (
    ("ui_to_gateway_accepted_ms", "ui_trigger", "gateway_accepted"),
    ("ui_to_backend_confirmed_ms", "ui_trigger", "backend_confirmed"),
    ("ui_to_physical_stop_ms", "ui_trigger", "physical_stop"),
    ("gateway_accepted_to_physical_stop_ms", "gateway_accepted", "physical_stop"),
)
DEFAULT_THRESHOLD_MS = 100.0


def _percentile(values: list[float], pct: float) -> float:
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    rank = (len(ordered) - 1) * (pct / 100.0)
    low = math.floor(rank)
    high = math.ceil(rank)
    if low == high:
        return ordered[low]
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)


def evaluate_trial(trial: dict, *, alignment: dict | None = None) -> dict:
    errors: list[str] = []
    trial_id = trial.get("trial_id")
    if not trial_id:
        errors.append("missing_trial_id")
    events = trial.get("events") or {}
    parsed: dict[str, dict] = {}
    for name in EVENTS:
        event = events.get(name)
        if not isinstance(event, dict):
            errors.append(f"missing_{name}")
            continue
        t = event.get("t_ms")
        clock = event.get("clock")
        if t is None:
            errors.append(f"missing_time_{name}")
        if not clock:
            errors.append(f"missing_clock_{name}")
        if isinstance(t, (int, float)) and clock:
            parsed[name] = {"t_ms": float(t), "clock": clock}

    # Allow explicit same-clock equality or declared alignment offsets (ms).
    offsets = (alignment or {}).get("offsets_ms", {}) if alignment else {}
    base_clock = (alignment or {}).get("base_clock") if alignment else None
    aligned: dict[str, float] = {}
    if not errors:
        if base_clock is None:
            base_clock = parsed["ui_trigger"]["clock"]
        for name, item in parsed.items():
            clock = item["clock"]
            if clock == base_clock:
                offset = 0.0
            elif clock in offsets:
                offset = float(offsets[clock])
            else:
                errors.append("clock_unsynchronized")
                break
            aligned[name] = item["t_ms"] + offset

    resolution = trial.get("instrument_resolution_ms")
    if resolution is None:
        errors.append("missing_instrument_resolution")
    elif not isinstance(resolution, (int, float)) or resolution <= 0:
        errors.append("invalid_instrument_resolution")

    # Uncertainty check: instrument resolution must be fine enough to resolve
    # the declared bound (a common rule: resolution < bound/5; configurable).
    max_resolution = trial.get("max_resolution_ms")
    if isinstance(resolution, (int, float)) and isinstance(max_resolution, (int, float)):
        if resolution > max_resolution:
            errors.append("resolution_insufficient_for_bound")

    durations: dict[str, float] = {}
    if not errors:
        for metric, start, end in DURATIONS:
            value = aligned[end] - aligned[start]
            if value < 0:
                errors.append(f"negative_duration_{metric}")
            durations[metric] = round(value, 3)

    # Post-stop displacement is mandatory independent evidence.
    displacement = trial.get("post_stop_displacement")
    if not isinstance(displacement, list) or not displacement:
        errors.append("missing_post_stop_displacement")

    return {
        "trial_id": trial_id,
        "errors": sorted(set(errors)),
        "durations_ms": durations,
        "post_stop_displacement": displacement if isinstance(displacement, list) else [],
        "ok": not errors,
    }


def aggregate(trials: list[dict], *, threshold_ms: float = DEFAULT_THRESHOLD_MS,
              min_samples: int = 1, alignment: dict | None = None) -> dict:
    results = [evaluate_trial(t, alignment=alignment) for t in trials]
    valid = [r for r in results if r["ok"]]
    seen: dict[str, int] = {}
    for r in results:
        if r["trial_id"] is not None:
            seen[r["trial_id"]] = seen.get(r["trial_id"], 0) + 1
    duplicates = sorted(tid for tid, count in seen.items() if count > 1)

    summary: dict[str, dict] = {}
    for metric, _, _ in DURATIONS:
        values = [r["durations_ms"][metric] for r in valid if metric in r["durations_ms"]]
        if not values:
            summary[metric] = {"count": 0, "max_ms": None, "p95_ms": None, "mean_ms": None,
                               "threshold_ms": threshold_ms, "verdict": "insufficient_samples"}
            continue
        max_v = max(values)
        summary[metric] = {
            "count": len(values),
            "max_ms": round(max_v, 3),
            "p95_ms": round(_percentile(values, 95), 3),
            "mean_ms": round(sum(values) / len(values), 3),
            "threshold_ms": threshold_ms,
            "verdict": "pass" if max_v <= threshold_ms else "exceeded",
        }
    if duplicates:
        overall = "rejected"
    elif len(valid) < min_samples:
        overall = "inconclusive"
    elif any(v["verdict"] == "exceeded" for v in summary.values()):
        overall = "exceeded"
    elif any(v["verdict"] == "pass" for v in summary.values()):
        overall = "pass"
    else:
        overall = "inconclusive"
    return {
        "schema": "jcheng.system.stop_measurement.v1",
        "trials": results,
        "duplicate_trial_ids": duplicates,
        "summary": summary,
        "overall": overall,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="JSON list of trial records")
    parser.add_argument("--alignment", help="JSON clock alignment {base_clock, offsets_ms}")
    parser.add_argument("--threshold-ms", type=float, default=DEFAULT_THRESHOLD_MS)
    parser.add_argument("--min-samples", type=int, default=1)
    parser.add_argument("--out")
    args = parser.parse_args(argv)
    data = json.load(open(args.input, encoding="utf-8"))
    trials = data.get("trials") if isinstance(data, dict) else data
    alignment = json.load(open(args.alignment, encoding="utf-8")) if args.alignment else None
    report = aggregate(trials, threshold_ms=args.threshold_ms,
                       min_samples=args.min_samples, alignment=alignment)
    text = json.dumps(report, indent=2, sort_keys=True)
    if args.out:
        open(args.out, "w", encoding="utf-8").write(text + "\n")
    else:
        print(text)
    return 0 if report["overall"] == "pass" else 2


if __name__ == "__main__":
    sys.exit(main())

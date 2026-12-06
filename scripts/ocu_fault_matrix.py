#!/usr/bin/env python3
"""Run the OCU system fault matrix and a bounded soak, writing evidence JSON."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_system_core"))

from jcheng_system_core.faults import run_fault_matrix, run_soak


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=".")
    parser.add_argument("--out", default="evidence/20261206_ocu_faults")
    parser.add_argument("--cycles", type=int, default=500)
    args = parser.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    matrix = run_fault_matrix(args.root)
    soak = run_soak(args.root, cycles=args.cycles)
    (out / "fault-matrix.json").write_text(json.dumps(matrix, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (out / "soak.json").write_text(json.dumps(soak, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    lines = [
        "# OCU system fault-injection evidence — 2026-12-06",
        "",
        "> Offline mock stack only. No DDS, device, servo or hardware e-stop. The",
        "> software stop latch is not an emergency stop.",
        "",
        f"- fault matrix: {matrix['passed']}/{matrix['total']} passed; failed: {matrix['failed'] or 'none'}",
        f"- soak: {soak['outcomes']}; all completed: {soak['all_completed']}; leak bounded: {soak['leak_bounded']}",
        f"- soak memory delta: {soak['memory_delta_bytes']} bytes; fd delta: {soak['fd_delta']}; thread delta: {soak['thread_delta']}",
        "",
        "## Cases",
        "",
        "| case | invariant | result |",
        "|---|---|---|",
    ]
    for case in matrix["cases"]:
        lines.append(f"| {case['case']} | {case['invariant']} | {'pass' if case['passed'] else 'FAIL'} |")
    lines += [
        "",
        "## What this does not prove",
        "",
        "- Real DDS latency, servo timing, CAN disconnect or hardware stop behaviour.",
        "- That a 500-cycle mock soak predicts long-run behaviour on the robot.",
        "- That any fault can be recovered automatically; the policy is fail-closed.",
    ]
    (out / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {out}: faults {matrix['passed']}/{matrix['total']}, soak {soak['outcomes']}")
    return 0 if matrix["passed"] == matrix["total"] and soak["all_completed"] and soak["leak_bounded"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

"""CI entry point for the RSH safety regression matrix.

Runs the same offline runner with a small budget so the invariants stay
covered in the normal test suite. The full 1000-cycle evidence run is invoked
separately (see docs/RSH-20261206-G1-REPORT.md).
"""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "rsh_safety_regression.py"


def test_offline_safety_regression_matrix(tmp_path: Path) -> None:
    out = tmp_path / "regression.json"
    completed = subprocess.run(
        [
            sys.executable,
            str(SCRIPT),
            "--cycles",
            "25",
            "--restarts",
            "5",
            "--concurrency",
            "8",
            "--out",
            str(out),
        ],
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(out.read_text(encoding="utf-8"))
    assert payload["offline_only"] is True
    assert payload["hardware_access"] is False
    assert payload["violations"] == 0
    assert all(check["passed"] for check in payload["checks"])


def test_registry_ids_are_unique_and_complete() -> None:
    sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_system_core"))
    from jcheng_system_core.safety_invariants import all_ids

    ids = all_ids()
    assert len(ids) == len(set(ids))
    assert ids == tuple(f"RSH-INV-{index:03d}" for index in range(1, 16))

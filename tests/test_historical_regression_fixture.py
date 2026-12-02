"""Historical regression harness fixture (synthetic, no hardware)."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np


def test_historical_regression_smoke_fixture(tmp_path) -> None:
    repo = Path(__file__).resolve().parents[1]
    joints = [{"name": f"joint{i+1}", "lower": -3.0, "upper": 3.0} for i in range(16)]
    t = np.linspace(0, 4 * np.pi, 240)
    action = np.stack([0.2 * np.sin(t + i * 0.1) for i in range(16)], axis=1).astype(np.float32)
    npz = tmp_path / "ep.npz"
    np.savez_compressed(npz, action=action)
    manifest = {
        "schema": "jcheng.system.historical-corpus.v1",
        "joints": joints,
        "episodes": [{"id": "synthetic/ep", "session": "synthetic", "npz": str(npz), "start": 0, "end": len(action)}],
    }
    corpus = tmp_path / "corpus.json"
    corpus.write_text(json.dumps(manifest))
    out = tmp_path / "report.json"
    env = dict(os.environ)
    env["PYTHONPATH"] = str(repo / "ros2_ws/src/jcheng_system_core")
    result = subprocess.run(
        [sys.executable, str(repo / "scripts/historical_regression.py"),
         "--repo", str(repo), "--corpus", str(corpus), "--level", "smoke", "--out", str(out)],
        env=env, cwd=repo, capture_output=True, text=True, timeout=60,
    )
    assert result.returncode == 0, result.stderr
    report = json.loads(out.read_text())
    assert report["level"] == "smoke"
    assert report["results"][0]["nominal"]["terminal"] == "COMPLETED"

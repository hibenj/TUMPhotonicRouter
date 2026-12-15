"""An error of no named class is a defect: traceback, one line, exit code 70 (decision 0022)."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

pytestmark = pytest.mark.e2e

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_a_circuit_whose_build_schematic_raises_ends_with_70(tmp_path: Path) -> None:
    circuit = tmp_path / "raises.py"
    circuit.write_text("def build_schematic():\n    return 1 / 0\n", encoding="utf-8")

    run = subprocess.run(
        [sys.executable, "-m", "photonic_router", "route", str(circuit)],
        cwd=tmp_path,
        env=dict(
            os.environ,
            BROWSER="/bin/true",
            PYTHONPATH=os.pathsep.join([str(REPO_ROOT / "python"), str(REPO_ROOT)]),
        ),
        capture_output=True,
        text=True,
        check=False,
    )

    assert run.returncode == 70, run.stderr[-1500:]
    assert "Traceback (most recent call last):" in run.stderr
    assert run.stderr.splitlines()[-2:] == [
        "ZeroDivisionError: division by zero",
        "internal error: ZeroDivisionError: division by zero",
    ]

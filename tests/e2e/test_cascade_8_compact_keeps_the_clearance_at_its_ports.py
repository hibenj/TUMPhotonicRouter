"""No route of `cascade_8_compact` is closer to a foreign shape than its clearance (issue 187).

The circuit sets `waveguide_clearance_um` to 3.0 um. One net,
`mmi_extra_5,o3 -> mmi_extra_11,o1`, used to bend 2.524 um in front of the
foreign `mmi_extra_6`, inside the lane opened at its own port, and the
verifier warned of it. The cells opened at a port keep the clearance to
foreign shapes now, so the net bends elsewhere and nothing is warned of.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.e2e
def test_cascade_8_compact_has_no_route_closer_than_its_clearance(tmp_path: Path) -> None:
    (tmp_path / "benchmarks").symlink_to(REPO_ROOT / "benchmarks")

    run = subprocess.run(
        [sys.executable, "-m", "photonic_router", "route", "cascade_8_compact"],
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

    assert run.returncode == 0, run.stderr[-1500:]
    (summary,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    assert " ok=yes " in summary
    assert " verifier_errors=0 verifier_warnings=0 " in summary
    assert [line for line in run.stderr.splitlines() if line.startswith("WARNING: ")] == []
    metrics = json.loads(
        (tmp_path / "build/verification/cascade_8_compact_photonic_verification.json").read_text(
            encoding="utf-8"
        )
    )["metrics"]
    assert metrics["waveguide_clearance_um"] == 3.0
    assert metrics["foreign_distance_shortfall_count"] == 0
    assert metrics["smallest_foreign_distance_um"] >= 3.0

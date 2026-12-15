"""A route closer to a foreign shape than `waveguide_clearance_um` is warned of (issue 187).

`cascade_8_compact` sets 3.0 um; one net bends 2.524 um in front of
`mmi_extra_6`, inside the cells opened at its own port. A warning until
those cells follow the number: the run stays `ok=yes`.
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
def test_cascade_8_compact_warns_of_the_net_in_front_of_a_foreign_mmi(tmp_path: Path) -> None:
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
    assert " verifier_errors=0 verifier_warnings=1 " in summary
    assert [line for line in run.stderr.splitlines() if line.startswith("WARNING: ")] == [
        (
            "WARNING: Waveguide for mmi_extra_5_o3_to_mmi_extra_11_o1 "
            "(mmi_extra_5,o3 -> mmi_extra_11,o1) passes instance mmi_extra_6 at 2.524 um, "
            "below waveguide_clearance_um=3."
        )
    ]
    metrics = json.loads(
        (tmp_path / "build/verification/cascade_8_compact_photonic_verification.json").read_text(
            encoding="utf-8"
        )
    )["metrics"]
    assert metrics["smallest_foreign_distance_um"] == pytest.approx(2.524, abs=0.01)
    assert metrics["smallest_foreign_distance_net"] == "mmi_extra_5_o3_to_mmi_extra_11_o1"
    assert metrics["smallest_foreign_distance_instance"] == "mmi_extra_6"

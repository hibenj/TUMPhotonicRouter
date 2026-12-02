"""`scripts/results/compare_paper.py` decides a cell by the verdict of its run.

The archive of a run is `<root>/<benchmark>/<configuration>/<stamp>/` with
`run.txt` (the exit code) and `metrics.json`. The tests build one cell of
the paper's table with the pinned numbers and change one thing.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SOURCES = REPO / "docs" / "paper_table_sources.json"
BENCHMARK, CONFIGURATION = "benes_4x4_flat", "lidar-pure"


def _compare(tmp_path: Path, *options: str, **changed: object) -> subprocess.CompletedProcess[str]:
    cell = json.loads(SOURCES.read_text(encoding="utf-8"))["sources"]["benes_4x4"]["baseline"]
    expected = cell.get("current") or cell
    metrics: dict[str, object] = {
        "ok": "yes",
        "photonic_error_count": 0,
        "crossing_count": expected["crossing_count"],
        "gds_length_um": expected["gds_length_um"],
    }
    for key, value in changed.items():
        if value is None:
            del metrics[key]
        else:
            metrics[key] = value
    run = tmp_path / BENCHMARK / CONFIGURATION / "20260101-000000"
    run.mkdir(parents=True)
    (run / "run.txt").write_text("rc=0 wall=2s\n", encoding="utf-8")
    (run / "metrics.json").write_text(json.dumps(metrics), encoding="utf-8")
    return subprocess.run(
        [
            sys.executable,
            str(REPO / "scripts" / "results" / "compare_paper.py"),
            str(tmp_path),
            str(SOURCES),
            "--only-present",
            *options,
        ],
        capture_output=True,
        text=True,
        check=False,
    )


def test_a_cell_with_the_pinned_numbers_and_a_good_verdict_matches(tmp_path: Path) -> None:
    result = _compare(tmp_path)

    assert result.returncode == 0
    assert "all reproduced cells match" in result.stdout


def test_a_cell_whose_run_is_not_in_order_is_a_mismatch(tmp_path: Path) -> None:
    """The numbers are the pinned ones and the photonic errors are 0; the verdict decides."""
    result = _compare(tmp_path, ok="no")

    assert result.returncode == 1
    assert "MISMATCH ok=no" in result.stdout


def test_an_archive_without_a_verdict_is_a_mismatch(tmp_path: Path) -> None:
    result = _compare(tmp_path, ok=None)

    assert result.returncode == 1
    assert "MISMATCH no verdict" in result.stdout


def test_an_archive_without_a_verdict_is_compared_when_the_caller_says_so(tmp_path: Path) -> None:
    """The archives written before the field, e.g. those of the paper runs."""
    result = _compare(tmp_path, "--archives-without-verdict", ok=None)

    assert result.returncode == 0
    assert "ok (no verdict field)" in result.stdout

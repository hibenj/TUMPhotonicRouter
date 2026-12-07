"""`scripts/results/compare_results.py` decides a cell by the verdict of its run.

The archive of a run is `<root>/<benchmark>/<configuration>/<stamp>/` with
`run.txt` (the exit code) and `metrics.json`. The tests build one cell of
`docs/routed_results.json` with the pinned numbers and change one thing.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PINS = REPO / "docs" / "routed_results.json"
BENCHMARK, CONFIGURATION = "benes_4x4_flat", "lidar-pure"


CONFIGURATIONS = {
    "baseline": "lidar-pure",
    "contribution1": "contribution1",
    "contribution2": "contribution2",
}


def _run_compare(root: Path, *options: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [
            sys.executable,
            str(REPO / "scripts" / "results" / "compare_results.py"),
            str(root),
            str(PINS),
            *options,
        ],
        capture_output=True,
        text=True,
        check=False,
    )


def _compare(tmp_path: Path, *options: str, **changed: object) -> subprocess.CompletedProcess[str]:
    """The three cells of one benchmark with the pinned numbers; `changed` alters the baseline cell."""
    cells = json.loads(PINS.read_text(encoding="utf-8"))["cells"][BENCHMARK]
    for key, configuration in CONFIGURATIONS.items():
        expected = cells[key]
        metrics: dict[str, object] = {
            "ok": "yes",
            "photonic_error_count": 0,
            "crossing_count": expected["crossing_count"],
            "gds_length_um": expected["gds_length_um"],
        }
        if configuration == CONFIGURATION:
            for name, value in changed.items():
                if value is None:
                    del metrics[name]
                else:
                    metrics[name] = value
        run = tmp_path / BENCHMARK / configuration / "20260101-000000"
        run.mkdir(parents=True)
        (run / "run.txt").write_text("rc=0 wall=2s\n", encoding="utf-8")
        (run / "metrics.json").write_text(json.dumps(metrics), encoding="utf-8")
    return _run_compare(tmp_path, "--benchmarks", BENCHMARK, *options)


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


def test_a_named_benchmark_without_a_run_is_a_mismatch(tmp_path: Path) -> None:
    """A results root without runs does not match (finding D1-01 of the review of 2026-12-02)."""
    result = _run_compare(tmp_path, "--benchmarks", BENCHMARK)

    assert result.returncode == 1
    assert result.stdout.count("MISSING") == 3
    assert "all reproduced cells match" not in result.stdout


def test_a_benchmark_that_is_not_named_is_not_compared(tmp_path: Path) -> None:
    result = _compare(tmp_path)

    assert result.returncode == 0
    assert "benes_8x8_flat" not in result.stdout


def test_a_name_the_pins_do_not_hold_is_an_error(tmp_path: Path) -> None:
    result = _run_compare(tmp_path, "--benchmarks", "benes_4x4_flat,no_such_benchmark")

    assert result.returncode == 2
    assert "no_such_benchmark" in result.stderr


def test_the_pins_hold_27_cells_and_the_paper_sources_hold_no_number_of_main() -> None:
    """A number main is held to is in one file (design note 0002)."""
    cells = json.loads(PINS.read_text(encoding="utf-8"))["cells"]
    paper = (REPO / "docs" / "paper_table_sources.json").read_text(encoding="utf-8")

    assert sum(len(variants) for variants in cells.values()) == 27
    assert '"current"' not in paper

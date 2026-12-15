"""The scripts under `scripts/results/` read the verdict of a run from its log."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

RESULTS = Path(__file__).resolve().parents[1] / "scripts" / "results"

_LINE = (
    "SUMMARY benchmark=x ok={ok} nets=81 verifier_errors=0 plm_groups=26 "
    "plm_over_tolerance=0 meander_inserted_um=10.0 electrical_failed_wires=0 "
    "electrical_ok=yes total_s=1.0"
)


def _load(name: str) -> ModuleType:
    sys.path.insert(0, str(RESULTS))
    try:
        spec = importlib.util.spec_from_file_location(f"results_{name}", RESULTS / f"{name}.py")
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        sys.path.remove(str(RESULTS))
    return module


def test_the_metrics_of_an_archive_hold_the_verdict_of_the_last_summary_line(
    tmp_path: Path,
) -> None:
    log = tmp_path / "run.log"
    log.write_text(_LINE.format(ok="yes") + "\n...\n" + _LINE.format(ok="no") + "\n")

    assert _load("summarize_run").log_metrics(log)["ok"] == "no"


def test_the_verdict_is_not_read_from_another_field_that_ends_in_ok(tmp_path: Path) -> None:
    """`electrical_ok=yes` is in the line; a line without `ok=` gives no verdict."""
    log = tmp_path / "run.log"
    log.write_text(_LINE.format(ok="yes").replace(" ok=yes", "") + "\n")

    assert "ok" not in _load("summarize_run").log_metrics(log)


def test_the_path_length_table_reads_the_verdict_and_compares_it(tmp_path: Path) -> None:
    table = _load("plm_table")
    log = tmp_path / "run.log"
    log.write_text(_LINE.format(ok="yes") + "\n...\n" + _LINE.format(ok="no") + "\n")

    assert table.log_cells(log)["ok"] == "no"  # the last line, as in `summarize_run.py`
    pinned = dict.fromkeys(table.EXACT_KEYS, 0) | {"ok": "yes"}
    assert table.mismatches(pinned | {"ok": "no"}, pinned) == ["ok yes->no"]
    assert table.mismatches(dict(pinned), pinned) == []


def test_the_path_length_comparison_misses_a_named_benchmark_without_a_run(capsys) -> None:
    """A results root without runs does not match (finding D1-01 of the review of 2026-12-02)."""
    table = _load("plm_table")
    baseline = {"heater_s_mod": {}, "cascade_8_compact": {}}

    assert table.compare({}, baseline, {"heater_s_mod"}) == 1
    out = capsys.readouterr().out
    assert "| heater_s_mod | MISSING |" in out
    assert "cascade_8_compact" not in out  # not named, not compared


def test_the_path_length_comparison_refuses_a_name_the_baseline_does_not_hold(
    tmp_path: Path, capsys
) -> None:
    table = _load("plm_table")
    pinned = tmp_path / "baseline.json"
    pinned.write_text('{"heater_s_mod": {}}')

    code = table.main([str(tmp_path), "--compare", str(pinned), "--benchmarks", "no_such"])

    assert code == 2
    assert "no_such" in capsys.readouterr().err


def test_the_path_length_table_reads_the_time_of_the_check_of_the_file_and_does_not_compare_it(
    tmp_path: Path,
) -> None:
    table = _load("plm_table")
    log = tmp_path / "run.log"
    log.write_text(
        "      - gds length check: passed=yes nets=81 measured=81 failures=0 "
        "gds_length_check_s=0.32\n" + _LINE.format(ok="yes") + "\n"
    )

    assert table.log_cells(log)["gds_length_check_s"] == 0.32
    assert "gds_length_check_s" in table.INFO_KEYS
    assert "gds_length_check_s" not in (*table.EXACT_KEYS, *table.LENGTH_KEYS)
    assert "gds_length_check_s" not in table.log_cells(_without_the_check(tmp_path))


def _without_the_check(tmp_path: Path) -> Path:
    log = tmp_path / "other.log"
    log.write_text(_LINE.format(ok="yes") + "\n")
    return log

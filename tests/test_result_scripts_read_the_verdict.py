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
    pinned = _pinned(table)
    assert table.mismatches(pinned | {"ok": "no"}, pinned) == ["ok yes->no"]
    assert table.mismatches(dict(pinned), pinned) == []


def test_the_path_length_table_notes_a_run_that_ended_by_one_line(tmp_path: Path) -> None:
    log = tmp_path / "run.log"
    log.write_text(_LINE.format(ok="no") + "\nerror: No route found for n0: a,o2 -> b,o1.\n")

    note = _load("plm_table").log_cells(log)["note"]

    assert note == "error: No route found for n0: a,o2 -> b,o1."


def test_the_path_length_table_notes_a_defect_by_the_line_of_its_traceback(tmp_path: Path) -> None:
    log = tmp_path / "run.log"
    log.write_text(
        "Traceback (most recent call last):\n  File x\nmodule.Odd: a\nb\ninternal error: Odd: a\n"
    )

    assert _load("plm_table").log_cells(log)["note"] == "b"  # as before the line was added


def _pinned(table: ModuleType) -> dict:
    """An entry of a baseline with every compared quantity."""
    compared = (*table.EXACT_KEYS, *table.LENGTH_KEYS, *table.MEASURED_SPREAD_KEYS)
    return dict.fromkeys(compared, 0) | {
        "ok": "yes",
        "measure": "path",
        "stamp": "s",
        "measured_group_spread_um": 0.000422,
        "measured_output_spread_um": 0.000377,
    }


_CHECK = (
    "      - gds length check: passed=yes nets=81 measured=81 groups=26 "
    "largest_spread_um=0.000422 output_spread_um=0.000377 spreads=judged over_tolerance=0 "
    "declared_unmatched=0 largest_length_difference_um=1.13e-10 drawings_equal=81 "
    "drawings_unequal=0 drawings_not_checked=0 measure=path failures=0 gds_length_check_s=0.31\n"
)


def test_the_path_length_table_reads_what_the_check_of_the_file_measured(tmp_path: Path) -> None:
    table = _load("plm_table")
    log = tmp_path / "run.log"
    summary = _LINE.format(ok="yes").replace(
        " electrical_failed_wires",
        " gds_length_errors=0 plm_measured_spread_um=0.000422 electrical_failed_wires",
    )
    log.write_text(_CHECK + summary + "\n")

    cells = table.log_cells(log)
    assert cells["gds_length_errors"] == 0
    assert cells["measure"] == "path"
    assert cells["measured_group_spread_um"] == 0.000422
    assert cells["measured_output_spread_um"] == 0.000377

    # a run without the check, and one whose outputs are not matched
    assert table.log_cells(_without_the_check(tmp_path)).get("gds_length_errors") is None
    assert "measure" not in table.log_cells(_without_the_check(tmp_path))
    log.write_text(_CHECK.replace("output_spread_um=0.000377", "output_spread_um=-"))
    assert table.log_cells(log)["measured_output_spread_um"] is None


def test_the_measured_spreads_are_compared_to_a_tolerance_of_their_own() -> None:
    table = _load("plm_table")
    assert table.MEASURED_SPREAD_TOL_UM == 1e-6
    assert table.TOL_UM == 0.01  # the lengths and the booked spreads, as before
    assert set(table.MEASURED_SPREAD_KEYS).isdisjoint(table.LENGTH_KEYS)
    pinned = _pinned(table)

    def with_group_spread(um: float) -> list[str]:
        return table.mismatches(pinned | {"measured_group_spread_um": um}, pinned)

    assert with_group_spread(0.000423) == []  # 1e-6 um apart: the last printed digit
    assert with_group_spread(0.000424) == [
        "measured_group_spread_um 0.000422->0.000424"  # 2e-6 um apart
    ]
    assert with_group_spread(0.000420) == ["measured_group_spread_um 0.000422->0.000420"]
    assert table.mismatches(pinned | {"measured_output_spread_um": None}, pinned) == [
        "measured_output_spread_um 0.000377->--"
    ]
    # the booked spread keeps its 0.01 um
    assert table.mismatches(pinned | {"group_spread_um": 0.009}, pinned) == []


def test_the_failures_of_the_check_and_its_measure_are_compared_exactly() -> None:
    table = _load("plm_table")
    pinned = _pinned(table)

    assert table.mismatches(pinned | {"gds_length_errors": 1}, pinned) == ["gds_length_errors 0->1"]
    assert table.mismatches(pinned | {"gds_length_errors": None}, pinned) == [
        "gds_length_errors 0->--"
    ]
    assert table.mismatches(pinned | {"measure": "sides"}, pinned) == ["measure path->sides"]


def test_a_compared_quantity_the_baseline_does_not_hold_is_a_mismatch() -> None:
    """An entry written before the check of the file entered the table does not pass unseen."""
    table = _load("plm_table")
    pinned = _pinned(table)
    new = ("gds_length_errors", "measure", *table.MEASURED_SPREAD_KEYS)
    before = {key: value for key, value in pinned.items() if key not in new}

    assert table.mismatches(dict(pinned), before) == [
        f"{key} missing in the baseline" for key in new
    ]
    # also when the run has no value either (it ended before the check)
    assert table.mismatches(dict(before), before) == [
        f"{key} missing in the baseline" for key in new
    ]
    assert table.mismatches(dict(pinned), {}) == [
        f"{key} missing in the baseline"
        for key in (*table.EXACT_KEYS, *table.LENGTH_KEYS, *table.MEASURED_SPREAD_KEYS)
    ]


def test_the_gate_fails_on_a_measured_spread_2e_6_um_off_and_on_one_failure_of_the_check(
    capsys,
) -> None:
    """`plm_gate.sh` is `compare` on two named cells: its exit code and what it prints."""
    table = _load("plm_table")
    pinned = _pinned(table) | {"rc": 0}
    baseline = {"heater_s_mod": pinned, "cascade_8_compact": pinned}
    named = set(baseline)

    assert table.compare({name: dict(pinned) for name in baseline}, baseline, named) == 0
    assert "all PLM cells match" in capsys.readouterr().out

    off = pinned | {"measured_output_spread_um": pinned["measured_output_spread_um"] + 2e-6}
    assert table.compare({"heater_s_mod": dict(pinned), "cascade_8_compact": off}, baseline, named)
    out = capsys.readouterr().out
    assert "| cascade_8_compact | MISMATCH measured_output_spread_um 0.000377->0.000379 |" in out
    assert "1 PLM cell(s) missing or mismatched" in out

    failed = pinned | {"gds_length_errors": 1}
    assert table.compare(
        {"heater_s_mod": failed, "cascade_8_compact": dict(pinned)}, baseline, named
    )
    out = capsys.readouterr().out
    assert "| heater_s_mod | MISMATCH gds_length_errors 0->1 |" in out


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
    assert "gds_length_check_s" not in (
        *table.EXACT_KEYS,
        *table.LENGTH_KEYS,
        *table.MEASURED_SPREAD_KEYS,
    )
    assert "gds_length_check_s" not in table.log_cells(_without_the_check(tmp_path))


def _without_the_check(tmp_path: Path) -> Path:
    log = tmp_path / "other.log"
    log.write_text(_LINE.format(ok="yes") + "\n")
    return log

"""The check of the circuit in the written GDS as a step of a run (`flow_gds_check`, decision 0023).

On files made with KLayout alone and a made-up run without matching: what
the step logs, writes and hands to the verdict, for a file that holds the
circuit, one that does not, one that cannot be read and a run without a file.
"""

from __future__ import annotations

import json
import logging
from pathlib import Path
from types import SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router.flow_gds_check import WrittenFile, WrittenGdsChecks, check_written_gds
from photonic_router.flow_stats import (
    FlowRun,
    RoutingFlowStats,
    format_flow_summary_line,
    parts_not_in_order,
)

from tests.fixtures.written_gds import PathOfFile, write_gds

LINE = [(0, 0), (100_000, 0)]
PINS = {"a": (0, 0), "b": (100_000, 0)}
CHECK = "gds connectivity check:"
REPORT = Path("build") / "verification" / "made_up_gds_verification.json"


def _a_run_in_order() -> RoutingFlowStats:
    stats = RoutingFlowStats()
    stats.benchmark_name = "x"
    stats.net_count = 1
    stats.verification_error_count = 0
    return stats


def _step(
    file: Path | None, given_gds: Path | None = None, **how: int
) -> tuple[WrittenGdsChecks, RoutingFlowStats]:
    """`check_written_gds` as a run without matching calls it, for the net `n` from `a` to `b`."""
    stats = _a_run_in_order()
    given = SimpleNamespace(
        nets=[SimpleNamespace(name="n", p1="a,o1", p2="b,o1")],
        netlist=SimpleNamespace(instances=set(PINS)),
    )
    checks = check_written_gds(
        run=FlowRun("Made_Up", 3, stats),
        given=given,  # type: ignore[arg-type]
        schematic=given,  # type: ignore[arg-type]
        route_result=SimpleNamespace(matched=None),  # type: ignore[arg-type]
        routed_layout=SimpleNamespace(info={}),  # type: ignore[arg-type]
        written=WrittenFile(file, **how),
        given_gds=given_gds,
    )
    return checks, stats


def test_findings_turn_the_verdict_to_no_in_a_part_of_their_own_and_add_no_summary_field() -> None:
    stats = _a_run_in_order()
    fields_before = [field.split("=")[0] for field in format_flow_summary_line(stats).split()]
    assert stats.gds_connectivity_failures is None
    assert stats.as_dict()["gds_connectivity_failures"] is None
    stats.gds_connectivity_failures = ()
    assert parts_not_in_order(stats) == []
    assert " ok=yes " in format_flow_summary_line(stats)

    stats.gds_connectivity_failures = ("one", "two", "three", "four")
    stats.gds_length_failures = ("net n1: long",)
    assert parts_not_in_order(stats) == [
        "the written GDS does not hold the lengths of the path-length matching: net n1: long",
        "the written GDS does not hold the circuit: one; two; three; and 1 more",
    ]
    line = format_flow_summary_line(stats)
    assert " ok=no " in line
    assert [field.split("=")[0] for field in line.split()] == fields_before
    assert stats.as_dict()["gds_connectivity_failures"] == ["one", "two", "three", "four"]


def test_a_file_that_holds_the_circuit_passes_and_is_reported_under_its_key(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    caplog.set_level(logging.INFO)
    monkeypatch.chdir(tmp_path)
    checks, stats = _step(
        write_gds(tmp_path / "f.gds", [LINE], PINS, paths=[PathOfFile("n", LINE)])
    )

    assert checks.connectivity is not None
    assert checks.connectivity.passed
    assert checks.lengths is None
    assert stats.gds_connectivity_failures == ()
    assert stats.gds_length_failures is None
    assert stats.step_times_s["gds_connectivity_check"] > 0.0
    assert "gds_length_check" not in stats.step_times_s
    assert parts_not_in_order(stats) == []
    (line,) = [line for line in caplog.messages if CHECK in line]
    assert line.startswith(f"      - {CHECK} passed=yes nets=1 connected=1 crossings=0 ")
    report = json.loads((tmp_path / REPORT).read_text(encoding="utf-8"))
    assert list(report) == ["connectivity"]
    assert report["connectivity"]["summary"]["passed"] is True


def test_a_file_without_the_strip_of_a_net_ends_not_in_order_and_names_the_net(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """The file as a routing that lost a net would leave it: the pins, the path, no polygon."""
    caplog.set_level(logging.INFO)
    monkeypatch.chdir(tmp_path)
    checks, stats = _step(write_gds(tmp_path / "f.gds", [], PINS, paths=[PathOfFile("n", LINE)]))

    said = "not_connected: n: 0 route polygons end at port a,o1, expected one"
    assert checks.connectivity is not None
    assert not checks.connectivity.passed
    assert stats.gds_connectivity_failures == (said,)
    assert parts_not_in_order(stats) == [f"the written GDS does not hold the circuit: {said}"]
    assert " ok=no " in format_flow_summary_line(stats)
    lines = [line for line in caplog.messages if CHECK in line]
    assert lines[0].startswith(f"      - {CHECK} passed=no nets=1 connected=0 ")
    assert lines[1:] == [f"{CHECK} {said}"]
    assert [record.levelname for record in caplog.records if CHECK in record.message] == [
        "INFO",
        "WARNING",
    ]
    report = json.loads((tmp_path / REPORT).read_text(encoding="utf-8"))["connectivity"]
    assert [finding["kind"] for finding in report["findings"]] == ["not_connected"]
    assert report["nets"] == [{"net": "n", "connected": False, "through": []}]


def test_a_file_that_cannot_be_read_is_a_finding_and_not_an_error_of_the_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    file = tmp_path / "f.gds"
    file.write_bytes(b"no layout")
    checks, stats = _step(file)

    assert checks.connectivity is not None
    (finding,) = checks.connectivity.findings
    assert finding.kind == "not_checked"
    assert finding.text.startswith("the file was not checked: ")
    assert stats.gds_connectivity_failures == (f"not_checked: {finding.text}",)
    assert parts_not_in_order(stats)[0].startswith(
        "the written GDS does not hold the circuit: not_checked: the file was not checked: "
    )


def test_a_run_without_a_file_says_that_the_circuit_was_not_checked(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    caplog.set_level(logging.INFO)
    monkeypatch.chdir(tmp_path)
    checks, stats = _step(None)

    assert checks == WrittenGdsChecks(None, None)
    assert stats.gds_connectivity_failures is None
    assert parts_not_in_order(stats) == []
    assert [line for line in caplog.messages if "check:" in line] == [
        f"      - {CHECK} not run (the layout was shown in KLayout and no GDS was written)"
    ]
    assert not (tmp_path / REPORT).exists()


def test_a_run_stopped_after_one_route_for_debugging_is_not_checked_and_says_so(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """Its file holds only the nets routed up to the stop: here none, which would be a finding."""
    caplog.set_level(logging.INFO)
    monkeypatch.chdir(tmp_path)
    file = write_gds(tmp_path / "f.gds", [], PINS, paths=[PathOfFile("n", LINE)])
    checks, stats = _step(file, debug_stop_after_route_index=31)

    assert checks == WrittenGdsChecks(None, None)
    assert stats.gds_connectivity_failures is None
    assert "gds_connectivity_check" not in stats.step_times_s
    assert parts_not_in_order(stats) == []
    (line,) = [line for line in caplog.messages if "check:" in line]
    assert line == (
        f"      - {CHECK} not run (debug stop after route index 31; the file holds only the "
        "nets routed up to it)"
    )
    assert not (tmp_path / REPORT).exists()


def _given_file(path: Path, tops: int) -> Path:
    """A given GDS with `tops` top cells that draw nothing on the route layer."""
    layout = kdb.Layout()
    for number in range(tops):
        layout.create_cell(f"top_{number}").shapes(layout.layer(99, 0)).insert(kdb.Box(0, 0, 9, 9))
    layout.write(str(path))
    return path


def _a_written_file_that_holds_the_circuit(tmp_path: Path) -> Path:
    return write_gds(tmp_path / "f.gds", [LINE], PINS, paths=[PathOfFile("n", LINE)])


def test_a_given_gds_whose_top_cell_draws_nothing_on_the_route_layer_sets_nothing_aside(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    file = _a_written_file_that_holds_the_circuit(tmp_path)
    _checks, stats = _step(file, _given_file(tmp_path / "given.gds", tops=1))

    assert stats.gds_connectivity_failures == ()
    assert parts_not_in_order(stats) == []


def test_a_given_gds_that_cannot_be_read_any_more_leaves_the_circuit_not_checked(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """What its top cell drew is not known: the check does not go on as if it drew nothing."""
    monkeypatch.chdir(tmp_path)
    file = _a_written_file_that_holds_the_circuit(tmp_path)
    given = tmp_path / "given.gds"
    given.write_bytes(b"no layout")
    _checks, stats = _step(file, given)

    (failure,) = stats.gds_connectivity_failures or ()
    assert failure.startswith(
        f"not_checked: the file was not checked: the given file {given} cannot be read as a layout ("
    )
    assert " ok=no " in format_flow_summary_line(stats)


def test_a_given_gds_without_a_single_top_cell_leaves_the_circuit_not_checked(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    file = _a_written_file_that_holds_the_circuit(tmp_path)
    given = _given_file(tmp_path / "given.gds", tops=2)
    _checks, stats = _step(file, given)

    (failure,) = stats.gds_connectivity_failures or ()
    assert failure == (
        f"not_checked: the file was not checked: the given file {given} has 2 top cells, "
        "expected one"
    )
    assert parts_not_in_order(stats)[0].startswith("the written GDS does not hold the circuit: ")

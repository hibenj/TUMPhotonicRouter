"""How a run ends whose path-length matching fails its acceptance.

The acceptance raises `MatchingFailedError` before the layout is drawn
(`docs/ARCHITECTURE.md`, section 2.17). The run then counts its groups,
writes the report of the matching beside the other reports, prints its
SUMMARY line with `ok=no` and ends by that error; the program turns the
error into exit code 1 and its text, without a traceback. The stages are
replaced here by one that fails; the real run is
`tests/e2e/test_the_matching_reports_the_room.py`.
"""

from __future__ import annotations

import json
import logging
from pathlib import Path

import pytest
from photonic_router import cli
from photonic_router import flow as routing_flow
from photonic_router.config import RoutingConfig
from photonic_router.flow_options import FlowOptions
from photonic_router.flow_stats import RoutingFlowStats, parts_not_in_order
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.records.route_types import MeanderEdgeReport

from tests.fixtures.circuits import circuit_of
from tests.fixtures.path_length import edge_key, meander_report, schematic_from_links

OWN = edge_key("n0", "a,o1", "c,i0")


def _failure(*, failed_groups: list[str], realized_failed_groups: list[str]) -> MatchingFailedError:
    """A failed acceptance over three groups and the group of the outputs."""
    report = meander_report(
        [
            MeanderEdgeReport(
                edge=OWN,
                requested_extra_length_um=149.92,
                status="no_candidate",
                unmatched_length_um=149.92,
            ),
            MeanderEdgeReport(
                edge=edge_key("n1", "b,o1", "c,i1"),
                requested_extra_length_um=40.0,
                status="planned",
                inserted_extra_length_um=40.0,
            ),
        ]
    )
    analysis_info: dict[str, object] = {
        "requirements": [{"edge": {"net_name": "n0"}}, {"edge": {"net_name": "n1"}}],
        "matching_group_diagnostics": [
            {"node_name": "c", "within_tolerance": "c" not in failed_groups},
            {"node_name": "d", "within_tolerance": "d" not in failed_groups},
            {"node_name": "e", "within_tolerance": "e" not in failed_groups},
        ],
        "output_matching_diagnostics": [
            {"node_name": "output_arrivals", "within_tolerance": False},
        ],
        "path_length_acceptance": {
            "passed": False,
            "failed_groups": [{"node_name": name} for name in failed_groups],
            "realized_failed_groups": [{"node_name": name} for name in realized_failed_groups],
        },
    }
    return MatchingFailedError(
        "Path-length matching failed: 1 edge(s) in 1 group(s) retain physical residual.\n"
        "  Undeclared group(s): c.",
        analysis_info=analysis_info,
        meander_report=report,
    )


def _options(stats: RoutingFlowStats | None = None) -> FlowOptions:
    return FlowOptions.from_names(benchmark_name="X", enable_path_length_matching=True, stats=stats)


def _fails_with(monkeypatch: pytest.MonkeyPatch, failure: MatchingFailedError) -> None:
    schematic = schematic_from_links(
        ["a", "b", "c"], {"n0": {"a,o1": "c,i0"}, "n1": {"b,o1": "c,i1"}}
    )

    def fails(*_arguments: object) -> None:
        raise failure

    monkeypatch.setattr(routing_flow, "read_circuit", lambda _: circuit_of(schematic))
    monkeypatch.setattr(routing_flow, "_route_circuit", fails)


def test_the_run_counts_its_groups_and_writes_the_report_before_it_ends(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    monkeypatch.chdir(tmp_path)
    failure = _failure(failed_groups=["c"], realized_failed_groups=["c"])
    _fails_with(monkeypatch, failure)
    stats = RoutingFlowStats()
    stats.path_length_matching_requested = True
    caplog.set_level(logging.INFO)

    with pytest.raises(MatchingFailedError) as raised:
        routing_flow.route_circuit(circuit_of(None), RoutingConfig(), _options(stats))

    assert raised.value is failure
    # the groups as a matching that passed counts them, and the one the acceptance failed
    assert (stats.path_length_groups, stats.path_length_groups_over_tolerance) == (3, 1)
    # no meander was drawn: the length inserted stays unset
    assert stats.meander_inserted_um is None
    # the report of the matching is where the run can still write it
    written = tmp_path / "build" / "verification" / "x_failed_matching.json"
    assert failure.report_file == Path("build/verification/x_failed_matching.json")
    report = json.loads(written.read_text(encoding="utf-8"))
    assert sorted(report) == [
        "benchmark",
        "error",
        "meander_insertion_report",
        "meander_requirements",
        "path_length_analysis",
    ]
    assert report["benchmark"] == "X"
    assert report["error"].startswith("Path-length matching failed: ")
    assert report["meander_requirements"] == failure.analysis_info["requirements"]
    assert [entry["status"] for entry in report["meander_insertion_report"]["results"]] == [
        "no_candidate",
        "planned",
    ]
    # the text of the error names the file from then on
    assert str(failure).splitlines()[-1].endswith(": build/verification/x_failed_matching.json")
    said = [line.strip() for line in caplog.messages]
    assert "- Path-length matching: 2 edge(s) require extra length" in said
    assert "- Path-length groups: 3 group(s), over_tolerance=1, max_residual=0.000000um" in said
    assert "- Groups that failed the acceptance: 1 (c)" in said
    assert "- Failed matching JSON: build/verification/x_failed_matching.json" in said
    # the check of the written file says once, and truly, why it did not run
    assert [line for line in said if "gds length check:" in line] == [
        "- gds length check: not run (the run ended before a GDS was written)"
    ]


def test_a_report_that_cannot_be_written_does_not_take_the_place_of_the_failure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    monkeypatch.chdir(tmp_path)
    (tmp_path / "build").write_text("a file where the directory would be", encoding="utf-8")
    failure = _failure(failed_groups=["c"], realized_failed_groups=[])
    _fails_with(monkeypatch, failure)
    stats = RoutingFlowStats()

    with pytest.raises(MatchingFailedError) as raised:
        routing_flow.route_circuit(circuit_of(None), RoutingConfig(), _options(stats))

    assert raised.value is failure and failure.report_file is None
    assert "the report of this matching" not in str(failure).lower()
    assert (stats.path_length_groups, stats.path_length_groups_over_tolerance) == (3, 1)
    assert any(
        message.startswith("the report of the failed matching was not written to build")
        for message in caplog.messages
    )


def test_a_failed_group_of_the_outputs_is_counted_as_over_the_tolerance(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """The group of the outputs is none of the counted groups; a matching that
    fails on it alone does not print `plm_over_tolerance=0`."""
    monkeypatch.chdir(tmp_path)
    failure = _failure(
        failed_groups=["output_arrivals"], realized_failed_groups=["output_arrivals"]
    )
    _fails_with(monkeypatch, failure)
    stats = RoutingFlowStats()
    caplog.set_level(logging.INFO)

    with pytest.raises(MatchingFailedError):
        routing_flow.route_circuit(circuit_of(None), RoutingConfig(), _options(stats))

    assert (stats.path_length_groups, stats.path_length_groups_over_tolerance) == (3, 1)
    said = [line.strip() for line in caplog.messages]
    assert "- Path-length groups: 3 group(s), over_tolerance=0, max_residual=0.000000um" in said
    assert "- Groups that failed the acceptance: 1 (output_arrivals)" in said


def test_the_summary_line_says_no_with_the_matching_fields_filled(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)
    failure = _failure(failed_groups=["c", "d"], realized_failed_groups=["d", "e"])
    _fails_with(monkeypatch, failure)
    stats = RoutingFlowStats()

    with pytest.raises(MatchingFailedError) as raised:
        routing_flow.route_benchmark(RoutingConfig(), _options(stats))

    # the run ends by the error of the matching, not by a second one on top
    assert raised.value is failure
    summary = next(
        line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY ")
    )
    assert " ok=no " in summary
    assert " plm_groups=3 plm_over_tolerance=3 meander_inserted_um=- " in summary
    assert parts_not_in_order(stats)[0] == "the run ended by an error"


def test_the_program_ends_with_1_and_the_text_of_the_failure_without_a_traceback(
    capsys: pytest.CaptureFixture[str],
) -> None:
    failure = _failure(failed_groups=["c"], realized_failed_groups=[])
    failure.report_file = Path("build/verification/x_failed_matching.json")

    def entry() -> None:
        raise failure

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(entry)

    assert ended.value.code == 1
    assert ended.value.__suppress_context__  # no traceback of the error behind the exit
    error = capsys.readouterr().err
    assert error == (
        "error: Path-length matching failed: 1 edge(s) in 1 group(s) retain physical residual.\n"
        "  Undeclared group(s): c.\n"
        "  The report of this matching, with the whole room report as the entry `room` of "
        "`meander_insertion_report`: build/verification/x_failed_matching.json\n"
    )
    assert "Traceback" not in error

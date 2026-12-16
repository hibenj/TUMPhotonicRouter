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
from photonic_router.flow_plm import failed_matching_report_file, forget_failed_matching_report
from photonic_router.flow_stats import RoutingFlowStats, parts_not_in_order
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.records import fallbacks
from photonic_router.records.route_types import MeanderCandidateRequest, MeanderEdgeReport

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
                candidate_requests=(
                    MeanderCandidateRequest("direct_edge", (OWN,), (149.92,), 149.92),
                ),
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
    # the report was made the first way
    assert "plm.failure_not_reported" not in fallbacks.taken()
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
        "candidate_requests",
        "error",
        "meander_insertion_report",
        "meander_requirements",
        "path_length_analysis",
        "room_claim",
    ]
    assert report["benchmark"] == "X"
    assert report["room_claim"] is None  # this failure carries no claim
    assert report["error"].startswith("Path-length matching failed: ")
    assert report["meander_requirements"] == failure.analysis_info["requirements"]
    assert [entry["status"] for entry in report["meander_insertion_report"]["results"]] == [
        "no_candidate",
        "planned",
    ]
    # what was asked of the candidates is in this file, and not in the report's
    # form for the GDS meta info
    own = {
        "net_name": "n0",
        "source": {"instance": "a", "port": "o1"},
        "target": {"instance": "c", "port": "i0"},
    }
    assert report["candidate_requests"] == [
        {
            "edge": own,
            "candidates": [
                {
                    "reason": "direct_edge",
                    "edges": [own],
                    "requested_total_um": [149.92],
                    "requested_for_requirement_um": 149.92,
                }
            ],
        }
    ]
    assert "candidate_requests" not in json.dumps(report["meander_insertion_report"])
    # the text of the error says from then on that no layout was written, and names the file
    assert str(failure).splitlines()[-2:] == [
        "  No layout was written by this run.",
        (
            "  The report of this matching, with the whole room report as the entry `room` of "
            "`meander_insertion_report`: build/verification/x_failed_matching.json"
        ),
    ]
    assert report["error"].splitlines()[-1] == "  No layout was written by this run."
    said = [line.strip() for line in caplog.messages]
    assert "- Path-length matching: 2 edge(s) require extra length" in said
    # one line for the groups: how many there are, and which the acceptance failed
    assert [line for line in said if "roup" in line and "require" not in line] == [
        "- Path-length groups: 3 group(s); failed the acceptance: 1 (c)"
    ]
    # the plan is logged as a plan: no meander was drawn
    assert [line for line in said if line.startswith("- Meander")] == [
        "- Meander plan (not drawn): requested=189.920um, planned=40.000um, unmatched=149.920um"
    ]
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
    # the line does not say `over_tolerance=0` beside a group that failed
    assert "- Path-length groups: 3 group(s); failed the acceptance: 1 (output_arrivals)" in said
    assert not any("over_tolerance=" in line for line in said)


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
    assert (
        " plm_groups=3 plm_over_tolerance=3 meander_inserted_um=- gds_length_errors=- "
        "plm_measured_spread_um=- "
    ) in summary
    assert parts_not_in_order(stats)[0] == "the run ended by an error"


def test_the_program_ends_with_1_and_the_text_of_the_failure_without_a_traceback(
    capsys: pytest.CaptureFixture[str],
) -> None:
    failure = _failure(failed_groups=["c"], realized_failed_groups=[])
    failure.layout_note = "No layout was written by this run."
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
        "  No layout was written by this run.\n"
        "  The report of this matching, with the whole room report as the entry `room` of "
        "`meander_insertion_report`: build/verification/x_failed_matching.json\n"
    )
    assert "Traceback" not in error


def test_the_layout_of_an_earlier_run_is_named_as_not_this_runs_and_left_in_place(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    earlier = tmp_path / "build" / "routed_X.gds"
    earlier.parent.mkdir()
    earlier.write_bytes(b"the layout of a run that passed")
    failure = _failure(failed_groups=["c"], realized_failed_groups=[])
    _fails_with(monkeypatch, failure)

    with pytest.raises(MatchingFailedError):
        routing_flow.route_circuit(circuit_of(None), RoutingConfig(), _options())

    assert str(failure).splitlines()[-2] == (
        "  No layout was written by this run. build/routed_X.gds is the file of an earlier "
        "run and holds nothing of this one."
    )
    # the file is the user's: it is named, not removed
    assert earlier.read_bytes() == b"the layout of a run that passed"


def test_a_run_with_matching_starts_without_the_report_of_an_earlier_failed_matching(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A run that passes after one that failed must not leave the failed
    run's report, with its error, beside its own result."""
    monkeypatch.chdir(tmp_path)
    stale = failed_matching_report_file("X")
    assert stale == Path("build/verification/x_failed_matching.json")
    seen: list[bool] = []

    def routes(*_arguments: object) -> None:
        seen.append(stale.exists())
        raise RuntimeError("the run of this test ends here")

    monkeypatch.setattr(routing_flow, "_route_circuit", routes)

    def run(*, matching: bool) -> None:
        stale.parent.mkdir(parents=True, exist_ok=True)
        stale.write_text('{"error": "of an earlier run"}', encoding="utf-8")
        options = FlowOptions.from_names(benchmark_name="X", enable_path_length_matching=matching)
        with pytest.raises(RuntimeError, match="ends here"):
            routing_flow.route_circuit(circuit_of(None), RoutingConfig(), options)

    run(matching=True)
    # a run without matching says nothing about a matching and leaves the file
    run(matching=False)

    assert seen == [False, True]
    # a file that is not there is no error, and one that cannot be removed a warning
    stale.unlink()
    forget_failed_matching_report("X")
    stale.mkdir()
    forget_failed_matching_report("X")
    assert stale.is_dir()


@pytest.mark.parametrize(
    ("spoil", "error"),
    [
        # a key that JSON cannot write
        (lambda info: info.update({("a", "tuple"): 1}), "TypeError"),
        # an acceptance that is no dict
        (lambda info: info.update({"path_length_acceptance": 3}), "AttributeError"),
    ],
)
def test_an_error_of_the_reporting_does_not_take_the_place_of_the_failure(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
    capsys: pytest.CaptureFixture[str],
    spoil: object,
    error: str,
) -> None:
    monkeypatch.chdir(tmp_path)
    failure = _failure(failed_groups=["c"], realized_failed_groups=[])
    spoil(failure.analysis_info)  # type: ignore[operator]
    _fails_with(monkeypatch, failure)
    caplog.set_level(logging.INFO)
    fallbacks.reset()

    with pytest.raises(MatchingFailedError) as raised:
        routing_flow.route_benchmark(RoutingConfig(), _options(RoutingFlowStats()))

    # the run ends by the failure of the matching, with its text and its verdict
    assert raised.value is failure
    assert str(failure).startswith("Path-length matching failed: 1 edge(s) in 1 group(s)")
    (warning,) = [
        record
        for record in caplog.records
        if record.getMessage() == "the failed path-length matching was not reported"
    ]
    assert warning.levelno == logging.WARNING
    assert warning.exc_info is not None and type(warning.exc_info[1]).__name__ == error
    # going on without the report is a second way, and it is counted by its name
    assert fallbacks.taken() == {"plm.failure_not_reported": 1}
    fallbacks.reset()
    said = [line.strip() for line in caplog.messages]
    assert "- gds length check: not run (the run ended before a GDS was written)" in said
    summary = next(
        line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY ")
    )
    assert " ok=no " in summary


def test_a_residual_that_is_not_a_number_does_not_stop_the_report_of_a_failed_matching(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    monkeypatch.chdir(tmp_path)
    failure = _failure(failed_groups=["c"], realized_failed_groups=[])
    groups = failure.analysis_info["matching_group_diagnostics"]
    groups[0]["max_accepted_unmatched_um"] = None  # type: ignore[typeddict-unknown-key]
    _fails_with(monkeypatch, failure)
    stats = RoutingFlowStats()

    with pytest.raises(MatchingFailedError) as raised:
        routing_flow.route_circuit(circuit_of(None), RoutingConfig(), _options(stats))

    assert raised.value is failure
    assert failure.report_file == Path("build/verification/x_failed_matching.json")
    assert (stats.path_length_groups, stats.path_length_groups_over_tolerance) == (3, 1)
    assert "the failed path-length matching was not reported" not in caplog.messages


def test_the_archive_script_keeps_the_report_the_message_names() -> None:
    """`run_and_archive.sh` removes the directory the run wrote into; the file
    the text of a failed matching points to is copied out of it first."""
    script = Path(__file__).parents[1] / "scripts" / "results" / "run_and_archive.sh"
    name = failed_matching_report_file("BENCH").name

    assert name == "bench_failed_matching.json"
    lines = script.read_text(encoding="utf-8").splitlines()
    copy = lines.index(
        'cp "$wd"/build/verification/"${bench,,}"_failed_matching.json "$out/" 2>/dev/null'
    )
    assert copy < lines.index('rm -rf "$wd"')

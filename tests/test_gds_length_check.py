"""The check of a written GDS in a run with matching (`verify.gds_length_check`, decision 0015).

The files are made here with KLayout alone, and the graph of the matching
by hand: two inputs `a` and `b` whose nets `n1` and `n2` enter the gate
`g` (a matching group), and two nets `n3` and `n4` from `g` to the outputs
`o1` and `o2`. Every port is a pin instance of its own in the file; the
graph names the nodes. Lengths are in database units of 1 nm.
"""

from __future__ import annotations

import itertools
import logging
from pathlib import Path
from types import SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router import flow as routing_flow
from photonic_router.flow_gds_check import WrittenFile, check_written_gds
from photonic_router.flow_options import FlowOptions, PathLengthMatchingOptions
from photonic_router.flow_stats import (
    FlowRun,
    RoutingFlowStats,
    format_flow_summary_line,
    parts_not_in_order,
)
from photonic_router.plm.path_length_diagnostics import (
    REALIZED_PATH_LENGTH_TOLERANCE_UM,
    arrivals_with_net_lengths,
    realized_arrivals,
)
from photonic_router.plm.path_length_graph import (
    NodeIncomingEdgeTiming,
    NodeTiming,
    NodeType,
    PathLengthAnalysisResult,
)
from photonic_router.records import fallbacks
from photonic_router.records.centerline_paths import NET_NAME_PROPERTY, PIECE_NUMBER_PROPERTY
from photonic_router.records.route_keys import PortRef, RoutedEdgeKey
from photonic_router.routing.products import MatchedLengths
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.verify.gds_length_check import (
    OUTPUTS_GROUP,
    RECORD_LENGTH_TOLERANCE_UM,
    GdsLengthCheck,
    MatchingToCheck,
    check_written_lengths,
)

WIDTH_DBU = 500
Line = list[tuple[int, int]]


def _lines(group_apart: int = 0, outputs_apart: int = 0) -> dict[str, Line]:
    """The centre lines of the four nets; `n2` and `n4` longer by the given nanometres."""
    return {
        "n1": [(0, 0), (50_000, 0), (50_000, 40_000), (100_000, 40_000)],
        "n2": [(0, 100_000), (140_000 + group_apart, 100_000)],
        "n3": [(0, 200_000), (60_000, 200_000)],
        "n4": [(0, 300_000), (60_000 + outputs_apart, 300_000)],
    }


def _ends(net: str) -> tuple[tuple[str, str], tuple[str, str]]:
    return ((f"{net}_from", "o1"), (f"{net}_to", "o1"))


NETS = {net: _ends(net) for net in _lines()}


def _write(
    path: Path,
    strips: dict[str, Line],
    paths: dict[str, Line] | None,
    *,
    more_pins: dict[str, tuple[int, int]] | None = None,
    cut: dict[str, list[Line]] | None = None,
) -> Path:
    """A file with a pin at each end of each net, a strip per net and, with `paths`, its path.

    A net of `cut` is drawn as the given pieces in place of one strip.
    """
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("top")
    pin = layout.create_cell("pin")
    pin.add_meta_info(
        kdb.LayoutMetaInfo(
            "kfactory:ports:0",
            {"name": "o1", "port_type": "optical", "trans": kdb.Trans(0, 0)},
            None,
            True,
        )
    )
    pins = dict(more_pins or {})
    for net, line in strips.items():
        pins[f"{net}_from"], pins[f"{net}_to"] = line[0], line[-1]
    for name, (x, y) in pins.items():
        top.insert(kdb.CellInstArray(pin.cell_index(), kdb.Trans(x, y))).set_property(0, name)
    for net, line in strips.items():
        for piece in (cut or {}).get(net, [line]):
            top.shapes(layout.layer(1, 0)).insert(
                kdb.Path([kdb.Point(x, y) for x, y in piece], WIDTH_DBU).polygon()
            )
    for net, line in (paths or {}).items():
        top.shapes(layout.layer(*CENTERLINE_LAYER)).insert(
            kdb.PathWithProperties(
                kdb.Path([kdb.Point(x, y) for x, y in line], WIDTH_DBU),
                {NET_NAME_PROPERTY: net, PIECE_NUMBER_PROPERTY: 0},
            )
        )
    layout.write(str(path))
    return path


def _edge(net: str, source: str, target: str) -> NodeIncomingEdgeTiming:
    key = RoutedEdgeKey(net, PortRef(source, "o1"), PortRef(target, "o1"))
    # the routed length is not what the check reads: any number
    return NodeIncomingEdgeTiming(key, 12345.0, 0.0, 0.0, source_instance=source)


def _analysis() -> PathLengthAnalysisResult:
    def node(name: str, kind: NodeType, delay: float, *edges: NodeIncomingEdgeTiming):
        return NodeTiming(name, kind, delay, 0.0, 0.0, list(edges))

    timings = {
        "a": node("a", NodeType.INPUT, 0.0),
        "b": node("b", NodeType.INPUT, 0.0),
        "g": node("g", NodeType("gate"), 25.5, _edge("n1", "a", "g"), _edge("n2", "b", "g")),
        "o1": node("o1", NodeType.OUTPUT, 0.0, _edge("n3", "g", "o1")),
        "o2": node("o2", NodeType.OUTPUT, 0.0, _edge("n4", "g", "o2")),
    }
    return PathLengthAnalysisResult(
        topological_order=["a", "b", "g", "o1", "o2"],
        node_arrival_um={},
        node_arrival_input_um={},
        node_arrival_output_um={},
        node_timings=timings,
        edge_missing_lengths_um={},
        requirements=[],
    )


def _matching(*declared: str, output_scope: str | None = "all") -> MatchingToCheck:
    return MatchingToCheck(_analysis(), frozenset(declared), output_scope)


def _booked(lines: dict[str, Line]) -> dict[str, float]:
    return {
        net: sum(abs(b[0] - a[0]) + abs(b[1] - a[1]) for a, b in itertools.pairwise(line)) * 0.001
        for net, line in lines.items()
    }


def _check(tmp_path: Path, lines: dict[str, Line], **changes: object) -> GdsLengthCheck:
    file = _write(tmp_path / "f.gds", lines, changes.pop("paths", lines))  # type: ignore[arg-type]
    booked = changes.pop("booked", _booked(lines))
    matching = changes.pop("matching", _matching())
    return check_written_lengths(
        file,
        NETS,
        booked,  # type: ignore[arg-type]
        matching,  # type: ignore[arg-type]
        paths_written=changes.pop("paths_written", True),  # type: ignore[arg-type]
    )


def test_a_file_that_holds_what_was_booked_passes(tmp_path: Path) -> None:
    check = _check(tmp_path, _lines())

    assert check.passed
    assert check.failures == ()
    assert check.measure == "path"
    assert [net.length.measure for net in check.nets] == ["path"] * 4
    assert check.measured == 4
    assert check.largest_length_difference_um == pytest.approx(0.0, abs=1e-9)
    assert [(group.name, group.kind) for group in check.groups] == [
        ("g", "group"),
        (OUTPUTS_GROUP, "outputs"),
    ]
    assert check.largest_spread_um("group") == pytest.approx(0.0, abs=1e-9)
    assert check.largest_spread_um("outputs") == pytest.approx(0.0, abs=1e-9)
    assert check.log_line().startswith(
        "gds length check: passed=yes nets=4 measured=4 groups=1 largest_spread_um=0.000000 "
        "output_spread_um=0.000000 spreads=judged over_tolerance=0 declared_unmatched=0 "
        "largest_length_difference_um="
    )
    assert (
        " drawings_equal=4 drawings_unequal=0 drawings_not_checked=0 measure=path failures=0 "
        "gds_length_check_s=" in check.log_line()
    )
    assert set(check.times_s) == {"read", "measure", "drawings", "spreads"}
    assert '"lengths"' in check.report_json()


@pytest.mark.parametrize(("off_um", "passes"), [(5e-7, True), (2e-6, False), (-2e-6, False)])
def test_a_length_off_the_booked_one_fails_and_names_the_net(
    tmp_path: Path, off_um: float, passes: bool
) -> None:
    assert RECORD_LENGTH_TOLERANCE_UM == 1e-6
    booked = _booked(_lines())
    booked["n3"] += off_um
    check = _check(tmp_path, _lines(), booked=booked)

    assert check.passed is passes
    if not passes:
        (failure,) = check.failures
        assert failure.startswith(
            f"net n3: the file holds 60.000000 um and the record books {60 + off_um:.6f} um, "
        )
        assert "(tolerance 1e-06 um, measured from the path)" in failure


@pytest.mark.parametrize(
    ("group_apart", "outputs_apart", "failing"),
    [
        (2, 0, None),
        (3, 0, "group g: the arrivals differ by 3.000 nm in the file ("),
        (0, 2, None),
        (0, 3, "the outputs: the arrivals differ by 3.000 nm in the file ("),
    ],
)
def test_a_spread_of_the_tolerance_passes_and_one_beyond_fails(
    tmp_path: Path, group_apart: int, outputs_apart: int, failing: str | None
) -> None:
    """Two nanometres exactly is matched (decision 0019); the lengths are booked as drawn."""
    assert REALIZED_PATH_LENGTH_TOLERANCE_UM == 2e-3
    check = _check(tmp_path, _lines(group_apart, outputs_apart))

    assert check.passed is (failing is None)
    spread = check.largest_spread_um("group" if group_apart else "outputs")
    assert spread == pytest.approx((group_apart or outputs_apart) * 1e-3, abs=1e-9)
    if failing is not None:
        (failure,) = check.failures
        assert failure.startswith(failing)
        assert failure.endswith("over the tolerance of 2 nm")
        assert " over_tolerance=1 declared_unmatched=0 " in check.log_line()
    if group_apart == 3:
        assert "n1 at 140.000000 um and n2 at 140.003000 um" in check.failures[0]


def test_a_group_declared_unmatched_is_counted_and_does_not_fail(tmp_path: Path) -> None:
    check = _check(tmp_path, _lines(group_apart=3), matching=_matching("g"))

    assert check.passed
    (group, _outputs) = check.groups
    assert (group.within_tolerance, group.declared_unmatched) == (False, True)
    assert " over_tolerance=1 declared_unmatched=1 " in check.log_line()
    assert check.summary()["groups_declared_unmatched"] == 1
    # shown in the line, and no part of the largest spread that is judged
    assert check.largest_spread_um("group") == pytest.approx(3e-3, abs=1e-9)
    assert check.largest_judged_spread_um == pytest.approx(0.0, abs=1e-9)


def test_the_largest_judged_spread_is_over_the_groups_and_the_outputs(tmp_path: Path) -> None:
    check = _check(tmp_path, _lines(group_apart=1, outputs_apart=2))
    assert check.largest_judged_spread_um == pytest.approx(2e-3, abs=1e-9)

    declared = _matching("g", OUTPUTS_GROUP)
    check = _check(tmp_path, _lines(group_apart=30, outputs_apart=50), matching=declared)
    assert check.passed
    assert check.largest_judged_spread_um is None  # nothing is held to the tolerance

    from_the_sides = _check(tmp_path, _lines(group_apart=7), paths=None, paths_written=False)
    assert from_the_sides.spreads_judged is False
    # reported and not judged there, and the measured number all the same
    assert from_the_sides.largest_judged_spread_um == pytest.approx(7e-3, abs=1e-4)


def test_the_outputs_are_not_judged_when_the_run_does_not_match_them(tmp_path: Path) -> None:
    check = _check(tmp_path, _lines(outputs_apart=500), matching=_matching(output_scope=None))

    assert check.passed
    assert [group.kind for group in check.groups] == ["group"]
    assert " output_spread_um=- " in check.log_line()


def test_outputs_of_one_depth_are_matched_with_each_other(tmp_path: Path) -> None:
    check = _check(tmp_path, _lines(outputs_apart=3), matching=_matching(output_scope="depth"))

    assert [failure[:11] for failure in check.failures] == ["the outputs"]


def test_a_drawing_moved_by_five_nanometres_fails(tmp_path: Path) -> None:
    """The middle run of the path of `n1` lies 5 nm beside the one of the strip."""
    lines = _lines()
    paths = {**lines, "n1": [(0, 0), (50_005, 0), (50_005, 40_000), (100_000, 40_000)]}
    check = _check(tmp_path, lines, paths=paths)

    (failure,) = check.failures
    assert failure.startswith(
        "net n1: the drawing is not its path (the polygon and the widened path differ by "
    )
    assert " drawings_equal=3 drawings_unequal=1 drawings_not_checked=0 " in check.log_line()


def test_a_net_through_a_crossing_component_is_counted_as_not_checked(tmp_path: Path) -> None:
    """The polygon of `n3` is cut between the ports of `c` and `d`; its path is whole."""
    lines = _lines()
    file = _write(
        tmp_path / "c.gds",
        lines,
        lines,
        more_pins={"c": (20_000, 200_000), "d": (40_000, 200_000)},
        cut={"n3": [[(0, 200_000), (20_000, 200_000)], [(40_000, 200_000), (60_000, 200_000)]]},
    )
    check = check_written_lengths(file, NETS, _booked(lines), _matching())

    assert check.passed
    assert check.measured == 4
    assert " drawings_equal=3 drawings_unequal=0 drawings_not_checked=1 " in check.log_line()


def test_a_net_without_a_path_is_not_measured_and_no_spread_is_recomputed(
    tmp_path: Path,
) -> None:
    lines = _lines()
    paths = {net: line for net, line in lines.items() if net != "n2"}
    check = _check(tmp_path, lines, paths=paths)

    assert check.failures == (
        "net n2: not measured (the file has no path named n2)",
        (
            "the spreads of the groups were not recomputed: 1 net(s) of the matching have no "
            "length in the file (n2)"
        ),
    )
    assert check.groups == ()
    assert " measured=3 groups=0 largest_spread_um=- " in check.log_line()


def test_a_net_the_run_has_no_record_of_fails(tmp_path: Path) -> None:
    booked = _booked(_lines())
    del booked["n4"]
    check = _check(tmp_path, _lines(), booked=booked)

    assert check.failures == ("net n4: the run has no record of it to compare the file with",)


def test_a_file_that_cannot_be_read_fails_the_check(tmp_path: Path) -> None:
    file = tmp_path / "no.gds"
    file.write_text("no layout", encoding="utf-8")
    check = check_written_lengths(file, NETS, _booked(_lines()), _matching())

    assert not check.passed
    assert "cannot be read as a layout" in check.failures[0]


def test_a_file_without_paths_takes_the_named_fallback_and_does_not_judge_the_spread(
    tmp_path: Path,
) -> None:
    """From the sides 2 nm cannot be seen: the spread of 3 nm is reported and not judged."""
    fallbacks.reset()
    check = _check(tmp_path, _lines(group_apart=3), paths=None, paths_written=False)

    assert fallbacks.taken() == {"verify.lengths_from_polygon_sides": 1}
    assert check.passed
    assert check.measure == "sides"
    assert check.spreads_judged is False
    assert check.largest_spread_um("group") == pytest.approx(3e-3, abs=1e-9)
    line = check.log_line()
    assert " spreads=reported_not_judged over_tolerance=0 " in line
    assert " drawings_equal=0 drawings_unequal=0 drawings_not_checked=4 measure=sides " in line


def test_a_file_that_lost_the_paths_the_run_wrote_fails(tmp_path: Path) -> None:
    """The sides are measured, and the check does not pass as the weaker one."""
    check = _check(tmp_path, _lines(), paths=None)

    assert check.measure == "sides"
    assert check.failures == (
        "the run wrote centre-line paths and the file holds none; measured from the sides",
    )


def test_with_paths_the_fallback_is_not_taken(tmp_path: Path) -> None:
    fallbacks.reset()
    _check(tmp_path, _lines())

    assert fallbacks.taken() == {}


@pytest.mark.parametrize(("off_um", "passes"), [(0.005, True), (0.0061, False)])
def test_from_the_sides_a_length_is_held_to_five_nanometres_and_five_parts_per_million(
    tmp_path: Path, off_um: float, passes: bool
) -> None:
    """Note 0010, section 3.3: 5 nm + 5 ppm; 140 um allow 5.7 nm."""
    booked = _booked(_lines())
    booked["n2"] += off_um
    check = _check(tmp_path, _lines(), paths=None, booked=booked, paths_written=False)

    assert check.passed is passes
    if not passes:
        assert "measured from the sides" in check.failures[0]
        assert check.failures[0].startswith("net n2: the file holds 140.000000 um")


def test_the_walk_with_net_lengths_is_the_walk_of_the_acceptance() -> None:
    """The same graph walked with the same lengths, given per net and as routed plus extra."""
    analysis = _analysis()
    lengths = {"n1": 140.0, "n2": 140.003, "n3": 60.0, "n4": 61.5}
    for timing in analysis.node_timings.values():
        for edge in timing.incoming_edges:
            edge.routed_length_um = lengths[edge.edge_key.net_name] - 1.0
    extra = {
        (edge.edge_key.net_name, edge.source_instance, "o1", name, "o1"): 1.0
        for name, timing in analysis.node_timings.items()
        for edge in timing.incoming_edges
    }

    assert arrivals_with_net_lengths(analysis, lengths) == realized_arrivals(analysis, extra)
    with pytest.raises(KeyError):
        arrivals_with_net_lengths(analysis, {"n1": 1.0})


def _a_matched_run_in_order() -> RoutingFlowStats:
    stats = RoutingFlowStats()
    stats.benchmark_name = "x"
    stats.net_count = 4
    stats.verification_error_count = 0
    stats.path_length_matching_requested = True
    stats.path_length_groups = 1
    return stats


def test_a_file_that_does_not_hold_turns_the_verdict_to_no_with_the_numbers() -> None:
    stats = _a_matched_run_in_order()
    stats.gds_length_failures = ()
    assert parts_not_in_order(stats) == []

    stats.gds_length_failures = ("net n1: one", "net n2: two", "group g: three", "net n4: four")
    assert parts_not_in_order(stats) == [
        (
            "the written GDS does not hold the lengths of the path-length matching: "
            "net n1: one; net n2: two; group g: three; and 1 more"
        )
    ]
    assert " ok=no " in format_flow_summary_line(stats)
    assert stats.as_dict()["gds_length_failures"] == list(stats.gds_length_failures)


def _flow_check(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, lines: dict[str, Line], **how: object
) -> tuple[GdsLengthCheck | None, RoutingFlowStats, SimpleNamespace]:
    """`check_written_gds` as the flow calls it, on a made-up run."""
    monkeypatch.chdir(tmp_path)
    file = _write(tmp_path / "f.gds", lines, lines)
    records = [
        SimpleNamespace(net_name=net, total_length_um=um) for net, um in _booked(lines).items()
    ]
    stats = _a_matched_run_in_order()
    layout = SimpleNamespace(info={})
    schematic = SimpleNamespace(
        nets=[SimpleNamespace(name=net, p1=f"{net}_from,o1", p2=f"{net}_to,o1") for net in lines],
        netlist=SimpleNamespace(instances={end[0] for net in lines for end in _ends(net)}),
    )
    matched = MatchedLengths(_analysis(), records, None, how.get("declared", ()), "all")  # type: ignore[arg-type]
    checks = check_written_gds(
        run=FlowRun("Made_Up", 3, stats),
        given=schematic,  # type: ignore[arg-type]
        schematic=schematic,  # type: ignore[arg-type]
        route_result=SimpleNamespace(  # type: ignore[arg-type]
            matched=matched if how.get("matching", True) else None,
            debug_artifacts=SimpleNamespace(routed_net_records=records),
        ),
        routed_layout=layout,  # type: ignore[arg-type]
        written=WrittenFile(file if how.get("written", True) else None),
    )
    return checks.lengths, stats, layout


def test_the_flow_logs_one_line_writes_the_report_and_fills_the_verdict(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    caplog.set_level(logging.INFO)
    check, stats, layout = _flow_check(tmp_path, monkeypatch, _lines(group_apart=4))

    assert check is not None
    assert not check.passed
    assert stats.gds_length_failures == check.failures
    assert stats.gds_measured_spread_um == pytest.approx(4e-3, abs=1e-9)
    assert " gds_length_errors=1 plm_measured_spread_um=0.004000 " in format_flow_summary_line(
        stats
    )
    assert "gds_length_check" in stats.step_times_s
    assert parts_not_in_order(stats)[0].startswith(
        "the written GDS does not hold the lengths of the path-length matching: group g: the "
        "arrivals differ by 4.000 nm in the file (n1 at 140.000000 um and n2 at 140.004000 um)"
    )
    lines = [line for line in caplog.messages if "gds length check:" in line]
    assert lines[0].startswith("      - gds length check: passed=no nets=4 measured=4 groups=1 ")
    assert lines[1].startswith("gds length check: group g: the arrivals differ by 4.000 nm")
    report = tmp_path / "build" / "verification" / "made_up_gds_verification.json"
    assert '"failure_count": 1' in report.read_text(encoding="utf-8")
    assert layout.info["gds_length_check"]["passed"] is False
    assert layout.info["gds_length_check"]["path"] == str(
        Path("build") / "verification" / "made_up_gds_verification.json"
    )


def test_a_run_without_matching_is_not_checked_and_one_without_a_file_says_so(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    caplog.set_level(logging.INFO)
    check, stats, layout = _flow_check(tmp_path, monkeypatch, _lines(), matching=False)
    assert (check, stats.gds_length_failures, layout.info) == (None, None, {})
    assert not [line for line in caplog.messages if "gds length check:" in line]

    assert " gds_length_errors=- plm_measured_spread_um=- " in format_flow_summary_line(stats)

    check, stats, layout = _flow_check(tmp_path, monkeypatch, _lines(), written=False)
    assert (check, stats.gds_length_failures, layout.info) == (None, None, {})
    assert stats.gds_measured_spread_um is None
    assert " gds_length_errors=- plm_measured_spread_um=- " in format_flow_summary_line(stats)
    assert [line for line in caplog.messages if "gds length check:" in line] == [
        "      - gds length check: not run (the layout was shown in KLayout and no GDS was written)"
    ]
    assert parts_not_in_order(stats) == []


def test_a_group_declared_unmatched_enters_neither_field_of_the_summary_line(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Group `g` is 40 nm apart and declared; the outputs, 1 nm apart, are held to the tolerance."""
    check, stats, _layout = _flow_check(
        tmp_path, monkeypatch, _lines(group_apart=40, outputs_apart=1), declared=("g",)
    )

    assert check is not None and check.passed
    assert " over_tolerance=1 declared_unmatched=1 " in check.log_line()
    assert " largest_spread_um=0.040000 output_spread_um=0.001000 " in check.log_line()
    assert " gds_length_errors=0 plm_measured_spread_um=0.001000 " in format_flow_summary_line(
        stats
    )
    assert parts_not_in_order(stats) == []


@pytest.mark.parametrize("matching", [True, False])
def test_a_matched_run_that_ends_before_the_gds_says_that_it_was_not_checked(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture, matching: bool
) -> None:
    """A failed photonic verification writes no GDS: the run ends by its error."""

    def fails(*_arguments: object) -> None:
        raise RuntimeError("Photonic geometry verification failed before GDS write")

    caplog.set_level(logging.INFO)
    monkeypatch.setattr(routing_flow, "_route_circuit", fails)
    options = FlowOptions(
        path_length=PathLengthMatchingOptions(enable_path_length_matching=matching)
    )
    with pytest.raises(RuntimeError, match="before GDS write"):
        routing_flow.route_circuit(
            SimpleNamespace(missing_for_matching=()),  # type: ignore[arg-type]
            None,  # type: ignore[arg-type]
            options,
        )

    said = [line for line in caplog.messages if "gds length check:" in line]
    assert said == (
        ["      - gds length check: not run (the run ended before a GDS was written)"]
        if matching
        else []
    )


def test_an_error_after_the_write_is_not_called_a_run_without_a_file(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """An error after the layout was written (the check's own included) does
    not log that the run ended before a GDS was written."""

    def fails_after_the_write(*arguments: object) -> None:
        reached_the_write = arguments[3]
        assert isinstance(reached_the_write, list)
        reached_the_write.append(True)
        raise OSError("the report of the check could not be written")

    caplog.set_level(logging.INFO)
    monkeypatch.setattr(routing_flow, "_route_circuit", fails_after_the_write)
    options = FlowOptions(path_length=PathLengthMatchingOptions(enable_path_length_matching=True))
    with pytest.raises(OSError, match="could not be written"):
        routing_flow.route_circuit(
            SimpleNamespace(missing_for_matching=()),  # type: ignore[arg-type]
            None,  # type: ignore[arg-type]
            options,
        )

    assert [line for line in caplog.messages if "gds length check:" in line] == []

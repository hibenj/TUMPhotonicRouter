"""`photonic_router.logic_checks.matching`: each statement finds what it names.

The product is a real one: `cascade_8_compact` (81 nets, 26 groups, 8
matched outputs), run through the flow until the routes are polygons. Each
test breaks one thing in a copy of the records, the meander report or the
measured lengths. The graph cases that no benchmark has (a cycle, outputs
at two depths) are written out as small graphs.
"""

from __future__ import annotations

import contextlib
import io
from dataclasses import replace
from types import SimpleNamespace

import pytest
from photonic_router import cli
from photonic_router.logic_checks import ERROR, count_by_check
from photonic_router.logic_checks.matching import (
    EXTRA_TOLERANCE_UM,
    LAYOUT_TOLERANCE_UM,
    REQUEST_TOLERANCE_UM,
    TOLERANCE_UM,
    arrival_findings,
    check_layout_matching,
    check_matched,
    final_lengths_um,
    routed_lengths_um,
)
from photonic_router.logic_checks.realized import (
    drawn_centerline_lengths_um,
    polygon_lengths_um,
    route_layer_polygons,
)
from photonic_router.plm.path_length_diagnostics import (
    REALIZED_PATH_LENGTH_TOLERANCE_UM,
    REALIZED_SPREAD_FLOAT_ALLOWANCE_UM,
    realized_spread_within_tolerance,
)
from photonic_router.routing.stage_observer import StopAfterStage, observe_stages


@pytest.fixture(scope="module")
def cascade():
    seen = {}

    def observer(stage: str, _settings: object, product: object) -> None:
        seen[stage] = product
        if stage == "realized":
            raise StopAfterStage

    with (
        pytest.raises(StopAfterStage),
        observe_stages(observer),
        contextlib.redirect_stdout(io.StringIO()),
    ):
        cli.main(["cascade_8_compact"])
    realized = seen["realized"]
    polygons = route_layer_polygons(realized.routed_layout, realized.route_layer)
    areas = polygon_lengths_um(polygons, realized.records, realized.route_width_um, [])
    lengths = drawn_centerline_lengths_um(realized.records, realized.routed_layout.kcl.dbu)
    return SimpleNamespace(
        matched=seen["matched"],
        lengths=lengths,
        areas=areas,
        dbu_um=realized.routed_layout.kcl.dbu,
    )


def _net_into(matched, *, node_type: str, incoming: int) -> tuple[str, str]:
    """A (node, net) of the graph: the first node of that type with that many incoming nets."""
    for name, timing in sorted(matched.analysis.node_timings.items()):
        if timing.node_type.value == node_type and len(timing.incoming_edges) == incoming:
            return name, str(timing.incoming_edges[0].edge_key.net_name)
    raise AssertionError(f"no {node_type} node with {incoming} incoming net(s)")


def _with_longer_net(matched, net: str, by_um: float):
    """The product had `net` been routed longer: in its record and in the analysis's routed length."""
    records = [
        replace(record, total_length_um=record.total_length_um + by_um)
        if record.net_name == net
        else record
        for record in matched.records
    ]
    timings = {
        name: replace(
            timing,
            incoming_edges=[
                replace(edge, routed_length_um=edge.routed_length_um + by_um)
                if edge.edge_key.net_name == net
                else edge
                for edge in timing.incoming_edges
            ],
        )
        for name, timing in matched.analysis.node_timings.items()
    }
    return matched._replace(
        records=records, analysis=replace(matched.analysis, node_timings=timings)
    )


def _routed_um(matched, net: str) -> float:
    return routed_lengths_um(matched.analysis)[net]


@pytest.mark.e2e
def test_the_real_product_is_matched_in_the_records_and_in_the_layout(cascade) -> None:
    assert check_matched(cascade.matched) == []
    assert check_layout_matching(cascade.matched, cascade.lengths) == []


@pytest.mark.e2e
def test_the_layout_follows_the_records_far_inside_the_layout_tolerance(cascade) -> None:
    recorded = final_lengths_um(cascade.matched.records)
    assert set(cascade.lengths) == set(recorded)
    worst = max(abs(cascade.lengths[net] - recorded[net]) for net in recorded)
    assert worst < LAYOUT_TOLERANCE_UM / 1000


@pytest.mark.e2e
def test_the_area_of_a_polygon_gives_its_length_less_closely_than_its_centre_line(cascade) -> None:
    """Issue 148: why the arrivals are not compared on the areas."""
    recorded = final_lengths_um(cascade.matched.records)
    worst_area = max(abs(cascade.areas[net] - recorded[net]) for net in cascade.areas)
    assert LAYOUT_TOLERANCE_UM < worst_area < 1.0


@pytest.mark.e2e
def test_a_graph_net_without_a_record_and_a_record_without_a_graph_net(cascade) -> None:
    matched = cascade.matched
    dropped = matched._replace(records=matched.records[1:])
    assert count_by_check(check_matched(dropped)) == {"matching.edge_without_record": 1}
    extra = replace(matched.records[0], net_name="not_in_the_graph")
    added = matched._replace(records=[*matched.records, extra])
    assert count_by_check(check_matched(added)) == {"matching.record_without_edge": 1}


@pytest.mark.e2e
def test_a_plan_that_is_not_what_the_report_booked(cascade) -> None:
    matched = cascade.matched
    report = matched.meander_report
    edge = next(iter(report.realized_extra_by_edge))
    booked = {**report.realized_extra_by_edge, edge: report.realized_extra_by_edge[edge] + 1.0}
    broken = matched._replace(meander_report=replace(report, realized_extra_by_edge=booked))
    findings = check_matched(broken)
    assert count_by_check(findings) == {"matching.extra_not_the_report": 1}
    assert findings[0].subject == edge.net_name


@pytest.mark.e2e
def test_the_length_of_a_matched_record_is_the_routed_length_and_the_booked_extra(cascade) -> None:
    matched = cascade.matched
    booked = {
        edge.net_name: extra
        for edge, extra in matched.meander_report.realized_extra_by_edge.items()
    }
    with_plan = [record for record in matched.records if record.meander_auto_plan is not None]
    assert len(with_plan) == 25 and {record.net_name for record in with_plan} == set(booked)
    for record in matched.records:
        routed = _routed_um(matched, record.net_name)
        assert record.total_length_um == pytest.approx(
            routed + booked.get(record.net_name, 0.0), abs=EXTRA_TOLERANCE_UM
        )


@pytest.mark.e2e
def test_a_net_that_is_shorter_after_the_matching(cascade) -> None:
    matched = cascade.matched
    index = next(i for i, record in enumerate(matched.records) if record.meander_auto_plan)
    record = matched.records[index]
    records = list(matched.records)
    records[index] = replace(record, total_length_um=_routed_um(matched, record.net_name) - 5.0)
    counts = count_by_check(check_matched(matched._replace(records=records)))
    assert counts["matching.extra_length_negative"] == 1
    assert counts["matching.extra_not_the_report"] == 1


@pytest.mark.e2e
def test_a_record_whose_extra_is_off_by_more_than_the_kernel_allows(cascade) -> None:
    matched = cascade.matched
    index = next(i for i, record in enumerate(matched.records) if record.meander_auto_plan)
    record = matched.records[index]
    records = list(matched.records)
    records[index] = replace(record, total_length_um=record.total_length_um + 1e-5)
    assert count_by_check(check_matched(matched._replace(records=records))) == {
        "matching.extra_not_the_report": 1
    }


@pytest.mark.e2e
def test_a_record_whose_extra_is_not_what_its_plan_was_asked_for(cascade) -> None:
    """The extra of a matched net is its request, to the rounding and the closing on the grid."""
    matched = cascade.matched
    for record in matched.records:
        if record.meander_auto_plan is not None:
            extra = record.total_length_um - _routed_um(matched, record.net_name)
            requested = record.meander_auto_plan["requested_extra_length_um"]
            assert abs(extra - requested) < REQUEST_TOLERANCE_UM / 2
    broken, record = _with_plan(
        matched,
        requested_extra_length_um=next(
            record.meander_auto_plan["requested_extra_length_um"]
            for record in matched.records
            if record.meander_auto_plan
        )
        + 2 * REQUEST_TOLERANCE_UM,
    )
    findings = check_matched(broken)
    assert count_by_check(findings) == {"matching.extra_not_the_request": 1}
    assert findings[0].subject == record.net_name


def test_the_tolerance_of_the_harness_is_the_tolerance_of_the_matching() -> None:
    assert (
        pytest.approx(
            REALIZED_PATH_LENGTH_TOLERANCE_UM + REALIZED_SPREAD_FLOAT_ALLOWANCE_UM, abs=1e-15
        )
        == TOLERANCE_UM
    )
    assert realized_spread_within_tolerance(2.0e-3)
    assert not realized_spread_within_tolerance(2.0e-3 + 2 * REALIZED_SPREAD_FLOAT_ALLOWANCE_UM)


@pytest.mark.e2e
def test_a_plan_and_a_booked_meander_go_together(cascade) -> None:
    matched = cascade.matched
    index = next(i for i, record in enumerate(matched.records) if record.meander_auto_plan)
    records = list(matched.records)
    records[index] = replace(records[index], meander_auto_plan=None)
    assert count_by_check(check_matched(matched._replace(records=records))) == {
        "matching.plan_without_extra": 1
    }
    index = next(i for i, record in enumerate(matched.records) if not record.meander_auto_plan)
    records = list(matched.records)
    records[index] = replace(records[index], meander_auto_plan={})
    assert count_by_check(check_matched(matched._replace(records=records))) == {
        "matching.plan_without_extra": 1,
        "matching.leg_not_named": 1,
    }


def _with_plan(matched, **changed):
    """`matched` with the plan of its first record with a meander changed; and that record."""
    index = next(i for i, record in enumerate(matched.records) if record.meander_auto_plan)
    record = matched.records[index]
    records = list(matched.records)
    records[index] = replace(record, meander_auto_plan={**record.meander_auto_plan, **changed})
    return matched._replace(records=records), record


@pytest.mark.e2e
def test_the_plan_of_every_meander_names_its_legs_in_the_line_of_the_record(cascade) -> None:
    matched = cascade.matched
    with_plan = [record for record in matched.records if record.meander_auto_plan is not None]
    assert len(with_plan) == 25
    leg_count = 0
    tip_moves = []
    for record in with_plan:
        plan, line = record.meander_auto_plan, record.corrected_centerline_um
        first, last = plan["replaced_run_point_indices"]
        run_is_horizontal = line[first][1] == pytest.approx(line[last][1], abs=1e-9)
        legs = plan["leg_point_indices"]
        assert len(legs) >= 2 and len(legs) % 2 == 0
        # the box the kernel checked holds the comb with room beyond it
        min_x, max_x, min_y, max_y = plan["selected_box"]
        for a, b in legs:
            assert first < a and b == a + 1 and b < last
            (ax, ay), (bx, by) = line[a], line[b]
            if run_is_horizontal:
                assert ax == pytest.approx(bx, abs=1e-9) and abs(by - ay) >= plan["min_straight_um"]
            else:
                assert ay == pytest.approx(by, abs=1e-9) and abs(bx - ax) >= plan["min_straight_um"]
            assert min_x - 1e-9 <= min(ax, bx) and max(ax, bx) <= max_x + 1e-9
            assert min_y - 1e-9 <= min(ay, by) and max(ay, by) <= max_y + 1e-9
            # the pieces before and after a leg are chords of arcs
            for c, d in ((a - 1, a), (b, b + 1)):
                assert abs(line[d][0] - line[c][0]) > 1e-9 and abs(line[d][1] - line[c][1]) > 1e-9
            leg_count += 1
        # beyond the far side of the comb as planned the box has the closing room
        depth = (max_y - min_y) if run_is_horizontal else (max_x - min_x)
        amplitude = plan["box_depth_um"]
        assert depth == pytest.approx(amplitude + 0.032, abs=1e-9)
        # The line reaches as far as the plan says, or further by the tip
        # move that closed its group on the grid: a whole number of database
        # units on one U-turn, inside the room. A comb of several U-turns
        # does not reach less: it keeps a tip that did not move.
        reach = max(
            abs(point[1] - line[first][1]) if run_is_horizontal else abs(point[0] - line[first][0])
            for point in line[first : last + 1]
        )
        moved = (reach - amplitude) / cascade.dbu_um
        assert moved == pytest.approx(round(moved), abs=1e-5)
        assert round(moved) <= round(0.032 / cascade.dbu_um)
        assert round(moved) >= 0 or len(legs) == 2
        tip_moves.append(round(moved))
    assert leg_count >= 50
    # most combs are drawn as planned; the closing moved a tip outwards on few
    assert tip_moves.count(0) >= 20


@pytest.mark.e2e
def test_a_plan_that_does_not_name_its_legs(cascade) -> None:
    for changed in (
        {"leg_point_indices": ()},
        {"leg_point_indices": None},
        {"replaced_run_point_indices": None},
        {"replaced_run_point_indices": (5, 5)},
        {"min_straight_um": None},
    ):
        broken, record = _with_plan(cascade.matched, **changed)
        findings = check_matched(broken)
        assert count_by_check(findings) == {"matching.leg_not_named": 1}, changed
        assert findings[0].subject == record.net_name
    # an odd number of legs, and a leg outside what replaced the run
    _, record = _with_plan(cascade.matched)
    legs = record.meander_auto_plan["leg_point_indices"]
    last = record.meander_auto_plan["replaced_run_point_indices"][1]
    for changed in (
        legs[:-1],
        ((last, last + 1), *legs[1:]),
        ((legs[0][1], legs[0][0]), *legs[1:]),
    ):
        broken, _ = _with_plan(cascade.matched, leg_point_indices=changed)
        assert count_by_check(check_matched(broken)) == {"matching.leg_not_named": 1}


@pytest.mark.e2e
def test_a_leg_that_is_not_a_straight_across_the_run(cascade) -> None:
    _, record = _with_plan(cascade.matched)
    plan = record.meander_auto_plan
    (first, second), *others = plan["leg_point_indices"]
    # one point further the line is on the arc after the leg
    broken, _ = _with_plan(cascade.matched, leg_point_indices=((first, second + 1), *others))
    findings = check_matched(broken)
    assert count_by_check(findings) == {"matching.leg_not_across_the_run": 1}
    assert findings[0].subject == record.net_name
    # the straight piece of the run before the comb lies along the run, not across it
    run_first = plan["replaced_run_point_indices"][0]
    broken, _ = _with_plan(cascade.matched, leg_point_indices=((run_first, run_first + 1), *others))
    assert count_by_check(check_matched(broken)) == {"matching.leg_not_across_the_run": 1}


@pytest.mark.e2e
def test_a_leg_shorter_than_the_least_straight_of_its_plan(cascade) -> None:
    _, record = _with_plan(cascade.matched)
    plan, line = record.meander_auto_plan, record.corrected_centerline_um
    lengths = [
        abs(line[b][0] - line[a][0]) + abs(line[b][1] - line[a][1])
        for a, b in plan["leg_point_indices"]
    ]
    broken, _ = _with_plan(cascade.matched, min_straight_um=min(lengths) + 1e-6)
    assert count_by_check(check_matched(broken)) == {"matching.leg_too_short": len(lengths)}
    kept, _ = _with_plan(cascade.matched, min_straight_um=min(lengths))
    assert check_matched(kept) == []


@pytest.mark.e2e
def test_a_group_whose_nets_arrive_apart_is_an_error_unless_declared(cascade) -> None:
    node, net = _net_into(cascade.matched, node_type="gate", incoming=2)
    broken = _with_longer_net(cascade.matched, net, 1.0)
    findings = [finding for finding in check_matched(broken) if finding.subject == node]
    assert [(finding.check, finding.severity) for finding in findings] == [
        ("matching.group_not_matched", ERROR)
    ]
    assert "1.000000 um" in findings[0].detail
    declared = broken._replace(declared_unmatched_groups=(node,))
    counts = count_by_check(
        finding for finding in check_matched(declared) if finding.subject == node
    )
    assert counts == {"matching.group_declared_unmatched": 1}


@pytest.mark.e2e
def test_a_difference_inside_the_tolerance_is_no_finding(cascade) -> None:
    _node, net = _net_into(cascade.matched, node_type="gate", incoming=2)
    assert check_matched(_with_longer_net(cascade.matched, net, 1e-4)) == []


@pytest.mark.e2e
def test_outputs_that_arrive_apart(cascade) -> None:
    _node, net = _net_into(cascade.matched, node_type="output", incoming=1)
    broken = _with_longer_net(cascade.matched, net, 1.0)
    assert count_by_check(check_matched(broken)) == {"matching.outputs_not_matched": 1}
    unmatched_outputs = broken._replace(output_scope=None)
    assert check_matched(unmatched_outputs) == []


@pytest.mark.e2e
def test_the_layout_statements_read_the_measured_lengths(cascade) -> None:
    matched = cascade.matched
    _node, net = _net_into(matched, node_type="output", incoming=1)
    longer = {**cascade.lengths, net: cascade.lengths[net] + 2 * LAYOUT_TOLERANCE_UM}
    assert count_by_check(check_layout_matching(matched, longer)) == {
        "realized.outputs_not_matched": 1
    }
    node, net = _net_into(matched, node_type="gate", incoming=2)
    longer = {**cascade.lengths, net: cascade.lengths[net] + 2 * LAYOUT_TOLERANCE_UM}
    found = [
        finding for finding in check_layout_matching(matched, longer) if finding.subject == node
    ]
    assert [finding.check for finding in found] == ["realized.group_not_matched"]
    without = {name: length for name, length in cascade.lengths.items() if name != net}
    assert count_by_check(check_layout_matching(matched, without)) == {
        "realized.matching_not_measured": 1
    }


def _node(node_type: str, delay_um: float, *incoming: tuple[str, str]) -> SimpleNamespace:
    return SimpleNamespace(
        node_type=node_type,
        internal_delay_um=delay_um,
        incoming_edges=[
            SimpleNamespace(edge_key=SimpleNamespace(net_name=net), source_instance=source)
            for net, source in incoming
        ],
    )


def _findings(timings: dict, lengths: dict, *, output_scope: str | None = None) -> dict[str, int]:
    return count_by_check(
        arrival_findings(
            "matching",
            timings,
            lengths,
            tolerance_um=1e-3,
            declared_unmatched=frozenset(),
            output_scope=output_scope,
        )
    )


def test_the_length_inside_a_node_counts_towards_the_arrival() -> None:
    timings = {
        "in": _node("input", 0.0),
        "short": _node("gate", 30.0, ("a", "in")),
        "long": _node("gate", 10.0, ("b", "in")),
        "join": _node("gate", 0.0, ("c", "short"), ("d", "long")),
    }
    # 10 + 30 + 5 against 20 + 10 + 15: equal only with the lengths inside the nodes
    assert _findings(timings, {"a": 10.0, "b": 20.0, "c": 5.0, "d": 15.0}) == {}
    assert _findings(timings, {"a": 10.0, "b": 20.0, "c": 5.0, "d": 5.0}) == {
        "matching.group_not_matched": 1
    }


def test_a_graph_in_which_the_light_comes_back_is_an_error() -> None:
    timings = {
        "a": _node("gate", 0.0, ("back", "b")),
        "b": _node("gate", 0.0, ("forth", "a")),
    }
    assert _findings(timings, {"back": 1.0, "forth": 1.0}) == {"matching.graph_has_cycle": 1}


def test_outputs_of_two_depths_are_compared_per_depth_only_in_that_scope() -> None:
    timings = {
        "in": _node("input", 0.0),
        "tap": _node("gate", 0.0, ("a", "in")),
        "early_1": _node("output", 0.0, ("b", "tap")),
        "early_2": _node("output", 0.0, ("c", "tap")),
        "stage": _node("gate", 0.0, ("d", "tap")),
        "late_1": _node("output", 0.0, ("e", "stage")),
        "late_2": _node("output", 0.0, ("f", "stage")),
    }
    lengths = {"a": 10.0, "b": 5.0, "c": 5.0, "d": 100.0, "e": 7.0, "f": 7.0}
    assert _findings(timings, lengths, output_scope="depth") == {}
    assert _findings(timings, lengths, output_scope="all") == {"matching.outputs_not_matched": 1}
    assert _findings(timings, {**lengths, "f": 8.0}, output_scope="depth") == {
        "matching.outputs_not_matched": 1
    }

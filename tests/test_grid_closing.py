"""`plm.grid_closing`: the groups of the matching are closed on the grid of the file.

The graphs are written out: inputs, one or two splitters and gates with
two incoming nets. A net is a line with one diagonal piece, so its length
is a sum of square roots like a routed one; a net with a meander has a
comb of two legs and one U-turn in it, and a plan that names the legs,
the checked box and the least straight.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import replace

import pytest
from photonic_router.plm.grid_closing import (
    MAX_WALKS,
    GridClosingError,
    close_groups_on_the_grid,
    tip_move_units,
    with_tip_move,
)
from photonic_router.plm.path_length_diagnostics import (
    REALIZED_PATH_LENGTH_TOLERANCE_UM,
    matching_group_diagnostics_to_info,
    output_matching_diagnostics_to_info,
    path_length_acceptance_summary,
    realized_arrivals,
)
from photonic_router.plm.path_length_graph import (
    NodeIncomingEdgeTiming,
    NodeTiming,
    NodeType,
    PathLengthAnalysisResult,
)
from photonic_router.plm.path_length_requirements import edge_identity
from photonic_router.records.file_grid import grid_length_um, grid_point
from photonic_router.records.route_keys import PortRef, RoutedEdgeKey
from photonic_router.records.route_records import with_centerline
from photonic_router.records.route_types import (
    MeanderEdgeReport,
    MeanderInsertionReport,
    RoutedNetRecord,
)

DBU_UM = 0.001
#: the room the kernel leaves between the tip of a comb and its checked box
ROOM_UM = 0.032
LEG_UM = 8.0


def _key(name: str, source: str, target: str) -> RoutedEdgeKey:
    return RoutedEdgeKey(name, PortRef(source, "o1"), PortRef(target, "i1"))


def _plain(key: RoutedEdgeKey, straight_um: float) -> RoutedNetRecord:
    """A net without a meander: a diagonal piece and a straight of 1 um and `straight_um`."""
    blank = RoutedNetRecord(
        net_name=key.net_name, source=key.source, target=key.target, route_obj=None,
        total_length_um=0.0,
    )  # fmt: skip
    line = [(0.0, 0.0), (1.0, 0.5), (2.0 + straight_um, 0.5)]
    return with_centerline(blank, line, DBU_UM)


def _with_comb(key: RoutedEdgeKey, straight_um: float, leg_um: float = LEG_UM) -> RoutedNetRecord:
    """A net with a comb: two legs of `leg_um` across the run and a U-turn of three pieces.

    The points lie off the grid by parts of a nanometre, as a planned comb does.
    """
    blank = RoutedNetRecord(
        net_name=key.net_name, source=key.source, target=key.target, route_obj=None,
        total_length_um=0.0,
    )  # fmt: skip
    top = 0.5 + leg_um
    line = [
        (0.0, 0.0),
        (1.0, 0.5),
        (40.0002, 0.5),
        (40.0002, top + 0.0003),
        (41.0, top + 1.0004),
        (49.0, top + 1.0004),
        (50.0004, top + 0.0003),
        (50.0004, 0.5),
        (1.0 + straight_um, 0.5),
    ]
    record = with_centerline(blank, line, DBU_UM)
    return replace(
        record,
        meander_auto_plan={
            "requested_extra_length_um": 2 * leg_um + 2 * math.hypot(1.0, 1.0) + 8.0 - 10.0,
            "min_straight_um": 1.0,
            # (min x, max x, min y, max y): as long as the comb is wide, deeper by the room
            "selected_box": (40.0002, 50.0004, 0.5, top + 1.0004 + ROOM_UM),
            "replaced_run_point_indices": (2, 7),
            "leg_point_indices": ((2, 3), (6, 7)),
        },
    )


def _analysis(
    records: list[RoutedNetRecord], routed_um: dict[str, float], outputs: tuple[str, ...] = ()
) -> PathLengthAnalysisResult:
    """The graph of the records: a node per instance, in the order the records name them."""
    nodes: dict[str, list[NodeIncomingEdgeTiming]] = {}
    for record in records:
        nodes.setdefault(record.source.instance, [])
        nodes.setdefault(record.target.instance, []).append(
            NodeIncomingEdgeTiming(
                edge_key=RoutedEdgeKey(record.net_name, record.source, record.target),
                routed_length_um=routed_um.get(record.net_name, record.total_length_um),
                edge_arrival_um=0.0,
                missing_length_um=0.0,
                source_instance=record.source.instance,
            )
        )
    timings = {
        name: NodeTiming(
            node_name=name,
            node_type=NodeType.OUTPUT if name in outputs else NodeType.GATE,
            internal_delay_um=0.0,
            input_arrival_um=0.0,
            output_arrival_um=0.0,
            incoming_edges=incoming,
        )
        for name, incoming in nodes.items()
    }
    return PathLengthAnalysisResult(
        topological_order=list(nodes),
        node_arrival_um={},
        node_arrival_input_um={},
        node_arrival_output_um={},
        node_timings=timings,
        edge_missing_lengths_um={},
        requirements=[],
    )


def _report(*entries: MeanderEdgeReport) -> MeanderInsertionReport:
    return MeanderInsertionReport(
        results=list(entries),
        total_requested_extra_length_um=0.0,
        total_inserted_extra_length_um=0.0,
        total_physical_inserted_extra_length_um=0.0,
        total_disregarded_extra_length_um=0.0,
        unmatched_length_um=0.0,
        # the kernel's formula, which the pass replaces by what the records hold
        realized_extra_by_edge={edge: 1234.5 for entry in entries for edge in entry.planned_edges},
        minimum_insertable_extra_length_um=0.0,
    )


def _entry(edge: RoutedEdgeKey, *planned: RoutedEdgeKey, **fields: object) -> MeanderEdgeReport:
    return MeanderEdgeReport(
        edge=edge,
        requested_extra_length_um=16.0,
        status="planned",
        planned_edges=planned or (edge,),
        **fields,
    )


def _arrivals_nm(analysis, closed) -> dict[str, float]:
    """Per net, its arrival at its target in nm, from the lengths of the records on the grid."""
    extra = {edge_identity(edge): um for edge, um in closed.report.realized_extra_by_edge.items()}
    _, by_edge = realized_arrivals(analysis, extra)
    return {identity[0]: um / DBU_UM for identity, um in by_edge.items()}


def _two_into_a_gate(difference_nm: int):
    """A gate with a fixed net and a net with a comb that is `difference_nm` short of it.

    The fixed net has the shape of the tuned one and a longer straight, so
    the two lengths differ by the whole number of nanometres.
    """
    tuned_key, fixed_key = _key("tuned", "in_a", "gate"), _key("fixed", "in_b", "gate")
    tuned = _with_comb(tuned_key, 100.0)
    fixed = replace(_with_comb(fixed_key, 100.0 + difference_nm * DBU_UM), meander_auto_plan=None)
    records = [tuned, fixed]
    routed = {"tuned": tuned.total_length_um - 16.0}
    return _analysis(records, routed), records, _report(_entry(tuned_key))


@pytest.mark.parametrize(
    ("difference", "move"),
    [
        *[(0.0, 0), (0.4, 0), (-1.0, 0), (1.0, 0), (1.2, 1), (2.0, 1), (3.0, 1), (3.1, 2)],
        *[(7.0, 3), (-1.2, -1), (-3.0, -1), (-3.1, -2), (-12.4, -6)],
    ],
)
def test_the_tip_move_brings_a_net_within_one_unit_of_its_target(difference, move) -> None:
    assert tip_move_units(difference * DBU_UM, DBU_UM) == move
    assert abs(difference - 2 * move) <= 1.0


def test_one_unit_from_the_target_is_left_also_when_it_reads_as_a_little_more() -> None:
    """A float sum that is 1 nm reads as 1.000000002 nm; moving it would never end."""
    for noise_um in (0.0, 2e-12, 1e-9, 2e-7):
        assert tip_move_units(DBU_UM + noise_um, DBU_UM) == 0
        assert tip_move_units(-DBU_UM - noise_um, DBU_UM) == 0
    assert tip_move_units(DBU_UM + 1e-6, DBU_UM) == 1


@pytest.mark.parametrize("move", [1, 5, 32, -1, -7, -2000])
def test_a_tip_move_changes_the_grid_length_by_exactly_twice_the_move(move) -> None:
    record = _with_comb(_key("n", "a", "b"), 100.0)

    moved = with_tip_move(record, move, DBU_UM)

    change_nm = (moved.total_length_um - record.total_length_um) / DBU_UM
    assert change_nm == pytest.approx(2 * move, abs=1e-9)
    assert moved.total_length_um == grid_length_um(moved.corrected_centerline_um, DBU_UM)
    # the U-turn moved as a whole, nothing else moved, and no point left the line
    before, after = record.corrected_centerline_um, moved.corrected_centerline_um
    assert len(after) == len(before)
    for index, (old, new) in enumerate(zip(before, after, strict=True)):
        shift = move * DBU_UM if 3 <= index <= 6 else 0.0
        assert new == pytest.approx((old[0], old[1] + shift), abs=1e-12)
    # the plan still names the legs: two straights across the run, each changed by the move
    assert moved.meander_auto_plan == record.meander_auto_plan
    for first, second in moved.meander_auto_plan["leg_point_indices"]:
        start, end = grid_point(after[first], DBU_UM), grid_point(after[second], DBU_UM)
        assert start[0] == end[0]
        assert abs(end[1] - start[1]) == round(LEG_UM / DBU_UM) + move


def test_a_move_out_of_the_checked_box_is_refused_by_name() -> None:
    record = _with_comb(_key("crowded", "a", "b"), 100.0)

    assert with_tip_move(record, 32, DBU_UM).total_length_um > record.total_length_um
    with pytest.raises(GridClosingError, match=r"'crowded'.*outside the checked box"):
        with_tip_move(record, 33, DBU_UM)
    # the room is used up by the moves that were made
    with pytest.raises(GridClosingError, match=r"'crowded'.*outside the checked box"):
        with_tip_move(with_tip_move(record, 20, DBU_UM), 13, DBU_UM)


def test_a_leg_under_the_least_straight_is_refused_by_name() -> None:
    record = _with_comb(_key("stubby", "a", "b"), 100.0, leg_um=1.004)

    assert with_tip_move(record, -4, DBU_UM).total_length_um < record.total_length_um
    with pytest.raises(GridClosingError, match=r"'stubby'.*under the least straight"):
        with_tip_move(record, -5, DBU_UM)


def test_of_two_u_turns_the_one_with_the_longer_legs_takes_the_move() -> None:
    blank = _plain(_key("two", "a", "b"), 0.0)
    line = [
        (0.0, 0.0), (10.0, 0.0), (10.0, 1.003), (11.0, 2.0), (12.0, 1.003), (12.0, 0.0),
        (20.0, 0.0), (20.0, 5.0), (21.0, 6.0), (22.0, 5.0), (22.0, 0.0), (30.0, 0.0),
    ]  # fmt: skip
    record = replace(
        with_centerline(blank, line, DBU_UM),
        meander_auto_plan={
            "min_straight_um": 1.0,
            "selected_box": (10.0, 22.0, 0.0, 6.032),
            "leg_point_indices": ((1, 2), (4, 5), (6, 7), (9, 10)),
        },
    )

    moved = with_tip_move(record, -5, DBU_UM).corrected_centerline_um

    # the first U-turn has no room to come in by 5 nm, the turn between the
    # combs is no U-turn of two legs across the run, the last one takes it
    assert moved[:7] == record.corrected_centerline_um[:7]
    assert [point[1] for point in moved[7:10]] == pytest.approx([4.995, 5.995, 4.995])
    with pytest.raises(GridClosingError, match=r"'two'.*U-turn 0:.*U-turn 1:.*U-turn 2:"):
        with_tip_move(record, 5000, DBU_UM)


def test_a_plan_that_does_not_name_the_comb_is_refused_by_name() -> None:
    record = _with_comb(_key("vague", "a", "b"), 100.0)
    plan = record.meander_auto_plan
    for broken in (
        None,
        {**plan, "leg_point_indices": ((2, 3),)},
        {**plan, "leg_point_indices": ((2, 3), (6, 70))},
        {**plan, "selected_box": None},
        {**plan, "min_straight_um": None},
    ):
        with pytest.raises(GridClosingError, match="'vague'"):
            with_tip_move(replace(record, meander_auto_plan=broken), 2, DBU_UM)


@pytest.mark.parametrize("difference_nm", [7, -9, 2, 1, 0, -1, 33])
def test_a_group_of_two_closes_to_within_two_units_and_passes(difference_nm) -> None:
    analysis, records, report = _two_into_a_gate(difference_nm)

    closed = close_groups_on_the_grid(analysis, records, report, dbu_um=DBU_UM, output_scope=None)

    arrivals = _arrivals_nm(analysis, closed)
    left = arrivals["fixed"] - arrivals["tuned"]
    assert abs(left) <= 1.0 + 1e-6
    # an odd difference leaves one unit, an even one nothing
    assert abs(left) == pytest.approx(abs(difference_nm) % 2, abs=1e-6)
    moved = closed.tip_move_units_by_net.get("tuned", 0)
    assert 2 * moved == pytest.approx(difference_nm - left, abs=1e-6)
    assert closed.walks == (1 if abs(difference_nm) <= 1 else 2)
    # the report books what the records hold
    tuned = closed.records[0]
    edge = RoutedEdgeKey(tuned.net_name, tuned.source, tuned.target)
    routed = analysis.node_timings["gate"].incoming_edges[0].routed_length_um
    assert tuned.total_length_um == grid_length_um(tuned.corrected_centerline_um, DBU_UM)
    assert closed.report.realized_extra_by_edge == {edge: tuned.total_length_um - routed}
    assert closed.report.results[0].physical_inserted_extra_length_um == (
        tuned.total_length_um - routed
    )
    assert closed.report.total_physical_inserted_extra_length_um == tuned.total_length_um - routed
    assert closed.to_info_dict() == {
        "walks": closed.walks,
        "nets_moved": int(moved != 0),
        "largest_tip_move_dbu": abs(moved),
        "tip_move_dbu_by_net": {"tuned": moved} if moved else {},
    }
    # and the acceptance passes on it
    groups = matching_group_diagnostics_to_info(analysis, closed.report)
    assert [group["realized_within_tolerance"] for group in groups] == [True]
    assert path_length_acceptance_summary(groups)["realized_failed_group_count"] == 0


def _spread_of_two_nm(apart_nm: int) -> dict[str, object]:
    """The acceptance of a gate whose two nets, sums of square roots, are `apart_nm` apart."""
    first = _plain(_key("first", "in_a", "gate"), 5000.0)
    second = _plain(_key("second", "in_b", "gate"), 5000.0 + apart_nm * DBU_UM)
    analysis = _analysis([first, second], {})
    return path_length_acceptance_summary(matching_group_diagnostics_to_info(analysis, _report()))


def test_a_spread_of_exactly_two_units_passes_and_three_fail() -> None:
    two, three = _spread_of_two_nm(2), _spread_of_two_nm(3)

    # the spread of "two" is a difference of two float sums and not the float 0.002
    assert two["max_realized_arrival_spread_um"] == pytest.approx(0.002, abs=1e-9)
    assert two["max_realized_arrival_spread_um"] != REALIZED_PATH_LENGTH_TOLERANCE_UM
    assert two["passed"] and two["realized_failed_group_count"] == 0
    assert _spread_of_two_nm(1)["passed"] and _spread_of_two_nm(0)["passed"]
    assert not three["passed"]
    assert [group["node_name"] for group in three["realized_failed_groups"]] == ["gate"]
    assert three["realized_tolerance_um"] == 0.002


def test_a_bundle_of_two_planned_edges_moves_alike() -> None:
    """A requirement met upstream, on both nets into the splitter its edge leaves."""
    upper, lower = _key("upper", "in_a", "splitter"), _key("lower", "in_b", "splitter")
    required, fixed = _key("required", "splitter", "gate"), _key("fixed", "in_c", "gate")
    records = [_with_comb(upper, 100.0), _with_comb(lower, 100.0), _plain(required, 30.0)]
    through = records[0].total_length_um + records[2].total_length_um
    whole_nm = round(through / DBU_UM) + 11
    records.append(_plain(fixed, whole_nm * DBU_UM - _plain(fixed, 0.0).total_length_um))
    routed = {
        name: records[index].total_length_um - 16.0 for index, name in ((0, "upper"), (1, "lower"))
    }
    analysis = _analysis(records, routed)
    report = _report(_entry(required, upper, lower))

    closed = close_groups_on_the_grid(analysis, records, report, dbu_um=DBU_UM, output_scope=None)

    assert closed.tip_move_units_by_net["upper"] == closed.tip_move_units_by_net["lower"]
    assert abs(closed.tip_move_units_by_net["upper"]) in (5, 6)
    arrivals = _arrivals_nm(analysis, closed)
    assert arrivals["upper"] == pytest.approx(arrivals["lower"], abs=1e-6)
    assert abs(arrivals["fixed"] - arrivals["required"]) <= 1.0 + 1e-6
    assert closed.report.results[0].physical_inserted_extra_length_um == pytest.approx(
        sum(closed.report.realized_extra_by_edge.values())
    )


def test_an_entry_satisfied_through_another_and_an_unplanned_one_are_not_moved() -> None:
    analysis, records, report = _two_into_a_gate(7)
    tuned = report.results[0].edge
    other = _key("other", "in_a", "elsewhere")
    report = _report(
        replace(report.results[0], satisfied_by_requirement_edge=other),
        MeanderEdgeReport(edge=other, requested_extra_length_um=3.0, status="no_candidate"),
    )
    report.realized_extra_by_edge = {tuned: 0.0}

    closed = close_groups_on_the_grid(analysis, records, report, dbu_um=DBU_UM, output_scope=None)

    assert closed.walks == 1 and closed.tip_move_units_by_net == {}
    assert closed.records == records


def test_the_outputs_of_a_scope_are_closed_on_the_latest_fixed_one() -> None:
    late, early = _key("late", "in_a", "out_a"), _key("early", "in_b", "out_b")
    tuned = _with_comb(early, 100.0)
    late_nm = round(tuned.total_length_um / DBU_UM) + 5
    records = [_plain(late, late_nm * DBU_UM - _plain(late, 0.0).total_length_um), tuned]
    analysis = _analysis(records, {"early": tuned.total_length_um - 16.0}, ("out_a", "out_b"))
    report = _report(_entry(early))

    closed = close_groups_on_the_grid(analysis, records, report, dbu_um=DBU_UM, output_scope="all")

    arrivals = _arrivals_nm(analysis, closed)
    assert closed.tip_move_units_by_net == {"early": 2}
    assert abs(arrivals["late"] - arrivals["early"]) <= 1.0 + 1e-6
    info = {
        "enabled": True,
        "outputs": [
            {"node_name": "out_b", "missing_length_um": 16.0, "edge": {}, "depth": None},
            {"node_name": "out_a", "missing_length_um": 0.0, "depth": None},
        ],
    }
    outputs = output_matching_diagnostics_to_info(info, closed.report, analysis=analysis)
    assert outputs[0]["realized_within_tolerance"] is True
    # without output matching the two outputs are no group, and nothing moves
    alone = close_groups_on_the_grid(analysis, records, report, dbu_um=DBU_UM, output_scope=None)
    assert alone.tip_move_units_by_net == {}


def test_a_conflict_ends_after_the_last_walk_with_the_name_of_the_group() -> None:
    """Two requirements met on the same net upstream, one 4 nm short and one 4 nm long."""
    shared = _key("shared", "in_a", "splitter")
    to_one, to_two = _key("to_one", "splitter", "gate_one"), _key("to_two", "splitter", "gate_two")
    records = [_with_comb(shared, 100.0), _plain(to_one, 30.0), _plain(to_two, 30.0)]
    through_nm = round((records[0].total_length_um + records[1].total_length_um) / DBU_UM)
    empty_um = _plain(_key("x", "a", "b"), 0.0).total_length_um
    for name, gate, apart_nm in (("fixed_one", "gate_one", 4), ("fixed_two", "gate_two", -4)):
        records.append(
            _plain(_key(name, f"in_{name}", gate), (through_nm + apart_nm) * DBU_UM - empty_um)
        )
    analysis = _analysis(records, {"shared": records[0].total_length_um - 16.0})
    report = _report(_entry(to_one, shared), _entry(to_two, shared))

    with pytest.raises(GridClosingError) as failure:
        close_groups_on_the_grid(analysis, records, report, dbu_um=DBU_UM, output_scope=None)

    assert f"after {MAX_WALKS} walks" in str(failure.value)
    assert "group 'gate_two'" in str(failure.value) and "'to_two'" in str(failure.value)


def test_the_fixtures_are_lines_whose_lengths_are_sums_of_square_roots() -> None:
    record = _with_comb(_key("n", "a", "b"), 100.0)
    pieces = [
        math.dist(grid_point(a, DBU_UM), grid_point(b, DBU_UM))
        for a, b in itertools.pairwise(record.corrected_centerline_um)
    ]
    assert sum(1 for piece in pieces if piece != round(piece)) == 3
    assert record.total_length_um == pytest.approx(sum(pieces) * DBU_UM, abs=1e-12)

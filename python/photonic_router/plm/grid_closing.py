"""Closing the matching groups on the grid of the file.

The kernel plans a comb for a requested extra length on its float model.
The record books the length of the line with the comb on the grid of the
file (`records.file_grid`), and that length differs from the request by
the rounding of the points, some nanometres per net. This pass
runs between the planning and the acceptance and takes that difference
out again, so that the acceptance judges the lines as they are written
(decision 0018).

The one move is the *tip move*: the points of one U-turn of a comb, from
the far end of one leg to the far end of the next, are translated by a
whole number ``k`` of database units along the legs. Both legs change by
``k``, the arcs keep their shape, every point keeps its place relative
to the grid, and the length of the line on the grid changes by exactly
``2 k`` units. Only even changes
are reachable, so a net lands within one unit of its target and a group
within two (`path_length_diagnostics.REALIZED_PATH_LENGTH_TOLERANCE_UM`).

`close_groups_on_the_grid` walks the entries of the meander report in
their order. An entry that planned a meander and is not satisfied through
another entry is measured against its group: the nets into the node its
edge enters, or, for the edge into an output with output matching, the
outputs of its scope. The target is the latest arrival among the members
that carry no requirement, or the latest of all when every member carries
one. The difference is applied as a tip move to every planned edge of the
entry (a requirement can be met on a bundle of edges upstream, which have
to move alike). The walk is repeated until one moves nothing.

A move is refused, with an error that names the net, when it would take a
point out of the box the kernel checked free for the comb (the plan's
``selected_box``, which is deeper than the comb by the kernel's closing
room) or leave a leg shorter than the least straight of the plan
(``min_straight_um``). Among the U-turns of a comb that have room, the
one whose shorter leg is the longest takes the move, the first of them in
drawing order.

The report's extra per physical edge and its physical totals are then
read from the records: the length of the record less the routed length
the analysis read before the meander.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import NamedTuple

from photonic_router.plm.path_length_diagnostics import (
    REALIZED_SPREAD_FLOAT_ALLOWANCE_UM,
    realized_arrivals,
)
from photonic_router.plm.path_length_graph import NodeType, PathLengthAnalysisResult
from photonic_router.plm.path_length_requirements import edge_identity, node_depths
from photonic_router.records.file_grid import GridPoint, grid_point
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_records import with_centerline
from photonic_router.records.route_types import (
    MeanderEdgeReport,
    MeanderInsertionReport,
    RoutedNetRecord,
)

#: a group that still moves after this many walks does not settle
MAX_WALKS = 8
#: Float allowance, in database units, where a whole number of units is
#: compared with a float: a side of the checked box (the kernel's um over
#: the unit) and the change of a length (a difference of two sums of some
#: 1e7 units, exact to about 1e-8).
_UNIT_ALLOWANCE = 1.0e-6
#: A net that is one database unit from its target is left where it is,
#: and so is one that is further by this much, in um: an arrival is a float
#: sum, and a difference of one unit exactly that reads as a little more
#: would be moved by two units and back for ever. A quarter of the
#: allowance of the acceptance, so that two nets left on opposite sides of
#: their target are inside the tolerance with half of it to spare.
_TARGET_FLOAT_ALLOWANCE_UM = REALIZED_SPREAD_FLOAT_ALLOWANCE_UM / 4.0


class GridClosingError(RuntimeError):
    """A group could not be closed on the grid; the message names the net or the group."""


@dataclass(frozen=True)
class GridClosing:
    """What `close_groups_on_the_grid` hands on."""

    #: the records, the moved ones with their new line and length
    records: list[RoutedNetRecord]
    #: the report with the extra per edge and the physical totals read from the records
    report: MeanderInsertionReport
    #: how many walks over the entries were made, the last one without a move
    walks: int
    #: per net that moved, the sum of its tip moves in database units
    tip_move_units_by_net: dict[str, int]

    def to_info_dict(self) -> dict[str, int | dict[str, int]]:
        """The walks and the moves, for the GDS meta info and the run's log."""
        moves = self.tip_move_units_by_net
        return {
            "walks": self.walks,
            "nets_moved": len(moves),
            "largest_tip_move_dbu": max((abs(move) for move in moves.values()), default=0),
            "tip_move_dbu_by_net": dict(sorted(moves.items())),
        }


class _Group(NamedTuple):
    """The members an entry is measured against, each with its arrival in um."""

    name: str
    #: the arrival of the entry's own edge
    arrival_um: float
    #: the arrival the entry is moved to
    target_um: float


def tip_move_units(difference_um: float, dbu_um: float) -> int:
    """The tip move, in database units, for a net that is ``difference_um`` short of its target.

    A tip move of ``k`` changes the length by ``2 k`` units. A difference
    of at most one unit either way is left, to `_TARGET_FLOAT_ALLOWANCE_UM`:
    no even change brings it closer. Otherwise the nearest ``k``, and of
    two equally near the smaller move.
    """
    size_units = abs(difference_um) / dbu_um
    if abs(difference_um) <= dbu_um + _TARGET_FLOAT_ALLOWANCE_UM:
        return 0
    return int(math.copysign(math.ceil(size_units / 2.0 - 0.5), difference_um))


def _record_edge(record: RoutedNetRecord) -> RoutedEdgeKey:
    return RoutedEdgeKey(net_name=record.net_name, source=record.source, target=record.target)


class _Plan(NamedTuple):
    """What the pass reads of a record's ``meander_auto_plan``."""

    legs: tuple[tuple[int, int], ...]
    #: the sides of the checked box across the run, in database units
    box_across_units: tuple[float, float]
    #: 0 when the legs run along x, 1 along y
    across: int
    least_leg_units: float


def _plan_of(record: RoutedNetRecord, points: list[GridPoint], dbu_um: float) -> _Plan:
    """The legs, the box and the least straight of the record's plan.

    Raises:
        GridClosingError: the record carries no plan, or the plan names no
            legs of the line, no box or no least straight.
    """
    plan = record.meander_auto_plan
    if plan is None:
        raise GridClosingError(f"net {record.net_name!r} is to be moved and carries no meander")
    legs = plan.get("leg_point_indices")
    box = plan.get("selected_box")
    least_um = plan.get("min_straight_um")
    if (
        not isinstance(legs, (list, tuple))
        or len(legs) < 2
        or not all(
            isinstance(leg, (list, tuple))
            and len(leg) == 2
            and all(isinstance(index, int) for index in leg)
            and 0 <= leg[0] <= leg[1] < len(points)
            for leg in legs
        )
    ):
        raise GridClosingError(
            f"the meander plan of net {record.net_name!r} names no legs of its line: {legs!r}"
        )
    if (
        not isinstance(box, (list, tuple))
        or len(box) != 4
        or not all(isinstance(side, (int, float)) for side in box)
        or not isinstance(least_um, (int, float))
    ):
        raise GridClosingError(
            f"the meander plan of net {record.net_name!r} names no checked box or no "
            f"least straight: box {box!r}, least straight {least_um!r}"
        )
    first = next((leg for leg in legs if leg[0] < leg[1]), None)
    if first is None:
        raise GridClosingError(f"every leg of the meander of net {record.net_name!r} is one point")
    across = 0 if points[first[0]][0] != points[first[1]][0] else 1
    # the box is (min x, max x, min y, max y) in um
    sides = (box[0], box[1]) if across == 0 else (box[2], box[3])
    return _Plan(
        legs=tuple((int(leg[0]), int(leg[1])) for leg in legs),
        box_across_units=(float(sides[0]) / dbu_um, float(sides[1]) / dbu_um),
        across=across,
        least_leg_units=float(least_um) / dbu_um,
    )


def _refusal(points: list[GridPoint], plan: _Plan, number: int, move: int) -> tuple[str, int]:
    """Why U-turn ``number`` cannot take ``move``, and the length of its shorter leg after it.

    The reason is empty when the U-turn has room. The U-turn lies between
    leg ``number`` and the next leg; a positive move lengthens both.
    """
    leg, next_leg = plan.legs[number], plan.legs[number + 1]
    across, along = plan.across, 1 - plan.across
    start, end = points[leg[0]], points[leg[1]]
    back_start, back_end = points[next_leg[0]], points[next_leg[1]]
    heading = end[across] - start[across]
    back_heading = back_end[across] - back_start[across]
    if (
        heading == 0
        or back_heading == 0
        or (heading > 0) == (back_heading > 0)
        or start[along] != end[along]
        or back_start[along] != back_end[along]
    ):
        return "its two legs are not two straights that run against each other", 0
    step = move if heading > 0 else -move
    shorter_after = min(abs(heading), abs(back_heading)) + move
    if shorter_after < plan.least_leg_units:
        return (
            f"its shorter leg would be {shorter_after} database units, under the least "
            f"straight of {plan.least_leg_units:.0f}"
        ), shorter_after
    low, high = plan.box_across_units
    for x, y in points[leg[1] : next_leg[0] + 1]:
        moved = (x, y)[across] + step
        if not low - _UNIT_ALLOWANCE <= moved <= high + _UNIT_ALLOWANCE:
            return (
                f"a point would lie at {moved} database units, outside the checked box "
                f"from {low:.3f} to {high:.3f}"
            ), shorter_after
    return "", shorter_after


def with_tip_move(record: RoutedNetRecord, move_units: int, dbu_um: float) -> RoutedNetRecord:
    """``record`` with one U-turn of its comb moved by ``move_units`` database units.

    A positive move takes the U-turn away from its two legs and makes the
    line longer by twice the move, a negative one shorter. The U-turn that
    takes the move is, among those with room for it, the one whose shorter
    leg is the longest after it, the first of them in drawing order. The
    line is written through `with_centerline`; the indices of the plan
    stay right, because every point keeps its place in the line.

    Raises:
        GridClosingError: no U-turn has room (each refusal is named: a
            point outside the checked box, a leg under the least
            straight), the plan does not describe the line, or the length
            of the line on the grid did not change by twice the move.
    """
    stored = record.corrected_centerline_um
    points = [grid_point(point, dbu_um) for point in stored]
    plan = _plan_of(record, points, dbu_um)
    refusals: list[str] = []
    chosen: tuple[int, int] | None = None
    for number in range(len(plan.legs) - 1):
        reason, shorter_after = _refusal(points, plan, number, move_units)
        if reason:
            refusals.append(f"U-turn {number}: {reason}")
        elif chosen is None or shorter_after > chosen[1]:
            chosen = (number, shorter_after)
    if chosen is None:
        raise GridClosingError(
            f"no U-turn of the meander of net {record.net_name!r} has room for a tip move of "
            f"{move_units} database units: {'; '.join(refusals)}"
        )
    leg, next_leg = plan.legs[chosen[0]], plan.legs[chosen[0] + 1]
    heading = points[leg[1]][plan.across] - points[leg[0]][plan.across]
    step_um = (move_units if heading > 0 else -move_units) * dbu_um
    shift_um = (step_um, 0.0) if plan.across == 0 else (0.0, step_um)
    moved = [
        (x_um + shift_um[0], y_um + shift_um[1]) if leg[1] <= index <= next_leg[0] else (x_um, y_um)
        for index, (x_um, y_um) in enumerate(stored)
    ]
    try:
        updated = with_centerline(record, moved, dbu_um)
    except ValueError as exc:
        raise GridClosingError(
            f"a tip move of {move_units} database units on net {record.net_name!r}: {exc}"
        ) from exc
    change_units = (updated.total_length_um - record.total_length_um) / dbu_um
    if abs(change_units - 2 * move_units) > _UNIT_ALLOWANCE:
        raise GridClosingError(
            f"a tip move of {move_units} database units changed the length of net "
            f"{record.net_name!r} on the grid by {change_units:.6f} units, not by twice the move"
        )
    return updated


class _Closing:
    """The records and their extra lengths while the groups are closed."""

    def __init__(
        self,
        analysis: PathLengthAnalysisResult,
        records: list[RoutedNetRecord],
        report: MeanderInsertionReport,
        output_scope: str | None,
    ) -> None:
        self.analysis = analysis
        self.records = list(records)
        self.report = report
        self.index_by_edge = {_record_edge(record): index for index, record in enumerate(records)}
        self.routed_um_by_edge = {
            edge.edge_key: float(edge.routed_length_um)
            for timing in analysis.node_timings.values()
            for edge in timing.incoming_edges
        }
        #: the edges that carry a requirement, met or not: none of them is
        #: what the others of its group are measured against
        self.required = {edge_identity(entry.edge) for entry in report.results}
        self.output_scope = output_scope
        self.depths = node_depths(analysis) if output_scope == "depth" else {}
        self.extra_um_by_edge = {
            _record_edge(record): self._extra_um(record)
            for record in records
            if record.meander_auto_plan is not None
        }
        self.tip_move_units_by_net: dict[str, int] = {}

    def _extra_um(self, record: RoutedNetRecord) -> float:
        edge = _record_edge(record)
        if edge not in self.routed_um_by_edge:
            raise GridClosingError(
                f"net {record.net_name!r} carries a meander and is no edge of the analysis"
            )
        return float(record.total_length_um) - self.routed_um_by_edge[edge]

    def group_of(self, entry: MeanderEdgeReport) -> _Group:
        """The group the entry's edge is matched in, with the arrivals as the records stand."""
        output_arrival, arrival_by_edge = realized_arrivals(
            self.analysis, {edge_identity(edge): um for edge, um in self.extra_um_by_edge.items()}
        )
        node = self.analysis.target_instance(entry.edge)
        timing = self.analysis.node_timings[node]
        own = edge_identity(entry.edge)
        if (
            self.output_scope is not None
            and timing.node_type == NodeType.OUTPUT
            and len(timing.incoming_edges) == 1
        ):
            depth = self.depths.get(node)
            members = {
                edge_identity(other.incoming_edges[0].edge_key): output_arrival[name]
                for name, other in self.analysis.node_timings.items()
                if other.node_type == NodeType.OUTPUT
                and len(other.incoming_edges) == 1
                and self.depths.get(name) == depth
            }
            name = "the outputs" if depth is None else f"the outputs of depth {depth}"
        else:
            members = {
                edge_identity(edge.edge_key): arrival_by_edge[edge_identity(edge.edge_key)]
                for edge in timing.incoming_edges
            }
            name = f"group {node!r}"
        fixed = [um for member, um in members.items() if member not in self.required]
        return _Group(
            name=name,
            arrival_um=members[own],
            target_um=max(fixed) if fixed else max(members.values()),
        )

    def move(self, entry: MeanderEdgeReport, move_units: int, dbu_um: float) -> None:
        """Apply the tip move to every planned edge of the entry."""
        for edge in dict.fromkeys(entry.planned_edges):
            index = self.index_by_edge.get(edge)
            if index is None:
                raise GridClosingError(
                    f"the meander report plans on net {edge.net_name!r}, which has no record"
                )
            record = with_tip_move(self.records[index], move_units, dbu_um)
            self.records[index] = record
            self.extra_um_by_edge[edge] = self._extra_um(record)
            self.tip_move_units_by_net[record.net_name] = (
                self.tip_move_units_by_net.get(record.net_name, 0) + move_units
            )

    def booked_report(self) -> MeanderInsertionReport:
        """The report with the extra per edge and the physical totals read from the records."""
        extra = self.extra_um_by_edge
        return replace(
            self.report,
            results=[_with_physical_extra(entry, extra) for entry in self.report.results],
            realized_extra_by_edge=dict(extra),
            total_physical_inserted_extra_length_um=float(sum(extra.values())),
        )


def _with_physical_extra(
    entry: MeanderEdgeReport, extra_um_by_edge: Mapping[RoutedEdgeKey, float]
) -> MeanderEdgeReport:
    """The entry with the extra of its planned edges as the records have it."""
    if not entry.planned_edges:
        return entry
    return replace(
        entry,
        physical_inserted_extra_length_um=float(
            sum(extra_um_by_edge[edge] for edge in entry.planned_edges)
        ),
    )


def close_groups_on_the_grid(
    analysis: PathLengthAnalysisResult,
    records: list[RoutedNetRecord],
    report: MeanderInsertionReport,
    *,
    dbu_um: float,
    output_scope: str | None,
) -> GridClosing:
    """Close every group the planning met on the grid of the file (see the module docstring).

    ``records`` are the records after the planning, a matched one with its
    comb in its line; ``output_scope`` is None without output matching,
    else ``all`` or ``depth``.

    Raises:
        GridClosingError: a tip move has no room, a plan does not describe
            its line, or a group still moves after `MAX_WALKS` walks.
    """
    closing = _Closing(analysis, records, report, output_scope)
    entries = [
        entry
        for entry in report.results
        if entry.status == "planned"
        and entry.planned_edges
        and entry.satisfied_by_requirement_edge is None
    ]
    walks = 0
    while True:
        walks += 1
        still_moving = ""
        for entry in entries:
            group = closing.group_of(entry)
            difference_um = group.target_um - group.arrival_um
            move_units = tip_move_units(difference_um, dbu_um)
            if move_units == 0:
                continue
            closing.move(entry, move_units, dbu_um)
            still_moving = (
                f"{group.name} (net {entry.edge.net_name!r}, {difference_um / dbu_um:.3f} "
                f"database units from its target)"
            )
        if not still_moving:
            break
        if walks == MAX_WALKS:
            raise GridClosingError(
                f"the matching does not settle on the grid: after {MAX_WALKS} walks "
                f"{still_moving} was still moved"
            )
    return GridClosing(
        records=closing.records,
        report=closing.booked_report(),
        walks=walks,
        tip_move_units_by_net=closing.tip_move_units_by_net,
    )

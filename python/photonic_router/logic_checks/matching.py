"""Stage "matched": are the path lengths equal where the design needs them equal?

Path-length matching reads the design as a graph along the light: a node
per instance, an edge per net from the instance the light leaves to the
one it reaches (`plm.path_length_graph`). The *arrival* at a node over one
incoming net is the path length from an input to the node's entrance over
that net: the latest arrival at the net's source, plus the length the
light travels inside the source, plus the length of the net. A *group* is
the nets into one node that has more than one; the design works when the
arrivals of a group are equal, and, with output matching, when the
arrivals at the outputs are equal (all of them, or those of one depth).

`check_matched` reads what `route_match_and_realize` hands on after the
meanders are planned (`routing.products.MatchedLengths`). It takes the
graph (which net enters which node, from which instance, and the length
inside each instance) from the analysis and recomputes every arrival from
the lengths of the records, which are the lengths of their centre lines
with the meanders in them. It does not read the arrivals, requirements
or verdicts the matching computed. Whether the analysis oriented a net
along the light is not checked here.

The *extra length* of a net is what the matching added to it: the length
of its record after the matching less the routed length the analysis read
from the record before it. Both are lengths on the grid of the file. The
kernel plans a comb for a requested extra length on its own float model;
the extra length differs from that request by the rounding of the comb to
the grid and by the tip moves that close the group on the grid
(`plm.grid_closing`).

A record with a meander says where the comb is in its centre line
(`meander_auto_plan`): the first and the last point of what replaced the
straight run (``replaced_run_point_indices``) and the two end points of
each *leg* (``leg_point_indices``), the straight pieces of the comb that
stand across the run. A pass that moves the tip of a U-turn lengthens two
legs; it reads the legs here, and these statements hold them against the
line.

`check_layout_matching` makes the same statement about the centre lines
the polygons are drawn from, not about the polygons: the length of a net
is the sum over the points of its record's centre line
(`realized.drawn_centerline_lengths_um`). That a polygon is its centre
line widened is another check's statement
(`realized.length_not_the_record`, on the polygon's area, to 0.5 %).

Errors:

- `matching.edge_without_record`, `matching.record_without_edge`: the
  nets of the graph are not exactly the records
- `matching.graph_has_cycle`: the light would come back to a node
- `matching.extra_length_negative`: a net is shorter after the matching
  than the analysis read it
- `matching.extra_not_the_report`: the extra length of a net is not what
  the meander report booked as drawn on that net (to
  `EXTRA_TOLERANCE_UM`)
- `matching.extra_not_the_request`: the extra length of a net with a
  meander is further from the extra length its plan was asked for
  (``requested_extra_length_um``) than the closing of a group on the grid
  can take it (`REQUEST_TOLERANCE_UM`)
- `matching.plan_without_extra`: a record carries a meander plan and the
  report booked no meander on its net, or the report booked one and the
  record carries no plan
- `matching.leg_not_named`: the plan of a record names no replaced run
  of its centre line, an odd number of legs or none, no least straight,
  or a leg that is not two points of the line in rising order between
  the ends of what replaced the run
- `matching.leg_not_across_the_run`: the points a leg names are not a
  straight in one direction that is parallel to an axis and perpendicular
  to the run the comb replaced (to `REPEATED_POINT_UM`)
- `matching.leg_too_short`: a leg is shorter than the least straight its
  plan was made with (``min_straight_um``)
- `matching.group_not_matched`: the arrivals over the nets into one node
  differ by more than `TOLERANCE_UM`, and the benchmark did not declare
  the group as left unmatched
- `matching.outputs_not_matched`: with output matching, the arrivals at
  the outputs of one scope differ by more than `TOLERANCE_UM`
- `realized.group_not_matched`, `realized.outputs_not_matched`: the same
  two statements on the drawn centre lines, to `LAYOUT_TOLERANCE_UM`

Notes:

- `matching.group_declared_unmatched`: a group that differs and that the
  benchmark declared (`path_length_declared_unmatched_groups`)
- `realized.matching_not_measured`: a net of the graph has no drawn
  length (it runs through a crossing component, whose footprint is not
  drawn from the centre line), so the layout statement is not made
"""

from __future__ import annotations

import itertools
from collections.abc import Mapping
from typing import Any

from photonic_router.logic_checks.findings import ERROR, NOTE, Finding
from photonic_router.records.route_records import REPEATED_POINT_UM

#: The matching's own tolerance for realized arrivals
#: (`plm.path_length_diagnostics`): two database units of 1 nm, the limit
#: included, and the float noise a spread of exactly two units may carry.
#: A group is closed on the grid by tip moves, which change a length by an
#: even number of units.
TOLERANCE_UM = 2e-3 + 1e-6
#: for the lengths of the drawn centre lines on the grid, which are the lengths of the records
LAYOUT_TOLERANCE_UM = TOLERANCE_UM
#: between the extra length of a record and the extra length the meander
#: report booked on its net, which is read from the record
EXTRA_TOLERANCE_UM = 1e-6
#: Between the extra length of a record and the extra length its plan was
#: asked for: the rounding of the comb to the grid and the tip moves that
#: close its group on the grid, each of which changes the length by twice
#: the move. The harness states this bound itself, as it does
#: `TOLERANCE_UM`: twice the 0.032 um by which a tip can leave its comb
#: inside the box the kernel checked free. A kernel that leaves more room
#: and uses it shows up here as a finding.
REQUEST_TOLERANCE_UM = 0.064


def final_lengths_um(records: list[Any]) -> dict[str, float]:
    """Per net name, the length of the record: its centre line, a meander included."""
    return {str(record.net_name): float(record.total_length_um) for record in records}


def routed_lengths_um(analysis: Any) -> dict[str, float]:
    """Per net name, the routed length the analysis read before the meanders."""
    return {
        str(edge.edge_key.net_name): float(edge.routed_length_um)
        for timing in analysis.node_timings.values()
        for edge in timing.incoming_edges
    }


def check_matched(matched: Any) -> list[Finding]:
    """The statements about a `MatchedLengths` (see the module docstring)."""
    timings = matched.analysis.node_timings
    records = {str(record.net_name): record for record in matched.records}
    edges = {
        str(edge.edge_key.net_name) for timing in timings.values() for edge in timing.incoming_edges
    }
    findings = [
        Finding("matching.edge_without_record", ERROR, name)
        for name in sorted(edges - set(records))
    ]
    findings.extend(
        Finding("matching.record_without_edge", ERROR, name)
        for name in sorted(set(records) - edges)
    )
    findings.extend(
        _extra_findings(
            matched.records, routed_lengths_um(matched.analysis), matched.meander_report
        )
    )
    for record in matched.records:
        if record.meander_auto_plan is not None:
            findings.extend(_leg_findings(record))
    if edges != set(records):
        # the arrivals need a length for every net of the graph
        return findings
    findings.extend(
        arrival_findings(
            "matching",
            timings,
            final_lengths_um(matched.records),
            tolerance_um=TOLERANCE_UM,
            declared_unmatched=frozenset(matched.declared_unmatched_groups),
            output_scope=matched.output_scope,
        )
    )
    return findings


def check_layout_matching(matched: Any, drawn_length_by_net: Mapping[str, float]) -> list[Finding]:
    """The arrival statements of `check_matched` on the lengths of what is drawn.

    `drawn_length_by_net` has the nets whose polygons hold their whole
    length, each with the length of the centre line its polygon is drawn
    from (`realized.drawn_centerline_lengths_um`).
    """
    timings = matched.analysis.node_timings
    missing = sorted(
        {
            str(edge.edge_key.net_name)
            for timing in timings.values()
            for edge in timing.incoming_edges
        }
        - set(drawn_length_by_net)
    )
    if missing:
        return [
            Finding(
                "realized.matching_not_measured",
                NOTE,
                missing[0],
                f"{len(missing)} net(s) without a drawn length",
            )
        ]
    return arrival_findings(
        "realized",
        timings,
        drawn_length_by_net,
        tolerance_um=LAYOUT_TOLERANCE_UM,
        declared_unmatched=frozenset(matched.declared_unmatched_groups),
        output_scope=matched.output_scope,
    )


def _extra_findings(
    records: list[Any], routed_um_by_net: Mapping[str, float], meander_report: Any
) -> list[Finding]:
    """The statements about the extra length of every record that is a net of the graph."""
    findings: list[Finding] = []
    drawn = {
        str(edge.net_name): float(extra_um)
        for edge, extra_um in meander_report.realized_extra_by_edge.items()
    }
    for record in records:
        name = str(record.net_name)
        booked_um = drawn.get(name, 0.0)
        if (record.meander_auto_plan is not None) != (name in drawn):
            findings.append(
                Finding(
                    "matching.plan_without_extra",
                    ERROR,
                    name,
                    f"plan: {record.meander_auto_plan is not None}, booked {booked_um:.6f} um",
                )
            )
        if name not in routed_um_by_net:
            continue
        extra_um = float(record.total_length_um) - routed_um_by_net[name]
        if extra_um < -EXTRA_TOLERANCE_UM:
            findings.append(
                Finding("matching.extra_length_negative", ERROR, name, f"{extra_um:.6f} um")
            )
        if abs(extra_um - booked_um) > EXTRA_TOLERANCE_UM:
            findings.append(
                Finding(
                    "matching.extra_not_the_report",
                    ERROR,
                    name,
                    f"the record is {extra_um:.6f} um longer than routed, "
                    f"the report booked {booked_um:.6f} um",
                )
            )
        requested_um = (record.meander_auto_plan or {}).get("requested_extra_length_um")
        if (
            isinstance(requested_um, (int, float))
            and abs(extra_um - requested_um) > REQUEST_TOLERANCE_UM
        ):
            findings.append(
                Finding(
                    "matching.extra_not_the_request",
                    ERROR,
                    name,
                    f"the record is {extra_um:.6f} um longer than routed, "
                    f"its plan was asked for {float(requested_um):.6f} um",
                )
            )
    return findings


def _leg_findings(record: Any) -> list[Finding]:
    """The statements about the legs the plan of a record with a meander names."""
    name = str(record.net_name)
    plan = record.meander_auto_plan
    points = record.corrected_centerline_um
    run = plan.get("replaced_run_point_indices")
    legs = plan.get("leg_point_indices")
    if not _is_index_pair(run) or not 0 <= run[0] < run[1] < len(points):
        return [Finding("matching.leg_not_named", ERROR, name, f"replaced run {run!r}")]
    if not isinstance(legs, (list, tuple)) or not legs or len(legs) % 2:
        return [Finding("matching.leg_not_named", ERROR, name, f"legs {legs!r}")]
    least_um = plan.get("min_straight_um")
    if not isinstance(least_um, (int, float)):
        return [Finding("matching.leg_not_named", ERROR, name, f"least straight {least_um!r}")]
    run_start, run_end = points[run[0]], points[run[1]]
    # the axis the run lies along: 0 for x, 1 for y
    along = 0 if abs(run_end[0] - run_start[0]) >= abs(run_end[1] - run_start[1]) else 1
    findings: list[Finding] = []
    for number, leg in enumerate(legs):
        if not _is_index_pair(leg) or not run[0] <= leg[0] <= leg[1] <= run[1]:
            findings.append(
                Finding("matching.leg_not_named", ERROR, name, f"leg {number}: {leg!r} in {run!r}")
            )
            continue
        pieces = [
            (end[along] - start[along], end[1 - along] - start[1 - along])
            for start, end in itertools.pairwise(points[leg[0] : leg[1] + 1])
        ]
        # A leg of no length (one point named twice) has no piece.
        leaves_its_line = any(abs(step) > REPEATED_POINT_UM for step, _ in pieces)
        turns_back = len({across > 0.0 for _, across in pieces}) > 1
        if abs(run_end[1 - along] - run_start[1 - along]) > REPEATED_POINT_UM or (
            leaves_its_line or turns_back
        ):
            findings.append(
                Finding(
                    "matching.leg_not_across_the_run",
                    ERROR,
                    name,
                    f"leg {number}: {points[leg[0]]} to {points[leg[1]]}, "
                    f"run {run_start} to {run_end}",
                )
            )
            continue
        length_um = sum(abs(across) for _, across in pieces)
        if length_um < least_um - REPEATED_POINT_UM:
            findings.append(
                Finding(
                    "matching.leg_too_short",
                    ERROR,
                    name,
                    f"leg {number}: {length_um:.6f} um, least straight {least_um:.6f} um",
                )
            )
    return findings


def _is_index_pair(value: object) -> bool:
    """Whether `value` is two whole numbers, as a list or a tuple."""
    return (
        isinstance(value, (list, tuple))
        and len(value) == 2
        and all(isinstance(index, int) for index in value)
    )


def arrival_findings(
    prefix: str,
    timings: Mapping[str, Any],
    length_by_net: Mapping[str, float],
    *,
    tolerance_um: float,
    declared_unmatched: frozenset[str],
    output_scope: str | None,
) -> list[Finding]:
    """The group and output statements for one set of net lengths.

    `timings` are the analysis's nodes (`NodeTiming`: type, length inside,
    incoming nets with their source instance); `output_scope` is None
    without output matching, else `all` or `depth`.
    """
    arrivals = _Arrivals(timings, length_by_net)
    for name in sorted(timings):
        if not arrivals.resolve(name):
            return [Finding(f"{prefix}.graph_has_cycle", ERROR, name)]
    findings = _group_findings(prefix, arrivals, tolerance_um, declared_unmatched)
    if output_scope is not None:
        findings.extend(_output_findings(prefix, timings, arrivals, tolerance_um, output_scope))
    return findings


def _spread(at: Mapping[str, float]) -> tuple[float, str]:
    """How far the arrivals `at` are apart, and between which two it is."""
    first, last = min(at, key=at.__getitem__), max(at, key=at.__getitem__)
    return at[last] - at[first], (
        f"{at[last] - at[first]:.6f} um between {first} ({at[first]:.6f} um) "
        f"and {last} ({at[last]:.6f} um)"
    )


def _group_findings(
    prefix: str, arrivals: _Arrivals, tolerance_um: float, declared_unmatched: frozenset[str]
) -> list[Finding]:
    findings: list[Finding] = []
    for name in sorted(arrivals.over_nets):
        over = arrivals.over_nets[name]
        if len(over) < 2:
            continue
        spread_um, detail = _spread(over)
        if spread_um <= tolerance_um:
            continue
        if name in declared_unmatched:
            findings.append(Finding(f"{prefix}.group_declared_unmatched", NOTE, name, detail))
        else:
            findings.append(Finding(f"{prefix}.group_not_matched", ERROR, name, detail))
    return findings


def _output_findings(
    prefix: str,
    timings: Mapping[str, Any],
    arrivals: _Arrivals,
    tolerance_um: float,
    output_scope: str,
) -> list[Finding]:
    scopes: dict[int, dict[str, float]] = {}
    for name, timing in timings.items():
        if str(getattr(timing.node_type, "value", timing.node_type)) != "output":
            continue
        scope = arrivals.depth[name] if output_scope == "depth" else 0
        scopes.setdefault(scope, {})[name] = arrivals.entrance[name]
    findings: list[Finding] = []
    for scope, at in sorted(scopes.items()):
        spread_um, detail = _spread(at)
        if spread_um > tolerance_um:
            subject = f"depth {scope}" if output_scope == "depth" else "all outputs"
            findings.append(Finding(f"{prefix}.outputs_not_matched", ERROR, subject, detail))
    return findings


class _Arrivals:
    """The arrivals of every node, computed along the graph from the inputs."""

    def __init__(self, timings: Mapping[str, Any], length_by_net: Mapping[str, float]) -> None:
        self._timings = timings
        self._length_by_net = length_by_net
        #: per node, the arrival over each incoming net
        self.over_nets: dict[str, dict[str, float]] = {}
        #: per node, the latest arrival at its entrance (0 without an incoming net)
        self.entrance: dict[str, float] = {}
        #: per node, the most nets on a path from an input to it
        self.depth: dict[str, int] = {}

    def resolve(self, name: str) -> bool:
        """Compute the arrivals of `name` and of everything before it; False on a cycle."""
        if name in self.entrance:
            return True
        # Iterative walk towards the inputs: a design is thousands of nodes deep.
        stack, open_nodes = [name], {name}
        while stack:
            node = stack[-1]
            sources = [str(edge.source_instance) for edge in self._timings[node].incoming_edges]
            pending = [source for source in sources if source not in self.entrance]
            if pending:
                if pending[0] in open_nodes:
                    return False
                stack.append(pending[0])
                open_nodes.add(pending[0])
                continue
            self._settle(node)
            stack.pop()
            open_nodes.discard(node)
        return True

    def _settle(self, node: str) -> None:
        over: dict[str, float] = {}
        depth = 0
        for edge in self._timings[node].incoming_edges:
            source = str(edge.source_instance)
            leaves_source_um = self.entrance[source] + float(
                self._timings[source].internal_delay_um
            )
            net = str(edge.edge_key.net_name)
            over[net] = leaves_source_um + float(self._length_by_net[net])
            depth = max(depth, self.depth[source] + 1)
        self.over_nets[node] = over
        self.entrance[node] = max(over.values(), default=0.0)
        self.depth[node] = depth

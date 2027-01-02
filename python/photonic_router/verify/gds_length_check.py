"""The check of a written GDS in a run with path-length matching (decision 0015).

A run that matches path lengths and writes a GDS reads the file back from
disk and makes four statements on it (design note 0010, section 3.3):

1. **Every net is measured**, by its path on the centre-line layer
   (`verify.gds_lengths`). A net without a length fails the check with
   the reason.
2. **The file holds the booked length**: the length read from the file
   is the length the record of the net books, to
   `RECORD_LENGTH_TOLERANCE_UM`.
3. **The groups are matched in the file**: the arrivals are walked again
   with the lengths of the file (`arrivals_with_net_lengths`, the walk
   the acceptance of the matching uses), and the spread of every
   matching group and of the outputs is judged by the predicate of the
   acceptance (`realized_spread_within_tolerance`, 2 nm, decision 0019).
   A group the benchmark declares unmatched is counted and shown and
   does not fail, as in the booked acceptance (decision 0006).
4. **The drawing is the path**: the polygon of every net is its path
   widened (`GdsFileView.net_drawing`). A net through a crossing
   component has a cut polygon; it is counted as not checked and does
   not fail here. The check of the circuit compares it
   (`verify.gds_connectivity`).

Of the run the check takes the circuit (which two ports a net joins),
the graph of the matching (which nets enter a node, the internal delays,
the order), which groups are declared unmatched, and the booked length
per net for statement 2. It takes no routed length for statement 3.

**A file without paths** (`--centerline-paths false`) is measured from
the polygon sides: the named second way `verify.lengths_from_polygon_sides`
(`records.fallbacks`). The sides give a length to tens of nanometres
(note 0010, section 3.1a), so statement 2 is held to
`SIDES_LENGTH_TOLERANCE_UM` plus `SIDES_LENGTH_TOLERANCE_PART` of the
length (note 0010, section 3.3), statement 3 is reported and **not
judged** (no tolerance is decided for it; 2 nm cannot be seen from the
sides), and statement 4 cannot be made. When the run wrote the paths and
the file holds none, the check fails.
"""

from __future__ import annotations

import json
import time
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Literal

from photonic_router.plm.path_length_diagnostics import (
    REALIZED_PATH_LENGTH_TOLERANCE_UM,
    arrivals_with_net_lengths,
    realized_spread_within_tolerance,
)
from photonic_router.plm.path_length_graph import NodeType, PathLengthAnalysisResult
from photonic_router.plm.path_length_requirements import edge_identity, node_depths
from photonic_router.records import fallbacks
from photonic_router.verify.gds_lengths import (
    DrawingCheck,
    GdsFileView,
    Measure,
    NetEnds,
    NetLength,
)

#: how far the length of a net's path in the file may be from the length
#: its record books, in um: the two are the same sum over the same integer
#: points, so only float noise is between them
RECORD_LENGTH_TOLERANCE_UM = 1.0e-6

#: the same for a file without paths, whose lengths are read from the
#: polygon sides: absolute in um, plus a part of the length (note 0010,
#: section 3.3; the largest seen on a routed net is 3.0 parts per million)
SIDES_LENGTH_TOLERANCE_UM = 5.0e-3
SIDES_LENGTH_TOLERANCE_PART = 5.0e-6

#: the name of the outputs in the acceptance of the matching, under which a
#: benchmark declares them unmatched
OUTPUTS_GROUP = "output_arrivals"


@dataclass(frozen=True)
class MatchingToCheck:
    """What the check takes of the matching of a run."""

    #: the graph along the light; its routed lengths are not read
    analysis: PathLengthAnalysisResult
    #: the groups the benchmark leaves unmatched on purpose, by node name
    declared_unmatched: frozenset[str] = frozenset()
    #: `all` or `depth` when the outputs are matched, else None
    output_scope: str | None = None


@dataclass(frozen=True)
class WrittenNet:
    """One net as the file holds it, beside what its record books."""

    net: str
    length: NetLength
    drawing: DrawingCheck
    #: the length the record of the net books; None when the run has no record of it
    booked_um: float | None

    @property
    def difference_um(self) -> float | None:
        """File length minus booked length; None when one of the two is missing."""
        if self.length.length_um is None or self.booked_um is None:
            return None
        return self.length.length_um - self.booked_um


@dataclass(frozen=True)
class WrittenGroup:
    """The spread of one matching group, or of the outputs, on the lengths of the file."""

    #: the node the nets of the group enter, or `OUTPUTS_GROUP`
    name: str
    kind: Literal["group", "outputs"]
    spread_um: float
    #: between which two arrivals the spread lies
    detail: str
    within_tolerance: bool
    declared_unmatched: bool


@dataclass(frozen=True)
class GdsLengthCheck:
    """The result of `check_written_lengths` for one file."""

    gds_file: str
    measure: Measure
    nets: tuple[WrittenNet, ...]
    groups: tuple[WrittenGroup, ...]
    #: False for a file measured from the sides: the spreads are reported only
    spreads_judged: bool
    #: what does not hold, one line each with the net or group and the numbers
    failures: tuple[str, ...]
    #: wall time of the parts in seconds: read, measure, drawings, spreads
    times_s: Mapping[str, float] = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        """Whether the file holds what the run booked."""
        return not self.failures

    @property
    def time_s(self) -> float:
        """The wall time of the whole check."""
        return float(sum(self.times_s.values()))

    @property
    def measured(self) -> int:
        """How many nets have a length."""
        return sum(1 for net in self.nets if net.length.measured)

    @property
    def largest_length_difference_um(self) -> float | None:
        """The largest distance of a file length from its booked length; None without any."""
        differences = [abs(d) for net in self.nets if (d := net.difference_um) is not None]
        return max(differences, default=None)

    def largest_spread_um(self, kind: Literal["group", "outputs"]) -> float | None:
        """The largest spread over the groups of `kind`; None when there is none."""
        return max((group.spread_um for group in self.groups if group.kind == kind), default=None)

    @property
    def largest_judged_spread_um(self) -> float | None:
        """The largest spread over the groups and the outputs that are held to the tolerance.

        A group the benchmark declares unmatched is left out. For a file
        measured from the sides, where no spread is judged, it is the
        measured number all the same. None when there is no such group.
        """
        return max(
            (group.spread_um for group in self.groups if not group.declared_unmatched),
            default=None,
        )

    def drawings(self, equal: bool | None) -> int:
        """How many drawings are equal (True), unequal (False) or not checked (None)."""
        return sum(1 for net in self.nets if net.drawing.equal is equal)

    def log_line(self) -> str:
        """The one line of the run's log."""
        over = [group for group in self.groups if not group.within_tolerance]
        fields = (
            ("passed", "yes" if self.passed else "no"),
            ("nets", str(len(self.nets))),
            ("measured", str(self.measured)),
            ("groups", str(sum(1 for group in self.groups if group.kind == "group"))),
            ("largest_spread_um", _cell(self.largest_spread_um("group"))),
            ("output_spread_um", _cell(self.largest_spread_um("outputs"))),
            ("spreads", "judged" if self.spreads_judged else "reported_not_judged"),
            ("over_tolerance", str(len(over))),
            ("declared_unmatched", str(sum(1 for group in over if group.declared_unmatched))),
            ("largest_length_difference_um", _cell(self.largest_length_difference_um, "{:.3g}")),
            ("drawings_equal", str(self.drawings(True))),
            ("drawings_unequal", str(self.drawings(False))),
            ("drawings_not_checked", str(self.drawings(None))),
            ("measure", self.measure),
            ("failures", str(len(self.failures))),
            ("gds_length_check_s", f"{self.time_s:.2f}"),
        )
        return "gds length check: " + " ".join(f"{key}={value}" for key, value in fields)

    def summary(self) -> dict[str, float | int | str | bool | None]:
        """The counts of the log line as values, for the layout's info and the report."""
        over = [group for group in self.groups if not group.within_tolerance]
        return {
            "passed": self.passed,
            "gds_file": self.gds_file,
            "measure": self.measure,
            "nets": len(self.nets),
            "measured": self.measured,
            "groups": sum(1 for group in self.groups if group.kind == "group"),
            "largest_group_spread_um": self.largest_spread_um("group"),
            "largest_output_spread_um": self.largest_spread_um("outputs"),
            "spreads_judged": self.spreads_judged,
            "spread_tolerance_um": REALIZED_PATH_LENGTH_TOLERANCE_UM,
            "groups_over_tolerance": len(over),
            "groups_declared_unmatched": sum(1 for group in over if group.declared_unmatched),
            "largest_length_difference_um": self.largest_length_difference_um,
            "drawings_equal": self.drawings(True),
            "drawings_unequal": self.drawings(False),
            "drawings_not_checked": self.drawings(None),
            "failure_count": len(self.failures),
            "gds_length_check_s": self.time_s,
        }

    def report_json(self) -> str:
        """The report of the check as JSON text.

        Under `lengths`: `summary` (the counts), `failures`, `times_s`,
        `groups` and `nets` (one entry each).
        """
        return json.dumps(
            {
                "lengths": {
                    "summary": self.summary(),
                    "failures": list(self.failures),
                    "times_s": dict(self.times_s),
                    "groups": [
                        {
                            "name": group.name,
                            "kind": group.kind,
                            "spread_um": group.spread_um,
                            "between": group.detail,
                            "within_tolerance": group.within_tolerance,
                            "declared_unmatched": group.declared_unmatched,
                        }
                        for group in self.groups
                    ],
                    "nets": [
                        {
                            "net": net.net,
                            "length_um": net.length.length_um,
                            "booked_um": net.booked_um,
                            "not_measured_because": net.length.reason,
                            "drawing_equal": net.drawing.equal,
                            "drawing_reason": net.drawing.reason,
                        }
                        for net in self.nets
                    ],
                }
            },
            indent=2,
            sort_keys=True,
        )


def _cell(value: float | None, form: str = "{:.6f}") -> str:
    return "-" if value is None else form.format(value)


def check_written_lengths(
    gds_file: Path | str,
    nets: Mapping[str, NetEnds],
    booked_um: Mapping[str, float],
    matching: MatchingToCheck,
    *,
    paths_written: bool = True,
) -> GdsLengthCheck:
    """Read `gds_file` back and check it against what the run booked.

    `nets` are the nets of the circuit as it was routed, each with its two
    ports; `booked_um` the length the record of each books. A file that
    cannot be read fails the check with that as its one failure. A file
    without paths is measured from the polygon sides and the fallback
    `verify.lengths_from_polygon_sides` is taken (module docstring); when
    the run wrote the paths (`paths_written`) that is a failure as well,
    so that a lost layer does not turn the check into the weaker one
    unseen.
    """
    times_s: dict[str, float] = {}
    started = time.perf_counter()
    try:
        view = GdsFileView.read(gds_file)
    except ValueError as error:
        times_s["read"] = time.perf_counter() - started
        return GdsLengthCheck(str(gds_file), "path", (), (), True, (str(error),), times_s)
    times_s["read"] = time.perf_counter() - started
    return check_read_lengths(
        view, nets, booked_um, matching, gds_file, paths_written=paths_written, times_s=times_s
    )


def check_read_lengths(
    view: GdsFileView,
    nets: Mapping[str, NetEnds],
    booked_um: Mapping[str, float],
    matching: MatchingToCheck,
    gds_file: Path | str,
    *,
    paths_written: bool = True,
    times_s: dict[str, float] | None = None,
) -> GdsLengthCheck:
    """`check_written_lengths` on a file that was read, the lost paths included.

    For a caller that holds the view (`flow_gds_check`, which hands it to
    the check of the circuit as well); `times_s` then has no `read`.
    """
    check = check_view(view, nets, booked_um, matching, gds_file=str(gds_file), times_s=times_s)
    if paths_written and not view.has_paths:
        lost = "the run wrote centre-line paths and the file holds none; measured from the sides"
        return replace(check, failures=(lost, *check.failures))
    return check


def check_view(
    view: GdsFileView,
    nets: Mapping[str, NetEnds],
    booked_um: Mapping[str, float],
    matching: MatchingToCheck,
    *,
    gds_file: str = "",
    times_s: dict[str, float] | None = None,
) -> GdsLengthCheck:
    """`check_written_lengths` on a file that was read."""
    times_s = {} if times_s is None else times_s
    by_path = view.has_paths
    if not by_path:
        fallbacks.take("verify.lengths_from_polygon_sides")

    started = time.perf_counter()
    lengths = view.net_lengths(nets)
    times_s["measure"] = time.perf_counter() - started

    started = time.perf_counter()
    drawings = {name: view.net_drawing(name, ends) for name, ends in nets.items()}
    times_s["drawings"] = time.perf_counter() - started

    written = tuple(
        WrittenNet(name, lengths[name], drawings[name], booked_um.get(name)) for name in nets
    )
    failures = [failure for net in written for failure in _net_failures(net)]

    started = time.perf_counter()
    groups, graph_failures = _groups_in_the_file(lengths, matching, judged=by_path)
    times_s["spreads"] = time.perf_counter() - started
    failures.extend(graph_failures)
    if by_path:
        failures.extend(
            f"{_subject(group)}: the arrivals differ by {group.spread_um * 1e3:.3f} nm in the "
            f"file ({group.detail}), over the tolerance of "
            f"{REALIZED_PATH_LENGTH_TOLERANCE_UM * 1e3:g} nm"
            for group in groups
            if not group.within_tolerance and not group.declared_unmatched
        )
    return GdsLengthCheck(
        gds_file=gds_file,
        measure="path" if by_path else "sides",
        nets=written,
        groups=groups,
        spreads_judged=by_path,
        failures=tuple(failures),
        times_s=times_s,
    )


def _subject(group: WrittenGroup) -> str:
    return "the outputs" if group.kind == "outputs" else f"group {group.name}"


def length_tolerance_um(measure: Measure, booked_um: float) -> float:
    """How far a length of the file may be from the booked one, by what it was read from."""
    if measure == "path":
        return RECORD_LENGTH_TOLERANCE_UM
    return SIDES_LENGTH_TOLERANCE_UM + SIDES_LENGTH_TOLERANCE_PART * booked_um


def _net_failures(net: WrittenNet) -> list[str]:
    """What does not hold for one net: no length, a length off, a drawing that is not its path."""
    if net.length.length_um is None:
        return [f"net {net.net}: not measured ({net.length.reason})"]
    failures: list[str] = []
    if net.booked_um is None:
        failures.append(f"net {net.net}: the run has no record of it to compare the file with")
    else:
        tolerance_um = length_tolerance_um(net.length.measure, net.booked_um)
        difference_um = net.length.length_um - net.booked_um
        if abs(difference_um) > tolerance_um:
            failures.append(
                f"net {net.net}: the file holds {net.length.length_um:.6f} um and the record "
                f"books {net.booked_um:.6f} um, {difference_um:+.6f} um apart "
                f"(tolerance {tolerance_um:.3g} um, measured from the {net.length.measure})"
            )
    if net.drawing.equal is False:
        failures.append(f"net {net.net}: the drawing is not its path ({net.drawing.reason})")
    return failures


def _groups_in_the_file(
    lengths: Mapping[str, NetLength], matching: MatchingToCheck, *, judged: bool
) -> tuple[tuple[WrittenGroup, ...], list[str]]:
    """The spread of every group and of the outputs on the lengths of the file.

    Without a length for every net of the graph no arrival is walked: the
    second value says so (the nets without a length of the circuit are
    failures of their own; a net of the graph that is none of the circuit
    is named here). With `judged` off every group counts as within the
    tolerance.
    """
    analysis = matching.analysis
    of_graph = {
        str(edge.edge_key.net_name)
        for timing in analysis.node_timings.values()
        for edge in timing.incoming_edges
    }
    length_um = {
        name: length.length_um for name, length in lengths.items() if length.length_um is not None
    }
    without = sorted(of_graph - set(length_um))
    if without:
        unknown = sorted(of_graph - set(lengths))
        failures = [
            f"net {name}: a net of the matching and none of the circuit" for name in unknown
        ]
        failures.append(
            f"the spreads of the groups were not recomputed: {len(without)} net(s) of the "
            f"matching have no length in the file ({without[0]})"
        )
        return (), failures
    output_arrival, arrival_by_edge = arrivals_with_net_lengths(analysis, length_um)
    groups: list[WrittenGroup] = []
    for node in analysis.topological_order:
        incoming = analysis.node_timings[node].incoming_edges
        if len(incoming) < 2:
            continue
        over_nets = {
            str(edge.edge_key.net_name): arrival_by_edge[edge_identity(edge.edge_key)]
            for edge in incoming
        }
        groups.append(_group(node, "group", over_nets, matching, judged))
    if matching.output_scope is not None:
        at_outputs = _widest_output_scope(analysis, output_arrival, matching.output_scope)
        if at_outputs:
            groups.append(_group(OUTPUTS_GROUP, "outputs", at_outputs, matching, judged))
    return tuple(groups), []


def _widest_output_scope(
    analysis: PathLengthAnalysisResult, output_arrival: Mapping[str, float], scope: str
) -> dict[str, float]:
    """The arrivals at the outputs that are matched with each other and lie furthest apart.

    Scope `all`: every output; `depth`: the outputs of one depth, and of
    the depths the one whose arrivals differ most.
    """
    depths = node_depths(analysis) if scope == "depth" else {}
    scopes: dict[int, dict[str, float]] = {}
    for name, timing in analysis.node_timings.items():
        if timing.node_type == NodeType.OUTPUT and name in output_arrival:
            scopes.setdefault(depths.get(name, 0), {})[name] = output_arrival[name]
    return max(scopes.values(), key=lambda at: max(at.values()) - min(at.values()), default={})


def _group(
    name: str,
    kind: Literal["group", "outputs"],
    arrivals_um: Mapping[str, float],
    matching: MatchingToCheck,
    judged: bool,
) -> WrittenGroup:
    first = min(arrivals_um, key=arrivals_um.__getitem__)
    last = max(arrivals_um, key=arrivals_um.__getitem__)
    spread_um = arrivals_um[last] - arrivals_um[first]
    return WrittenGroup(
        name=name,
        kind=kind,
        spread_um=spread_um,
        detail=(f"{first} at {arrivals_um[first]:.6f} um and {last} at {arrivals_um[last]:.6f} um"),
        within_tolerance=realized_spread_within_tolerance(spread_um) if judged else True,
        declared_unmatched=name in matching.declared_unmatched,
    )

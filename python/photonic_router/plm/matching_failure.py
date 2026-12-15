"""What a failed path-length matching carries and says about the room.

The acceptance (`routing/api.py`) ends the matching with
`MatchingFailedError` when a group stays unequal that the benchmark did not
declare so. The error carries what the matching found, so that the run can
still report it (`flow_plm.report_failed_path_length_matching`), and its
message says per requirement without a plan what the kernel's room report
measured on the nets that could carry the length
(`room_lines_of_failed_requirements`). This module words the report; it
measures and decides nothing.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from pathlib import Path
from typing import TypedDict

from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    EdgeKeyInfo,
    MeanderEdgeReport,
    MeanderInsertionReport,
    MeanderNetRoom,
    MeanderRoomReport,
    MeanderStripRoom,
)

#: how many requirements without a plan the message describes; the rest is counted
MAX_REQUIREMENTS_IN_MESSAGE = 3
#: how many ways of meeting one requirement (candidates of the planner) the message describes
MAX_WAYS_PER_REQUIREMENT = 3
#: how many strips of one net the message describes, the ones with the longest comb first
MAX_STRIPS_PER_NET = 2

#: the holder name the room report gives a comb whose amplitude is the height limit
_HEIGHT_LIMIT = "height limit"
#: the switch of the command line that sets the height limit
_HEIGHT_SWITCH = "--path-length-meander-height-um"


class FailedEdgeInfo(TypedDict):
    """One edge over the tolerance as the acceptance lists it; of its keys the one read here."""

    edge: EdgeKeyInfo


class FailedGroupInfo(TypedDict, total=False):
    """One group the acceptance failed: its node and, for a residual, its edges."""

    node_name: str
    failures: list[FailedEdgeInfo]


class AcceptanceInfo(TypedDict, total=False):
    """What is read here of `path_length_diagnostics.path_length_acceptance_summary`."""

    passed: bool
    #: the groups with a residual over the tolerance
    failed_groups: list[FailedGroupInfo]
    #: the groups whose realized arrivals differ by more than their tolerance
    realized_failed_groups: list[FailedGroupInfo]


class GroupDiagnosticInfo(TypedDict, total=False):
    """What the run's log and SUMMARY line read of the diagnostics of one group."""

    node_name: str
    within_tolerance: bool
    max_accepted_unmatched_um: float


class MatchingAnalysisInfo(TypedDict, total=False):
    """The entries of the analysis that the report of a matching reads; the dict holds more.

    It is the analysis in the form the GDS meta info takes
    (`path_length_analysis`).
    """

    #: one entry per requirement (`requirement_to_dict`)
    requirements: list[object]
    matching_group_diagnostics: list[GroupDiagnosticInfo]
    #: the groups before the diagnostics were made, read where those are missing
    matching_groups: list[GroupDiagnosticInfo]
    path_length_acceptance: AcceptanceInfo


def failed_group_names(acceptance: AcceptanceInfo) -> list[str]:
    """The names of the groups the acceptance found over a tolerance, each once."""
    names: list[str] = []
    for groups in (
        acceptance.get("failed_groups", []),
        acceptance.get("realized_failed_groups", []),
    ):
        for group in groups:
            name = str(group.get("node_name", ""))
            if name and name not in names:
                names.append(name)
    return names


def group_by_failed_net(acceptance: AcceptanceInfo, groups: frozenset[str]) -> dict[str, str]:
    """Per net that keeps a residual over the tolerance, its group; of `groups` only."""
    group_by_net: dict[str, str] = {}
    for group in acceptance.get("failed_groups", []):
        name = str(group.get("node_name", ""))
        if name not in groups:
            continue
        for failure in group.get("failures", []):
            net_name = failure.get("edge", {}).get("net_name")
            if net_name is not None:
                group_by_net.setdefault(str(net_name), name)
    return group_by_net


class MatchingFailedError(RuntimeError):
    """A group of paths stays unequal and the benchmark did not declare it so.

    Raised by the acceptance of the path-length matching, before the layout
    is drawn: a run that ends by it writes no layout. `analysis_info` is
    the analysis with its diagnostics per group and its acceptance, in the
    form the GDS meta info takes, and `meander_report` the planner's report
    with the room report. `report_file` is where the run wrote the two
    (None when it is not a run of the flow, or the file could not be
    written); the text of the error names the file once it is set.
    """

    def __init__(
        self,
        message: str,
        *,
        analysis_info: MatchingAnalysisInfo,
        meander_report: MeanderInsertionReport,
    ) -> None:
        super().__init__(message)
        self.analysis_info = analysis_info
        self.meander_report = meander_report
        self.report_file: Path | None = None

    def __str__(self) -> str:
        text = super().__str__()
        if self.report_file is None:
            return text
        return (
            f"{text}\n  The report of this matching, with the whole room report as the entry "
            f"`room` of `meander_insertion_report`: {self.report_file}"
        )


def _um(value: float) -> str:
    return f"{float(value):.6g}"


def _coordinate(value_um: float) -> str:
    """A coordinate to the nanometre, without trailing zeros."""
    text = f"{float(value_um):.3f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _point(point_um: tuple[float, float]) -> str:
    return f"({_coordinate(point_um[0])}, {_coordinate(point_um[1])})"


def _held_by(holders: tuple[str, ...]) -> str:
    return f"; held by {', '.join(holders)}" if holders else ""


def _raised_limit_um(amplitude_um: float) -> str:
    """A height limit that admits a comb of `amplitude_um`, rounded up to 1 nm."""
    return _um(math.ceil(float(amplitude_um) * 1000.0 - 1e-6) / 1000.0)


def _without_the_limit(strip: MeanderStripRoom) -> str:
    """What the strip's comb without the height limit says about raising the limit."""
    deep = strip.comb_without_height_limit
    if deep is None:
        return ""
    return (
        f"; with the limit ({_HEIGHT_SWITCH}) raised to at least "
        f"{_raised_limit_um(deep.amplitude_um)} um one comb adds at least {_um(deep.extra_um)} um "
        f"({deep.u_turns} U-turns)"
    )


def _strip_line(strip: MeanderStripRoom, room: MeanderRoomReport) -> str:
    """One side of one straight in words: where it is, what was measured, who holds it."""
    where = (
        f"straight {_point(strip.run_start_um)} to {_point(strip.run_end_um)}, {strip.side} side"
    )
    comb = strip.comb
    if comb is None:
        text = (
            f"{where}: {_um(strip.free_depth_um)} um deep is free, "
            f"the smallest comb needs {_um(room.shallowest_comb_depth_um)} um"
        )
        if strip.comb_without_height_limit is not None:
            return (
                f"{text}; bounded by the height limit of {_um(room.max_meander_height_um)} um"
                + _without_the_limit(strip)
            )
        return text + _held_by(strip.free_depth_holders)
    text = (
        f"{where}: one comb adds at least {_um(comb.extra_um)} um "
        f"({comb.u_turns} U-turns of {_um(comb.amplitude_um)} um)"
    )
    if strip.comb_holders == (_HEIGHT_LIMIT,):
        return (
            f"{text}; bounded by the height limit of {_um(room.max_meander_height_um)} um"
            + _without_the_limit(strip)
        )
    return text + _held_by(strip.comb_holders)


def _strip_order(strip: MeanderStripRoom) -> tuple[float, float, float, str]:
    """The strips with the longest comb first, then the deepest free strip."""
    extra_um = 0.0 if strip.comb is None else strip.comb.extra_um
    return (-extra_um, -strip.free_depth_um, -strip.run_length_um, strip.side)


def _net_summary(net: MeanderNetRoom, room: MeanderRoomReport, asked_um: float) -> str:
    """What one comb adds to the net, in one clause."""
    if not net.strips:
        return (
            f"no straight is long enough for a comb (its longest is "
            f"{_um(net.longest_straight_um)} um, the smallest comb replaces "
            f"{_um(room.narrowest_comb_um)} um)"
        )
    if net.one_comb_extra_um <= 0.0:
        return "no comb was accepted beside any of its straights"
    text = f"one comb adds at least {_um(net.one_comb_extra_um)} um"
    if net.one_comb_extra_um >= asked_um:
        # The figure does not say that there is no room: it was read before
        # the first comb of the run was planned.
        text += " (not less than was asked; the note above says how the plan can fail all the same)"
    return text


def _net_lines(
    room: MeanderRoomReport,
    asked: tuple[RoutedEdgeKey, float],
    need_um: float,
    shown: set[RoutedEdgeKey],
) -> list[str]:
    """The lines of one net of a candidate: what was asked of it, what one comb adds, its strips."""
    edge, asked_um = asked
    head = f"        {edge.net_name}, asked for {_um(asked_um)} um"
    if asked_um > need_um + 1e-6:
        head += f" in all ({_um(asked_um - need_um)} um of it for earlier requirements)"
    net = room.of(edge)
    if net is None:
        return [f"{head}: the room report has no entry for it"]
    lines = [f"{head}: {_net_summary(net, room, asked_um)}"]
    if not net.strips:
        return lines
    if edge in shown:
        return [f"{lines[0]}; its strips are listed above"]
    shown.add(edge)
    strips = sorted(net.strips, key=_strip_order)
    lines.extend(f"          {_strip_line(strip, room)}" for strip in strips[:MAX_STRIPS_PER_NET])
    if len(strips) > MAX_STRIPS_PER_NET:
        lines.append(f"          ... {len(strips) - MAX_STRIPS_PER_NET} more strip(s) of this net")
    return lines


def _candidates(entry: MeanderEdgeReport) -> list[tuple[tuple[RoutedEdgeKey, float], ...]]:
    """The ways the requirement could be met, each as its nets with what was asked of each.

    The way on the requirement's own net comes first, the others in the
    planner's order. A requirement without recorded candidates has the one
    way on its own net.
    """
    ways = [
        tuple(zip(request.edges, request.requested_total_um, strict=True))
        for request in entry.candidate_requests
    ]
    if not ways:
        return [((entry.edge, float(entry.requested_extra_length_um)),)]
    own = [way for way in ways if all(edge == entry.edge for edge, _ in way)]
    return own + [way for way in ways if way not in own]


def _way_head(way: tuple[tuple[RoutedEdgeKey, float], ...], own_edge: RoutedEdgeKey) -> str:
    if all(edge == own_edge for edge, _ in way):
        return "on the net itself:"
    if len(way) == 1:
        return "on a net upstream:"
    return f"on {len(way)} nets upstream that must each take it:"


def _requirement_lines(
    room: MeanderRoomReport,
    entry: MeanderEdgeReport,
    group: str,
    shown: set[RoutedEdgeKey],
) -> list[str]:
    """The lines of one requirement the planner could not place."""
    ways = _candidates(entry)
    need_um = float(entry.requested_extra_length_um)
    count = f"{len(ways)} ways" if len(ways) != 1 else "1 way"
    if len(ways) > MAX_WAYS_PER_REQUIREMENT:
        count += f", the first {MAX_WAYS_PER_REQUIREMENT} of them follow"
    lines = [
        (
            f"  - group {group} needs {_um(need_um)} um more on {entry.edge.net_name}; "
            f"the planner tried {count}:"
        )
    ]
    for way in ways[:MAX_WAYS_PER_REQUIREMENT]:
        lines.append(f"      {_way_head(way, entry.edge)}")
        for asked in way:
            lines.extend(_net_lines(room, asked, need_um, shown))
    return lines


def room_lines_of_failed_requirements(
    report: MeanderInsertionReport, group_by_net: Mapping[str, str]
) -> list[str]:
    """What the room report measured for the requirements without a plan, as message lines.

    `group_by_net` names, per net of a requirement that failed the
    acceptance, the group it belongs to; a requirement of another net is
    left out. Per requirement: the group, the need, and per way the planner
    tried (the net itself, or nets upstream) what was asked of each net,
    what one comb adds to it at least, and per strip the straight by its
    two ends, the comb and who holds it. The first
    `MAX_REQUIREMENTS_IN_MESSAGE` requirements, `MAX_WAYS_PER_REQUIREMENT`
    ways of each and `MAX_STRIPS_PER_NET` strips of a net are described
    and the rest counted. Empty when the report has no room report or no
    such requirement.
    """
    room = report.room
    failed = [
        entry
        for entry in report.results
        if entry.status == "no_candidate" and entry.edge.net_name in group_by_net
    ]
    if room is None or not failed:
        return []
    lines = [
        (
            "  What the room report measured before the first meander was planned, per net "
            "for ONE comb beside one straight. It is not all a net can take: several combs "
            "on a net add more, a meander planned earlier in the run can have taken the "
            "room, and the search tries a fixed list of depths and can miss a comb."
        ),
        (
            f"  The smallest comb adds {_um(room.smallest_comb_extra_um)} um, replaces "
            f"{_um(room.narrowest_comb_um)} um of straight and needs a strip "
            f"{_um(room.shallowest_comb_depth_um)} um deep; the height limit is "
            f"{_um(room.max_meander_height_um)} um ({_HEIGHT_SWITCH}). Points are (x, y) in "
            "um; a side is seen from the first point to the second."
        ),
    ]
    shown: set[RoutedEdgeKey] = set()
    for entry in failed[:MAX_REQUIREMENTS_IN_MESSAGE]:
        lines.extend(_requirement_lines(room, entry, group_by_net[entry.edge.net_name], shown))
    if len(failed) > MAX_REQUIREMENTS_IN_MESSAGE:
        lines.append(
            f"  - ... {len(failed) - MAX_REQUIREMENTS_IN_MESSAGE} more requirement(s) without a plan"
        )
    lines.append(
        "  To make room: move a named holder away from the straight, give the net a longer "
        "straight, or raise the height limit where it is the bound."
    )
    return lines

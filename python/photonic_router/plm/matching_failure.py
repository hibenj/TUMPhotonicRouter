"""What a failed path-length matching carries and says about the room.

The acceptance (`routing/api.py`) ends the matching with
`MatchingFailedError` when a group stays unequal that the benchmark did not
declare so. The error carries what the matching found, so that the run can
still report it (`flow_plm.report_failed_path_length_matching`), and its
text (`failed_matching_text`) says per requirement without a plan what the
kernel's room report measured on the nets that could carry the length
(`room_lines_of_failed_requirements`). This module words the report; it
measures and decides nothing.
"""

from __future__ import annotations

import logging
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, TypedDict

from photonic_router.plm.meander_room import (
    FIXED_OBSTACLE_HOLDER,
    GRID_EDGE_HOLDER,
    HEIGHT_LIMIT_HOLDER,
    PLANNED_MEANDER_HOLDER,
)
from photonic_router.plm.path_length_requirements import edge_identity_from_info
from photonic_router.plm.room_claim import EdgeIdentity, RoomClaim
from photonic_router.records import fallbacks
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    EdgeKeyInfo,
    MeanderEdgeReport,
    MeanderInsertionReport,
    MeanderNetRoom,
    MeanderRoomReport,
    MeanderStripRoom,
)

if TYPE_CHECKING:
    from photonic_router.plm.claim_rounds import ClaimRounds, ClaimRoundsInfo

_LOGGER = logging.getLogger(__name__)

#: how many requirements without a plan the message describes; the rest is counted
MAX_REQUIREMENTS_IN_MESSAGE = 3
#: how many ways of meeting one requirement (candidates of the planner) the message describes
MAX_WAYS_PER_REQUIREMENT = 3
#: how many strips of one net the message describes, the ones with the longest comb first
MAX_STRIPS_PER_NET = 2

#: the holders of the room report that are no net (`meander_room.HOLDER_NAME_OF_KIND`),
#: in words a user of the router has
_HOLDER_WORDS = {
    FIXED_OBSTACLE_HOLDER: "a component or a kept-free area",
    PLANNED_MEANDER_HOLDER: "a meander planned before",
    GRID_EDGE_HOLDER: "the edge of the routing area",
    HEIGHT_LIMIT_HOLDER: "the height limit",
}
#: a length below which two asked lengths are the same, in um
_SAME_UM = 1e-6


class FailedEdgeInfo(TypedDict, total=False):
    """One edge over the tolerance as the acceptance lists it; of its keys those read here."""

    edge: EdgeKeyInfo
    #: the planner's own reason for the requirement of this edge
    meander_reason: str


class FailedGroupInfo(TypedDict, total=False):
    """One group the acceptance failed: its node and, for a residual, its edges."""

    node_name: str
    failures: list[FailedEdgeInfo]


class AcceptanceInfo(TypedDict, total=False):
    """What is read here of `path_length_diagnostics.path_length_acceptance_summary`."""

    #: the groups with a residual over the tolerance
    failed_groups: list[FailedGroupInfo]
    #: the groups whose realized arrivals differ by more than their tolerance
    realized_failed_groups: list[FailedGroupInfo]


class GroupDiagnosticInfo(TypedDict, total=False):
    """What the run's log and SUMMARY line read of the diagnostics of one group."""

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
    #: the rounds of the claim, only when one was made (`plm/claim_rounds.py`)
    room_claims: ClaimRoundsInfo


def failed_group_names(acceptance: AcceptanceInfo) -> list[str]:
    """The names of the groups the acceptance found over a tolerance, each once.

    The groups with a residual first, then those whose realized arrivals
    differ. A group without a name counts under the empty name.
    """
    names: list[str] = []
    # read as it is found: the summary is a dict that the acceptance built
    both: tuple[object, object] = (
        acceptance.get("failed_groups", []),
        acceptance.get("realized_failed_groups", []),
    )
    for groups in both:
        for group in groups if isinstance(groups, list) else []:
            if not isinstance(group, dict):
                continue
            name = str(group.get("node_name", ""))
            if name not in names:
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


def unmet_edge_count(acceptance: AcceptanceInfo, groups: frozenset[str]) -> int:
    """How many nets keep a residual over the tolerance in `groups`.

    The acceptance's `failed_edge_count` without the groups that are
    declared unmatched: the number a round of the claim must lower
    (`plm/claim_rounds.py`).
    """
    return sum(
        len(group.get("failures", []))
        for group in acceptance.get("failed_groups", [])
        if str(group.get("node_name", "")) in groups
    )


def group_by_failed_edge(
    acceptance: AcceptanceInfo, groups: frozenset[str]
) -> dict[EdgeIdentity, str]:
    """Per net that keeps a residual over the tolerance, its group; of `groups` only.

    As `group_by_failed_net`, with the net by its `edge_identity` (name
    and both ends): a name alone does not say which net it is. A failure
    whose edge cannot be read is left out.
    """
    group_by_edge: dict[EdgeIdentity, str] = {}
    for group in acceptance.get("failed_groups", []):
        name = str(group.get("node_name", ""))
        if name not in groups:
            continue
        for failure in group.get("failures", []):
            identity = edge_identity_from_info(failure.get("edge"))
            if identity is not None:
                group_by_edge.setdefault(identity, name)
    return group_by_edge


class MatchingFailedError(RuntimeError):
    """A group of paths stays unequal and the benchmark did not declare it so.

    Raised by the acceptance of the path-length matching, before the layout
    is drawn: a run that ends by it writes no layout. `analysis_info` is
    the analysis with its diagnostics per group and its acceptance, in the
    form the GDS meta info takes, and `meander_report` the planner's report
    with the room report. `room_claim` is the claim the rule of
    `plm/room_claim.py` makes for this failure: the nets that would be
    routed again to make room; None when no requirement is without room
    on every way. `unmet_count` is the number of nets that keep a residual
    in a group that is not declared unmatched. `claim_rounds` is set by
    the loop that acts on the claim (`plm/claim_rounds.py`): the rounds it
    made and why none followed; None when it made none and had no reason
    to give (the setting at 0, or a first failure without a claim). The
    text of the error holds its paragraph after the planner's reasons.
    The run that reports the failure sets two more:
    `layout_note`, what it says about the layout it did not write, and
    `report_file`, where it wrote the report of the matching (None when
    the file could not be written). The text of the error ends with both
    once they are set.
    """

    def __init__(
        self,
        message: str,
        *,
        analysis_info: MatchingAnalysisInfo,
        meander_report: MeanderInsertionReport,
        room_claim: RoomClaim | None = None,
        unmet_count: int = 0,
    ) -> None:
        super().__init__(message)
        self.analysis_info = analysis_info
        self.meander_report = meander_report
        self.room_claim = room_claim
        self.unmet_count = int(unmet_count)
        self.claim_rounds: ClaimRounds | None = None
        self.layout_note: str | None = None
        self.report_file: Path | None = None

    def __str__(self) -> str:
        lines = [super().__str__()]
        if self.claim_rounds is not None:
            lines.extend(self.claim_rounds.text_lines())
        if self.layout_note is not None:
            lines.append(f"  {self.layout_note}")
        if self.report_file is not None:
            lines.append(
                "  The report of this matching, with the whole room report as the entry "
                f"`room` of `meander_insertion_report`: {self.report_file}"
            )
        return "\n".join(lines)


def _um(value: float) -> str:
    return f"{float(value):.6g}"


def _coordinate(value_um: float) -> str:
    """A coordinate to the nanometre, without trailing zeros."""
    text = f"{float(value_um):.3f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _point(point_um: tuple[float, float]) -> str:
    return f"({_coordinate(point_um[0])}, {_coordinate(point_um[1])})"


def _held_by(holders: tuple[str, ...]) -> str:
    """Who holds a strip: a net by its name, anything else in words."""
    if not holders:
        return ""
    words = [_HOLDER_WORDS.get(holder, f"net {holder}") for holder in holders]
    return f"; held by {', '.join(words)}"


def _without_the_limit(strip: MeanderStripRoom, room: MeanderRoomReport) -> str:
    """What was read on the strip without the height limit; nothing when that is no higher comb.

    It says what was read and promises nothing: no run with a raised limit
    was made since the planner takes the exact height, and a deeper comb
    takes other room than the one before.
    """
    deep = strip.comb_without_height_limit
    if deep is None or deep.amplitude_um <= room.max_meander_height_um + _SAME_UM:
        return ""
    return (
        f"; without the limit one comb here would be {_um(deep.amplitude_um)} um high and add "
        f"{_um(deep.extra_um)} um"
    )


def _strip_line(strip: MeanderStripRoom, room: MeanderRoomReport) -> str:
    """One side of one straight in words: where it is, what was measured, who holds it."""
    where = (
        f"straight {_point(strip.run_start_um)} to {_point(strip.run_end_um)}, {strip.side} side"
    )
    limit = f"the height limit of {_um(room.max_meander_height_um)} um"
    comb = strip.comb
    if comb is None:
        text = (
            f"{where}: {_um(strip.free_depth_um)} um deep is free, "
            f"the smallest comb needs {_um(room.shallowest_comb_depth_um)} um"
        )
        if strip.comb_without_height_limit is not None:
            return f"{text}; no comb was accepted within {limit}" + _without_the_limit(strip, room)
        return text + _held_by(strip.free_depth_holders)
    text = (
        f"{where}: one comb adds at least {_um(comb.extra_um)} um "
        f"({comb.u_turns} U-turns of {_um(comb.amplitude_um)} um)"
    )
    if strip.comb_holders == (HEIGHT_LIMIT_HOLDER,):
        return f"{text}; its bound is {limit}" + _without_the_limit(strip, room)
    return text + _held_by(strip.comb_holders)


def _strip_order(strip: MeanderStripRoom) -> tuple[float, float, float, str]:
    """The strips with the longest comb first, then the deepest free strip."""
    extra_um = 0.0 if strip.comb is None else strip.comb.extra_um
    return (-extra_um, -strip.free_depth_um, -strip.run_length_um, strip.side)


def _net_summary(net: MeanderNetRoom, room: MeanderRoomReport) -> str:
    """What one comb adds to the net, in one clause."""
    if not net.strips:
        return (
            f"no straight is long enough for a comb (its longest is "
            f"{_um(net.longest_straight_um)} um, the smallest comb replaces "
            f"{_um(room.narrowest_comb_um)} um)"
        )
    if net.one_comb_extra_um <= 0.0:
        return "no comb was accepted beside any of its straights"
    return f"one comb adds at least {_um(net.one_comb_extra_um)} um"


@dataclass(frozen=True)
class _Way:
    """One way the planner tried for a requirement: its nets with what was asked of each."""

    #: per net the length asked of it in all, in um
    nets: tuple[tuple[RoutedEdgeKey, float], ...]
    #: what this requirement asked of each net, in um
    for_requirement_um: float

    def key(self) -> tuple[tuple[RoutedEdgeKey, float], ...]:
        """What makes two ways of two requirements the same way."""
        return tuple((edge, round(asked_um, 6)) for edge, asked_um in self.nets)

    def names(self) -> str:
        return ", ".join(edge.net_name for edge, _ in self.nets)


def _ways(entry: MeanderEdgeReport) -> list[_Way]:
    """The ways the planner tried for the requirement, in its order; none when none is recorded."""
    return [
        _Way(
            nets=tuple(zip(request.edges, request.requested_total_um, strict=True)),
            for_requirement_um=float(request.requested_for_requirement_um),
        )
        for request in entry.candidate_requests
    ]


def _short_of(room: MeanderRoomReport, way: _Way) -> list[tuple[RoutedEdgeKey, float, bool]]:
    """The nets of the way on which one comb reads less than was asked: the net, by how
    much, and whether the room report has no entry for it (then by all that was asked)."""
    short: list[tuple[RoutedEdgeKey, float, bool]] = []
    for edge, asked_um in way.nets:
        net = room.of(edge)
        missing_um = asked_um if net is None else asked_um - net.one_comb_extra_um
        if missing_um > _SAME_UM:
            short.append((edge, missing_um, net is None))
    return short


def _closest_first(room: MeanderRoomReport, ways: list[_Way], own: RoutedEdgeKey) -> list[_Way]:
    """The ways by how close one comb per net comes to what was asked.

    A way in which every net reads enough comes first; among equals the
    way on the requirement's own net, then the planner's order.
    """

    def order(indexed: tuple[int, _Way]) -> tuple[float, bool, int]:
        index, way = indexed
        missing_um = sum(missing for _, missing, _ in _short_of(room, way))
        return (missing_um, any(edge != own for edge, _ in way.nets), index)

    return [way for _, way in sorted(enumerate(ways), key=order)]


def _way_verdict(room: MeanderRoomReport, way: _Way) -> str:
    """What the figures of the way's nets come to, in one clause."""
    short = _short_of(room, way)
    if not short:
        every = "the net reads" if len(way.nets) == 1 else "every net reads"
        return (
            f"{every} at least what was asked in one comb, and the plan failed all the "
            "same: a meander planned earlier in the run can hold the room that was read, "
            "or the length asked can need a comb of another height than the strip takes"
        )
    unread = [edge.net_name for edge, _, no_entry in short if no_entry]
    less = [edge.net_name for edge, _, no_entry in short if not no_entry]
    parts: list[str] = []
    if less:
        reads = "reads" if len(less) == 1 else "read"
        parts.append(f"in one comb {' and '.join(less)} {reads} less than was asked")
    if unread:
        parts.append(f"the room of {' and '.join(unread)} was not read")
    return "; ".join(parts)


def _way_head(way: _Way, own_edge: RoutedEdgeKey) -> str:
    if all(edge == own_edge for edge, _ in way.nets):
        return "on the net itself"
    if len(way.nets) == 1:
        return "on a net upstream"
    return f"on {len(way.nets)} nets upstream that must each take it"


def _net_lines(
    room: MeanderRoomReport,
    edge: RoutedEdgeKey,
    shown: set[RoutedEdgeKey],
    *,
    asked_um: float | None = None,
    for_requirement_um: float = 0.0,
) -> list[str]:
    """The lines of one net: what was asked of it, what one comb adds, its strips.

    `asked_um` is the length a way asked of the net in all and
    `for_requirement_um` the share of the requirement; without `asked_um`
    the net is described and nothing is said of what was asked.
    """
    head = f"        {edge.net_name}"
    if asked_um is not None:
        head += f", asked for {_um(asked_um)} um"
        if asked_um > for_requirement_um + _SAME_UM:
            head += f" in all ({_um(for_requirement_um)} um of it for this requirement)"
    net = room.of(edge)
    if net is None:
        return [f"{head}: the room report has no entry for it"]
    lines = [f"{head}: {_net_summary(net, room)}"]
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


@dataclass
class _Described:
    """What the message has described so far, so that nothing is described twice."""

    #: the nets whose strips are listed
    nets: set[RoutedEdgeKey]
    #: per way that was described (`_Way.key`), the net of the requirement it was described for
    ways: dict[object, str]


def _requirement_lines(
    room: MeanderRoomReport,
    entry: MeanderEdgeReport,
    group: str,
    described: _Described,
) -> list[str]:
    """The lines of one requirement the planner could not place."""
    need_um = float(entry.requested_extra_length_um)
    ways = _closest_first(room, _ways(entry), entry.edge)
    head = f"  - group {group} needs {_um(need_um)} um more on {entry.edge.net_name}; "
    if not ways:
        # nothing is made up in its place: the net is described, and no way
        return [
            head + "no way the planner tried is recorded for it. Read on the net itself:",
            *_net_lines(room, entry.edge, described.nets),
        ]
    if len(ways) > MAX_WAYS_PER_REQUIREMENT:
        head += (
            f"the planner tried {len(ways)} ways, the {MAX_WAYS_PER_REQUIREMENT} that come "
            "closest in one comb follow:"
        )
    else:
        head += f"the planner tried {len(ways)} way{'s' if len(ways) != 1 else ''}:"
    lines = [head]
    for way in ways[:MAX_WAYS_PER_REQUIREMENT]:
        first = described.ways.get(way.key())
        if first is not None:
            lines.append(
                f"      {_way_head(way, entry.edge)} ({way.names()}): the same way as for "
                f"{first} above; {_way_verdict(room, way)}"
            )
            continue
        described.ways[way.key()] = entry.edge.net_name
        lines.append(f"      {_way_head(way, entry.edge)}:")
        for edge, asked_um in way.nets:
            lines.extend(
                _net_lines(
                    room,
                    edge,
                    described.nets,
                    asked_um=asked_um,
                    for_requirement_um=way.for_requirement_um,
                )
            )
        lines.append(f"        this way: {_way_verdict(room, way)}")
    return lines


def room_lines_of_failed_requirements(
    report: MeanderInsertionReport, group_by_net: Mapping[str, str]
) -> list[str]:
    """What the room report measured for the requirements without a plan, as message lines.

    `group_by_net` names, per net of a requirement that failed the
    acceptance, the group it belongs to; a requirement of another net is
    left out. Per requirement: the group, the need, and per way the planner
    tried (the net itself, or nets upstream) what was asked of each net,
    what one comb adds to it at least, per strip the straight by its two
    ends, the comb and who holds it, and what the figures of the way come
    to. The ways stand by how close they come, a way in which every net
    reads enough first; a way that an earlier requirement described is
    named and not described again. The ways are those the planner
    recorded (`MeanderEdgeReport.candidate_requests`): for a requirement
    without one the net itself is described and no way is named. The
    first `MAX_REQUIREMENTS_IN_MESSAGE`
    requirements, `MAX_WAYS_PER_REQUIREMENT` ways of each and
    `MAX_STRIPS_PER_NET` strips of a net are described and the rest
    counted. Empty when the report has no room report or no such
    requirement.

    Raises:
        ValueError: a candidate of a requirement names another number of
            nets than of asked lengths.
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
            "on a net add more, and a meander planned earlier in the run can have taken the "
            "room. The planner tries the endpoint insets largest first; within one inset it "
            "takes the comb with the fewest U-turns that fits beside a straight, at the exact "
            "height the length needs within the height limit."
        ),
        (
            f"  The smallest comb adds {_um(room.smallest_comb_extra_um)} um, replaces "
            f"{_um(room.narrowest_comb_um)} um of straight and needs a strip "
            f"{_um(room.shallowest_comb_depth_um)} um deep; the height limit is "
            f"{_um(room.max_meander_height_um)} um. Points are (x, y) in um; a side is seen "
            "from the first point to the second."
        ),
    ]
    described = _Described(nets=set(), ways={})
    for entry in failed[:MAX_REQUIREMENTS_IN_MESSAGE]:
        lines.extend(_requirement_lines(room, entry, group_by_net[entry.edge.net_name], described))
    if len(failed) > MAX_REQUIREMENTS_IN_MESSAGE:
        lines.append(
            f"  - ... {len(failed) - MAX_REQUIREMENTS_IN_MESSAGE} more requirement(s) without a plan"
        )
    lines.append(
        "  What can be changed: the placement of the components a named net connects, so "
        "that there is more distance beside the named straight; the order of the nets in "
        "the circuit, which decides whose meander is planned first; a larger chip or pitch "
        "where a component or a kept-free area holds the strip; or, where that is "
        "acceptable, declaring the group unmatched (--path-length-declared-unmatched-groups)."
    )
    return lines


def reason_lines_of_failed_requirements(
    acceptance: AcceptanceInfo, groups: frozenset[str]
) -> list[str]:
    """The planner's own reason per requirement over the tolerance, of `groups` only.

    The kernel's text, for whoever works on the planner; it stands after
    what a user can read. The first `MAX_REQUIREMENTS_IN_MESSAGE` are given
    and the rest counted; empty when no requirement has a reason.
    """
    reasons = [
        (str(failure.get("edge", {}).get("net_name", "<unknown>")), str(failure["meander_reason"]))
        for group in acceptance.get("failed_groups", [])
        if str(group.get("node_name", "")) in groups
        for failure in group.get("failures", [])
        if failure.get("meander_reason")
    ]
    if not reasons:
        return []
    lines = [
        (
            "  The planner's own reason per requirement, as the kernel gives it (the report "
            "has it for every requirement):"
        )
    ]
    lines.extend(f"  - {net}: {reason}" for net, reason in reasons[:MAX_REQUIREMENTS_IN_MESSAGE])
    if len(reasons) > MAX_REQUIREMENTS_IN_MESSAGE:
        lines.append(f"  - ... {len(reasons) - MAX_REQUIREMENTS_IN_MESSAGE} more")
    return lines


def failed_matching_text(
    head: str,
    undeclared: Sequence[str],
    report: MeanderInsertionReport,
    acceptance: AcceptanceInfo,
) -> str:
    """The text of a failed matching: what failed, the room, what can be changed, the reasons.

    `head` is the text of the acceptance without the planner's reasons
    (`format_path_length_acceptance_failure`) and `undeclared` the groups
    that are not declared unmatched. An error while the room or the
    reasons are put into words is logged as a warning and leaves a line in
    their place: the text of the failure is never lost to it. That is the
    named second way `plm.failure_room_not_worded`.
    """
    lines = [head, f"  Undeclared group(s): {', '.join(undeclared)}."]
    groups = frozenset(undeclared)
    try:
        lines.extend(
            room_lines_of_failed_requirements(report, group_by_failed_net(acceptance, groups))
        )
        lines.extend(reason_lines_of_failed_requirements(acceptance, groups))
    except Exception:
        fallbacks.take("plm.failure_room_not_worded")
        _LOGGER.warning(
            "what the room report measured for the failed matching could not be put into words",
            exc_info=True,
        )
        lines.append(
            "  (What the room report measured could not be put into words; the warning in "
            "the log has the error.)"
        )
    return "\n".join(lines)

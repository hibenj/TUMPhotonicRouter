"""Which nets a requirement without room would have routed again: the rule of the claim.

A matching fails for lack of room when a requirement finds, on every way
the planner tried, a net to which one comb adds less than the way asks of
it. Decision 0021 lets the matching then claim room back from the routing:
the net that needs the length, the nets that hold the strips beside it and
the nets of its group are ripped up and routed again together. This module
is the rule that names those nets, and nothing else. It reads the planner's
report (the slack of a requirement, the room of its net, who holds it) and
the analysis (which nets enter the same node); it measures nothing, routes
nothing and decides nothing about a comb. No net is routed again by it
yet: the acceptance names the claim on the failure it raises
(`MatchingFailedError.room_claim`) and the report of a failed matching
writes it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import TypedDict

from photonic_router.plm.path_length_graph import NodeType, PathLengthAnalysisResult
from photonic_router.plm.path_length_requirements import edge_identity
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    EdgeKeyInfo,
    MeanderEdgeReport,
    MeanderInsertionReport,
    edge_key_info,
)

#: a net by `edge_identity`: its name and its two ends
EdgeIdentity = tuple[str, str, str, str, str]
#: the most nets one claim may name; the number the final crossing repair
#: takes for one round (`routing/verify_repair.py`), not measured for a claim
MAX_CLAIM_NETS = 12
#: a slack above this, below zero, is no lack of room, in um; the length
#: under which the message of a failed matching calls two lengths the same
_SAME_UM = 1e-6


class ClaimedRequirementInfo(TypedDict):
    """`ClaimedRequirement` as the report of a failed matching writes it; lengths in um."""

    edge: EdgeKeyInfo
    group: str
    need_um: float
    slack_um: float
    holders: list[EdgeKeyInfo]
    partners: list[EdgeKeyInfo]
    room_read: bool
    partners_named: bool


class RoomClaimInfo(TypedDict):
    """`RoomClaim` as the report of a failed matching writes it."""

    nets: list[EdgeKeyInfo]
    max_nets: int
    within_bound: bool
    requirements: list[ClaimedRequirementInfo]


@dataclass(frozen=True)
class ClaimedRequirement:
    """One requirement without room for a comb on any of its ways, and the nets it names.

    ``edge`` is the net that needs ``need_um`` more, ``group`` the group of
    the acceptance it belongs to, and ``slack_um`` the planner's slack
    (`MeanderEdgeReport.slack_um`, below zero). ``holders`` are the nets
    that hold a strip beside a straight of ``edge`` and ``partners`` the
    other nets that enter the node ``edge`` enters, both without ``edge``
    itself. A net can be a holder and a partner.

    Two things the rule does not name are said, so that an empty list is
    not read as "there is none". ``room_read`` is False when the room
    report has no entry for ``edge`` (or the report has no room at all):
    its holders are then unknown, not absent. ``partners_named`` is False
    for a net that enters an output of the circuit alone: its group is
    the group of the outputs, its partners are the nets into the other
    outputs, and the rule does not name them (an outputs group can be
    sixteen nets).
    """

    edge: RoutedEdgeKey
    group: str
    need_um: float
    slack_um: float
    holders: tuple[RoutedEdgeKey, ...]
    partners: tuple[RoutedEdgeKey, ...]
    room_read: bool = True
    partners_named: bool = True

    def to_info_dict(self) -> ClaimedRequirementInfo:
        """The requirement as a dict for the report of a failed matching."""
        return {
            "edge": edge_key_info(self.edge),
            "group": self.group,
            "need_um": float(self.need_um),
            "slack_um": float(self.slack_um),
            "holders": [edge_key_info(edge) for edge in self.holders],
            "partners": [edge_key_info(edge) for edge in self.partners],
            "room_read": self.room_read,
            "partners_named": self.partners_named,
        }


@dataclass(frozen=True)
class RoomClaim:
    """The nets one round would rip up and route again together, and why.

    ``requirements`` stand with the largest need first, equal needs by
    `edge_identity`. ``edges`` are the nets of all of them, each once: per
    requirement its own net, then its holders, then its partners. A claim
    of more than `MAX_CLAIM_NETS` nets is named and not to be routed
    (``within_bound``).
    """

    requirements: tuple[ClaimedRequirement, ...]
    edges: tuple[RoutedEdgeKey, ...]

    @property
    def within_bound(self) -> bool:
        """Whether the claim names at most `MAX_CLAIM_NETS` nets."""
        return len(self.edges) <= MAX_CLAIM_NETS

    def to_info_dict(self) -> RoomClaimInfo:
        """The claim as a dict for the report of a failed matching."""
        return {
            "nets": [edge_key_info(edge) for edge in self.edges],
            "max_nets": MAX_CLAIM_NETS,
            "within_bound": self.within_bound,
            "requirements": [requirement.to_info_dict() for requirement in self.requirements],
        }


def _each_once(edges: list[RoutedEdgeKey], *, without: RoutedEdgeKey) -> tuple[RoutedEdgeKey, ...]:
    kept: list[RoutedEdgeKey] = []
    for edge in edges:
        if edge != without and edge not in kept:
            kept.append(edge)
    return tuple(kept)


def _holders(
    report: MeanderInsertionReport, edge: RoutedEdgeKey
) -> tuple[tuple[RoutedEdgeKey, ...], bool]:
    """The nets that hold a strip of the net's own straights, in the order of its strips,
    and whether the room of the net was read at all."""
    net = None if report.room is None else report.room.of(edge)
    if net is None:
        return (), False
    held: list[RoutedEdgeKey] = []
    for strip in net.strips:
        held.extend(strip.free_depth_holder_edges)
        held.extend(strip.comb_holder_edges)
    return _each_once(held, without=edge), True


def _partners(
    analysis: PathLengthAnalysisResult, edge: RoutedEdgeKey
) -> tuple[tuple[RoutedEdgeKey, ...], bool]:
    """The other nets that enter the node the net enters, in the order of the analysis,
    and whether that names its partners.

    It does not for a net that enters an output of the circuit alone (its
    partners are the nets into the other outputs) and for a net whose
    node the analysis does not have.
    """
    node = analysis.node_timings.get(analysis.target_instance(edge))
    if node is None:
        return (), False
    partners = _each_once([incoming.edge_key for incoming in node.incoming_edges], without=edge)
    return partners, bool(partners) or node.node_type != NodeType.OUTPUT


def _is_without_room(entry: MeanderEdgeReport) -> bool:
    return (
        entry.status == "no_candidate" and entry.slack_um is not None and entry.slack_um < -_SAME_UM
    )


def room_claim_of(
    report: MeanderInsertionReport,
    analysis: PathLengthAnalysisResult,
    group_by_edge: Mapping[EdgeIdentity, str],
) -> RoomClaim | None:
    """The claim the rule makes for a matching that failed; None when it makes none.

    ``group_by_edge`` names, per net that failed the acceptance in a group
    that is not declared unmatched, that group, by the net's
    `edge_identity` (`matching_failure.group_by_failed_edge`); a
    requirement of another net makes no claim, also when it has the name
    of one of these. Of those, a requirement makes one when the planner
    could not place it and its slack is below zero: on every way it tried
    there is a net to which one comb adds less than the way asks. A
    requirement with room on a way is a matter of the planner and makes
    none.
    """
    entries = sorted(
        (
            entry
            for entry in report.results
            if edge_identity(entry.edge) in group_by_edge and _is_without_room(entry)
        ),
        key=lambda entry: (-float(entry.requested_extra_length_um), edge_identity(entry.edge)),
    )
    if not entries:
        return None
    requirements: list[ClaimedRequirement] = []
    for entry in entries:
        holders, room_read = _holders(report, entry.edge)
        partners, partners_named = _partners(analysis, entry.edge)
        requirements.append(
            ClaimedRequirement(
                edge=entry.edge,
                group=group_by_edge[edge_identity(entry.edge)],
                need_um=float(entry.requested_extra_length_um),
                slack_um=float(entry.slack_um if entry.slack_um is not None else 0.0),
                holders=holders,
                partners=partners,
                room_read=room_read,
                partners_named=partners_named,
            )
        )
    edges: list[RoutedEdgeKey] = []
    for requirement in requirements:
        for edge in (requirement.edge, *requirement.holders, *requirement.partners):
            if edge not in edges:
                edges.append(edge)
    return RoomClaim(requirements=tuple(requirements), edges=tuple(edges))

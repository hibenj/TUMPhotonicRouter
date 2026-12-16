"""The rule of the claim (`plm/room_claim.py`) on built reports: which nets it names, and when none."""

from __future__ import annotations

from photonic_router.flow_plm import _room_claim_line
from photonic_router.plm.matching_failure import group_by_failed_edge
from photonic_router.plm.path_length_graph import (
    NodeIncomingEdgeTiming,
    NodeTiming,
    NodeType,
    PathLengthAnalysisResult,
)
from photonic_router.plm.path_length_requirements import edge_identity
from photonic_router.plm.room_claim import MAX_CLAIM_NETS, room_claim_of
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderEdgeReport,
    MeanderInsertionReport,
    MeanderNetRoom,
    MeanderRoomReport,
    MeanderStripRoom,
    edge_key_info,
)

from tests.fixtures.path_length import edge_key, meander_report

OWN = edge_key("own", "a,o1", "c,i0")
PARTNER = edge_key("partner", "b,o1", "c,i1")
BELOW = edge_key("below", "b,o2", "d,i0")
OTHER = edge_key("other", "e,o1", "f,i0")
OUTPUT = edge_key("output", "c,o1", "gc,o1")


def _without_plan(edge: RoutedEdgeKey, need_um: float, slack_um: float | None) -> MeanderEdgeReport:
    return MeanderEdgeReport(
        edge=edge,
        requested_extra_length_um=need_um,
        status="no_candidate",
        unmatched_length_um=need_um,
        slack_um=slack_um,
    )


def _strip(side: str, free: list[RoutedEdgeKey], comb: list[RoutedEdgeKey]) -> MeanderStripRoom:
    """One side of a straight of 120 um without a comb; only who holds it is read here."""
    return MeanderStripRoom(
        run_start_um=(0.0, 0.0),
        run_end_um=(120.0, 0.0),
        run_length_um=120.0,
        side=side,
        free_depth_um=17.0,
        free_depth_holders=tuple(edge.net_name for edge in free),
        comb=None,
        comb_holders=tuple(edge.net_name for edge in comb),
        comb_without_height_limit=None,
        free_depth_holder_edges=tuple(free),
        comb_holder_edges=tuple(comb),
    )


def _report(
    entries: list[MeanderEdgeReport], strips: dict[RoutedEdgeKey, list[MeanderStripRoom]]
) -> MeanderInsertionReport:
    report = meander_report(entries)
    report.room = MeanderRoomReport(
        narrowest_comb_um=50.0,
        shallowest_comb_depth_um=21.032,
        smallest_comb_extra_um=24.83,
        max_meander_height_um=80.0,
        nets=tuple(
            MeanderNetRoom(
                edge=edge,
                longest_straight_um=120.0,
                one_comb_extra_um=0.0,
                one_comb_extra_without_height_limit_um=0.0,
                strips=tuple(of_net),
            )
            for edge, of_net in strips.items()
        ),
    )
    return report


def _groups(*nets: tuple[RoutedEdgeKey, str]) -> dict[tuple[str, str, str, str, str], str]:
    """The group of each net that failed the acceptance, by the net's identity."""
    return {edge_identity(edge): group for edge, group in nets}


def _analysis(
    entering: dict[str, list[RoutedEdgeKey]], outputs: tuple[str, ...] = ()
) -> PathLengthAnalysisResult:
    """An analysis of which only the nets that enter each node, and its type, are read."""
    return PathLengthAnalysisResult(
        topological_order=list(entering),
        node_arrival_um={},
        node_arrival_input_um={},
        node_arrival_output_um={},
        node_timings={
            node: NodeTiming(
                node_name=node,
                node_type=NodeType.OUTPUT if node in outputs else NodeType.GATE,
                internal_delay_um=0.0,
                input_arrival_um=0.0,
                output_arrival_um=0.0,
                incoming_edges=[NodeIncomingEdgeTiming(edge, 0.0, 0.0, 0.0) for edge in edges],
            )
            for node, edges in entering.items()
        },
        edge_missing_lengths_um={},
        requirements=[],
    )


def test_a_requirement_without_room_names_its_net_the_holders_of_its_strips_and_its_partners() -> (
    None
):
    report = _report(
        [_without_plan(OWN, 149.92, -149.92)],
        # the partner holds one side, another net the other and the bound of a comb
        {OWN: [_strip("left", [PARTNER], []), _strip("right", [BELOW, OWN], [BELOW])]},
    )

    claim = room_claim_of(report, _analysis({"c": [PARTNER, OWN]}), _groups((OWN, "c")))

    assert claim is not None and claim.within_bound
    # the net first, then who holds its strips in their order, then its group; each once
    assert claim.edges == (OWN, PARTNER, BELOW)
    (requirement,) = claim.requirements
    assert (requirement.edge, requirement.group) == (OWN, "c")
    assert (requirement.need_um, requirement.slack_um) == (149.92, -149.92)
    assert requirement.holders == (PARTNER, BELOW)
    assert requirement.partners == (PARTNER,)
    assert requirement.room_read and requirement.partners_named
    assert claim.to_info_dict() == {
        "nets": [edge_key_info(edge) for edge in (OWN, PARTNER, BELOW)],
        "max_nets": MAX_CLAIM_NETS,
        "within_bound": True,
        "requirements": [
            {
                "edge": edge_key_info(OWN),
                "group": "c",
                "need_um": 149.92,
                "slack_um": -149.92,
                "holders": [edge_key_info(PARTNER), edge_key_info(BELOW)],
                "partners": [edge_key_info(PARTNER)],
                "room_read": True,
                "partners_named": True,
            }
        ],
    }


def test_the_requirements_stand_by_need_then_by_their_net_and_a_net_is_named_once() -> None:
    entries = [
        _without_plan(PARTNER, 60.0, -60.0),
        _without_plan(OWN, 60.0, -10.0),
        _without_plan(OTHER, 160.0, -17.2),
    ]
    report = _report(
        entries,
        {
            OWN: [_strip("left", [PARTNER], [])],
            PARTNER: [_strip("left", [BELOW], [])],
            OTHER: [_strip("right", [BELOW], [])],
        },
    )
    groups = _groups((OWN, "c"), (PARTNER, "c"), (OTHER, "f"))
    analysis = _analysis({"c": [OWN, PARTNER], "f": [OTHER]})

    claim = room_claim_of(report, analysis, groups)
    again = room_claim_of(_report(entries[::-1], {}), analysis, groups)

    assert claim is not None and again is not None
    # the larger need first; the two of 60 um by their net's name, whatever the order given
    assert [requirement.edge for requirement in claim.requirements] == [OTHER, OWN, PARTNER]
    assert [requirement.edge for requirement in again.requirements] == [OTHER, OWN, PARTNER]
    assert claim.edges == (OTHER, BELOW, OWN, PARTNER)
    # a net that enters a node alone, which is no output, has no partner, and that is all of them
    assert claim.requirements[0].partners == () and claim.requirements[0].partners_named
    # without a room report the holders are not known, which is not the same as none
    assert all(requirement.holders == () for requirement in again.requirements)
    assert not any(requirement.room_read for requirement in again.requirements)
    assert all(requirement.room_read for requirement in claim.requirements)
    assert _room_claim_line(again).endswith(
        "; the room of other, own, partner was not read, so who holds it is not named"
    )
    assert "was not read" not in _room_claim_line(claim)


def test_room_on_a_way_another_group_or_a_plan_makes_no_claim() -> None:
    analysis = _analysis({"c": [OWN, PARTNER]})
    planned = MeanderEdgeReport(OWN, 40.0, status="planned", slack_um=-5.0)

    for entry in (
        _without_plan(OWN, 40.0, 0.0),  # one comb adds what is asked on some way
        _without_plan(OWN, 40.0, 12.5),
        _without_plan(OWN, 40.0, None),  # the pass read no slack for it
        planned,
    ):
        assert room_claim_of(_report([entry], {}), analysis, _groups((OWN, "c"))) is None
    # a net that is in no undeclared group of the acceptance
    report = _report([_without_plan(OWN, 40.0, -40.0)], {})
    assert room_claim_of(report, analysis, {}) is None
    assert room_claim_of(report, analysis, _groups((PARTNER, "c"))) is None


def test_the_group_of_a_net_is_found_by_its_ends_not_by_its_name_alone() -> None:
    """Two nets of one name: only the one the acceptance failed makes a claim."""
    namesake = edge_key("own", "x,o1", "y,i0")
    acceptance = {
        "failed_groups": [
            {"node_name": "c", "failures": [{"edge": edge_key_info(OWN)}, {"edge": "unreadable"}]},
            {"node_name": "declared", "failures": [{"edge": edge_key_info(PARTNER)}]},
        ]
    }
    groups = group_by_failed_edge(acceptance, frozenset({"c"}))  # type: ignore[arg-type]
    assert groups == {edge_identity(OWN): "c"}
    report = _report([_without_plan(namesake, 90.0, -90.0), _without_plan(OWN, 40.0, -40.0)], {})

    claim = room_claim_of(report, _analysis({"c": [OWN], "y": [namesake]}), groups)

    assert claim is not None
    assert [requirement.edge for requirement in claim.requirements] == [OWN]
    assert claim.edges == (OWN,)


def test_a_net_that_only_bounds_the_comb_of_a_strip_is_a_holder() -> None:
    """A strip with a comb: who ends its free depth and who keeps the comb shallow are both named."""
    report = _report(
        [_without_plan(OWN, 149.92, -30.0)],
        {OWN: [_strip("left", [PARTNER], [BELOW]), _strip("right", [], [OTHER, BELOW])]},
    )

    claim = room_claim_of(report, _analysis({"c": [OWN]}), _groups((OWN, "c")))

    assert claim is not None
    assert claim.requirements[0].holders == (PARTNER, BELOW, OTHER)
    assert claim.edges == (OWN, PARTNER, BELOW, OTHER)


def test_a_net_into_an_output_says_that_its_partners_are_not_named() -> None:
    """The group of an output is the other outputs; the rule names none of them and says so."""
    other_output = edge_key("output_2", "c,o2", "gc2,o1")
    report = _report([_without_plan(OUTPUT, 80.0, -80.0)], {OUTPUT: [_strip("left", [BELOW], [])]})
    analysis = _analysis({"gc": [OUTPUT], "gc2": [other_output]}, outputs=("gc", "gc2"))

    claim = room_claim_of(report, analysis, _groups((OUTPUT, "output_arrivals")))

    assert claim is not None
    (requirement,) = claim.requirements
    assert requirement.partners == () and not requirement.partners_named
    assert requirement.room_read
    assert claim.edges == (OUTPUT, BELOW)  # the other output is not in the claim
    assert claim.to_info_dict()["requirements"][0]["partners_named"] is False
    assert _room_claim_line(claim) == (
        "      - Room claim by rule (no net is routed again): 2 net(s) for 1 requirement(s) "
        "without room for one comb on any way: output, below; the group partners of output "
        "are not named (a net into an output: its group is the other outputs)"
    )


def test_a_claim_of_more_nets_than_the_bound_is_named_and_says_so() -> None:
    holders = [edge_key(f"h{index:02d}", "x,o1", f"y{index},i0") for index in range(MAX_CLAIM_NETS)]
    report = _report([_without_plan(OUTPUT, 80.0, -80.0)], {OUTPUT: [_strip("left", holders, [])]})

    claim = room_claim_of(report, _analysis({"gc": [OUTPUT]}), _groups((OUTPUT, "output_arrivals")))

    assert claim is not None
    assert claim.edges == (OUTPUT, *holders) and len(claim.edges) == MAX_CLAIM_NETS + 1
    assert not claim.within_bound
    assert claim.to_info_dict()["within_bound"] is False
    assert "; more nets than one claim may take" in _room_claim_line(claim)

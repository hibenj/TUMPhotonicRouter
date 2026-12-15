"""What a failed path-length matching says about the room: a built report in, the text out."""

from __future__ import annotations

from pathlib import Path

from photonic_router.plm.matching_failure import (
    MAX_REQUIREMENTS_IN_MESSAGE,
    MAX_STRIPS_PER_NET,
    MAX_WAYS_PER_REQUIREMENT,
    AcceptanceInfo,
    MatchingFailedError,
    failed_group_names,
    group_by_failed_net,
    room_lines_of_failed_requirements,
)
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderCandidateRequest,
    MeanderEdgeReport,
    MeanderInsertionReport,
    MeanderNetRoom,
    MeanderRoomComb,
    MeanderRoomReport,
    MeanderStripRoom,
    edge_key_info,
)

from tests.fixtures.path_length import edge_key, meander_report

OWN = edge_key("own", "src0,o1", "gate0,i0")
UPSTREAM = edge_key("upstream", "src1,o1", "src0,i0")
SHORT = edge_key("short", "src2,o1", "src0,i1")
GROUPS = {"own": "gate0"}


def _strip(
    side: str,
    *,
    free_um: float,
    free_holders: tuple[str, ...],
    comb: MeanderRoomComb | None = None,
    comb_holders: tuple[str, ...] = (),
    deep: MeanderRoomComb | None = None,
    start_um: tuple[float, float] = (1179.507, 147.0),
    end_um: tuple[float, float] = (1299.507, 147.0),
) -> MeanderStripRoom:
    return MeanderStripRoom(
        run_start_um=start_um,
        run_end_um=end_um,
        run_length_um=abs(end_um[0] - start_um[0]) + abs(end_um[1] - start_um[1]),
        side=side,
        free_depth_um=free_um,
        free_depth_holders=free_holders,
        comb=comb,
        comb_holders=comb_holders,
        comb_without_height_limit=deep,
    )


def _net(
    edge: RoutedEdgeKey, *strips: MeanderStripRoom, longest_um: float = 120.0
) -> MeanderNetRoom:
    combs = [strip.comb.extra_um for strip in strips if strip.comb is not None]
    deeps = [
        strip.comb_without_height_limit.extra_um
        for strip in strips
        if strip.comb_without_height_limit is not None
    ]
    return MeanderNetRoom(
        edge=edge,
        longest_straight_um=longest_um,
        one_comb_extra_um=max(combs, default=0.0),
        one_comb_extra_without_height_limit_um=max(deeps, default=0.0),
        strips=strips,
    )


def _room(*nets: MeanderNetRoom, height_um: float = 80.0) -> MeanderRoomReport:
    return MeanderRoomReport(
        narrowest_comb_um=50.0,
        shallowest_comb_depth_um=21.032,
        smallest_comb_extra_um=24.8298,
        max_meander_height_um=height_um,
        nets=nets,
    )


def _failed(
    edge: RoutedEdgeKey,
    *requests: MeanderCandidateRequest,
    need_um: float = 149.92,
) -> MeanderEdgeReport:
    return MeanderEdgeReport(
        edge=edge,
        requested_extra_length_um=need_um,
        status="no_candidate",
        reason="synthetic",
        unmatched_length_um=need_um,
        candidate_requests=requests,
    )


def _report(room: MeanderRoomReport | None, *entries: MeanderEdgeReport) -> MeanderInsertionReport:
    report = meander_report(list(entries))
    report.room = room
    return report


def _direct(edge: RoutedEdgeKey, asked_um: float = 149.92) -> MeanderCandidateRequest:
    return MeanderCandidateRequest("direct_edge", (edge,), (asked_um,))


def test_a_net_between_two_nets_names_the_straight_and_both_holders() -> None:
    room = _room(
        _net(
            OWN,
            _strip("left", free_um=17.527, free_holders=("partner",)),
            _strip("right", free_um=16.473, free_holders=("below",)),
        )
    )

    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN, _direct(OWN))), GROUPS)

    assert lines[2:-1] == [
        "  - group gate0 needs 149.92 um more on own; the planner tried 1 way:",
        "      on the net itself:",
        "        own, asked for 149.92 um: no comb was accepted beside any of its straights",
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 17.527 um deep "
            "is free, the smallest comb needs 21.032 um; held by partner"
        ),
        (
            "          straight (1179.507, 147) to (1299.507, 147), right side: 16.473 um deep "
            "is free, the smallest comb needs 21.032 um; held by below"
        ),
    ]


def test_the_head_says_what_the_figure_is_and_the_end_what_to_do() -> None:
    room = _room(_net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))))

    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN, _direct(OWN))), GROUPS)

    assert lines[0].startswith(
        "  What the room report measured before the first meander was planned"
    )
    assert "for ONE comb beside one straight" in lines[0]
    assert "several combs on a net add more" in lines[0]
    assert "can miss a comb" in lines[0]
    assert lines[1].startswith(
        "  The smallest comb adds 24.8298 um, replaces 50 um of straight and needs a strip "
        "21.032 um deep; the height limit is 80 um (--path-length-meander-height-um)."
    )
    assert lines[-1].startswith("  To make room: move a named holder away from the straight")
    # the figure is one comb as it was measured, not a verdict on the room
    assert "no room" not in "\n".join(lines)


def test_the_height_limit_as_the_bound_says_how_far_to_raise_it() -> None:
    room = _room(
        _net(
            OWN,
            _strip(
                "right",
                free_um=187.848,
                free_holders=("beside", "fixed obstacle"),
                comb=MeanderRoomComb(extra_um=571.319, amplitude_um=80.0, u_turns=7),
                comb_holders=("height limit",),
                deep=MeanderRoomComb(extra_um=906.847, amplitude_um=121.9405, u_turns=7),
            ),
            _strip(
                "left",
                free_um=56.152,
                free_holders=("beside",),
                comb=MeanderRoomComb(extra_um=409.709, amplitude_um=56.12, u_turns=5),
                comb_holders=("beside",),
                deep=MeanderRoomComb(extra_um=409.709, amplitude_um=56.12, u_turns=5),
            ),
        )
    )
    report = _report(room, _failed(OWN, _direct(OWN, 9649.92), need_um=9649.92))

    lines = room_lines_of_failed_requirements(report, GROUPS)

    assert lines[4] == "        own, asked for 9649.92 um: one comb adds at least 571.319 um"
    # the strip with the longer comb comes first; no net is named for the limit
    assert lines[5] == (
        "          straight (1179.507, 147) to (1299.507, 147), right side: one comb adds at "
        "least 571.319 um (7 U-turns of 80 um); bounded by the height limit of 80 um; with the "
        "limit (--path-length-meander-height-um) raised to at least 121.941 um one comb adds "
        "at least 906.847 um (7 U-turns)"
    )
    # a comb that a net keeps shallow names the net, and says nothing of the limit
    assert lines[6] == (
        "          straight (1179.507, 147) to (1299.507, 147), left side: one comb adds at "
        "least 409.709 um (5 U-turns of 56.12 um); held by beside"
    )


def test_a_limit_below_the_smallest_comb_is_named_as_the_bound() -> None:
    room = _room(
        _net(
            OWN,
            _strip(
                "left",
                free_um=90.0,
                free_holders=("grid edge",),
                deep=MeanderRoomComb(extra_um=300.5, amplitude_um=21.0, u_turns=3),
            ),
        ),
        height_um=12.0,
    )

    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN, _direct(OWN))), GROUPS)

    assert lines[5].endswith(
        "left side: 90 um deep is free, the smallest comb needs 21.032 um; bounded by the "
        "height limit of 12 um; with the limit (--path-length-meander-height-um) raised to at "
        "least 21 um one comb adds at least 300.5 um (3 U-turns)"
    )


def test_a_figure_that_covers_what_was_asked_does_not_read_as_no_room() -> None:
    comb = MeanderRoomComb(extra_um=19710.5, amplitude_um=80.0, u_turns=275)
    room = _room(
        _net(
            OWN,
            _strip(
                "right", free_um=187.8, free_holders=(), comb=comb, comb_holders=("height limit",)
            ),
        )
    )
    report = _report(room, _failed(OWN, _direct(OWN, 9649.92), need_um=9649.92))

    lines = room_lines_of_failed_requirements(report, GROUPS)

    assert lines[4] == (
        "        own, asked for 9649.92 um: one comb adds at least 19710.5 um (not less than "
        "was asked; the note above says how the plan can fail all the same)"
    )
    # the limit is the bound and no comb was read without it: nothing is said of raising it
    assert lines[5].endswith("(275 U-turns of 80 um); bounded by the height limit of 80 um")


def test_an_upstream_candidate_is_a_way_of_its_own_with_what_was_asked_of_each_net() -> None:
    unread = edge_key("unread", "src3,o1", "src2,i0")
    room = _room(
        _net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))),
        _net(UPSTREAM, longest_um=32.493),
        _net(SHORT, _strip("left", free_um=0.0, free_holders=("fixed obstacle",))),
    )
    entry = _failed(
        OWN,
        MeanderCandidateRequest("transparent_serial_upstream", (UPSTREAM,), (149.92,)),
        MeanderCandidateRequest("common_mode_upstream_bundle", (SHORT, unread), (188.67, 149.92)),
        _direct(OWN),
    )

    lines = room_lines_of_failed_requirements(_report(room, entry), GROUPS)

    # the net itself first, then the planner's order
    assert lines[2:-1] == [
        "  - group gate0 needs 149.92 um more on own; the planner tried 3 ways:",
        "      on the net itself:",
        "        own, asked for 149.92 um: no comb was accepted beside any of its straights",
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 17.527 um deep "
            "is free, the smallest comb needs 21.032 um; held by partner"
        ),
        "      on a net upstream:",
        (
            "        upstream, asked for 149.92 um: no straight is long enough for a comb (its "
            "longest is 32.493 um, the smallest comb replaces 50 um)"
        ),
        "      on 2 nets upstream that must each take it:",
        (
            "        short, asked for 188.67 um in all (38.75 um of it for earlier "
            "requirements): no comb was accepted beside any of its straights"
        ),
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 0 um deep is "
            "free, the smallest comb needs 21.032 um; held by fixed obstacle"
        ),
        "        unread, asked for 149.92 um: the room report has no entry for it",
    ]


def test_more_requirements_ways_and_strips_than_are_printed_are_counted() -> None:
    strip = _strip("left", free_um=17.527, free_holders=("partner",))
    room = _room(
        _net(OWN, *([strip] * (MAX_STRIPS_PER_NET + 2))),
        _net(UPSTREAM, longest_um=32.493),
    )
    upstream = MeanderCandidateRequest("transparent_serial_upstream", (UPSTREAM,), (149.92,))
    ways = (_direct(OWN), *([upstream] * (MAX_WAYS_PER_REQUIREMENT + 1)))
    entries = [_failed(OWN, *ways) for _ in range(MAX_REQUIREMENTS_IN_MESSAGE + 2)]

    lines = room_lines_of_failed_requirements(_report(room, *entries), GROUPS)

    heads = [line for line in lines if line.startswith("  - group gate0 needs")]
    assert len(heads) == MAX_REQUIREMENTS_IN_MESSAGE
    assert all(
        head.endswith(
            f"the planner tried {len(ways)} ways, the first {MAX_WAYS_PER_REQUIREMENT} of them "
            "follow:"
        )
        for head in heads
    )
    assert lines[-2] == "  - ... 2 more requirement(s) without a plan"
    # the strips of a net are described once
    assert lines.count("          ... 2 more strip(s) of this net") == 1
    assert sum("; its strips are listed above" in line for line in lines) == (
        MAX_REQUIREMENTS_IN_MESSAGE - 1
    )
    assert sum(line == "      on a net upstream:" for line in lines) == (
        MAX_REQUIREMENTS_IN_MESSAGE * (MAX_WAYS_PER_REQUIREMENT - 1)
    )


def test_only_the_requirements_of_the_named_groups_without_a_plan_are_described() -> None:
    room = _room(
        _net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))),
        _net(UPSTREAM, longest_um=32.493),
    )
    planned = MeanderEdgeReport(edge=OWN, requested_extra_length_um=30.0, status="planned")
    declared = _failed(UPSTREAM, _direct(UPSTREAM))

    assert room_lines_of_failed_requirements(_report(room, planned, declared), GROUPS) == []
    assert (
        room_lines_of_failed_requirements(_report(None, _failed(OWN, _direct(OWN))), GROUPS) == []
    )
    # a requirement the planner recorded no candidate for is described on its own net
    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN), declared), GROUPS)
    assert lines[2] == "  - group gate0 needs 149.92 um more on own; the planner tried 1 way:"
    assert lines[3] == "      on the net itself:"
    assert "upstream" not in "\n".join(lines)


def test_the_candidates_of_a_requirement_without_a_plan_go_into_the_meta_info() -> None:
    failed = _failed(OWN, _direct(OWN))

    assert failed.to_info_dict()["candidate_requests"] == [
        {
            "reason": "direct_edge",
            "edges": [
                {
                    "net_name": "own",
                    "source": {"instance": "src0", "port": "o1"},
                    "target": {"instance": "gate0", "port": "i0"},
                }
            ],
            "requested_total_um": [149.92],
        }
    ]
    planned = MeanderEdgeReport(edge=OWN, requested_extra_length_um=30.0, status="planned")
    assert "candidate_requests" not in planned.to_info_dict()


def test_the_error_carries_what_the_matching_found_and_names_the_file_once_it_is_written() -> None:
    report = _report(None, _failed(OWN, _direct(OWN)))
    error = MatchingFailedError(
        "Path-length matching failed: x", analysis_info={"requirements": []}, meander_report=report
    )

    assert isinstance(error, RuntimeError)  # callers that catch the old error still do
    assert str(error) == "Path-length matching failed: x"
    assert error.meander_report is report and error.analysis_info == {"requirements": []}

    error.report_file = Path("build/verification/x_failed_matching.json")

    assert str(error) == (
        "Path-length matching failed: x\n"
        "  The report of this matching, with the whole room report as the entry `room` of "
        "`meander_insertion_report`: build/verification/x_failed_matching.json"
    )


def test_the_groups_of_the_failed_nets_are_read_from_the_acceptance() -> None:
    acceptance: AcceptanceInfo = {
        "passed": False,
        "failed_groups": [
            {"node_name": "gate0", "failures": [{"edge": edge_key_info(OWN)}]},
            {"node_name": "declared", "failures": [{"edge": edge_key_info(UPSTREAM)}]},
        ],
        "realized_failed_groups": [{"node_name": "gate0"}, {"node_name": "output_arrivals"}],
    }

    # every group over a tolerance once, a residual or a realized spread
    assert failed_group_names(acceptance) == ["gate0", "declared", "output_arrivals"]
    assert failed_group_names({}) == []
    # a group that is declared unmatched does not put its nets into the message
    assert group_by_failed_net(acceptance, frozenset({"gate0"})) == GROUPS
    assert group_by_failed_net(acceptance, frozenset({"gate0", "declared"})) == {
        "own": "gate0",
        "upstream": "declared",
    }

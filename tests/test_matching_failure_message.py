"""What a failed path-length matching says about the room: a built report in, the text out."""

from __future__ import annotations

import logging
from pathlib import Path

import pytest
from photonic_router.plm import matching_failure, meander_room
from photonic_router.plm.matching_failure import (
    MAX_REQUIREMENTS_IN_MESSAGE,
    MAX_STRIPS_PER_NET,
    MAX_WAYS_PER_REQUIREMENT,
    AcceptanceInfo,
    MatchingFailedError,
    failed_group_names,
    failed_matching_text,
    group_by_failed_net,
    reason_lines_of_failed_requirements,
    room_lines_of_failed_requirements,
)
from photonic_router.records import fallbacks
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    SPLIT_OVER_RUNS,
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
    return MeanderCandidateRequest("direct_edge", (edge,), (asked_um,), asked_um)


def _upstream(*edges: RoutedEdgeKey, asked_um: float = 149.92) -> MeanderCandidateRequest:
    """A candidate upstream that asks the same of each of its nets, for this requirement alone."""
    reason = "transparent_serial_upstream" if len(edges) == 1 else "common_mode_upstream_bundle"
    return MeanderCandidateRequest(reason, edges, (asked_um,) * len(edges), asked_um)


def _with_room(edge: RoutedEdgeKey, extra_um: float, *, holder: str = "beside") -> MeanderNetRoom:
    """A net with one strip whose comb adds `extra_um`."""
    return _net(
        edge,
        _strip(
            "left",
            free_um=60.0,
            free_holders=(holder,),
            comb=MeanderRoomComb(extra_um=extra_um, amplitude_um=56.0, u_turns=5),
            comb_holders=(holder,),
        ),
    )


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
            "is free, the smallest comb needs 21.032 um; held by net partner"
        ),
        (
            "          straight (1179.507, 147) to (1299.507, 147), right side: 16.473 um deep "
            "is free, the smallest comb needs 21.032 um; held by net below"
        ),
        "        this way: in one comb own reads less than was asked",
    ]


def test_the_head_says_what_the_figure_is_and_the_end_what_a_user_can_change() -> None:
    room = _room(_net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))))

    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN, _direct(OWN))), GROUPS)

    assert lines[0].startswith(
        "  What the room report measured before the first meander was planned"
    )
    assert "for ONE comb beside one straight" in lines[0]
    assert "several combs on a net add more" in lines[0]
    # how the planner chooses: no list of heights (design note 0011, slice R2)
    assert lines[0].endswith(
        "The planner tries the endpoint insets largest first; within one inset it takes the "
        "comb with the fewest U-turns that fits beside a straight, at the exact height the "
        "length needs within the height limit."
    )
    assert "list" not in lines[0]
    assert lines[1].startswith(
        "  The smallest comb adds 24.8298 um, replaces 50 um of straight and needs a strip "
        "21.032 um deep; the height limit is 80 um. Points are (x, y) in um"
    )
    # what the tool lets a user change: the placement, the order, the size, the declaration
    assert lines[-1] == (
        "  What can be changed: the placement of the components a named net connects, so "
        "that there is more distance beside the named straight; the order of the nets in "
        "the circuit, which decides whose meander is planned first; a larger chip or pitch "
        "where a component or a kept-free area holds the strip; or, where that is "
        "acceptable, declaring the group unmatched (--path-length-declared-unmatched-groups)."
    )
    text = "\n".join(lines)
    # the figure is one comb as it was measured, not a verdict on the room
    assert "no room" not in text
    # nothing that the router does itself, and never the height limit as advice
    assert "holder" not in text and "longer straight" not in text
    assert "raise" not in text and "--path-length-meander-height-um" not in text


def test_what_holds_a_strip_and_is_no_net_is_named_in_words_a_user_has() -> None:
    room = _room(
        _net(
            OWN,
            _strip("left", free_um=0.0, free_holders=("fixed obstacle", "beside")),
            _strip("right", free_um=3.0, free_holders=("planned meander", "grid edge")),
        )
    )

    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN, _direct(OWN))), GROUPS)

    assert lines[5].endswith("; held by a meander planned before, the edge of the routing area")
    assert lines[6].endswith("; held by a component or a kept-free area, net beside")
    assert "fixed obstacle" not in "\n".join(lines)


def test_every_holder_the_room_report_can_name_has_its_words() -> None:
    """The names are written once, where the report gets them; a kind the
    kernel gains there needs its words here, or it would read as a net."""
    assert set(matching_failure._HOLDER_WORDS) == set(meander_room.HOLDER_NAME_OF_KIND.values())
    assert meander_room.HOLDER_NAME_OF_KIND["height_limit"] == meander_room.HEIGHT_LIMIT_HOLDER


def test_the_height_limit_as_the_bound_says_what_was_read_and_promises_nothing() -> None:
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
    # the strip with the longer comb comes first; what was read without the
    # limit is a height and a length, not a setting that would place the comb
    assert lines[5] == (
        "          straight (1179.507, 147) to (1299.507, 147), right side: one comb adds at "
        "least 571.319 um (7 U-turns of 80 um); its bound is the height limit of 80 um; "
        "without the limit one comb here would be 121.941 um high and add 906.847 um"
    )
    # a comb that a net keeps shallow names the net, and says nothing of the limit
    assert lines[6] == (
        "          straight (1179.507, 147) to (1299.507, 147), left side: one comb adds at "
        "least 409.709 um (5 U-turns of 56.12 um); held by net beside"
    )
    assert "raise" not in "\n".join(lines)


def test_a_comb_without_the_limit_that_is_no_higher_than_the_limit_is_not_mentioned() -> None:
    comb = MeanderRoomComb(extra_um=43947.7, amplitude_um=167.816, u_turns=275)
    room = _room(
        _net(
            OWN,
            _strip(
                "right",
                free_um=187.8,
                free_holders=(),
                comb=comb,
                comb_holders=("height limit",),
                deep=comb,
            ),
        ),
        height_um=167.816,
    )
    report = _report(room, _failed(OWN, _direct(OWN, 90000.0), need_um=90000.0))

    lines = room_lines_of_failed_requirements(report, GROUPS)

    assert lines[5].endswith(
        "(275 U-turns of 167.816 um); its bound is the height limit of 167.816 um"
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
        "left side: 90 um deep is free, the smallest comb needs 21.032 um; no comb was "
        "accepted within the height limit of 12 um; without the limit one comb here would be "
        "21 um high and add 300.5 um"
    )


def test_a_way_whose_nets_all_read_enough_says_so_and_why_the_plan_can_fail() -> None:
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

    assert lines[4] == "        own, asked for 9649.92 um: one comb adds at least 19710.5 um"
    # the limit is the bound and no comb was read without it: nothing more is said of it
    assert lines[5].endswith("(275 U-turns of 80 um); its bound is the height limit of 80 um")
    assert lines[6] == (
        "        this way: the net reads at least what was asked in one comb, and the plan "
        "failed all the same: a meander planned earlier in the run can hold the room that was "
        "read, or the length asked can need a comb of another height than the strip takes"
    )


def test_the_way_that_comes_closest_stands_first_whatever_the_planner_tried_first() -> None:
    """Design note 0011, section 1.2, at pitch 700: six ways, and the one in
    which both nets read enough was the planner's fourth."""
    other = edge_key("other", "src4,o1", "src1,i0")
    room = _room(
        _with_room(OWN, 571.319),
        _net(UPSTREAM, longest_um=32.493),
        _with_room(SHORT, 19710.5),
        _with_room(other, 14643.9),
    )
    entry = _failed(
        OWN,
        _upstream(UPSTREAM, asked_um=9649.92),
        _upstream(SHORT, UPSTREAM, asked_um=9649.92),
        _direct(OWN, 9649.92),
        MeanderCandidateRequest(
            "common_mode_upstream_bundle", (SHORT, other), (9649.92, 10039.83), 9649.92
        ),
        need_um=9649.92,
    )

    lines = room_lines_of_failed_requirements(_report(room, entry), GROUPS)

    assert lines[2] == (
        "  - group gate0 needs 9649.92 um more on own; the planner tried 4 ways, the "
        f"{MAX_WAYS_PER_REQUIREMENT} that come closest in one comb follow:"
    )
    ways = [line for line in lines if line.startswith(("      on ", "        this way: "))]
    assert ways == [
        "      on 2 nets upstream that must each take it:",
        (
            "        this way: every net reads at least what was asked in one comb, and the "
            "plan failed all the same: a meander planned earlier in the run can hold the room "
            "that was read, or the length asked can need a comb of another height than the "
            "strip takes"
        ),
        # then the way that lacks least: the net itself reads 571 um of 9650 um
        "      on the net itself:",
        "        this way: in one comb own reads less than was asked",
        # of the two ways that lack all on one net, the planner's first
        "      on a net upstream:",
        "        this way: in one comb upstream reads less than was asked",
    ]
    assert lines[4] == "        short, asked for 9649.92 um: one comb adds at least 19710.5 um"
    assert lines[6] == (
        "        other, asked for 10039.8 um in all (9649.92 um of it for this requirement): "
        "one comb adds at least 14643.9 um"
    )


def test_an_upstream_candidate_is_a_way_of_its_own_with_what_was_asked_of_each_net() -> None:
    unread = edge_key("unread", "src3,o1", "src2,i0")
    room = _room(
        _net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))),
        _net(UPSTREAM, longest_um=32.493),
        _net(SHORT, _strip("left", free_um=0.0, free_holders=("fixed obstacle",))),
    )
    entry = _failed(
        OWN,
        _upstream(UPSTREAM),
        MeanderCandidateRequest(
            "common_mode_upstream_bundle", (SHORT, unread), (188.67, 149.92), 149.92
        ),
        _direct(OWN),
    )

    lines = room_lines_of_failed_requirements(_report(room, entry), GROUPS)

    # no way reads anything: the net itself first, then the planner's order
    assert lines[2:-1] == [
        "  - group gate0 needs 149.92 um more on own; the planner tried 3 ways:",
        "      on the net itself:",
        "        own, asked for 149.92 um: no comb was accepted beside any of its straights",
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 17.527 um deep "
            "is free, the smallest comb needs 21.032 um; held by net partner"
        ),
        "        this way: in one comb own reads less than was asked",
        "      on a net upstream:",
        (
            "        upstream, asked for 149.92 um: no straight is long enough for a comb (its "
            "longest is 32.493 um, the smallest comb replaces 50 um)"
        ),
        "        this way: in one comb upstream reads less than was asked",
        "      on 2 nets upstream that must each take it:",
        (
            "        short, asked for 188.67 um in all (149.92 um of it for this "
            "requirement): no comb was accepted beside any of its straights"
        ),
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 0 um deep is "
            "free, the smallest comb needs 21.032 um; held by a component or a kept-free area"
        ),
        "        unread, asked for 149.92 um: the room report has no entry for it",
        (
            "        this way: in one comb short reads less than was asked; the room of unread "
            "was not read"
        ),
    ]


def test_a_candidate_that_is_asked_less_than_the_requirement_misses_says_what_it_was_asked() -> (
    None
):
    """A candidate can be asked less than the requirement misses (an edge it
    reaches already carries a part): the share of the requirement is what the
    planner recorded, not the need."""
    room = _room(_with_room(UPSTREAM, 20.0), _with_room(SHORT, 20.0))
    entry = _failed(
        OWN,
        MeanderCandidateRequest("transparent_serial_upstream", (UPSTREAM,), (100.0,), 100.0),
        MeanderCandidateRequest("transparent_serial_upstream", (SHORT,), (138.75,), 100.0),
    )

    lines = room_lines_of_failed_requirements(_report(room, entry), GROUPS)

    assert lines[2].startswith("  - group gate0 needs 149.92 um more on own; ")
    assert lines[4] == "        upstream, asked for 100 um: one comb adds at least 20 um"
    assert lines[8] == (
        "        short, asked for 138.75 um in all (100 um of it for this requirement): one "
        "comb adds at least 20 um"
    )


def test_a_way_that_an_earlier_requirement_described_is_named_and_not_repeated() -> None:
    second = edge_key("second", "src0,o2", "gate0,i1")
    room = _room(
        _net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))),
        _net(second, _strip("left", free_um=17.527, free_holders=("own",))),
        _with_room(UPSTREAM, 500.0),
        _net(SHORT, longest_um=32.493),
    )
    shared = (_upstream(UPSTREAM, SHORT), _upstream(UPSTREAM))
    report = _report(
        room, _failed(OWN, *shared, _direct(OWN)), _failed(second, *shared, _direct(second))
    )

    lines = room_lines_of_failed_requirements(report, {"own": "gate0", "second": "gate0"})

    start = lines.index("  - group gate0 needs 149.92 um more on second; the planner tried 3 ways:")
    assert lines[start + 1 : -1] == [
        (
            "      on a net upstream (upstream): the same way as for own above; the net reads "
            "at least what was asked in one comb, and the plan failed all the same: a meander "
            "planned earlier in the run can hold the room that was read, or the length asked "
            "can need a comb of another height than the strip takes"
        ),
        "      on the net itself:",
        "        second, asked for 149.92 um: no comb was accepted beside any of its straights",
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 17.527 um deep "
            "is free, the smallest comb needs 21.032 um; held by net own"
        ),
        "        this way: in one comb second reads less than was asked",
        (
            "      on 2 nets upstream that must each take it (upstream, short): the same way "
            "as for own above; in one comb short reads less than was asked"
        ),
    ]
    # the first requirement describes each of the shared ways once
    assert sum(line == "      on a net upstream:" for line in lines) == 1


def test_a_way_the_final_pass_did_not_place_is_not_called_the_one_way_that_was_tried() -> None:
    room = _room(_with_room(UPSTREAM, 500.0))
    entry = _failed(
        OWN,
        MeanderCandidateRequest(
            "transparent_serial_upstream", (UPSTREAM,), (188.67,), 149.92, final_pass=True
        ),
    )

    lines = room_lines_of_failed_requirements(_report(room, entry), GROUPS)

    assert lines[2] == (
        "  - group gate0 needs 149.92 um more on own; the planner had chosen a way for it, "
        "and its final pass, which plans the whole length of each net at once, did not place it:"
    )
    assert "tried 1 way" not in "\n".join(lines)
    assert lines[4].startswith(
        "        upstream, asked for 188.67 um in all (149.92 um of it for this requirement): "
    )


def test_more_requirements_ways_and_strips_than_are_printed_are_counted() -> None:
    strip = _strip("left", free_um=17.527, free_holders=("partner",))
    room = _room(
        _net(OWN, *([strip] * (MAX_STRIPS_PER_NET + 2))),
        _net(UPSTREAM, longest_um=32.493),
        _net(SHORT, longest_um=32.493),
    )
    ways = (
        _direct(OWN),
        *(_upstream(UPSTREAM, asked_um=150.0 + index) for index in range(MAX_WAYS_PER_REQUIREMENT)),
    )
    entries = [
        _failed(OWN, *ways, _upstream(SHORT, asked_um=200.0 + index))
        for index in range(MAX_REQUIREMENTS_IN_MESSAGE + 2)
    ]

    lines = room_lines_of_failed_requirements(_report(room, *entries), GROUPS)

    heads = [line for line in lines if line.startswith("  - group gate0 needs")]
    assert len(heads) == MAX_REQUIREMENTS_IN_MESSAGE
    assert all(
        head.endswith(
            f"the planner tried {len(ways) + 1} ways, the {MAX_WAYS_PER_REQUIREMENT} that come "
            "closest in one comb follow:"
        )
        for head in heads
    )
    assert lines[-2] == "  - ... 2 more requirement(s) without a plan"
    # the strips of a net are described once, and so is each way
    assert lines.count("          ... 2 more strip(s) of this net") == 1
    assert sum(line == "      on the net itself:" for line in lines) == 1
    assert sum(
        line.startswith("      on the net itself (own): the same way") for line in lines
    ) == (MAX_REQUIREMENTS_IN_MESSAGE - 1)
    assert sum(line.startswith("      on a net upstream") for line in lines) == (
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
    assert "upstream" not in "\n".join(
        room_lines_of_failed_requirements(
            _report(room, _failed(OWN, _direct(OWN)), declared), GROUPS
        )
    )


def test_a_requirement_without_a_recorded_way_is_not_given_one() -> None:
    """The planner records what its call held. Where it recorded nothing (the
    net has no routed record, or the report was not made by the planner),
    the net is described and no way is presented as tried."""
    room = _room(_net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))))

    lines = room_lines_of_failed_requirements(_report(room, _failed(OWN)), GROUPS)

    assert lines[2:-1] == [
        (
            "  - group gate0 needs 149.92 um more on own; no way the planner tried is "
            "recorded for it. Read on the net itself:"
        ),
        "        own: no comb was accepted beside any of its straights",
        (
            "          straight (1179.507, 147) to (1299.507, 147), left side: 17.527 um deep "
            "is free, the smallest comb needs 21.032 um; held by net partner"
        ),
    ]
    text = "\n".join(lines[2:-1])
    assert "tried 1 way" not in text and "this way" not in text and "asked" not in text
    # a net the room report does not hold says so
    other = edge_key("other", "src4,o1", "gate0,i2")
    lines = room_lines_of_failed_requirements(_report(room, _failed(other)), {"other": "gate0"})
    assert lines[3] == "        other: the room report has no entry for it"


def test_the_split_over_the_straights_of_the_net_is_one_way_with_the_net_as_one_meander() -> None:
    """The planner asks for the length as one meander on the net and, after
    the candidates, split over several of its straights: one net, one way."""
    room = _room(
        _net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))),
        _net(UPSTREAM, longest_um=32.493),
    )
    split = MeanderCandidateRequest(SPLIT_OVER_RUNS, (OWN,), (149.92,), 149.92)

    lines = room_lines_of_failed_requirements(
        _report(room, _failed(OWN, _direct(OWN), _upstream(UPSTREAM), split)), GROUPS
    )

    assert lines[2] == "  - group gate0 needs 149.92 um more on own; the planner tried 2 ways:"
    assert [line for line in lines if line.startswith("      on ")] == [
        "      on the net itself, as one meander or split over several of its straights:",
        "      on a net upstream:",
    ]
    # the split alone, for a requirement whose net is no candidate of its own
    lines = room_lines_of_failed_requirements(
        _report(room, _failed(OWN, _upstream(UPSTREAM), split)), GROUPS
    )
    assert [line for line in lines if line.startswith("      on ")] == [
        "      on the net itself, split over several of its straights:",
        "      on a net upstream:",
    ]


def test_the_candidates_of_a_requirement_stay_out_of_the_meta_info() -> None:
    """A run that passes with a group declared unmatched has such a requirement
    in its report; its GDS meta info is what it was before the candidates
    were recorded."""
    failed = _failed(OWN, _direct(OWN), _upstream(UPSTREAM))
    without = _failed(OWN)
    planned = MeanderEdgeReport(edge=UPSTREAM, requested_extra_length_um=30.0, status="planned")

    assert "candidate_requests" not in failed.to_info_dict()
    assert failed.to_info_dict() == without.to_info_dict()
    assert (
        _report(None, failed, planned).to_info_dict()
        == _report(None, without, planned).to_info_dict()
    )
    # the report of a failed matching writes them by this form
    assert failed.candidate_requests[1].to_info_dict() == {
        "reason": "transparent_serial_upstream",
        "edges": [edge_key_info(UPSTREAM)],
        "requested_total_um": [149.92],
        "requested_for_requirement_um": 149.92,
        "final_pass": False,
    }


def test_the_error_carries_what_the_matching_found_and_ends_with_what_the_run_adds() -> None:
    report = _report(None, _failed(OWN, _direct(OWN)))
    error = MatchingFailedError(
        "Path-length matching failed: x", analysis_info={"requirements": []}, meander_report=report
    )

    assert isinstance(error, RuntimeError)  # callers that catch the old error still do
    assert str(error) == "Path-length matching failed: x"
    assert error.meander_report is report and error.analysis_info == {"requirements": []}

    error.layout_note = "No layout was written by this run."
    error.report_file = Path("build/verification/x_failed_matching.json")

    assert str(error) == (
        "Path-length matching failed: x\n"
        "  No layout was written by this run.\n"
        "  The report of this matching, with the whole room report as the entry `room` of "
        "`meander_insertion_report`: build/verification/x_failed_matching.json"
    )


def test_the_groups_of_the_failed_nets_are_read_from_the_acceptance() -> None:
    acceptance: AcceptanceInfo = {
        "failed_groups": [
            {"node_name": "gate0", "failures": [{"edge": edge_key_info(OWN)}]},
            {"node_name": "declared", "failures": [{"edge": edge_key_info(UPSTREAM)}]},
        ],
        "realized_failed_groups": [{"node_name": "gate0"}, {"node_name": "output_arrivals"}],
    }

    # every group over a tolerance once, a residual or a realized spread
    assert failed_group_names(acceptance) == ["gate0", "declared", "output_arrivals"]
    assert failed_group_names({}) == []
    # a group without a name is a failed group all the same
    assert failed_group_names({"failed_groups": [{}], "realized_failed_groups": [{}]}) == [""]
    # a group that is declared unmatched does not put its nets into the message
    assert group_by_failed_net(acceptance, frozenset({"gate0"})) == GROUPS
    assert group_by_failed_net(acceptance, frozenset({"gate0", "declared"})) == {
        "own": "gate0",
        "upstream": "declared",
    }


def _acceptance_of_own(
    reason: str = "no legal candidate (strip_grid_rect=Some(..))",
) -> AcceptanceInfo:
    return {
        "failed_groups": [
            {
                "node_name": "gate0",
                "failures": [{"edge": edge_key_info(OWN), "meander_reason": reason}],
            },
            {
                "node_name": "declared",
                "failures": [{"edge": edge_key_info(UPSTREAM), "meander_reason": "other"}],
            },
        ],
    }


def test_the_text_opens_with_what_a_user_reads_and_ends_with_the_reason_of_the_planner() -> None:
    room = _room(_net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))))
    report = _report(room, _failed(OWN, _direct(OWN)))
    fallbacks.reset()

    lines = failed_matching_text(
        "Path-length matching failed: x", ["gate0"], report, _acceptance_of_own()
    ).splitlines()

    # the first way: no second one is taken
    assert fallbacks.taken() == {}

    assert lines[:3] == [
        "Path-length matching failed: x",
        "  Undeclared group(s): gate0.",
        lines[2],
    ]
    assert lines[2].startswith("  What the room report measured")
    advice = next(index for index, line in enumerate(lines) if "What can be changed" in line)
    # the kernel's own text stands behind what a user can read and change
    assert lines[advice + 1 :] == [
        (
            "  The planner's own reason per requirement, as the kernel gives it (the report "
            "has it for every requirement):"
        ),
        "  - own: no legal candidate (strip_grid_rect=Some(..))",
    ]
    assert all("strip_grid_rect" not in line for line in lines[: advice + 1])


def test_the_reasons_of_the_planner_are_those_of_the_undeclared_groups_and_are_counted() -> None:
    acceptance = _acceptance_of_own()
    acceptance["failed_groups"][0]["failures"] = [
        {"edge": edge_key_info(OWN), "meander_reason": f"reason {index}"}
        for index in range(MAX_REQUIREMENTS_IN_MESSAGE + 2)
    ] + [{"edge": edge_key_info(SHORT)}]

    lines = reason_lines_of_failed_requirements(acceptance, frozenset({"gate0"}))

    assert lines[1:] == [
        *(f"  - own: reason {index}" for index in range(MAX_REQUIREMENTS_IN_MESSAGE)),
        "  - ... 2 more",
    ]
    assert reason_lines_of_failed_requirements(acceptance, frozenset({"none"})) == []
    assert reason_lines_of_failed_requirements({}, frozenset({"gate0"})) == []


def test_an_error_in_the_wording_of_the_room_does_not_take_the_place_of_the_failure(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """A candidate with another number of nets than of asked lengths cannot be
    put into words; the text of the failure is there all the same."""
    room = _room(_net(OWN, _strip("left", free_um=17.527, free_holders=("partner",))))
    broken = MeanderCandidateRequest("direct_edge", (OWN, UPSTREAM), (149.92,), 149.92)
    report = _report(room, _failed(OWN, broken))
    with pytest.raises(ValueError, match="zip"):
        room_lines_of_failed_requirements(report, GROUPS)
    caplog.set_level(logging.WARNING)
    fallbacks.reset()

    text = failed_matching_text(
        "Path-length matching failed: x", ["gate0"], report, _acceptance_of_own()
    )

    assert text.splitlines() == [
        "Path-length matching failed: x",
        "  Undeclared group(s): gate0.",
        (
            "  (What the room report measured could not be put into words; the warning in "
            "the log has the error.)"
        ),
    ]
    (warning,) = caplog.records
    assert warning.levelno == logging.WARNING
    assert warning.exc_info is not None and isinstance(warning.exc_info[1], ValueError)
    # the line in place of the room is a second way, and it is counted by its name
    assert fallbacks.taken() == {"plm.failure_room_not_worded": 1}
    fallbacks.reset()

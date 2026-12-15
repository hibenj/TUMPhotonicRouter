"""The room report of the path-length matching: what the kernel reads beside
a routed net and how the report books it."""

from __future__ import annotations

import copy

import pytest
from photonic_router.plm.meander_planning import MeanderPlanningSpace
from photonic_router.plm.meander_room import KernelRoom, room_report_from_kernel
from photonic_router.plm.path_length_graph import MissingLengthRequirement
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    SPLIT_OVER_RUNS,
    MeanderCandidateRequest,
    MeanderEdgeReport,
    MeanderInsertionConfig,
    MeanderInsertionReport,
    MeanderNetRoom,
    MeanderRoomComb,
    MeanderRoomReport,
    MeanderStripRoom,
    RoutedNetRecord,
)
from photonic_router.routing.api import analyze_meander_insertion_for_requirements

from tests.fixtures.path_length import edge_key, meander_report, real_centerline, real_route_obj

#: the database unit of the layouts the router writes, in um
DBU_UM = 0.001
#: the limit on the amplitude the planner works under in these tests, in um
HEIGHT_UM = 20.0
#: what a strip is deeper than its comb, in um (`GRID_CLOSING_ROOM_UM` of the kernel)
CLOSING_UM = 0.032

OWN = edge_key("own", "src0,o1", "gate0,i0")
BESIDE = edge_key("beside", "src1,o1", "gate1,i0")
BELOW = edge_key("below", "src2,o1", "gate2,i0")


def _record(edge: RoutedEdgeKey, y: int) -> RoutedNetRecord:
    """A net routed by the real router along the row ``y``, 100 um long."""
    route_obj = real_route_obj(20, y, 120, y)
    return RoutedNetRecord(
        net_name=edge.net_name,
        source=edge.source,
        target=edge.target,
        route_obj=route_obj,
        corrected_centerline_um=real_centerline(route_obj),
        total_length_um=100.0,
    )


def _matched(
    records: list[RoutedNetRecord], missing_um: float
) -> tuple[list[RoutedNetRecord], MeanderInsertionReport]:
    """The matching of the net ``OWN`` that misses ``missing_um``, by the real planner."""
    return analyze_meander_insertion_for_requirements(
        records,
        [MissingLengthRequirement(edge_key=OWN, missing_length_um=missing_um)],
        config=MeanderInsertionConfig(
            min_candidate_straight_length_um=5.0,
            max_meander_height_um=HEIGHT_UM,
            auto_meander_endpoint_inset_um=0.0,
        ),
        space=MeanderPlanningSpace(
            realization_grid_spec=(200, 200, 1.0, 0.0, 0.0),
            allow_45_degree_turns=True,
            bend_radius_cells=4,
            dbu_um=DBU_UM,
            route_occupancy_radius_cells=2,
        ),
    )


def _room_of_own(report: MeanderInsertionReport) -> MeanderNetRoom:
    assert report.room is not None
    room = report.room.of(OWN)
    assert room is not None
    return room


def _strip(room: MeanderNetRoom, side: str) -> MeanderStripRoom:
    return next(strip for strip in room.strips if strip.side == side)


def test_the_report_holds_the_room_of_the_net_and_names_the_net_beside_it() -> None:
    # the net beside runs 18 um to the left; its keep-out of 2 cells leaves 15.5 um
    _, report = _matched([_record(OWN, 60), _record(BESIDE, 78)], 5000.0)

    assert report.results[0].status == "no_candidate"
    # the requirement without a plan keeps what the planner was asked: the
    # length as one meander on the net, then split over its runs
    assert report.results[0].candidate_requests == (
        MeanderCandidateRequest(
            reason="direct_edge",
            edges=(OWN,),
            requested_total_um=(5000.0,),
            requested_for_requirement_um=5000.0,
        ),
        MeanderCandidateRequest(
            reason=SPLIT_OVER_RUNS,
            edges=(OWN,),
            requested_total_um=(5000.0,),
            requested_for_requirement_um=5000.0,
        ),
    )
    assert report.room is not None and report.room.of(BESIDE) is None
    room = _room_of_own(report)
    assert room.longest_straight_um == pytest.approx(100.0)
    left, right = _strip(room, "left"), _strip(room, "right")
    # the strip is located by its straight
    assert (left.run_start_um, left.run_end_um) == ((20.5, 60.5), (120.5, 60.5))
    assert left.run_length_um == pytest.approx(100.0)
    # the net beside ends the free depth and keeps the comb shallow
    assert left.free_depth_um == pytest.approx(15.5)
    assert left.free_depth_holders == ("beside",)
    assert left.comb is not None and right.comb is not None
    assert left.comb.amplitude_um == pytest.approx(15.5 - CLOSING_UM, abs=1e-6)
    assert left.comb_holders == ("beside",)
    # on the other side the comb reaches the limit: no net is named for it
    assert right.free_depth_holders == ("grid edge",)
    assert right.comb.amplitude_um == pytest.approx(HEIGHT_UM)
    assert right.comb_holders == ("height limit",)
    assert right.comb.extra_um > left.comb.extra_um > 0.0
    assert room.one_comb_extra_um == right.comb.extra_um
    deep = right.comb_without_height_limit
    assert deep is not None and deep.amplitude_um > HEIGHT_UM
    assert room.one_comb_extra_without_height_limit_um == deep.extra_um > right.comb.extra_um


def test_the_planner_places_the_reported_comb_when_it_lies_at_the_height_limit() -> None:
    # the comb of the report is 20 um deep, and 20 um is the first depth of
    # the planner's list: the search finds it
    records = [_record(OWN, 60), _record(BESIDE, 78)]
    _, report = _matched(records, 5000.0)
    room = _room_of_own(report)
    comb = _strip(room, "right").comb
    assert comb is not None and comb.amplitude_um == pytest.approx(HEIGHT_UM)

    _, fits = _matched(records, room.one_comb_extra_um)
    _, too_long = _matched(records, room.one_comb_extra_um + 0.01)

    assert fits.results[0].status == "planned"
    assert fits.total_inserted_extra_length_um == pytest.approx(room.one_comb_extra_um)
    assert too_long.results[0].status == "no_candidate"
    assert too_long.room == report.room


def test_the_planners_depth_list_misses_a_reported_comb_below_the_height_limit() -> None:
    """The gap slice R2 of design note 0011 closes; this test changes with it.

    A net 16 um away on either side leaves 13.5 um: the report's comb is
    13.468 um deep, and the kernel's acceptance step takes it. The
    planner's search tries the depths 20, 16, 12, ... um. At 20 and 16 um
    it forms the comb of fewest U-turns for the length, which is deeper
    than 13.468 um and does not fit; at 12 um and below the length needs
    more U-turns than the straight takes. So the report says one comb adds
    this length, and today's planner answers that there is no candidate.
    """
    records = [_record(OWN, 60), _record(BESIDE, 76), _record(BELOW, 44)]
    _, report = _matched(records, 5000.0)
    room = _room_of_own(report)
    for strip, holder in ((_strip(room, "left"), "beside"), (_strip(room, "right"), "below")):
        assert strip.free_depth_um == pytest.approx(13.5)
        assert strip.comb is not None
        assert strip.comb.amplitude_um == pytest.approx(13.5 - CLOSING_UM, abs=1e-6)
        assert strip.comb_holders == (holder,)
    assert room.one_comb_extra_um > 0.0

    _, asked_for_it = _matched(records, room.one_comb_extra_um)

    assert asked_for_it.results[0].status == "no_candidate"


def _kernel_room() -> KernelRoom:
    """The kernel's answer for one net: a strip held by route 1, one at the height limit."""
    return {
        "narrowest_comb_um": 50.0,
        "shallowest_comb_depth_um": 21.032,
        "smallest_comb_extra_um": 24.8298,
        "nets": [
            {
                "geometry_index": 4,
                "longest_run_um": 120.0,
                "one_comb_extra_um": 142.83,
                "one_comb_extra_without_height_limit_um": 300.5,
                "strips": [
                    {
                        "run_start_um": (10.0, 5.0),
                        "run_end_um": (130.0, 5.0),
                        "run_length_um": 120.0,
                        "side": "left",
                        "free_depth_um": 17.527,
                        "free_depth_holders": [("route", 1), ("fixed_obstacle", None)],
                        "comb": None,
                        "comb_holders": [],
                        "comb_without_height_limit": None,
                    },
                    {
                        "run_start_um": (10.0, 5.0),
                        "run_end_um": (130.0, 5.0),
                        "run_length_um": 120.0,
                        "side": "right",
                        "free_depth_um": 90.0,
                        "free_depth_holders": [("reserved_comb", None), ("grid_edge", None)],
                        "comb": {"extra_um": 142.83, "amplitude_um": 80.0, "u_turns": 1},
                        "comb_holders": [("height_limit", None)],
                        "comb_without_height_limit": {
                            "extra_um": 300.5,
                            "amplitude_um": 89.9,
                            "u_turns": 3,
                        },
                    },
                ],
            }
        ],
    }


def _booked(raw: KernelRoom | None = None) -> MeanderRoomReport:
    return room_report_from_kernel(
        _kernel_room() if raw is None else raw,
        edges=[OWN],
        geometry_indices=[4],
        edge_by_route_index={1: BESIDE},
        max_meander_height_um=80.0,
    )


def test_the_kernels_answer_is_booked_by_net_with_its_holders_named() -> None:
    room = _booked()

    net = room.of(OWN)
    assert net is not None
    assert (net.one_comb_extra_um, net.one_comb_extra_without_height_limit_um) == (142.83, 300.5)
    left, right = net.strips
    assert (left.run_start_um, left.run_end_um, left.side) == ((10.0, 5.0), (130.0, 5.0), "left")
    assert left.free_depth_holders == ("beside", "fixed obstacle")
    assert (left.comb, left.comb_holders, left.comb_without_height_limit) == (None, (), None)
    assert right.free_depth_holders == ("planned meander", "grid edge")
    assert right.comb == MeanderRoomComb(extra_um=142.83, amplitude_um=80.0, u_turns=1)
    assert right.comb_holders == ("height limit",)
    assert right.comb_without_height_limit == MeanderRoomComb(
        extra_um=300.5, amplitude_um=89.9, u_turns=3
    )
    info = room.to_info_dict()
    assert info["max_meander_height_um"] == 80.0
    assert info["nets"][0]["edge"]["net_name"] == "own"
    assert info["nets"][0]["one_comb_extra_without_height_limit_um"] == 300.5
    written_left, written_right = info["nets"][0]["strips"]
    assert written_left["run_start_um"] == [10.0, 5.0]
    assert written_left["free_depth_holders"] == ["beside", "fixed obstacle"]
    assert written_left["comb"] is None
    assert written_right["comb"] == {"extra_um": 142.83, "amplitude_um": 80.0, "u_turns": 1}
    assert written_right["comb_holders"] == ["height limit"]
    assert written_right["comb_without_height_limit"] == {
        "extra_um": 300.5,
        "amplitude_um": 89.9,
        "u_turns": 3,
    }


def test_an_answer_that_is_not_that_of_the_request_is_refused() -> None:
    with pytest.raises(ValueError, match="the room of 1 geometries; 2 were asked for 2 net"):
        room_report_from_kernel(
            _kernel_room(),
            edges=[OWN, BESIDE],
            geometry_indices=[4, 5],
            edge_by_route_index={},
            max_meander_height_um=80.0,
        )
    with pytest.raises(ValueError, match=r"the room of geometry 4 where geometry 3 \(own\)"):
        room_report_from_kernel(
            _kernel_room(),
            edges=[OWN],
            geometry_indices=[3],
            edge_by_route_index={1: BESIDE},
            max_meander_height_um=80.0,
        )


@pytest.mark.parametrize(
    ("holder", "message"),
    [
        (("wall", None), "a holder of the unknown kind 'wall'"),
        (("route", None), "names route None as a holder, which is no registered route"),
        (("route", 7), "names route 7 as a holder, which is no registered route"),
    ],
)
def test_a_holder_the_report_cannot_name_is_refused(
    holder: tuple[str, int | None], message: str
) -> None:
    for field in ("free_depth_holders", "comb_holders"):
        raw = copy.deepcopy(_kernel_room())
        raw["nets"][0]["strips"][1][field] = [holder]  # type: ignore[literal-required]
        with pytest.raises(ValueError, match=message):
            _booked(raw)


def test_the_report_writes_the_room_to_the_meta_info() -> None:
    report = meander_report(
        [MeanderEdgeReport(edge=OWN, requested_extra_length_um=30.0, status="planned")]
    )
    assert "room" not in report.to_info_dict()
    report.room = _booked()

    assert report.to_info_dict()["room"] == report.room.to_info_dict()

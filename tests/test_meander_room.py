"""The room report of the path-length matching: what the kernel reads beside
a routed net and how the report books it."""

from __future__ import annotations

import pytest
from photonic_router.plm.meander_planning import MeanderPlanningSpace
from photonic_router.plm.meander_room import KernelRoom, room_report_from_kernel
from photonic_router.plm.path_length_graph import MissingLengthRequirement
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderEdgeReport,
    MeanderInsertionConfig,
    MeanderInsertionReport,
    MeanderNetRoom,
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

OWN = edge_key("own", "src0,o1", "gate0,i0")
BESIDE = edge_key("beside", "src1,o1", "gate1,i0")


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


def _strip(room: MeanderNetRoom, side: str) -> MeanderStripRoom:
    return next(strip for strip in room.strips if strip.side == side)


def test_the_report_holds_the_room_of_the_net_and_names_the_net_beside_it() -> None:
    # the net beside runs 18 um to the left; its keep-out of 2 cells leaves 15.5 um
    _, report = _matched([_record(OWN, 60), _record(BESIDE, 78)], 5000.0)

    assert report.results[0].status == "no_candidate"
    assert report.room is not None
    room = report.room.of(OWN)
    assert room is not None and report.room.of(BESIDE) is None
    assert room.longest_straight_um == pytest.approx(100.0)
    left, right = _strip(room, "left"), _strip(room, "right")
    assert left.holders == ("beside",)
    assert left.free_depth_um == pytest.approx(15.5)
    assert left.amplitude_um == pytest.approx(15.5 - 0.032, abs=1e-6)
    assert right.holders == ("grid edge",)
    assert right.amplitude_um == HEIGHT_UM
    assert right.placeable_extra_um > left.placeable_extra_um > 0.0
    assert room.placeable_extra_um == right.placeable_extra_um
    assert right.placeable_extra_without_height_limit_um > right.placeable_extra_um


def test_the_planner_places_what_the_report_says_fits_and_not_more() -> None:
    records = [_record(OWN, 60), _record(BESIDE, 78)]
    _, report = _matched(records, 5000.0)
    assert report.room is not None
    room = report.room.of(OWN)
    assert room is not None

    _, fits = _matched(records, room.placeable_extra_um)
    _, too_long = _matched(records, room.placeable_extra_um + 0.01)

    assert fits.results[0].status == "planned"
    assert fits.total_inserted_extra_length_um == pytest.approx(room.placeable_extra_um)
    assert too_long.results[0].status == "no_candidate"
    assert too_long.room == report.room


def _kernel_room() -> KernelRoom:
    """The kernel's answer for one net: a strip held by route 1, one held by an obstacle."""
    return {
        "narrowest_comb_um": 50.0,
        "shallowest_comb_depth_um": 21.032,
        "smallest_comb_extra_um": 24.8298,
        "nets": [
            {
                "geometry_index": 0,
                "longest_run_um": 120.0,
                "placeable_extra_um": 142.83,
                "placeable_extra_without_height_limit_um": 300.5,
                "strips": [
                    {
                        "run_start_index": 3,
                        "run_length_um": 120.0,
                        "side": "left",
                        "free_depth_um": 17.527,
                        "comb": None,
                        "comb_without_height_limit": None,
                        "holders": [("route", 1), ("route", 7)],
                    },
                    {
                        "run_start_index": 3,
                        "run_length_um": 120.0,
                        "side": "right",
                        "free_depth_um": 90.0,
                        "comb": {"placeable_extra_um": 142.83, "amplitude_um": 80.0, "u_turns": 1},
                        "comb_without_height_limit": {
                            "placeable_extra_um": 300.5,
                            "amplitude_um": 89.9,
                            "u_turns": 3,
                        },
                        "holders": [("fixed_obstacle", None), ("grid_edge", None)],
                    },
                ],
            }
        ],
    }


def _booked() -> MeanderRoomReport:
    return room_report_from_kernel(
        _kernel_room(), edges=[OWN], edge_by_route_index={1: BESIDE}, max_meander_height_um=80.0
    )


def test_the_kernels_answer_is_booked_by_net_with_its_holders_named() -> None:
    room = _booked()

    net = room.of(OWN)
    assert net is not None
    assert (net.placeable_extra_um, net.placeable_extra_without_height_limit_um) == (142.83, 300.5)
    left, right = net.strips
    # a route the registration does not know keeps its index
    assert left.holders == ("beside", "route 7")
    assert (left.placeable_extra_um, left.u_turns, left.amplitude_um) == (0.0, 0, 0.0)
    assert right.holders == ("fixed obstacle", "grid edge")
    assert (right.u_turns, right.amplitude_um) == (1, 80.0)
    info = room.to_info_dict()
    assert info["max_meander_height_um"] == 80.0
    assert info["nets"][0]["edge"]["net_name"] == "own"
    assert info["nets"][0]["strips"][0]["holders"] == ["beside", "route 7"]
    assert info["nets"][0]["strips"][1]["placeable_extra_without_height_limit_um"] == 300.5


def test_the_kernels_answer_must_have_one_net_per_asked_net() -> None:
    with pytest.raises(ValueError, match="zip"):
        room_report_from_kernel(
            _kernel_room(), edges=[OWN, BESIDE], edge_by_route_index={}, max_meander_height_um=80.0
        )


def test_the_report_writes_the_room_to_the_meta_info() -> None:
    report = meander_report(
        [MeanderEdgeReport(edge=OWN, requested_extra_length_um=30.0, status="planned")]
    )
    assert "room" not in report.to_info_dict()
    report.room = _booked()

    assert report.to_info_dict()["room"] == report.room.to_info_dict()

"""What a net keeps closed at its ports for the shapes of others, and when a port is refused.

The hand-off opens cells in the blocked area of the obstacle map for a net:
the lane of each port, the cell its route starts in, the cells of an
endpoint bump. An opened cell passes any static blockage, so a cell the map
blocks for a shape of an instance that is neither end of the net is not
opened (issue 187). Which cells those are is the map's answer in every
mode. Whether a port is refused is not decided by cells: the piece of the
route that is certain at the port (one straight move from the port, on the
line of the port) is measured against the shapes, as the verifier measures
the realised route.

The layout of these tests, on a grid of 1 um: the source `a` has its port
at (10.5, 20.5) looking east, its own shape is the block x 5..9. The target
`b` is far away. The foreign instance is called `wall`. A route is 0.5 um
wide.
"""

from __future__ import annotations

import math
from collections import Counter
from types import SimpleNamespace

import gdsfactory as gf
import klayout.db as kdb
import pytest
import shapely
from gdsfactory.component import Component
from gdsfactory.gpdk import get_generic_pdk
from photonic_router import _rust
from photonic_router.benchmark_extractor import ExtractedBenchmark, extract_benchmark
from photonic_router.gds.instance_shapes import shapes_with_owners
from photonic_router.records.route_types import RouteJob
from photonic_router.routing import handoff
from photonic_router.routing.handoff import (
    BlockedPortError,
    fanout_stub_cells_left_open,
    states_and_openings,
)
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.route_jobs import FanoutAnchor
from photonic_router.routing.shape_owners import ShapeOwners, box_of_cells
from photonic_router.static_obstacle_builder import (
    GridSpec,
    StaticObstacleMapConfig,
    build_static_obstacle_map,
    build_static_obstacle_map_of_shapes,
    kernel_reads_rects,
    static_part,
    static_part_of_shapes,
)

from tests.fixtures.sessions import settings_for_test, state_for_test

pytestmark = pytest.mark.integration

get_generic_pdk().activate()

_WIDTH, _HEIGHT = 80, 40
_GRID = GridSpec(
    width=_WIDTH,
    height=_HEIGHT,
    grid_size_um=1.0,
    origin=(0.0, 0.0),
    die_bbox=(0.0, 0.0, float(_WIDTH), float(_HEIGHT)),
)
_ROW = 20
#: the cell the route of `a,o1` starts in, one cell in front of the port at x = 10.5
_SOURCE_CELL = (11, _ROW)
_TARGET_CELL = (68, _ROW)
#: the lane of the source port: twelve cells ahead of the port, three to each side
_LANE = {(x, y) for x in range(11, 23) for y in range(_ROW - 3, _ROW + 4)}
#: the cells of the lane straight ahead of the port
_AHEAD = {(x, _ROW) for x in range(11, 23)}
_OWN_SHAPE = (5, _ROW - 2, 9, _ROW + 2)
_WAVEGUIDE = (1, 0)
_HEATER = (47, 0)

Rect = tuple[int, int, int, int]
#: a shape of a test: its cells as a rectangle (both ends included) or its corners in um
Shape = Rect | tuple[tuple[float, float], ...]


def _corners_um(shape: Shape) -> list[tuple[float, float]]:
    if isinstance(shape[0], tuple):
        return [(float(x), float(y)) for x, y in shape]  # type: ignore[misc]
    x_min, y_min, x_max, y_max = shape  # type: ignore[misc]
    return [
        (float(x_min), float(y_min)),
        (float(x_max + 1), float(y_min)),
        (float(x_max + 1), float(y_max + 1)),
        (float(x_min), float(y_max + 1)),
    ]


def _layout(shapes: dict[Shape, str | None], heater_shapes: dict[Shape, str | None]) -> Component:
    """A layout with one instance per owner that holds its shapes; None draws in the top cell."""
    top = Component()
    cells: dict[str, Component] = {}
    for layer, group in ((_WAVEGUIDE, shapes), (_HEATER, heater_shapes)):
        for shape, owner in group.items():
            if owner is None:
                top.add_polygon(_corners_um(shape), layer=layer)
                continue
            if owner not in cells:
                cells[owner] = Component()
                top.add_ref(cells[owner]).name = owner
            cells[owner].add_polygon(_corners_um(shape), layer=layer)
    return top


def _owners(
    shapes: dict[Shape, str | None],
    *,
    clearance_um: float = 0.0,
    heater_shapes: dict[Shape, str | None] | None = None,
    **config_fields: object,
) -> tuple[ShapeOwners, StaticObstacleMapConfig]:
    """The map of `shapes` (shape -> owner) on the grid of 1 um, by its owners."""
    config = StaticObstacleMapConfig(
        **{
            "grid_size_um": 1.0,
            "clearance_um": clearance_um,
            "obstacle_mode": "bounding_boxes",
            "die_bbox": _GRID.die_bbox,
            "obstacle_layers": (_WAVEGUIDE, _HEATER),
            "materialize_bbox_cells": False,
            **config_fields,
        }
    )
    layout = _layout(shapes, heater_shapes or {})
    obstacle_map = build_static_obstacle_map(layout, config)
    assert obstacle_map.grid.origin == (0.0, 0.0)
    return ShapeOwners(obstacle_map, config, layout, _WAVEGUIDE), config


def _job(**fields: object) -> RouteJob:
    return RouteJob(
        **{
            "net_id": 1,
            "route_index": 1,
            "net_name": "n1",
            "inst1": "a",
            "port1": "o1",
            "inst2": "b",
            "port2": "o1",
            "source_port": SimpleNamespace(center=(10.5, _ROW + 0.5), orientation=0.0),
            "target_port": SimpleNamespace(center=(69.5, _ROW + 0.5), orientation=180.0),
            **fields,
        }
    )


def _state(shapes: dict[Shape, str | None], **more: object):
    owner_fields = {
        name: more.pop(name)
        for name in (
            "clearance_um",
            "heater_shapes",
            "obstacle_mode",
            "clearance_metric",
            "heater_clearance_um",
            "heater_obstacle_layers",
        )
        if name in more
    }
    shape_owners, config = _owners(shapes, **owner_fields)
    return state_for_test(
        **{
            "grid": _GRID,
            "rust_backend": _rust,
            "bend_radius_cells": 2,
            "primitive_cfg": _rust.PrimitiveLibraryConfig(grid_size_um=1.0, bend_radius_cells=2),
            "shape_owners": shape_owners,
            "resolved_obstacle_config": config,
            "access_cells_by_spec": {"a,o1": set(_LANE)},
            "access_candidate_cells_by_spec": {"a,o1": set(_LANE)},
            **more,
        }
    )


def _openings(
    shapes: dict[Shape, str | None], **more: object
) -> tuple[set[tuple[int, int]], set[tuple[int, int]]]:
    """The cells `n1` opens and may open, with `shapes` (shape -> owner) on the map."""
    openings = states_and_openings(settings_for_test(), _state(shapes, **more), _job())
    assert (int(openings.source_state.x), int(openings.source_state.y)) == _SOURCE_CELL
    assert (int(openings.target_state.x), int(openings.target_state.y)) == _TARGET_CELL
    assert openings.opened_cells == sorted(openings.opened_cells_set)
    return openings.opened_cells_set, openings.opened_candidate_cells


def _refused(shapes: dict[Shape, str | None], **more: object) -> BlockedPortError:
    with pytest.raises(BlockedPortError) as refused:
        _openings(shapes, **more)
    return refused.value


# -- the cells a net does not open ---------------------------------------------------------


def test_without_a_foreign_shape_the_lane_and_the_bump_cells_are_opened():
    opened, candidates = _openings({_OWN_SHAPE: "a"})

    assert opened == _LANE | {_TARGET_CELL}
    # the bump cells reach behind the port, into the net's own component
    assert (7, _ROW) in candidates
    assert candidates >= _LANE


def test_a_lane_cell_in_the_halo_of_a_foreign_shape_stays_closed_and_one_in_the_own_halo_opens():
    # the wall lies beside the lane, two cells above its upper row
    wall = (14, _ROW + 5, 18, _ROW + 6)

    opened, candidates = _openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=2.0)

    halo_of_the_wall = {(x, y) for x in range(12, 21) for y in (_ROW + 3,)}
    assert halo_of_the_wall <= _LANE
    assert _LANE - opened == halo_of_the_wall
    assert not candidates & halo_of_the_wall
    # the cells one and two in front of the net's own component stay open
    assert {(11, _ROW), (11, _ROW + 3), (11, _ROW - 3)} <= opened


def test_the_halo_of_the_instance_at_the_other_end_of_the_net_stays_open():
    wall = (14, _ROW + 5, 18, _ROW + 6)

    opened, _candidates = _openings({_OWN_SHAPE: "a", wall: "b"}, clearance_um=2.0)

    assert opened >= _LANE


def test_at_a_clearance_of_zero_only_the_cells_under_a_foreign_shape_stay_closed():
    wall = (14, _ROW + 2, 18, _ROW + 6)

    opened, candidates = _openings({_OWN_SHAPE: "a", wall: "wall"})

    under_the_wall = {(x, y) for x in range(14, 19) for y in (_ROW + 2, _ROW + 3)}
    assert _LANE - opened == under_the_wall
    assert not candidates & under_the_wall
    assert (13, _ROW + 2) in opened and (14, _ROW + 1) in opened


def test_the_cells_of_an_endpoint_bump_take_the_same_filter():
    # behind the port and beside the net's own component, where only the bump cells reach
    wall = (4, _ROW + 4, 6, _ROW + 4)

    _opened, without_clearance = _openings({_OWN_SHAPE: "a", wall: "wall"})
    _opened, with_clearance = _openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=1.0)
    _opened, unhindered = _openings({_OWN_SHAPE: "a"})

    under_the_wall = {(4, _ROW + 4), (5, _ROW + 4), (6, _ROW + 4)}
    # the bump cells end in the row of the wall, so its halo has two rows of them
    around_the_wall = {(x, y) for x in range(3, 8) for y in (_ROW + 3, _ROW + 4)}
    assert around_the_wall <= unhindered
    assert unhindered - without_clearance == under_the_wall
    assert unhindered - with_clearance == around_the_wall


def test_a_cell_under_the_own_component_is_closed_for_a_foreign_shape_as_any_other():
    # the wall stands beside the port's component and one cell into it
    wall = (8, _ROW + 2, 8, _ROW + 4)

    _opened, candidates = _openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=1.0)
    _opened, unhindered = _openings({_OWN_SHAPE: "a"})

    around_the_wall = {(x, y) for x in range(7, 10) for y in range(_ROW + 1, _ROW + 5)}
    assert around_the_wall <= unhindered
    assert unhindered - candidates == around_the_wall


def test_a_shape_the_top_cell_draws_is_foreign_to_every_net():
    drawn = (14, _ROW + 2, 18, _ROW + 6)

    opened, _candidates = _openings({_OWN_SHAPE: "a", drawn: None})

    assert (14, _ROW + 2) not in opened


def test_a_net_with_both_ends_at_one_instance_keeps_the_cells_around_it_open():
    beside = (14, _ROW + 5, 18, _ROW + 6)
    shapes = {_OWN_SHAPE: "a", beside: "a"}

    openings = states_and_openings(
        settings_for_test(), _state(shapes, clearance_um=2.0), _job(inst2="a", port2="o2")
    )
    foreign, _candidates = _openings({_OWN_SHAPE: "a", beside: "wall"}, clearance_um=2.0)

    assert openings.opened_cells_set >= _LANE
    assert openings.opened_candidate_cells >= _LANE
    assert not foreign >= _LANE


# -- a port is refused by the shapes, not by cells -------------------------------------------


def test_a_route_that_would_start_on_a_foreign_shape_ends_the_net_before_the_search():
    wall = (11, _ROW - 5, 11, _ROW + 5)

    refused = _refused({_OWN_SHAPE: "a", wall: "wall"})

    # the start runs from the port at x = 10.5 for one straight move, to x = 11.5; the wall
    # lies across it from x = 11, so a route lies on it whichever side it turns to
    assert str(refused) == (
        "No route for n1: port a,o1 at (10.5, 20.5) um blocked by instance wall. "
        "The piece its route starts with lies on a shape of it on layer (1, 0) by 0.250 um2. "
        "Nothing was searched."
    )
    assert isinstance(refused, NoRouteError)
    (port,) = refused.ports
    assert (port.net_name, port.port_spec, port.found.owner) == ("n1", "a,o1", "wall")
    assert port.found.overlap_um2 == pytest.approx(0.25)


def test_a_thin_foreign_shape_between_the_port_and_the_centre_of_its_cell_blocks_the_port():
    # 0.5 um wide, 0.2 um in front of the port: in the cell the port stands in, which no
    # question about the cell the route starts in would reach
    thin = ((10.7, 10.0), (11.2, 10.0), (11.2, 30.0), (10.7, 30.0))

    refused = _refused({_OWN_SHAPE: "a", thin: "wall"})

    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.25)


def test_a_distance_below_the_clearance_never_refuses_a_port():
    # across the line from x = 13, 1.5 um beyond one straight move from the port
    wall = (13, _ROW - 5, 13, _ROW + 5)
    # along the line 0.05 um beside a straight route, from the port on
    beside = ((10.5, 20.8), (14.0, 20.8), (14.0, 21.2), (10.5, 21.2))

    for shapes in ({_OWN_SHAPE: "a", wall: "wall"}, {_OWN_SHAPE: "a", beside: "wall"}):
        for clearance_um in (0.0, 1.5, 2.0, 3.0):
            opened, candidates = _openings(shapes, clearance_um=clearance_um)

            # the placement puts the port there: the verifier reports the distance on the route
            assert opened >= _AHEAD and candidates >= _AHEAD


def test_the_straight_approach_stays_open_and_the_cells_beside_it_follow_the_map():
    # 1.9 um beyond the far edge of the cell the route starts in. At a clearance of 1.5 um
    # the map blocks two cells around the two cells the wall touches, the cell of the
    # route's start among them.
    wall = ((13.9, 10.0), (14.9, 10.0), (14.9, 30.0), (13.9, 30.0))
    shapes = {_OWN_SHAPE: "a", wall: "wall"}
    owners, _config = _owners(shapes, clearance_um=1.5)
    assert _SOURCE_CELL in owners.cells_at_foreign_shapes({_SOURCE_CELL}, {"a", "b"})

    opened, _candidates = _openings(shapes, clearance_um=1.5)

    # the lane cells the map blocks around the wall stay closed, but not the row ahead,
    # not even under the wall
    assert _LANE - opened == (
        {(x, y) for x in range(11, 17) for y in range(_ROW - 3, _ROW + 4)} - _AHEAD
    )


def test_a_foreign_shape_beside_the_line_of_a_port_leaves_the_row_open():
    # 1.25 um beside the route (its side at y = 20.75, the wall from y = 22): at a clearance
    # of 1.2 um the map blocks two rows around the wall, the row of the port among them
    wall = (11, _ROW + 2, 16, _ROW + 3)
    shapes = {_OWN_SHAPE: "a", wall: "wall"}

    opened, candidates = _openings(shapes, clearance_um=1.2)

    blocked_by_the_map = {(x, y) for x in range(11, 19) for y in range(_ROW, _ROW + 4)}
    # the row straight ahead stays open; the rest is judged by the map
    assert _LANE - opened == blocked_by_the_map - _AHEAD
    assert opened >= _AHEAD and candidates >= _AHEAD


def test_the_row_ahead_of_a_port_stays_open_where_a_foreign_shape_is_too_close_to_it():
    # beside the row from x = 17 on, 0.25 um from the side of a route
    beside = ((17.0, 21.0), (20.0, 21.0), (20.0, 22.0), (17.0, 22.0))

    opened, _candidates = _openings({_OWN_SHAPE: "a", beside: "wall"}, clearance_um=1.0)

    # what a route passes six cells from its port is the verifier's to report: a realised
    # route need not lie in the row it was searched in
    assert opened >= _AHEAD
    # the map blocks one cell around the wall; beside the row those cells stay closed
    assert not {(x, _ROW + 1) for x in range(16, 21)} & opened


def test_the_target_port_is_named_when_its_piece_is_the_blocked_one():
    drawn = (_TARGET_CELL[0], _ROW, _TARGET_CELL[0] + 3, _ROW)

    refused = _refused({_OWN_SHAPE: "a", drawn: None})

    assert str(refused) == (
        "No route for n1: port b,o1 at (69.5, 20.5) um blocked by a shape the top cell draws. "
        "The piece its route ends with lies on a shape of it on layer (1, 0) by 0.468 um2. "
        "Nothing was searched."
    )


def test_a_shape_of_the_top_cell_beside_a_port_is_not_measured_as_the_verifier_does_not():
    # the verifier's distance is one to the shapes of instances; on a shape of the top
    # cell a route must not lie, and that is all
    drawn = (13, _ROW - 5, 13, _ROW + 5)

    opened, _candidates = _openings({_OWN_SHAPE: "a", drawn: None}, clearance_um=1.5)

    assert _SOURCE_CELL in opened


def test_both_ends_of_a_net_and_every_net_are_named_in_one_error():
    wall = (11, _ROW - 5, 11, _ROW + 5)
    drawn = (_TARGET_CELL[0], _ROW, _TARGET_CELL[0] + 3, _ROW)
    state = _state(
        {_OWN_SHAPE: "a", wall: "wall", drawn: None},
        router=SimpleNamespace(build_dynamic_clearance_exempt_cells_for_routes=None),
    )
    first = _job()
    second = _job(net_id=2, net_name="n2")
    # a third net between two instances of its own stands free
    third = _job(net_id=3, net_name="n3", inst1="wall", inst2="wall")

    with pytest.raises(BlockedPortError) as refused:
        handoff._precompute_openings(settings_for_test(), state, [first, second, third])

    assert [(port.net_name, port.port_spec) for port in refused.value.ports] == [
        ("n1", "a,o1"),
        ("n1", "b,o1"),
        ("n2", "a,o1"),
        ("n2", "b,o1"),
        # for `n3` the wall is its own; the shape of the top cell is foreign to every net
        ("n3", "wall,o1"),
    ]
    message = str(refused.value)
    assert message.count("No route for ") == 5
    assert message.endswith("None of 3 nets was searched.")
    assert "\n" not in message


def test_the_openings_of_many_nets_asked_about_at_once_are_those_of_each_net_by_itself():
    # two nets with a foreign shape at the lane, and one for which that shape is its own
    wall = (14, _ROW + 2, 18, _ROW + 6)
    shapes = {_OWN_SHAPE: "a", wall: "wall"}
    state = _state(
        shapes,
        clearance_um=1.0,
        router=SimpleNamespace(
            build_dynamic_clearance_exempt_cells_for_routes=lambda jobs, _commit, _lane: [
                (net_id, []) for net_id, _source, _target, _opened in jobs
            ]
        ),
        commit_radius_cells=1,
        port_lane_length_cells=1,
    )
    jobs = [
        _job(),
        _job(net_id=2, net_name="n2", inst1="a", inst2="a"),
        _job(net_id=3, net_name="n3", inst1="a", inst2="wall"),
    ]

    at_once, _exempt = handoff._precompute_openings(settings_for_test(), state, jobs)

    assert set(at_once) == {1, 2, 3}
    for job in jobs:
        alone = states_and_openings(settings_for_test(), state, job)
        together = at_once[int(job.net_id)]
        assert together.opened_cells_set == alone.opened_cells_set
        assert together.opened_candidate_cells == alone.opened_candidate_cells
        assert together.opened_cells == alone.opened_cells
    assert at_once[1].opened_cells_set < at_once[3].opened_cells_set
    # the box asked about for an end holds its lane, its bump cells and the port
    ends = handoff._states_of_the_ends(settings_for_test(), state, jobs[0])
    x_min, y_min, x_max, y_max = ends.boxes[0]
    bump = handoff._endpoint_bump_candidate_open_cells_for_state(state, ends.states[0])
    assert all(x_min <= x <= x_max and y_min <= y <= y_max for x, y in _LANE | bump | {(10, _ROW)})


# -- the obstacle modes, heaters, the metric -------------------------------------------------


def test_a_port_in_the_box_of_a_foreign_shape_and_far_from_the_shape_is_free_in_both_modes():
    # a triangle whose bounding box holds the cell of the port and whose area does not
    triangle = ((11.0, 30.0), (30.0, 30.0), (30.0, 11.0))
    shapes = {_OWN_SHAPE: "a", triangle: "wall"}

    rasterised, _candidates = _openings(shapes, obstacle_mode="rasterized_polygons")
    as_boxes, _candidates = _openings(shapes)

    assert _SOURCE_CELL in rasterised and _SOURCE_CELL in as_boxes
    # rasterised, the lane cells under the triangle itself stay closed
    assert (22, _ROW + 3) in _LANE - rasterised
    assert (15, _ROW + 3) in rasterised
    # with bounding boxes the whole lane lies in the box, and the row ahead stays open
    assert as_boxes & _LANE == _AHEAD


def test_in_the_rasterised_mode_a_route_that_would_start_on_a_foreign_shape_is_refused():
    wall = (11, _ROW - 5, 11, _ROW + 5)

    refused = _refused({_OWN_SHAPE: "a", wall: "wall"}, obstacle_mode="rasterized_polygons")

    assert "lies on a shape of it on layer (1, 0) by 0.250 um2" in str(refused)


def test_a_shape_too_thin_for_a_cell_of_the_rasterised_map_still_blocks_the_port():
    # 0.3 um wide between two cell centres: the rasterised map has no cell for it
    thin = ((11.1, 10.0), (11.4, 10.0), (11.4, 30.0), (11.1, 30.0))
    shapes = {_OWN_SHAPE: "a", thin: "wall"}
    owners, _config = _owners(shapes, obstacle_mode="rasterized_polygons")
    assert not owners.static_part_of("wall").static_cells

    refused = _refused(shapes, obstacle_mode="rasterized_polygons")

    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.15)


def test_in_the_rasterised_mode_no_cell_around_a_shape_is_closed_as_the_kernel_holds_none():
    # the hand-off gives the kernel the cells under the shapes alone in this mode
    wall = (14, _ROW + 5, 18, _ROW + 6)

    opened, _candidates = _openings(
        {_OWN_SHAPE: "a", wall: "wall"}, clearance_um=2.0, obstacle_mode="rasterized_polygons"
    )

    assert opened >= _LANE


_HEATER_SPLIT = {"heater_obstacle_layers": (_HEATER,)}


def test_a_foreign_heater_counts_with_its_shape_and_not_with_the_band_the_map_keeps_beside_it():
    # a heater along x over the upper row of the lane
    heater = (14, _ROW + 3, 18, _ROW + 3)
    under_the_heater = {(x, _ROW + 3) for x in range(14, 19)}

    def closed(**clearances: float) -> set[tuple[int, int]]:
        opened, _candidates = _openings(
            {_OWN_SHAPE: "a"}, heater_shapes={heater: "wall"}, **_HEATER_SPLIT, **clearances
        )
        return _LANE - opened

    owners, _config = _owners(
        {_OWN_SHAPE: "a"}, heater_shapes={heater: "wall"}, heater_clearance_um=10.0, **_HEATER_SPLIT
    )
    # the map blocks ten rows to either side of the heater: every row of the lane
    band = owners.static_part_of("wall", heater_band=True).static_rects
    assert [(rect[1], rect[3]) for rect in band] == [(_ROW + 3 - 10, _ROW + 3 + 10)]
    # the defaults of the command line: 0 um to a waveguide, 10 um beside a heater
    assert closed(clearance_um=0.0, heater_clearance_um=10.0) == under_the_heater
    assert closed(clearance_um=0.0, heater_clearance_um=3.0) == under_the_heater
    # the map keeps no clearance of a waveguide to a heater either
    assert closed(clearance_um=6.0, heater_clearance_um=0.0) == under_the_heater


def test_a_foreign_heater_beside_a_port_does_not_block_it_and_one_on_its_way_does():
    beside = (10, _ROW + 2, 30, _ROW + 2)
    across = (11, _ROW - 5, 11, _ROW + 5)
    split = {"clearance_um": 3.0, "heater_clearance_um": 10.0, **_HEATER_SPLIT}

    opened, _candidates = _openings({_OWN_SHAPE: "a"}, heater_shapes={beside: "wall"}, **split)
    refused = _refused({_OWN_SHAPE: "a"}, heater_shapes={across: "wall"}, **split)

    assert _LANE - opened == {(x, _ROW + 2) for x in range(11, 23)}
    assert "lies on a shape of it on layer (47, 0) by 0.250 um2" in str(refused)


def test_a_foreign_waveguide_beside_a_heater_keeps_the_clearance_of_a_waveguide():
    wall = (14, _ROW + 6, 18, _ROW + 6)

    opened, _candidates = _openings(
        {_OWN_SHAPE: "a", wall: "wall"},
        heater_shapes={(60, 2, 62, 2): "elsewhere"},
        clearance_um=3.0,
        heater_clearance_um=0.0,
        **_HEATER_SPLIT,
    )

    assert _LANE - opened == {(x, _ROW + 3) for x in range(11, 22)}


def test_with_the_manhattan_metric_the_rule_closes_the_rectangles_the_map_has_for_it():
    wall = (24, _ROW + 1, 26, _ROW + 2)
    shapes = {_OWN_SHAPE: "a", wall: "wall"}

    square, _candidates = _openings(shapes, clearance_um=2.0)
    other, _candidates = _openings(shapes, clearance_um=2.0, clearance_metric="manhattan")

    owners, _config = _owners(shapes, clearance_um=2.0, clearance_metric="manhattan")
    part = owners.static_part_of("wall")
    in_the_map = {
        (x, y)
        for x_min, y_min, x_max, y_max in part.static_rects
        for x in range(x_min, x_max + 1)
        for y in range(y_min, y_max + 1)
    }
    # one rectangle per row with this metric, not one square: the rule reads them as they are
    assert len(part.static_rects) == 6
    assert _LANE - other == (_LANE & in_the_map) - _AHEAD
    assert _LANE - other != _LANE - square


def _cells_of(rects, cell_set) -> set[tuple[int, int]]:
    return set(cell_set) | {
        (x, y)
        for x_min, y_min, x_max, y_max in rects
        for x in range(x_min, x_max + 1)
        for y in range(y_min, y_max + 1)
    }


@pytest.mark.parametrize("obstacle_mode", ["bounding_boxes", "rasterized_polygons"])
@pytest.mark.parametrize("clearance_metric", ["chebyshev", "manhattan"])
@pytest.mark.parametrize("heater_clearance_um", [None, 0.0, 4.0])
def test_the_parts_of_the_owners_are_the_map_and_the_rule_is_the_parts_without_the_heater_band(
    obstacle_mode: str, clearance_metric: str, heater_clearance_um: float | None
):
    top = _layout_with_three_owners()
    config = StaticObstacleMapConfig(
        grid_size_um=2.0,
        clearance_um=3.0,
        heater_clearance_um=heater_clearance_um,
        heater_obstacle_layers=(_HEATER,),
        clearance_metric=clearance_metric,
        obstacle_mode=obstacle_mode,
        obstacle_layers=(_WAVEGUIDE, _HEATER),
    )
    obstacle_map = build_static_obstacle_map(top, config)
    owners = ShapeOwners(obstacle_map, config, top, _WAVEGUIDE)
    whole = static_part(obstacle_map, as_rects=kernel_reads_rects(obstacle_map))
    every_cell = {
        (x, y) for x in range(obstacle_map.grid.width) for y in range(obstacle_map.grid.height)
    }
    static_of_the_map = _cells_of(whole.static_rects, whole.static_cells)
    assert static_of_the_map
    assert Counter(owners.owners) == {"first": 2, "second": 2, None: 1}

    # with the band beside a heater, the parts of all owners are what the kernel holds static
    with_the_band = {
        owner: static_part_of_shapes(obstacle_map, config, owners.shapes_of(owner))
        for owner in owners.names
    }
    assert (
        set().union(*(_cells_of(p.static_rects, p.static_cells) for p in with_the_band.values()))
        == static_of_the_map
    )
    # asked with no instance of its own, a net is closed out of the parts without the band
    rule = {owner: owners.static_part_of(owner) for owner in owners.names}
    closed = set(owners.cells_at_foreign_shapes(every_cell, set()))
    assert closed == set().union(
        *(_cells_of(p.static_rects, p.static_cells) for p in rule.values())
    )
    if heater_clearance_um is None:
        assert closed == static_of_the_map
    elif obstacle_mode == "bounding_boxes":
        # a heater is its box: the band beside it is what the rule leaves out, where no
        # cell around a waveguide covers it
        assert closed <= static_of_the_map
        if not heater_clearance_um:
            assert closed == static_of_the_map
    without_first = set(owners.cells_at_foreign_shapes(every_cell, {"first"}))
    assert without_first < closed
    assert without_first == _cells_of(
        rule["second"].static_rects, rule["second"].static_cells
    ) | _cells_of(rule[None].static_rects, rule[None].static_cells)


def test_the_cells_are_asked_about_port_by_port_and_a_wide_group_in_tiles():
    far = (70, 5, 72, 6)
    owners, _config = _owners({_OWN_SHAPE: "a", far: "wall", (40, 12, 41, 13): "between"})
    at_the_source = {(x, y) for x in range(8, 14) for y in range(_ROW - 2, _ROW + 3)}
    at_the_target = {(x, y) for x in range(66, 74) for y in range(4, 9)}

    assert owners.owners_near(box_of_cells(at_the_source)) == ["a"]
    assert owners.owners_near(box_of_cells(at_the_target)) == ["wall"]
    # one window over both would hold the shape between the two ports
    assert set(owners.owners_near(box_of_cells(at_the_source | at_the_target))) == {
        "a",
        "wall",
        "between",
    }
    # with the own instance alone near the cells nothing is built
    assert owners.cells_at_foreign_shapes(at_the_source, {"a"}) == {}
    assert not owners._parts
    found = owners.cells_at_foreign_shapes(at_the_target, {"a"})
    assert found == {(x, y): "wall" for x in range(70, 73) for y in (5, 6)}
    assert set(owners._parts) == {"wall"}
    # over cells wider than the limit the answer is the same, tile by tile
    wide, _config = _owners({(300, 5, 302, 6): "wall", _OWN_SHAPE: "a"}, die_bbox=(0, 0, 600, 40))
    row = {(x, 5) for x in range(600)}
    assert set(wide.cells_at_foreign_shapes(row, {"a"})) == {(300, 5), (301, 5), (302, 5)}
    assert not ShapeOwners.empty().cells_at_foreign_shapes(at_the_source, set())
    assert box_of_cells(set()) is None
    assert box_of_cells({(3, 9), (7, 2)}) == (3, 2, 7, 9)


def test_the_box_the_hand_off_asks_about_holds_the_cells_of_an_endpoint_bump():
    state = _state({_OWN_SHAPE: "a"})
    for angle in range(8):
        grid_state = _rust.State(30, _ROW, angle)

        cells = handoff._endpoint_bump_candidate_open_cells_for_state(state, grid_state)
        box = handoff._box_of_an_endpoint_bump(state, grid_state)

        x_min, y_min, x_max, y_max = box_of_cells(cells | {(30, _ROW)})
        assert box[0] <= x_min and box[1] <= y_min and box[2] >= x_max and box[3] >= y_max
        if angle % 2 == 0:
            assert box == (x_min, y_min, x_max, y_max)


# -- what of a route at a port is held against the shapes --------------------------------


def _shifted_openings(shapes: dict[Shape, str | None], **more: object):
    """The openings of `n1` with the state of `a,o1` one row below its port (a lane offset)."""
    state = _state(shapes, state_lane_offsets={("a,o1", False): (0, -1)}, **more)
    openings = states_and_openings(settings_for_test(), state, _job())
    assert (int(openings.source_state.x), int(openings.source_state.y)) == (11, _ROW - 1)
    return openings


def test_the_start_is_one_straight_move_from_the_port_on_the_line_of_the_port():
    openings = states_and_openings(settings_for_test(), _state({_OWN_SHAPE: "a"}), _job())

    source, target = openings.judged_at_the_ports
    # the search leaves a port with a straight move, one cell of 1 um at the least
    assert shapely.union_all([shapely.Polygon(s.ring_um) for s in source.slices]).bounds[
        ::2
    ] == pytest.approx((10.5, 11.5))
    assert shapely.union_all([shapely.Polygon(s.ring_um) for s in target.slices]).bounds[
        ::2
    ] == pytest.approx((68.5, 69.5))
    # the inner edge of a bend of 2 um, 0.25 um inside its centre line, after 1 um
    assert source.slices[-1].margin_um == pytest.approx(1.75 - math.sqrt(1.75**2 - 1.0))
    assert source.stub_um == ()


def test_the_margin_is_what_a_bend_of_the_bend_radius_or_a_turned_run_leaves_the_line_by():
    # the default grid of 2 um and bend radius of 6 um, a route 0.5 um wide, after one cell
    assert handoff.most_a_start_leaves_its_line_um(6.0, 0.25, 2.0) == pytest.approx(
        5.75 - math.sqrt(5.75**2 - 4.0)
    )
    assert handoff.most_a_start_leaves_its_line_um(6.0, 0.25, 2.0) == pytest.approx(0.359, abs=5e-4)
    # at a wide bend the 5 degrees a short run is turned by are more
    assert handoff.most_a_start_leaves_its_line_um(100.0, 0.25, 2.0) == pytest.approx(
        2.0 * math.tan(math.radians(5.0)) + 0.25 * (1.0 / math.cos(math.radians(5.0)) - 1.0)
    )
    # it grows along the line and is not bounded where a bend may have turned the route away
    assert handoff.most_a_start_leaves_its_line_um(6.0, 0.25, 1.0) < 0.1
    assert handoff.most_a_start_leaves_its_line_um(6.0, 0.25, 5.75) is None
    assert handoff.most_a_start_leaves_its_line_um(0.2, 0.25, 0.0) is None


def _bend_from(x: float, y: float, side: float, radius: float = 2.0) -> shapely.Polygon:
    """A route 0.5 um wide that turns away from (x, y), heading +x, to `side` at once."""
    centre = shapely.Point(x, y + side * radius)
    ring = centre.buffer(radius + 0.25, 256).difference(centre.buffer(radius - 0.25, 256))
    return ring.intersection(shapely.box(x, y - 3 * radius, x + 3 * radius, y + 3 * radius))


def test_the_slices_of_a_start_hold_a_route_that_turns_away_at_the_port_to_either_side():
    openings = states_and_openings(settings_for_test(), _state({_OWN_SHAPE: "a"}), _job())

    slices = openings.judged_at_the_ports[0].slices
    rings = [shapely.Polygon(piece.ring_um) for piece in slices]
    # four to a cell over one straight move, each as wide as a route and its margin
    assert [ring.bounds[0] for ring in rings] == pytest.approx([10.5, 10.75, 11.0, 11.25])
    assert rings[-1].bounds[1] == pytest.approx(20.25 - (1.75 - math.sqrt(1.75**2 - 1.0)))
    for side in (1.0, -1.0):
        route = _bend_from(10.5, 20.5, side)
        for ring, piece in zip(rings, slices, strict=True):
            # all of a slice but its spare area is route, wherever the route lies in it
            assert ring.intersection(route).area >= ring.area - piece.spare_um2() - 1e-3
    straight = shapely.box(10.5, 20.25, 12.0, 20.75)
    assert [
        ring.intersection(straight).area == pytest.approx(ring.area - piece.spare_um2())
        for ring, piece in zip(rings, slices, strict=True)
    ] == [True] * 4


def test_a_shape_a_route_can_turn_away_from_at_the_port_does_not_refuse_the_port():
    # 0.05 um into the side of a straight route over its second half: 0.025 um2 of it. A
    # route that turns away at the port lies clear of it
    in_the_side = ((11.0, 20.7), (11.5, 20.7), (11.5, 21.2), (11.0, 21.2))
    # across the line: a route lies on it whichever side it turns to
    across = ((11.0, 19.0), (11.5, 19.0), (11.5, 22.0), (11.0, 22.0))

    opened, _candidates = _openings({_OWN_SHAPE: "a", in_the_side: "wall"})
    refused = _refused({_OWN_SHAPE: "a", across: "wall"})

    assert _SOURCE_CELL in opened
    assert shapely.box(10.5, 20.25, 11.5, 20.75).intersection(
        shapely.Polygon(in_the_side)
    ).area == pytest.approx(0.025)
    assert not _bend_from(10.5, 20.5, -1.0).intersects(shapely.Polygon(in_the_side))
    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.25)


def test_at_a_port_that_does_not_face_along_its_state_nothing_is_held_against_the_shapes():
    # 20 degrees off the heading of the state: how a route is realised there is not derived
    turned = _job(source_port=SimpleNamespace(center=(10.5, _ROW + 0.5), orientation=20.0))
    across = (11, _ROW - 5, 11, _ROW + 5)
    beside = (11, _ROW + 2, 16, _ROW + 3)

    on_the_line = states_and_openings(
        settings_for_test(), _state({_OWN_SHAPE: "a", across: "wall"}), turned
    )
    openings = states_and_openings(
        settings_for_test(), _state({_OWN_SHAPE: "a", beside: "wall"}, clearance_um=1.2), turned
    )
    unhindered = states_and_openings(
        settings_for_test(), _state({_OWN_SHAPE: "a"}, clearance_um=1.2), turned
    )

    source, target = openings.judged_at_the_ports
    assert source == handoff.JudgedAtAPort() and len(target.slices) == 4
    assert on_the_line.judged_at_the_ports[0] == handoff.JudgedAtAPort()
    # no cell of that port is closed either
    assert openings.opened_cells_set == unhindered.opened_cells_set
    assert _refused({_OWN_SHAPE: "a", across: "wall"}).ports[0].port_spec == "a,o1"


def test_the_start_of_a_shifted_state_lies_on_the_line_of_the_port_not_in_its_row():
    openings = _shifted_openings({_OWN_SHAPE: "a"})

    # the centre of the cell lies 1 um ahead of the port and 1 um beside its line
    rings = [shapely.Polygon(s.ring_um) for s in openings.judged_at_the_ports[0].slices]
    assert shapely.union_all(rings).centroid.y == pytest.approx(20.5)
    assert rings[0].bounds[0] == pytest.approx(10.5)


def test_a_shape_beside_the_row_of_a_shifted_state_does_not_refuse_the_port():
    # 1.25 um below the row of the state, 2.25 um below the route on the line of the port
    wall = ((10.0, 17.0), (14.0, 17.0), (14.0, 18.0), (10.0, 18.0))

    openings = _shifted_openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=2.0)

    assert (11, _ROW - 1) in openings.opened_cells_set


def test_a_shape_on_the_line_of_the_port_of_a_shifted_state_refuses_the_port():
    # off the row of the state, on the line of the port 0.6 um ahead of it
    thin = ((11.1, 20.3), (11.4, 20.3), (11.4, 20.7), (11.1, 20.7))

    with pytest.raises(BlockedPortError) as refused:
        _shifted_openings({_OWN_SHAPE: "a", thin: "wall"})

    # narrower than a route: what of it lies in the core of the slices is under every route
    assert refused.value.ports[0].found.overlap_um2 == pytest.approx(0.024, abs=5e-4)


def test_the_row_ahead_of_a_shifted_state_stays_open_whatever_lies_beside_the_line_of_the_port():
    lane = {(x, _ROW - 1) for x in range(11, 23)}
    more = {
        "state_lane_offsets": {("a,o1", False): (0, -1)},
        "access_cells_by_spec": {"a,o1": set(lane)},
        "access_candidate_cells_by_spec": {"a,o1": set(lane)},
        "clearance_um": 1.2,
    }
    # 0.25 um above a route on the line of the port, in the cells the map blocks around it
    above = ((14.0, 21.0), (20.0, 21.0), (20.0, 22.0), (14.0, 22.0))

    close = states_and_openings(
        settings_for_test(), _state({_OWN_SHAPE: "a", above: "wall"}, **more), _job()
    )

    assert lane <= close.opened_cells_set


def _bumped_job() -> RouteJob:
    """`n1` with its target port 0.4 um beside the line of its source port, in the same row."""
    return _job(target_port=SimpleNamespace(center=(69.5, _ROW + 0.9), orientation=180.0))


def test_a_net_whose_straight_route_gets_a_bump_is_known_and_its_start_asked_about_all_the_same():
    state = _state({_OWN_SHAPE: "a"})

    openings = states_and_openings(settings_for_test(), state, _bumped_job())

    assert (int(openings.source_state.y), int(openings.target_state.y)) == (_ROW, _ROW)
    assert handoff._a_straight_route_gets_a_bump(
        state, _bumped_job(), (openings.source_state, openings.target_state)
    )
    assert not handoff._a_straight_route_gets_a_bump(
        state, _job(), (openings.source_state, openings.target_state)
    )
    source, target = openings.judged_at_the_ports
    # the bump begins at the port along its heading, within the margin of its line
    assert len(source.slices) == len(target.slices) == 4


def test_at_a_net_whose_route_may_begin_with_a_bump_the_start_is_judged_and_no_cell_is_closed():
    # on the line of the source port 0.6 um ahead of it, where a bump has not left the line
    thin = ((11.1, 20.3), (11.4, 20.3), (11.4, 20.7), (11.1, 20.7))
    # 1.25 um beside a straight route, in the cells the map blocks at a clearance of 1.2 um
    beside = (12, _ROW + 2, 16, _ROW + 3)

    with pytest.raises(BlockedPortError) as on_the_line:
        states_and_openings(
            settings_for_test(), _state({_OWN_SHAPE: "a", thin: "wall"}), _bumped_job()
        )
    straight = states_and_openings(
        settings_for_test(), _state({_OWN_SHAPE: "a", beside: "wall"}, clearance_um=1.2), _job()
    )
    bumped = states_and_openings(
        settings_for_test(),
        _state({_OWN_SHAPE: "a", beside: "wall"}, clearance_um=1.2),
        _bumped_job(),
    )
    # 0.3 um beside a straight route, at a clearance of 1.2 um: no piece, so no distance
    close = ((11.0, 21.05), (13.0, 21.05), (13.0, 21.4), (11.0, 21.4))
    unhindered = states_and_openings(
        settings_for_test(), _state({_OWN_SHAPE: "a"}, clearance_um=1.2), _bumped_job()
    )
    beside_the_port = states_and_openings(
        settings_for_test(),
        _state({_OWN_SHAPE: "a", close: "wall"}, clearance_um=1.2),
        _bumped_job(),
    )

    assert on_the_line.value.ports[0].found.overlap_um2 == pytest.approx(0.024, abs=5e-4)
    assert straight.opened_cells_set >= _AHEAD
    assert not straight.opened_cells_set >= _LANE
    # where the bump finds room is not known before the search: the cells are as without the wall
    assert bumped.opened_cells_set == unhindered.opened_cells_set
    assert bumped.opened_candidate_cells == unhindered.opened_candidate_cells
    assert beside_the_port.opened_cells_set == unhindered.opened_cells_set


# -- fan-out stubs -----------------------------------------------------------------------


def _anchored_state(shapes: dict[Shape, str | None], **more: object):
    """`a,o1` with a fan-out stub of five cells to an anchor at x = 16."""
    stub = tuple((x, _ROW) for x in range(11, 17))
    anchor = FanoutAnchor(
        port_spec="a,o1",
        state_x=16,
        state_y=_ROW,
        physical_angle=0,
        center_um=(16.5, _ROW + 0.5),
        stub_center_cells=stub,
        stub_centerline_um=((10.5, _ROW + 0.5), (16.5, _ROW + 0.5)),
    )
    around_the_stub = {(x, y) for x, _y in stub for y in range(_ROW - 2, _ROW + 3)}
    return _state(
        shapes,
        anchor_by_port_spec={"a,o1": anchor},
        stub_static_cells_by_spec={"a,o1": around_the_stub},
        stub_static_cells=set(around_the_stub),
        stub_center_cells=set(stub),
        **more,
    )


def _anchored_refusal(shapes: dict[Shape, str | None], **more: object) -> BlockedPortError:
    with pytest.raises(BlockedPortError) as refused:
        states_and_openings(settings_for_test(), _anchored_state(shapes, **more), _job())
    return refused.value


def test_a_state_taken_from_a_fan_out_anchor_opens_as_any_other():
    state = _anchored_state({_OWN_SHAPE: "a", (30, 2, 32, 3): "wall"})

    openings = states_and_openings(settings_for_test(), state, _job())

    assert (int(openings.source_state.x), int(openings.source_state.y)) == (16, _ROW)
    assert (16, _ROW) in openings.opened_cells_set
    assert fanout_stub_cells_left_open(state, _job(), "a,o1") == {
        (x, y) for x in range(11, 17) for y in range(_ROW - 2, _ROW + 3)
    }


def test_a_fan_out_stub_through_a_foreign_shape_blocks_its_port():
    # the wall crosses the stub between the port and the anchor; the anchor itself is free
    wall = (13, _ROW - 5, 13, _ROW + 5)

    refused = _anchored_refusal({_OWN_SHAPE: "a", wall: "wall"})

    assert str(refused) == (
        "No route for n1: port a,o1 at (10.5, 20.5) um blocked by instance wall. "
        "Its fan-out stub lies on a shape of it on layer (1, 0) by 0.500 um2. "
        "Nothing was searched."
    )


def test_a_fan_out_stub_closer_to_a_foreign_shape_than_the_clearance_does_not_block_its_port():
    # 1.25 um beside the stub
    beside = (11, _ROW + 2, 12, _ROW + 2)
    shapes = {_OWN_SHAPE: "a", beside: "wall"}

    for clearance_um in (0.0, 1.2, 2.0):
        # the map rounds 1.2 um up to two cells and blocks the cells of the stub; they stay open
        openings = states_and_openings(
            settings_for_test(), _anchored_state(shapes, clearance_um=clearance_um), _job()
        )

        assert (int(openings.source_state.x), int(openings.source_state.y)) == (16, _ROW)
        assert (16, _ROW) in openings.opened_cells_set
        assert openings.judged_at_the_ports[0].stub_um == ((10.5, 20.5), (16.5, 20.5))


def test_an_anchor_in_a_foreign_shape_blocks_its_port():
    wall = (16, _ROW - 5, 16, _ROW + 5)

    refused = _anchored_refusal({_OWN_SHAPE: "a", wall: "wall"})

    # the stub ends at the centre of the anchor's cell, 0.5 um into the wall
    assert "Its fan-out stub lies on a shape of it on layer (1, 0) by 0.250 um2" in str(refused)


def test_the_cells_around_a_stub_that_the_correction_opens_take_the_same_filter():
    # beside the stub, not on it: the port is free, two rows of the cells around the stub are not
    beside = (12, _ROW + 2, 14, _ROW + 3)
    state = _anchored_state({_OWN_SHAPE: "a", beside: "wall"})

    states_and_openings(settings_for_test(), state, _job())

    around_the_stub = {(x, y) for x in range(11, 17) for y in range(_ROW - 2, _ROW + 3)}
    assert fanout_stub_cells_left_open(state, _job(), "a,o1") == around_the_stub - {
        (12, _ROW + 2),
        (13, _ROW + 2),
        (14, _ROW + 2),
    }
    assert fanout_stub_cells_left_open(state, _job(), "b,o1") == set()


def test_the_cells_the_centre_line_of_a_stub_passes_stay_open_whatever_the_map_blocks_there():
    beside = (11, _ROW + 2, 12, _ROW + 2)
    state = _anchored_state({_OWN_SHAPE: "a", beside: "wall"}, clearance_um=1.2)

    left_open = fanout_stub_cells_left_open(state, _job(), "a,o1")

    around_the_stub = {(x, y) for x in range(11, 17) for y in range(_ROW - 2, _ROW + 3)}
    blocked_by_the_map = {(x, y) for x in range(9, 15) for y in range(_ROW, _ROW + 5)}
    assert around_the_stub - left_open == (around_the_stub & blocked_by_the_map) - {
        (x, _ROW) for x in range(11, 17)
    }


# -- whose shape ---------------------------------------------------------------------------


def _layout_with_three_owners() -> Component:
    leaf = Component()
    leaf.add_polygon([(0.0, 0.0), (6.0, 0.0), (6.0, 1.0), (0.0, 1.0)], layer=(1, 0))
    leaf.add_polygon([(1.0, -2.0), (2.0, -2.0), (2.0, 3.0), (1.0, 3.0)], layer=(47, 0))
    top = Component()
    first = top.add_ref(leaf)
    first.name = "first"
    second = top.add_ref(leaf)
    second.name = "second"
    second.dmove((20.0, 10.0))
    second.drotate(90, center=(20.0, 10.0))
    top.add_polygon([(40.0, 0.0), (41.5, 0.0), (41.5, 4.0), (40.0, 4.0)], layer=(1, 0))
    return top


def _as_extracted_before(component: Component, layers, *, as_bounding_boxes: bool) -> Counter:
    """The shapes as `Component.get_polygons` gives them: what the map was built from before."""
    dbu = component.kcl.dbu
    shapes: Counter = Counter()
    for polygons in component.get_polygons(merge=False, by="tuple", layers=layers).values():
        for polygon in polygons:
            if as_bounding_boxes:
                box = polygon.bbox()
                left, bottom, right, top = (
                    box.left * dbu,
                    box.bottom * dbu,
                    box.right * dbu,
                    box.top * dbu,
                )
                shapes[((left, bottom), (right, bottom), (right, top), (left, top))] += 1
            else:
                shapes[tuple((p.x, p.y) for p in polygon.to_dtype(dbu).each_point_hull())] += 1
    return shapes


@pytest.mark.parametrize("as_bounding_boxes", [True, False])
@pytest.mark.parametrize("layers", [None, ((1, 0),), ((47, 0),), ((1, 0), (47, 0))])
def test_the_shapes_with_their_owners_are_the_shapes_of_the_layout(layers, as_bounding_boxes):
    top = _layout_with_three_owners()

    extracted = extract_benchmark(top, layers=layers, as_bounding_boxes=as_bounding_boxes)

    assert Counter(map(tuple, extracted.polygons)) == _as_extracted_before(
        top, layers, as_bounding_boxes=as_bounding_boxes
    )
    assert len(extracted.polygon_owners) == len(extracted.polygon_layers) == len(extracted.polygons)
    wanted = {(1, 0), (47, 0)} if layers is None else set(layers)
    assert set(extracted.polygon_layers) == wanted
    by_layer = Counter(zip(extracted.polygon_layers, extracted.polygon_owners, strict=True))
    assert by_layer == {
        key: count
        for key, count in {
            ((1, 0), "first"): 1,
            ((1, 0), "second"): 1,
            ((1, 0), None): 1,
            ((47, 0), "first"): 1,
            ((47, 0), "second"): 1,
        }.items()
        if key[0] in wanted
    }


def test_a_shape_deep_in_an_instance_and_every_element_of_an_array_belong_to_the_instance():
    leaf = Component()
    leaf.add_polygon([(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (0.0, 1.0)], layer=(1, 0))
    middle = Component()
    middle.add_ref(leaf).dmove((2.0, 0.0))
    middle.add_ref(leaf).dmove((2.0, 6.0))
    top = Component()
    nested = top.add_ref(middle)
    nested.name = "nested"
    nested.dmove((100.0, 0.0))
    row = top.add_ref(leaf, columns=3, rows=1, column_pitch=10.0)
    row.name = "row"

    extracted = extract_benchmark(top, layers=((1, 0),), as_bounding_boxes=True)

    assert Counter(extracted.polygon_owners) == {"nested": 2, "row": 3}
    left_edges = sorted(
        (owner, min(x for x, _y in polygon))
        for owner, polygon in zip(extracted.polygon_owners, extracted.polygons, strict=True)
    )
    assert left_edges == [
        ("nested", 102.0),
        ("nested", 102.0),
        ("row", 0.0),
        ("row", 10.0),
        ("row", 20.0),
    ]
    assert Counter(map(tuple, extracted.polygons)) == _as_extracted_before(
        top, ((1, 0),), as_bounding_boxes=True
    )


def test_a_shape_below_a_child_placed_at_30_degrees_is_where_the_layout_has_it():
    inner = Component()
    inner.add_polygon([(0, 0), (10.001, 0), (10.001, 0.5), (3.333, 0.777), (0, 0.5)], layer=(1, 0))
    middle = Component()
    turned = middle.add_ref(inner)
    turned.rotate(30)
    turned.move((1.2345, 2.3455))
    top = Component()
    placed = top.add_ref(middle, name="a")
    placed.rotate(17.3)
    placed.move((100, 50))

    def points(polygon: kdb.Polygon) -> tuple[tuple[int, int], ...]:
        return tuple((point.x, point.y) for point in polygon.each_point_hull())

    of_the_layout = top.get_polygons(merge=False, by="tuple", layers=[(1, 0)])[(1, 0)]

    assert Counter(points(polygon) for _l, _o, polygon in shapes_with_owners(top, [(1, 0)])) == (
        Counter(points(polygon) for polygon in of_the_layout)
    )


def test_a_layer_is_taken_by_its_name_and_its_index_and_a_wrong_one_is_named():
    straight = gf.components.straight(length=5)
    by_numbers = extract_benchmark(straight, layers=[(1, 0)])

    assert by_numbers.polygon_layers == [(1, 0)]
    assert extract_benchmark(straight, layers=["WG"]).polygons == by_numbers.polygons
    assert (
        extract_benchmark(straight, layers=[int(gf.get_layer("WG"))]).polygons
        == by_numbers.polygons
    )
    for wrong in ("NO_SUCH_LAYER", 9999, (1,), 2.5):
        with pytest.raises(ValueError, match="is not a layer of the layout") as refused:
            extract_benchmark(straight, layers=[wrong])
        assert repr(wrong) in str(refused.value)


def test_shapes_put_together_by_hand_have_no_owner_and_close_nothing():
    benchmark = ExtractedBenchmark(
        polygons=[_corners_um((11, _ROW - 5, 11, _ROW + 5))], ports=[], bbox=_GRID.die_bbox
    )
    config = StaticObstacleMapConfig(grid_size_um=1.0, clearance_um=0.0, die_bbox=_GRID.die_bbox)
    obstacle_map = build_static_obstacle_map_of_shapes(benchmark, config)

    owners = ShapeOwners(obstacle_map, config)

    assert owners.owners == ()
    assert not owners.cells_at_foreign_shapes({_SOURCE_CELL}, set())
    assert owners.lies_on(shapely.box(10.5, 20.25, 12.0, 20.75), set()) is None

"""The cells opened for a net around its ports keep the clearance to foreign shapes.

The hand-off opens cells in the blocked area of the obstacle map for a net:
the lane of each port, the cell its route starts in, the cells of an
endpoint bump. An opened cell passes any static blockage, so a cell at a
shape of an instance that is neither end of the net must not be opened:
under the shape, or within `waveguide_clearance_um` of it (issue 187).

The layout of these tests, on a grid of 1 um: the source `a` has its port
at x = 10 looking east, its own shape is the block x 5..9. The target `b`
is far away. The foreign instance is called `wall`.
"""

from __future__ import annotations

from collections import Counter
from types import SimpleNamespace

import pytest
from gdsfactory.component import Component
from gdsfactory.gpdk import get_generic_pdk
from photonic_router import _rust
from photonic_router.records.route_types import RouteJob
from photonic_router.routing.handoff import states_and_openings
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.shape_owners import (
    ShapeOwners,
    clearance_reach_cells,
    owners_of_static_shapes,
)
from photonic_router.static_obstacle_builder import (
    GridSpec,
    StaticObstacleMapConfig,
    build_static_obstacle_map,
)

from tests.fixtures.sessions import settings_for_test, state_for_test

pytestmark = pytest.mark.integration

get_generic_pdk().activate()

_GRID = GridSpec(width=80, height=40, grid_size_um=1.0, origin=(0.0, 0.0), die_bbox=None)
_ROW = 20
#: the cell the route of `a,o1` starts in, one cell in front of the port at x = 10
_SOURCE_CELL = (11, _ROW)
_TARGET_CELL = (68, _ROW)
#: the lane of the source port: twelve cells ahead of the port, three to each side
_LANE = {(x, y) for x in range(11, 23) for y in range(_ROW - 3, _ROW + 4)}
_OWN_SHAPE = (5, _ROW - 2, 9, _ROW + 2)


def _job() -> RouteJob:
    return RouteJob(
        net_id=1,
        route_index=1,
        net_name="n1",
        inst1="a",
        port1="o1",
        inst2="b",
        port2="o1",
        source_port=SimpleNamespace(center=(10.5, _ROW + 0.5), orientation=0.0),
        target_port=SimpleNamespace(center=(69.5, _ROW + 0.5), orientation=180.0),
    )


def _openings(
    shapes: dict[tuple[int, int, int, int], str | None], *, clearance_um: float = 0.0
) -> tuple[set[tuple[int, int]], set[tuple[int, int]]]:
    """The cells `n1` opens and may open, with `shapes` (rectangle -> owner) on the map."""
    state = state_for_test(
        grid=_GRID,
        rust_backend=_rust,
        route_clearance_um=clearance_um,
        bend_radius_cells=2,
        shape_owners=ShapeOwners(tuple(shapes), tuple(shapes.values())),
        access_cells_by_spec={"a,o1": set(_LANE)},
        access_candidate_cells_by_spec={"a,o1": set(_LANE)},
    )
    openings = states_and_openings(settings_for_test(), state, _job())
    assert (int(openings.source_state.x), int(openings.source_state.y)) == _SOURCE_CELL
    assert (int(openings.target_state.x), int(openings.target_state.y)) == _TARGET_CELL
    assert openings.opened_cells == sorted(openings.opened_cells_set)
    return openings.opened_cells_set, openings.opened_candidate_cells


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


def test_a_cell_under_the_own_component_is_closed_by_a_foreign_shape_over_it_not_by_its_halo():
    # the wall stands beside the port's component and one cell into it
    wall = (8, _ROW + 2, 8, _ROW + 4)

    _opened, candidates = _openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=1.0)
    _opened, unhindered = _openings({_OWN_SHAPE: "a"})

    under_both = {(8, _ROW + 2)}
    under_the_own_shape_in_the_halo = {
        (7, _ROW + 1),
        (8, _ROW + 1),
        (9, _ROW + 1),
        (7, _ROW + 2),
        (9, _ROW + 2),
    }
    beside_the_component = {(x, y) for x in range(7, 10) for y in (_ROW + 3, _ROW + 4)}
    assert under_the_own_shape_in_the_halo <= candidates
    assert unhindered - candidates == under_both | beside_the_component


def test_a_shape_the_top_cell_draws_is_foreign_to_every_net():
    drawn = (14, _ROW + 2, 18, _ROW + 6)

    opened, _candidates = _openings({_OWN_SHAPE: "a", drawn: None})

    assert (14, _ROW + 2) not in opened


def test_a_route_that_would_start_under_a_foreign_shape_ends_the_net_before_the_search():
    wall = (11, _ROW - 5, 11, _ROW + 5)

    with pytest.raises(NoRouteError) as refused:
        _openings({_OWN_SHAPE: "a", wall: "wall"})

    message = str(refused.value)
    assert message.startswith("No route for n1: port a,o1 blocked by instance wall. ")
    assert f"{_SOURCE_CELL} around (11.5, 20.5) um, lies under a shape of it" in message
    assert "`--waveguide-clearance-um` is 0" in message


def test_a_route_that_would_start_within_the_clearance_of_a_foreign_shape_ends_the_net():
    wall = (13, _ROW - 5, 13, _ROW + 5)

    opened, _candidates = _openings({_OWN_SHAPE: "a", wall: "wall"})
    assert _SOURCE_CELL in opened

    with pytest.raises(NoRouteError) as refused:
        _openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=1.5)

    message = str(refused.value)
    assert "port a,o1 blocked by instance wall" in message
    assert (
        "lies within 2 cell(s) of a shape of it, the clearance of 1.5 um in cells of 1 um"
        in message
    )


def test_the_target_port_is_named_when_its_cell_is_the_blocked_one():
    drawn = (_TARGET_CELL[0], _ROW, _TARGET_CELL[0] + 3, _ROW)

    with pytest.raises(NoRouteError) as refused:
        _openings({_OWN_SHAPE: "a", drawn: None})

    assert "port b,o1 blocked by a shape the top cell draws" in str(refused.value)


def test_the_clearance_reaches_as_many_cells_as_the_obstacle_map_widens_a_shape():
    assert clearance_reach_cells(0.0, 2.0) == 0
    assert clearance_reach_cells(3.0, 2.0) == 2
    assert clearance_reach_cells(2.0, 2.0) == 1
    assert clearance_reach_cells(0.1, 2.0) == 1
    assert clearance_reach_cells(-1.0, 2.0) == 0


def test_cells_near_a_foreign_shape_are_found_by_both_ways_of_looking():
    owners = ShapeOwners(((10, 10, 12, 11), (30, 30, 30, 30)), ("wall", "own"))
    few = {(9, 9), (13, 12), (14, 12), (30, 30)}
    many = {(x, y) for x in range(40) for y in range(40)}

    assert owners.foreign_near(few, {"own"}, 1) == {(9, 9): "wall", (13, 12): "wall"}
    around = owners.foreign_near(many, {"own"}, 1)
    assert set(around) == {(x, y) for x in range(9, 14) for y in range(9, 13)}
    assert owners.foreign_near(many, {"own", "wall"}, 1) == {}
    assert owners.under_shapes_of(many, {"own"}) == {(30, 30)}
    assert owners.under_shapes_of(few, {"wall", "nobody"}) == set()
    assert set(owners.foreign_near(many, set(), 0)) == {
        *((x, y) for x in range(10, 13) for y in (10, 11)),
        (30, 30),
    }
    assert ShapeOwners.empty().foreign_near(many, set(), 3) == {}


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


def test_every_raw_rectangle_of_the_obstacle_map_has_its_owner():
    top = _layout_with_three_owners()
    config = StaticObstacleMapConfig(
        grid_size_um=2.0,
        clearance_um=3.0,
        heater_clearance_um=10.0,
        obstacle_mode="bounding_boxes",
        obstacle_layers=((1, 0), (47, 0)),
    )
    obstacle_map = build_static_obstacle_map(top, config)

    owners = owners_of_static_shapes(top, obstacle_map.grid, config.obstacle_layers)

    assert Counter(owners.rects) == Counter(obstacle_map.raw_static_rects)
    assert Counter(owners.owners) == {"first": 2, "second": 2, None: 1}
    drawn = owners.rects[owners.owners.index(None)]
    width_cells, height_cells = drawn[2] - drawn[0] + 1, drawn[3] - drawn[1] + 1
    assert (width_cells, height_cells) in {(1, 2), (2, 2), (1, 3), (2, 3)}


def test_only_the_obstacle_layers_have_owners():
    top = _layout_with_three_owners()
    config = StaticObstacleMapConfig(grid_size_um=2.0, obstacle_layers=((47, 0),))
    obstacle_map = build_static_obstacle_map(top, config)

    owners = owners_of_static_shapes(top, obstacle_map.grid, config.obstacle_layers)

    assert Counter(owners.owners) == {"first": 1, "second": 1}
    assert Counter(owners.rects) == Counter(obstacle_map.raw_static_rects)

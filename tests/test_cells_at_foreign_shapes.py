"""The cells opened for a net around its ports keep the clearance to foreign shapes.

The hand-off opens cells in the blocked area of the obstacle map for a net:
the lane of each port, the cell its route starts in, the cells of an
endpoint bump. An opened cell passes any static blockage, so a cell the map
blocks for a shape of an instance that is neither end of the net must not
be opened: under the shape, or in the cells the map blocks around it
(issue 187). Which cells those are is the map's answer in every mode: the
tests build a map of hand-made shapes and ask the rule about it.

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
from photonic_router.benchmark_extractor import ExtractedBenchmark, extract_benchmark
from photonic_router.records.route_types import RouteJob
from photonic_router.routing import handoff
from photonic_router.routing.handoff import (
    BlockedPortError,
    fanout_stub_cells_left_open,
    states_and_openings,
)
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.route_jobs import FanoutAnchor
from photonic_router.routing.shape_owners import (
    AROUND_A_SHAPE,
    IN_THE_BOX_OF_A_SHAPE,
    UNDER_A_SHAPE,
    ShapeOwners,
)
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
#: the cell the route of `a,o1` starts in, one cell in front of the port at x = 10
_SOURCE_CELL = (11, _ROW)
_TARGET_CELL = (68, _ROW)
#: the lane of the source port: twelve cells ahead of the port, three to each side
_LANE = {(x, y) for x in range(11, 23) for y in range(_ROW - 3, _ROW + 4)}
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


def _owners(
    shapes: dict[Shape, str | None],
    *,
    clearance_um: float = 0.0,
    heater_shapes: dict[Shape, str | None] | None = None,
    **config_fields: object,
) -> tuple[ShapeOwners, StaticObstacleMapConfig]:
    """The map of `shapes` (shape -> owner) on the grid of 1 um, by its owners."""
    heater_shapes = heater_shapes or {}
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
    benchmark = ExtractedBenchmark(
        polygons=[_corners_um(shape) for shape in (*shapes, *heater_shapes)],
        ports=[],
        bbox=_GRID.die_bbox,
        polygon_layers=[_WAVEGUIDE] * len(shapes) + [_HEATER] * len(heater_shapes),
        polygon_owners=[*shapes.values(), *heater_shapes.values()],
    )
    obstacle_map = build_static_obstacle_map_of_shapes(benchmark, config)
    assert obstacle_map.grid.origin == (0.0, 0.0)
    return ShapeOwners(obstacle_map, config), config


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
        for name in ("clearance_um", "heater_shapes", "obstacle_mode", "clearance_metric")
        if name in more
    }
    if "heater_clearance_um" in more:
        owner_fields["heater_clearance_um"] = more.pop("heater_clearance_um")
    shape_owners, config = _owners(shapes, **owner_fields)
    return state_for_test(
        **{
            "grid": _GRID,
            "rust_backend": _rust,
            "bend_radius_cells": 2,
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

    assert str(refused.value) == (
        "No route for n1: port a,o1 blocked by instance wall. "
        f"The cell its route starts in, {_SOURCE_CELL} around (11.5, 20.5) um, "
        "lies in the bounding box of a shape of it. Nothing was searched."
    )
    assert isinstance(refused.value, BlockedPortError)
    (port,) = refused.value.ports
    assert (port.net_name, port.port_spec, port.owner, port.cell) == (
        "n1",
        "a,o1",
        "wall",
        _SOURCE_CELL,
    )
    assert port.where == IN_THE_BOX_OF_A_SHAPE


def test_a_route_that_would_start_in_the_cells_blocked_around_a_foreign_shape_ends_the_net():
    wall = (13, _ROW - 5, 13, _ROW + 5)

    opened, _candidates = _openings({_OWN_SHAPE: "a", wall: "wall"})
    assert _SOURCE_CELL in opened

    with pytest.raises(BlockedPortError) as refused:
        _openings({_OWN_SHAPE: "a", wall: "wall"}, clearance_um=1.5)

    assert str(refused.value) == (
        "No route for n1: port a,o1 blocked by instance wall. "
        f"The cell its route starts in, {_SOURCE_CELL} around (11.5, 20.5) um, "
        "is one of the cells the obstacle map blocks around a shape of it. "
        "The map keeps 1.5 um to a shape, in cells of 1 um. Nothing was searched."
    )
    assert refused.value.ports[0].where == AROUND_A_SHAPE


def test_the_target_port_is_named_when_its_cell_is_the_blocked_one():
    drawn = (_TARGET_CELL[0], _ROW, _TARGET_CELL[0] + 3, _ROW)

    with pytest.raises(BlockedPortError) as refused:
        _openings({_OWN_SHAPE: "a", drawn: None})

    assert str(refused.value).startswith(
        "No route for n1: port b,o1 blocked by a shape the top cell draws. "
        f"The cell its route ends in, {_TARGET_CELL} around "
    )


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


def test_a_net_that_ends_in_a_crossing_grid_stays_out_of_its_neighbours_not_of_their_clearance():
    # a link of the grid beside the lane, two cells above its upper row, and one across it
    beside = (14, _ROW + 5, 18, _ROW + 6)
    across = (20, _ROW - 3, 20, _ROW - 1)
    shapes = {_OWN_SHAPE: "crossing_tile_stage1_0", beside: "crossing_link_stage1_0"}
    in_the_grid = {"inst1": "crossing_tile_stage1_0", "port1": "t"}

    def opened(shapes, **job_fields) -> set[tuple[int, int]]:
        spec = f"{job_fields.get('inst1', 'a')},{job_fields.get('port1', 'o1')}"
        state = _state(
            shapes,
            clearance_um=2.0,
            access_cells_by_spec={spec: set(_LANE)},
            access_candidate_cells_by_spec={spec: set(_LANE)},
        )
        return states_and_openings(settings_for_test(), state, _job(**job_fields)).opened_cells_set

    # the cells blocked around the neighbouring link stay open for the net of the tile
    assert opened(shapes, **in_the_grid) >= _LANE
    # the link itself does not
    with_a_link_across = {**shapes, across: "crossing_link_stage1_1"}
    assert _LANE - opened(with_a_link_across, **in_the_grid) == {
        (20, _ROW - 3),
        (20, _ROW - 2),
        (20, _ROW - 1),
    }
    # an instance of the circuit beside the lane keeps its clearance to the net of the tile
    assert _LANE - opened(
        {_OWN_SHAPE: "crossing_tile_stage1_0", beside: "wall"}, **in_the_grid
    ) == {(x, _ROW + 3) for x in range(12, 21)}
    # and a net of the circuit keeps its clearance to a link
    assert _LANE - opened({_OWN_SHAPE: "a", beside: "crossing_link_stage1_0"}) == {
        (x, _ROW + 3) for x in range(12, 21)
    }


# -- the rule is the map's, in every mode ------------------------------------------------


def test_in_the_rasterised_mode_a_free_cell_in_the_box_of_a_foreign_shape_is_not_closed():
    # a triangle whose bounding box holds the cell of the port and whose area does not
    triangle = ((11.0, 30.0), (30.0, 30.0), (30.0, 11.0))
    assert triangle[0][0] <= _SOURCE_CELL[0] and triangle[2][1] <= _SOURCE_CELL[1]

    opened, _candidates = _openings(
        {_OWN_SHAPE: "a", triangle: "wall"}, obstacle_mode="rasterized_polygons"
    )
    with pytest.raises(BlockedPortError) as as_boxes:
        _openings({_OWN_SHAPE: "a", triangle: "wall"})

    assert _SOURCE_CELL in opened
    # the lane cells under the triangle itself stay closed
    assert (22, _ROW + 3) in _LANE - opened
    assert (15, _ROW + 3) in opened
    assert "lies in the bounding box of a shape of it" in str(as_boxes.value)


def test_in_the_rasterised_mode_a_route_that_would_start_under_a_foreign_shape_is_refused():
    wall = (11, _ROW - 5, 11, _ROW + 5)

    with pytest.raises(BlockedPortError) as refused:
        _openings({_OWN_SHAPE: "a", wall: "wall"}, obstacle_mode="rasterized_polygons")

    assert "lies under a shape of it. Nothing was searched." in str(refused.value)
    assert refused.value.ports[0].where == UNDER_A_SHAPE


def test_in_the_rasterised_mode_no_cell_around_a_shape_is_closed_as_the_kernel_holds_none():
    # the hand-off gives the kernel the cells under the shapes alone in this mode
    wall = (14, _ROW + 5, 18, _ROW + 6)

    opened, _candidates = _openings(
        {_OWN_SHAPE: "a", wall: "wall"}, clearance_um=2.0, obstacle_mode="rasterized_polygons"
    )

    assert opened >= _LANE


def test_a_foreign_heater_closes_what_the_map_blocks_for_it_not_the_clearance_of_a_waveguide():
    # a heater along x, above the lane: the map widens it across its long axis alone
    heater = (14, _ROW + 6, 18, _ROW + 6)

    def closed(**clearances: float) -> set[tuple[int, int]]:
        opened, _candidates = _openings(
            {_OWN_SHAPE: "a"}, heater_shapes={heater: "wall"}, **clearances
        )
        return _LANE - opened

    # the defaults of the command line: 0 um to a waveguide, 10 um beside a heater
    assert closed(clearance_um=0.0, heater_clearance_um=10.0) == {
        (x, y) for x in range(14, 19) for y in range(_ROW - 3, _ROW + 4)
    }
    # 3 um beside a heater: three rows below it, and none beyond its two ends
    assert closed(clearance_um=0.0, heater_clearance_um=3.0) == {
        (x, _ROW + 3) for x in range(14, 19)
    }
    # the clearance of a waveguide is not kept to a heater
    assert closed(clearance_um=6.0, heater_clearance_um=0.0) == set()


def test_a_foreign_waveguide_beside_a_heater_keeps_the_clearance_of_a_waveguide():
    wall = (14, _ROW + 6, 18, _ROW + 6)

    opened, _candidates = _openings(
        {_OWN_SHAPE: "a", wall: "wall"},
        heater_shapes={(60, 2, 62, 2): "elsewhere"},
        clearance_um=3.0,
        heater_clearance_um=0.0,
    )

    assert _LANE - opened == {(x, _ROW + 3) for x in range(11, 22)}


def test_with_the_manhattan_metric_the_rule_closes_the_rectangles_the_map_has_for_it():
    wall = (24, _ROW + 1, 26, _ROW + 2)
    shapes = {_OWN_SHAPE: "a", wall: "wall"}

    square, _candidates = _openings(shapes, clearance_um=2.0)
    other, _candidates = _openings(shapes, clearance_um=2.0, clearance_metric="manhattan")

    owners, config = _owners(shapes, clearance_um=2.0, clearance_metric="manhattan")
    part = static_part_of_shapes(owners._map, config, [1])
    in_the_map = {
        (x, y)
        for x_min, y_min, x_max, y_max in part.static_rects
        for x in range(x_min, x_max + 1)
        for y in range(y_min, y_max + 1)
    }
    # one rectangle per row with this metric, not one square: the rule reads them as they are
    assert len(part.static_rects) == 6
    assert _LANE - other == _LANE & in_the_map
    assert _LANE - other != _LANE - square


@pytest.mark.parametrize("obstacle_mode", ["bounding_boxes", "rasterized_polygons"])
@pytest.mark.parametrize("clearance_metric", ["chebyshev", "manhattan"])
@pytest.mark.parametrize("heater_clearance_um", [None, 0.0, 4.0])
def test_the_parts_of_the_owners_together_are_what_the_kernel_holds_static(
    obstacle_mode: str, clearance_metric: str, heater_clearance_um: float | None
):
    top = _layout_with_three_owners()
    config = StaticObstacleMapConfig(
        grid_size_um=2.0,
        clearance_um=3.0,
        heater_clearance_um=heater_clearance_um,
        clearance_metric=clearance_metric,
        obstacle_mode=obstacle_mode,
        obstacle_layers=(_WAVEGUIDE, _HEATER),
    )
    obstacle_map = build_static_obstacle_map(top, config)
    owners = ShapeOwners(obstacle_map, config)
    whole = static_part(obstacle_map, as_rects=kernel_reads_rects(obstacle_map))
    every_cell = [
        (x, y) for x in range(obstacle_map.grid.width) for y in range(obstacle_map.grid.height)
    ]

    def cells(rects, cell_set) -> set[tuple[int, int]]:
        return set(cell_set) | {
            (x, y)
            for x_min, y_min, x_max, y_max in rects
            for x in range(x_min, x_max + 1)
            for y in range(y_min, y_max + 1)
        }

    static_of_the_map = cells(whole.static_rects, whole.static_cells)
    assert static_of_the_map
    assert Counter(owners.owners) == {"first": 2, "second": 2, None: 1}
    parts = {
        owner: static_part_of_shapes(
            obstacle_map, config, [i for i, name in enumerate(owners.owners) if name == owner]
        )
        for owner in owners.names
    }
    assert (
        set().union(*(cells(part.static_rects, part.static_cells) for part in parts.values()))
        == static_of_the_map
    )
    # and asked with no instance of its own, a net is closed out of exactly those cells
    assert set(owners.cells_at_foreign_shapes(every_cell, set())) == static_of_the_map
    without_first = set(owners.cells_at_foreign_shapes(every_cell, {"first"}))
    assert without_first < static_of_the_map
    assert without_first >= cells(
        parts["second"].static_rects, parts["second"].static_cells
    ) - cells(parts["first"].raw_rects, parts["first"].raw_cells)


def test_the_cells_are_asked_about_port_by_port_and_a_wide_group_in_tiles():
    far = (70, 5, 72, 6)
    owners, _config = _owners({_OWN_SHAPE: "a", far: "wall", (40, 12, 41, 13): "between"})
    at_the_source = {(x, y) for x in range(8, 14) for y in range(_ROW - 2, _ROW + 3)}
    at_the_target = {(x, y) for x in range(66, 74) for y in range(4, 9)}

    assert owners.owners_near(at_the_source) == ["a"]
    assert owners.owners_near(at_the_target) == ["wall"]
    # one window over both would hold the shape between the two ports
    assert owners.owners_near(at_the_source | at_the_target) == ["a", "wall", "between"]
    found = owners.cells_at_foreign_shapes(
        at_the_source | at_the_target, {"a"}, around=((11, _ROW), (68, 6))
    )
    assert set(found) == {(x, y) for x in range(70, 73) for y in (5, 6)}
    assert set(found.owner_by_cell.values()) == {"wall"}
    assert "between" not in owners._parts
    # without a cell at each port, and over a group wider than the limit, the answer is the same
    everything = {(x, y) for x in range(_WIDTH) for y in range(_HEIGHT)}
    assert set(owners.cells_at_foreign_shapes(at_the_source | at_the_target, {"a"})) == set(found)
    wide, _config = _owners({(300, 5, 302, 6): "wall", _OWN_SHAPE: "a"}, die_bbox=(0, 0, 600, 40))
    row = {(x, 5) for x in range(600)}
    assert set(wide.cells_at_foreign_shapes(row, {"a"})) == {(300, 5), (301, 5), (302, 5)}
    assert len(everything) == _WIDTH * _HEIGHT
    assert not ShapeOwners.empty().cells_at_foreign_shapes(everything, set())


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

    with pytest.raises(BlockedPortError) as refused:
        states_and_openings(
            settings_for_test(), _anchored_state({_OWN_SHAPE: "a", wall: "wall"}), _job()
        )

    assert str(refused.value) == (
        "No route for n1: port a,o1 blocked by instance wall. "
        f"The cell its fan-out stub passes in, (13, {_ROW}) around (13.5, 20.5) um, "
        "lies in the bounding box of a shape of it. Nothing was searched."
    )


def test_a_fan_out_stub_in_the_cells_blocked_around_a_foreign_shape_blocks_its_port():
    beside = (11, _ROW + 2, 12, _ROW + 2)
    shapes = {_OWN_SHAPE: "a", beside: "wall"}

    free = states_and_openings(settings_for_test(), _anchored_state(shapes), _job())
    with pytest.raises(BlockedPortError) as refused:
        states_and_openings(settings_for_test(), _anchored_state(shapes, clearance_um=2.0), _job())

    assert (int(free.source_state.x), int(free.source_state.y)) == (16, _ROW)
    assert "The cell its fan-out stub passes in, (11, 20)" in str(refused.value)
    assert "is one of the cells the obstacle map blocks around a shape of it" in str(refused.value)


def test_an_anchor_in_a_foreign_shape_blocks_its_port_as_the_start_of_the_route():
    wall = (16, _ROW - 5, 16, _ROW + 5)

    with pytest.raises(BlockedPortError) as refused:
        states_and_openings(
            settings_for_test(), _anchored_state({_OWN_SHAPE: "a", wall: "wall"}), _job()
        )

    assert f"The cell its route starts in, (16, {_ROW})" in str(refused.value)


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


def test_shapes_put_together_by_hand_have_no_owner_and_close_nothing():
    benchmark = ExtractedBenchmark(
        polygons=[_corners_um((11, _ROW - 5, 11, _ROW + 5))], ports=[], bbox=_GRID.die_bbox
    )
    config = StaticObstacleMapConfig(grid_size_um=1.0, clearance_um=0.0, die_bbox=_GRID.die_bbox)
    obstacle_map = build_static_obstacle_map_of_shapes(benchmark, config)

    owners = ShapeOwners(obstacle_map, config)

    assert owners.owners == ()
    assert not owners.cells_at_foreign_shapes({_SOURCE_CELL}, set())

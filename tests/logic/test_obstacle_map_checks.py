"""`photonic_router.logic_checks.obstacle_map`: each statement finds what it names.

The map is a real one (`heater_single`, built as a session without a debug
directory builds it); each test breaks one thing in a copy.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import replace

import gdsfactory as gf
import pytest
from photonic_router.logic_checks import ERROR, NOTE, count_by_check
from photonic_router.logic_checks.obstacle_map import _owner_findings, check_obstacle_map
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.records.obstacle_config import (
    resolve_obstacle_config,
    with_bbox_cell_materialization,
)
from photonic_router.routing.shape_owners import ShapeOwners
from photonic_router.static_obstacle_builder import (
    StaticObstacleMapConfig,
    build_static_obstacle_map,
)

from benchmarks.heater_single import build_schematic

pytestmark = pytest.mark.integration


@pytest.fixture(scope="module")
def design():
    schematic = build_schematic()
    config = with_bbox_cell_materialization(
        resolve_obstacle_config(None, route_layer=(1, 0), include_heater_obstacles=False),
        materialize_bbox_cells=False,
        populate_obstacle_map=False,
    )
    return schematic, build_static_obstacle_map(layout_from_schematic(schematic), config), config


def _errors(schematic, obstacle_map, config) -> dict[str, int]:
    findings = check_obstacle_map(schematic, obstacle_map, config)
    return count_by_check(finding for finding in findings if finding.severity == ERROR)


def test_a_map_of_one_layer_group_has_no_error(design) -> None:
    assert _errors(*design) == {}


def test_two_layer_groups_count_every_port_once() -> None:
    """With heater obstacles the map is merged from two groups that both see all ports."""
    schematic = build_schematic()
    config = resolve_obstacle_config(None, route_layer=(1, 0), include_heater_obstacles=True)
    obstacle_map = build_static_obstacle_map(layout_from_schematic(schematic), config)
    assert obstacle_map.build_stats["port_count"] == len(obstacle_map.benchmark.ports)
    assert obstacle_map.build_stats["port_open_cell_count"] == len(obstacle_map.port_open_cells)
    assert _errors(schematic, obstacle_map, config) == {}


def test_the_blocked_count_is_the_blocked_area_not_the_sum_of_the_boxes() -> None:
    """Boxes overlap, within a layer group and between the two: a cell counts once."""
    schematic = build_schematic()
    for heater in (False, True):
        config = with_bbox_cell_materialization(
            resolve_obstacle_config(None, route_layer=(1, 0), include_heater_obstacles=heater),
            materialize_bbox_cells=False,
            populate_obstacle_map=False,
        )
        obstacle_map = build_static_obstacle_map(layout_from_schematic(schematic), config)
        cells = {
            (x, y)
            for x_min, y_min, x_max, y_max in obstacle_map.blocked_static_rects
            for x in range(x_min, x_max + 1)
            for y in range(y_min, y_max + 1)
        }
        box_sum = sum(
            (x_max - x_min + 1) * (y_max - y_min + 1)
            for x_min, y_min, x_max, y_max in obstacle_map.blocked_static_rects
        )
        assert obstacle_map.build_stats["blocked_cell_count"] == len(cells)
        if heater:
            assert len(cells) < box_sum


def test_the_blocked_area_is_the_cells_and_the_rectangles(design) -> None:
    schematic, obstacle_map, config = design
    assert len(obstacle_map.blocked_static_rects) > 0
    without_rects = replace(obstacle_map, blocked_static_rects=())
    errors = _errors(schematic, without_rects, config)
    assert errors["obstacle_map.obstacle_not_blocked"] == len(obstacle_map.benchmark.polygons)


def test_cells_and_rectangles_lie_on_the_grid(design) -> None:
    schematic, obstacle_map, config = design
    grid = obstacle_map.grid
    broken = replace(
        obstacle_map,
        port_open_cells={*obstacle_map.port_open_cells, (grid.width, 0)},
        chip_boundary_rects=(*obstacle_map.chip_boundary_rects, (0, -1, 3, 3)),
    )
    assert _errors(schematic, broken, config)["obstacle_map.cell_outside_grid"] == 2


def test_the_keep_out_band_stays_outside_the_routable_box(design) -> None:
    schematic, obstacle_map, config = design
    grid = obstacle_map.grid
    middle = (grid.width // 2, grid.height // 2)
    broken = replace(
        obstacle_map, chip_boundary_rects=(*obstacle_map.chip_boundary_rects, (*middle, *middle))
    )
    findings = check_obstacle_map(schematic, broken, config)
    (inside,) = [f for f in findings if f.check == "obstacle_map.keep_out_inside_routable_box"]
    assert inside.detail == "1 cell(s)"


def test_the_cell_in_front_of_a_linked_port_is_free_or_opened(design) -> None:
    schematic, obstacle_map, config = design
    grid = obstacle_map.grid
    everything = ((0, 0, grid.width - 1, grid.height - 1),)
    walled_in = replace(obstacle_map, blocked_static_rects=everything, port_open_cells=set())
    links = sum(len(bundle.links) for bundle in schematic.netlist.routes.values())
    assert _errors(schematic, walled_in, config)["obstacle_map.port_exit_blocked"] == 2 * links


def test_a_linked_port_is_among_the_extracted_ports(design) -> None:
    schematic, obstacle_map, config = design
    no_ports = replace(obstacle_map, benchmark=replace(obstacle_map.benchmark, ports=[]))
    links = sum(len(bundle.links) for bundle in schematic.netlist.routes.values())
    errors = _errors(schematic, no_ports, config)
    assert errors["obstacle_map.linked_port_not_extracted"] == 2 * links


def test_the_boxes_nest_grid_die_design(design) -> None:
    schematic, obstacle_map, config = design
    left, bottom, right, top = obstacle_map.grid.die_bbox
    wide_die = replace(obstacle_map.grid, die_bbox=(left - 100.0, bottom, right, top))
    assert _errors(schematic, replace(obstacle_map, grid=wide_die), config) == {
        "obstacle_map.grid_misses_die": 1
    }
    far = replace(obstacle_map, routable_bbox=(left - 100.0, bottom, right, top))
    assert "obstacle_map.routable_box_outside_die" in _errors(schematic, far, config)


def test_the_die_holds_the_extracted_design(design) -> None:
    schematic, obstacle_map, config = design
    left, bottom, right, top = obstacle_map.benchmark.bbox
    wider = replace(obstacle_map.benchmark, bbox=(left - 1000.0, bottom, right, top))
    assert _errors(schematic, replace(obstacle_map, benchmark=wider), config) == {
        "obstacle_map.die_misses_design": 1
    }


def test_cells_outside_the_routable_box_that_the_band_leaves_free_are_noted(design) -> None:
    schematic, obstacle_map, config = design
    assert len(obstacle_map.chip_boundary_rects) > 0
    no_band = replace(obstacle_map, chip_boundary_rects=())
    findings = check_obstacle_map(schematic, no_band, config)
    (free,) = [f for f in findings if f.check == "obstacle_map.routable_cell_outside_routable_box"]
    covered = {
        (x, y)
        for x_min, y_min, x_max, y_max in obstacle_map.chip_boundary_rects
        for x in range(x_min, x_max + 1)
        for y in range(y_min, y_max + 1)
    }
    assert free.severity == NOTE
    # Without the band every cell it covered is free, and the ones it left free before too.
    assert int(free.detail.split()[0]) >= len(covered)


def test_the_build_stats_count_what_the_map_holds(design) -> None:
    schematic, obstacle_map, config = design
    stats = dict(obstacle_map.build_stats)
    stats["port_count"] *= 2
    findings = check_obstacle_map(schematic, replace(obstacle_map, build_stats=stats), config)
    (finding,) = [f for f in findings if f.severity == ERROR]
    assert (finding.check, finding.subject) == ("obstacle_map.stats_disagree", "port_count")


_MODES = [
    {},
    {"clearance_um": 3.0},
    {"clearance_um": 3.0, "clearance_metric": "manhattan"},
    {"clearance_um": 3.0, "obstacle_mode": "rasterized_polygons"},
    {"clearance_um": 3.0, "heater_clearance_um": 10.0},
    {"clearance_um": 0.0, "heater_clearance_um": 10.0, "obstacle_mode": "rasterized_polygons"},
]


def _map_by_owners(heater: bool, **fields):
    schematic = build_schematic()
    layout = layout_from_schematic(schematic)
    config = replace(
        resolve_obstacle_config(None, route_layer=(1, 0), include_heater_obstacles=heater),
        **fields,
    )
    obstacle_map = build_static_obstacle_map(layout, config)
    return schematic, layout, config, obstacle_map


def _owner_errors(schematic, layout, config, obstacle_map, owners) -> dict[str, int]:
    findings = check_obstacle_map(schematic, obstacle_map, config, owners, layout)
    return count_by_check(
        finding
        for finding in findings
        if finding.severity == ERROR and finding.check.startswith("obstacle_map.shape_owner")
    )


@pytest.mark.parametrize("heater", [False, True])
@pytest.mark.parametrize("fields", _MODES)
def test_the_map_by_its_owners_is_the_map_in_every_mode(heater: bool, fields: dict) -> None:
    schematic, layout, config, obstacle_map = _map_by_owners(heater, **fields)
    owners = ShapeOwners(obstacle_map, config)

    assert len(owners.owners) == len(obstacle_map.benchmark.polygons) > 0
    assert _owner_errors(schematic, layout, config, obstacle_map, owners) == {}


def test_a_part_that_is_not_the_maps_and_a_wrong_owner_are_found() -> None:
    schematic, layout, config, obstacle_map = _map_by_owners(True, clearance_um=3.0)

    # the kernel is handed a rectangle no shape makes
    one_more = replace(
        obstacle_map, blocked_static_rects=(*obstacle_map.blocked_static_rects, (0, 0, 1, 1))
    )
    assert _owner_errors(schematic, layout, config, one_more, ShapeOwners(one_more, config)) == {
        "obstacle_map.shape_owners_differ": 1
    }

    # the parts are built with another clearance than the map
    other = replace(config, clearance_um=5.0)
    assert _owner_errors(
        schematic, layout, config, obstacle_map, ShapeOwners(obstacle_map, other)
    ) == {"obstacle_map.shape_owners_differ": 1}

    # the owners of the shapes are shifted by one: every part is still the map's
    benchmark = obstacle_map.benchmark
    shifted = replace(
        obstacle_map,
        benchmark=replace(
            benchmark,
            polygon_owners=[*benchmark.polygon_owners[1:], benchmark.polygon_owners[0]],
        ),
    )
    errors = _owner_errors(schematic, layout, config, shifted, ShapeOwners(shifted, config))
    assert set(errors) == {"obstacle_map.shape_owners_differ"}

    # an owner short
    short = ShapeOwners(obstacle_map, config)
    short.owners = short.owners[1:]
    assert _owner_errors(schematic, layout, config, obstacle_map, short) == {
        "obstacle_map.shape_owners_differ": 1
    }


def test_a_shape_named_for_another_owner_than_the_layout_holds_it_below_is_found() -> None:
    schematic, layout, config, obstacle_map = _map_by_owners(True, clearance_um=3.0)
    benchmark = obstacle_map.benchmark
    instances = sorted(set(benchmark.polygon_owners))

    def errors_with(owners: list[str | None]) -> list:
        relabelled = replace(obstacle_map, benchmark=replace(benchmark, polygon_owners=owners))
        findings = check_obstacle_map(
            schematic, relabelled, config, ShapeOwners(relabelled, config), layout
        )
        return [finding for finding in findings if finding.severity == ERROR]

    # every shape named a shape of the top cell: the parts together are still the map
    as_top_cell = errors_with([None] * len(benchmark.polygons))
    assert {finding.check for finding in as_top_cell} == {"obstacle_map.shape_owners_differ"}
    assert [finding.subject for finding in as_top_cell] == [
        "owner None",
        *(f"owner {name}" for name in instances),
    ]
    assert as_top_cell[0].detail == (
        f"the layout holds 0 shape(s) of the top cell, the map names {len(benchmark.polygons)}; "
        f"{len(benchmark.polygons)} of the map's are not the layout's"
    )

    # one shape named for another instance: one finding for each of the two
    first = benchmark.polygon_owners[0]
    other = next(name for name in instances if name != first)
    one_moved = errors_with([other, *benchmark.polygon_owners[1:]])
    assert sorted(finding.subject for finding in one_moved) == sorted(
        [f"owner {first}", f"owner {other}"]
    )
    of_the_other = Counter(benchmark.polygon_owners)[other]
    assert next(f.detail for f in one_moved if f.subject == f"owner {other}") == (
        f"the layout holds {of_the_other} shape(s) of instance {other}, the map names "
        f"{of_the_other + 1}; 1 of the map's are not the layout's"
    )

    # a shape the layout does not hold at all, in the place of one it holds
    moved = [(x + 1.0, y) for x, y in benchmark.polygons[0]]
    shifted = replace(
        obstacle_map, benchmark=replace(benchmark, polygons=[moved, *benchmark.polygons[1:]])
    )
    findings = check_obstacle_map(schematic, shifted, config, ShapeOwners(shifted, config), layout)
    assert f"owner {first}" in {
        finding.subject
        for finding in findings
        if finding.check == "obstacle_map.shape_owners_differ"
    }


def test_a_shape_named_for_an_instance_whose_box_holds_it_is_found() -> None:
    """The box of an instance does not say whose shape it is: a frame holds what it surrounds."""
    frame = gf.Component()
    for corners in (
        [(0, 0), (40, 0), (40, 2), (0, 2)],
        [(0, 28), (40, 28), (40, 30), (0, 30)],
        [(0, 0), (2, 0), (2, 30), (0, 30)],
        [(38, 0), (40, 0), (40, 30), (38, 30)],
    ):
        frame.add_polygon(corners, layer=(1, 0))
    inside = gf.Component()
    inside.add_polygon([(10, 14), (30, 14), (30, 15), (10, 15)], layer=(1, 0))
    top = gf.Component()
    top.add_ref(frame).name = "frame"
    top.add_ref(inside).name = "inside"
    config = StaticObstacleMapConfig(grid_size_um=1.0, obstacle_layers=((1, 0),))
    obstacle_map = build_static_obstacle_map(top, config)
    benchmark = obstacle_map.benchmark
    assert Counter(benchmark.polygon_owners) == {"frame": 4, "inside": 1}

    def differing(owners: list[str | None]) -> list[str]:
        relabelled = replace(obstacle_map, benchmark=replace(benchmark, polygon_owners=owners))
        return [
            finding.subject
            for finding in _owner_findings(relabelled, config, ShapeOwners(relabelled, config), top)
        ]

    assert differing(list(benchmark.polygon_owners)) == []
    assert differing(["frame"] * 5) == ["owner frame", "owner inside"]


def test_two_instances_of_one_cell_stacked_in_one_place_keep_their_names() -> None:
    """The layout says the same of both but their names: each shape is read for its own."""
    cell = gf.Component()
    cell.add_polygon([(10, 14), (30, 14), (30, 15), (10, 15)], layer=(1, 0))
    top = gf.Component()
    top.add_ref(cell).name = "lower"
    top.add_ref(cell).name = "upper"
    config = StaticObstacleMapConfig(grid_size_um=1.0, obstacle_layers=((1, 0),))
    obstacle_map = build_static_obstacle_map(top, config)
    benchmark = obstacle_map.benchmark
    assert Counter(benchmark.polygon_owners) == {"lower": 1, "upper": 1}

    def differing(owners: list[str | None]) -> list[str]:
        relabelled = replace(obstacle_map, benchmark=replace(benchmark, polygon_owners=owners))
        return [
            finding.subject
            for finding in _owner_findings(relabelled, config, ShapeOwners(relabelled, config), top)
        ]

    assert differing(list(benchmark.polygon_owners)) == []
    assert differing(["lower", "lower"]) == ["owner lower", "owner upper"]


def test_a_window_that_misses_a_shape_that_blocks_is_found() -> None:
    schematic, layout, config, obstacle_map = _map_by_owners(True, clearance_um=3.0)
    owners = ShapeOwners(obstacle_map, config)
    assert owners.window_reach_um == pytest.approx(3.0 + 3 * config.grid_size_um)

    # as if the hand-off looked for shapes no further than the cells it asks about
    owners.__dict__["window_reach_um"] = 0.0

    errors = _owner_errors(schematic, layout, config, obstacle_map, owners)
    assert set(errors) == {"obstacle_map.shape_owner_out_of_reach"}
    assert errors["obstacle_map.shape_owner_out_of_reach"] == len(owners.names)

"""Stage "obstacle map": phase 1's static obstacle map of a routing session.

`check_obstacle_map` reads the `StaticObstacleMapData` of the session
(`ObstacleContext.obstacle_map`), its resolved configuration and the links
of the schematic. Cells are grid cells `(x, y)`, rectangles are
`(x_min, y_min, x_max, y_max)` in cells with both ends included; lengths
are in um.

A cell is *blocked* when it is in `blocked_cells` or under one of the
`blocked_static_rects`; the session may run without materialized rectangle
cells, so the set alone is not the blocked area. The *keep-out band* is the
`chip_boundary_rects`.

Errors (the map contradicts itself or the design):

- `obstacle_map.grid_misses_die`: the grid does not cover its own die box
- `obstacle_map.die_misses_design`: the die box does not hold the extracted
  design (polygons and ports)
- `obstacle_map.routable_box_outside_die`
- `obstacle_map.cell_outside_grid`: a blocked cell, an opened cell or a
  rectangle lies outside the grid
- `obstacle_map.obstacle_not_blocked`: a cell under the bounding box of an
  obstacle polygon is not blocked (bounding-box mode only)
- `obstacle_map.keep_out_inside_routable_box`: the keep-out band covers a
  cell whose centre is inside the routable box
- `obstacle_map.linked_port_not_extracted`: a link names a port the
  obstacle extraction does not list
- `obstacle_map.port_exit_blocked`: the cell in front of a linked port is
  off the grid, in the keep-out band, or blocked without being one of the
  port-open cells
- `obstacle_map.stats_disagree`: a count of `build_stats` is not the count
  of the data it describes (ports, port-open cells, polygons, rectangles,
  blocked cells)
- `obstacle_map.shape_owners_differ`: the map by the owners of its shapes
  (`ObstacleContext.shape_owners`) is not the map. One of: the owners
  are not one per shape; the parts of all owners, with the band beside a
  heater, are together not what the kernel holds static (its rectangles,
  or in the rasterised mode the cells under its shapes); the part a net
  is closed out of for an owner, without that band, has a cell that is
  neither static for that owner nor under a shape of it; or the shapes named for an owner are not
  the shapes the layout holds below that instance (for no owner: the
  shapes the top cell draws itself), by layer, box and number, read from
  the layout with one iterator over the hierarchy and not instance by
  instance as the owners were. The hand-off keeps a net out of the cells
  of foreign owners and refuses a port by the shapes of foreign owners;
  with a wrong part or a wrong owner it would close cells the map has
  free, open cells of a foreign shape, or measure against the net's own
  shapes
- `obstacle_map.shape_owner_out_of_reach`: a cell a net is closed out of
  for an owner lies further from all shapes of that owner than the
  window the hand-off looks for shapes in
  (`ShapeOwners.window_reach_um`): a net asking about that cell would
  not find the owner

Notes:

- `obstacle_map.routable_cell_outside_routable_box`: cells whose centre is
  outside the routable box and that the keep-out band does not cover (the
  band is rounded outward, so a cell straddling the box edge stays
  routable); one finding with the number of cells
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Callable, Collection, Mapping
from typing import Any

import klayout.db as kdb
import numpy as np
import shapely

from photonic_router.logic_checks.findings import ERROR, NOTE, Finding
from photonic_router.logic_checks.reading import schematic_links
from photonic_router.static_obstacle_builder import kernel_reads_rects, static_part

TOLERANCE_UM = 1e-6

#: `build_stats` keys and what they are compared with
_STAT_KEYS = (
    "port_count",
    "port_open_cell_count",
    "polygon_count",
    "static_box_count",
    "blocked_cell_count",
)


class _Grid:
    """The grid of an obstacle map with its masks."""

    def __init__(self, obstacle_map: Any) -> None:
        grid = obstacle_map.grid
        self.width = int(grid.width)
        self.height = int(grid.height)
        self.size_um = float(grid.grid_size_um)
        self.origin_x, self.origin_y = (float(value) for value in grid.origin)
        self.outside: list[str] = []
        self.blocked = self._mask(obstacle_map.blocked_cells, obstacle_map.blocked_static_rects)
        self.opened = self._mask(obstacle_map.port_open_cells, ())
        self.keep_out = self._mask((), obstacle_map.chip_boundary_rects)

    def _mask(self, cells: Any, rects: Any) -> np.ndarray:
        mask = np.zeros((self.width, self.height), dtype=bool)
        for x, y in cells:
            if self.contains((x, y)):
                mask[x, y] = True
            else:
                self.outside.append(f"cell ({x}, {y})")
        for x_min, y_min, x_max, y_max in rects:
            if self.contains((x_min, y_min)) and self.contains((x_max, y_max)):
                mask[x_min : x_max + 1, y_min : y_max + 1] = True
            else:
                self.outside.append(f"rectangle ({x_min}, {y_min}, {x_max}, {y_max})")
        return mask

    def contains(self, cell: tuple[int, int]) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def cell_at(self, x_um: float, y_um: float) -> tuple[int, int]:
        """The cell that holds a point; a point on a cell edge belongs to the upper cell."""
        return (
            math.floor((x_um - self.origin_x) / self.size_um),
            math.floor((y_um - self.origin_y) / self.size_um),
        )

    @property
    def extent(self) -> tuple[float, float, float, float]:
        return (
            self.origin_x,
            self.origin_y,
            self.origin_x + self.width * self.size_um,
            self.origin_y + self.height * self.size_um,
        )


def check_obstacle_map(
    schematic: Any,
    obstacle_map: Any,
    config: Any,
    shape_owners: Any = None,
    layout: Any = None,
) -> list[Finding]:
    """The statements about one session's static obstacle map.

    `config` is the resolved `StaticObstacleMapConfig` the map was built
    with (`ObstacleContext.resolved_obstacle_config`), `shape_owners` the
    map by the owners of its shapes (`ObstacleContext.shape_owners`);
    without it the statements about the owners are not made. `layout` is
    the placed layout the map was built from; without it the owners are
    not compared with the shapes the layout holds below each instance.
    """
    grid = _Grid(obstacle_map)
    findings = [
        Finding("obstacle_map.cell_outside_grid", ERROR, subject) for subject in grid.outside
    ]
    findings.extend(_box_findings(obstacle_map, grid))
    if str(config.obstacle_mode) == "bounding_boxes":
        findings.extend(_unblocked_obstacles(obstacle_map, grid))
    if shape_owners is not None:
        findings.extend(_owner_findings(obstacle_map, config, shape_owners, layout))
    findings.extend(_keep_out_findings(obstacle_map, grid))
    findings.extend(_port_findings(schematic, obstacle_map, grid))
    findings.extend(_stats_findings(obstacle_map, grid))
    return findings


def _box_findings(obstacle_map: Any, grid: _Grid) -> list[Finding]:
    findings: list[Finding] = []
    die = tuple(float(value) for value in obstacle_map.grid.die_bbox)
    if not _box_holds(grid.extent, die):
        findings.append(
            Finding("obstacle_map.grid_misses_die", ERROR, "grid", f"{grid.extent} / {die}")
        )
    design = tuple(float(value) for value in obstacle_map.benchmark.bbox)
    if not _box_holds(die, design):
        findings.append(
            Finding("obstacle_map.die_misses_design", ERROR, "die", f"{die} / {design}")
        )
    routable = obstacle_map.routable_bbox
    if routable is not None and not _box_holds(die, tuple(float(v) for v in routable)):
        findings.append(
            Finding("obstacle_map.routable_box_outside_die", ERROR, "die", f"{die} / {routable}")
        )
    return findings


def _unblocked_obstacles(obstacle_map: Any, grid: _Grid) -> list[Finding]:
    findings: list[Finding] = []
    for index, polygon in enumerate(obstacle_map.benchmark.polygons):
        xs = [float(point[0]) for point in polygon]
        ys = [float(point[1]) for point in polygon]
        low = grid.cell_at(min(xs), min(ys))
        # the upper edge of the box belongs to the cell below it
        high = grid.cell_at(max(xs) - TOLERANCE_UM, max(ys) - TOLERANCE_UM)
        x_min, y_min = max(low[0], 0), max(low[1], 0)
        if not grid.blocked[x_min : high[0] + 1, y_min : high[1] + 1].all():
            findings.append(
                Finding(
                    "obstacle_map.obstacle_not_blocked",
                    ERROR,
                    f"polygon {index}",
                    f"cells ({x_min}, {y_min})..({high[0]}, {high[1]})",
                )
            )
    return findings


def _owner_findings(
    obstacle_map: Any, config: Any, shape_owners: Any, layout: Any
) -> list[Finding]:
    """The statements about the map by the owners of its shapes, in every obstacle mode.

    The parts of all owners with the band beside a heater are together
    what the kernel holds static. The part a net is closed out of, without
    that band, lies in the part with it and within the reach of the
    window the hand-off looks for shapes in. And the owner of a shape is
    the instance the layout holds it below, read from the layout a second
    way (`_layout_shapes_by_owner`).
    """
    polygons = obstacle_map.benchmark.polygons
    owners = tuple(shape_owners.owners)
    if not owners:
        # shapes that were not extracted from a layout name no owner: no cell is foreign
        return []
    if len(owners) != len(polygons):
        return [
            Finding(
                "obstacle_map.shape_owners_differ",
                ERROR,
                "shape owners",
                f"{len(owners)} owners for {len(polygons)} shapes of the map",
            )
        ]
    findings: list[Finding] = []
    as_rects = kernel_reads_rects(obstacle_map)
    whole = static_part(obstacle_map, as_rects=as_rects)
    with_band = {
        owner: shape_owners.static_part_of(owner, heater_band=True) for owner in shape_owners.names
    }
    rects_of_parts = Counter(rect for part in with_band.values() for rect in part.static_rects)
    rects_of_map = Counter(tuple(int(value) for value in rect) for rect in whole.static_rects)
    cells_of_parts = frozenset().union(*(part.static_cells for part in with_band.values()))
    if rects_of_parts != rects_of_map or cells_of_parts != whole.static_cells:
        findings.append(
            Finding(
                "obstacle_map.shape_owners_differ",
                ERROR,
                "static cells",
                f"{sum((rects_of_map - rects_of_parts).values())} rectangle(s) and "
                f"{len(whole.static_cells - cells_of_parts)} cell(s) the kernel holds static "
                "are in no owner's part; "
                f"{sum((rects_of_parts - rects_of_map).values())} rectangle(s) and "
                f"{len(cells_of_parts - whole.static_cells)} cell(s) of the parts are not static",
            )
        )
    rule = {owner: shape_owners.static_part_of(owner) for owner in shape_owners.names}
    for owner, part in rule.items():
        beyond = _cells_of_a_part_outside_another(part, with_band[owner])
        if beyond:
            findings.append(
                Finding(
                    "obstacle_map.shape_owners_differ",
                    ERROR,
                    f"owner {owner}",
                    f"{beyond} cell(s) a net is closed out of for it are not blocked for it",
                )
            )
    boxes = np.asarray(
        [
            (
                min(point[0] for point in polygon),
                min(point[1] for point in polygon),
                max(point[0] for point in polygon),
                max(point[1] for point in polygon),
            )
            for polygon in polygons
        ],
        dtype=float,
    ).reshape(-1, 4)
    if layout is not None:
        findings.extend(_owners_the_layout_names_otherwise(obstacle_map, config, layout, boxes))
    findings.extend(_static_cells_out_of_reach(obstacle_map, shape_owners, rule, boxes))
    return findings


def _cells_in(rects: Any, cells: Any) -> set[tuple[int, int]]:
    return set(cells) | {
        (x, y)
        for x_min, y_min, x_max, y_max in rects
        for x in range(x_min, x_max + 1)
        for y in range(y_min, y_max + 1)
    }


def _cells_of_a_part_outside_another(part: Any, other: Any) -> int:
    """How many static cells of `part` are neither static in `other` nor under a shape of it.

    The rasterised map of a circuit with a heater shape hands the kernel
    its rectangles alone, the bands beside the heaters, while the cells
    under its waveguides are blocked in the map (`kernel_reads_rects`):
    they count as the owner's as well.
    """
    if part.static_cells == other.static_cells and Counter(part.static_rects) == Counter(
        other.static_rects
    ):
        return 0
    return len(
        _cells_in(part.static_rects, part.static_cells)
        - _cells_in(other.static_rects, other.static_cells)
        - _cells_in(other.raw_rects, other.raw_cells)
    )


def _instance_key(instance: kdb.Instance) -> tuple[int, str, int]:
    return (instance.cell_index, str(instance.dcplx_trans), instance.prop_id)


def _names_of_the_instances(layout: Any) -> Callable[[kdb.Instance], str]:
    """A function from an instance of the top cell, as the shape iterator gives it, to its name."""
    # by what the layout says of an instance; several only where instances are stacked alike
    placed_by_key: dict[tuple[int, str, int], list[tuple[kdb.Instance, str]]] = {}
    for placed in layout.insts:
        instance = placed.instance
        placed_by_key.setdefault(_instance_key(instance), []).append((instance, str(placed.name)))

    def name_of(instance: kdb.Instance) -> str:
        candidates = placed_by_key.get(_instance_key(instance), ())
        if len(candidates) == 1:
            return candidates[0][1]
        for candidate, name in candidates:
            if candidate == instance:
                return name
        # an instance the layout does not list: an owner the map cannot have
        return f"<instance of cell {instance.cell_index} that the layout does not list>"

    return name_of


def _layout_shapes_by_owner(
    layout: Any, layers: Collection[tuple[int, int]], *, as_boxes: bool
) -> Counter[tuple[str | None, tuple[int, int], tuple[int, int, int, int]]]:
    """Every shape the layout holds on `layers`: its top-level instance, its layer and its box.

    Read with one iterator over the whole hierarchy of the top cell, which
    gives a shape with the instances it lies below: not the instance by
    instance reading of `gds.instance_shapes`, which the map's owners come
    from. The owner is the name of the first instance on the way down to
    the shape, None for a shape of the top cell; the box is in database
    units. `as_boxes` is whether the map holds a shape as its bounding
    box, as it does in the bounding-box mode; otherwise a shape with fewer
    than three points is none, as for the map.
    """
    kdb_layout = layout.kcl.layout
    # the iterator reads the sorted instance lists of a layout that is up to date
    kdb_layout.update()
    name_of = _names_of_the_instances(layout)
    found: Counter[tuple[str | None, tuple[int, int], tuple[int, int, int, int]]] = Counter()
    for layer in layers:
        layer_index = kdb_layout.find_layer(layer[0], layer[1])
        if layer_index is None:
            continue
        shapes = kdb.RecursiveShapeIterator(
            kdb_layout, kdb_layout.cell(layout.cell_index()), layer_index
        )
        while not shapes.at_end():
            polygon = shapes.shape().polygon
            if polygon is not None:
                polygon = polygon.transformed(shapes.trans())
                if as_boxes or polygon.num_points_hull() >= 3:
                    way = shapes.path()
                    owner = name_of(way[0].inst()) if way else None
                    box = polygon.bbox()
                    found[(owner, layer, (box.left, box.bottom, box.right, box.top))] += 1
            shapes.next()
    return found


def _owners_the_layout_names_otherwise(
    obstacle_map: Any, config: Any, layout: Any, boxes: np.ndarray
) -> list[Finding]:
    """One finding per owner whose shapes in the map are not the ones the layout holds below it.

    Compared are, per owner, the shapes by layer and box, with their
    number: for an instance the shapes below it, for no owner the shapes
    the top cell draws itself.
    """
    benchmark = obstacle_map.benchmark
    dbu = float(layout.kcl.dbu)
    in_dbu = np.rint(boxes / dbu).astype(np.int64).tolist()
    of_the_map = Counter(
        (owner, (int(layer[0]), int(layer[1])), tuple(box))
        for owner, layer, box in zip(
            benchmark.polygon_owners, benchmark.polygon_layers, in_dbu, strict=True
        )
    )
    layers = {layer for _owner, layer, _box in of_the_map}
    for layer in getattr(config, "obstacle_layers", None) or ():
        if isinstance(layer, (tuple, list)) and len(layer) == 2:
            layers.add((int(layer[0]), int(layer[1])))
    of_the_layout = _layout_shapes_by_owner(
        layout, sorted(layers), as_boxes=str(config.obstacle_mode) == "bounding_boxes"
    )
    map_only = of_the_map - of_the_layout
    layout_only = of_the_layout - of_the_map
    count_in_map = Counter(benchmark.polygon_owners)
    count_in_layout: Counter[str | None] = Counter()
    for (owner, _layer, _box), count in of_the_layout.items():
        count_in_layout[owner] += count
    differing: Counter[str | None] = Counter()
    for (owner, _layer, _box), count in (map_only + layout_only).items():
        differing[owner] += count
    findings: list[Finding] = []
    for owner in sorted(differing, key=lambda name: (name is not None, str(name))):
        whose = "the top cell" if owner is None else f"instance {owner}"
        findings.append(
            Finding(
                "obstacle_map.shape_owners_differ",
                ERROR,
                f"owner {owner}",
                f"the layout holds {count_in_layout[owner]} shape(s) of {whose}, the map names "
                f"{count_in_map[owner]}; {sum(c for (o, _l, _b), c in map_only.items() if o == owner)} "
                "of the map's are not the layout's",
            )
        )
    return findings


def _static_cells_out_of_reach(
    obstacle_map: Any, shape_owners: Any, parts: Mapping[Any, Any], boxes: np.ndarray
) -> list[Finding]:
    """One finding per owner with a static cell no window of the hand-off would find it for."""
    grid = obstacle_map.grid
    size = float(grid.grid_size_um)
    origin_x, origin_y = float(grid.origin[0]), float(grid.origin[1])
    reach = float(shape_owners.window_reach_um)
    findings: list[Finding] = []
    for owner, part in parts.items():
        static = np.asarray(
            [*part.static_rects, *((x, y, x, y) for x, y in part.static_cells)], dtype=float
        ).reshape(-1, 4)
        if not len(static):
            continue
        own = boxes[shape_owners.shapes_of(owner)]
        # a window around cells reaches `reach` beyond them: it holds a shape whose box,
        # widened by `reach`, touches the cells; asked here is the stronger "covers them"
        widened: Any = shapely.box(
            own[:, 0] - reach, own[:, 1] - reach, own[:, 2] + reach, own[:, 3] + reach
        )
        cells: Any = shapely.box(
            origin_x + static[:, 0] * size,
            origin_y + static[:, 1] * size,
            origin_x + (static[:, 2] + 1) * size,
            origin_y + (static[:, 3] + 1) * size,
        )
        covered = np.unique(shapely.STRtree(widened).query(cells, predicate="covered_by")[0])
        missed = len(static) - len(covered)
        if missed:
            findings.append(
                Finding(
                    "obstacle_map.shape_owner_out_of_reach",
                    ERROR,
                    f"owner {owner}",
                    f"{missed} static rectangle(s) or cell(s) further than {reach:g} um "
                    "from every shape of it",
                )
            )
    return findings


def _keep_out_findings(obstacle_map: Any, grid: _Grid) -> list[Finding]:
    routable = obstacle_map.routable_bbox
    if routable is None:
        return []
    centres_x = grid.origin_x + (np.arange(grid.width) + 0.5) * grid.size_um
    centres_y = grid.origin_y + (np.arange(grid.height) + 0.5) * grid.size_um
    inside = np.outer(
        (centres_x >= routable[0]) & (centres_x <= routable[2]),
        (centres_y >= routable[1]) & (centres_y <= routable[3]),
    )
    findings: list[Finding] = []
    covered_inside = int((grid.keep_out & inside).sum())
    if covered_inside:
        findings.append(
            Finding(
                "obstacle_map.keep_out_inside_routable_box",
                ERROR,
                "keep-out band",
                f"{covered_inside} cell(s)",
            )
        )
    free_outside = int((~grid.keep_out & ~inside).sum())
    if free_outside:
        findings.append(
            Finding(
                "obstacle_map.routable_cell_outside_routable_box",
                NOTE,
                "keep-out band",
                f"{free_outside} cell(s)",
            )
        )
    return findings


def _port_findings(schematic: Any, obstacle_map: Any, grid: _Grid) -> list[Finding]:
    findings: list[Finding] = []
    ports = {str(port.name): port for port in obstacle_map.benchmark.ports}
    for net, first, second in schematic_links(schematic):
        for end in (first, second):
            port = ports.get(end)
            if port is None or port.orientation is None:
                findings.append(Finding("obstacle_map.linked_port_not_extracted", ERROR, net, end))
                continue
            angle = math.radians(float(port.orientation))
            ahead = grid.cell_at(
                float(port.position[0]) + round(math.cos(angle)) * grid.size_um,
                float(port.position[1]) + round(math.sin(angle)) * grid.size_um,
            )
            reason = _exit_block(grid, ahead)
            if reason is not None:
                findings.append(
                    Finding("obstacle_map.port_exit_blocked", ERROR, end, f"{ahead}: {reason}")
                )
    return findings


def _exit_block(grid: _Grid, cell: tuple[int, int]) -> str | None:
    if not grid.contains(cell):
        return "off the grid"
    if grid.keep_out[cell]:
        return "in the keep-out band"
    if grid.blocked[cell] and not grid.opened[cell]:
        return "blocked and not opened"
    return None


def _stats_findings(obstacle_map: Any, grid: _Grid) -> list[Finding]:
    stats = obstacle_map.build_stats
    if not isinstance(stats, dict):
        return []
    actual = {
        "port_count": len(obstacle_map.benchmark.ports),
        "port_open_cell_count": len(obstacle_map.port_open_cells),
        "polygon_count": len(obstacle_map.benchmark.polygons),
        "static_box_count": len(obstacle_map.blocked_static_rects),
        "blocked_cell_count": int(grid.blocked.sum()),
    }
    return [
        Finding(
            "obstacle_map.stats_disagree",
            ERROR,
            key,
            f"build_stats says {stats[key]}, the map has {actual[key]}",
        )
        for key in _STAT_KEYS
        if key in stats and int(stats[key]) != actual[key]
    ]


def _box_holds(outer: tuple[float, ...], inner: tuple[float, ...]) -> bool:
    return (
        outer[0] <= inner[0] + TOLERANCE_UM
        and outer[1] <= inner[1] + TOLERANCE_UM
        and outer[2] >= inner[2] - TOLERANCE_UM
        and outer[3] >= inner[3] - TOLERANCE_UM
    )

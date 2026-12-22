"""Whose shape a static obstacle is, and the cells a net keeps closed for the shapes of others.

The static obstacle map knows no owner: it blocks cells for every shape,
and the hand-off opens cells in that blocked area for a net around its two
ports (the lane of a port, the cell a route starts in, the cells of an
endpoint bump). An opened cell passes any static blockage in the kernel,
so what is opened decides how close a route may come to a shape near a
port.

`ShapeOwners` answers the two questions the map cannot.

Which of some cells are static because of a shape of an instance that is
neither end of the net (`cells_at_foreign_shapes`): those cells are not
opened (`handoff.states_and_openings`), the cells of the straight approach
to a port excepted. There is no rule of its own for
that. The shapes of the map come with the instance each belongs to
(`ExtractedBenchmark.polygon_owners`), and the part of the map that one
instance makes is built by the call that built the map, for the shapes of
that instance alone (`static_obstacle_builder.static_part_of_shapes`): the
obstacle mode, the clearance and its metric are whatever the map uses. The
band the map keeps beside a heater (`heater_clearance_um`) is left out: a
heater counts with its shape, as every shape does, and a clearance of its
own at heaters is issue 217. A part is built when a net first asks near
its instance, and kept.

And whether a route lies on a foreign shape where it starts, from a port
one straight move on, wherever it is realised (`certainly_lies_on`; a
fan-out stub, which is laid as it stands, `lies_on`): such a port is
refused. That is measured on the shapes of the layout themselves, in um,
against the area the verifier lets a realised route lie on a shape, so it
does not depend on the grid or on the obstacle mode. No port is refused
for a distance: the verifier reports that on the realised route.
"""

from __future__ import annotations

import math
from collections.abc import Collection, Iterable, Sequence
from dataclasses import dataclass
from functools import cached_property
from itertools import chain
from operator import itemgetter
from typing import Any, NamedTuple

import klayout.db as kdb
import numpy as np
import shapely
import shapely.affinity
from shapely.geometry.base import BaseGeometry

from photonic_router.gds.foreign_distance import MIN_OBSTACLE_OVERLAP_AREA_UM2, shapely_polygon_um
from photonic_router.gds.instance_shapes import Layer, region_below, top_cell_layer_region
from photonic_router.static_obstacle_builder import (
    GridCell,
    GridRect,
    StaticObstacleMapConfig,
    StaticObstacleMapData,
    StaticPart,
    static_part_of_shapes,
)

Cell = GridCell

#: a group of cells wider than this is asked about in tiles of `_TILE_CELLS`
#: cells a side, so that no window holds the shapes of half a chip
_WIDE_GROUP_CELLS = 256
_TILE_CELLS = 128
#: cells added to the clearances for the window a group looks for shapes in;
#: `logic_checks.obstacle_map` holds that no shape that makes a cell near a
#: port static is missed by it
_WINDOW_SLACK_CELLS = 3

_X = itemgetter(0)
_Y = itemgetter(1)


def _boxes_um(polygons: Sequence[Sequence[tuple[float, float]]]) -> np.ndarray:
    """Per polygon its box x_min, y_min, x_max, y_max, as an array of n rows."""
    if len({len(polygon) for polygon in polygons}) == 1:
        # all of one length, as the boxes of the bounding-box mode are: one array
        points = np.asarray(polygons, dtype=float)
        return np.concatenate([points.min(axis=1), points.max(axis=1)], axis=1)
    return np.asarray(
        [
            (
                min(map(_X, polygon)),
                min(map(_Y, polygon)),
                max(map(_X, polygon)),
                max(map(_Y, polygon)),
            )
            for polygon in polygons
        ],
        dtype=float,
    ).reshape(-1, 4)


class Slice(NamedTuple):
    """A stretch of the line of a port, widened by the margin a realised route has there, in um.

    A route that passes the stretch lies in the slice, wherever it is
    realised (`handoff.most_a_start_leaves_its_line_um`).
    """

    ring_um: tuple[tuple[float, float], ...]
    """Four corners: the near and the far one to the left of the line, then
    the far and the near one to the right."""
    margin_um: float
    """How far an edge of the route may lie beside the straight edge in this slice."""

    def frame(self) -> tuple[tuple[float, float], float, float]:
        """The unit vector along the line, the length of the slice and half its width."""
        (near_x, near_y), (far_x, far_y), (right_x, right_y) = self.ring_um[:3]
        length_um = math.hypot(far_x - near_x, far_y - near_y)
        half_um = math.hypot(right_x - far_x, right_y - far_y) / 2.0
        return ((far_x - near_x) / length_um, (far_y - near_y) / length_um), length_um, half_um

    def spare_um2(self) -> float:
        """The area of the slice a route that passes it need not cover."""
        return 2.0 * self.margin_um * self.frame()[1]

    def core(self) -> shapely.Polygon | None:
        """The part of the slice every route that passes it covers: what the margin leaves of
        the width of a route on both sides of the line. None where it leaves nothing."""
        (way_x, way_y), _length_um, half_um = self.frame()
        cut_um = 2.0 * self.margin_um
        if cut_um >= half_um:
            return None
        near_left, far_left, far_right, near_right = self.ring_um
        return shapely.Polygon(
            (
                (near_left[0] + way_y * cut_um, near_left[1] - way_x * cut_um),
                (far_left[0] + way_y * cut_um, far_left[1] - way_x * cut_um),
                (far_right[0] - way_y * cut_um, far_right[1] + way_x * cut_um),
                (near_right[0] - way_y * cut_um, near_right[1] + way_x * cut_um),
            )
        )

    def certainly_covered_um2(self, shapes: Sequence[BaseGeometry]) -> float:
        """The area of `shapes` that lies under a route for certain where it passes the slice.

        The larger of two lower bounds. Across the line a route covers
        its width of the width of the slice, which is wider by twice the
        margin; so where the shapes cover `c` um of a cross-section of
        the slice, at least `c - 2 * margin` of that lie under the
        route. Added up along the line: the area of the shapes in the
        slice less twice the margin times the length of the line they
        lie beside. And what of the shapes lies in the core is under the
        route as it is.
        """
        ring = shapely.Polygon(self.ring_um)
        (way_x, way_y), _length_um, _half_um = self.frame()
        area = 0.0
        beside: list[tuple[float, float]] = []
        for shape in shapes:
            covered = ring.intersection(shape)
            if covered.is_empty or covered.area <= 0.0:
                continue
            area += float(covered.area)
            for part in shapely.get_parts(covered):
                along = shapely.affinity.rotate(
                    part, -math.degrees(math.atan2(way_y, way_x)), origin=(0.0, 0.0)
                ).bounds
                beside.append((along[0], along[2]))
        if area <= 0.0:
            return 0.0
        along_um, reached = 0.0, -math.inf
        for near, far in sorted(beside):
            along_um += max(0.0, far - max(near, reached))
            reached = max(reached, far)
        core = self.core()
        in_the_core = (
            0.0 if core is None else math.fsum(core.intersection(shape).area for shape in shapes)
        )
        return max(area - 2.0 * self.margin_um * along_um, in_the_core)


@dataclass(frozen=True)
class PieceAtAForeignShape:
    """Why a piece of a route is not allowed where it lies.

    `owner` is the instance of the shape, None for a shape the top cell
    draws; `overlap_um2` the area of the piece on foreign shapes of
    `layer`.
    """

    owner: str | None
    overlap_um2: float
    layer: Layer


def box_of_cells(cells: Collection[Cell]) -> tuple[int, int, int, int] | None:
    """The smallest and the largest column and row of `cells`: x_min, y_min, x_max, y_max."""
    count = len(cells)
    if not count:
        return None
    flat = np.fromiter(chain.from_iterable(cells), dtype=np.int64, count=2 * count)
    x, y = flat[0::2], flat[1::2]
    return int(x.min()), int(y.min()), int(x.max()), int(y.max())


class _Asked:
    """Cells that are asked about: their columns and rows as two arrays, and the cells themselves.

    The list of the cells of a group is put together when it is first
    read: most groups are settled by their box alone.
    """

    def __init__(
        self, source: list[Cell], indices: np.ndarray | None, x: np.ndarray, y: np.ndarray
    ) -> None:
        self._source = source
        self._indices = indices
        self.x = x
        self.y = y

    @classmethod
    def of(cls, cells: Iterable[Cell]) -> _Asked:
        cell_list = list(cells)
        count = len(cell_list)
        flat = np.fromiter(chain.from_iterable(cell_list), dtype=np.int64, count=2 * count)
        return cls(cell_list, None, flat[0::2], flat[1::2])

    def __len__(self) -> int:
        return len(self.x)

    @cached_property
    def cells(self) -> list[Cell]:
        """The cells, in the order of `x` and `y`."""
        if self._indices is None:
            return self._source
        return [self._source[index] for index in self._indices.tolist()]

    def take(self, chosen: np.ndarray) -> _Asked:
        """The cells at the indices, or under the mask, `chosen`."""
        indices = np.flatnonzero(chosen) if chosen.dtype == bool else chosen
        of_source = indices if self._indices is None else self._indices[indices]
        return _Asked(self._source, of_source, self.x[indices], self.y[indices])

    def box(self) -> tuple[int, int, int, int]:
        """The smallest and the largest column and row: x_min, y_min, x_max, y_max."""
        return int(self.x.min()), int(self.y.min()), int(self.x.max()), int(self.y.max())


class _PartOfAnOwner:
    """The static cells of one owner's shapes, ready to be asked about cells; the answer is a mask."""

    def __init__(self, part: StaticPart) -> None:
        self._static_rects = _as_array(part.static_rects)
        self._static_cells = part.static_cells

    def static(self, asked: _Asked) -> np.ndarray:
        """Which of the cells the map holds static for these shapes."""
        return _in_rects(asked, self._static_rects) | _in_cells(asked, self._static_cells)


def _as_array(rects: Collection[GridRect]) -> np.ndarray:
    return np.asarray(list(rects), dtype=np.int64).reshape(-1, 4)


def _in_cells(asked: _Asked, cell_set: frozenset[Cell]) -> np.ndarray:
    count = len(asked)
    if not cell_set:
        return np.zeros(count, dtype=bool)
    return np.fromiter((cell in cell_set for cell in asked.cells), dtype=bool, count=count)


def _in_rects(asked: _Asked, rects: np.ndarray) -> np.ndarray:
    """Which of the cells lie inside one of `rects`, both ends of a rectangle included."""
    count = len(asked)
    if not len(rects) or not count:
        return np.zeros(count, dtype=bool)
    x_min, y_min, x_max, y_max = asked.box()
    near = rects[
        (rects[:, 0] <= x_max)
        & (rects[:, 2] >= x_min)
        & (rects[:, 1] <= y_max)
        & (rects[:, 3] >= y_min)
    ]
    if not len(near):
        return np.zeros(count, dtype=bool)
    x = asked.x[:, None]
    y = asked.y[:, None]
    inside: np.ndarray = (
        (x >= near[None, :, 0])
        & (x <= near[None, :, 2])
        & (y >= near[None, :, 1])
        & (y <= near[None, :, 3])
    ).any(axis=1)
    return inside


class ShapeOwners:
    """The static obstacle map by the instance each of its shapes belongs to.

    Built from the map and the configuration it was built with, and for the
    question about the start of a route from the layout the map was
    extracted from and the layer of the routes. A map whose shapes name no
    owners (geometry that was not extracted from a layout) has no foreign
    shape, and neither has `ShapeOwners.empty()`.
    """

    def __init__(
        self,
        obstacle_map: StaticObstacleMapData | None,
        config: StaticObstacleMapConfig | None,
        layout: Any = None,
        route_layer: Layer | None = None,
    ) -> None:
        self._map = obstacle_map
        self._config = config
        self._layout = layout
        self._route_layer = route_layer
        owners: list[str | None] = []
        if obstacle_map is not None and config is not None:
            owners = list(obstacle_map.benchmark.polygon_owners)
        #: per shape of the map's benchmark, the instance it belongs to
        self.owners: tuple[str | None, ...] = tuple(owners)
        #: the owners once each, in the order of their first shape
        self.names: tuple[str | None, ...] = tuple(dict.fromkeys(owners))
        number_of = {name: number for number, name in enumerate(self.names)}
        self._number_of = number_of
        self._number_by_shape = np.asarray([number_of[owner] for owner in owners], dtype=np.int64)
        self._parts: dict[str | None, _PartOfAnOwner] = {}
        self._shapes_um: dict[str | None, dict[Layer, list[shapely.Polygon]]] = {}
        self._shape_index: dict[tuple[str | None, Layer], shapely.STRtree | None] = {}

    @classmethod
    def empty(cls) -> ShapeOwners:
        """The owners of a layout without a static shape."""
        return cls(None, None)

    @cached_property
    def _shape_indices_by_owner(self) -> dict[str | None, list[int]]:
        by_owner: dict[str | None, list[int]] = {}
        for index, owner in enumerate(self.owners):
            by_owner.setdefault(owner, []).append(index)
        return by_owner

    @cached_property
    def _tree(self) -> shapely.STRtree:
        """The shapes as their boxes in um, for the search by a window."""
        assert self._map is not None
        boxes = _boxes_um(self._map.benchmark.polygons)
        # `shapely.box` of arrays gives an array of boxes; its annotation says one polygon
        geometries: Any = shapely.box(boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3])
        return shapely.STRtree(geometries)

    @cached_property
    def window_reach_um(self) -> float:
        """How far around a group of cells a shape is looked for.

        Further than any shape is widened: the map's clearance and
        `_WINDOW_SLACK_CELLS` cells for the rounding to cells. It bounds
        the search for shapes and is not the rule: what a shape blocks is
        what its part of the map says.
        """
        assert self._map is not None and self._config is not None
        clearance_um = max(0.0, float(self._config.clearance_um))
        return clearance_um + _WINDOW_SLACK_CELLS * float(self._map.grid.grid_size_um)

    def _owners_in_window(
        self, x_min: float, y_min: float, x_max: float, y_max: float
    ) -> list[str | None]:
        """The owners of the shapes whose box meets the window, in um; by their first shape."""
        numbers = np.unique(
            self._number_by_shape[self._tree.query(shapely.box(x_min, y_min, x_max, y_max))]
        )
        return [self.names[number] for number in numbers.tolist()]

    def owners_near(self, box: tuple[int, int, int, int]) -> list[str | None]:
        """The owners of the shapes within `window_reach_um` of a box of cells.

        `box` is x_min, y_min, x_max, y_max in cells, both ends included
        (`box_of_cells`). In the order of their first shape in the map's
        benchmark.
        """
        if not self.owners:
            return []
        return self._owners_in_window(*self.window_um(box))

    def window_um(self, box: tuple[int, int, int, int]) -> tuple[float, float, float, float]:
        """The window a box of cells is asked about in: the box widened by `window_reach_um`, in um."""
        assert self._map is not None
        grid = self._map.grid
        size = float(grid.grid_size_um)
        reach = self.window_reach_um
        return (
            float(grid.origin[0]) + box[0] * size - reach,
            float(grid.origin[1]) + box[1] * size - reach,
            float(grid.origin[0]) + (box[2] + 1) * size + reach,
            float(grid.origin[1]) + (box[3] + 1) * size + reach,
        )

    def owner_numbers_near(
        self, boxes: Sequence[tuple[int, int, int, int]]
    ) -> list[frozenset[int]]:
        """Per box of cells the owners, as numbers, of the shapes in its window.

        One query of the index of the shapes for all boxes;
        `foreign_among` reads an answer for a net.
        """
        if not self.owners or not boxes:
            return [frozenset()] * len(boxes)
        windows = np.asarray([self.window_um(box) for box in boxes], dtype=float)
        asked, shapes = self._tree.query(
            shapely.box(windows[:, 0], windows[:, 1], windows[:, 2], windows[:, 3])
        )
        numbers: list[set[int]] = [set() for _box in boxes]
        for box, number in np.unique(
            np.stack([asked, self._number_by_shape[shapes]], axis=1), axis=0
        ).tolist():
            numbers[box].add(number)
        return [frozenset(found) for found in numbers]

    def foreign_among(self, numbers: frozenset[int], own: Collection[str]) -> bool:
        """Whether an answer of `owner_numbers_near` holds an owner that is not in `own`."""
        return bool(numbers) and not numbers <= {self._number_of.get(name) for name in own}

    def shapes_of(self, owner: str | None) -> list[int]:
        """The shapes of `owner`, as indices into the map's benchmark."""
        return self._shape_indices_by_owner[owner]

    def static_part_of(self, owner: str | None, *, heater_band: bool = False) -> StaticPart:
        """The part of the map the shapes of `owner` make, built by the call that built the map.

        Without the band beside a heater it is what a net keeps closed for
        `owner`; with it, what the kernel holds static for `owner`.
        """
        assert self._map is not None and self._config is not None
        return static_part_of_shapes(
            self._map, self._config, self.shapes_of(owner), heater_band=heater_band
        )

    def part_of(self, owner: str | None) -> _PartOfAnOwner:
        """`static_part_of(owner)` ready to be asked about cells; built at the first call."""
        part = self._parts.get(owner)
        if part is None:
            part = _PartOfAnOwner(self.static_part_of(owner))
            self._parts[owner] = part
        return part

    def cells_at_foreign_shapes(
        self,
        cells: Collection[Cell],
        own: Collection[str],
        *,
        box: tuple[int, int, int, int] | None = None,
    ) -> dict[Cell, str | None]:
        """Those of `cells` that the map holds static for a foreign shape, each with an owner of one.

        Foreign is the shape of an instance that is not in `own`, and a
        shape the top cell draws (owner None). A net with the instances
        `own` at its ends does not open these cells.

        `cells` are the cells of one port: the shapes are looked for in a
        window around them, and one window over the cells of both ports of
        a net would hold every shape between them. `box` is their box when
        the caller has it (`box_of_cells`). When no shape of a foreign
        owner lies in the window, which one query of the index of the
        shapes says, nothing else is computed. Cells wider than
        `_WIDE_GROUP_CELLS` are asked about in tiles.
        """
        if not self.owners or not cells:
            return {}
        if box is None:
            box = box_of_cells(cells)
            assert box is not None
        wide = max(box[2] - box[0], box[3] - box[1]) >= _WIDE_GROUP_CELLS
        groups: list[tuple[_Asked, list[str | None]]] = []
        if not wide:
            foreign = self._foreign_near(box, own)
            if not foreign:
                # the common case: around this port stand the net's own instances alone
                return {}
            groups.append((_Asked.of(cells), foreign))
        else:
            for group in _tiles_of(_Asked.of(cells)):
                foreign = self._foreign_near(group.box(), own)
                if foreign:
                    groups.append((group, foreign))
        owner_by_cell: dict[Cell, str | None] = {}
        for group, foreign in groups:
            for owner in foreign:
                for index in np.flatnonzero(self.part_of(owner).static(group)).tolist():
                    owner_by_cell.setdefault(group.cells[index], owner)
        return owner_by_cell

    def _foreign_near(
        self, box: tuple[int, int, int, int], own: Collection[str]
    ) -> list[str | None]:
        return [owner for owner in self.owners_near(box) if owner is None or owner not in own]

    # -- the start of a route at a port ----------------------------------------

    @cached_property
    def _instances_by_name(self) -> dict[str, list[kdb.Instance]]:
        by_name: dict[str, list[kdb.Instance]] = {}
        for placed in self._layout.insts:
            by_name.setdefault(str(placed.name), []).append(placed.instance)
        return by_name

    def shapes_um_of(self, owner: str | None) -> dict[Layer, list[shapely.Polygon]]:
        """The shapes of `owner` in the layout, merged per layer, as polygons in um.

        The layers are the obstacle layers on which the map has a shape of
        `owner`. Read from the layout, not from the map: in the default
        obstacle mode the map keeps the bounding box of a shape alone.
        """
        shapes = self._shapes_um.get(owner)
        if shapes is not None:
            return shapes
        assert self._map is not None
        layout = self._layout.kcl.layout
        dbu = float(self._layout.kcl.dbu)
        layers = self._map.benchmark.polygon_layers
        shapes = {}
        for layer in dict.fromkeys(layers[index] for index in self.shapes_of(owner)):
            if owner is None:
                region = top_cell_layer_region(self._layout, layer)
            else:
                region = kdb.Region()
                layer_index = layout.find_layer(layer[0], layer[1])
                for instance in self._instances_by_name.get(owner, ()):
                    region += region_below(layout, instance, layer_index)
            shapes[layer] = [shapely_polygon_um(polygon, dbu) for polygon in region.each_merged()]
        self._shapes_um[owner] = shapes
        return shapes

    def _indexed_shapes_of(self, owner: str | None, layer: Layer) -> shapely.STRtree | None:
        """An index of the shapes of `owner` on `layer` (`shapes_um_of`), built at the first call.

        None when it has none there. The pieces of a route are asked
        about one after the other, up to two per port with a foreign
        shape near: an index per question cost 8 ms at an owner of 10,000
        polygons, and the areas of all of them another 2 ms.
        """
        key = (owner, layer)
        if key not in self._shape_index:
            polygons = self.shapes_um_of(owner).get(layer, ())
            self._shape_index[key] = shapely.STRtree(polygons) if polygons else None
        return self._shape_index[key]

    def lies_on(self, piece: BaseGeometry, own: Collection[str]) -> PieceAtAForeignShape | None:
        """The foreign owner on whose shapes the area `piece` of a route, in um, lies; None if none.

        The piece lies on shapes of foreign owners on one obstacle layer
        by more than `MIN_OBSTACLE_OVERLAP_AREA_UM2`: the verifier's
        `waveguide_obstacle_overlap` on a realised route, asked of a
        piece that is laid as it stands. A shape the top cell draws is
        foreign to every net; the instances `own` are exempt. None
        without a layout to read the shapes from.
        """
        foreign = self._foreign_around(piece, own, 0.0)
        return self._on_foreign_shapes(piece, foreign) if foreign else None

    def certainly_lies_on(
        self, slices: Sequence[Slice], own: Collection[str]
    ) -> PieceAtAForeignShape | None:
        """The foreign owner on whose shapes a route lies wherever it passes `slices`; None if none.

        The area of the shapes of one owner on one layer that lies under
        the route for certain (`Slice.certainly_covered_um2`), added up
        over the slices and held against `MIN_OBSTACLE_OVERLAP_AREA_UM2`,
        the area the verifier lets a route lie on a shape
        (`waveguide_obstacle_overlap`). The verifier takes its area from
        a boolean of regions over all owners
        (`verify.photonic_verification`); here it is added up from the
        polygons of one owner, which is never more.
        """
        if not slices:
            return None
        around = shapely.MultiPoint([point for piece in slices for point in piece.ring_um]).envelope
        most: tuple[float, str | None, Layer] | None = None
        for owner in self._foreign_around(around, own, 0.0):
            for layer, polygons in self.shapes_um_of(owner).items():
                tree = self._indexed_shapes_of(owner, layer)
                if tree is None:
                    continue
                near = [
                    polygons[index]
                    for index in sorted(tree.query(around, predicate="intersects").tolist())
                ]
                if not near:
                    continue
                area = math.fsum(piece.certainly_covered_um2(near) for piece in slices)
                if area > MIN_OBSTACLE_OVERLAP_AREA_UM2 and (most is None or area > most[0]):
                    most = (area, owner, layer)
        if most is None:
            return None
        return PieceAtAForeignShape(most[1], most[0], most[2])

    def _foreign_around(
        self, piece: BaseGeometry, own: Collection[str], reach_um: float
    ) -> list[str | None]:
        """The owners foreign to `own` with a shape within `reach_um` of the box of `piece`."""
        if not self.owners or self._layout is None or self._map is None:
            return []
        x_min, y_min, x_max, y_max = piece.bounds
        return [
            owner
            for owner in self._owners_in_window(
                x_min - reach_um, y_min - reach_um, x_max + reach_um, y_max + reach_um
            )
            if owner is None or owner not in own
        ]

    def _on_foreign_shapes(
        self, piece: BaseGeometry, foreign: Sequence[str | None]
    ) -> PieceAtAForeignShape | None:
        """The layer on which `piece` covers most of the shapes of `foreign`, when above the area."""
        area_by_layer: dict[Layer, float] = {}
        most_by_layer: dict[Layer, tuple[float, str | None]] = {}
        for owner in foreign:
            for layer, polygons in self.shapes_um_of(owner).items():
                tree = self._indexed_shapes_of(owner, layer)
                if tree is None:
                    continue
                area = math.fsum(
                    piece.intersection(polygons[index]).area
                    for index in sorted(tree.query(piece, predicate="intersects").tolist())
                )
                if area <= 0.0:
                    continue
                area_by_layer[layer] = area_by_layer.get(layer, 0.0) + area
                if area > most_by_layer.get(layer, (0.0, None))[0]:
                    most_by_layer[layer] = (area, owner)
        if not area_by_layer:
            return None
        layer, area = max(area_by_layer.items(), key=itemgetter(1))
        if area <= MIN_OBSTACLE_OVERLAP_AREA_UM2:
            return None
        return PieceAtAForeignShape(most_by_layer[layer][1], area, layer)


def _tiles_of(asked: _Asked) -> list[_Asked]:
    """Cells spread wider than `_WIDE_GROUP_CELLS`, cut into tiles of `_TILE_CELLS` a side."""
    # one number per tile: the cells of a grid are far below 2**31 a side
    keys = (asked.x // _TILE_CELLS) * (1 << 32) + asked.y // _TILE_CELLS
    return [asked.take(keys == key) for key in np.unique(keys)]

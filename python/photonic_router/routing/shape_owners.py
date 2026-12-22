"""Whose shape a static obstacle is, and the cells a net keeps closed for the shapes of others.

The static obstacle map knows no owner: it blocks cells for every shape,
and the hand-off opens cells in that blocked area for a net around its two
ports (the lane of a port, the cell a route starts in, the cells of an
endpoint bump). An opened cell passes any static blockage in the kernel,
so what is opened decides how close a route may come to a shape near a
port.

`ShapeOwners` answers the question the map cannot: which of some cells are
static because of a shape of an instance that is neither end of the net.
Those cells are not opened (`handoff.states_and_openings`). It does not
hold a rule of its own for that. The shapes of the map come with the
instance each belongs to (`ExtractedBenchmark.polygon_owners`), and the
part of the map that one instance makes is built by the call that built
the map, for the shapes of that instance alone
(`static_obstacle_builder.static_part_of_shapes`): the obstacle mode, the
clearance and its metric, and the clearance beside a heater are whatever
the map uses. A part is built when a net first asks near its instance,
and kept.
"""

from __future__ import annotations

from collections.abc import Callable, Collection, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from functools import cached_property
from operator import itemgetter
from typing import Any

import numpy as np
import shapely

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

UNDER_A_SHAPE = "under a shape"
IN_THE_BOX_OF_A_SHAPE = "in the bounding box of a shape"
AROUND_A_SHAPE = "around a shape"


@dataclass(frozen=True)
class CellsAtForeignShapes:
    """Of the cells a net asked about, those it does not open.

    `owner_by_cell` names for each the owner of one shape that makes it
    static (None for a shape of the top cell); `where_by_cell` says how the
    cell lies to that shape: `UNDER_A_SHAPE`, `IN_THE_BOX_OF_A_SHAPE` or
    `AROUND_A_SHAPE` (in the cells the map blocks around it).
    """

    owner_by_cell: Mapping[Cell, str | None] = field(default_factory=dict)
    where_by_cell: Mapping[Cell, str] = field(default_factory=dict)

    def __contains__(self, cell: object) -> bool:
        return cell in self.owner_by_cell

    def __iter__(self) -> Iterator[Cell]:
        return iter(self.owner_by_cell)

    def __len__(self) -> int:
        return len(self.owner_by_cell)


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
        return cls(
            cell_list,
            None,
            np.fromiter(map(_X, cell_list), dtype=np.int64, count=count),
            np.fromiter(map(_Y, cell_list), dtype=np.int64, count=count),
        )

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
    """The static cells of one owner's shapes, ready to be asked about cells; answers are masks."""

    def __init__(self, part: StaticPart) -> None:
        self._static_rects = _as_array(part.static_rects)
        self._static_cells = part.static_cells
        self._raw_rects = _as_array(part.raw_rects)
        self._raw_cells = part.raw_cells

    def static(self, asked: _Asked) -> np.ndarray:
        """Which of the cells the kernel holds static for these shapes."""
        return _in_rects(asked, self._static_rects) | _in_cells(asked, self._static_cells)

    def in_a_box(self, asked: _Asked) -> np.ndarray:
        """Which of the cells lie in the bounding box of a shape, as the map keeps it."""
        return _in_rects(asked, self._raw_rects)

    def under_a_shape(self, asked: _Asked) -> np.ndarray:
        """Which of the cells lie under a shape itself, as the map rasterised it."""
        return _in_cells(asked, self._raw_cells)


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

    Built from the map and the configuration it was built with. A map
    whose shapes name no owners (geometry that was not extracted from a
    layout) has no foreign shape, and neither has `ShapeOwners.empty()`.
    """

    def __init__(
        self, obstacle_map: StaticObstacleMapData | None, config: StaticObstacleMapConfig | None
    ) -> None:
        self._map = obstacle_map
        self._config = config
        owners: list[str | None] = []
        if obstacle_map is not None and config is not None:
            owners = list(obstacle_map.benchmark.polygon_owners)
        #: per shape of the map's benchmark, the instance it belongs to
        self.owners: tuple[str | None, ...] = tuple(owners)
        #: the owners once each, in the order of their first shape
        self.names: tuple[str | None, ...] = tuple(dict.fromkeys(owners))
        number_of = {name: number for number, name in enumerate(self.names)}
        self._number_by_shape = np.asarray([number_of[owner] for owner in owners], dtype=np.int64)
        self._parts: dict[str | None, _PartOfAnOwner] = {}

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
        boxes = np.asarray(
            [
                (
                    min(map(_X, polygon)),
                    min(map(_Y, polygon)),
                    max(map(_X, polygon)),
                    max(map(_Y, polygon)),
                )
                for polygon in self._map.benchmark.polygons
            ],
            dtype=float,
        ).reshape(-1, 4)
        # `shapely.box` of arrays gives an array of boxes; its annotation says one polygon
        geometries: Any = shapely.box(boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3])
        return shapely.STRtree(geometries)

    @cached_property
    def window_reach_um(self) -> float:
        """How far around a group of cells a shape is looked for.

        Further than any shape is widened: the larger of the map's two
        clearances and `_WINDOW_SLACK_CELLS` cells for the rounding to
        cells. It bounds the search for shapes and is not the rule: what a
        shape blocks is what its part of the map says.
        """
        assert self._map is not None and self._config is not None
        clearance_um = max(
            0.0, float(self._config.clearance_um), float(self._config.heater_clearance_um or 0.0)
        )
        return clearance_um + _WINDOW_SLACK_CELLS * float(self._map.grid.grid_size_um)

    def owners_near(self, cells: Collection[Cell] | _Asked) -> list[str | None]:
        """The owners of the shapes within `window_reach_um` of the box of `cells`.

        In the order of their first shape in the map's benchmark.
        """
        if not len(cells) or not self.owners:
            return []
        asked = cells if isinstance(cells, _Asked) else _Asked.of(cells)
        assert self._map is not None
        grid = self._map.grid
        size = float(grid.grid_size_um)
        reach = self.window_reach_um
        x_min, y_min, x_max, y_max = asked.box()
        window = shapely.box(
            float(grid.origin[0]) + x_min * size - reach,
            float(grid.origin[1]) + y_min * size - reach,
            float(grid.origin[0]) + (x_max + 1) * size + reach,
            float(grid.origin[1]) + (y_max + 1) * size + reach,
        )
        numbers = np.unique(self._number_by_shape[self._tree.query(window)])
        return [self.names[number] for number in numbers.tolist()]

    def shapes_of(self, owner: str | None) -> list[int]:
        """The shapes of `owner`, as indices into the map's benchmark."""
        return self._shape_indices_by_owner[owner]

    def static_part_of(self, owner: str | None) -> StaticPart:
        """The part of the map the shapes of `owner` make, built by the call that built the map."""
        assert self._map is not None and self._config is not None
        return static_part_of_shapes(self._map, self._config, self.shapes_of(owner))

    def part_of(self, owner: str | None) -> _PartOfAnOwner:
        """`static_part_of(owner)` ready to be asked about cells; built at the first call."""
        part = self._parts.get(owner)
        if part is None:
            part = _PartOfAnOwner(self.static_part_of(owner))
            self._parts[owner] = part
        return part

    def cells_at_foreign_shapes(
        self,
        cells: Iterable[Cell],
        own: Collection[str],
        *,
        around: Sequence[Cell] = (),
        body_only: Callable[[str], bool] | None = None,
    ) -> CellsAtForeignShapes:
        """Those of `cells` that a net with the instances `own` at its ends does not open.

        A cell the kernel holds static for a shape of a foreign instance:
        one that is not in `own`, or the top cell. One exception keeps the
        route's way out of its own component: a cell under a shape of an
        instance of `own` is closed only when it lies under a foreign
        shape too, not for the cells blocked around one.

        `around` names a cell at each port of the net. The cells are asked
        about in groups, each cell with the nearest of them, so that the
        shapes are looked for around a port: one window over the cells of
        both ports would hold every shape between them. A group wider
        than `_WIDE_GROUP_CELLS` is cut into tiles for the same reason.

        `body_only` names foreign instances of which only the cells under
        their shapes are closed, not the cells the map blocks around them.
        """
        if not self.owners:
            return CellsAtForeignShapes()
        asked = _Asked.of(cells)
        if not len(asked):
            return CellsAtForeignShapes()
        owner_by_cell: dict[Cell, str | None] = {}
        where_by_cell: dict[Cell, str] = {}
        for group in _groups_of(asked, around):
            owners = self.owners_near(group)
            if all(owner is not None and owner in own for owner in owners):
                # the common case: around this port stand the net's own instances alone
                continue
            self._ask_one_group(group, owners, own, body_only, owner_by_cell, where_by_cell)
        return CellsAtForeignShapes(owner_by_cell, where_by_cell)

    def _ask_one_group(
        self,
        group: _Asked,
        owners: Sequence[str | None],
        own: Collection[str],
        body_only: Callable[[str], bool] | None,
        owner_by_cell: dict[Cell, str | None],
        where_by_cell: dict[Cell, str],
    ) -> None:
        static = self._static_for_foreign_owners(group, owners, own, body_only)
        if not static:
            return
        # only the static cells are asked what they lie under
        asked = group.take(np.asarray(list(static), dtype=np.int64))
        under_foreign: dict[Cell, tuple[str | None, str]] = {}
        under_own: set[Cell] = set()
        for owner in owners:
            part = self.part_of(owner)
            in_a_box = part.in_a_box(asked).tolist()
            under_a_shape = part.under_a_shape(asked).tolist()
            for cell, box, shape in zip(asked.cells, in_a_box, under_a_shape, strict=True):
                if not (box or shape):
                    continue
                if owner is not None and owner in own:
                    under_own.add(cell)
                else:
                    under_foreign.setdefault(
                        cell, (owner, UNDER_A_SHAPE if shape else IN_THE_BOX_OF_A_SHAPE)
                    )
        for cell, owner in zip(asked.cells, static.values(), strict=True):
            if cell in under_foreign:
                owner_by_cell[cell], where_by_cell[cell] = under_foreign[cell]
            elif cell not in under_own:
                owner_by_cell[cell] = owner
                where_by_cell[cell] = AROUND_A_SHAPE

    def _static_for_foreign_owners(
        self,
        group: _Asked,
        owners: Sequence[str | None],
        own: Collection[str],
        body_only: Callable[[str], bool] | None,
    ) -> dict[int, str | None]:
        """Per cell of `group`, by its index, the first foreign owner whose part holds it static."""
        static: dict[int, str | None] = {}
        for owner in owners:
            if owner is not None and owner in own:
                continue
            part = self.part_of(owner)
            closed = part.static(group)
            if owner is not None and body_only is not None and body_only(owner):
                closed &= part.in_a_box(group) | part.under_a_shape(group)
            for index in np.flatnonzero(closed).tolist():
                static.setdefault(index, owner)
        return static


def _groups_of(asked: _Asked, around: Sequence[Cell]) -> list[_Asked]:
    """The cells in groups: by the nearest cell of `around`, wide groups in tiles."""
    if len(around) < 2:
        groups = [asked]
    else:
        # the distance in cells, the larger of the two axes, to each cell of `around`
        nearest = np.argmin(
            [np.maximum(np.abs(asked.x - seed[0]), np.abs(asked.y - seed[1])) for seed in around],
            axis=0,
        )
        groups = [asked.take(nearest == index) for index in range(len(around))]
    cut: list[_Asked] = []
    for group in groups:
        if not len(group):
            continue
        x_min, y_min, x_max, y_max = group.box()
        if max(x_max - x_min, y_max - y_min) < _WIDE_GROUP_CELLS:
            cut.append(group)
            continue
        # one number per tile: the cells of a grid are far below 2**31 a side
        keys = (group.x // _TILE_CELLS) * (1 << 32) + group.y // _TILE_CELLS
        cut.extend(group.take(keys == key) for key in np.unique(keys))
    return cut

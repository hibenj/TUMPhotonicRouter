"""Whose shape a static obstacle is, and the cells a net keeps closed for the shapes of others.

The static obstacle map knows no owner: it blocks the cells of every
shape, widened by the clearance, and the hand-off opens cells in that
blocked area for a net around its two ports (the lane of a port, the cell
a route starts in, the cells of an endpoint bump). An opened cell passes
any static blockage in the kernel, so what is opened decides how close a
route may come to a shape near a port.

`ShapeOwners` is the list the map lacks: the raw rectangle of every static
shape with the name of the top-level instance it belongs to. `foreign_near`
answers the question the hand-off asks of it: which cells lie under, or
within the clearance of, a shape of an instance that is neither end of the
net. Those cells are not opened (`handoff.states_and_openings`).

The rectangles are the ones the map blocks in bounding-box mode: the
bounding box of each polygon, in cells (`polygon_to_grid_rect`). The shapes
come from `gds.instance_shapes`, which the verifier reads the owner of a
shape from as well.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Collection, Iterable, Iterator
from dataclasses import dataclass
from functools import cached_property
from itertools import product

import klayout.db as kdb
import shapely
from gdsfactory.component import Component

from photonic_router.gds.instance_shapes import instance_layer_regions, top_cell_layer_region
from photonic_router.static_obstacle_builder import GridRect, GridSpec, polygon_to_grid_rect

Cell = tuple[int, int]
Layer = tuple[int, int]


def clearance_reach_cells(clearance_um: float, grid_size_um: float) -> int:
    """How many cells the clearance reaches around a shape: as the obstacle map widens it."""
    return math.ceil(max(0.0, float(clearance_um)) / float(grid_size_um))


@dataclass(frozen=True)
class ShapeOwners:
    """The raw rectangles of the static shapes, each with the instance it belongs to.

    `rects[i]` is `(x_min, y_min, x_max, y_max)` in cells, both ends
    included; `owners[i]` is the name of the top-level instance the shape
    is part of, or None for a shape the top cell draws itself.
    """

    rects: tuple[GridRect, ...]
    owners: tuple[str | None, ...]

    @classmethod
    def empty(cls) -> ShapeOwners:
        """The owners of a layout without a static shape."""
        return cls((), ())

    @cached_property
    def _tree(self) -> shapely.STRtree:
        """The rectangles as boxes over their cells, for the search by a window."""
        return shapely.STRtree(
            [
                shapely.box(x_min, y_min, x_max + 1, y_max + 1)
                for x_min, y_min, x_max, y_max in self.rects
            ]
        )

    def foreign_near(
        self, cells: Collection[Cell], own: Collection[str], reach_cells: int
    ) -> dict[Cell, str | None]:
        """Those of `cells` within `reach_cells` of a shape that no instance of `own` owns.

        The distance is counted as the obstacle map counts its clearance:
        in whole cells, the larger of the two axes (Chebyshev). With a
        reach of 0 these are the cells under a foreign shape. A shape of
        the top cell has no owner and is foreign to every net.

        Returns:
            Per cell the owner of one such shape (None for a shape of the
            top cell): of the shapes that reach the cell, the first in the
            order of `rects`.
        """
        return self._cells_near(cells, reach_cells, lambda owner: owner is None or owner not in own)

    def under_shapes_of(self, cells: Collection[Cell], owners: Collection[str]) -> set[Cell]:
        """Those of `cells` that lie under a shape of one of the instances `owners`."""
        return set(self._cells_near(cells, 0, lambda owner: owner is not None and owner in owners))

    def _cells_near(
        self, cells: Collection[Cell], reach_cells: int, wanted: Callable[[str | None], bool]
    ) -> dict[Cell, str | None]:
        """Those of `cells` within `reach_cells` of a shape whose owner is `wanted`, with one owner."""
        if not cells or not self.rects:
            return {}
        cell_set = cells if isinstance(cells, (set, frozenset)) else set(cells)
        min_x = min(cell[0] for cell in cell_set)
        max_x = max(cell[0] for cell in cell_set)
        min_y = min(cell[1] for cell in cell_set)
        max_y = max(cell[1] for cell in cell_set)
        window = shapely.box(
            min_x - reach_cells,
            min_y - reach_cells,
            max_x + 1 + reach_cells,
            max_y + 1 + reach_cells,
        )
        found: dict[Cell, str | None] = {}
        for index in sorted(self._tree.query(window).tolist()):
            owner = self.owners[index]
            if not wanted(owner):
                continue
            x_min, y_min, x_max, y_max = self.rects[index]
            xs = range(max(x_min - reach_cells, min_x), min(x_max + reach_cells, max_x) + 1)
            ys = range(max(y_min - reach_cells, min_y), min(y_max + reach_cells, max_y) + 1)
            for cell in _cells_in_box(cell_set, xs, ys):
                found.setdefault(cell, owner)
        return found


def _cells_in_box(cells: Collection[Cell], xs: range, ys: range) -> Iterator[Cell]:
    """Those of `cells` whose x is in `xs` and whose y is in `ys`, by the cheaper of two ways."""
    if len(xs) * len(ys) <= len(cells):
        return (cell for cell in product(xs, ys) if cell in cells)
    return (cell for cell in cells if cell[0] in xs and cell[1] in ys)


def owners_of_static_shapes(
    component: Component, grid: GridSpec, layers: Iterable[Layer] | None
) -> ShapeOwners:
    """The raw rectangle and the owner of every static shape of `component` on `layers`.

    `layers` are the obstacle layers of the map (`None`: every layer of the
    layout), `grid` is the map's grid. A shape whose bounding box lies
    outside the grid has no rectangle, as in the map.
    """
    layout = component.kcl.layout
    dbu = float(layout.dbu)
    if layers is None:
        layers = [(info.layer, info.datatype) for info in layout.layer_infos()]
    rects: list[GridRect] = []
    owners: list[str | None] = []
    for layer in layers:
        by_owner: list[tuple[str | None, kdb.Region]] = [
            (None, top_cell_layer_region(component, layer)),
            *instance_layer_regions(component, layer).items(),
        ]
        for owner, region in by_owner:
            for polygon in region.each():
                rect = polygon_to_grid_rect(_bounding_box_um(polygon, dbu), grid)
                if rect is not None:
                    rects.append(rect)
                    owners.append(owner)
    return ShapeOwners(tuple(rects), tuple(owners))


def _bounding_box_um(polygon: kdb.Polygon, dbu: float) -> list[tuple[float, float]]:
    """The four corners of a polygon's bounding box in um, as the obstacle extraction gives them."""
    box = polygon.bbox()
    left, right = float(box.left) * dbu, float(box.right) * dbu
    bottom, top = float(box.bottom) * dbu, float(box.top) * dbu
    return [(left, bottom), (right, bottom), (right, top), (left, top)]

"""Whether the start of a route lies on a shape of an instance that is neither end of its net.

The static obstacle map knows no owner: it blocks cells for every shape.
`ShapeOwners` reads the shapes of the layout by the top-level instance
each lies below and answers one question for the hand-off
(`blocked_ports`): does a route lie on a foreign shape where it starts,
wherever it is realised (`lies_on`). Such a port is refused before the
search. That is measured on the shapes of the layout themselves, in
database units, as the verifier measures a realised route
(`gds.obstacle_overlap`), so it does not depend on the grid, on the
clearance or on the obstacle mode.
"""

from __future__ import annotations

import math
from collections.abc import Collection, Sequence
from dataclasses import dataclass
from functools import cached_property
from typing import Any, NamedTuple

import klayout.db as kdb
import shapely

from photonic_router.gds.instance_shapes import (
    Layer,
    placements_of,
    region_below,
    top_cell_layer_region,
)
from photonic_router.gds.obstacle_overlap import (
    MIN_OBSTACLE_OVERLAP_AREA_UM2,
    area_um2,
    is_an_overlap,
)

#: a coordinate this near a multiple of the database unit lies on it, in database units
_ON_THE_DATABASE_UNIT = 1.0e-6


class Slice(NamedTuple):
    """An area a route passes through, with the margin it has in it, in um.

    The start of a route is cut into slices along the line of its port: a
    route that passes a slice lies in it, wherever it is realised, and
    the slice is wider than the route by `margin_um` on either side
    (`blocked_ports.most_a_start_leaves_its_line_um`). A piece that is
    laid as it stands, a fan-out stub, is one slice without a margin.
    """

    ring_um: tuple[tuple[float, float], ...]
    """The outline. Of a slice with a margin four corners: the near and the far one to the
    left of the line, then the far and the near one to the right."""
    margin_um: float = 0.0
    """How far an edge of the route may lie beside the straight edge in this slice."""

    def frame(self) -> tuple[tuple[float, float], float, float]:
        """Of a slice of four corners: the unit vector along the line, its length and half its width."""
        (near_x, near_y), (far_x, far_y), (right_x, right_y) = self.ring_um[:3]
        length_um = math.hypot(far_x - near_x, far_y - near_y)
        half_um = math.hypot(right_x - far_x, right_y - far_y) / 2.0
        return ((far_x - near_x) / length_um, (far_y - near_y) / length_um), length_um, half_um

    def spare_um2(self) -> float:
        """The area of the slice a route that passes it need not cover."""
        return 2.0 * self.margin_um * self.frame()[1] if self.margin_um > 0.0 else 0.0

    def core_um(self) -> tuple[tuple[float, float], ...] | None:
        """The part of the slice every route that passes it covers: what the margin leaves of
        the width of a route on both sides of the line. None where it leaves nothing."""
        (way_x, way_y), _length_um, half_um = self.frame()
        cut_um = 2.0 * self.margin_um
        if cut_um >= half_um:
            return None
        near_left, far_left, far_right, near_right = self.ring_um
        return (
            (near_left[0] + way_y * cut_um, near_left[1] - way_x * cut_um),
            (far_left[0] + way_y * cut_um, far_left[1] - way_x * cut_um),
            (far_right[0] - way_y * cut_um, far_right[1] + way_x * cut_um),
            (near_right[0] - way_y * cut_um, near_right[1] + way_x * cut_um),
        )


@dataclass(frozen=True)
class PieceAtAForeignShape:
    """Why a route is not allowed where it starts.

    `overlap_um2` is the area of the route that lies on foreign shapes of
    `layer` for certain; `owner` the instance with most of it, None for a
    shape the top cell draws.
    """

    owner: str | None
    overlap_um2: float
    layer: Layer


class ShapeOwners:
    """The shapes of a layout on its obstacle layers, by the instance each lies below.

    `layout` is the layout without routes the obstacle map was built
    from, a component of the database, and `obstacle_layers` the layers
    of that map. Nothing is read from the layout before the first
    question.
    """

    def __init__(self, layout: Any, obstacle_layers: Collection[Layer]) -> None:
        if not hasattr(layout, "kcl"):
            raise TypeError(
                f"the shapes of a layout are read from a component of the database, "
                f"not from a {type(layout).__name__}"
            )
        self._layout: Any = layout
        self._layers = tuple((int(layer[0]), int(layer[1])) for layer in obstacle_layers)

    @cached_property
    def dbu_um(self) -> float:
        """The database unit of the layout in um."""
        return float(self._layout.kcl.dbu)

    @cached_property
    def _layer_indices(self) -> dict[Layer, int]:
        """The obstacle layers the layout has, with the index of each."""
        layout = self._layout.kcl.layout
        found = ((layer, layout.find_layer(layer[0], layer[1])) for layer in self._layers)
        return {layer: index for layer, index in found if index is not None}

    @cached_property
    def _placements(
        self,
    ) -> tuple[list[tuple[str, kdb.Cell, kdb.ICplxTrans]], shapely.STRtree]:
        """Every placement of a cell in the top cell, and an index of their boxes.

        One entry per instance, and one per element of an array, each
        with the name of its instance, its cell and where it is placed:
        a question about a place reads the elements whose box touches
        it, not every element of the array.
        """
        layout = self._layout.kcl.layout
        placements: list[tuple[str, kdb.Cell, kdb.ICplxTrans]] = []
        boxes: list[shapely.Polygon] = []
        for placed in self._layout.insts:
            cell = layout.cell(placed.instance.cell_index)
            inside = cell.bbox()
            if inside.empty():
                continue
            for placement in placements_of(placed.instance):
                box = inside.transformed(placement)
                placements.append((str(placed.name), cell, placement))
                boxes.append(shapely.box(box.left, box.bottom, box.right, box.top))
        return placements, shapely.STRtree(boxes)

    @cached_property
    def _drawn_by_the_top_cell(self) -> tuple[Layer, ...]:
        """The obstacle layers on which the top cell draws shapes itself."""
        return tuple(
            layer
            for layer in self._layers
            if not top_cell_layer_region(self._layout, layer).is_empty()
        )

    def _foreign_shapes_at(
        self, box: kdb.Box, own: Collection[str]
    ) -> dict[Layer, dict[str | None, kdb.Region]]:
        """Per obstacle layer and foreign owner, its shapes that touch `box`, in database units.

        Foreign is an instance that is not in `own`, and the top cell
        (owner None), whose shapes are foreign to every net. The one way
        to the foreign shapes near a place: the placements by the index
        of their boxes, and of each the shapes its cell holds at the box.
        """
        found: dict[Layer, dict[str | None, kdb.Region]] = {}
        if not self._layer_indices:
            return found
        for layer in self._drawn_by_the_top_cell:
            near = top_cell_layer_region(self._layout, layer, touching=box)
            if not near.is_empty():
                found.setdefault(layer, {})[None] = near
        placements, tree = self._placements
        for number in sorted(
            tree.query(shapely.box(box.left, box.bottom, box.right, box.top)).tolist()
        ):
            name, cell, placement = placements[number]
            if name in own:
                continue
            for layer, layer_index in self._layer_indices.items():
                near = region_below(cell, placement, layer_index, touching=box)
                if near.is_empty():
                    continue
                by_owner = found.setdefault(layer, {})
                if name in by_owner:
                    by_owner[name] += near
                else:
                    by_owner[name] = near
        return found

    def lies_on(self, pieces: Sequence[Slice], own: Collection[str]) -> PieceAtAForeignShape | None:
        """The foreign shapes a route lies on wherever it passes `pieces`; None if it need not.

        Per obstacle layer, the area of the foreign shapes that lies
        under the route for certain (`_certainly_covered_dbu2`), added up
        over the pieces, is held against the area the verifier lets a
        realised route lie on a shape, by the verifier's own conversion
        and comparison (`gds.obstacle_overlap`): a refusal is the
        verifier's `waveguide_obstacle_overlap` before the search. As
        the verifier does, the shapes of all foreign owners on a layer
        count together, an area two of them share once. The instances
        `own` are exempt everywhere; the verifier lets a route lie on
        them inside the window around their port only.
        """
        if not pieces:
            return None
        dbu = self.dbu_um
        rings = [
            kdb.DPolygon([kdb.DPoint(x, y) for x, y in piece.ring_um]).to_itype(dbu)
            for piece in pieces
        ]
        around = kdb.Box()
        for ring in rings:
            around += ring.bbox()
        most: PieceAtAForeignShape | None = None
        for layer, by_owner in self._foreign_shapes_at(around, own).items():
            shapes = kdb.Region()
            for region in by_owner.values():
                shapes += region
            area = area_um2(
                math.fsum(
                    _certainly_covered_dbu2(piece, ring, shapes, dbu)
                    for piece, ring in zip(pieces, rings, strict=True)
                ),
                dbu,
            )
            if not is_an_overlap(area, MIN_OBSTACLE_OVERLAP_AREA_UM2):
                continue
            if most is not None and area <= most.overlap_um2:
                continue
            asked = kdb.Region()
            for ring in rings:
                asked.insert(ring)
            owner = max(by_owner, key=lambda name: (asked & by_owner[name]).area())
            most = PieceAtAForeignShape(owner, area, layer)
        return most


def _certainly_covered_dbu2(
    piece: Slice, ring: kdb.Polygon, shapes: kdb.Region, dbu: float
) -> float:
    """The area of `shapes` under a route for certain where it passes `piece`, in database units.

    `ring` is the outline of the piece in database units. Without a
    margin the route is the piece, and the area is what the piece covers
    of the shapes. With one, the larger of two lower bounds. Across the
    line a route covers its width of the width of the slice, which is
    wider by twice the margin; so where the shapes cover `c` of a
    cross-section of the slice, at least `c - 2 * margin` of that lie
    under the route. Added up along the line: the area of the shapes in
    the slice less twice the margin times the length of the line they lie
    beside. And what of the shapes lies in the core of the slice is under
    the route as it is.

    A slice whose corners lie on the database unit is measured exactly,
    in whole units. Of any other the outline is rounded to the unit,
    each corner by less than one; the area is then taken less by one
    unit times the length of the outline, so that it stays a lower bound.
    """
    covered = kdb.Region(ring) & shapes
    if covered.is_empty():
        return 0.0
    area = float(covered.area())
    if piece.margin_um <= 0.0:
        return area
    on_the_unit = all(
        abs(value / dbu - round(value / dbu)) < _ON_THE_DATABASE_UNIT
        for corner in piece.ring_um
        for value in corner
    )
    margin = piece.margin_um / dbu
    if abs(margin - round(margin)) < _ON_THE_DATABASE_UNIT:
        margin = float(round(margin))
    (way_x, way_y), _length_um, _half_um = piece.frame()
    beside = sorted(
        (
            min(point.x * way_x + point.y * way_y for point in polygon.each_point_hull()),
            max(point.x * way_x + point.y * way_y for point in polygon.each_point_hull()),
        )
        for polygon in covered.each()
    )
    along, reached = 0.0, -math.inf
    for near, far in beside:
        along += max(0.0, far - max(near, reached))
        reached = max(reached, far)
    in_the_core = 0.0
    core_um = piece.core_um()
    if core_um is not None:
        core = kdb.DPolygon([kdb.DPoint(x, y) for x, y in core_um]).to_itype(dbu)
        in_the_core = float((kdb.Region(core) & shapes).area())
    rounding = 0.0 if on_the_unit else float(ring.perimeter())
    return max(0.0, max(area - 2.0 * margin * along, in_the_core) - rounding)

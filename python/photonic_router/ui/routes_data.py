"""What a run wrote, as the data the page draws over the circuit: routes and added components.

**Routes.** A run writes the centre line of every routed piece into its
GDS as a path on `routing_layers.CENTERLINE_LAYER`, with the width of the
waveguide and the name of its net as property 0. That is what the page
draws: a line with a width. The exact shape of a waveguide is the GDS's,
in KLayout.

A centre line is written point by point along its bends, about four times
more points than a drawing needs: each is smoothed here so that it stays
within `TOLERANCE_UM` of what was written (measured on `benes_128x128_flat`
routed: 1,680,165 points to 381,332, 9 MB of JSON, 1.8 MB gzipped).

    {"net": "n_s0_1_o1_to_s1_2_i0", "width": 0.5, "points": [x0, y0, x1, y1, ...]}

A net the router split at a crossing has several pieces; their names begin
with the name of the net.

**Added components.** A run places components of its own, the crossings
above all. The page draws each as a box. One is told from a component of
the circuit by its place: an instance of the top cell whose box is the box
of no instance of the circuit.

    {"cell": "crossing_...", "box": [left, bottom, right, top]}

Micrometres, in the coordinates of the layout the circuit data are in.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from pathlib import Path
from typing import TypedDict

import klayout.db as kdb

from photonic_router.routing_layers import CENTERLINE_LAYER

#: how far a drawn centre line may leave the written one, in micrometres
TOLERANCE_UM = 0.02
_NET_NAME_PROPERTY = 0


class RoutePiece(TypedDict):
    """One routed piece: a centre line with its width."""

    net: str
    width: float
    points: list[float]


class Added(TypedDict):
    """A component the run placed: its cell and its box in the layout."""

    cell: str
    box: list[float]


class Written(TypedDict):
    """What a run wrote, as the page draws it."""

    routes: list[RoutePiece]
    added: list[Added]


def smoothed(points: list[tuple[float, float]], tolerance: float) -> list[tuple[float, float]]:
    """The points of `points` that keep the line within `tolerance` of itself (Douglas and Peucker).

    The first and the last point stay. Without recursion: a route has
    thousands of points.
    """
    if len(points) <= 2:
        return list(points)
    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    open_spans = [(0, len(points) - 1)]
    while open_spans:
        first, last = open_spans.pop()
        (ax, ay), (bx, by) = points[first], points[last]
        dx, dy = bx - ax, by - ay
        length = (dx * dx + dy * dy) ** 0.5
        worst, at = 0.0, -1
        for k in range(first + 1, last):
            px, py = points[k]
            if length == 0.0:
                distance = ((px - ax) ** 2 + (py - ay) ** 2) ** 0.5
            else:
                distance = abs(dx * (py - ay) - dy * (px - ax)) / length
            if distance > worst:
                worst, at = distance, k
        if worst > tolerance:
            keep[at] = True
            open_spans += [(first, at), (at, last)]
    return [point for point, kept in zip(points, keep, strict=True) if kept]


def _read(gds_file: Path) -> kdb.Layout:
    layout = kdb.Layout()
    layout.read(str(gds_file))
    return layout


def _top(layout: kdb.Layout) -> kdb.Cell | None:
    """The cell that is the layout: its top cell, of several the one with the largest box.

    A run writes one top cell. A file with several (a library beside the
    design) is read by its largest, where `Layout.top_cell` would raise.
    """
    tops = layout.top_cells()
    return max(tops, key=lambda cell: cell.bbox().area()) if tops else None


def _routes(layout: kdb.Layout, tolerance_um: float) -> list[RoutePiece]:
    layer = layout.find_layer(*CENTERLINE_LAYER)
    top = _top(layout)
    if layer is None or top is None:
        return []
    dbu = layout.dbu
    pieces: list[RoutePiece] = []
    shapes = top.begin_shapes_rec(layer)
    while not shapes.at_end():
        shape = shapes.shape()
        if shape.is_path():
            path = shape.path.transformed(shapes.trans())
            written = [(point.x * dbu, point.y * dbu) for point in path.each_point()]
            flat: list[float] = []
            for x, y in smoothed(written, tolerance_um):
                flat += [round(x, 3), round(y, 3)]
            name = shape.property(_NET_NAME_PROPERTY)
            pieces.append(
                RoutePiece(
                    net="" if name is None else str(name),
                    width=round(path.width * dbu, 3),
                    points=flat,
                )
            )
        shapes.next()
    return pieces


#: two boxes are one component when no side differs by more than this, in micrometres: the
#: circuit data are rounded to a nanometre, and a turned box is computed from rounded corners
_SAME_BOX_UM = 0.01
#: the size of the cells the boxes of the circuit are sorted into by their centre, in micrometres
_CELL_UM = 1.0


def _cell(box: tuple[float, float, float, float]) -> tuple[int, int]:
    return (
        math.floor((box[0] + box[2]) / 2 / _CELL_UM),
        math.floor((box[1] + box[3]) / 2 / _CELL_UM),
    )


def _added(layout: kdb.Layout, placed: Iterable[tuple[float, float, float, float]]) -> list[Added]:
    top = _top(layout)
    if top is None:
        return []
    of_the_circuit: dict[tuple[int, int], list[tuple[float, float, float, float]]] = {}
    for box in placed:
        of_the_circuit.setdefault(_cell(box), []).append(box)
    added: list[Added] = []
    for instance in top.each_inst():
        where = instance.dbbox()
        sides = (where.left, where.bottom, where.right, where.top)
        column, row = _cell(sides)
        known = any(
            all(
                abs(mine - theirs) <= _SAME_BOX_UM
                for mine, theirs in zip(sides, other, strict=True)
            )
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            for other in of_the_circuit.get((column + dx, row + dy), ())
        )
        if not known:
            added.append(Added(cell=instance.cell.name, box=[round(side, 3) for side in sides]))
    return added


def routes_data(gds_file: Path, tolerance_um: float = TOLERANCE_UM) -> list[RoutePiece]:
    """The routed pieces of the layout in `gds_file`, each smoothed to `tolerance_um`.

    An empty list for a layout without centre lines (a run with
    `--centerline-paths false`, a layout nothing was routed in).

    Raises:
        OSError, RuntimeError: the file is not there or is not a GDS.
    """
    return _routes(_read(gds_file), tolerance_um)


def written_data(gds_file: Path, placed: Iterable[tuple[float, float, float, float]]) -> Written:
    """The routes of the layout in `gds_file` and the components it has beyond the circuit's.

    `placed` is the box of every instance of the circuit
    (`circuit_data.placed_boxes`); the file is read once.

    Raises:
        OSError, RuntimeError: the file is not there or is not a GDS.
    """
    layout = _read(gds_file)
    return Written(routes=_routes(layout, TOLERANCE_UM), added=_added(layout, placed))

"""The routes of a written layout as the data the page draws.

A run writes the centre line of every routed piece into its GDS as a path
on `routing_layers.CENTERLINE_LAYER`, with the width of the waveguide and
the name of its net as property 0. That is what the page draws: a line
with a width. The exact shape of a waveguide is the GDS's, in KLayout.

A centre line is written point by point along its bends, about four times
more points than a drawing needs: each is smoothed here so that it stays
within `TOLERANCE_UM` of what was written (measured on `benes_128x128_flat`
routed: 1,680,165 points to 381,332, 9 MB of JSON, 1.8 MB gzipped).

The format, one entry per piece:

    {"net": "n_s0_1_o1_to_s1_2_i0", "width": 0.5, "points": [x0, y0, x1, y1, ...]}

Micrometres, in the coordinates of the layout the circuit data are in. A
net the router split at a crossing has several pieces; their names begin
with the name of the net.
"""

from __future__ import annotations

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


def routes_data(gds_file: Path, tolerance_um: float = TOLERANCE_UM) -> list[RoutePiece]:
    """The routed pieces of the layout in `gds_file`, each smoothed to `tolerance_um`.

    An empty list for a layout without centre lines (a run with
    `--centerline-paths false`, a layout nothing was routed in).

    Raises:
        OSError, RuntimeError: the file is not there or is not a GDS.
    """
    layout = kdb.Layout()
    layout.read(str(gds_file))
    layer = layout.find_layer(*CENTERLINE_LAYER)
    if layer is None or not layout.top_cells():
        return []
    dbu = layout.dbu
    pieces: list[RoutePiece] = []
    shapes = layout.top_cell().begin_shapes_rec(layer)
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

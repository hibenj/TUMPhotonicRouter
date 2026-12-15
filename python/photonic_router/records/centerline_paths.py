"""The centre line of a routed net as a GDS `PATH` beside its polygon (decision 0018).

The length a net books is the length of its line on the grid of the file
(`file_grid.grid_length_um`). The file holds that line itself: per net a
path on a layer of its own (`routing_layers.CENTERLINE_LAYER`), whose
points are `file_grid.grid_points` of the record's line, written as whole
database units, whose width is the route width and whose ends are flush
(GDS path type 0). A reader gets the booked length of a net as the sum
over the integer points of its path.

The net is named by the properties of the path: property
`NET_NAME_PROPERTY` is the net's name, property `PIECE_NUMBER_PROPERTY`
the number of the piece from 0. A line of more points than one GDS record
holds is written as several paths, each beginning with the last point of
the one before; the union of such flush pieces is not the whole strip (a
wedge is missing at a cut inside an arc), so a reader joins the point
lists before it widens or measures. The order of the paths in the file
says nothing.

A net through a crossing has one line and gets one path that runs through
the crossing, while its polygon is cut at the crossing's footprint.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import klayout.db as kdb
from gdsfactory.component import Component

from photonic_router.records.file_grid import GridPoint, grid_points, layout_database_unit_um
from photonic_router.records.route_types import RoutedNetRecord

#: the GDS property of a path that holds the name of its net
NET_NAME_PROPERTY = 0
#: the GDS property of a path that holds the number of the piece, from 0
PIECE_NUMBER_PROPERTY = 1

#: how far a route width may be from a whole number of database units, in units
_WIDTH_TOLERANCE_UNITS = 1e-6


@dataclass(frozen=True)
class CenterlinePaths:
    """Where the centre lines are written and how long one path may be."""

    layer: tuple[int, int]
    max_point_count: int
    """The most points one path holds; a longer line is cut (`path_pieces`)."""


def path_pieces(points: Sequence[GridPoint], max_point_count: int) -> list[list[GridPoint]]:
    """``points`` cut into runs of at most ``max_point_count`` points.

    Each run after the first begins with the last point of the run before,
    so the runs joined end to start are ``points``. A line that fits is one
    run.

    Raises:
        ValueError: ``max_point_count`` is under 2 (a run that begins with
            the end of the one before needs a second point to get on), or
            fewer than two points.
    """
    if max_point_count < 2:
        raise ValueError(f"a path piece needs room for two points, got {max_point_count}")
    if len(points) < 2:
        raise ValueError(f"a path needs two points, got {len(points)}")
    pieces: list[list[GridPoint]] = []
    start = 0
    while start < len(points) - 1:
        pieces.append(list(points[start : start + max_point_count]))
        start += max_point_count - 1
    return pieces


def route_width_units(route_width_um: float, dbu_um: float) -> int:
    """The route width in whole database units.

    Raises:
        ValueError: the width is no whole number of database units, or
            under one. A path holds its width as a whole number, and a
            rounded one would say another width than the polygon has.
    """
    units = float(route_width_um) / dbu_um
    whole = round(units)
    if whole < 1 or abs(units - whole) > _WIDTH_TOLERANCE_UNITS:
        raise ValueError(
            f"the route width {route_width_um} um is no whole number of database units "
            f"({dbu_um} um), so a centre-line path cannot hold it; write the file without "
            "the paths (--centerline-paths false) or choose a width on the grid"
        )
    return whole


def write_centerline_path(
    routed_layout: Component,
    record: RoutedNetRecord,
    *,
    paths: CenterlinePaths,
    width_units: int,
) -> int:
    """Write the line of ``record`` on the grid into ``routed_layout``; the number of paths.

    One path per piece of `path_pieces`, on ``paths.layer`` of the layout's
    own cell, with the net's name and the piece number as properties.
    ``width_units`` is the width of the paths in database units
    (`route_width_units`).

    Raises:
        ValueError: the layout names no database unit.
        RuntimeError: the record's line is fewer than two points on the
            grid, so it has no path. `route_records.with_centerline`
            refuses such a line; `RouteBookkeeping.record_route` stores a
            line unchecked.
    """
    dbu_um = layout_database_unit_um(routed_layout)
    on_the_grid = grid_points(record.corrected_centerline_um, dbu_um)
    if len(on_the_grid) < 2:
        raise RuntimeError(
            f"net {record.net_name!r} has no centre line to write as a path: its "
            f"{len(record.corrected_centerline_um)} point(s) are {len(on_the_grid)} point(s) "
            f"on the grid of {dbu_um} um"
        )
    shapes = routed_layout.shapes(routed_layout.kcl.layout.layer(*paths.layer))
    pieces = path_pieces(on_the_grid, paths.max_point_count)
    for number, piece in enumerate(pieces):
        path = kdb.Path([kdb.Point(x, y) for x, y in piece], width_units)
        shapes.insert(
            kdb.PathWithProperties(
                path, {NET_NAME_PROPERTY: record.net_name, PIECE_NUMBER_PROPERTY: number}
            )
        )
    return len(pieces)


def shape_count_on_layer(layout: Component, layer: tuple[int, int]) -> int:
    """How many shapes ``layout`` draws on ``layer``, the cells inside it included.

    Texts are not counted: a layout built from a file holds none of the
    file's texts.
    """
    inner = layout.kcl.layout
    layer_index = inner.find_layer(*layer)
    if layer_index is None:
        return 0
    return sum(1 for _ in layout.kdb_cell.begin_shapes_rec(layer_index))

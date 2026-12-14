"""The grid of the written file: points in whole database units, and lengths on them.

A GDS file holds every coordinate as a whole number of its database unit
(1 nm in the layouts the router writes). A centerline is put on that grid
before its length is booked (decision 0018), so that the booked length is
the length a reader computes from the file. This module is the only
implementation of that rounding; `layout_database_unit_um` is the only
place that reads the unit of a layout, and every caller is handed the
value.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Iterable

GridPoint = tuple[int, int]


def layout_database_unit_um(layout: object) -> float:
    """The database unit of ``layout`` in um (``layout.kcl.dbu``).

    Raises:
        ValueError: the layout names no database unit, or one that is not
            a positive finite number.
    """
    dbu = getattr(getattr(layout, "kcl", None), "dbu", None)
    if not isinstance(dbu, (int, float)) or not 0.0 < float(dbu) < math.inf:
        raise ValueError(
            f"layout {getattr(layout, 'name', layout)!r} has no database unit: {dbu!r}"
        )
    return float(dbu)


def _grid_coordinate(value_um: float, dbu_um: float) -> int:
    """``value_um`` in whole database units; a tie goes away from zero.

    The rule of KLayout's conversion of a micron point to a database point,
    which every polygon vertex of the file goes through.
    """
    units = float(value_um) / dbu_um
    return math.floor(units + 0.5) if units >= 0.0 else -math.floor(0.5 - units)


def grid_point(point: tuple[float, float], dbu_um: float) -> GridPoint:
    """``point`` (um) in whole database units of ``dbu_um``.

    Each coordinate goes to the nearest whole unit, a tie away from zero.
    """
    return (_grid_coordinate(point[0], dbu_um), _grid_coordinate(point[1], dbu_um))


def grid_points(points: Iterable[tuple[float, float]], dbu_um: float) -> list[GridPoint]:
    """The line ``points`` (um) on the grid: each point as `grid_point` has it.

    Consecutive points that fall on the same grid point become one point.
    """
    out: list[GridPoint] = []
    for point in points:
        on_the_grid = grid_point(point, dbu_um)
        if not out or on_the_grid != out[-1]:
            out.append(on_the_grid)
    return out


def grid_length_um(points: Iterable[tuple[float, float]], dbu_um: float) -> float:
    """The length in um of the polyline through the grid points of ``points``.

    The pieces are summed in database units, each the square root of a
    whole number, and the sum is multiplied by ``dbu_um`` once: a line of
    axis-parallel pieces has a whole number of units as its length.
    """
    total_units = 0.0
    for (start_x, start_y), (end_x, end_y) in itertools.pairwise(grid_points(points, dbu_um)):
        dx, dy = end_x - start_x, end_y - start_y
        total_units += math.sqrt(dx * dx + dy * dy)
    return total_units * dbu_um

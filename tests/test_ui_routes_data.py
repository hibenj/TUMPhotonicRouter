"""The routes of a written layout as data (`photonic_router.ui.routes_data`)."""

from __future__ import annotations

import itertools
import json
import math
from pathlib import Path

import klayout.db as kdb
import pytest
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.ui.routes_data import TOLERANCE_UM, routes_data, smoothed


def _distance(point, a, b):
    (px, py), (ax, ay), (bx, by) = point, a, b
    dx, dy = bx - ax, by - ay
    along = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / ((dx * dx + dy * dy) or 1.0)))
    return math.hypot(px - ax - along * dx, py - ay - along * dy)


def test_a_straight_line_keeps_its_two_ends_and_a_corner_stays():
    assert smoothed([(0, 0), (1, 0), (2, 0), (3, 0)], 0.02) == [(0, 0), (3, 0)]
    assert smoothed([(0, 0), (5, 0), (5, 5)], 0.02) == [(0, 0), (5, 0), (5, 5)]
    assert smoothed([(0, 0), (1, 1)], 0.02) == [(0, 0), (1, 1)]
    assert smoothed([(0, 0), (3, 0.01), (0, 0)], 0.02) == [(0, 0), (3, 0.01), (0, 0)]  # a way back


def test_a_bend_stays_within_the_tolerance_of_what_was_written():
    """A quarter circle of radius 10 um in 200 points: fewer points, none further off than asked."""
    bend = [
        (10 * math.cos(k * math.pi / 400), 10 * math.sin(k * math.pi / 400)) for k in range(201)
    ]

    kept = smoothed(bend, TOLERANCE_UM)

    assert kept[0] == bend[0] and kept[-1] == bend[-1]
    assert 4 < len(kept) < len(bend) / 4
    for point in bend:
        assert min(_distance(point, a, b) for a, b in itertools.pairwise(kept)) <= TOLERANCE_UM


def _written(tmp_path: Path, *, with_routes: bool = True) -> Path:
    """A layout as a run writes it: a centre line in the top cell, one in a placed cell."""
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("routed")
    layout.layer(1, 0)
    if with_routes:
        lines = layout.layer(*CENTERLINE_LAYER)
        straight = top.shapes(lines).insert(
            kdb.Path([kdb.Point(0, 0), kdb.Point(5000, 0), kdb.Point(10000, 0)], 500)
        )
        straight.set_property(0, "n_a_to_b")
        straight.set_property(1, 0)
        child = layout.create_cell("piece")
        corner = child.shapes(lines).insert(
            kdb.Path([kdb.Point(0, 0), kdb.Point(1000, 0), kdb.Point(1000, 2000)], 800)
        )
        corner.set_property(0, "n_c_to_d__via1")
        top.insert(kdb.CellInstArray(child.cell_index(), kdb.Trans(kdb.Point(20000, 3000))))
    file = tmp_path / "routed.gds"
    layout.write(str(file))
    return file


def test_a_route_is_its_net_its_width_and_its_smoothed_centre_line(tmp_path):
    pieces = sorted(routes_data(_written(tmp_path)), key=lambda piece: piece["net"])

    assert pieces == [
        {"net": "n_a_to_b", "width": 0.5, "points": [0.0, 0.0, 10.0, 0.0]},
        # in a placed cell: where the layout has it, not where the cell has it
        {"net": "n_c_to_d__via1", "width": 0.8, "points": [20.0, 3.0, 21.0, 3.0, 21.0, 5.0]},
    ]
    json.dumps(pieces)  # plain data


def test_a_layout_without_centre_lines_has_no_routes(tmp_path):
    assert routes_data(_written(tmp_path, with_routes=False)) == []


def test_a_file_that_is_no_layout_is_an_error(tmp_path):
    (tmp_path / "x.gds").write_text("not a layout")

    with pytest.raises(RuntimeError):
        routes_data(tmp_path / "x.gds")

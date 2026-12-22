"""The routes of a written layout as data (`photonic_router.ui.routes_data`)."""

from __future__ import annotations

import itertools
import json
import math
from pathlib import Path

import klayout.db as kdb
import pytest
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.ui.routes_data import TOLERANCE_UM, routes_data, smoothed, written_data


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


def _with_components(tmp_path: Path) -> Path:
    """A written layout with two components of the circuit and a crossing the run placed."""
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("routed")
    shapes = layout.layer(1, 0)
    for name, width, height in (("mmi", 40000, 6000), ("crossing_tile", 10000, 10000)):
        cell = layout.create_cell(name)
        cell.shapes(shapes).insert(kdb.Box(0, -height // 2, width, height // 2))
    mmi, crossing = layout.cell("mmi").cell_index(), layout.cell("crossing_tile").cell_index()
    top.insert(kdb.CellInstArray(mmi, kdb.Trans(kdb.Point(0, 0))))
    top.insert(
        kdb.CellInstArray(mmi, kdb.Trans(1, False, kdb.Point(100000, 50000)))
    )  # turned by 90
    top.insert(kdb.CellInstArray(crossing, kdb.Trans(kdb.Point(60000, 20000))))
    file = tmp_path / "routed.gds"
    layout.write(str(file))
    return file


def test_a_component_at_the_place_of_no_instance_of_the_circuit_is_one_the_run_added(tmp_path):
    # the boxes of the circuit as its data give them: off by up to two nanometres
    placed = [(0.0, -3.0, 40.0, 3.0), (97.002, 49.999, 103.0, 90.001)]

    written = written_data(_with_components(tmp_path), placed)

    assert written["added"] == [{"cell": "crossing_tile", "box": [60.0, 15.0, 70.0, 25.0]}]
    assert written["routes"] == []


def test_a_component_of_the_same_size_at_another_place_is_added_too(tmp_path):
    """Told by place, not by kind: a circuit may hold crossings of its own."""
    written = written_data(
        _with_components(tmp_path), [(0.0, -3.0, 40.0, 3.0), (60.5, 15.0, 70.5, 25.0)]
    )

    assert sorted(part["cell"] for part in written["added"]) == ["crossing_tile", "mmi"]


def test_what_was_written_is_routes_and_added_components_read_once(tmp_path):
    written = written_data(_written(tmp_path), [])

    assert sorted(piece["net"] for piece in written["routes"]) == ["n_a_to_b", "n_c_to_d__via1"]
    assert [part["cell"] for part in written["added"]] == [
        "piece"
    ]  # the placed cell of the fixture
    json.dumps(written)


def test_a_layout_with_a_second_top_cell_is_read_by_its_largest(tmp_path):
    """A library cell beside the design: `Layout.top_cell` raises for such a file."""
    file = _written(tmp_path)
    layout = kdb.Layout()
    layout.read(str(file))
    beside = layout.create_cell("left_over")
    beside.shapes(layout.layer(1, 0)).insert(kdb.Box(0, 0, 10, 10))
    layout.write(str(file))
    assert len(layout.top_cells()) == 2

    written = written_data(file, [])

    assert sorted(piece["net"] for piece in written["routes"]) == ["n_a_to_b", "n_c_to_d__via1"]
    assert len(written["added"]) == 1

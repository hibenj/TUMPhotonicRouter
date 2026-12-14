"""The length of a net measured in a written GDS (`verify.gds_lengths`, design note 0010).

The files of the first tests are made here with KLayout alone: two pins
with a port each, and a strip that KLayout draws from a centre line on
the grid (mitred joins, square ends), so the length is known without any
code of the router.
"""

from __future__ import annotations

import contextlib
import io
import itertools
import math
from pathlib import Path
from types import SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router.verify.gds_lengths import (
    GdsFileView,
    net_ends_of_schematic,
    report_net_lengths,
)

WIDTH_DBU = 500
ENDS = (("a", "o1"), ("b", "o1"))


def _write(
    path: Path,
    strips: list[list[tuple[int, int]]],
    pins: dict[str, tuple[int, int]],
    *,
    pieces: list[kdb.Polygon] | None = None,
    more_pins: list[tuple[str, tuple[int, int]]] | None = None,
) -> Path:
    """A file with one pin instance per entry of `pins` and one strip per centre line (dbu)."""
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("top")
    pin = layout.create_cell("pin")
    pin.add_meta_info(
        kdb.LayoutMetaInfo(
            "kfactory:ports:0",
            {"name": "o1", "port_type": "optical", "trans": kdb.Trans(0, 0)},
            None,
            True,
        )
    )
    for name, (x, y) in [*pins.items(), *(more_pins or [])]:
        instance = top.insert(kdb.CellInstArray(pin.cell_index(), kdb.Trans(x, y)))
        instance.set_property(0, name)
    layer = layout.layer(1, 0)
    for points in strips:
        top.shapes(layer).insert(
            kdb.Path([kdb.Point(x, y) for x, y in points], WIDTH_DBU).polygon()
        )
    for piece in pieces or []:
        top.shapes(layer).insert(piece)
    layout.write(str(path))
    return path


def _length_um(points: list[tuple[int, int]]) -> float:
    return sum(math.dist(a, b) for a, b in itertools.pairwise(points)) / 1000.0


def _arc(cx: int, cy: int, radius: int, start_deg: float, end_deg: float, steps: int = 56):
    """Points of a circular arc on the grid, both ends included."""
    return [
        (
            round(
                cx + radius * math.cos(math.radians(start_deg + (end_deg - start_deg) * i / steps))
            ),
            round(
                cy + radius * math.sin(math.radians(start_deg + (end_deg - start_deg) * i / steps))
            ),
        )
        for i in range(steps + 1)
    ]


def _serpentine(turns: int, leg: int = 400_000, radius: int = 10_000) -> list[tuple[int, int]]:
    """A comb of `turns` U-turns of two quarter arcs each, legs of `leg` dbu."""
    points = [(0, 0)]
    x = 0
    for turn in range(turns):
        up = turn % 2 == 0
        y_far = leg if up else 0
        points.append((x, y_far - radius if up else y_far + radius))
        if up:
            points += _arc(x + radius, y_far - radius, radius, 180, 90)[1:]
            points += _arc(x + radius, y_far - radius, radius, 90, 0)[1:]
        else:
            points += _arc(x + radius, y_far + radius, radius, 180, 270)[1:]
            points += _arc(x + radius, y_far + radius, radius, 270, 360)[1:]
        x += 2 * radius
    points.append((x, leg if turns % 2 == 0 else 0))
    return points


def test_a_straight_strip_has_the_length_of_its_centre_line(tmp_path: Path) -> None:
    points = [(0, 0), (1_000_000, 0)]
    view = GdsFileView.read(_write(tmp_path / "s.gds", [points], {"a": points[0], "b": points[-1]}))
    result = view.net_length("n", ENDS)
    assert result.measured
    assert result.length_um == pytest.approx(1000.0, abs=1e-9)


def test_a_diagonal_strip_is_measured_where_area_by_width_is_not(tmp_path: Path) -> None:
    """A 45 degree run of 1 mm: its half width 0.17678 um is drawn on the grid as 0.177."""
    side = 707_107
    points = [(0, 0), (side, side)]
    file = _write(tmp_path / "d.gds", [points], {"a": points[0], "b": points[-1]})
    view = GdsFileView.read(file)
    result = view.net_length("n", ENDS)
    assert result.length_um == pytest.approx(_length_um(points), abs=0.005)
    area_by_width = view.polygons[0].area() * view.dbu * view.dbu / (WIDTH_DBU * view.dbu)
    assert abs(area_by_width - _length_um(points)) > 0.5


def test_a_serpentine_of_ten_millimetres_is_measured_to_five_parts_per_million(
    tmp_path: Path,
) -> None:
    points = _serpentine(24)
    known = _length_um(points)
    assert known > 10_000.0
    view = GdsFileView.read(_write(tmp_path / "m.gds", [points], {"a": points[0], "b": points[-1]}))
    result = view.net_length("n", ENDS)
    assert result.length_um is not None
    assert abs(result.length_um - known) <= 0.005 + 5e-6 * known


def test_a_strip_written_in_pieces_is_measured_as_one(tmp_path: Path) -> None:
    """The writer splits a polygon at 4000 vertices; the view merges the pieces."""
    half = WIDTH_DBU // 2
    pieces = [
        kdb.Polygon(kdb.Box(0, -half, 600_000, half)),
        kdb.Polygon(kdb.Box(600_000, -half, 1_000_000, half)),
    ]
    file = _write(tmp_path / "p.gds", [], {"a": (0, 0), "b": (1_000_000, 0)}, pieces=pieces)
    view = GdsFileView.read(file)
    assert len(view.polygons) == 1
    assert view.net_length("n", ENDS).length_um == pytest.approx(1000.0, abs=1e-9)


@pytest.mark.parametrize(
    ("strips", "pins", "reason"),
    [
        # the strip ends 5 nm before the port
        (
            [[(0, 0), (99_995, 0)]],
            {"a": (0, 0), "b": (100_000, 0)},
            "0 polygons end at port b,o1, expected one",
        ),
        # two strips, none joins the two ports
        (
            [[(0, 0), (40_000, 0)], [(60_000, 0), (100_000, 0)]],
            {"a": (0, 0), "b": (100_000, 0), "c": (40_000, 0), "d": (60_000, 0)},
            "the two ports are not joined by one polygon",
        ),
        # a second strip runs into the first: one polygon with three ends
        (
            [[(0, 0), (100_000, 0)], [(50_000, 0), (50_000, 80_000)]],
            {"a": (0, 0), "b": (100_000, 0), "c": (50_000, 80_000)},
            "the polygon has 3 ends, expected two",
        ),
        # a stub that ends at no port leaves the strip
        (
            [[(0, 0), (100_000, 0)], [(50_000, 0), (50_000, 30_000)]],
            {"a": (0, 0), "b": (100_000, 0)},
            "the polygon has 3 ends, expected two",
        ),
        # the strip crosses itself: a hole after the merge
        (
            [[(0, 0), (50_000, 0), (50_000, 30_000), (20_000, 30_000), (20_000, -30_000)]],
            {"a": (0, 0), "b": (20_000, -30_000)},
            "the polygon has a hole (it closes on itself)",
        ),
        # the net names a port the file does not have
        ([[(0, 0), (100_000, 0)]], {"a": (0, 0)}, "the file has no port b,o1"),
    ],
)
def test_a_net_that_cannot_be_measured_says_why(
    tmp_path: Path,
    strips: list[list[tuple[int, int]]],
    pins: dict[str, tuple[int, int]],
    reason: str,
) -> None:
    result = GdsFileView.read(_write(tmp_path / "x.gds", strips, pins)).net_length("n", ENDS)
    assert not result.measured
    assert result.reason == reason


@pytest.mark.integration
@pytest.mark.e2e
def test_the_file_of_a_matched_run_holds_the_booked_lengths(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Every net of `cascade_8_compact`, measured in its written file, is the booked length.

    Booked is the record's length plus the meander drawn on the net. The
    polygon of a net is found by its ports in the file, not by the record.
    """
    from photonic_router import flow as routing_flow
    from photonic_router.circuits import read_circuit
    from photonic_router.cli import main

    captured = {}
    original = routing_flow.run_photonic_routing_stage

    def capture(**kwargs: object) -> object:
        captured["optical"] = original(**kwargs)
        return captured["optical"]

    monkeypatch.setattr(routing_flow, "run_photonic_routing_stage", capture)
    with contextlib.redirect_stdout(io.StringIO()):
        layout = main(["cascade_8_compact"])
    drawn_extra = {
        entry["edge"]["net_name"]: float(entry["extra_length_um"])
        for entry in layout.info["meander_insertion_report"]["realized_extra_length_um_by_edge"]
    }
    booked = {
        str(record.net_name): float(record.total_length_um) + drawn_extra.get(record.net_name, 0.0)
        for record in captured["optical"].debug_artifacts.routed_net_records
    }

    ends = net_ends_of_schematic(read_circuit("cascade_8_compact").schematic)
    file = Path("build/routed_cascade_8_compact.gds")
    measured = GdsFileView.read(file).net_lengths(ends)
    assert set(measured) == set(booked) and len(booked) == 81
    assert all(result.measured for result in measured.values())
    for name, result in measured.items():
        assert result.length_um is not None
        assert abs(result.length_um - booked[name]) <= 0.005 + 5e-6 * booked[name], name

    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert report_net_lengths("cascade_8_compact", file) == 0
    assert (
        out.getvalue()
        .splitlines()[-1]
        .startswith(f"LENGTHS file={file} nets=81 measured=81 not_measured=0 total_um=")
    )


def test_the_command_ends_with_one_when_a_net_is_not_measured(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """`python -m photonic_router lengths`: a file without the routes of the circuit."""
    from photonic_router import __main__ as entry

    file = _write(tmp_path / "empty.gds", [], {"a": (0, 0)})
    out = io.StringIO()
    with contextlib.redirect_stdout(out), pytest.raises(SystemExit) as stop:
        entry.main(["lengths", "benes_4x4_flat", str(file)])
    assert stop.value.code == 1
    last = out.getvalue().splitlines()[-1]
    assert last.startswith(f"LENGTHS file={file} nets=40 measured=0 not_measured=40")


def test_a_shape_grown_onto_the_side_of_a_strip_is_not_measured(tmp_path: Path) -> None:
    """A box of 20 um on the side adds 19.75 um of side length; the area tells."""
    box = kdb.Polygon(kdb.Box(40_000, 250, 60_000, 20_250))
    file = _write(
        tmp_path / "b.gds", [[(0, 0), (100_000, 0)]], {"a": (0, 0), "b": (100_000, 0)}, pieces=[box]
    )
    result = GdsFileView.read(file).net_length("n", ENDS)
    assert not result.measured
    assert result.reason is not None and result.reason.startswith("the polygon is not one strip")


def test_two_runs_that_touch_are_not_measured(tmp_path: Path) -> None:
    """A U-turn of 200 um whose legs lie 0.4 um apart merges into one bar."""
    points = [(0, 0), (100_000, 0), (100_000, 400), (0, 400)]
    file = _write(tmp_path / "u.gds", [points], {"a": points[0], "b": points[-1]})
    assert not GdsFileView.read(file).net_length("n", ENDS).measured


def test_a_port_on_the_side_of_another_net_does_not_disturb_it(tmp_path: Path) -> None:
    """A third port at the mid-point of the strip's side: the side is no end of the strip."""
    file = _write(
        tmp_path / "t.gds",
        [[(0, 0), (100_000, 0)]],
        {"a": (0, 0), "b": (100_000, 0), "c": (50_000, 250)},
    )
    view = GdsFileView.read(file)
    assert view.net_length("n", ENDS).length_um == pytest.approx(100.0, abs=1e-9)
    assert not view.net_length("m", (("a", "o1"), ("c", "o1"))).measured


def test_an_end_one_database_unit_from_its_port_is_at_the_port(tmp_path: Path) -> None:
    file = _write(tmp_path / "o.gds", [[(0, 0), (99_999, 0)]], {"a": (0, 0), "b": (100_000, 0)})
    assert GdsFileView.read(file).net_length("n", ENDS).length_um == pytest.approx(99.999, abs=1e-9)


def test_an_instance_name_given_twice_is_refused(tmp_path: Path) -> None:
    file = _write(
        tmp_path / "2.gds",
        [[(100_000, 0), (500_000, 0)]],
        {"a": (0, 0), "b": (100_000, 0)},
        more_pins=[("a", (500_000, 0))],
    )
    result = GdsFileView.read(file).net_length("n", ENDS)
    assert result.reason == "the file has two instances named a"


def test_a_port_is_placed_by_the_instance_and_by_the_cell(tmp_path: Path) -> None:
    """Port at (3, 1) um facing up in its cell; the instance is mirrored, turned and moved."""
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("top")
    pin = layout.create_cell("pin")
    in_cell = kdb.Trans(1, False, 3_000, 1_000)
    pin.add_meta_info(
        kdb.LayoutMetaInfo("kfactory:ports:0", {"name": "o1", "trans": in_cell}, None, True)
    )
    placed = kdb.Trans(1, True, 10_000, 20_000)
    top.insert(kdb.CellInstArray(pin.cell_index(), placed)).set_property(0, "a")
    array = kdb.CellInstArray(
        pin.cell_index(), kdb.Trans(0, 0), kdb.Vector(100, 0), kdb.Vector(0, 100), 2, 1
    )
    top.insert(array).set_property(0, "row")
    layout.write(str(tmp_path / "r.gds"))

    view = GdsFileView.read(tmp_path / "r.gds")
    expected = placed * in_cell
    port = view.ports[("a", "o1")]
    assert (port.x_dbu, port.y_dbu) == (expected.disp.x, expected.disp.y)
    assert (expected.disp.x, expected.disp.y) != (13_000, 21_000)
    assert ("row", "o1") not in view.ports


def _circuit(*nets: tuple[str | None, str, str]) -> SimpleNamespace:
    return SimpleNamespace(
        schematic=SimpleNamespace(
            nets=[SimpleNamespace(name=name, p1=p1, p2=p2) for name, p1, p2 in nets]
        )
    )


@pytest.mark.parametrize(
    ("nets", "message"),
    [
        ([("n", "a,o1", "b,o1"), ("n", "c,o1", "d,o1")], "two nets are named n"),
        ([(None, "a,o1", "b,o1")], "has no name"),
        ([("n", "a", "b,o1")], "is not <instance>,<port>"),
    ],
)
def test_nets_the_measure_cannot_name_are_refused(
    nets: list[tuple[str | None, str, str]], message: str
) -> None:
    with pytest.raises(ValueError, match=message):
        net_ends_of_schematic(_circuit(*nets).schematic)


def test_the_command_ends_with_zero_when_every_net_is_measured(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import photonic_router.circuits as circuits

    monkeypatch.setattr(circuits, "read_circuit", lambda _name: _circuit(("n", "a,o1", "b,o1")))
    file = _write(tmp_path / "ok.gds", [[(0, 0), (100_000, 0)]], {"a": (0, 0), "b": (100_000, 0)})
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert report_net_lengths("any", file) == 0
    assert out.getvalue().splitlines() == [
        "n: 100.0000 um",
        f"LENGTHS file={file} nets=1 measured=1 not_measured=0 total_um=100.000",
    ]


def test_the_command_ends_with_two_on_a_file_that_is_no_layout(tmp_path: Path) -> None:
    from photonic_router import __main__ as entry

    file = tmp_path / "no.gds"
    file.write_text("not a layout")
    with pytest.raises(SystemExit) as stop:
        entry.main(["lengths", "benes_4x4_flat", str(file)])
    assert stop.value.code == 2

"""The length of a net measured in a written GDS (`verify.gds_lengths`, design note 0010).

The files of the first tests are made here with KLayout alone: two pins
with a port each, and a strip that KLayout draws from a centre line on
the grid (mitred joins, square ends), so the length is known without any
code of the router.

The files with paths hold, beside a strip, its centre line on the layer
of decision 0018 as the writer names it (`records.centerline_paths`:
property 0 the net, property 1 the number of the piece).
"""

from __future__ import annotations

import contextlib
import io
import itertools
import math
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router.gds.gds_write_options import GDS_MAX_VERTEX_COUNT
from photonic_router.records.centerline_paths import (
    NET_NAME_PROPERTY,
    PIECE_NUMBER_PROPERTY,
    path_pieces,
)
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.verify.gds_lengths import (
    GdsFileView,
    net_ends_of_schematic,
    report_net_lengths,
)

WIDTH_DBU = 500
ENDS = (("a", "o1"), ("b", "o1"))


@dataclass(frozen=True)
class _Path:
    """One path of the centre-line layer: a piece of the line of `name`."""

    name: str | None
    points: list[tuple[int, int]]
    number: int | None = 0
    width: int = WIDTH_DBU


def _line(name: str, points: list[tuple[int, int]], max_point_count: int) -> list[_Path]:
    """The line of `name` cut as the writer cuts it, the last piece first."""
    pieces = path_pieces(points, max_point_count)
    return [_Path(name, piece, number) for number, piece in enumerate(pieces)][::-1]


def _write(
    path: Path,
    strips: list[list[tuple[int, int]]],
    pins: dict[str, tuple[int, int]],
    *,
    pieces: list[kdb.Polygon] | None = None,
    more_pins: list[tuple[str, tuple[int, int]]] | None = None,
    paths: list[_Path] | None = None,
) -> Path:
    """A file with one pin instance per entry of `pins` and one strip per centre line (dbu).

    `paths` go on the centre-line layer, each with the properties it names.
    """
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
    for line in paths or []:
        properties = {NET_NAME_PROPERTY: line.name, PIECE_NUMBER_PROPERTY: line.number}
        top.shapes(layout.layer(*CENTERLINE_LAYER)).insert(
            kdb.PathWithProperties(
                kdb.Path([kdb.Point(x, y) for x, y in line.points], line.width),
                {key: value for key, value in properties.items() if value is not None},
            )
        )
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
        (
            f"LENGTHS file={file} nets=1 measured=1 not_measured=0 total_um=100.000 "
            "measure=sides drawing_checked=0 drawing_unequal=0 shapes_of_no_net=0"
        ),
    ]


def test_the_command_ends_with_two_on_a_file_that_is_no_layout(tmp_path: Path) -> None:
    from photonic_router import __main__ as entry

    file = tmp_path / "no.gds"
    file.write_text("not a layout")
    with pytest.raises(SystemExit) as stop:
        entry.main(["lengths", "benes_4x4_flat", str(file)])
    assert stop.value.code == 2


# --- a file with paths (decision 0018) ---

BEND = [(0, 0), (50_000, 0), (50_000, 40_000), (100_000, 40_000)]


def _wave(count: int) -> list[tuple[int, int]]:
    """A line of `count` points, a sine of 20 um over steps of 1 um."""
    return [(1000 * index, round(20_000 * math.sin(index / 200))) for index in range(count)]


@pytest.mark.parametrize(
    "points",
    [
        [(0, 0), (1_000_000, 0)],
        [(0, 0), (707_107, 707_107)],
        [(0, 0), (100_000, 0), *_arc(100_000, 10_000, 10_000, 270, 360)[1:], (110_000, 90_000)],
        _serpentine(24),
    ],
    ids=["straight", "diagonal", "arc", "serpentine"],
)
def test_a_strip_written_with_its_path_has_the_length_of_the_path(
    tmp_path: Path, points: list[tuple[int, int]]
) -> None:
    """The sum over the integer points, where the sides of the diagonal are off by nanometres."""
    file = _write(
        tmp_path / "p.gds",
        [points],
        {"a": points[0], "b": points[-1]},
        paths=[_Path("n", points)],
    )
    view = GdsFileView.read(file)
    assert view.has_paths
    assert view.shapes_of_no_net == 0
    result = view.net_length("n", ENDS)
    assert result.measure == "path"
    assert result.length_um == pytest.approx(_length_um(points), abs=1e-6)
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is True
    assert drawing.reason == ""


def test_a_path_may_run_from_the_second_port_to_the_first(tmp_path: Path) -> None:
    file = _write(
        tmp_path / "r.gds", [BEND], {"a": BEND[0], "b": BEND[-1]}, paths=[_Path("n", BEND[::-1])]
    )
    view = GdsFileView.read(file)
    assert view.net_length("n", ENDS).length_um == pytest.approx(140.0, abs=1e-9)
    assert view.net_drawing("n", ENDS).equal is True


@pytest.mark.parametrize(("shift", "equal"), [(1, True), (2, True), (3, False), (5, False)])
def test_the_drawing_is_its_path_to_under_two_nanometres(
    tmp_path: Path, shift: int, equal: bool
) -> None:
    """The run in the middle of the path lies `shift` nm beside the one of the strip."""
    moved = [BEND[0], (50_000 + shift, 0), (50_000 + shift, 40_000), BEND[-1]]
    file = _write(
        tmp_path / "m.gds", [BEND], {"a": BEND[0], "b": BEND[-1]}, paths=[_Path("n", moved)]
    )
    view = GdsFileView.read(file)
    assert view.net_length("n", ENDS).length_um == pytest.approx(140.0, abs=1e-9)
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is equal
    if not equal:
        assert drawing.left_over_um2 > 0.0
        assert drawing.reason.startswith("the polygon and the widened path differ by ")


def test_a_path_of_another_width_is_not_the_drawing(tmp_path: Path) -> None:
    file = _write(
        tmp_path / "w.gds",
        [BEND],
        {"a": BEND[0], "b": BEND[-1]},
        paths=[_Path("n", BEND, width=WIDTH_DBU + 100)],
    )
    view = GdsFileView.read(file)
    assert view.net_length("n", ENDS).measured
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is False
    assert drawing.reason == "the path is 0.6 um wide and the polygon 0.5 um at a port"


def test_a_file_without_paths_is_measured_from_the_sides_and_says_so(tmp_path: Path) -> None:
    file = _write(tmp_path / "s.gds", [BEND], {"a": BEND[0], "b": BEND[-1]})
    view = GdsFileView.read(file)
    assert not view.has_paths
    result = view.net_length("n", ENDS)
    assert result.measure == "sides"
    assert result.length_um == pytest.approx(140.0, abs=0.005)
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is None
    assert drawing.reason == "the file has no paths"


HALVES = ([(0, 0), (50_000, 0)], [(50_000, 0), (100_000, 0)])


@pytest.mark.parametrize(
    ("paths", "reason"),
    [
        # the second piece begins 3 nm after the end of the first
        (
            [_Path("n", HALVES[0], 0), _Path("n", [(50_003, 0), (100_000, 0)], 1)],
            (
                "piece 1 of the path begins at (50003, 0) and piece 0 ends at (50000, 0) "
                "(database units)"
            ),
        ),
        ([_Path("n", HALVES[0], 0), _Path("n", HALVES[1], 2)], "the path has no piece numbered 1"),
        ([_Path("n", HALVES[1], 1)], "the path has no piece numbered 0"),
        # a file routed twice holds the old path beside the new one
        (
            [_Path("n", [(0, 0), (100_000, 0)]), _Path("n", [(0, 0), (100_000, 0)])],
            "the file has 2 paths named n",
        ),
        (
            [_Path("n", HALVES[0], 0), _Path("n", HALVES[1], 1), _Path("n", HALVES[1], 1)],
            "2 pieces of the path are numbered 1",
        ),
        (
            [_Path("n", HALVES[0], 0), _Path("n", HALVES[1], 1, width=WIDTH_DBU + 2)],
            "the pieces of the path differ in width: [500, 502] database units",
        ),
        (
            [_Path("n", [(0, 0), (100_000, 0)], None)],
            "a path named n has no piece number (property 1: None)",
        ),
        # the path stops 5 nm before the port, the strip does not
        (
            [_Path("n", [(0, 0), (99_995, 0)])],
            "the path runs from (0, 0) to (99.995, 0) um and ends beside port b,o1 at (100, 0) um",
        ),
        # the file has paths, and none of this net
        ([_Path("m", [(0, 0), (100_000, 0)])], "the file has no path named n"),
    ],
)
def test_a_net_without_a_usable_path_is_not_measured_and_not_read_from_the_sides(
    tmp_path: Path, paths: list[_Path], reason: str
) -> None:
    """The strip is whole in every case: the sides would give 100 um."""
    file = _write(
        tmp_path / "x.gds", [[(0, 0), (100_000, 0)]], {"a": (0, 0), "b": (100_000, 0)}, paths=paths
    )
    view = GdsFileView.read(file)
    assert view.has_paths
    result = view.net_length("n", ENDS)
    assert not result.measured
    assert result.measure == "path"
    assert result.reason == reason
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is None
    assert drawing.reason == reason


def test_a_line_of_nine_thousand_points_in_three_pieces_is_read_as_one(tmp_path: Path) -> None:
    """Cut as the writer cuts it, the pieces in the file last first."""
    points = _wave(9000)
    paths = _line("n", points, GDS_MAX_VERTEX_COUNT)
    assert [len(piece.points) for piece in paths] == [1002, 4000, 4000]
    file = _write(tmp_path / "l.gds", [points], {"a": points[0], "b": points[-1]}, paths=paths)
    view = GdsFileView.read(file)
    assert view.paths["n"].points == tuple(points)
    assert view.net_length("n", ENDS).length_um == pytest.approx(_length_um(points), abs=1e-6)
    assert view.net_drawing("n", ENDS).equal is True


def test_the_pieces_are_joined_before_they_are_widened(tmp_path: Path) -> None:
    """Cut inside a bend, the union of the flush pieces lacks a wedge the whole strip has."""
    points = [(0, 0), (50_000, 0), (90_000, 30_000)]
    file = _write(
        tmp_path / "j.gds", [points], {"a": points[0], "b": points[-1]}, paths=_line("n", points, 2)
    )
    view = GdsFileView.read(file)
    assert view.net_drawing("n", ENDS).equal is True
    strip = kdb.Region(kdb.Path([kdb.Point(x, y) for x, y in points], WIDTH_DBU).polygon())
    union = kdb.Region()
    for start, end in itertools.pairwise(points):
        union += kdb.Region(kdb.Path([kdb.Point(*start), kdb.Point(*end)], WIDTH_DBU).polygon())
    assert not (strip ^ union).sized(-1).is_empty()


def test_a_shape_of_the_layer_that_names_no_net_is_counted(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A path without a name, and a box; alone they make no file with paths."""
    import photonic_router.circuits as circuits

    monkeypatch.setattr(circuits, "read_circuit", lambda _name: _circuit(("n", "a,o1", "b,o1")))
    line = [(0, 0), (100_000, 0)]
    for name, paths, has_paths in [
        ("only", [_Path(None, line)], False),
        ("beside", [_Path(None, line), _Path("n", line)], True),
    ]:
        layout = kdb.Layout()
        layout.read(
            str(_write(tmp_path / "in.gds", [line], {"a": (0, 0), "b": line[-1]}, paths=paths))
        )
        layout.top_cell().shapes(layout.layer(*CENTERLINE_LAYER)).insert(kdb.Box(0, 0, 10, 10))
        file = tmp_path / f"{name}.gds"
        layout.write(str(file))
        view = GdsFileView.read(file)
        assert view.shapes_of_no_net == 2
        assert view.has_paths is has_paths
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            assert report_net_lengths("any", file) == 0
        last = out.getvalue().splitlines()[-1]
        assert last.endswith(
            f"measure={'path' if has_paths else 'sides'} drawing_checked={int(has_paths)} "
            "drawing_unequal=0 shapes_of_no_net=2"
        )


def test_a_net_through_a_component_has_a_whole_path_and_its_drawing_is_not_checked(
    tmp_path: Path,
) -> None:
    """The polygon is cut between the ports of `c` and `d`, as at a crossing component."""
    line = [(0, 0), (100_000, 0)]
    pins = {"a": (0, 0), "b": (100_000, 0), "c": (40_000, 0), "d": (60_000, 0)}
    strips = [[(0, 0), (40_000, 0)], [(60_000, 0), (100_000, 0)]]
    view = GdsFileView.read(_write(tmp_path / "c.gds", strips, pins, paths=[_Path("n", line)]))
    assert view.net_length("n", ENDS).length_um == pytest.approx(100.0, abs=1e-9)
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is None
    assert drawing.reason == "the polygon is cut at c and d, which the net runs through"


def test_a_polygon_that_stops_short_of_a_component_is_not_taken_for_a_cut_one(
    tmp_path: Path,
) -> None:
    """The same file without the instance `d`: the second piece ends at nothing."""
    line = [(0, 0), (100_000, 0)]
    pins = {"a": (0, 0), "b": (100_000, 0), "c": (40_000, 0)}
    strips = [[(0, 0), (40_000, 0)], [(60_000, 0), (100_000, 0)]]
    view = GdsFileView.read(_write(tmp_path / "s.gds", strips, pins, paths=[_Path("n", line)]))
    drawing = view.net_drawing("n", ENDS)
    assert drawing.equal is False
    assert drawing.reason == "the two ports are not joined by one polygon"


GRID_PINS = {"a": (0, 0), "b": (100_000, 0), "tile": (40_000, 0), "tile_2": (60_000, 0)}
GRID_STRIPS = [[(0, 0), (40_000, 0)], [(60_000, 0), (100_000, 0)]]


def test_a_net_through_a_crossing_grid_is_measured_in_its_pieces(tmp_path: Path) -> None:
    """Two paths named after the net, each between a port of the net and a port of a tile."""
    paths = [_Path("n__to_grid", GRID_STRIPS[0]), _Path("n__from_grid", GRID_STRIPS[1])]
    view = GdsFileView.read(_write(tmp_path / "g.gds", GRID_STRIPS, GRID_PINS, paths=paths))
    whole = view.net_length("n", ENDS)
    assert not whole.measured
    assert whole.reason == (
        "the net is drawn in 2 piece(s) through a crossing grid (n__to_grid, n__from_grid); "
        "the file holds no line for the way through the grid"
    )
    assert view.net_drawing("n", ENDS).equal is None
    pieces = view.grid_pieces("n", ENDS)
    assert [(piece.name, piece.ends) for piece in pieces] == [
        ("n__to_grid", (("a", "o1"), ("tile", "o1"))),
        ("n__from_grid", (("tile_2", "o1"), ("b", "o1"))),
    ]
    for piece in pieces:
        assert piece.ends is not None
        assert view.net_length(piece.name, piece.ends).length_um == pytest.approx(40.0, abs=1e-9)
        assert view.net_drawing(piece.name, piece.ends).equal is True


def test_a_piece_whose_ends_are_not_found_says_why(tmp_path: Path) -> None:
    """One piece ends where the file has no port, the other at no port of the net."""
    paths = [
        _Path("n__to_grid", [(0, 0), (30_000, 0)]),
        _Path("n__via1", GRID_STRIPS[1][::-1]),
        _Path("n__from_grid", [(60_000, 0), (40_000, 0)]),
    ]
    view = GdsFileView.read(_write(tmp_path / "g.gds", GRID_STRIPS, GRID_PINS, paths=paths))
    pieces = view.grid_pieces("n", ENDS)
    assert [(piece.name, piece.ends, piece.reason) for piece in pieces] == [
        ("n__to_grid", None, "the path ends at (30, 0) um, where the file has no port"),
        ("n__via1", (("b", "o1"), ("tile_2", "o1")), ""),
        ("n__from_grid", None, "the path ends at no port of its own of the net n"),
    ]
    assert view.grid_pieces("m", ENDS) == []


def test_the_command_lists_the_pieces_of_a_net_through_a_grid(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import photonic_router.circuits as circuits

    monkeypatch.setattr(circuits, "read_circuit", lambda _name: _circuit(("n", "a,o1", "b,o1")))
    paths = [_Path("n__to_grid", GRID_STRIPS[0]), _Path("n__from_grid", [(60_000, 0), (99_000, 0)])]
    file = _write(tmp_path / "g.gds", GRID_STRIPS, GRID_PINS, paths=paths)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert report_net_lengths("any", file) == 1
    assert out.getvalue().splitlines() == [
        (
            "n: not measured: the net is drawn in 2 piece(s) through a crossing grid "
            "(n__to_grid, n__from_grid); the file holds no line for the way through the grid"
        ),
        "n__from_grid: not measured: the path ends at (99, 0) um, where the file has no port",
        "n__to_grid: 40.0000 um, drawing equal",
        (
            f"LENGTHS file={file} nets=1 measured=0 not_measured=1 total_um=0.000 measure=path "
            "drawing_checked=1 drawing_unequal=0 shapes_of_no_net=0 grid_pieces=2 "
            "grid_pieces_measured=1"
        ),
    ]


def test_the_command_ends_with_one_when_a_drawing_is_not_its_path(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Every net is measured; `m` is drawn 5 nm beside its path in the middle."""
    import photonic_router.circuits as circuits

    monkeypatch.setattr(
        circuits,
        "read_circuit",
        lambda _name: _circuit(("n", "a,o1", "b,o1"), ("m", "c,o1", "d,o1")),
    )
    lower = [(x, y - 100_000) for x, y in BEND]
    moved = [lower[0], (50_005, -100_000), (50_005, -60_000), lower[-1]]
    pins = {"a": BEND[0], "b": BEND[-1], "c": lower[0], "d": lower[-1]}
    file = _write(
        tmp_path / "u.gds", [BEND, lower], pins, paths=[_Path("n", BEND), _Path("m", moved)]
    )
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert report_net_lengths("any", file) == 1
    lines = out.getvalue().splitlines()
    assert lines[0].startswith("m: 140.0000 um, drawing unequal: the polygon and the widened path")
    assert lines[1:] == [
        "n: 140.0000 um, drawing equal",
        (
            f"LENGTHS file={file} nets=2 measured=2 not_measured=0 total_um=280.000 measure=path "
            "drawing_checked=2 drawing_unequal=1 shapes_of_no_net=0"
        ),
    ]


def _with_arcs(corner_points_dbu: list[tuple[int, int]], radius: int) -> list[tuple[int, int]]:
    """An axis-parallel line through `corner_points_dbu` with a quarter arc of `radius` at each corner."""
    points = [corner_points_dbu[0]]
    for before, at, after in zip(
        corner_points_dbu, corner_points_dbu[1:], corner_points_dbu[2:], strict=False
    ):
        into = (
            (at[0] > before[0]) - (at[0] < before[0]),
            (at[1] > before[1]) - (at[1] < before[1]),
        )
        out = ((after[0] > at[0]) - (after[0] < at[0]), (after[1] > at[1]) - (after[1] < at[1]))
        centre = (at[0] + radius * (out[0] - into[0]), at[1] + radius * (out[1] - into[1]))
        start = math.degrees(math.atan2(-out[1], -out[0]))
        left = into[0] * out[1] - into[1] * out[0] > 0
        arc = _arc(centre[0], centre[1], radius, start, start + (90 if left else -90))
        points += arc if arc[0] != points[-1] else arc[1:]
    if corner_points_dbu[-1] != points[-1]:
        points.append(corner_points_dbu[-1])
    return points


@pytest.mark.parametrize("case", ["OPA4", "OPA9", "OPA16", "ODL6", "BBA8A", "BBA8B", "BBA14"])
def test_the_paths_elite_committed_are_measured_to_their_known_length(
    case: str, tmp_path: Path
) -> None:
    """Strips the router did not make, with lengths known in closed form (design note 0010,
    section 4.3): the paths of `benchmarks/data/elite/<case>/final_paths.txt`, drawn with
    arcs of 5 um, the largest radius every one of them admits."""
    from benchmarks import elite

    radius = 5_000
    closed_form = elite.reference_lengths_um(case, radius / 1000.0)
    paths = elite.read_final_paths(case)
    lines = [
        _with_arcs([(round(x * 10_000), round(y * 10_000)) for x, y in path], radius)
        for path in paths
    ]
    pins = {}
    for index, line in enumerate(lines):
        pins[f"a{index}"], pins[f"b{index}"] = line[0], line[-1]

    view = GdsFileView.read(_write(tmp_path / f"{case}.gds", lines, pins))

    for index, line in enumerate(lines):
        measured = view.net_length(f"n{index}", ((f"a{index}", "o1"), (f"b{index}", "o1")))
        known = _length_um(line)
        assert measured.length_um is not None, measured
        assert abs(measured.length_um - known) <= 0.005 + 5e-6 * known
        # a sampled arc on the grid is within a nanometre of the arc of the closed form
        assert abs(closed_form[index] - known) <= 0.001 * elite.corners(paths[index])

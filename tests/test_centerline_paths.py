"""The centre line of a net is written as a GDS path beside its polygon (decision 0018)."""

from __future__ import annotations

import itertools
from pathlib import Path

import gdsfactory as gf
import klayout.db as kdb
import pytest
from gdsfactory.schematic import Instance, Placement, Schematic
from photonic_router import cli, run_arguments
from photonic_router.circuit_error import CircuitError
from photonic_router.circuits import read_circuit
from photonic_router.circuits.gds_result import write_file_with_routes
from photonic_router.gds.gds_write_options import (
    GDS_MAX_VERTEX_COUNT,
    centerline_paths_on,
    gds_save_options,
)
from photonic_router.records.centerline_paths import (
    NET_NAME_PROPERTY,
    PIECE_NUMBER_PROPERTY,
    CenterlinePaths,
    path_pieces,
    route_width_units,
    shape_count_on_layer,
    write_centerline_path,
)
from photonic_router.records.file_grid import grid_points
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.records.obstacle_config import default_obstacle_layers
from photonic_router.records.polygon_realization import (
    RealizationGeometry,
    realize_routed_net_records,
)
from photonic_router.records.route_keys import PortRef
from photonic_router.records.route_types import RoutedNetRecord
from photonic_router.routing.options import RealizationOptions
from photonic_router.routing_layers import CENTERLINE_LAYER, get_routing_obstacle_layers

from tests.fixtures.gds_circuits import write_gds_and_netlist

DBU_UM = 0.001
PATHS = CenterlinePaths(layer=CENTERLINE_LAYER, max_point_count=GDS_MAX_VERTEX_COUNT)


def _record(name: str, line: list[tuple[float, float]]) -> RoutedNetRecord:
    return RoutedNetRecord(
        net_name=name,
        source=PortRef("a", "o1"),
        target=PortRef("b", "o1"),
        route_obj=None,
        total_length_um=0.0,
        corrected_centerline_um=tuple(line),
    )


def _staircase(point_count: int) -> list[tuple[float, float]]:
    """A line of `point_count` points that turns at every one; off the grid by 0.2 nm."""
    return [(0.5 * (index // 2) + 0.0002, 0.5 * ((index + 1) // 2)) for index in range(point_count)]


def _paths(layout: kdb.Layout) -> list[kdb.Shape]:
    index = layout.find_layer(*CENTERLINE_LAYER)
    return [] if index is None else list(layout.top_cell().shapes(index).each())


def _read(gds_file: Path) -> kdb.Layout:
    layout = kdb.Layout()
    layout.read(str(gds_file))
    return layout


def test_the_layer_is_201_and_no_obstacle_list_holds_it() -> None:
    assert CENTERLINE_LAYER == (201, 0)
    assert CENTERLINE_LAYER not in get_routing_obstacle_layers(include_heaters=False)
    assert CENTERLINE_LAYER not in get_routing_obstacle_layers(include_heaters=True)
    assert CENTERLINE_LAYER not in default_obstacle_layers((1, 0), include_heater_obstacles=True)


@pytest.mark.parametrize(
    ("point_count", "piece_lengths"),
    [(2, [2]), (4000, [4000]), (4001, [4000, 2]), (9000, [4000, 4000, 1002])],
)
def test_a_line_is_cut_into_pieces_that_join_end_to_start(
    point_count: int, piece_lengths: list[int]
) -> None:
    points = [(index, index % 7) for index in range(point_count)]

    pieces = path_pieces(points, GDS_MAX_VERTEX_COUNT)

    assert [len(piece) for piece in pieces] == piece_lengths
    assert all(after[0] == before[-1] for before, after in itertools.pairwise(pieces))
    assert pieces[0] + [point for piece in pieces[1:] for point in piece[1:]] == points


def test_pieces_need_two_points_and_room_for_two() -> None:
    with pytest.raises(ValueError, match="needs two points, got 1"):
        path_pieces([(0, 0)], GDS_MAX_VERTEX_COUNT)
    with pytest.raises(ValueError, match="room for two points, got 1"):
        path_pieces([(0, 0), (1, 0)], 1)


def test_a_line_of_9000_points_is_three_paths_that_klayout_reads_without_a_warning(
    tmp_path: Path, capfd: pytest.CaptureFixture[str]
) -> None:
    line = _staircase(9000)
    layout = gf.Component("line_of_9000_points")
    width = route_width_units(0.5, DBU_UM)

    written = write_centerline_path(
        layout, _record("long net", line), paths=PATHS, width_units=width
    )
    gds_file = tmp_path / "long.gds"
    layout.write_gds(gds_file, save_options=gds_save_options())
    capfd.readouterr()
    read = _read(gds_file)  # the shapes live as long as their layout
    paths = _paths(read)
    read_output = capfd.readouterr()

    assert written == 3
    assert read_output.out == ""
    assert read_output.err == ""
    assert all(shape.is_path() for shape in paths)
    by_number = {int(shape.property(PIECE_NUMBER_PROPERTY)): shape.path for shape in paths}
    assert sorted(by_number) == [0, 1, 2]
    assert {shape.property(NET_NAME_PROPERTY) for shape in paths} == {"long net"}
    pieces = [[(p.x, p.y) for p in by_number[n].each_point()] for n in (0, 1, 2)]
    assert [len(piece) for piece in pieces] == [4000, 4000, 1002]
    assert all(after[0] == before[-1] for before, after in itertools.pairwise(pieces))
    joined = pieces[0] + pieces[1][1:] + pieces[2][1:]
    assert joined == grid_points(line, DBU_UM)
    for path in by_number.values():
        assert (path.width, path.bgn_ext, path.end_ext, path.round) == (500, 0, 0, False)


def test_an_uncut_path_of_that_length_is_what_klayout_warns_about_or_refuses(
    tmp_path: Path, capfd: pytest.CaptureFixture[str]
) -> None:
    """Why the writer cuts: KLayout writes a path of any length as one record."""
    layout = gf.Component("uncut_line")
    uncut = CenterlinePaths(layer=CENTERLINE_LAYER, max_point_count=9000)
    write_centerline_path(
        layout, _record("long net", _staircase(9000)), paths=uncut, width_units=500
    )
    gds_file = tmp_path / "uncut.gds"
    layout.write_gds(gds_file, save_options=gds_save_options())
    capfd.readouterr()

    try:
        _read(gds_file)
        refused = False
    except RuntimeError:
        refused = True

    assert refused or capfd.readouterr().err != ""


def test_a_width_off_the_grid_is_refused_with_the_switch_named() -> None:
    assert route_width_units(0.5, DBU_UM) == 500
    assert route_width_units(0.45, DBU_UM) == 450
    with pytest.raises(
        ValueError, match=r"0\.5005 um is no whole number.*--centerline-paths false"
    ):
        route_width_units(0.5005, DBU_UM)


def test_a_line_that_is_one_point_on_the_grid_is_an_error_that_names_the_net() -> None:
    layout = gf.Component("no_line")
    record = _record("short net", [(0.0, 0.0), (0.0002, 0.0001)])

    with pytest.raises(RuntimeError, match="net 'short net' has no centre line to write"):
        write_centerline_path(layout, record, paths=PATHS, width_units=500)


def test_the_paths_cannot_be_on_the_route_layer() -> None:
    geometry = RealizationGeometry(
        realization_grid_spec=(10, 10, 1.0, 0.0, 0.0),
        route_layer=(1, 0),
        centerline_paths=CenterlinePaths(layer=(1, 0), max_point_count=GDS_MAX_VERTEX_COUNT),
    )

    with pytest.raises(ValueError, match="cannot be on the route layer"):
        realize_routed_net_records(gf.Component("same_layer"), [], geometry=geometry)


def test_without_a_layer_there_are_no_paths_and_a_session_writes_none_unasked() -> None:
    assert centerline_paths_on(None) is None
    assert centerline_paths_on(CENTERLINE_LAYER) == PATHS
    assert RealizationOptions().centerline_layer is None


def test_the_flag_parses_and_is_on_unless_switched_off() -> None:
    parser = run_arguments.build_arg_parser()

    assert (
        run_arguments.flow_options_of(parser.parse_args(["x"])).output.write_centerline_paths
        is True
    )
    off = parser.parse_args(["x", "--centerline-paths", "false"])
    assert run_arguments.flow_options_of(off).output.write_centerline_paths is False
    with pytest.raises(SystemExit):
        parser.parse_args(["x", "--centerline-paths", "perhaps"])


# --- the file of the user with the routes added -----------------------------


def _two_mmis(tmp_path: Path) -> Path:
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=300, y=50))
    gds_file = tmp_path / "two.gds"
    write_gds_and_netlist(schematic, gds_file)
    return gds_file


def _draw_on_the_path_layer(gds_file: Path, shape: kdb.Box | kdb.Text) -> None:
    layout = _read(gds_file)
    layout.top_cell().shapes(layout.layer(*CENTERLINE_LAYER)).insert(shape)
    layout.write(str(gds_file))


def _layout_with_a_path(gds_file: Path) -> gf.Component:
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    record = _record("net_0", [(100.0, 0.0), (150.0002, 0.0), (200.0, 50.0)])
    write_centerline_path(layout, record, paths=PATHS, width_units=500)
    return layout


def test_the_paths_reach_the_file_with_the_routes_as_paths_with_their_properties(
    tmp_path: Path,
) -> None:
    gds_file = _two_mmis(tmp_path)
    layout = _layout_with_a_path(gds_file)
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    (shape,) = _paths(result)
    assert shape.is_path()
    assert shape.property(NET_NAME_PROPERTY) == "net_0"
    assert int(shape.property(PIECE_NUMBER_PROPERTY)) == 0
    assert [(p.x, p.y) for p in shape.path.each_point()] == [
        (100000, 0),
        (150000, 0),
        (200000, 50000),
    ]
    assert (shape.path.width, shape.path.bgn_ext, shape.path.end_ext) == (500, 0, 0)


@pytest.mark.parametrize(
    "drawn", [kdb.Box(0, 0, 1000, 1000), kdb.Text("note", kdb.Trans())], ids=["shape", "text"]
)
def test_a_file_that_draws_on_the_path_layer_is_not_mixed_with_the_paths(
    drawn: kdb.Box | kdb.Text, tmp_path: Path
) -> None:
    gds_file = _two_mmis(tmp_path)
    layout = _layout_with_a_path(gds_file)
    _draw_on_the_path_layer(gds_file, drawn)
    out_file = tmp_path / "out.gds"

    with pytest.raises(CircuitError) as refused:
        write_file_with_routes(gds_file, layout, out_file)

    assert "holds 1 shape(s) or text(s) on layer 201/0" in str(refused.value)
    assert "--centerline-paths false" in str(refused.value)
    assert not out_file.exists()


def test_without_paths_a_file_that_draws_on_the_path_layer_is_written_as_it_is(
    tmp_path: Path,
) -> None:
    gds_file = _two_mmis(tmp_path)
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    _draw_on_the_path_layer(gds_file, kdb.Text("note", kdb.Trans()))
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    (shape,) = _paths(result)
    assert shape.is_text()


def test_a_run_ends_before_routing_when_the_circuit_draws_on_the_path_layer(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    gds_file = _two_mmis(tmp_path)
    _draw_on_the_path_layer(gds_file, kdb.Box(0, 0, 1000, 1000))
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    assert shape_count_on_layer(layout, CENTERLINE_LAYER) == 1
    assert shape_count_on_layer(layout, (202, 0)) == 0

    with pytest.raises(CircuitError) as stopped:
        cli.main([str(gds_file)])

    assert "the circuit draws 1 shape(s) on layer 201/0" in str(stopped.value)
    assert "--centerline-paths false" in str(stopped.value)
    assert not (tmp_path / "build" / "routed_two.gds").exists()

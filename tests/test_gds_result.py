"""The routed result of a GDS circuit is the user's file with the routes added."""

from __future__ import annotations

import importlib
from pathlib import Path

import gdsfactory as gf
import klayout.db as kdb
import pytest
from gdsfactory.schematic import Instance, Net, Placement, Schematic
from photonic_router.circuits import read_circuit
from photonic_router.circuits.gds_result import _on_the_grid_of_the_file, write_file_with_routes
from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE
from photonic_router.gds.instance_names import name_of_instance
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.verify.gds_connectivity import check_connectivity
from photonic_router.verify.gds_lengths import GdsFileView, given_top_shapes

from tests.fixtures.gds_circuits import remove_instance_names, write_gds_and_netlist

REPO_ROOT = Path(__file__).resolve().parents[1]


def _flat(layout: kdb.Layout, top: kdb.Cell) -> dict[tuple[int, int], kdb.Region]:
    """Per layer with shapes, everything below `top`, in micrometres times 1000."""
    scale = kdb.ICplxTrans(layout.dbu / 0.001)
    flat = {}
    for index in layout.layer_indexes():
        shapes = layout.begin_shapes(top.cell_index(), index)
        shapes.shape_flags = kdb.Shapes.SRegions  # a text draws nothing
        region = kdb.Region(shapes)
        if not region.is_empty():
            info = layout.get_info(index)
            flat[(info.layer, info.datatype)] = region.transformed(scale)
    return flat


def _same_shapes(routed: gf.Component, result: kdb.Layout) -> None:
    of_router = _flat(routed.kcl.layout, routed.kdb_cell)
    of_file = _flat(result, result.top_cell())
    assert of_router
    assert of_router.keys() == of_file.keys()
    assert {
        layer: (of_router[layer] ^ of_file[layer]).area() for layer in of_router
    } == dict.fromkeys(of_router, 0)


def _read(gds_file: Path) -> kdb.Layout:
    layout = kdb.Layout()
    layout.read(str(gds_file))
    return layout


def _two_mmis(tmp_path: Path, *, net: bool = False) -> Path:
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=300, y=50))
    if net:
        schematic.add_net(Net(p1="a,o3", p2="b,o2", name="n"))
    gds_file = tmp_path / "two.gds"
    write_gds_and_netlist(schematic, gds_file)
    return gds_file


@pytest.mark.e2e
@pytest.mark.parametrize(
    ("benchmark", "flags", "added_cells"),
    [
        ("benes_4x4", ["--crossings", "true"], True),
        ("heater_s_mod", ["--path-length-matching", "false"], False),
    ],
)
def test_the_written_gds_is_the_file_with_what_the_router_added(
    benchmark: str,
    flags: list[str],
    added_cells: bool,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Routed with crossings (cells the router adds) and with the electrical routing
    (wires and pads): the result draws what the router's own layout draws, on every
    layer, and holds every cell of the file under its name, with the top cell."""
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    gds_file = tmp_path / "chip.gds"
    write_gds_and_netlist(
        importlib.import_module(f"benchmarks.{benchmark}").build_schematic(), gds_file
    )
    toml = REPO_ROOT / "benchmarks" / f"{benchmark}.toml"
    if toml.exists():
        (tmp_path / "chip.toml").write_text(toml.read_text(encoding="utf-8"), encoding="utf-8")
    given = _read(gds_file)

    routed = cli.main([str(gds_file), *flags])

    result = _read(tmp_path / "build" / "routed_chip.gds")
    _same_shapes(routed, result)
    assert result.top_cell().name == given.top_cell().name
    given_cells = {cell.name for cell in given.each_cell()}
    result_cells = {cell.name for cell in result.each_cell()}
    assert given_cells <= result_cells
    assert (result_cells > given_cells) == added_cells
    waveguides = result.layer(1, 0)
    assert not result.top_cell().shapes(waveguides).is_empty()
    assert given.top_cell().shapes(given.layer(1, 0)).is_empty()


def test_a_cell_the_router_adds_under_a_name_of_the_file_stands_beside_that_cell(
    tmp_path: Path,
) -> None:
    """The file was written in this process, so the `mmi2x2` of gdsfactory has the name
    of the file's cell. Added as a third instance, it must not replace that cell."""
    gds_file = _two_mmis(tmp_path)
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    layout.add_ref(gf.get_component("mmi2x2"), name="added").move((600, 0))
    layout.add_polygon([(100, 0), (200, 0), (200, 1), (100, 1)], layer=(1, 0))
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    _same_shapes(layout, result)
    assert sum(1 for _ in result.top_cell().each_inst()) == 3
    assert result.cells() == _read(gds_file).cells() + 1


def test_each_shape_of_the_routed_top_cell_is_in_the_result_once(tmp_path: Path) -> None:
    gds_file = _two_mmis(tmp_path)
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    layout.add_polygon([(100, 0), (200, 0), (200, 1), (100, 1)], layer=(1, 0))
    layout.add_polygon([(100, 5), (200, 5), (200, 6), (100, 6)], layer=(1, 0))
    out_file = tmp_path / "build" / "out.gds"  # a directory that is not there yet

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    assert result.top_cell().shapes(result.layer(1, 0)).size() == 2


def test_nothing_is_written_when_a_copy_stands_at_another_place_than_in_the_file(
    tmp_path: Path,
) -> None:
    gds_file = _two_mmis(tmp_path)
    schematic = read_circuit(str(gds_file)).schematic
    moved = Schematic()
    moved.add_instance("a", schematic.netlist.instances["a"], schematic.placements["a"])
    moved.add_instance("b", schematic.netlist.instances["b"], Placement(x=411, y=50))
    out_file = tmp_path / "out.gds"

    assert not write_file_with_routes(gds_file, layout_from_schematic(moved), out_file)
    assert not out_file.exists()


@pytest.mark.parametrize(("dbu", "written"), [(0.0005, True), (0.002, False)])
def test_a_file_with_another_database_unit_gets_the_routes_only_when_they_fit_on_its_grid(
    dbu: float, written: bool, tmp_path: Path
) -> None:
    """A polygon and an added cell at odd nanometres: on a grid of 2 nm they would be moved."""
    gds_file = _two_mmis(tmp_path)
    scaled = _read(gds_file)
    scaled.transform(kdb.ICplxTrans(scaled.dbu / dbu))
    scaled.dbu = dbu
    scaled.write(str(gds_file))
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    layout.add_polygon([(100.001, 0), (200, 0), (200, 1.003), (100.001, 1.003)], layer=(1, 0))
    layout.add_ref(gf.get_component("straight", length=7), name="added").move((500.003, 0.001))
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file) == written

    assert out_file.exists() == written
    if written:
        _same_shapes(layout, _read(out_file))


def test_the_flow_writes_its_own_layout_and_names_the_fallback_when_the_file_cannot_take_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    from photonic_router.flow_reporting import write_or_show_routed_layout
    from photonic_router.records import fallbacks

    monkeypatch.chdir(tmp_path)
    gds_file = _two_mmis(tmp_path)
    schematic = read_circuit(str(gds_file)).schematic
    one = Schematic()
    one.add_instance("a", schematic.netlist.instances["a"], schematic.placements["a"])
    layout = layout_from_schematic(one)
    fallbacks.reset()

    write_or_show_routed_layout(
        benchmark_name="two", routed_layout=layout, show_klayout=False, circuit_file=gds_file
    )

    assert fallbacks.taken() == {"output.flat_copies": 1}
    assert "could not be written with the routes added" in caplog.text
    _same_shapes(layout, _read(tmp_path / "build" / "routed_two.gds"))


def test_nothing_is_written_when_the_router_added_an_array(tmp_path: Path) -> None:
    gds_file = _two_mmis(tmp_path)
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    layout.add_ref(
        gf.get_component("straight", length=5), columns=3, rows=2, column_pitch=20, row_pitch=20
    ).move((0, 700))
    out_file = tmp_path / "out.gds"

    assert not write_file_with_routes(gds_file, layout, out_file)
    assert not out_file.exists()


def test_nothing_is_written_when_the_routed_layout_lacks_a_cell_of_the_file(
    tmp_path: Path,
) -> None:
    gds_file = _two_mmis(tmp_path)
    schematic = read_circuit(str(gds_file)).schematic
    one = Schematic()
    one.add_instance("a", schematic.netlist.instances["a"], schematic.placements["a"])
    out_file = tmp_path / "out.gds"

    assert not write_file_with_routes(gds_file, layout_from_schematic(one), out_file)
    assert not out_file.exists()


def test_what_the_top_cell_of_the_file_draws_is_in_the_result_once(tmp_path: Path) -> None:
    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_polygon([(-60, -60), (60, -60), (60, 60), (-60, 60)], layer=(99, 0))
    top.add_label("chip 7", position=(0, 30), layer=(66, 0))
    gds_file = tmp_path / "frame.gds"
    top.write_gds(gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt top n1 n2 n3 n4\nXa n1 n2 n3 n4 mmi\n.ends\n",
        encoding="utf-8",
    )
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    _same_shapes(layout, result)
    frame = kdb.Region(result.top_cell().shapes(result.layer(99, 0)))
    assert frame.count() == 1
    assert [shape.text.string for shape in result.top_cell().shapes(result.layer(66, 0))] == [
        "chip 7"
    ]


def test_a_text_in_the_top_cell_of_the_file_is_in_the_result(tmp_path: Path) -> None:
    """The reader copies no text, so a top cell with texts only has no copy of its own."""
    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_label("chip 7", position=(0, 30), layer=(66, 0))
    gds_file = tmp_path / "text.gds"
    top.write_gds(gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt top n1 n2 n3 n4\nXa n1 n2 n3 n4 mmi\n.ends\n",
        encoding="utf-8",
    )
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    assert [shape.text.string for shape in result.top_cell().shapes(result.layer(66, 0))] == [
        "chip 7"
    ]


def _ports_in_meta_info(cell: kdb.Cell) -> dict[str, kdb.Trans]:
    return {
        record.value["name"]: record.value["trans"]
        for record in cell.each_meta_info()
        if record.name.startswith("kfactory:ports:")
    }


def test_an_added_instance_has_its_name_and_its_cell_its_ports_and_the_file_keeps_its_own(
    tmp_path: Path,
) -> None:
    """The added cell has the name of a cell of the file and gets a suffix; its instance is
    found by its name, and the view reads its ports. The instances of the file stay as read."""
    gds_file = _two_mmis(tmp_path)
    given = _read(gds_file)
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    component = gf.get_component("mmi2x2")
    layout.add_ref(component, name="added").move((600, 0))
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    result = _read(out_file)
    by_name = {name_of_instance(instance): instance for instance in result.top_cell().each_inst()}
    assert sorted(by_name) == ["a", "added", "b"]
    added = by_name["added"]
    assert added.properties() == {0: "added"}
    assert added.cell.name != by_name["a"].cell.name
    assert added.cell.name.startswith(by_name["a"].cell.name)
    assert _ports_in_meta_info(added.cell) == {
        str(port.name): port.trans for port in component.ports
    }
    for name in ("a", "b"):
        (before,) = [i for i in given.top_cell().each_inst() if i.property(0) == name]
        assert by_name[name].properties() == before.properties()
        assert _ports_in_meta_info(by_name[name].cell) == _ports_in_meta_info(before.cell)
    view = GdsFileView.read(out_file)
    assert (view.ports["added", "o1"].x_dbu, view.ports["added", "o1"].y_dbu) == (
        600_000 + component.ports["o1"].trans.disp.x,
        component.ports["o1"].trans.disp.y,
    )


def test_a_port_record_follows_its_cell_onto_a_grid_twice_as_fine() -> None:
    """Place times two, rotation and mirror kept; what is no integer place stays as it is."""
    to_file = kdb.ICplxTrans(2.0)
    record = {"name": "o1", "trans": kdb.Trans(1, True, 4000, -10), "port_type": "optical"}

    assert _on_the_grid_of_the_file(record, to_file) == {
        "name": "o1",
        "trans": kdb.Trans(1, True, 8000, -20),
        "port_type": "optical",
    }
    assert _on_the_grid_of_the_file(record, kdb.ICplxTrans(1.0)) == record
    in_um = {"name": "o1", "dcplx_trans": kdb.DCplxTrans(1.0, 22.5, False, 4.0, -0.01)}
    assert _on_the_grid_of_the_file(in_um, to_file) == in_um
    assert _on_the_grid_of_the_file({"arm": "crossing_arm"}, to_file) == {"arm": "crossing_arm"}
    assert _on_the_grid_of_the_file("crossing", to_file) == "crossing"


def test_the_ports_of_an_added_cell_are_at_their_place_in_a_file_with_a_finer_grid(
    tmp_path: Path,
) -> None:
    gds_file = _two_mmis(tmp_path)
    scaled = _read(gds_file)
    scaled.transform(kdb.ICplxTrans(2.0))
    scaled.dbu = 0.0005
    scaled.write(str(gds_file))
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    layout.add_ref(gf.get_component("straight", length=7), name="added").move((500.003, 0.001))
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    view = GdsFileView.read(out_file)
    assert view.dbu == 0.0005
    ends = {
        (view.ports["added", port].x_dbu, view.ports["added", port].y_dbu) for port in ("o1", "o2")
    }
    assert ends == {(1_000_006, 2), (1_014_006, 2)}


def test_an_added_cell_made_with_klayout_alone_keeps_the_meta_info_it_has(tmp_path: Path) -> None:
    """kfactory holds no ports for such a cell; setting its meta data would clear the cell's."""
    gds_file = _two_mmis(tmp_path)
    layout = layout_from_schematic(read_circuit(str(gds_file)).schematic)
    raw = layout.kcl.layout.create_cell("made_with_klayout")
    raw.shapes(layout.kcl.layout.layer(1, 0)).insert(kdb.Box(0, 0, 1000, 500))
    port = {"name": "o1", "trans": kdb.Trans(2, False, 0, 250)}
    raw.add_meta_info(kdb.LayoutMetaInfo("kfactory:ports:0", port, None, True))
    placed = layout.kdb_cell.insert(kdb.CellInstArray(raw.cell_index(), kdb.Trans(700_000, 0)))
    placed.set_property(0, "raw")
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout, out_file)

    assert _ports_in_meta_info(raw) == {"o1": kdb.Trans(2, False, 0, 250)}
    view = GdsFileView.read(out_file)
    assert (view.ports["raw", "o1"].x_dbu, view.ports["raw", "o1"].y_dbu) == (700_000, 250)


def test_a_file_whose_instances_have_no_name_is_read_back_under_the_names_of_the_reader(
    tmp_path: Path,
) -> None:
    """The reader names such an instance by its cell and place; the result keeps the
    instances as read, and the view of the result finds every port of the circuit."""
    gds_file = _two_mmis(tmp_path, net=True)
    renamed = remove_instance_names(gds_file)
    schematic = read_circuit(str(gds_file)).schematic
    assert set(schematic.netlist.instances) == set(renamed.values())
    assert all(name.startswith("mmi2x2") for name in renamed.values())
    out_file = tmp_path / "out.gds"

    assert write_file_with_routes(gds_file, layout_from_schematic(schematic), out_file)

    result = _read(out_file)
    assert all(instance.property(0) is None for instance in result.top_cell().each_inst())
    view = GdsFileView.read(out_file)
    assert set(view.instances) == set(renamed.values())
    assert view.instances_named_twice == frozenset()
    (net,) = schematic.nets
    for end in (net.p1, net.p2):
        instance, port = str(end).split(",")
        assert (instance, port) in view.ports


def _kinds_with_a_top_cell_that_draws_a_waveguide(
    tmp_path: Path, routes: list[list[tuple[float, float]]], *, set_aside: bool = True
) -> list[tuple[str, tuple[str, ...]]]:
    """The findings on the result of a GDS circuit whose top cell draws a strip on the route
    layer from (100, 100) to (160, 100.5) um, with `routes` added as route polygons."""
    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_polygon([(100, 100), (160, 100), (160, 100.5), (100, 100.5)], layer=(1, 0))
    gds_file = tmp_path / "own.gds"
    top.write_gds(gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt top n1 n2 n3 n4\nXa n1 n2 n3 n4 mmi\n.ends\n",
        encoding="utf-8",
    )
    schematic = read_circuit(str(gds_file)).schematic
    assert OWN_SHAPES_INSTANCE in schematic.netlist.instances
    layout = layout_from_schematic(schematic)
    for route in routes:
        layout.add_polygon(route, layer=(1, 0))
    out_file = tmp_path / "out.gds"
    assert write_file_with_routes(gds_file, layout, out_file)
    given_top = given_top_shapes(gds_file, OWN_SHAPES_INSTANCE) if set_aside else None
    view = GdsFileView.read(out_file, given_top=given_top)
    check = check_connectivity(view, {}, set(schematic.netlist.instances))
    return [(finding.kind, finding.instances) for finding in check.findings]


def test_what_the_top_cell_of_a_gds_circuit_draws_on_the_route_layer_is_no_route(
    tmp_path: Path,
) -> None:
    """It is part of the circuit as given; read without the given file it is a stray route."""
    assert _kinds_with_a_top_cell_that_draws_a_waveguide(tmp_path, []) == []
    assert _kinds_with_a_top_cell_that_draws_a_waveguide(tmp_path, [], set_aside=False) == [
        ("route_shape_of_no_net", ())
    ]


@pytest.mark.parametrize(
    "route",
    [
        [(130, 90), (130.5, 90), (130.5, 110), (130, 110)],
        [(160, 100), (200, 100), (200, 100.5), (160, 100.5)],
        [(100, 100), (160, 100), (160, 100.5), (100, 100.5)],
    ],
    ids=["across", "abutting, where the two would merge", "the same strip a second time"],
)
def test_a_route_on_what_the_top_cell_draws_is_reported_and_does_not_vanish(
    tmp_path: Path, route: list[tuple[float, float]]
) -> None:
    assert _kinds_with_a_top_cell_that_draws_a_waveguide(tmp_path, [route]) == [
        ("route_on_instance", (OWN_SHAPES_INSTANCE,)),
        ("route_shape_of_no_net", ()),
    ]


def test_a_stray_route_polygon_beside_what_the_top_cell_draws_is_still_reported(
    tmp_path: Path,
) -> None:
    stray = [(100, 300), (160, 300), (160, 300.5), (100, 300.5)]
    assert _kinds_with_a_top_cell_that_draws_a_waveguide(tmp_path, [stray]) == [
        ("route_shape_of_no_net", ())
    ]

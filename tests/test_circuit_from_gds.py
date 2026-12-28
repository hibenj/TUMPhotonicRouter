"""A circuit read from a GDS written by gdsfactory and a SPICE netlist beside it."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import gdsfactory as gf
import klayout.db as kdb
import pytest
from gdsfactory.schematic import Instance, Net, Placement, Schematic
from photonic_router.circuits import CircuitError, find_circuit, read_circuit
from photonic_router.records.layout_from_schematic import layout_from_schematic

from tests.fixtures.gds_circuits import remove_instance_names, write_gds_and_netlist
from tests.fixtures.synthetic_layouts import path_length_schematic

REPO_ROOT = Path(__file__).resolve().parents[1]


def _ports(layout: gf.Component) -> dict[tuple[str, str], tuple[object, ...]]:
    """Every port of every instance of a layout: place, direction, width and type."""
    return {
        (str(instance.name), str(port.name)): (
            round(port.center[0], 3),
            round(port.center[1], 3),
            port.orientation % 360.0,
            round(port.width, 3),
            str(port.port_type),
        )
        for instance in layout.insts
        for port in instance.ports
    }


def _shapes(layout: gf.Component) -> dict[tuple[int, int], kdb.Region]:
    """Per layer with shapes, everything the layout draws on it, the cells inside included."""
    inner = layout.kcl.layout
    shapes = {}
    for index in inner.layer_indexes():
        region = kdb.Region(inner.begin_shapes(layout.cell_index(), index))
        if not region.is_empty():
            info = inner.get_info(index)
            shapes[(info.layer, info.datatype)] = region
    return shapes


def _same_layout(first: Schematic, second: Schematic) -> None:
    """Both schematics become the same layout: the ports, and the shapes of every layer."""
    one, other = layout_from_schematic(first), layout_from_schematic(second)
    assert _ports(one) == _ports(other)
    shapes, other_shapes = _shapes(one), _shapes(other)
    assert shapes.keys() == other_shapes.keys()
    assert {
        layer: (shapes[layer] ^ other_shapes[layer]).area() for layer in shapes
    } == dict.fromkeys(shapes, 0)


def _netlist(gds_file: Path, top_lines: str, pins: str = "") -> None:
    """A netlist beside `gds_file` for a circuit of 2x2 MMIs, with these lines in its top."""
    gds_file.with_suffix(".cir").write_text(
        f".subckt mmi o1 o2 o3 o4\n.ends\n.subckt top {pins}\n{top_lines}\n.ends\n",
        encoding="utf-8",
    )


def _two_mmis(tmp_path: Path, second: str = "b") -> Path:
    """A GDS of two 2x2 MMIs `a` and `second`, without a netlist."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance(second, Instance(component="mmi2x2"), Placement(x=200, y=0))
    gds_file = tmp_path / "two.gds"
    write_gds_and_netlist(schematic, gds_file).unlink()
    return gds_file


def test_a_circuit_comes_back_from_its_gds_as_the_same_layout(tmp_path: Path) -> None:
    """Every turn and mirror; a heater has shapes on six layers and ten ports of two types."""
    schematic = Schematic()
    index = 0
    for rotation in (0, 90, 180, 270):
        for mirror in (False, True):
            for component in ("mmi1x2", "grating_coupler_te", "straight_heater_metal"):
                schematic.add_instance(
                    f"i{index}",
                    Instance(component=component),
                    Placement(x=100 * index, y=37.5 * index, rotation=rotation, mirror=mirror),
                )
                index += 1
    schematic.add_net(Net(p1="i0,o2", p2="i2,o1", name="first"))
    gds_file = tmp_path / "turns.gds"
    write_gds_and_netlist(schematic, gds_file)

    read = read_circuit(str(gds_file))

    assert read.name == "turns"
    _same_layout(read.schematic, schematic)


def test_a_component_is_named_by_its_kind_and_is_one_cell_however_often_it_is_read(
    tmp_path: Path,
) -> None:
    """The kind is the function that built the cell, as gdsfactory names it in the file."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=200, y=0))
    schematic.add_instance("h", Instance(component="straight_heater_metal"), Placement(x=0, y=90))
    gds_file = tmp_path / "kinds.gds"
    write_gds_and_netlist(schematic, gds_file)

    first = read_circuit(str(gds_file)).schematic.netlist.instances
    again = read_circuit(str(gds_file)).schematic.netlist.instances

    names = {name: str(instance.component) for name, instance in first.items()}
    assert names["a"] == names["b"]
    assert names["a"].startswith("mmi2x2_gds_")
    assert names["h"].startswith("straight_heater_metal_undercut_gds_")
    assert names == {name: str(instance.component) for name, instance in again.items()}
    assert gf.get_component(names["h"]).info["length"] == 320


@pytest.mark.parametrize("benchmark", ["heater_s_mod", "benes_4x4_flat", "cascade_12_compact"])
def test_a_circuit_read_from_a_gds_is_written_as_a_gds_and_read_again(
    benchmark: str, tmp_path: Path
) -> None:
    """Issue 269: the second reading was refused, the copy of a cell did not say its kind.
    Saved and read three times, the circuit is the same but for the keys in the names of
    its components, which are of the file."""
    import importlib

    from photonic_router.circuits.declarations import Declarations
    from photonic_router.circuits.gds_source import circuit_of_gds

    schematic = importlib.import_module(f"benchmarks.{benchmark}").build_schematic()
    reads = []
    for save in (1, 2, 3):
        gds_file = tmp_path / f"save_{save}.gds"
        netlist = write_gds_and_netlist(schematic, gds_file)
        reads.append(circuit_of_gds(gds_file, netlist, Declarations()))
        schematic = reads[-1].schematic

    def kind_of(component: str) -> str:
        return component.split("_gds_")[0]

    def said(read) -> dict[str, object]:
        placed = read.schematic
        return {
            "nets": [(net.name, net.p1, net.p2) for net in placed.nets],
            "kinds": {
                name: kind_of(instance.component)
                for name, instance in placed.netlist.instances.items()
            },
            "input ports": {
                kind_of(component): ports
                for component, ports in read.derived.tables.input_ports_by_component.items()
            },
            "delays": dict(read.derived.tables.internal_delays_um),
            "node types": dict(read.derived.tables.node_types),
            "missing": read.derived.missing,
            "facts": read.derived.facts,
            "warnings": read.warnings,
        }

    first, second, third = reads
    assert said(first) == said(second) == said(third)
    _same_layout(first.schematic, second.schematic)
    _same_layout(second.schematic, third.schematic)
    # each save writes the cells of the file it was read from, not cells the PDK builds anew
    components = {instance.component for instance in third.schematic.netlist.instances.values()}
    assert all("_gds_" in component for component in components)


def test_a_cell_with_cells_inside_is_read_whole_and_hides_no_cell_of_the_pdk(
    tmp_path: Path,
) -> None:
    """An `mzi` is made of bends, straights and MMIs: the copy is flat, and the PDK's
    own `mzi` and its parts are built afterwards as before."""
    schematic = Schematic()
    schematic.add_instance("m", Instance(component="mzi"), Placement(x=0, y=0, rotation=90))
    gds_file = tmp_path / "mzi.gds"
    write_gds_and_netlist(schematic, gds_file)

    read = read_circuit(str(gds_file)).schematic

    _same_layout(read, schematic)
    assert not list(gf.get_component(read.netlist.instances["m"].component).insts)
    assert list(gf.get_component("mzi", delta_length=20).insts)


def test_the_nets_are_the_netlists_with_names_in_capitals(tmp_path: Path) -> None:
    schematic = path_length_schematic()
    gds_file = tmp_path / "c.gds"
    write_gds_and_netlist(schematic, gds_file)

    read = read_circuit(str(gds_file)).schematic

    assert {frozenset((net.p1, net.p2)) for net in read.nets} == {
        frozenset((net.p1, net.p2)) for net in schematic.nets
    }
    assert sorted(net.name for net in read.nets) == sorted(
        net.name.upper() for net in schematic.nets
    )


def test_the_nets_are_in_the_order_of_their_first_appearance_on_the_instance_lines(
    tmp_path: Path,
) -> None:
    """Top to bottom and left to right; the pins of the top circuit, which KLayout's
    reader puts first, and a line continued with `+` do not change it."""
    schematic = Schematic()
    for index, name in enumerate(("first", "mid", "last")):
        schematic.add_instance(name, Instance(component="mmi2x2"), Placement(x=300 * index, y=0))
    gds_file = tmp_path / "order.gds"
    write_gds_and_netlist(schematic, gds_file)
    _netlist(
        gds_file,
        "Xlast  n9 n8 zz n1 mmi\nXfirst aa n5\n+ n8 n9 mmi\nXmid n5 n1 bb cc mmi",
        "n1 zz aa bb cc",  # `n1` is a net of two ports that KLayout puts first as a pin
    )

    nets = read_circuit(str(gds_file)).schematic.nets

    assert [net.name for net in nets] == ["N9", "N8", "N1", "N5"]


def test_a_net_points_from_the_port_the_light_leaves_by_to_the_port_it_enters_by(
    tmp_path: Path,
) -> None:
    """An `mmi2x2` takes light in by o1 and o2; a grating coupler has no side of its own.
    Each net below is written against the light, or between two couplers."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=300, y=0))
    for index, name in enumerate(("gin", "gout", "g1", "g2")):
        schematic.add_instance(
            name, Instance(component="grating_coupler_te"), Placement(x=-300, y=100 * index)
        )
    gds_file = tmp_path / "light.gds"
    write_gds_and_netlist(schematic, gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt gc o1\n.ends\n"
        ".subckt top open1 open2 open3 loop\n"
        "Xb between open1 open2 out mmi\n"  # b,o1 is where the light enters b
        "Xa in open3 between loop mmi\n"
        "Xgin in gc\nXgout out gc\n"
        "Xg2 pair gc\nXg1 pair gc\n.ends\n",
        encoding="utf-8",
    )
    del schematic

    nets = {net.name: (net.p1, net.p2) for net in read_circuit(str(gds_file)).schematic.nets}

    assert nets == {
        "BETWEEN": ("a,o3", "b,o1"),  # turned: written from b's input
        "OUT": ("b,o4", "gout,o1"),  # as written: from b's output to the coupler
        "IN": ("gin,o1", "a,o1"),  # turned: the coupler takes the direction of the other end
        "PAIR": ("g2,o1", "g1,o1"),  # no role at either end: the end the netlist names first
    }


def test_a_cell_with_other_ports_than_its_kind_has_in_the_table_gives_no_direction(
    tmp_path: Path,
) -> None:
    """`mzi2x2_2x2` is built by the function `mzi`, which the table knows as the 1x1 with
    `o2` as its output; on the 2x2 `o2` is an input. Its nets keep the netlist's order."""
    schematic = Schematic()
    schematic.add_instance("m", Instance(component="mzi2x2_2x2"), Placement(x=0, y=0))
    schematic.add_instance("g", Instance(component="grating_coupler_te"), Placement(x=-300, y=0))
    gds_file = tmp_path / "mzi.gds"
    write_gds_and_netlist(schematic, gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mzi o1 o2 o3 o4\n.ends\n.subckt gc o1\n.ends\n"
        ".subckt top a b c\nXg into gc\nXm a into b c mzi\n.ends\n",
        encoding="utf-8",
    )

    (net,) = read_circuit(str(gds_file)).schematic.nets

    assert (net.p1, net.p2) == ("g,o1", "m,o2")


@pytest.mark.parametrize("benchmark", ["heater_s_mod", "cascade_8_compact"])
def test_every_net_of_a_benchmark_points_the_way_its_python_module_writes_it(
    benchmark: str, tmp_path: Path
) -> None:
    """The fixture writes a net wherever its ports come up; the reader gives each its way back.
    Both circuits are made of kinds whose ports `port_roles` knows."""
    import importlib

    schematic = importlib.import_module(f"benchmarks.{benchmark}").build_schematic()
    gds_file = tmp_path / f"{benchmark}.gds"
    write_gds_and_netlist(schematic, gds_file)

    read = read_circuit(str(gds_file)).schematic

    assert {(net.p1, net.p2) for net in read.nets} == {(net.p1, net.p2) for net in schematic.nets}


def _order(gds_file: Path, names: list[str]) -> None:
    """A `.toml` beside `gds_file` that gives the nets in the order of `names`."""
    listed = ", ".join(f'"{name}"' for name in names)
    gds_file.with_suffix(".toml").write_text(f"[nets]\norder = [{listed}]\n", encoding="utf-8")


def test_the_nets_are_in_the_order_the_toml_gives_when_it_gives_one(tmp_path: Path) -> None:
    """Issue 268: a netlist says only the orders that follow its lines. Names are matched
    without regard to case, as everything of a netlist is. A net has its name as `order`
    writes it; without `order` the names are in capitals, as the netlist gives them."""
    schematic = Schematic()
    for index, name in enumerate(("first", "mid", "last")):
        schematic.add_instance(name, Instance(component="mmi2x2"), Placement(x=300 * index, y=0))
    gds_file = tmp_path / "order.gds"
    write_gds_and_netlist(schematic, gds_file)
    _netlist(
        gds_file,
        "Xlast  n9 n8 zz n1 mmi\nXfirst aa n5 n8 n9 mmi\nXmid n5 n1 bb cc mmi",
        "zz aa bb cc",
    )
    without = read_circuit(str(gds_file)).schematic.nets
    _order(gds_file, ["n1", "N9", "n5", "n8"])

    nets = read_circuit(str(gds_file)).schematic.nets

    assert [net.name for net in without] == ["N9", "N8", "N1", "N5"]
    assert [net.name for net in nets] == ["n1", "N9", "n5", "n8"]
    # the order and the spelling alone differ: every net is the same two ports, pointing
    # the same way
    assert {net.name.upper(): (net.p1, net.p2) for net in nets} == {
        net.name: (net.p1, net.p2) for net in without
    }


@pytest.mark.parametrize("benchmark", ["benes_4x4_flat", "cascade_12_compact"])
def test_a_python_circuit_saved_as_a_gds_with_its_order_has_every_net_at_its_place(
    benchmark: str, tmp_path: Path
) -> None:
    """Issue 268: without the order 0 of 40 and 4 of 129 nets were at the place the module
    declares them at."""
    import importlib

    schematic = importlib.import_module(f"benchmarks.{benchmark}").build_schematic()
    gds_file = tmp_path / f"{benchmark}.gds"
    write_gds_and_netlist(schematic, gds_file)
    declared = [net.name for net in schematic.nets]
    assert all(declared) and len(set(declared)) == len(declared)
    without = [net.name for net in read_circuit(str(gds_file)).schematic.nets]
    _order(gds_file, declared)

    read = read_circuit(str(gds_file)).schematic.nets

    assert without != [name.upper() for name in declared]
    assert declared != [name.upper() for name in declared]
    assert [(net.name, net.p1, net.p2) for net in read] == [
        (net.name, net.p1, net.p2) for net in schematic.nets
    ]


@pytest.mark.parametrize(
    ("text", "says"),
    [
        (
            '[nets]\norder = ["n9", "n8", "n1", "n5", "n7"]\n',
            (
                "order.toml: [nets] order names 'n7', which is no net of two ports of the "
                "netlist; its nets are N9, N8, N1, N5"
            ),
        ),
        (
            '[nets]\norder = ["n9", "zz", "n8", "n1", "n5"]\n',  # an open end is no net of two
            (
                "order.toml: [nets] order names 'zz', which is no net of two ports of the "
                "netlist; its nets are N9, N8, N1, N5"
            ),
        ),
        (
            '[nets]\norder = ["n9", "n5"]\n',
            (
                "order.toml: [nets] order leaves out N1, N8; it names every net of two ports of "
                "the netlist once (2 of 4 named)"
            ),
        ),
        (
            '[nets]\norder = ["n9", "N8", "n1", "n5", "n8"]\n',
            "order.toml: [nets] order names the net 'n8' twice",
        ),
        (
            '[nets]\norder = "n9"\n',
            (
                'order.toml: [nets] order must be a list of net names such as ["n0", "n1"], '
                "it is 'n9'"
            ),
        ),
        (
            "[nets]\n",
            (
                'order.toml: [nets] order must be a list of net names such as ["n0", "n1"], '
                "it is None"
            ),
        ),
        (
            '[nets]\norder = ["n9", "n8", "n1", "n5"]\nsorted = true\n',
            (
                "order.toml: [nets] has the key 'sorted', which is not known; [nets] takes order, "
                "the names of the nets in the order they are declared in"
            ),
        ),
        (
            'nets = ["n9"]\n',
            (
                "order.toml: 'nets' must be a table; [nets] takes order, the names of the nets "
                "in the order they are declared in"
            ),
        ),
    ],
)
def test_an_order_that_is_not_the_nets_of_the_netlist_is_refused(
    text: str, says: str, tmp_path: Path
) -> None:
    schematic = Schematic()
    for index, name in enumerate(("first", "mid", "last")):
        schematic.add_instance(name, Instance(component="mmi2x2"), Placement(x=300 * index, y=0))
    gds_file = tmp_path / "order.gds"
    write_gds_and_netlist(schematic, gds_file)
    _netlist(
        gds_file,
        "Xlast  n9 n8 zz n1 mmi\nXfirst aa n5 n8 n9 mmi\nXmid n5 n1 bb cc mmi",
        "zz aa bb cc",
    )
    gds_file.with_suffix(".toml").write_text(text, encoding="utf-8")

    with pytest.raises(CircuitError) as refused:
        read_circuit(str(gds_file))

    assert str(refused.value) == f"{tmp_path}/{says}"


def test_a_gds_has_its_defaults_in_the_toml_beside_it(
    tmp_path: Path,
) -> None:
    gds_file = tmp_path / "c.gds"
    write_gds_and_netlist(path_length_schematic(), gds_file)
    gds_file.with_suffix(".toml").write_text("[flags]\ncrossings = true\n", encoding="utf-8")

    source = find_circuit(str(gds_file))

    assert (source.name, source.file) == ("c", gds_file.resolve())
    assert dict(source.flags) == {"crossings": "true"}


def test_a_gds_without_its_netlist_is_refused_with_the_file_expected(tmp_path: Path) -> None:
    gds_file = _two_mmis(tmp_path)

    with pytest.raises(CircuitError, match=r"two\.gds' are read from .* 'two\.cir'"):
        read_circuit(str(gds_file))


@pytest.mark.parametrize(
    ("top_lines", "pins", "message"),
    [
        ("Xa n1 n2 n3 n4 mmi\nXc n1 n2 n3 n4 mmi", "", "instance 'C' is not an instance"),
        ("Xa n1 n2 n3 n4 mmi\nXb n1 n2 n3 n4 mmi2", "", "'P9' is not a port of instance 'b'"),
        ("Xa n1 n2 n3 n4 mmi\nXb n1 n1 n3 n4 mmi", "n2", "net 'N1' connects 3 ports"),
        ("Xa n1 n2 n3 n4 mmi\nXb n1 n2 n3 n5 mmi", "n5", "net 'N4' connects 1 ports"),
    ],
)
def test_a_netlist_that_does_not_fit_the_gds_is_refused(
    tmp_path: Path, top_lines: str, pins: str, message: str
) -> None:
    gds_file = _two_mmis(tmp_path)
    _netlist(gds_file, top_lines, pins)
    with gds_file.with_suffix(".cir").open("a", encoding="utf-8") as netlist:
        netlist.write(".subckt mmi2 o1 o2 o3 p9\n.ends\n")

    with pytest.raises(CircuitError, match=rf"two\.cir: .*{message}"):
        read_circuit(str(gds_file))


def test_an_open_end_is_a_pin_of_the_top_circuit(tmp_path: Path) -> None:
    gds_file = _two_mmis(tmp_path)
    _netlist(gds_file, "Xa in1 in2 n3 n4 mmi\nXb n3 n4 out1 out2 mmi", "in1 in2 out1 out2")

    nets = read_circuit(str(gds_file)).schematic.nets

    assert [(net.name, net.p1, net.p2) for net in nets] == [
        ("N3", "a,o3", "b,o1"),
        ("N4", "a,o4", "b,o2"),
    ]


def test_two_instances_that_differ_in_case_only_are_refused(tmp_path: Path) -> None:
    gds_file = _two_mmis(tmp_path, second="A")
    _netlist(gds_file, "Xa n1 n2 n3 n4 mmi")

    with pytest.raises(CircuitError, match=r"two\.gds: it has 'a' and 'A' \(instance\)"):
        read_circuit(str(gds_file))


def test_a_cell_that_no_gdsfactory_function_built_is_refused(tmp_path: Path) -> None:
    cell = gf.Component()
    cell.add_polygon([(0, 0), (10, 0), (10, 1), (0, 1)], layer=(1, 0))
    layout = gf.Component()
    layout.add_ref(cell, name="drawn")
    gds_file = tmp_path / "drawn.gds"
    layout.write_gds(gds_file)
    _netlist(gds_file, "Xdrawn n1 n2 n3 n4 mmi")

    with pytest.raises(CircuitError, match=r"drawn\.gds: the cell '.*' does not say which gdsf"):
        read_circuit(str(gds_file))


def _layout_of_one_mmi(tmp_path: Path, place) -> Path:
    """A GDS whose top cell holds what `place(top, mmi)` puts there, with an empty netlist."""
    top = gf.Component()
    place(top, gf.get_component("mmi2x2"))
    gds_file = tmp_path / "odd.gds"
    top.write_gds(gds_file)
    _netlist(gds_file, "Xa n1 n2 n3 n4 mmi", "n1 n2 n3 n4")
    return gds_file


def test_an_array_is_refused(tmp_path: Path) -> None:
    gds_file = _layout_of_one_mmi(
        tmp_path,
        lambda top, mmi: top.add_ref(
            mmi, name="a", columns=3, rows=2, column_pitch=100, row_pitch=50
        ),
    )

    with pytest.raises(CircuitError, match=r"odd\.gds: instance 'a' is an array of 6 inst"):
        read_circuit(str(gds_file))


def test_two_instances_of_one_name_are_refused(tmp_path: Path) -> None:
    def twice(top: gf.Component, mmi: gf.Component) -> None:
        top.add_ref(mmi, name="a")
        top.add_ref(mmi, name="a").movex(200)

    gds_file = _layout_of_one_mmi(tmp_path, twice)

    with pytest.raises(CircuitError, match=r"odd\.gds: two instances are named 'a'"):
        read_circuit(str(gds_file))


def test_what_the_top_cell_draws_itself_stays_in_the_layout(tmp_path: Path) -> None:
    """A frame on a layer of its own and a strip on the waveguide layer, beside two MMIs:
    they come back as one instance without ports, and the layout is the file's."""
    from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE

    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_ref(gf.get_component("mmi2x2"), name="b").movex(200)
    top.add_polygon([(-50, 40), (250, 40), (250, 50), (-50, 50)], layer=(1, 0))
    top.add_polygon([(-60, -60), (260, -60), (260, 60), (-60, 60)], layer=(99, 0))
    gds_file = tmp_path / "frame.gds"
    top.write_gds(gds_file)
    _netlist(gds_file, "Xa i1 i2 n3 n4 mmi\nXb n3 n4 o1 o2 mmi", "i1 i2 o1 o2")

    read = read_circuit(str(gds_file)).schematic

    assert sorted(read.netlist.instances) == ["a", "b", OWN_SHAPES_INSTANCE]
    shapes, in_file = _shapes(layout_from_schematic(read)), _shapes(top)
    assert shapes.keys() == in_file.keys()
    assert all((shapes[layer] ^ in_file[layer]).area() == 0 for layer in shapes)
    assert not list(gf.get_component(read.netlist.instances[OWN_SHAPES_INSTANCE].component).ports)


def test_a_frame_around_the_chip_does_not_change_the_placement_analysis(tmp_path: Path) -> None:
    """Counted as a component, the frame would be one column over the whole chip,
    and an instance that overlaps every other."""
    from photonic_router.logic_checks.reading import check_layout
    from photonic_router.placement_analysis import analyze_placement

    from benchmarks import benes_4x4

    plain, framed = tmp_path / "plain.gds", tmp_path / "framed.gds"
    write_gds_and_netlist(benes_4x4.build_schematic(), plain)
    layout = kdb.Layout()
    layout.read(str(plain))
    top = layout.top_cell()
    top.shapes(layout.layer(99, 0)).insert(top.dbbox().enlarged(10_000, 10_000))
    top.shapes(layout.layer(99, 0)).insert(kdb.Text("chip", kdb.Trans()))
    layout.write(str(framed))
    framed.with_suffix(".cir").write_text(
        plain.with_suffix(".cir").read_text(encoding="utf-8"), encoding="utf-8"
    )

    summaries, findings = [], []
    for gds_file in (plain, framed):
        schematic = read_circuit(str(gds_file)).schematic
        layout = layout_from_schematic(schematic)
        summaries.append(analyze_placement(schematic, layout).summary())
        findings.append([finding.check for finding in check_layout(schematic, layout)])

    assert summaries[0] == summaries[1]
    assert findings == [[], []]
    assert "5 column(s)" in summaries[0]


def test_a_top_cell_that_holds_texts_only_draws_nothing(tmp_path: Path) -> None:
    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_label("chip 7", position=(0, 30), layer=(66, 0))
    gds_file = tmp_path / "text.gds"
    top.write_gds(gds_file)
    _netlist(gds_file, "Xa n1 n2 n3 n4 mmi", "n1 n2 n3 n4")

    assert list(read_circuit(str(gds_file)).schematic.netlist.instances) == ["a"]


def test_an_instance_with_the_name_of_the_top_cells_shapes_is_refused(tmp_path: Path) -> None:
    from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE

    gds_file = _layout_of_one_mmi(
        tmp_path, lambda top, mmi: top.add_ref(mmi, name=OWN_SHAPES_INSTANCE)
    )

    with pytest.raises(CircuitError, match=r"odd\.gds: an instance is named 'shapes_of_the_top"):
        read_circuit(str(gds_file))


def test_a_copy_of_a_cell_cannot_be_changed(tmp_path: Path) -> None:
    """One copy stands for the cell in every circuit read from the file."""
    gds_file = _layout_of_one_mmi(tmp_path, lambda top, mmi: top.add_ref(mmi, name="a"))
    copy = gf.get_component(read_circuit(str(gds_file)).schematic.netlist.instances["a"].component)

    assert copy.locked


_READ_CLEAR_READ = """
import sys
import gdsfactory as gf
from photonic_router.circuits import read_circuit
from photonic_router.records.layout_from_schematic import layout_from_schematic

first = read_circuit(sys.argv[1]).schematic
name = first.netlist.instances["a"].component
gf.clear_cache()
read = read_circuit(sys.argv[1]).schematic
assert read.netlist.instances["a"].component == name
# the schematic read before the clearing gets the copy that was made anew
for schematic in (read, first):
    layout = layout_from_schematic(schematic)
    assert sum(len(list(instance.ports)) for instance in layout.insts) == 4
print("read again")
"""


@pytest.mark.e2e  # reads the file in a process of its own, 2.3 s
def test_a_file_is_read_again_after_the_cells_of_gdsfactory_were_cleared(tmp_path: Path) -> None:
    """`gf.clear_cache()` destroys the copies; the entry of the PDK is still there.
    In a process of its own: the clearing destroys the cells every other test holds."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    gds_file = tmp_path / "again.gds"
    write_gds_and_netlist(schematic, gds_file)

    run = subprocess.run(
        [sys.executable, "-c", _READ_CLEAR_READ, str(gds_file)],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    )

    assert run.returncode == 0, run.stderr[-2000:]
    assert run.stdout.strip().endswith("read again")


def test_a_scaled_instance_is_refused(tmp_path: Path) -> None:
    gds_file = _layout_of_one_mmi(
        tmp_path,
        lambda top, mmi: top.kdb_cell.insert(
            kdb.DCellInstArray(mmi.cell_index(), kdb.DCplxTrans(2.0, 0.0, False, 5.0, 7.0))
        ),
    )

    with pytest.raises(CircuitError, match=r"odd\.gds: instance '.*' is scaled by 2"):
        read_circuit(str(gds_file))


def test_a_file_that_is_no_gds_and_a_netlist_that_is_no_spice_are_refused(tmp_path: Path) -> None:
    no_gds = tmp_path / "text.gds"
    no_gds.write_text("not a layout\n", encoding="utf-8")
    _netlist(no_gds, "Xa n1 n2 n3 n4 mmi")
    with pytest.raises(CircuitError, match=r"text\.gds: cannot be read as a layout"):
        read_circuit(str(no_gds))

    gds_file = _two_mmis(tmp_path)
    _netlist(gds_file, "Xa n1 n2 mmi")  # two nets for a cell declared with four ports
    with pytest.raises(CircuitError, match=r"two\.cir: cannot be read as a SPICE netlist"):
        read_circuit(str(gds_file))


def test_an_instance_without_a_name_at_a_negative_place_is_named_in_quotes(
    tmp_path: Path,
) -> None:
    """Its name holds a minus sign, which ends a word of the netlist (issue 228): in
    quotes it is read, and without them the line and how to write it are said."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=-942, y=-50))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=200, y=0))
    gds_file = tmp_path / "two.gds"
    write_gds_and_netlist(schematic, gds_file)
    renamed = remove_instance_names(gds_file)
    assert renamed["a"].endswith("_-942000_-50000")
    assert "-" not in renamed["b"]
    lines = f"X{{}} n1 n2 net n4 mmi\nX{renamed['b']} n5 net n7 n8 mmi"
    pins = "n1 n2 n4 n5 n7 n8"

    _netlist(gds_file, lines.format(f"'{renamed['a']}'"), pins)
    (net,) = read_circuit(str(gds_file)).schematic.nets
    assert (net.p1, net.p2) == (f"{renamed['a']},o3", f"{renamed['b']},o2")

    _netlist(gds_file, lines.format(renamed["a"]), pins)
    with pytest.raises(CircuitError) as said:
        read_circuit(str(gds_file))
    assert "two.cir: cannot be read as a SPICE netlist: Pin count mismatch" in str(said.value)
    assert str(said.value).endswith(
        f". Line 4 names the instance '{renamed['a']}', and a name with a character other "
        f"than letters, digits and _!#$&+,./:<>[]| is written in quotes: X'{renamed['a']}'"
    )


def test_a_cell_the_netlist_uses_and_does_not_declare_is_refused_with_its_ports(
    tmp_path: Path,
) -> None:
    gds_file = _two_mmis(tmp_path)
    gds_file.with_suffix(".cir").write_text(
        ".subckt top\nXa n1 n2 n3 n4 mmi\nXb n1 n2 n3 n4 mmi\n.ends\n", encoding="utf-8"
    )

    with pytest.raises(
        CircuitError,
        match=r"two\.cir: the cell 'MMI' of instance 'a' has no `\.subckt` line; .*\(o1, o2, o3, o4\)",
    ):
        read_circuit(str(gds_file))


def test_a_file_with_two_top_cells_is_refused(tmp_path: Path) -> None:
    layout = kdb.Layout()
    layout.create_cell("one")
    layout.create_cell("other")
    gds_file = tmp_path / "tops.gds"
    layout.write(str(gds_file))
    _netlist(gds_file, "Xa n1 n2 n3 n4 mmi")

    with pytest.raises(CircuitError, match=r"tops\.gds: a circuit is one top cell, the file has"):
        read_circuit(str(gds_file))


@pytest.mark.e2e
def test_a_circuit_routes_to_the_same_waveguides_from_its_gds_as_from_python(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """`heater_s_mod` without its path-length matching: this GDS has no `.toml` with tables.
    The twin is the Python circuit with its nets in the order and under the names of the
    netlist (design note 0009, section 6)."""
    from photonic_router import cli

    from benchmarks import heater_s_mod

    flags = ["--path-length-matching", "false", "--electrical-routing", "false"]
    monkeypatch.chdir(tmp_path)
    gds_file = tmp_path / "from_gds.gds"
    write_gds_and_netlist(heater_s_mod.build_schematic(), gds_file)
    (tmp_path / "from_gds.toml").write_text(
        (REPO_ROOT / "benchmarks" / "heater_s_mod.toml").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    read = read_circuit(str(gds_file)).schematic
    written = heater_s_mod.build_schematic()
    twin = Schematic()
    for name, instance in written.netlist.instances.items():
        twin.add_instance(name, instance, written.placements[name])
    for net in read.nets:
        twin.add_net(Net(p1=net.p1, p2=net.p2, name=net.name))
    monkeypatch.setattr(heater_s_mod, "build_schematic", lambda: twin)

    from_gds = cli.main([str(gds_file), *flags])
    from_python = cli.main(["heater_s_mod", *flags])

    waveguides, twin_waveguides = _shapes(from_gds)[(1, 0)], _shapes(from_python)[(1, 0)]
    assert waveguides.area() > _shapes(layout_from_schematic(written))[(1, 0)].area()
    assert (waveguides ^ twin_waveguides).area() == 0


@pytest.mark.e2e
def test_a_circuit_saved_with_the_order_of_its_nets_routes_as_its_python_module_does(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Issue 268, `cascade_12_compact` as its module writes it: without the order the
    waveguides of the two forms differed by 2,577.3 um2, both runs in order."""
    from photonic_router import cli

    from benchmarks import cascade_12_compact

    flags = ["--path-length-matching", "false", "--electrical-routing", "false"]
    monkeypatch.chdir(tmp_path)
    schematic = cascade_12_compact.build_schematic()
    gds_file = tmp_path / "from_gds.gds"
    write_gds_and_netlist(schematic, gds_file)
    defaults = (REPO_ROOT / "benchmarks" / "cascade_12_compact.toml").read_text(encoding="utf-8")
    gds_file.with_suffix(".toml").write_text(defaults, encoding="utf-8")
    from_python = _shapes(cli.main(["cascade_12_compact", *flags]))[(1, 0)]

    without = _shapes(cli.main([str(gds_file), *flags]))[(1, 0)]
    listed = ", ".join(f'"{net.name}"' for net in schematic.nets)
    gds_file.with_suffix(".toml").write_text(
        f"{defaults}\n[nets]\norder = [{listed}]\n", encoding="utf-8"
    )
    with_order = _shapes(cli.main([str(gds_file), *flags]))[(1, 0)]

    assert (from_python ^ without).area() > 0  # the circuit is one whose order matters
    assert (from_python ^ with_order).area() == 0


@pytest.mark.e2e
def test_a_circuit_saved_a_second_time_routes_as_it_did_from_its_first_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Issue 269, `heater_s_mod`: the file written from what was read of the first one. Both
    give their nets in the order of the first reading, which a second netlist would not keep
    (issue 268)."""
    from photonic_router import cli

    from benchmarks import heater_s_mod

    flags = ["--path-length-matching", "false", "--electrical-routing", "false"]
    monkeypatch.chdir(tmp_path)
    first, second = tmp_path / "first.gds", tmp_path / "second.gds"
    write_gds_and_netlist(heater_s_mod.build_schematic(), first)
    read = read_circuit(str(first)).schematic
    write_gds_and_netlist(read, second)
    defaults = (REPO_ROOT / "benchmarks" / "heater_s_mod.toml").read_text(encoding="utf-8")
    listed = ", ".join(f'"{net.name}"' for net in read.nets)
    for gds_file in (first, second):
        gds_file.with_suffix(".toml").write_text(
            f"{defaults}\n[nets]\norder = [{listed}]\n", encoding="utf-8"
        )

    from_first = _shapes(cli.main([str(first), *flags]))
    from_second = _shapes(cli.main([str(second), *flags]))

    assert from_first[(1, 0)].area() > _shapes(layout_from_schematic(read))[(1, 0)].area()
    assert set(from_first) == set(from_second)
    assert {layer: (from_first[layer] ^ from_second[layer]).area() for layer in from_first} == (
        dict.fromkeys(from_first, 0)
    )


@pytest.mark.e2e
def test_a_circuit_of_a_cell_no_pdk_has_routes_from_its_gds_in_a_process_of_its_own(
    tmp_path: Path,
) -> None:
    """The switch of `benes_4x4` is a cell of the benchmark module, not of the generic PDK.
    A process that never imported the module reads it from the file and routes it."""
    from benchmarks import benes_4x4

    gds_file = tmp_path / "from_gds.gds"
    write_gds_and_netlist(benes_4x4.build_schematic(), gds_file)

    run = subprocess.run(
        [sys.executable, str(REPO_ROOT / "routing_flow.py"), str(gds_file), "--crossings", "true"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=False,
    )

    summary = [line for line in run.stdout.splitlines() if line.startswith("SUMMARY ")]
    assert run.returncode == 0, run.stderr[-2000:]
    assert "benchmark=from_gds ok=yes nets=16 " in summary[0]
    assert "verifier_errors=0" in summary[0]

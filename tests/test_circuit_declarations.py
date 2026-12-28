"""The tables `[kinds]` and `[instances]` of the `.toml` beside a GDS circuit."""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits import CircuitError, find_circuit, read_circuit

from tests.fixtures.gds_circuits import components_in_a_row, write_gds_and_netlist

SWITCH = "benes_mmi_heater_switch"


@pytest.fixture
def benes(tmp_path: Path) -> Path:
    """`benes_4x4` as a GDS: six switches of a kind the built-in table does not hold,
    between four couplers on either side."""
    from benchmarks import benes_4x4

    gds_file = tmp_path / "benes.gds"
    write_gds_and_netlist(benes_4x4.build_schematic(), gds_file)
    return gds_file


def _toml(gds_file: Path, text: str) -> None:
    gds_file.with_suffix(".toml").write_text(text, encoding="utf-8")


def _nets(gds_file: Path) -> set[tuple[str, str]]:
    return {(net.p1, net.p2) for net in read_circuit(str(gds_file)).schematic.nets}


def test_the_input_ports_of_a_kind_point_its_nets_along_the_light(benes: Path) -> None:
    """Without the entry the nets of the switches keep the order of the netlist, and
    four of the sixteen are against the light; with it all are as the module writes them."""
    from benchmarks import benes_4x4

    written = {(net.p1, net.p2) for net in benes_4x4.build_schematic().nets}
    assert len(written - _nets(benes)) == 4

    _toml(benes, f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\n')

    assert _nets(benes) == written


def test_the_declarations_are_the_tables_of_the_circuit(benes: Path) -> None:
    """The entry of an instance wins over the entry of its kind and over what is derived
    (`out_0` would be an output), and the input ports stand under the name the schematic
    gives the component."""
    _toml(
        benes,
        f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\ninternal_delay_um = 12.5\n\n'
        '[instances.out_0]\nnode_type = "sink"\n\n'
        "[instances.sw_s0_0]\ninternal_delay_um = 3\n",
    )

    circuit = read_circuit(str(benes))

    tables = circuit.tables
    assert tables.node_types["out_0"] == "sink"
    assert tables.node_types["out_1"] == "output"
    switches = {
        name: delay for name, delay in tables.internal_delays_um.items() if name.startswith("sw")
    }
    assert switches == {
        "sw_s0_0": 3.0,
        "sw_s0_1": 12.5,
        "sw_s1_0": 12.5,
        "sw_s1_1": 12.5,
        "sw_s2_0": 12.5,
        "sw_s2_1": 12.5,
    }
    switch = circuit.schematic.netlist.instances["sw_s1_0"].component
    assert tables.input_ports_by_component[switch] == ("o1", "o2")


def _an_mmi_and_a_splitter(tmp_path: Path) -> Path:
    """`a` (a 2x2 MMI) and `z` (a 1x2 MMI) with one net between `a,o1` and `z,o1`, the
    port the built-in table calls an input on both; the netlist names `a` first."""
    gds_file = tmp_path / "end.gds"
    write_gds_and_netlist(components_in_a_row({"a": "mmi2x2", "z": "mmi1x2"}), gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt y o1 o2 o3\n.ends\n"
        ".subckt top p1 p2 p3 p4 p5\nXa n p1 p2 p3 mmi\nXz n p4 p5 y\n.ends\n",
        encoding="utf-8",
    )
    return gds_file


def test_a_kind_declared_with_no_input_ports_is_an_end_of_the_circuit(tmp_path: Path) -> None:
    """By the built-in table two inputs meet and the netlist's order stands. Declared an
    end, the splitter has no side, and the net is turned to enter the MMI by its input."""
    gds_file = _an_mmi_and_a_splitter(tmp_path)
    assert _nets(gds_file) == {("a,o1", "z,o1")}

    _toml(gds_file, "[kinds.mmi1x2]\ninput_ports = []\n")

    assert _nets(gds_file) == {("z,o1", "a,o1")}
    splitter = read_circuit(str(gds_file)).schematic.netlist.instances["z"].component
    assert read_circuit(str(gds_file)).tables.input_ports_by_component[splitter] == ()


def test_the_toml_wins_over_the_built_in_table(tmp_path: Path) -> None:
    gds_file = _an_mmi_and_a_splitter(tmp_path)

    _toml(gds_file, '[kinds.mmi1x2]\ninput_ports = ["o2"]\n')  # `z,o1` is an output now

    assert _nets(gds_file) == {("z,o1", "a,o1")}


@pytest.mark.parametrize(
    ("node_type", "nets"),
    [("input", {("a,o1", "z,o1")}), ("output", {("z,o1", "a,o1")}), ("sink", {("z,o1", "a,o1")})],
)
def test_the_node_type_of_an_instance_points_its_nets(
    node_type: str, nets: set[tuple[str, str]], tmp_path: Path
) -> None:
    """The light leaves an input of the circuit and ends in an output or a sink, whatever
    the ports say; the path-length graph reads the same from the tables."""
    gds_file = _an_mmi_and_a_splitter(tmp_path)
    _toml(gds_file, f'[kinds.mmi1x2]\ninput_ports = []\n[instances.a]\nnode_type = "{node_type}"\n')

    assert _nets(gds_file) == nets


def test_the_path_length_graph_of_the_declared_circuit_is_that_of_the_python_module(
    benes: Path,
) -> None:
    """The tables from the `.toml` are keyed as the graph looks them up, and the reader and
    the graph point every net the same way."""
    from photonic_router.benchmark_metadata import declared_tables
    from photonic_router.plm.path_length_graph import build_graph_from_schematic

    from benchmarks import benes_4x4

    written = declared_tables(benes_4x4)
    ends = "".join(
        f'[instances.{name}]\nnode_type = "{node_type}"\n'
        for name, node_type in written.node_types.items()
        if node_type != "gate"
    )
    _toml(benes, f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\n{ends}')
    circuit = read_circuit(str(benes))

    graph = build_graph_from_schematic(
        circuit.schematic,
        node_types=circuit.tables.node_types,
        input_ports_by_component=circuit.tables.input_ports_by_component,
    )
    of_the_module = build_graph_from_schematic(
        benes_4x4.build_schematic(), node_types=written.node_types
    )

    def edges(of: object) -> set[tuple[str, str]]:
        return {(str(edge.source), str(edge.target)) for edge in of.edges}  # type: ignore[attr-defined]

    assert edges(graph) == edges(of_the_module)
    assert len(edges(graph)) == 16
    assert {(net.p1, net.p2) for net in circuit.schematic.nets} == {
        (net.p1, net.p2) for net in benes_4x4.build_schematic().nets
    }


def test_a_gds_without_these_tables_has_what_the_file_gives(benes: Path) -> None:
    """Of `benes_4x4` that is the couplers as ends with no delay; their side hangs on
    the switch, of which nothing is known (`tests/test_gds_tables_derived.py`)."""
    couplers = [f"{side}_{index}" for index in range(4) for side in ("in", "out")]
    coupler = read_circuit(str(benes)).schematic.netlist.instances["in_0"].component
    of_the_file = DeclaredTables(
        internal_delays_um=dict.fromkeys(couplers, 0.0),
        input_ports_by_component={coupler: ()},
    )

    assert read_circuit(str(benes)).tables == of_the_file
    _toml(benes, "[flags]\ncrossings = true\n")
    assert read_circuit(str(benes)).tables == of_the_file


@pytest.mark.parametrize(
    ("text", "message"),
    [
        (
            '[kinds.switch]\ninput_ports = ["o1"]\n',
            (
                r"benes\.toml: \[kinds\.switch\]: 'benes\.gds' has no component of the kind "
                r"'switch'; its kinds are benes_mmi_heater_switch, grating_coupler_elliptical_trenches"
            ),
        ),
        (
            f'[kinds.{SWITCH}]\ninput_ports = ["o9"]\n',
            (
                r"input_ports: 'o9' is not an optical port of the kind "
                r"'benes_mmi_heater_switch' in 'benes\.gds', which has o1, o2, o3, o4"
            ),
        ),
        (
            '[instances.sw_s0_9]\nnode_type = "gate"\n',
            (
                r"\[instances\.sw_s0_9\]: 'benes\.gds' has no instance 'sw_s0_9'; "
                r"did you mean sw_s0_1, sw_s0_0"
            ),
        ),
        (
            '[instances.in_0]\nnode_type = "start"\n',
            (
                r"\[instances\.in_0\] node_type must be one of 'input', 'output', 'sink', 'gate', "
                r"'splitter', 'branch', it is 'start'"
            ),
        ),
        (
            f"[kinds.{SWITCH}]\ndelay = 3\n",
            (
                r"has the key 'delay', which is not known; an entry of \[kinds\] takes "
                r"'input_ports', 'internal_delay_um'"
            ),
        ),
        (
            f"[kinds]\n{SWITCH} = 3\n",
            r"\[kinds\] holds 'benes_mmi_heater_switch' as a value; write a table",
        ),
        ("kinds = 3\n", r"'kinds' must hold one table per name \(\[kinds\.<name>\]\), it is int"),
        (
            "[kind.x]\na = 1\n",
            (
                r"'kind' is not known; the file holds the tables \[flags\], \[config\], "
                r"\[kinds\], \[instances\], \[nets\] and nothing else"
            ),
        ),
        (
            f"[kinds.{SWITCH}]\ninternal_delay_um = true\n",
            r"internal_delay_um must be a length in micrometres, 0 or more, it is True",
        ),
        (
            f"[kinds.{SWITCH}]\ninternal_delay_um = -1.5\n",
            r"internal_delay_um must be a length in micrometres, 0 or more, it is -1\.5",
        ),
        (f"[kinds.{SWITCH}]\ninternal_delay_um = nan\n", r"0 or more, it is nan"),
        (f"[kinds.{SWITCH}]\ninternal_delay_um = inf\n", r"0 or more, it is inf"),
        (f"[kinds.{SWITCH}]\ninternal_delay_um = 1{'0' * 400}\n", r"0 or more, it is 10000"),
        (
            f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2", "o3", "o4"]\n',
            (
                r"every optical port of the kind 'benes_mmi_heater_switch' is named, so the light "
                r"could not leave it; an end of the circuit \(a coupler\) is written input_ports = \[\]"
            ),
        ),
        ("instances = 3\n", r"'instances' must hold one table per name"),
        (
            '[instances.in_0.x]\nnode_type = "input"\n',
            (
                r"\[instances\.in_0\] has the key 'x', which is not known; .* a name with a dot "
                r'in it is written in quotes: \[instances\."in_0\.x"\]'
            ),
        ),
        (
            '[instances."x.y"]\nnode_type = "input"\n',
            (
                r'\[instances\."x\.y"\]: \'benes\.gds\' has no instance \'x\.y\'; it has in_0, out_0, in_1, .* '
                r"and 6 more"
            ),
        ),
        (
            '[instances.IN_0]\nnode_type = "input"\n',
            r"has no instance 'IN_0'; did you mean in_0\?",
        ),
        ('title = "x"\n', r"'title' is not known; the file holds the tables"),
        (
            f'[kinds.{SWITCH}]\ninput_ports = "o1"\n',
            r"input_ports must be a list of port names such as \[\"o1\", \"o2\"\]",
        ),
        (
            f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o1"]\n',
            r"input_ports names a port twice",
        ),
    ],
)
def test_a_mistake_in_the_tables_is_refused_with_the_file_and_what_is_known(
    text: str, message: str, benes: Path
) -> None:
    _toml(benes, text)

    with pytest.raises(CircuitError, match=message) as refused:
        read_circuit(str(benes))

    assert "benes.toml" in str(refused.value)


def test_an_electrical_port_is_no_input_port(tmp_path: Path) -> None:
    gds_file = tmp_path / "heater.gds"
    write_gds_and_netlist(components_in_a_row({"h": "straight_heater_metal"}), gds_file)
    _toml(gds_file, '[kinds.straight_heater_metal_undercut]\ninput_ports = ["l_e1"]\n')

    with pytest.raises(CircuitError, match=r"'l_e1' is not an optical port .* which has o1, o2"):
        read_circuit(str(gds_file))


def test_the_tables_of_a_python_circuit_stay_in_its_module(tmp_path: Path) -> None:
    file = tmp_path / "own.py"
    file.write_text("def build_schematic():\n    return None\n", encoding="utf-8")
    file.with_suffix(".toml").write_text('[kinds.mmi2x2]\ninput_ports = ["o1"]\n', "utf-8")

    with pytest.raises(
        CircuitError, match=r"own\.toml: \[kinds\] is read for a circuit given as a GDS"
    ):
        find_circuit(str(file))


def test_the_order_of_the_nets_of_a_python_circuit_stays_in_its_module(tmp_path: Path) -> None:
    file = tmp_path / "own.py"
    file.write_text("def build_schematic():\n    return None\n", encoding="utf-8")
    file.with_suffix(".toml").write_text('[nets]\norder = ["n0"]\n', "utf-8")

    with pytest.raises(
        CircuitError, match=r"own\.toml: \[nets\] is read for a circuit given as a GDS"
    ):
        find_circuit(str(file))


def test_a_table_no_circuit_has_is_refused_for_a_python_circuit_too(tmp_path: Path) -> None:
    file = tmp_path / "own.py"
    file.write_text("def build_schematic():\n    return None\n", encoding="utf-8")
    file.with_suffix(".toml").write_text("[flag]\ncrossings = true\n", "utf-8")

    with pytest.raises(
        CircuitError,
        match=r"own\.toml: 'flag' is not known; the file holds the tables \[flags\], \[config\] and",
    ):
        find_circuit(str(file))


def test_the_shapes_of_the_top_cell_take_no_entry(tmp_path: Path) -> None:
    from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE
    from photonic_router.records.layout_from_schematic import layout_from_schematic

    gds_file = tmp_path / "framed.gds"
    netlist = write_gds_and_netlist(components_in_a_row({"a": "mmi2x2"}), gds_file)
    layout = layout_from_schematic(components_in_a_row({"a": "mmi2x2"}))
    layout.add_polygon([(-50, -50), (-40, -50), (-40, -40), (-50, -40)], layer=(1, 0))
    layout.write_gds(gds_file)
    assert netlist.is_file()
    _toml(gds_file, f'[instances.{OWN_SHAPES_INSTANCE}]\nnode_type = "sink"\n')

    with pytest.raises(CircuitError, match=r"is what the top cell of 'framed\.gds' draws itself"):
        read_circuit(str(gds_file))


def test_one_entry_cannot_name_the_input_ports_of_cells_with_different_ports(
    tmp_path: Path,
) -> None:
    """`mzi` is the kind of the 1x1 and of the 2x2 (the bare name of the function)."""
    gds_file = tmp_path / "two_mzis.gds"
    write_gds_and_netlist(
        components_in_a_row({"m1": "mzi", "m2": "mzi2x2_2x2"}, pitch_um=600), gds_file
    )
    _toml(gds_file, '[kinds.mzi]\ninput_ports = ["o1"]\n')

    with pytest.raises(
        CircuitError,
        match=r"the components of the kind 'mzi' in 'two_mzis\.gds' do not all have the same "
        r"optical ports \('m1': o1, o2; 'm2': o1, o2, o3, o4\)",
    ):
        read_circuit(str(gds_file))


def test_the_instances_of_a_python_circuit_stay_in_its_module_too(tmp_path: Path) -> None:
    file = tmp_path / "own.py"
    file.write_text("def build_schematic():\n    return None\n", encoding="utf-8")
    file.with_suffix(".toml").write_text('[instances.a]\nnode_type = "input"\n', "utf-8")

    with pytest.raises(
        CircuitError,
        match=r"\[instances\] is read for a circuit given as a GDS; a Python circuit declares "
        r"its tables in its module \(NODE_TYPES, INTERNAL_DELAYS_UM, INPUT_PORTS_BY_COMPONENT\)",
    ):
        find_circuit(str(file))

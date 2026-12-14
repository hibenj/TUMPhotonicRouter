"""The tables `[kinds]` and `[instances]` of the `.toml` beside a GDS circuit."""

from __future__ import annotations

from pathlib import Path

import pytest
from gdsfactory.schematic import Instance, Placement, Schematic
from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits import CircuitError, find_circuit, read_circuit

from tests.fixtures.gds_circuits import write_gds_and_netlist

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
    """The entry of an instance wins over the entry of its kind, and the input ports
    stand under the name the schematic gives the component."""
    _toml(
        benes,
        f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\ninternal_delay_um = 12.5\n\n'
        '[instances.in_0]\nnode_type = "input"\n\n'
        "[instances.sw_s0_0]\ninternal_delay_um = 3\n",
    )

    circuit = read_circuit(str(benes))

    tables = circuit.tables
    assert tables.node_types == {"in_0": "input"}
    assert tables.internal_delays_um == {
        "sw_s0_0": 3.0,
        "sw_s0_1": 12.5,
        "sw_s1_0": 12.5,
        "sw_s1_1": 12.5,
        "sw_s2_0": 12.5,
        "sw_s2_1": 12.5,
    }
    switch = circuit.schematic.netlist.instances["sw_s1_0"].component
    assert tables.input_ports_by_component == {switch: ("o1", "o2")}


def test_a_kind_declared_with_no_input_ports_is_an_end_of_the_circuit(tmp_path: Path) -> None:
    """Two MMIs, the second declared as an end: the net between them, written from the
    end, is turned so that it leaves the first by its output."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("z", Instance(component="mmi1x2"), Placement(x=300, y=0))
    gds_file = tmp_path / "end.gds"
    write_gds_and_netlist(schematic, gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt y o1 o2 o3\n.ends\n"
        ".subckt top p1 p2 p3 p4 p5\nXz n p1 p2 y\nXa p3 p4 n p5 mmi\n.ends\n",
        encoding="utf-8",
    )
    assert _nets(gds_file) == {("a,o3", "z,o1")}  # by the built-in table: into z by o1

    _toml(gds_file, "[kinds.mmi1x2]\ninput_ports = []\n")

    assert _nets(gds_file) == {("a,o3", "z,o1")}  # z has no side; a's output decides
    _toml(gds_file, '[kinds.mmi1x2]\ninput_ports = ["o2"]\n[kinds.mmi2x2]\ninput_ports = []\n')
    assert _nets(gds_file) == {("z,o1", "a,o3")}  # now z,o1 is an output of z


def test_a_gds_without_these_tables_declares_nothing(benes: Path) -> None:
    assert read_circuit(str(benes)).tables == DeclaredTables()
    _toml(benes, "[flags]\ncrossings = true\n")
    assert read_circuit(str(benes)).tables == DeclaredTables()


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
                r"input_ports: 'o9' is not an optical port of every component of the kind "
                r"'benes_mmi_heater_switch' in 'benes\.gds'; one has o1, o2, o3, o4"
            ),
        ),
        (
            '[instances.sw_s0_9]\nnode_type = "gate"\n',
            (
                r"\[instances\.sw_s0_9\]: 'benes\.gds' has no instance 'sw_s0_9' among its 14; "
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
                r"'kind' is not known; the tables of this file are \[flags\], \[config\], "
                r"\[kinds\], \[instances\]"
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
    schematic = Schematic()
    schematic.add_instance("h", Instance(component="straight_heater_metal"), Placement(x=0, y=0))
    gds_file = tmp_path / "heater.gds"
    write_gds_and_netlist(schematic, gds_file)
    _toml(gds_file, '[kinds.straight_heater_metal_undercut]\ninput_ports = ["l_e1"]\n')

    with pytest.raises(CircuitError, match=r"'l_e1' is not an optical port .* one has o1, o2"):
        read_circuit(str(gds_file))


def test_the_tables_of_a_python_circuit_stay_in_its_module(tmp_path: Path) -> None:
    file = tmp_path / "own.py"
    file.write_text("def build_schematic():\n    return None\n", encoding="utf-8")
    file.with_suffix(".toml").write_text('[kinds.mmi2x2]\ninput_ports = ["o1"]\n', "utf-8")

    with pytest.raises(
        CircuitError, match=r"own\.toml: \[kinds\] is read for a circuit given as a GDS"
    ):
        find_circuit(str(file))


def test_a_table_no_circuit_has_is_refused_for_a_python_circuit_too(tmp_path: Path) -> None:
    file = tmp_path / "own.py"
    file.write_text("def build_schematic():\n    return None\n", encoding="utf-8")
    file.with_suffix(".toml").write_text("[flag]\ncrossings = true\n", "utf-8")

    with pytest.raises(
        CircuitError,
        match=r"own\.toml: 'flag' is not known; the tables of this file are \[flags\], \[config\]$",
    ):
        find_circuit(str(file))

"""What the router says it read of a GDS circuit: the lines of the load step and
the report of `--describe-circuit true` (design note 0009, section 8)."""

from __future__ import annotations

import importlib
import logging
from pathlib import Path

import gdsfactory as gf
import pytest
from photonic_router import cli, flow
from photonic_router.circuits import CircuitError, describe, find_circuit, read_circuit
from photonic_router.circuits.description import full_report, short_report
from photonic_router.circuits.gds_source import netlist_to_fill_in
from photonic_router.routing_layers import HEATER_METAL_OBSTACLE_LAYERS, OPTICAL_OBSTACLE_LAYERS

from tests.fixtures.gds_circuits import (
    components_in_a_row,
    remove_instance_names,
    remove_shapes,
    write_gds_and_netlist,
)

SWITCH = "benes_mmi_heater_switch"
COUPLER = "grating_coupler_elliptical_trenches"
KINDS = "Kinds on a net (in brackets what says each value):"
ENDS = "Ends of the circuit (components the light enters by no port):"


def _as_gds(name: str, folder: Path) -> Path:
    """The public benchmark `name` as a GDS with its netlist, without a `.toml`."""
    module = importlib.import_module(f"benchmarks.{name}")
    gds_file = folder / f"{name}.gds"
    write_gds_and_netlist(module.build_schematic(), gds_file)
    return gds_file


def _in_a_row(folder: Path, components: dict[str, str], subcircuits: str, lines: str) -> Path:
    """`components` in a row as `row.gds`, with a netlist of the given `.subckt` lines of
    the cells and instance lines of the top circuit (its pins are the nets `p<n>`)."""
    gds_file = folder / "row.gds"
    write_gds_and_netlist(components_in_a_row(components), gds_file)
    pins = sorted({word for word in lines.split() if word[0] == "p" and word[1:].isdigit()})
    gds_file.with_suffix(".cir").write_text(
        f"{subcircuits}\n.subckt top {' '.join(pins)}\n{lines}\n.ends\n", encoding="utf-8"
    )
    return gds_file


def _report(gds_file: Path) -> list[str]:
    circuit = read_circuit(str(gds_file))
    assert circuit.description is not None
    return full_report(circuit, circuit.description).splitlines()


def _after(lines: list[str], heading: str, count: int) -> list[str]:
    """The `count` lines that follow the line `heading`."""
    at = lines.index(heading)
    return lines[at + 1 : at + 1 + count]


def test_the_report_names_each_value_and_what_says_it(tmp_path: Path) -> None:
    """Nothing is written for `cascade_8_compact`: the table and the settings say all of it."""
    gds_file = _as_gds("cascade_8_compact", tmp_path)
    circuit = read_circuit(str(gds_file))
    instances = len(circuit.schematic.netlist.instances)
    nets = len(circuit.schematic.nets)

    report = _report(gds_file)

    assert report[:6] == [
        "Circuit 'cascade_8_compact'",
        f"  layout:    {gds_file}",
        f"  netlist:   {gds_file.with_suffix('.cir')}",
        f"  .toml:     {gds_file.with_suffix('.toml')} (not there)",
        f"  instances: {instances} of 3 kinds",
        f"  nets:      {nets}",
    ]
    assert _after(report, KINDS, 9) == [
        f"  {COUPLER}, 16 of 16 instances",
        "    input ports:         none, an end of the circuit [the built-in table]",
        "    internal delay (um): 0 [an end of the circuit]",
        "  mmi2x2, 26 of 26 instances",
        "    input ports:         o1, o2 [the built-in table]",
        "    internal delay (um): 25.5 [the settings of its cell]",
        "  straight_heater_metal_undercut, 21 of 21 instances",
        "    input ports:         o1 [the built-in table]",
        "    internal delay (um): 320 [the settings of its cell]",
    ]
    inputs, outputs = _after(report, ENDS, 2)
    assert inputs == (
        "  inputs (8): "
        + ", ".join(f"gc_in_{n}" for n in range(8))
        + " [the component at the other end of its net]"
    )
    assert outputs.startswith("  outputs (8): gc_out_0, ")
    assert report[-3:] == ["Missing for path-length matching: nothing", "", "Nothing was routed."]


def test_the_technology_is_the_layers_the_router_reads(tmp_path: Path) -> None:
    """The heater and metal layers are obstacles of a run unless its flag says no."""
    report = _report(_as_gds("benes_4x4", tmp_path))

    def layers(of: tuple[tuple[int, int], ...]) -> str:
        return ", ".join(f"{number}/{datatype}" for number, datatype in of)

    assert _after(report, "Technology (fixed in the router):", 2) == [
        "  waveguide: 0.5 um wide on layer 1/0",
        (
            f"  obstacles: the shapes on {layers(tuple(OPTICAL_OBSTACLE_LAYERS))} and, unless "
            f"--include-heater-obstacles false, on {layers(tuple(HEATER_METAL_OBSTACLE_LAYERS))}"
        ),
    ]


def test_what_is_not_known_is_said_and_the_lines_to_write_are_shown(tmp_path: Path) -> None:
    """The switch of `benes_4x4` is in no table and no settings give its length: its two
    values are not known, no net has a direction, no end a side, and the entry is shown."""
    gds_file = _as_gds("benes_4x4", tmp_path)

    report = _report(gds_file)

    assert report[5].startswith("  nets:      16; the direction of 16 is not known (each is ")
    assert _after(report, f"  {SWITCH}, 6 of 6 instances", 2) == [
        "    input ports:         not known",
        "    internal delay (um): not known",
    ]
    assert _after(report, ENDS, 6) == [
        "  inputs (0): none",
        "  outputs (0): none",
        "  undecided (8): in_0, in_1, in_2, in_3, out_0, out_1, out_2, out_3",
        "    Whether such an end is an input or an output follows from the input ports of",
        "    the component at the other end of its net; or write `node_type` under",
        "    `[instances.<name>]` in the .toml.",
    ]
    (missing,) = read_circuit(str(gds_file)).missing_for_matching
    assert report[-7:] == [
        (
            "Missing for path-length matching: 1 entry. Add what follows to the .toml with a "
            "value for each `?`:"
        ),
        "",
        *(f"  {line}" for line in missing.splitlines()),
        "",
        "Nothing was routed.",
    ]


def test_a_value_of_the_toml_is_named_with_its_table_and_the_rest_follows_from_it(
    tmp_path: Path,
) -> None:
    """With the switch's input ports written, every net has a direction and every end a
    side. A delay written for one instance stands beside the delay of its kind."""
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".toml").write_text(
        f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\ninternal_delay_um = 320.0\n'
        "[instances.sw_s1_0]\ninternal_delay_um = 100.5\n",
        encoding="utf-8",
    )

    report = _report(gds_file)

    assert report[3] == f"  .toml:     {gds_file.with_suffix('.toml')} (read)"
    assert report[5] == "  nets:      16"
    assert _after(report, f"  {SWITCH}, 6 of 6 instances", 2) == [
        "    input ports:         o1, o2 [the .toml, [kinds]]",
        (
            "    internal delay (um): 320 [the .toml, [kinds]] for 5; "
            "100.5 [the .toml, [instances]] for 1"
        ),
    ]
    assert _after(report, ENDS, 2) == [
        "  inputs (4): in_0, in_1, in_2, in_3 [the component at the other end of its net]",
        "  outputs (4): out_0, out_1, out_2, out_3 [the component at the other end of its net]",
    ]
    assert "Missing for path-length matching: nothing" in report


def test_ends_with_different_sources_are_named_one_by_one(tmp_path: Path) -> None:
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".toml").write_text(
        f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\n[instances.in_0]\nnode_type = "input"\n',
        encoding="utf-8",
    )

    report = _report(gds_file)

    assert _after(report, ENDS, 1) == [
        "  inputs (4): in_0 [the .toml, [instances]], "
        + ", ".join(f"in_{n} [the component at the other end of its net]" for n in (1, 2, 3))
    ]


def test_an_end_the_toml_types_as_no_input_or_output_is_still_listed(tmp_path: Path) -> None:
    """A sink has its own list; an end typed as something else is named with its type."""
    gds_file = _in_a_row(
        tmp_path,
        {"a": "grating_coupler_te", "t": "straight", "z": "grating_coupler_te"},
        ".subckt gc o1\n.ends\n.subckt wg o1 o2\n.ends",
        "Xa n gc\nXt n m wg\nXz m gc",
    )
    gds_file.with_suffix(".toml").write_text(
        '[instances.a]\nnode_type = "gate"\n[instances.z]\nnode_type = "sink"\n',
        encoding="utf-8",
    )
    circuit = read_circuit(str(gds_file))

    assert _after(_report(gds_file), ENDS, 4) == [
        "  inputs (0): none",
        "  outputs (0): none",
        "  sinks (1): z [the .toml, [instances]]",
        "  typed otherwise in the .toml (1): a (gate)",
    ]
    assert short_report(circuit)[1] == "Ends of the circuit: 0 inputs, 0 outputs, 1 sink"


def test_a_kind_of_cells_with_different_ports_has_its_input_ports_per_cell(
    tmp_path: Path,
) -> None:
    """`mzi` is the 1x1 of the built-in table and a 2x2 nothing describes: the report
    says both, whichever comes first, as the tables hold them."""
    gds_file = _in_a_row(
        tmp_path,
        {"a": "grating_coupler_te", "wide": "mzi2x2_2x2", "one": "mzi", "z": "grating_coupler_te"},
        ".subckt gc o1\n.ends\n.subckt m1 o1 o2\n.ends\n.subckt m2 o1 o2 o3 o4\n.ends",
        "Xa n gc\nXwide n p1 p2 m m2\nXone m k m1\nXz k gc",
    )
    circuit = read_circuit(str(gds_file))
    one = circuit.schematic.netlist.instances["one"].component
    assert circuit.tables.input_ports_by_component[one] == ("o1",)

    assert _after(_report(gds_file), "  mzi, 2 of 2 instances", 1) == [
        "    input ports:         not known for 1; o1 [the built-in table] for 1"
    ]


def test_shapes_of_the_top_cell_and_warnings_are_part_of_the_report(tmp_path: Path) -> None:
    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_ref(gf.get_component("mmi2x2"), name="b").movex(200)
    top.add_polygon([(-60, -60), (260, -60), (260, 60), (-60, 60)], layer=(99, 0))
    gds_file = tmp_path / "frame.gds"
    top.write_gds(gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt top i1 i2 o1 o2\n"
        "Xa i1 i2 n3 n4 mmi\nXb n3 n4 o1 o2 mmi\n.ends\n",
        encoding="utf-8",
    )
    remove_shapes(gds_file, (1, 0))
    circuit = read_circuit(str(gds_file))
    assert len(circuit.warnings) == 1

    report = _report(gds_file)

    own = "the shapes the top cell draws itself are kept as one more instance"
    assert report[4] == f"  instances: 2 of 1 kind; {own}"
    assert short_report(circuit)[0] == (
        f"Read from frame.gds and frame.cir: 2 instances of 1 kind, 2 nets; {own}"
    )
    assert report[-5:] == [
        "",
        "Warnings:",
        f"  - {circuit.warnings[0]}",
        "",
        "Nothing was routed.",
    ]


def test_the_load_step_says_in_a_few_lines_what_was_read(tmp_path: Path) -> None:
    circuit = read_circuit(str(_as_gds("benes_4x4", tmp_path)))

    assert short_report(circuit) == [
        "Read from benes_4x4.gds and benes_4x4.cir: 14 instances of 2 kinds, 16 nets",
        "Ends of the circuit: 0 inputs, 0 outputs, 8 undecided (input or output not known)",
        (
            "Nets of which the direction is not known: 16 (each is routed from the port the "
            "netlist names first)"
        ),
        (
            "Missing for path-length matching: 1 entry to write in benes_4x4.toml "
            "(--describe-circuit true shows it)"
        ),
    ]


def test_a_circuit_that_lacks_nothing_has_two_lines(tmp_path: Path) -> None:
    circuit = read_circuit(str(_as_gds("cascade_8_compact", tmp_path)))

    assert short_report(circuit)[1:] == ["Ends of the circuit: 8 inputs, 8 outputs"]


def test_a_python_circuit_has_no_lines_of_its_own() -> None:
    circuit = read_circuit("benes_4x4")

    assert circuit.description is None
    assert short_report(circuit) == []


class _Routed(Exception):
    """Raised in place of routing: a test that sees it has routed."""


def _no_routing(monkeypatch: pytest.MonkeyPatch) -> None:
    def _stop(*_arguments: object, **_named: object) -> None:
        raise _Routed

    monkeypatch.setattr(flow, "route_circuit", _stop)


def test_the_lines_of_the_load_step_are_logged_in_a_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    monkeypatch.chdir(tmp_path)
    _no_routing(monkeypatch)
    gds_file = _as_gds("benes_4x4", tmp_path)
    expected = [f"      - {line}" for line in short_report(read_circuit(str(gds_file)))]

    with caplog.at_level(logging.INFO), pytest.raises(_Routed):
        cli.main([str(gds_file)])

    logged = [record.getMessage() for record in caplog.records]
    at = logged.index(expected[0])
    assert logged[at : at + len(expected)] == expected
    assert "Loading benchmark" in logged[at - 1]


def test_describe_circuit_prints_the_report_alone_and_routes_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Also with flags in the `.toml`, which a run announces with a line of its own."""
    monkeypatch.chdir(tmp_path)
    _no_routing(monkeypatch)
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".toml").write_text("[flags]\ncrossings = false\n", encoding="utf-8")

    with pytest.raises(SystemExit) as ended:
        cli.main([str(gds_file), "--describe-circuit", "true"])

    assert ended.value.code == 0
    assert capsys.readouterr().out.splitlines() == _report(gds_file)
    assert not (tmp_path / "build").exists()


def test_describe_circuit_checks_the_command_line_as_a_run_does(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    gds_file = _as_gds("benes_4x4", tmp_path)

    with pytest.raises(SystemExit) as ended:
        cli.main([str(gds_file), "--describe-circuit", "true", "--set", "no.such_setting=1"])

    assert ended.value.code == 2
    assert capsys.readouterr().err.startswith("error: ")


def test_describe_circuit_is_refused_in_the_flags_of_a_toml(tmp_path: Path) -> None:
    """There it would turn every run of the circuit into a report."""
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".toml").write_text("[flags]\ndescribe-circuit = true\n", encoding="utf-8")

    with pytest.raises(CircuitError, match="describe-circuit is a switch of the command line"):
        cli.main([str(gds_file)])


def test_without_a_netlist_describe_circuit_prints_one_to_fill_in(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Saved as it is printed, the netlist is read: every port an open end, no net. With
    two ports given one name, the circuit has that net, the name left in the list of
    open ends or not."""
    monkeypatch.chdir(tmp_path)
    gds_file = _as_gds("benes_4x4", tmp_path)
    netlist = gds_file.with_suffix(".cir")
    netlist.unlink()

    with pytest.raises(SystemExit) as ended:
        cli.main([str(gds_file), "--describe-circuit", "true"])

    assert ended.value.code == 0
    printed = capsys.readouterr().out
    lines = printed.splitlines()
    assert lines[0] == (
        f"* '{gds_file}' has no netlist beside it. Save what follows as '{netlist}' "
        "and join the ports."
    )
    assert all(line.startswith("* ") for line in lines[1:6])
    assert f".subckt {SWITCH} o1 o2 o3 o4" in lines
    assert f"Xsw_s0_0 sw_s0_0_o1 sw_s0_0_o2 sw_s0_0_o3 sw_s0_0_o4 {SWITCH}" in lines
    assert sorted(path.name for path in tmp_path.iterdir()) == ["benes_4x4.gds"]

    netlist.write_text(printed, encoding="utf-8")
    report = _report(gds_file)
    assert "  nets:      0" in report
    assert _after(report, KINDS, 1) == ["  none: the netlist joins no two ports"]
    assert f"Kinds on no net, of which nothing is asked: {SWITCH}, {COUPLER}" in report

    joined = printed.replace("in_0_o1", "first_net").replace("sw_s0_0_o1", "first_net")
    for text in (joined, joined.replace("+ first_net ", "+ ", 1)):
        netlist.write_text(text, encoding="utf-8")
        circuit = read_circuit(str(gds_file))
        assert [(net.name.lower(), {net.p1, net.p2}) for net in circuit.schematic.nets] == [
            ("first_net", {"in_0,o1", "sw_s0_0,o1"})
        ]


def test_the_netlist_can_be_sent_to_its_own_path(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """`... --describe-circuit true > chip.cir`: the shell makes the empty file first."""
    gds_file = _as_gds("benes_4x4", tmp_path)
    netlist = gds_file.with_suffix(".cir")
    netlist.write_text("", encoding="utf-8")

    with pytest.raises(SystemExit) as ended:
        cli.main([str(gds_file), "--describe-circuit", "true"])

    assert ended.value.code == 0
    assert capsys.readouterr().out.splitlines()[0].endswith("and join the ports.")


def test_two_ports_whose_names_would_read_the_same_get_different_nets(tmp_path: Path) -> None:
    """Port `l_e1` of the heater `h` and port `e1` of the pad `h_l` would both be the net
    `h_l_e1`, and two different cells of one kind the same `.subckt`."""
    gds_file = tmp_path / "names.gds"
    write_gds_and_netlist(
        components_in_a_row(
            {"h": "straight_heater_metal_undercut", "h_l": "pad", "m": "mzi", "n": "mzi2x2_2x2"}
        ),
        gds_file,
    )
    gds_file.with_suffix(".cir").unlink()

    printed = netlist_to_fill_in(gds_file).splitlines()

    assert ".subckt mzi o1 o2" in printed
    assert sum(line.startswith(".subckt mzi_2 o1 o2 ") for line in printed) == 1
    (pad,) = (line for line in printed if line.startswith("Xh_l "))
    assert pad.startswith("Xh_l h_l_e1_2 h_l_e2_2 h_l_e3_2 h_l_e4_2 ")
    nets = [word for line in printed if line[0] == "X" for word in line.split()[1:-1]]
    assert len({net.upper() for net in nets}) == len(nets)


def test_a_file_the_reader_refuses_gets_no_netlist_to_fill_in(tmp_path: Path) -> None:
    """A cell drawn by hand does not say what built it: said at once, and not after the
    netlist was filled in."""
    by_hand = gf.Component()
    by_hand.add_polygon([(0, 0), (10, 0), (10, 1), (0, 1)], layer=(1, 0))
    top = gf.Component()
    top.add_ref(by_hand, name="a")
    top.add_ref(gf.get_component("straight"), name="b").movex(100)
    gds_file = tmp_path / "by_hand.gds"
    top.write_gds(gds_file)

    with pytest.raises(CircuitError, match="does not say which gdsfactory function built it"):
        describe(find_circuit(str(gds_file)))


def test_a_name_that_is_no_word_of_a_netlist_is_printed_in_quotes_and_read(
    tmp_path: Path,
) -> None:
    """A minus sign in a given name, and in the name of an instance the file gives none,
    at a negative place (issue 228): the printed netlist is read as it is."""
    top = gf.Component()
    top.add_ref(gf.get_component("straight"), name="a-b")
    top.add_ref(gf.get_component("straight"), name="c").move((-942, -7))
    gds_file = tmp_path / "minus.gds"
    top.write_gds(gds_file)
    remove_instance_names(gds_file, only=("c",))

    printed = netlist_to_fill_in(gds_file)

    lines = printed.splitlines()
    assert "X'a-b' 'a-b_o1' 'a-b_o2' straight" in lines
    (unnamed,) = (line.split()[0] for line in lines if line.startswith("X'straight_"))
    assert unnamed.endswith("_-942000_-7000'")
    pins = [word for line in lines if line.startswith("+ ") for word in line.split()[1:]]
    assert pins[-2:] == ["'a-b_o1'", "'a-b_o2'"]
    netlist = gds_file.with_suffix(".cir")
    netlist.write_text(printed, encoding="utf-8")
    assert read_circuit(str(gds_file)).schematic.nets == []
    name = unnamed[2:-1]
    netlist.write_text(
        printed.replace("'a-b_o2'", "joined").replace(f"'{name}_o1'", "joined"), encoding="utf-8"
    )
    (net,) = read_circuit(str(gds_file)).schematic.nets
    assert {net.p1, net.p2} == {"a-b,o2", f"{name},o1"}


def test_a_name_a_netlist_cannot_hold_is_said_instead_of_a_netlist(tmp_path: Path) -> None:
    top = gf.Component()
    top.add_ref(gf.get_component("straight"), name="a'b")
    top.add_ref(gf.get_component("straight"), name="c").movex(100)
    gds_file = tmp_path / "odd.gds"
    top.write_gds(gds_file)

    with pytest.raises(CircuitError, match=r"odd\.gds: no netlist can be printed for it") as said:
        netlist_to_fill_in(gds_file)

    assert str(tmp_path) in str(said.value)
    assert "/tmp/tmp" not in str(said.value).replace(str(tmp_path), "")


def test_a_top_cell_without_instances_gets_no_netlist(tmp_path: Path) -> None:
    top = gf.Component()
    top.add_polygon([(0, 0), (10, 0), (10, 1), (0, 1)], layer=(1, 0))
    gds_file = tmp_path / "bare.gds"
    top.write_gds(gds_file)

    with pytest.raises(CircuitError, match="its top cell places no instance"):
        netlist_to_fill_in(gds_file)


def test_the_error_of_a_missing_netlist_names_the_switch(tmp_path: Path) -> None:
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".cir").unlink()

    with pytest.raises(CircuitError, match="--describe-circuit true prints one to fill in"):
        read_circuit(str(gds_file))


def test_describe_circuit_refuses_a_python_circuit_with_exit_code_2(
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(lambda: cli.main(["benes_4x4", "--describe-circuit", "true"]))

    assert ended.value.code == 2
    assert "error: 'benes_4x4' is a Python circuit" in capsys.readouterr().err


@pytest.mark.parametrize("named", ["no_such_circuit", "nothing.gds"])
def test_describe_circuit_says_of_a_circuit_that_is_not_there_what_a_run_says(
    named: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)

    with pytest.raises(CircuitError, match="not found") as described:
        cli.main([named, "--describe-circuit", "true"])
    with pytest.raises(CircuitError) as run:
        cli.main([named])

    assert str(described.value) == str(run.value)

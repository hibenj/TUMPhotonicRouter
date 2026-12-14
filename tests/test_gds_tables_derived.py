"""The tables of the path-length analysis, derived for a circuit read from a GDS."""

from __future__ import annotations

import importlib
from pathlib import Path

import pytest
from photonic_router.benchmark_metadata import (
    declared_tables,
    resolve_internal_delays_for_instances,
)
from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.gds.gds_circuit_components import internal_delay_um_by_rule

from tests.fixtures.gds_circuits import components_in_a_row, write_gds_and_netlist

REPO_ROOT = Path(__file__).resolve().parents[1]
SWITCH = "benes_mmi_heater_switch"


def _as_gds(name: str, folder: Path) -> Path:
    """The public benchmark `name` as a GDS with its netlist, without a `.toml`."""
    module = importlib.import_module(f"benchmarks.{name}")
    gds_file = folder / f"{name}.gds"
    write_gds_and_netlist(module.build_schematic(), gds_file)
    return gds_file


@pytest.mark.parametrize("name", ["heater_s_mod", "cascade_8_compact"])
def test_the_derived_tables_are_the_ones_the_python_module_declares(
    name: str, tmp_path: Path
) -> None:
    """Nothing is written for the GDS: the inputs and outputs of the circuit and the
    delay of every instance on a net come from the file and the built-in table."""
    module = importlib.import_module(f"benchmarks.{name}")
    declared = declared_tables(module)
    written = module.build_schematic()

    circuit = read_circuit(str(_as_gds(name, tmp_path)))

    assert circuit.missing_for_matching == ()
    assert circuit.notes == ()
    ends = {
        instance: node_type
        for instance, node_type in declared.node_types.items()
        if node_type in ("input", "output", "sink")
    }
    assert len(ends) == 16
    assert circuit.tables.node_types == ends
    of_the_module = resolve_internal_delays_for_instances(written, declared.internal_delays_um)
    derived = resolve_internal_delays_for_instances(
        circuit.schematic, circuit.tables.internal_delays_um
    )
    on_a_net = {end.split(",")[0] for net in written.nets for end in (net.p1, net.p2)}
    assert {name: derived[name] for name in on_a_net} == {
        name: of_the_module[name] for name in on_a_net
    }
    assert {25.5, 320.0, 0.0} <= set(derived.values())


def test_what_cannot_be_derived_is_listed_as_the_lines_to_paste(tmp_path: Path) -> None:
    """The switch of `benes_4x4` is no kind the built-in table holds, and no rule gives its
    length: one entry, with both keys. Pasted and filled in, nothing is missing."""
    gds_file = _as_gds("benes_4x4", tmp_path)

    (missing,) = read_circuit(str(gds_file)).missing_for_matching

    assert missing.splitlines() == [
        f"[kinds.{SWITCH}]",
        (
            "input_ports = []  # the ports the light enters by, of o1, o2, o3, o4; "
            "[] for an end of the circuit"
        ),
        "internal_delay_um = 0.0  # the length the light travels inside one, in um",
    ]
    filled_in = missing.replace("input_ports = []", 'input_ports = ["o1", "o2"]').replace(
        "internal_delay_um = 0.0", "internal_delay_um = 320.0"
    )
    gds_file.with_suffix(".toml").write_text(filled_in + "\n", encoding="utf-8")
    circuit = read_circuit(str(gds_file))
    assert circuit.missing_for_matching == ()
    from benchmarks import benes_4x4

    declared = declared_tables(benes_4x4)
    assert circuit.tables.node_types == {
        instance: node_type
        for instance, node_type in declared.node_types.items()
        if node_type != "gate"
    }
    assert circuit.tables.internal_delays_um["sw_s1_0"] == 320.0
    assert circuit.tables.internal_delays_um["in_0"] == 0.0


def test_a_run_with_matching_ends_before_routing_when_something_is_missing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    gds_file = _as_gds("benes_4x4", tmp_path)

    with pytest.raises(CircuitError) as stopped:
        cli.main([str(gds_file), "--path-length-matching", "true"])

    message = str(stopped.value)
    assert "the path-length matching of 'benes_4x4' needs 1 entries" in message
    assert f"Add them to '{gds_file.with_suffix('.toml')}'" in message
    assert "--path-length-matching false" in message
    assert f"[kinds.{SWITCH}]\ninput_ports = []" in message
    assert not (tmp_path / "build").exists()


def test_the_ends_of_a_net_between_two_couplers_are_asked_for(tmp_path: Path) -> None:
    """Neither end has a side, so nothing says which is the input."""
    gds_file = tmp_path / "loop.gds"
    schematic = components_in_a_row({"a": "grating_coupler_te", "z": "grating_coupler_te"})
    write_gds_and_netlist(schematic, gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt gc o1\n.ends\n.subckt top\nXa n gc\nXz n gc\n.ends\n", encoding="utf-8"
    )

    circuit = read_circuit(str(gds_file))

    assert circuit.tables.node_types == {}
    assert circuit.missing_for_matching == (
        '[instances.a]\nnode_type = "input"  # or "output": its net meets z,o1, which does not say',
        '[instances.z]\nnode_type = "input"  # or "output": its net meets a,o1, which does not say',
    )


def test_a_length_the_cell_says_of_itself_is_taken_with_a_note(tmp_path: Path) -> None:
    """A bend has no setting `length` and no rule; its `info` holds its length."""
    gds_file = tmp_path / "bend.gds"
    write_gds_and_netlist(components_in_a_row({"a": "mmi2x2", "b": "bend_euler"}), gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt bend o1 o2\n.ends\n"
        ".subckt top p1 p2 p3 p4\nXa p1 p2 n p3 mmi\nXb n p4 bend\n.ends\n",
        encoding="utf-8",
    )
    gds_file.with_suffix(".toml").write_text(
        '[kinds.bend_euler]\ninput_ports = ["o1"]\n', encoding="utf-8"
    )

    circuit = read_circuit(str(gds_file))

    assert circuit.missing_for_matching == ()
    length = circuit.tables.internal_delays_um["b"]
    assert isinstance(length, float)
    assert length == pytest.approx(16.637, abs=0.01)
    (note,) = circuit.notes
    assert (
        "the internal delay of the kind 'bend_euler' is the length its cell says of itself" in note
    )
    assert "[kinds.bend_euler] internal_delay_um" in note


@pytest.mark.parametrize(
    ("kind", "settings", "length"),
    [
        ("mmi2x2", {"length_mmi": 5.5, "length_taper": 10, "width_mmi": 2.5}, 25.5),
        ("mmi1x2", {"length_mmi": 5.5, "length_taper": 10}, 25.5),
        ("straight_heater_metal_undercut", {"length": 320, "length_undercut": 5}, 320.0),
        ("straight", {"length": 12.5}, 12.5),
        ("bend_euler", {"radius": 10}, None),
        ("straight", {"length": True}, None),
        ("straight", {"length": "long"}, None),
        ("arm_pair", {"arm_length": 100}, None),
    ],
)
def test_the_rule_of_a_kind_gives_its_physical_length_or_nothing(
    kind: str, settings: dict[str, float | str | bool | None], length: float | None
) -> None:
    assert internal_delay_um_by_rule(kind, settings) == length


@pytest.mark.e2e
def test_a_circuit_is_matched_from_its_gds_without_a_table_written_for_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """`cascade_8_compact` with matching on: its 26 groups are derived and all are matched."""
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    gds_file = _as_gds("cascade_8_compact", tmp_path)
    gds_file.with_suffix(".toml").write_text(
        (REPO_ROOT / "benchmarks" / "cascade_8_compact.toml").read_text(encoding="utf-8"),
        encoding="utf-8",
    )

    cli.main([str(gds_file)])

    summary = next(
        line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY ")
    )
    assert " ok=yes " in summary
    assert " plm_groups=26 plm_over_tolerance=0 " in summary

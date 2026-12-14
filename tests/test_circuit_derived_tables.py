"""The tables of the path-length analysis, derived for a circuit read from a GDS."""

from __future__ import annotations

import importlib
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest
from photonic_router.benchmark_metadata import (
    declared_tables,
    resolve_internal_delays_for_instances,
)
from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.gds.gds_circuit_components import (
    KINDS_WITH_A_DELAY_RULE,
    arm_pair_path_length_um,
    internal_delay_um_by_rule,
)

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
            "input_ports = ?  # a list of the ports the light enters by, of o1, o2, o3, o4; "
            "[] for an end of the circuit"
        ),
        "internal_delay_um = ?  # the length the light travels inside one, in um",
    ]
    filled_in = missing.replace("input_ports = ?", 'input_ports = ["o1", "o2"]').replace(
        "internal_delay_um = ?", "internal_delay_um = 320.0"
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


def test_lines_pasted_and_not_filled_in_are_refused(tmp_path: Path) -> None:
    """A `?` is no value of TOML, so a pasted entry is never taken for an answer."""
    gds_file = _as_gds("benes_4x4", tmp_path)
    (missing,) = read_circuit(str(gds_file)).missing_for_matching
    gds_file.with_suffix(".toml").write_text(missing + "\n", encoding="utf-8")

    with pytest.raises(CircuitError, match="not valid TOML"):
        read_circuit(str(gds_file))


def test_a_key_missing_in_an_entry_the_toml_has_does_not_open_the_entry_again(
    tmp_path: Path,
) -> None:
    """TOML refuses a table written twice: a comment names the entry the line goes under."""
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".toml").write_text(
        f'[kinds.{SWITCH}]\ninput_ports = ["o1", "o2"]\n', encoding="utf-8"
    )

    (missing,) = read_circuit(str(gds_file)).missing_for_matching

    assert missing.splitlines() == [
        f"# under the [kinds.{SWITCH}] that the file has:",
        "internal_delay_um = ?  # the length the light travels inside one, in um",
    ]


_ARM_PAIR = {
    "arm_length": 100.0,
    "arm_separation": 20.0,
    "extension": 20.0,
    "pitch_in": 2.0,
    "pitch_out": 2.0,
    "bend_radius": 5.0,
}


def _stopped(arguments: list[str]) -> str:
    from photonic_router import cli

    with pytest.raises(CircuitError) as stopped:
        cli.main(arguments)
    return str(stopped.value)


def test_a_run_with_matching_ends_before_routing_when_something_is_missing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    gds_file = _as_gds("benes_4x4", tmp_path)

    message = _stopped([str(gds_file), "--path-length-matching", "true"])

    assert "the path-length matching of 'benes_4x4' needs 1 entry that" in message
    assert f"Add what follows to '{gds_file.with_suffix('.toml')}' with a value for each `?`" in (
        message
    )
    assert "--path-length-matching false" in message
    assert f"[kinds.{SWITCH}]\ninput_ports = ?" in message
    assert not (tmp_path / "build").exists()


def test_matching_switched_on_by_the_toml_ends_the_run_the_same_way(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    gds_file = _as_gds("benes_4x4", tmp_path)
    gds_file.with_suffix(".toml").write_text(
        '[flags]\npath-length-matching = "true"\n', encoding="utf-8"
    )

    assert "needs 1 entry that" in _stopped([str(gds_file)])
    assert not (tmp_path / "build").exists()


@pytest.mark.e2e
def test_the_stop_ends_the_program_with_the_message_and_no_traceback(tmp_path: Path) -> None:
    gds_file = _as_gds("benes_4x4", tmp_path)

    run = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "routing_flow.py"),
            str(gds_file),
            "--path-length-matching",
            "true",
        ],
        cwd=tmp_path,
        env={**os.environ, "BROWSER": "/bin/true"},
        capture_output=True,
        text=True,
        check=False,
    )

    assert run.returncode == 2
    assert "error: the path-length matching of 'benes_4x4' needs 1 entry" in run.stderr
    assert "Traceback" not in run.stderr


@pytest.mark.e2e
def test_without_matching_a_gap_is_no_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    gds_file = _as_gds("benes_4x4", tmp_path)

    cli.main([str(gds_file), "--path-length-matching", "false"])

    assert " ok=yes nets=16 " in _summary(capsys)


def _two_couplers(tmp_path: Path, between: str | None = None) -> Path:
    """Grating couplers `a` and `z`, joined, or with a straight `t` between them."""
    gds_file = tmp_path / "ends.gds"
    components = {"a": "grating_coupler_te", "z": "grating_coupler_te"}
    lines = "Xa n gc\nXz n gc\n"
    if between is not None:
        components["t"] = between
        lines = "Xa n gc\nXt n m wg\nXz m gc\n"
    write_gds_and_netlist(components_in_a_row(components), gds_file)
    gds_file.with_suffix(".cir").write_text(
        f".subckt gc o1\n.ends\n.subckt wg o1 o2\n.ends\n.subckt top\n{lines}.ends\n",
        encoding="utf-8",
    )
    return gds_file


def test_the_ends_of_a_net_between_two_couplers_are_asked_for(tmp_path: Path) -> None:
    """Neither end has a side, so nothing says which is the input."""
    circuit = read_circuit(str(_two_couplers(tmp_path)))

    assert circuit.tables.node_types == {}
    assert circuit.missing_for_matching == (
        (
            '[instances.a]\nnode_type = ?  # "input" or "output": its net meets z,o1, '
            "which does not say"
        ),
        (
            '[instances.z]\nnode_type = ?  # "input" or "output": its net meets a,o1, '
            "which does not say"
        ),
    )


def test_a_node_type_written_for_the_other_end_decides_before_its_port(tmp_path: Path) -> None:
    """`a` sits at `o1` of the straight, its input port: by the port `a` is an input. The
    `.toml` calls the straight an input of the circuit, so the light arrives at `a`."""
    gds_file = _two_couplers(tmp_path, between="straight")
    assert read_circuit(str(gds_file)).tables.node_types == {"a": "input", "z": "output"}

    gds_file.with_suffix(".toml").write_text(
        '[instances.t]\nnode_type = "input"\n', encoding="utf-8"
    )

    assert read_circuit(str(gds_file)).tables.node_types == {
        "t": "input",
        "a": "output",
        "z": "output",
    }


def test_a_length_the_cell_says_of_itself_is_shown_and_not_taken(tmp_path: Path) -> None:
    """A bend has no rule; its `info` holds a length, which may not be the way of the light
    (of a `spiral` the setting is 100 and the way 2635.8)."""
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

    assert "b" not in circuit.tables.internal_delays_um
    (missing,) = circuit.missing_for_matching
    assert missing.splitlines()[0] == "# under the [kinds.bend_euler] that the file has:"
    assert re.fullmatch(
        r"internal_delay_um = \?  # the length the light travels inside one, in um; "
        r"its cell says 16\.63\d* of itself",
        missing.splitlines()[1],
    )


def test_a_kind_of_cells_with_different_ports_cannot_be_declared_and_is_said_so(
    tmp_path: Path,
) -> None:
    """`[kinds]` has one entry per kind; `mmi` builds a 2x2 and a 4x4 here."""
    gds_file = tmp_path / "mmis.gds"
    schematic = components_in_a_row({"a": "mmi", "b": "mmi"})
    schematic.netlist.instances["a"].settings = {"inputs": 2, "outputs": 2}
    schematic.netlist.instances["b"].settings = {"inputs": 4, "outputs": 4}
    write_gds_and_netlist(schematic, gds_file)
    gds_file.with_suffix(".cir").write_text(
        ".subckt m2 o1 o2 o3 o4\n.ends\n.subckt m4 o1 o2 o3 o4 o5 o6 o7 o8\n.ends\n"
        ".subckt top p1 p2 p3 q1 q2 q3 q4 q5 q6 q7\nXa p1 p2 n p3 m2\n"
        "Xb n q1 q2 q3 q4 q5 q6 q7 m4\n.ends\n",
        encoding="utf-8",
    )

    (missing,) = read_circuit(str(gds_file)).missing_for_matching

    opening, ports, delay = missing.splitlines()
    assert opening == "[kinds.mmi]"
    assert ports == (
        "# the kind 'mmi' stands for cells with different optical ports "
        "(o1, o2, o3, o4; o1, o2, o3, o4, o5, o6, o7, o8), and one entry cannot name the "
        "input ports of all of them: this circuit cannot be matched from its GDS yet"
    )
    assert delay.startswith("internal_delay_um = ?")


@pytest.mark.parametrize(
    ("kind", "settings", "length"),
    [
        ("mmi2x2", {"length_mmi": 5.5, "length_taper": 10, "width_mmi": 2.5}, 25.5),
        ("mmi1x2", {"length_mmi": 5.5, "length_taper": 10}, 25.5),
        ("straight_heater_metal_undercut", {"length": 320, "length_undercut": 5}, 320.0),
        ("straight_heater_metal", {"length": 320}, 320.0),
        ("straight", {"length": 12.5}, 12.5),
        ("arm_pair", _ARM_PAIR, arm_pair_path_length_um(**_ARM_PAIR)),
        ("bend_euler", {"radius": 10}, None),
        ("spiral", {"length": 100}, None),
        ("coupler", {"length": 20.0, "gap": 0.236}, None),
        ("straight_heater_meander", {"length": 300}, None),
        ("mmi_tapered", {"length_mmi": 5.5, "length_taper": 10}, None),
        ("straight", {"length": True}, None),
        ("straight", {"length": "long"}, None),
        ("straight", {}, None),
        ("arm_pair", {"arm_length": 100}, None),
    ],
)
def test_the_rule_of_a_kind_gives_its_physical_length_or_nothing(
    kind: str, settings: dict[str, float | str | bool | None], length: float | None
) -> None:
    """Only a kind in the table has a rule: a setting `length` of another is not its way."""
    assert internal_delay_um_by_rule(kind, settings) == length
    assert (kind in KINDS_WITH_A_DELAY_RULE) == (
        kind
        in {
            "mmi1x2",
            "mmi2x2",
            "straight",
            "straight_heater_metal",
            "straight_heater_metal_undercut",
            "arm_pair",
            "directional_coupler",
        }
    )


def test_the_extraction_refuses_settings_its_rule_cannot_read() -> None:
    """A kind without a rule has no delay there; a kind with one and bad settings is an error."""
    from types import SimpleNamespace as Instance

    from photonic_router.gds.gds_circuit_rebuild import _internal_delay_um

    assert _internal_delay_um(Instance(component="ring_single", settings={"length_x": 4})) == 0.0
    assert _internal_delay_um(Instance(component="straight", settings={"length": 10.0})) == 10.0
    with pytest.raises(ValueError, match="the settings of a 'mmi2x2' do not give its length"):
        _internal_delay_um(Instance(component="mmi2x2", settings={"width_mmi": 2.5}))


def _summary(capsys: pytest.CaptureFixture[str]) -> str:
    return next(
        line for line in capsys.readouterr().out.splitlines() if line.startswith("SUMMARY ")
    )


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

    summary = _summary(capsys)
    assert " ok=yes " in summary
    assert " plm_groups=26 plm_over_tolerance=0 " in summary

"""The reader refuses a circuit whose waveguides are not the router's (design note 0009, 7)."""

from __future__ import annotations

import logging
from pathlib import Path

import pytest
from gdsfactory.schematic import Net
from photonic_router.circuits import CircuitError, read_circuit

from tests.fixtures.gds_circuits import (
    components_in_a_row,
    remove_shapes,
    write_gds_and_netlist,
)

_NETLIST = (
    ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt wg o1 o2\n.ends\n"
    ".subckt top p1 p2 p3 p4\nXa p1 p2 n p3 mmi\nXb n p4 wg\n.ends\n"
)


def _an_mmi_and_a_straight(tmp_path: Path, **settings: float | str) -> Path:
    """An `mmi2x2` `a` whose `o3` is joined to `o1` of a `straight` `b` with `settings`."""
    gds_file = tmp_path / "pair.gds"
    schematic = components_in_a_row({"a": "mmi2x2", "b": "straight"})
    schematic.netlist.instances["b"].settings = dict(settings)
    write_gds_and_netlist(schematic, gds_file)
    gds_file.with_suffix(".cir").write_text(_NETLIST, encoding="utf-8")
    return gds_file


def test_waveguides_of_the_routers_width_and_layer_are_read_without_a_word(
    tmp_path: Path,
) -> None:
    assert read_circuit(str(_an_mmi_and_a_straight(tmp_path))).warnings == ()


def test_a_port_of_another_width_on_a_net_ends_the_run(tmp_path: Path) -> None:
    gds_file = _an_mmi_and_a_straight(tmp_path, width=1.0)

    with pytest.raises(CircuitError) as refused:
        read_circuit(str(gds_file))

    assert str(refused.value) == (
        f"{gds_file}: the router joins optical ports 0.5 um wide on layer 1/0 and no others, "
        "and 1 port(s) of the nets are not such a port: b,o1 (1 um on layer 1/0)"
    )


def test_a_port_on_another_layer_on_a_net_ends_the_run(tmp_path: Path) -> None:
    gds_file = _an_mmi_and_a_straight(tmp_path, cross_section="nitride", width=0.5)

    with pytest.raises(CircuitError, match=r"b,o1 \(0\.5 um on layer 34/0\)"):
        read_circuit(str(gds_file))


def test_a_port_that_no_net_uses_may_be_any_waveguide(tmp_path: Path) -> None:
    """Only what the router has to join is asked: `b` is on no net here."""
    gds_file = _an_mmi_and_a_straight(tmp_path, width=1.0)
    gds_file.with_suffix(".cir").write_text(
        _NETLIST.replace("Xb n p4 wg", "Xb p5 p4 wg").replace("p3 p4\n", "p3 p4 p5 n\n"),
        encoding="utf-8",
    )

    assert read_circuit(str(gds_file)).warnings == ()


def test_many_ports_are_counted_and_the_first_are_named(tmp_path: Path) -> None:
    gds_file = tmp_path / "row.gds"
    names = [f"s{index}" for index in range(12)]
    schematic = components_in_a_row(dict.fromkeys(names, "straight"))
    for name in names:
        schematic.netlist.instances[name].settings = {"width": 0.8}
    write_gds_and_netlist(schematic, gds_file)
    pins = " ".join(["a"] + [f"n{index}" for index in range(11)] + ["z"])
    lines = "".join(
        f"X{name} {pins.split()[index]} {pins.split()[index + 1]} wg\n"
        for index, name in enumerate(names)
    )
    gds_file.with_suffix(".cir").write_text(
        f".subckt wg o1 o2\n.ends\n.subckt top a z\n{lines}.ends\n", encoding="utf-8"
    )

    with pytest.raises(CircuitError) as refused:
        read_circuit(str(gds_file))

    message = str(refused.value)
    assert "and 22 port(s) of the nets are not such a port: " in message
    assert message.count("(0.8 um on layer 1/0)") == 8
    assert message.endswith(", and 14 more")


def test_a_net_at_a_port_that_is_not_optical_ends_the_run(tmp_path: Path) -> None:
    """The netlist may join any two ports; the router joins optical ones."""
    gds_file = tmp_path / "heaters.gds"
    schematic = components_in_a_row({"a": "straight_heater_metal", "b": "straight_heater_metal"})
    schematic.add_net(Net(p1="a,l_e1", p2="b,l_e1"))
    write_gds_and_netlist(schematic, gds_file)

    with pytest.raises(CircuitError) as refused:
        read_circuit(str(gds_file))

    assert (
        "2 port(s) of the nets are not such a port: a,l_e1 (a port of the type 'electrical'), "
        "b,l_e1 (a port of the type 'electrical')"
    ) in str(refused.value)


def _emptied(tmp_path: Path) -> Path:
    """An `mmi2x2` `a` joined to two `straight`s `b` and `c` in a row, a `bend_euler` `d` on
    no net, and nothing left on layer 1/0 in any cell; the ports stay as they were."""
    gds_file = tmp_path / "bare.gds"
    write_gds_and_netlist(
        components_in_a_row({"a": "mmi2x2", "b": "straight", "c": "straight", "d": "bend_euler"}),
        gds_file,
    )
    gds_file.with_suffix(".cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt wg o1 o2\n.ends\n"
        ".subckt top p1 p2 p3 p4 p5 p6\n"
        "Xa p1 p2 n p3 mmi\nXb n m wg\nXc m p4 wg\nXd p5 p6 wg\n.ends\n",
        encoding="utf-8",
    )
    remove_shapes(gds_file, (1, 0))
    return gds_file


def test_a_cell_on_a_net_that_draws_nothing_on_the_routers_layer_is_warned_of_once_per_kind(
    tmp_path: Path,
) -> None:
    """Two instances of `straight` are one warning; `bend_euler` is on no net and is none."""
    warnings = read_circuit(str(_emptied(tmp_path))).warnings

    assert [warning.split(" has no shape on layer 1/0")[0] for warning in warnings] == [
        "the cell of the kind 'mmi2x2'",
        "the cell of the kind 'straight'",
    ]


def test_the_warnings_of_the_reader_are_said_in_the_load_step_of_a_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    from photonic_router import cli, flow

    class _Loaded(Exception):
        """Ends the run after the load step: what is routed is no part of this test."""

    def _stop(*_arguments: object) -> None:
        raise _Loaded

    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(flow, "route_circuit", _stop)
    gds_file = _emptied(tmp_path)
    warnings = read_circuit(str(gds_file)).warnings

    with caplog.at_level(logging.WARNING), pytest.raises(_Loaded):
        cli.main([str(gds_file)])

    logged = [record.getMessage() for record in caplog.records if record.levelno >= logging.WARNING]
    assert logged == [f"      - {warning}" for warning in warnings]
    assert len(logged) == 2

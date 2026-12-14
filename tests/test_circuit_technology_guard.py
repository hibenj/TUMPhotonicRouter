"""The reader refuses a circuit whose waveguides are not the router's (design note 0009, 7)."""

from __future__ import annotations

import logging
from pathlib import Path

import pytest
from photonic_router.circuits import CircuitError, read_circuit

from tests.fixtures.gds_circuits import components_in_a_row, remove_shapes, write_gds_and_netlist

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
        f"{gds_file}: the router draws waveguides 0.5 um wide on layer 1/0 and nothing else, "
        "and 1 port(s) of the nets are not such a waveguide: b,o1 (1 um on layer 1/0). "
        "A circuit of another technology is not routed yet"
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
    assert "and 22 port(s) of the nets are not such a waveguide: " in message
    assert message.count("(0.8 um on layer 1/0)") == 8
    assert ", and 14 more. " in message


def test_a_cell_that_draws_nothing_on_the_routers_layer_is_a_warning_of_the_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """The ports say 0.5 um on 1/0 and no shape is there: read, and said once per kind.

    The run goes on after the warning. Here nothing of the two cells is left to see, so it
    ends in the verifier, which is no part of what this test holds."""
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    gds_file = _an_mmi_and_a_straight(tmp_path)
    remove_shapes(gds_file, (1, 0))

    warnings = read_circuit(str(gds_file)).warnings

    assert [warning.split(" has no shape on layer 1/0")[0] for warning in warnings] == [
        "the cell of the kind 'mmi2x2'",
        "the cell of the kind 'straight'",
    ]
    with caplog.at_level(logging.WARNING), pytest.raises(RuntimeError, match="verification"):
        cli.main([str(gds_file)])
    logged = [record.getMessage() for record in caplog.records if record.levelno >= logging.WARNING]
    assert f"      - {warnings[0]}" in logged
    assert f"      - {warnings[1]}" in logged

"""A net that finds no route because its port faces the chip edge says so (issue 180).

The chip is the box of the components with no margin. A straight turned by
90 degrees at the top of the layout has its upper port on that edge: the
run ends with the exit code of a net without a route and a message that names the port, the edge, the
room and the switch, without a traceback, and with the switch it routes.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router import cli

pytestmark = pytest.mark.e2e

_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("up", straight, Placement(x=0, y=0, rotation=90))
    schematic.add_instance("side", straight, Placement(x=80, y=10))
    schematic.add_net(Net(p1="up,o2", p2="side,o1", name="n0"))
    return schematic
"""


def _run(tmp_path: Path, *flags: str) -> int:
    circuit = tmp_path / "edge.py"
    circuit.write_text(_CIRCUIT, encoding="utf-8")
    arguments = [str(circuit), "--electrical-routing", "false", *flags]
    try:
        cli.run_as_program(lambda: cli.main(arguments))
    except SystemExit as ended:
        return int(ended.code or 0)
    return 0


def test_the_run_names_the_port_the_edge_the_room_and_the_switch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    assert _run(tmp_path) == cli.EXIT_NO_ROUTE_FOUND

    said = capsys.readouterr()
    assert "Traceback" not in said.err and "Traceback" not in said.out
    first, cause = said.err.splitlines()
    assert first.startswith("error: No route found for n0: up,o2 -> side,o1. ")
    assert cause == (
        "Port up,o2 faces the top chip edge with 0 um of room in front of it; a route "
        "needs 10 um there to turn away (the bend radius and 2 cells of the grid). "
        "`--chip-add-y-um` adds room: 10 um more is enough for this port."
    )
    assert " ok=no " in said.out


@pytest.mark.parametrize(("added_um", "routes"), [(8, False), (10, True)])
def test_the_circuit_routes_with_the_room_the_message_asks_for(
    added_um: int,
    routes: bool,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.chdir(tmp_path)

    code = _run(tmp_path, "--chip-add-y-um", str(added_um))

    said = capsys.readouterr()
    assert (code == 0) is routes
    assert (" ok=yes nets=1 failed_attempts=0 " in said.out) is routes
    assert ("2 um more is enough" in said.err) is not routes

"""Two ports that face each other with a small sideways offset say why they are not joined (issue 213).

The chip is the box of the components with no margin. Two straights that
face each other 40 um apart are joined by two bends only from a sideways
offset of 6 cells of the grid on; below that the route has to go around,
which the chip has no room for: the run ends as a net without a route and
names the ports, the distance, the offset and the switch, and with the
switch it routes. At 6 cells the search finds a route of two bends back to
back that the endpoint correction cannot join to the ports: that is a
defect of the router still, and its message names the ports and how the
ends lie instead of speaking of meanders.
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
    straight = Instance(component="straight", settings={"length": 10})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=50, y={offset}))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    return schematic
"""


def _run(tmp_path: Path, offset_um: int, *flags: str) -> int:
    circuit = tmp_path / f"facing_{offset_um}.py"  # a name per case: the cell is named after it
    circuit.write_text(_CIRCUIT.replace("{offset}", str(offset_um)), encoding="utf-8")
    arguments = [str(circuit), "--electrical-routing", "false", *flags]
    try:
        cli.run_as_program(lambda: cli.main(arguments))
    except SystemExit as ended:
        return int(ended.code or 0)
    return 0


def test_an_offset_two_bends_cannot_make_is_named_with_the_ports_and_the_switch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    assert _run(tmp_path, 8) == cli.EXIT_NO_ROUTE_FOUND

    said = capsys.readouterr()
    assert "Traceback" not in said.err and "Traceback" not in said.out
    first, cause = said.err.splitlines()
    assert first.startswith("error: No route found for n0: a,o2 -> b,o1. ")
    assert cause == (
        "Ports a,o2 and b,o1 face each other 40 um apart with a sideways offset of 8 um "
        "(4 cells of the grid). Two bends move a route sideways by 6 cells (12 um, twice "
        "the bend radius) or more, so these ports are joined only by a way around the line "
        "between them, and that needs room beside and between the ports: "
        "`--chip-add-y-um` adds room beside them."
    )


def test_with_room_beside_the_ports_the_net_goes_around(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    assert _run(tmp_path, 8, "--chip-add-y-um", "20") == 0

    assert " ok=yes " in capsys.readouterr().out


def test_a_route_that_is_not_joined_to_its_ports_names_them_and_no_meander(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    # the end is a defect until the correction joins two bends back to back to
    # ports off the grid; this test then gives way to one that expects `ok=yes`
    assert _run(tmp_path, 13) == cli.EXIT_INTERNAL_DEFECT

    said = capsys.readouterr()
    assert "meander" not in said.err
    assert said.err.splitlines()[-1] == (
        "internal error: RuntimeError: net 'n0' reached realization without a corrected "
        "centerline: Checked grid-to-port endpoint correction skipped for net 'n0' "
        "(a,o2 -> b,o1): no straight piece of the route can take up the offset between "
        "the grid and the port. The route found on the grid passes 0.75 um beside a,o2 "
        "and 0.25 um beside b,o1; the two ports face each other 40 um apart with a "
        "sideways offset of 13 um."
    )

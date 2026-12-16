"""Two ports that face each other with a small sideways offset (issue 213).

The chip is the box of the components with no margin. Two straights that
face each other 40 um apart are joined by two bends only from a sideways
offset of 6 cells of the grid on; below that the route has to go around,
which the chip has no room for: the run ends as a net without a route and
names the ports, the distance, the offset and the switch, and with the
switch it routes. At 6 cells the search finds a route of two turns back to
back, with no straight run between them for the endpoint correction: the
kernel's second try joins it to the ports with the straight pieces inside
and between the turns, as the fallback `endpoint.pieces_inside_turns`. Where
those pieces would have to get shorter than they are, the run still ends as
a defect of the router, and its message names the ports and how the ends
lie.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router import cli
from photonic_router.records import fallbacks

pytestmark = pytest.mark.e2e

_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 10})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x={x}, y={offset}))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    return schematic
"""

# the two outputs of a 2x2 MMI, 1.25 um apart, each to a straight that faces
# it 40 um away, 13 um to its side of the MMI's axis
_CIRCUIT_WITH_A_NEIGHBOUR = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 10})
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=55.5, y=13))
    schematic.add_instance("c", straight, Placement(x=55.5, y=-13))
    schematic.add_net(Net(p1="a,o3", p2="b,o1", name="n0"))
    schematic.add_net(Net(p1="a,o4", p2="c,o1", name="n1"))
    return schematic
"""

_SECOND_TRY = (
    "Endpoint correction of net {net!r}: no straight run of the route takes up the offset "
    "between the grid and the port; the second try took it up with the straight pieces "
    "inside and between the turns (fallback endpoint.pieces_inside_turns)."
)


def _route(circuit: Path, *flags: str) -> int:
    arguments = [str(circuit), "--electrical-routing", "false", *flags]
    try:
        cli.run_as_program(lambda: cli.main(arguments))
    except SystemExit as ended:
        return int(ended.code or 0)
    return 0


def _run(tmp_path: Path, offset_um: float, *flags: str, apart_um: int = 40) -> int:
    # a name per case: the cell is named after it
    circuit = tmp_path / f"facing_{apart_um}_{offset_um}".replace(".", "p")
    circuit = circuit.with_suffix(".py")
    text = _CIRCUIT.replace("{x}", str(10 + apart_um)).replace("{offset}", str(offset_um))
    circuit.write_text(text, encoding="utf-8")
    return _route(circuit, *flags)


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


@pytest.mark.parametrize("offset_um", [12, 13])
def test_two_turns_back_to_back_are_joined_to_ports_off_the_grid(
    offset_um: int,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.chdir(tmp_path)

    # 12 um is the case of the issue; both ended as a defect before
    assert _run(tmp_path, offset_um) == 0

    said = capsys.readouterr().out
    assert " ok=yes " in said
    assert "gds connectivity check: passed=yes nets=1 connected=1 " in said
    assert _SECOND_TRY.format(net="n0") in said
    assert fallbacks.taken() == {"endpoint.pieces_inside_turns": 1}


def test_two_nets_from_neighbouring_ports_are_both_joined(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)
    circuit = tmp_path / "facing_with_a_neighbour.py"
    circuit.write_text(_CIRCUIT_WITH_A_NEIGHBOUR, encoding="utf-8")

    # the lower net is two quarter turns whose joint the source end wants
    # 0.375 um shorter and the target end 0.75 um longer
    assert _route(circuit) == 0

    said = capsys.readouterr().out
    assert " ok=yes " in said
    assert "gds connectivity check: passed=yes nets=2 connected=2 " in said
    assert _SECOND_TRY.format(net="n0") in said
    assert _SECOND_TRY.format(net="n1") in said
    assert fallbacks.taken() == {"endpoint.pieces_inside_turns": 2}


def test_a_net_that_the_first_correction_joins_takes_no_second_try(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    assert _run(tmp_path, 20) == 0

    said = capsys.readouterr().out
    assert " ok=yes " in said
    assert "second try" not in said
    assert fallbacks.taken() == {}


def test_a_joint_that_would_have_to_get_shorter_ends_the_run_and_names_the_ports(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    # 25 um apart there is room for two quarter turns back to back only; the
    # ports lie 11.8 um beside each other, the turns move the route by 12 um,
    # and the joint of the turns has no length to give
    assert _run(tmp_path, 11.8, apart_um=25) == cli.EXIT_INTERNAL_DEFECT

    said = capsys.readouterr()
    assert "meander" not in said.err
    assert said.err.splitlines()[-1] == (
        "internal error: RuntimeError: net 'n0' reached realization without a corrected "
        "centerline: Checked grid-to-port endpoint correction skipped for net 'n0' "
        "(a,o2 -> b,o1): no straight piece of the route can take up the offset between "
        "the grid and the port (second try: none of the 4 straight pieces nearest to each "
        "end gives a line that takes it up). The route found on the grid passes 0.75 um "
        "beside a,o2 and 0.95 um beside b,o1; the two ports face each other 25 um apart "
        "with a sideways offset of 11.8 um."
    )
    assert fallbacks.taken() == {}

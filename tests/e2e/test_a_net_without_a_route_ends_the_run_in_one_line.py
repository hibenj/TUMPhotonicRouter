"""A net that finds no route ends the run with one line and an exit code of its own (issue 51).

No traceback, `ok=no`; when the bounding boxes of the net's two instances
overlap, one more line names the overlap.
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
    {instances}
    schematic.add_net(Net(p1="a,o2", p2="b,{port}", name="n0"))
    return schematic
"""

# an unconnected straight across the line between two facing ports 250 um apart
_OBSTACLE = """
    straight = Instance(component="straight", settings={"length": 10})
    wall = Instance(component="straight", settings={"length": 60})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=250, y=0))
    schematic.add_instance("w", wall, Placement(x=125, y=-30, rotation=90))
"""

_OVERLAP = """
    schematic.add_instance("a", Instance(component="mmi1x2"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="mmi1x2"), Placement(x=10, y=0.5, rotation=180))
"""


def _lines_of_the_error(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], instances: str, port: str
) -> list[str]:
    circuit = tmp_path / f"no_route_{port}.py"  # a name per case: the layout cell is named after it
    circuit.write_text(
        _CIRCUIT.replace("{instances}", instances.strip()).replace("{port}", port),
        encoding="utf-8",
    )
    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(lambda: cli.main([str(circuit), "--electrical-routing", "false"]))
    said = capsys.readouterr()
    assert ended.value.code == cli.EXIT_NO_ROUTE_FOUND == 3
    assert "Traceback" not in said.err and "Traceback" not in said.out
    assert " ok=no " in said.out
    return said.err.splitlines()


def test_an_obstacle_across_the_line_ends_the_run_with_one_line(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    (line,) = _lines_of_the_error(tmp_path, capsys, _OBSTACLE, "o1")

    assert line.startswith("error: No route found for n0: a,o2 -> b,o1. ")


def test_two_overlapping_components_are_named(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)

    # a port of this circuit faces the chip edge as well; that is not said beside the overlap
    first, overlap = _lines_of_the_error(tmp_path, capsys, _OVERLAP, "o2")

    assert first.startswith("error: No route found for n0: a,o2 -> b,o2. ")
    assert overlap == "The bounding boxes of a and b overlap by 21.000 x 2.000 um."

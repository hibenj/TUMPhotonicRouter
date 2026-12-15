"""A circuit whose nets cannot be ends the run with one line and exit code 2 (issue 51).

An unknown port, an unknown instance, one port in two nets: no traceback,
and the line names the net and what is wrong. A wrong `--set` ends with 2 too.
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
    schematic.add_instance("b", straight, Placement(x=100, y=0))
    schematic.add_instance("c", straight, Placement(x=100, y=50))
    schematic.add_net(Net(p1="a,o2", p2="{first_end}", name="n0"))
    schematic.add_net(Net(p1="{second_start}", p2="c,o1", name="n1"))
    return schematic
"""


@pytest.mark.parametrize(
    ("case", "first_end", "second_start", "line"),
    [
        (
            "port",
            "b,o9",
            "b,o2",
            "error: Net 'n0': Port 'o9' not found in instance 'b'. Available ports: ['o1', 'o2']",
        ),
        ("instance", "zz,o1", "b,o2", "error: Net 'n0': Instance 'zz' not found in component"),
        (
            "twice",
            "b,o1",
            "a,o2",
            "error: Port 'a,o2' is an end of two nets, 'n0' and 'n1'; a port takes one waveguide",
        ),
    ],
)
def test_a_net_that_cannot_be_ends_the_run_with_one_line(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    case: str,
    first_end: str,
    second_start: str,
    line: str,
) -> None:
    monkeypatch.chdir(tmp_path)
    circuit = tmp_path / f"wrong_{case}.py"  # a name per case: the layout cell is named after it
    circuit.write_text(
        _CIRCUIT.replace("{first_end}", first_end).replace("{second_start}", second_start),
        encoding="utf-8",
    )

    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(lambda: cli.main([str(circuit), "--electrical-routing", "false"]))

    said = capsys.readouterr()
    assert ended.value.code == 2
    assert "Traceback" not in said.err and "Traceback" not in said.out
    assert said.err.splitlines() == [line]


def test_an_unknown_setting_ends_the_run_as_a_wrong_flag_does(
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(SystemExit) as ended:
        cli.run_as_program(lambda: cli.main(["benes_4x4_flat", "--set", "router.nosuch=1"]))

    assert ended.value.code == 2
    (line,) = capsys.readouterr().err.splitlines()
    assert line.startswith("error: --set: no setting is named 'router.nosuch'")

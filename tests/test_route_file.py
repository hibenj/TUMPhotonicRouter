"""The call from Python: `photonic_router.route_file` (user guide, section 7.3)."""

from __future__ import annotations

from pathlib import Path

import photonic_router
import pytest
from photonic_router.run_result import RunEnd, end_of_error

_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=120, y=60))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    return schematic
"""


@pytest.mark.e2e
def test_a_circuit_file_is_routed_from_python(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)

    layout = photonic_router.route_file("mine.py")

    assert layout.name == "routed_mine"
    assert Path("build/routed_mine.gds").stat().st_size > 0


def test_a_file_that_is_not_there_is_a_circuit_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    with pytest.raises(photonic_router.CircuitError, match=r"mine\.py"):
        photonic_router.route_file("mine.py")


@pytest.mark.parametrize(
    ("placement", "says"),
    [
        ('x="a,o2", y=60', "instance 'b': x and y of a placement are read as numbers in um"),
        ('x=120, y=60, port="o1"', "instance 'b': port='o1' of a placement is not read"),
        ("x=120, y=60, dx=3", "instance 'b': a shift of a placement (dx=3.0, dy=0) is not read"),
        ("x=120, y=60, ymin=5", "instance 'b': ymin=5.0 of a placement is not read"),
    ],
)
def test_a_circuit_whose_placement_is_not_read_is_a_wrong_input_and_writes_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, placement: str, says: str
) -> None:
    """Issue 283: a run ended as a defect (TypeError, ValueError), or placed the instance
    without the shift or the edge and routed that."""
    monkeypatch.chdir(tmp_path)
    Path("held.py").write_text(
        _CIRCUIT.replace("Placement(x=120, y=60)", f"Placement({placement})")
    )

    with pytest.raises(photonic_router.CircuitError) as refused:
        photonic_router.route_file("held.py")

    assert str(refused.value).startswith(says)
    assert end_of_error(refused.value) is RunEnd.WRONG_INPUT
    assert not Path("build").exists()


def test_a_circuit_with_an_instance_without_a_placement_is_a_wrong_input(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Review of 285: it was a ValueError of the same function, a defect by its exit code."""
    monkeypatch.chdir(tmp_path)
    placed = '    schematic.add_instance("b", straight, Placement(x=120, y=60))'
    assert placed in _CIRCUIT
    Path("held.py").write_text(
        _CIRCUIT.replace(placed, placed + '\n    del schematic.placements["b"]')
    )

    with pytest.raises(photonic_router.CircuitError) as refused:
        photonic_router.route_file("held.py")

    assert str(refused.value) == "instance 'b': the circuit gives it no placement"
    assert end_of_error(refused.value) is RunEnd.WRONG_INPUT
    assert not Path("build").exists()

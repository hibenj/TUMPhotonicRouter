"""The call from Python: `photonic_router.route_file` (user guide, section 7.3)."""

from __future__ import annotations

from pathlib import Path

import photonic_router
import pytest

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


def test_a_toml_beside_the_file_that_is_not_applied_is_named(tmp_path, monkeypatch):
    (tmp_path / "mine.py").write_text("def build_schematic():\n    raise ZeroDivisionError\n")
    (tmp_path / "mine.toml").write_text('[flags]\ncrossing-mode = "tiles"\n')
    monkeypatch.chdir(tmp_path)

    with (
        pytest.warns(UserWarning, match="the command line would apply flags: crossing-mode"),
        pytest.raises(ZeroDivisionError),
    ):
        photonic_router.route_file("mine.py")

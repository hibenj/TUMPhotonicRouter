"""The reader of a circuit: what it finds without building, and what it builds."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from gdsfactory.schematic import Schematic
from photonic_router.benchmark_metadata import load_benchmark_metadata
from photonic_router.circuits import find_circuit, read_circuit


@pytest.fixture
def benchmarks_package(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """An empty `benchmarks` package of this test's own, first on the import path."""
    package = tmp_path / "benchmarks"
    package.mkdir()
    (package / "__init__.py").write_text("", encoding="utf-8")
    monkeypatch.syspath_prepend(str(tmp_path))
    for name in [name for name in sys.modules if name.split(".")[0] == "benchmarks"]:
        monkeypatch.delitem(sys.modules, name)
    return package


def test_finding_a_circuit_reads_its_defaults_as_the_file_holds_them(
    benchmarks_package: Path,
) -> None:
    (benchmarks_package / "c.toml").write_text(
        '[flags]\nzeta = 1\nalpha = "x"\non = true\n\n[config]\nrouter.search.weight = 0.5\n',
        encoding="utf-8",
    )

    source = find_circuit("c")

    assert list(source.flags.items()) == [("zeta", "1"), ("alpha", "x"), ("on", "true")]
    assert source.settings == {"router.search.weight": "0.5"}


def test_finding_a_circuit_builds_nothing(benchmarks_package: Path) -> None:
    (benchmarks_package / "c.py").write_text("raise RuntimeError('built')\n", encoding="utf-8")
    (benchmarks_package / "c.toml").write_text("[flags]\na = 1\n", encoding="utf-8")

    source = find_circuit("c")

    assert dict(source.flags) == {"a": "1"}
    with pytest.raises(RuntimeError, match="built"):
        source.read()


@pytest.mark.parametrize("name", ["no_such_circuit", "../pyproject", ""])
def test_a_name_without_a_file_of_defaults_has_none(name: str) -> None:
    source = find_circuit(name)

    assert (dict(source.flags), dict(source.settings)) == ({}, {})


def test_a_circuit_carries_its_schematic_and_the_tables_the_router_reads() -> None:
    circuit = read_circuit("heater_s_mod")

    tables = load_benchmark_metadata("heater_s_mod", schematic=circuit.schematic)
    assert circuit.name == "heater_s_mod"
    assert isinstance(circuit.schematic, Schematic)
    assert circuit.metadata.node_types == tables["node_types"]
    assert circuit.metadata.internal_delays_um == tables["internal_delays_um"]
    assert circuit.metadata.input_ports_by_component == tables["input_ports_by_component"]
    assert circuit.metadata.node_types and circuit.metadata.internal_delays_um

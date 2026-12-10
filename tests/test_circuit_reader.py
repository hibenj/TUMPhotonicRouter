"""The reader of a circuit: what it finds without building, and what it builds."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from gdsfactory.schematic import Schematic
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


def test_a_circuit_carries_its_schematic_and_its_tables_as_declared() -> None:
    import benchmarks.heater_s_mod as module

    circuit = read_circuit("heater_s_mod")

    assert circuit.name == "heater_s_mod"
    assert isinstance(circuit.schematic, Schematic)
    assert circuit.tables.node_types == module.NODE_TYPES
    assert circuit.tables.internal_delays_um == module.INTERNAL_DELAYS_UM
    assert circuit.tables.node_types and circuit.tables.internal_delays_um


def test_the_routing_stage_resolves_the_delays_against_the_schematic_it_routes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The schematic that is routed may hold instances the circuit did not
    declare (the crossing tiles): each gets an internal delay there."""
    from types import SimpleNamespace

    from photonic_router import flow_optical
    from photonic_router.benchmark_metadata import DeclaredTables

    from tests.fixtures.path_length import schematic_from_links

    routed = schematic_from_links(["a", "b", "tile"], {"n0": {"a,o1": "tile,i0"}})
    seen: dict[str, object] = {}

    class _Stop(Exception):
        pass

    def capture(_layout: object, _schematic: object, _session: object, **kwargs: object) -> None:
        seen.update(kwargs)
        raise _Stop

    monkeypatch.setattr(flow_optical, "route_match_and_realize", capture)
    monkeypatch.setattr(flow_optical, "report_partial_debug_artifacts", lambda *_, **__: None)

    with pytest.raises(_Stop):
        flow_optical.run_photonic_routing_stage(
            benchmark_name="x",
            schematic=routed,
            tables=DeclaredTables(node_types={"a": "input"}, internal_delays_um={"a": 5, "b": "x"}),
            unrouted_layout=object(),  # type: ignore[arg-type]
            total_steps=3,
            config=SimpleNamespace(session=None, matching=None, debug_svgs_enabled=False),  # type: ignore[arg-type]
        )

    metadata = seen["metadata"]
    assert metadata.internal_delays_um == {"a": 5.0, "b": 0.0, "tile": 0.0}  # type: ignore[attr-defined]
    assert metadata.node_types == {"a": "input"}  # type: ignore[attr-defined]

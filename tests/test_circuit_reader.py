"""The reader of a circuit: what it finds without building, and what it builds."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from gdsfactory.schematic import Schematic
from photonic_router.circuits import CircuitError, find_circuit, read_circuit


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
            config=SimpleNamespace(  # type: ignore[arg-type]
                session=None,
                matching=None,
                debug_svgs_enabled=False,
                open_debug_svgs=False,
                output_directory=Path("build"),
            ),
        )

    metadata = seen["metadata"]
    assert metadata.internal_delays_um == {"a": 5.0, "b": 0.0, "tile": 0.0}  # type: ignore[attr-defined]
    assert metadata.node_types == {"a": "input"}  # type: ignore[attr-defined]


@pytest.mark.parametrize(
    ("written", "meant"),
    [
        ("NODE_TYPE", "NODE_TYPES"),
        ("INTERNAL_DELAYS", "INTERNAL_DELAYS_UM"),
        ("INPUT_PORTS_BY_COMPONENTS", "INPUT_PORTS_BY_COMPONENT"),
    ],
)
def test_a_table_under_a_misspelt_name_is_refused_with_the_name_meant(
    benchmarks_package: Path, written: str, meant: str
) -> None:
    (benchmarks_package / "c.py").write_text(
        f"{written} = {{}}\ndef build_schematic():\n    raise AssertionError('not reached')\n",
        encoding="utf-8",
    )

    with pytest.raises(
        CircuitError, match=rf"c\.py: '{written}' is not the name of a table, '{meant}' is"
    ):
        read_circuit("c")


def test_a_name_close_to_a_constant_that_only_tests_read_is_no_misspelt_table(
    benchmarks_package: Path,
) -> None:
    # `NODE_DEPTHS` is a constant of the Benes modules and no table of the router
    (benchmarks_package / "c.py").write_text(
        "from gdsfactory.schematic import Schematic\n"
        "NODE_DEPTH = {}\n"
        "def build_schematic():\n    return Schematic()\n",
        encoding="utf-8",
    )

    assert read_circuit("c").tables.node_types == {}


def test_other_constants_of_a_module_are_no_misspelt_tables(benchmarks_package: Path) -> None:
    from types import ModuleType

    from photonic_router.benchmark_metadata import misspelt_table_names

    module = ModuleType("m")
    for name in ("N_MODES", "NETWORK_SIZE", "NET_SPECS", "NODE_RANKS", "EDGE_RANKS", "NODE_DEPTHS"):
        setattr(module, name, 1)

    assert misspelt_table_names(module) == {}


def test_no_benchmark_of_the_repository_has_a_misspelt_table() -> None:
    import importlib

    from photonic_router.benchmark_metadata import misspelt_table_names

    names = sorted(
        path.stem
        for path in (Path(__file__).resolve().parents[1] / "benchmarks").glob("*.py")
        if path.stem != "__init__"
    )

    assert len(names) > 40
    for name in names:
        assert misspelt_table_names(importlib.import_module(f"benchmarks.{name}")) == {}, name


_CIRCUIT_FILE = """
from gdsfactory.schematic import Schematic

NODE_TYPES = {"a": "input"}


def build_schematic():
    return Schematic()
"""


def test_a_python_file_is_a_circuit_by_its_path(tmp_path: Path) -> None:
    file = tmp_path / "my_circuit.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")
    file.with_suffix(".toml").write_text("[flags]\ncrossings = true\n", encoding="utf-8")

    source = find_circuit(str(file))
    circuit = source.read()

    assert (source.name, source.file) == ("my_circuit", file.resolve())
    assert dict(source.flags) == {"crossings": "true"}
    assert circuit.name == "my_circuit"
    assert isinstance(circuit.schematic, Schematic)
    assert circuit.tables.node_types == {"a": "input"}


def test_a_python_file_without_defaults_beside_it_has_none(tmp_path: Path) -> None:
    file = tmp_path / "bare.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")

    source = find_circuit(str(file))

    assert (dict(source.flags), dict(source.settings)) == ({}, {})


def test_a_path_to_a_file_that_is_not_there_is_refused_when_it_is_named(tmp_path: Path) -> None:
    with pytest.raises(CircuitError, match=r"circuit file '.*gone\.py' not found"):
        find_circuit(str(tmp_path / "gone.py"))


def test_a_python_file_gets_the_same_errors_as_a_module(tmp_path: Path) -> None:
    empty = tmp_path / "empty.py"
    empty.write_text("X = 1\n", encoding="utf-8")
    misspelt = tmp_path / "misspelt.py"
    misspelt.write_text("NODE_TYPE = {}\n", encoding="utf-8")

    with pytest.raises(CircuitError, match=r"empty\.py: a circuit must have a 'build_schematic"):
        read_circuit(str(empty))
    with pytest.raises(CircuitError, match=r"misspelt\.py: 'NODE_TYPE' is not the name of a table"):
        read_circuit(str(misspelt))


def test_the_command_line_names_a_file_by_its_stem_and_keeps_its_path(tmp_path: Path) -> None:
    from photonic_router.run_arguments import loading_options

    file = tmp_path / "my_circuit.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")

    by_path = loading_options(str(file))
    by_name = loading_options("heater_s_mod")

    assert (by_path.benchmark_name, by_path.circuit_file) == ("my_circuit", file.resolve())
    assert by_path.source == str(file.resolve())
    assert (by_name.benchmark_name, by_name.circuit_file, by_name.source) == (
        "heater_s_mod",
        None,
        "heater_s_mod",
    )


def test_a_circuit_whose_toml_is_not_toml_is_refused_with_the_file_and_the_place(
    tmp_path: Path,
) -> None:
    file = tmp_path / "bare.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")
    file.with_suffix(".toml").write_text("[flags\ncrossings = false\n", encoding="utf-8")

    with pytest.raises(CircuitError, match=r"bare\.toml: not valid TOML: .*line 1"):
        find_circuit(str(file))


def test_build_schematic_that_returns_something_else_is_refused_with_what_it_returned(
    tmp_path: Path,
) -> None:
    file = tmp_path / "wrong.py"
    file.write_text("def build_schematic():\n    return {}\n", encoding="utf-8")

    with pytest.raises(
        CircuitError, match=r"wrong\.py: build_schematic\(\) must return .* it returned dict"
    ):
        read_circuit(str(file))


@pytest.mark.parametrize(
    "source,message",
    (
        ("gone.py", "error: circuit file 'gone.py' not found\n"),
        (
            "no_such_circuit",
            (
                "error: circuit 'no_such_circuit' not found: there is no "
                "benchmarks/no_such_circuit.py; a circuit is the name of a file under "
                "benchmarks/, the path of a file ending in .py or .gds, or the path of a "
                "placement file ending in .toml\n"
            ),
        ),
    ),
)
def test_the_program_shows_an_unreadable_circuit_as_one_line_and_ends_with_code_2(
    source: str, message: str, tmp_path: Path, monkeypatch, capsys
) -> None:
    """Design note 0009, section 8: `error: <message>` and exit code 2, no traceback.

    `cli.main` itself raises the `CircuitError`, for a caller from Python.
    """
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)

    with pytest.raises(SystemExit) as stop:
        cli.run_as_program(lambda: cli.main([source]))

    assert stop.value.code == 2
    assert capsys.readouterr().err == message
    with pytest.raises(CircuitError):
        cli.main([source])


def test_an_error_inside_the_code_of_a_circuit_keeps_its_own_kind(tmp_path: Path) -> None:
    file = tmp_path / "faulty.py"
    file.write_text("def build_schematic():\n    return 1 / 0\n", encoding="utf-8")

    with pytest.raises(ZeroDivisionError):
        read_circuit(str(file))


def test_a_file_that_is_gone_when_the_circuit_is_built_is_refused(tmp_path: Path) -> None:
    file = tmp_path / "bare.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")
    source = find_circuit(str(file))
    file.unlink()

    with pytest.raises(CircuitError, match=r"circuit file '.*bare\.py' not found"):
        source.read()


@pytest.mark.parametrize(
    "text,message",
    (
        ("flags = 3\n", r"bare\.toml: 'flags' must be a table \(\[flags\]\), it is int"),
        ("config = 'x'\n", r"bare\.toml: 'config' must be a table \(\[config\]\), it is str"),
    ),
)
def test_a_toml_whose_flags_or_config_is_no_table_is_refused(
    text: str, message: str, tmp_path: Path
) -> None:
    file = tmp_path / "bare.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")
    file.with_suffix(".toml").write_text(text, encoding="utf-8")

    with pytest.raises(CircuitError, match=message):
        find_circuit(str(file))


def test_a_toml_that_is_not_text_is_refused_as_not_valid_toml(tmp_path: Path) -> None:
    file = tmp_path / "bare.py"
    file.write_text(_CIRCUIT_FILE, encoding="utf-8")
    file.with_suffix(".toml").write_bytes(b'[flags]\nname = "\xff\xfe"\n')

    with pytest.raises(CircuitError, match=r"bare\.toml: not valid TOML"):
        find_circuit(str(file))


def test_a_name_that_is_no_module_name_is_not_given_a_path_that_cannot_be() -> None:
    with pytest.raises(CircuitError, match=r"circuit 'chip-v2' not found: it is no name of"):
        read_circuit("chip-v2")

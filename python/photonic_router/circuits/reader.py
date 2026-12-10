"""One reader for a circuit (design note 0008).

A circuit is named on the command line and is a Python module
`benchmarks/<name>.py` with a function `build_schematic()`, tables for the
path-length analysis as module attributes, and a file `<name>.toml` beside
it with the flags and settings it routes with.

The run needs the two halves at different times. The flags and settings
are the defaults of the command line, so they are read before it is
parsed: `find_circuit` resolves the name and reads the `.toml` without
building anything. The schematic and the tables are built when the flow
asks: `CircuitSource.read`.
"""

from __future__ import annotations

import importlib
import importlib.util
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import ModuleType

import tomllib
from gdsfactory.schematic import Schematic

from photonic_router.benchmark_metadata import DeclaredTables, declared_tables

_NAME = re.compile(r"[A-Za-z0-9_]+(\.[A-Za-z0-9_]+)*")


@dataclass(frozen=True)
class Circuit:
    """One circuit as the flow routes it."""

    name: str
    schematic: Schematic
    #: what the circuit declares beyond its netlist, for the path-length
    #: analysis, as it is written. The stage that routes resolves the
    #: internal delays against the schematic it routes, which may hold
    #: more instances than this one (the crossing tiles).
    tables: DeclaredTables = field(default_factory=DeclaredTables)


@dataclass(frozen=True)
class CircuitSource:
    """A circuit that was found and not yet built, with the defaults of its run."""

    name: str
    #: the `[flags]` table of the circuit's `.toml`, in file order: flag name
    #: without `--` to its value as the command line spells it. Empty
    #: without a file.
    flags: Mapping[str, str] = field(default_factory=dict)
    #: the `[config]` table of the `.toml`: path of a setting
    #: (`<group>.<field>`) to its value as text. Empty without a file.
    settings: Mapping[str, str] = field(default_factory=dict)

    def read(self) -> Circuit:
        """Build the circuit: its schematic and its tables.

        Raises:
            ModuleNotFoundError: there is no module `benchmarks.<name>`.
            AttributeError: the module has no `build_schematic()`.
            TypeError: `build_schematic()` returned something else than a `Schematic`.
            ValueError: the module defines a name that is almost the name of
                a table (`benchmark_metadata.misspelt_table_names`).
        """
        module = _module(self.name)
        tables = declared_tables(module)  # first: a wrong name is found without building
        return Circuit(name=self.name, schematic=_build_schematic(self.name, module), tables=tables)


def find_circuit(name: str) -> CircuitSource:
    """Resolve `name` and read the defaults of its run; build nothing.

    A name without a `.toml`, and a name that is no module name, has no
    defaults. That the module exists is checked by `CircuitSource.read`.
    """
    path = _defaults_path(name)
    if path is None:
        return CircuitSource(name=name)
    with path.open("rb") as handle:
        data = tomllib.load(handle)
    return CircuitSource(
        name=name,
        flags={key: _as_text(value) for key, value in data.get("flags", {}).items()},
        settings=_settings_by_path(data.get("config", {})),
    )


def read_circuit(name: str) -> Circuit:
    """Find the circuit `name` and build it."""
    return find_circuit(name).read()


def _defaults_path(name: str) -> Path | None:
    """`benchmarks/<name>.toml` (a dotted name such as `private.x` is a
    sub-directory), or None when the circuit has no such file."""
    if not _NAME.fullmatch(name):
        return None
    try:
        spec = importlib.util.find_spec("benchmarks")
    except (ImportError, ValueError):
        return None
    if spec is None or not spec.submodule_search_locations:
        return None
    for location in spec.submodule_search_locations:
        path = Path(location).joinpath(*name.split(".")).with_suffix(".toml")
        if path.is_file():
            return path
    return None


def _module(name: str) -> ModuleType:
    module_name = f"benchmarks.{name}"
    try:
        return importlib.import_module(module_name)
    except ModuleNotFoundError as e:
        # Only the benchmark itself missing reads as "not found"; a module the
        # benchmark imports and that is missing is that module's error.
        if e.name is None or not module_name.startswith(e.name):
            raise
        raise ModuleNotFoundError(f"Benchmark '{name}' not found in benchmarks/ directory") from e


def _build_schematic(name: str, module: ModuleType) -> Schematic:
    build_schematic = getattr(module, "build_schematic", None)
    if build_schematic is None:
        raise AttributeError(f"Benchmark '{name}' must have a 'build_schematic()' function")
    schematic = build_schematic()
    if not isinstance(schematic, Schematic):
        raise TypeError(f"Expected Schematic from {name}.build_schematic(), got {type(schematic)}")
    return schematic


def _as_text(value: object) -> str:
    """A TOML value as the command line and `--set` spell it."""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        return repr(value)
    return str(value)


def _settings_by_path(table: object, prefix: str = "") -> dict[str, str]:
    """A `[config]` table as path -> text; TOML reads a dotted key as nested tables."""
    settings: dict[str, str] = {}
    if not isinstance(table, dict):
        return settings
    for key, value in table.items():
        if isinstance(value, dict):
            settings |= _settings_by_path(value, f"{prefix}{key}.")
        else:
            settings[f"{prefix}{key}"] = _as_text(value)
    return settings

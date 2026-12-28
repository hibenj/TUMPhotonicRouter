"""One reader for a circuit (design note 0008).

A circuit is Python with gdsfactory or a GDS (decision 0009). In Python
it is a file with a function `build_schematic()` and tables for the
path-length analysis as module attributes; the command line gives it as
a name, which stands for `benchmarks/<name>.py`, or as the path of a
Python file anywhere. A GDS is given by its path, and its nets are in a
SPICE netlist of the same name ending in `.cir` beside it (decision
0010, `gds_source`). Either has a file of the same name ending in
`.toml` beside it with the flags and settings it routes with. For a GDS
that file also holds what the user says of its tables, as `[kinds]` and
`[instances]` (`declarations`); the rest of them is derived from the
file (`derived_tables`).

A third source is a placement file (decision 0026, `placement_file`): a
`.toml` given by its path that names a circuit and holds places for some
of its instances. It is that circuit with those places, under the name
of the file; its flags and settings are those of the circuit it names.
The circuit it names is Python: a GDS whose instances are moved is not
built (issue 42).

The run needs the two halves at different times. The flags and settings
are the defaults of the command line, so they are read before it is
parsed: `find_circuit` resolves the name and reads the `.toml` without
building anything. The schematic and the tables are built when the flow
asks: `CircuitSource.read`.
"""

from __future__ import annotations

import dataclasses
import importlib
import importlib.util
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import ModuleType

import tomllib
from gdsfactory.schematic import Schematic

from photonic_router.benchmark_metadata import TABLE_NAMES, DeclaredTables, declared_tables
from photonic_router.circuit_error import CircuitError
from photonic_router.circuits.declarations import (
    INSTANCES,
    KINDS,
    NETS,
    Declarations,
    declarations_of_toml,
)
from photonic_router.circuits.gds_source import GdsDescription, circuit_of_gds
from photonic_router.circuits.placement_file import (
    CIRCUIT,
    Place,
    apply_places,
    check_the_name,
    is_placement_file,
    line_of_the_circuit,
    read_placement_file,
)

#: the ending of a circuit given as a GDS, and of the netlist beside it (decision 0010)
_GDS = ".gds"
_NETLIST = ".cir"
#: the ending of the file beside a circuit with what it routes with
_DEFAULTS = ".toml"


def is_gds_circuit(file: Path | str | None) -> bool:
    """Whether a circuit given as `file` is a GDS with a netlist beside it (decision 0010).

    The one place that decides it: by the ending of the file. A circuit
    named without a file, and a Python module, is none.
    """
    return file is not None and Path(file).suffix == _GDS


#: the tables of a circuit's `.toml` that hold the defaults of its run
_FLAGS = "flags"
_CONFIG = "config"
_RUN_TABLES = (_FLAGS, _CONFIG)

_NAME = re.compile(r"[A-Za-z0-9_]+(\.[A-Za-z0-9_]+)*")


@dataclass(frozen=True)
class Circuit:
    """One circuit as the flow routes it."""

    name: str
    schematic: Schematic
    #: the tables of the path-length analysis: what a Python circuit
    #: declares, as it is written; for a GDS what its `.toml` declares and,
    #: where that says nothing, what the file gives (`derived_tables`).
    #: The stage that routes resolves the
    #: internal delays against the schematic it routes, which may hold
    #: more instances than this one (the crossing tiles).
    tables: DeclaredTables = field(default_factory=DeclaredTables)
    #: what the tables of a GDS circuit lack because neither its `.toml`
    #: nor the file says it: per thing, the lines of the `.toml` that would
    #: (`derived_tables`). Empty for a Python circuit.
    missing_for_matching: tuple[str, ...] = ()
    #: what the reader saw that the user should know and that ends no run
    warnings: tuple[str, ...] = ()
    #: the `.toml` of the circuit, where what is missing is written
    toml_file: Path | None = None
    #: what the reader of a GDS saw, for the reports (`description.py`); None for a Python circuit
    description: GdsDescription | None = None


@dataclass(frozen=True)
class CircuitSource:
    """A circuit that was found and not yet built, with the defaults of its run."""

    name: str
    #: the Python file, the GDS or the placement file the circuit is in,
    #: when it was given by its path; None for a name, which is the module
    #: `benchmarks.<name>`
    file: Path | None = None
    #: the `[flags]` table of the circuit's `.toml`, in file order: flag name
    #: without `--` to its value as the command line spells it. Empty
    #: without a file.
    flags: Mapping[str, str] = field(default_factory=dict)
    #: the `[config]` table of the `.toml`: path of a setting
    #: (`<group>.<field>`) to its value as text. Empty without a file.
    settings: Mapping[str, str] = field(default_factory=dict)
    #: the tables `[kinds]`, `[instances]` and `[nets]` of the `.toml` of a
    #: GDS: what the file does not say about its components and the order
    #: of its nets (`declarations.py`)
    declarations: Declarations = field(default_factory=Declarations)
    #: for a placement file: the circuit it names, whose flags and settings
    #: are the ones above; None for every other source
    placed: CircuitSource | None = None
    #: for a placement file: instance name to its place (x, y) in micrometres
    places: Mapping[str, Place] = field(default_factory=dict)

    @property
    def netlist_file(self) -> Path | None:
        """The netlist a GDS circuit is read with; None for a Python circuit."""
        if self.file is None or not is_gds_circuit(self.file):
            return None
        return self.file.with_suffix(_NETLIST)

    def read(self) -> Circuit:
        """Build the circuit: its schematic and its tables.

        Raises:
            CircuitError: there is no module `benchmarks.<name>`; the file
                the circuit was given by is gone; the module has no
                `build_schematic()`, or it returned something else than a
                `Schematic`; the module defines a name that is almost the
                name of a table (`benchmark_metadata.misspelt_table_names`); a
                GDS has no netlist beside it, or the two cannot be read as a
                circuit, or its `.toml` names something the GDS does not
                have (`gds_source.circuit_of_gds`); a placement file names
                an instance its circuit does not have, or its circuit
                cannot be read, which is said with the line that names it.
        """
        if self.placed is not None and self.file is not None:
            try:
                circuit = self.placed.read()
            except CircuitError as unreadable:
                raise CircuitError(
                    f"{line_of_the_circuit(self.file)}: {unreadable}"
                ) from unreadable
            # a copy: a module may hand out one schematic to every caller
            schematic = circuit.schematic.model_copy(deep=True)
            apply_places(schematic, self.places, self.file)
            return dataclasses.replace(circuit, name=self.name, schematic=schematic)
        if self.file is not None and is_gds_circuit(self.file):
            if not self.file.is_file():
                raise CircuitError(f"circuit file '{self.file}' not found")
            netlist = self.file.with_suffix(_NETLIST)
            if not netlist.is_file():
                raise CircuitError(
                    f"the nets of '{self.file}' are read from a SPICE netlist beside it, "
                    f"'{netlist.name}', which is not there (--describe-circuit true prints "
                    "one to fill in)"
                )
            read = circuit_of_gds(self.file, netlist, self.declarations)
            return Circuit(
                name=self.name,
                schematic=read.schematic,
                tables=read.derived.tables,
                missing_for_matching=read.derived.missing,
                warnings=read.warnings,
                toml_file=self.file.with_suffix(_DEFAULTS),
                description=read.description,
            )
        module = _module(self.name) if self.file is None else _module_of_file(self.file)
        tables = declared_tables(module)  # first: a wrong name is found without building
        return Circuit(name=self.name, schematic=_build_schematic(self.name, module), tables=tables)


def find_circuit(source: str) -> CircuitSource:
    """Resolve what the command line names and read the defaults of its run; build nothing.

    `source` ending in `.py` or `.gds` is the path of a Python file or of
    a GDS; its name is the file's name without the ending, and its
    defaults are in the `.toml` of the same name beside it. `source`
    ending in `.toml` is the path of a placement file; its name is the
    file's name, and its defaults are those of the circuit it names.
    Anything else is a name under
    `benchmarks/`. A circuit without a `.toml`, and a name that is no
    module name, has no defaults. That the module of a name exists is
    checked by `CircuitSource.read`.

    Raises:
        CircuitError: `source` is a path and there is no such file; the
            `.toml` of the circuit is not valid TOML, holds a table that
            is not known, or an entry of `[kinds]`, `[instances]` or
            `[nets]` that is not of the shape `declarations.py` describes; a placement
            file is not of the form `placement_file.py` describes, has
            the name of its circuit or of a circuit beside it, or names
            a GDS or another placement file.
    """
    if "\0" in source:
        raise CircuitError(
            f"circuit {source!r} not found: no name and no path holds a null character"
        )
    if is_placement_file(source):
        return _circuit_of_a_placement_file(source)
    file: Path | None = None
    if source.endswith((".py", _GDS)):
        file = Path(source).resolve()
        if not file.is_file():
            raise CircuitError(f"circuit file '{source}' not found")
        name = file.stem
        defaults = file.with_suffix(_DEFAULTS)
        path = defaults if defaults.is_file() else None
    else:
        name = source
        path = _defaults_path(name)
    if path is None:
        return CircuitSource(name=name, file=file)
    of_a_gds = is_gds_circuit(file)
    try:
        with path.open("rb") as handle:
            data = tomllib.load(handle)
    except (tomllib.TOMLDecodeError, UnicodeDecodeError) as error:
        raise CircuitError(f"{path}: not valid TOML: {error}") from error
    except OSError as error:
        raise CircuitError(f"{path}: cannot be read: {error.strerror}") from error
    for table in _RUN_TABLES:
        if not isinstance(data.get(table, {}), dict):
            raise CircuitError(
                f"{path}: '{table}' must be a table ([{table}]), it is {type(data[table]).__name__}"
            )
    _check_the_table_names(path, data, of_a_gds=of_a_gds)
    return CircuitSource(
        name=name,
        file=file,
        flags={key: _as_text(value) for key, value in data.get(_FLAGS, {}).items()},
        settings=_settings_by_path(data.get(_CONFIG, {})),
        declarations=(
            declarations_of_toml(path, data.get(KINDS, {}), data.get(INSTANCES, {}), data.get(NETS))
            if of_a_gds
            else Declarations()
        ),
    )


def _circuit_of_a_placement_file(source: str) -> CircuitSource:
    """The placement file `source` as a circuit: the one it names, with its places."""
    file = Path(source).resolve()
    if not file.is_file():
        raise CircuitError(f"circuit file '{source}' not found")
    check_the_name(file)
    placement = read_placement_file(file)
    named = placement.circuit
    where = line_of_the_circuit(file)
    if is_placement_file(named):
        raise CircuitError(
            f"{where}: '{CIRCUIT}' names a placement file, '{named}'; it must name the "
            "circuit itself, a name under benchmarks/ or the path of a Python file"
        )
    if is_gds_circuit(named):
        raise CircuitError(
            f"{where}: '{CIRCUIT}' names a GDS, '{named}'; a placement file moves the "
            "instances of a Python circuit only. Moving those of a GDS is not built "
            "(issue 42)"
        )
    if named.endswith(".py") and not Path(named).is_absolute():
        named = str(file.parent / named)
    try:
        of = find_circuit(named)
    except CircuitError as unreadable:
        raise CircuitError(f"{where}: {unreadable}") from unreadable
    check_the_name(file, of.name)
    return CircuitSource(
        name=file.stem,
        file=file,
        flags=of.flags,
        settings=of.settings,
        placed=of,
        places=placement.places,
    )


def _check_the_table_names(path: Path, tables: Iterable[str], *, of_a_gds: bool) -> None:
    """Every name at the top of a circuit's `.toml` is a table that is read for this circuit."""
    known = (*_RUN_TABLES, KINDS, INSTANCES, NETS) if of_a_gds else _RUN_TABLES
    for table in tables:
        if table in known:
            continue
        if table in (KINDS, INSTANCES, NETS):
            raise CircuitError(
                f"{path}: [{table}] is read for a circuit given as a GDS; a Python circuit "
                f"declares its tables in its module ({', '.join(TABLE_NAMES)})"
            )
        raise CircuitError(
            f"{path}: '{table}' is not known; the file holds the tables "
            f"{', '.join(f'[{name}]' for name in known)} and nothing else"
        )


def read_circuit(source: str) -> Circuit:
    """Find the circuit `source` names (`find_circuit`) and build it."""
    return find_circuit(source).read()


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
        if e.name is None or e.name not in _packages_and_module(module_name):
            raise
        expected = (
            f"there is no benchmarks/{name.replace('.', '/')}.py"
            if _NAME.fullmatch(name) and not name.lower().endswith((".py", ".gds"))
            else "it is no name of a module"
        )
        raise CircuitError(
            f"circuit '{name}' not found: {expected}; a circuit is the name of a file "
            "under benchmarks/, the path of a file ending in .py or .gds, or the path of "
            "a placement file ending in .toml"
        ) from e


def _packages_and_module(module_name: str) -> set[str]:
    """`a.b.c` as `{a, a.b, a.b.c}`: the modules whose absence means `a.b.c` is not there."""
    parts = module_name.split(".")
    return {".".join(parts[: count + 1]) for count in range(len(parts))}


def _module_of_file(file: Path) -> ModuleType:
    """Run the Python file `file` as a module of its own; what it imports must be importable."""
    if not file.is_file():
        raise CircuitError(f"circuit file '{file}' not found")
    spec = importlib.util.spec_from_file_location(f"photonic_router_circuit_{file.stem}", file)
    if spec is None or spec.loader is None:
        raise CircuitError(f"circuit file '{file}' cannot be loaded as Python")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _where(name: str, module: ModuleType) -> str:
    """The file of the circuit's module, or its name when the module has no file."""
    return getattr(module, "__file__", None) or f"circuit '{name}'"


def _build_schematic(name: str, module: ModuleType) -> Schematic:
    build_schematic = getattr(module, "build_schematic", None)
    if build_schematic is None:
        raise CircuitError(
            f"{_where(name, module)}: a circuit must have a 'build_schematic()' function"
        )
    schematic = build_schematic()
    if not isinstance(schematic, Schematic):
        raise CircuitError(
            f"{_where(name, module)}: build_schematic() must return a gdsfactory Schematic, "
            f"it returned {type(schematic).__name__}"
        )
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

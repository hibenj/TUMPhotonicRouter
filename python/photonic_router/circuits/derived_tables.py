"""The tables of the path-length analysis for a circuit read from a GDS, derived.

A Python circuit declares three tables in its module. A GDS has none,
and what it holds is enough for most of them (design note 0009, section
5). For every instance that a net touches the reader works out, in this
order and taking the first that says something:

- the **input ports** of its kind: the `.toml`, else the built-in table
  (`port_roles`);
- whether it is an **input or an output of the circuit**: the `.toml`,
  else, for an end of the circuit (a kind without input ports, a
  coupler), what its net meets at the other end: an instance the
  `.toml` calls an input, so the end is an output, or an output or a
  sink, so it is an input; else the side of the port there: the net
  arrives at an input port, so the end is an input, or leaves an output
  port, so it is an output;
- its **internal delay**: the `.toml` (an instance over its kind), else
  0 for an end of the circuit, else the rule of its kind applied to the
  settings the file holds (`CellOfFile.length_by_rule_um`; few kinds
  have one). The length a cell says of itself in its `info` is not
  taken, it is shown with the line that asks for the delay.

What none of these says is not guessed (direction of the owner,
2026-12-10): it is listed as missing, with the lines of the `.toml`
that would say it. Each line has a `?` where its value belongs, so
lines pasted and not filled in are refused as no TOML and are never
taken for an answer. The flow reads the list and ends a run that asks
for path-length matching before anything is routed.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from enum import Enum

from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits.declarations import INSTANCES, KINDS, Declarations, header
from photonic_router.plm.path_length_graph import NodeType, source_is_first_by_node_type
from photonic_router.port_roles import (
    INPUT,
    INPUT_PORTS_BY_COMPONENT,
    OPTICAL_PORTS_BY_COMPONENT,
    component_port_role,
)


@dataclass(frozen=True)
class CellOfFile:
    """What the reader keeps of the cell of one instance."""

    kind: str
    #: the name the copy is registered under, which the schematic's instance carries
    component: str
    optical_ports: frozenset[str]
    #: the length the light travels inside it by the rule of its kind,
    #: from the arguments the file says the cell was built with
    #: (`gds_circuit_components.internal_delay_um_by_rule`); None: no rule
    length_by_rule_um: float | None = None
    #: `length` of the cell's `info`, when it is a number: shown to the
    #: user who is asked for the delay, never taken for it
    own_length_um: float | None = None


class Source(Enum):
    """What says a value of the tables; the text is what a report of the circuit shows."""

    TOML_KIND = "the .toml, [kinds]"
    TOML_INSTANCE = "the .toml, [instances]"
    TABLE = "the built-in table"
    OTHER_END = "the component at the other end of its net"
    SETTINGS = "the settings of its cell"
    END = "an end of the circuit"


@dataclass(frozen=True)
class InstanceFacts:
    """What the tables hold of one instance on a net, and what says each value.

    A value that nothing says is None, and so is its source.
    """

    name: str
    kind: str
    input_ports: tuple[str, ...] | None
    input_ports_from: Source | None
    #: None also for an instance that is no end of the circuit and has no type written
    node_type: str | None
    node_type_from: Source | None
    internal_delay_um: float | None
    internal_delay_from: Source | None

    @property
    def is_end(self) -> bool:
        """An end of the circuit: a component the light enters by no port."""
        return self.input_ports == ()


@dataclass(frozen=True)
class DerivedTables:
    """The tables of a GDS circuit, and what could not be derived for them."""

    tables: DeclaredTables
    #: one text per entry of the `.toml` that is needed: the line that
    #: opens it (a comment that names it when the `.toml` has the entry)
    #: and under it the keys nothing says, each with `?` for its value
    #: and a comment on what is asked
    missing: tuple[str, ...] = ()
    #: one per instance a net touches, in the order the nets name them, for a report
    facts: tuple[InstanceFacts, ...] = ()


def input_ports_of(cell: CellOfFile, declarations: Declarations) -> tuple[str, ...] | None:
    """The ports the light enters a component by; None when nothing says.

    The `.toml` wins over the built-in table. The table counts only for a
    cell with exactly the optical ports it lists for the kind: the kind
    is the bare name of the function that built the cell, and one name
    stands for cells of several shapes. `mzi` is the 1x1 the table
    describes and the 2x2 whose `o2` is an input, and a cell of the
    user's own may be called `straight`.
    """
    return _input_ports_and_their_source(cell, declarations)[0]


def _input_ports_and_their_source(
    cell: CellOfFile, declarations: Declarations
) -> tuple[tuple[str, ...] | None, Source | None]:
    declared = declarations.kinds.get(cell.kind)
    if declared is not None and declared.input_ports is not None:
        return declared.input_ports, Source.TOML_KIND
    if OPTICAL_PORTS_BY_COMPONENT.get(cell.kind) == cell.optical_ports:
        return tuple(sorted(INPUT_PORTS_BY_COMPONENT[cell.kind])), Source.TABLE
    return None, None


def port_side(cell: CellOfFile, port: str, declarations: Declarations) -> str | None:
    """`INPUT` or `OUTPUT` for a port of a component with input ports, else None.

    The rule is `port_roles.component_port_role`, asked with the input
    ports of `input_ports_of`, as the path-length graph asks it with the
    tables of `derive_tables`.
    """
    ports = input_ports_of(cell, declarations)
    if ports is None:
        return None
    return component_port_role(cell.kind, port, {cell.kind: ports})


def derive_tables(
    cells: Mapping[str, CellOfFile],
    declarations: Declarations,
    nets: Iterable[tuple[str, str]],
) -> DerivedTables:
    """The tables for the instances the `nets` touch; `nets` are pairs of `instance,port`."""
    ends_of: dict[str, list[tuple[str, str]]] = {}  # instance -> (other instance, other port)
    for first, second in nets:
        (first_instance, first_port), (second_instance, second_port) = (
            first.split(","),
            second.split(","),
        )
        ends_of.setdefault(first_instance, []).append((second_instance, second_port))
        ends_of.setdefault(second_instance, []).append((first_instance, first_port))

    found = _Found(declarations)
    facts: list[InstanceFacts] = []
    shapes_of: dict[str, set[frozenset[str]]] = {}
    for name in ends_of:
        shapes_of.setdefault(cells[name].kind, set()).add(cells[name].optical_ports)
    for name in ends_of:
        cell = cells[name]
        ports, ports_from = _input_ports_and_their_source(cell, declarations)
        if ports is not None:
            found.input_ports_by_component[cell.component] = ports
        elif len(shapes_of[cell.kind]) > 1:
            found.miss(
                KINDS,
                cell.kind,
                f"# the kind '{cell.kind}' stands for cells with different optical ports "
                f"({_port_sets(shapes_of[cell.kind])}), and one entry cannot name the input "
                "ports of all of them: this circuit cannot be matched from its GDS yet",
            )
        else:
            found.miss(
                KINDS,
                cell.kind,
                "input_ports = ?  # a list of the ports the light enters by, of "
                f"{', '.join(sorted(cell.optical_ports))}; [] for an end of the circuit",
            )
        node_type_from = _node_type(name, ports, ends_of[name], cells, declarations, found)
        delay_from = _internal_delay(name, cell, ports, declarations, found)
        delay = found.internal_delays_um.get(name)
        facts.append(
            InstanceFacts(
                name=name,
                kind=cell.kind,
                input_ports=ports,
                input_ports_from=ports_from,
                node_type=found.node_types.get(name),
                node_type_from=node_type_from,
                internal_delay_um=float(delay) if isinstance(delay, (int, float)) else None,
                internal_delay_from=delay_from,
            )
        )
    return DerivedTables(
        tables=DeclaredTables(
            node_types=found.node_types,
            internal_delays_um=found.internal_delays_um,
            input_ports_by_component=found.input_ports_by_component,
        ),
        missing=tuple("\n".join([entry, *lines]) for entry, lines in found.missing.items()),
        facts=tuple(facts),
    )


def _port_sets(shapes: set[frozenset[str]]) -> str:
    return "; ".join(sorted(", ".join(sorted(shape)) for shape in shapes))


@dataclass
class _Found:
    """The tables while they are derived; a line that is missing is listed once."""

    declarations: Declarations
    node_types: dict[str, str] = field(default_factory=dict)
    internal_delays_um: dict[str, float | str] = field(default_factory=dict)
    input_ports_by_component: dict[str, tuple[str, ...]] = field(default_factory=dict)
    #: the line that opens an entry of the `.toml` -> the lines missing under it
    missing: dict[str, list[str]] = field(default_factory=dict)

    def miss(self, table: str, name: str, line: str) -> None:
        """A line that is missing in the entry `name` of `table`.

        An entry the `.toml` has is not opened again, which TOML refuses:
        a comment says under which entry the line goes.
        """
        entries = self.declarations.kinds if table == KINDS else self.declarations.instances
        opening = header(table, name)
        if name in entries:
            opening = f"# under the {opening} that the file has:"
        lines = self.missing.setdefault(opening, [])
        if line not in lines:
            lines.append(line)


def _node_type(
    name: str,
    ports: tuple[str, ...] | None,
    others: list[tuple[str, str]],
    cells: Mapping[str, CellOfFile],
    declarations: Declarations,
    found: _Found,
) -> Source | None:
    """Enter the node type of `name` when something says it; returns what says it."""
    declared = declarations.instances.get(name)
    if declared is not None and declared.node_type is not None:
        found.node_types[name] = declared.node_type
        return Source.TOML_INSTANCE
    if ports != ():
        return (
            None  # no end of the circuit: a gate, as the analysis takes an instance without a type
        )
    is_source = {_end_is_source(other, port, cells, declarations) for other, port in others}
    if is_source == {True}:
        found.node_types[name] = NodeType.INPUT.value
        return Source.OTHER_END
    if is_source == {False}:
        found.node_types[name] = NodeType.OUTPUT.value
        return Source.OTHER_END
    if any(input_ports_of(cells[other], declarations) is None for other, _port in others):
        return None  # the kind at the other end is missing; with it this end is derived
    found.miss(
        INSTANCES,
        name,
        'node_type = ?  # "input" or "output": its net meets '
        f"{' and '.join(f'{other},{port}' for other, port in others)}, "
        "which does not say",
    )
    return None


def _end_is_source(
    other: str, port: str, cells: Mapping[str, CellOfFile], declarations: Declarations
) -> bool | None:
    """Whether the light leaves an end of the circuit towards `other,port`; None: nothing says.

    The node type the `.toml` gives `other` is asked first and the side
    of its port second, in the order the reader points a net
    (`gds_source`) and the path-length graph reads it.
    """
    declared = declarations.instances.get(other)
    if declared is not None and declared.node_type is not None:
        by_type = source_is_first_by_node_type(NodeType.GATE, NodeType(declared.node_type))
        if by_type is not None:
            return by_type
    side = port_side(cells[other], port, declarations)
    return None if side is None else side == INPUT


def _internal_delay(
    name: str,
    cell: CellOfFile,
    ports: tuple[str, ...] | None,
    declarations: Declarations,
    found: _Found,
) -> Source | None:
    """Enter the internal delay of `name` when something says it; returns what says it."""
    of_instance = declarations.instances.get(name)
    of_kind = declarations.kinds.get(cell.kind)
    if of_instance is not None and of_instance.internal_delay_um is not None:
        found.internal_delays_um[name] = of_instance.internal_delay_um
        return Source.TOML_INSTANCE
    if of_kind is not None and of_kind.internal_delay_um is not None:
        found.internal_delays_um[name] = of_kind.internal_delay_um
        return Source.TOML_KIND
    if ports == ():
        found.internal_delays_um[name] = 0.0
        return Source.END
    if cell.length_by_rule_um is not None:
        found.internal_delays_um[name] = cell.length_by_rule_um
        return Source.SETTINGS
    found.miss(
        KINDS,
        cell.kind,
        "internal_delay_um = ?  # the length the light travels inside one, in um"
        + (
            ""
            if cell.own_length_um is None
            else f"; its cell says {cell.own_length_um:g} of itself"
        ),
    )
    return None

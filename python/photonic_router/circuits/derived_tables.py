"""The tables of the path-length analysis for a circuit read from a GDS, derived.

A Python circuit declares three tables in its module. A GDS has none,
and what it holds is enough for most of them (design note 0009, section
5). For every instance that a net touches the reader works out, in this
order and taking the first that says something:

- the **input ports** of its kind: the `.toml`, else the built-in table
  (`port_roles`);
- whether it is an **input or an output of the circuit**: the `.toml`,
  else, for an end of the circuit (a kind without input ports, a
  coupler), the port its net meets at the other end: the net arrives at
  an input port, so the end is an input, or leaves an output port, so
  it is an output;
- its **internal delay**: the `.toml` (an instance over its kind), else
  0 for an end of the circuit, else the rule of its kind applied to the
  settings the file holds (`CellOfFile.length_by_rule_um`),
  else the length the cell says of itself in its `info`, with a note.

What none of these says is not guessed (direction of the owner,
2026-12-10): it is listed as missing, with the lines of the `.toml`
that would say it. The flow reads that list and ends a run that asks
for path-length matching before anything is routed.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field

from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits.declarations import INSTANCES, KINDS, Declarations, header
from photonic_router.plm.path_length_graph import NodeType
from photonic_router.port_roles import (
    INPUT,
    INPUT_PORTS_BY_COMPONENT,
    OPTICAL_PORTS_BY_COMPONENT,
    OUTPUT,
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
    #: `length` of the cell's `info`, when it is a number
    own_length_um: float | None = None


@dataclass(frozen=True)
class DerivedTables:
    """The tables of a GDS circuit, and what could not be derived for them."""

    tables: DeclaredTables
    #: one text per entry of the `.toml` that is needed: its opening line
    #: and under it the keys nothing says, each with a comment on what is
    #: asked. Pasted into the `.toml` they are valid and wait for values.
    missing: tuple[str, ...] = ()
    #: what was taken from a weaker source, for the user to read
    notes: tuple[str, ...] = ()


def input_ports_of(cell: CellOfFile, declarations: Declarations) -> tuple[str, ...] | None:
    """The ports the light enters a component by; None when nothing says.

    The `.toml` wins over the built-in table. The table counts only for a
    cell with exactly the optical ports it lists for the kind: the kind
    is the bare name of the function that built the cell, and one name
    stands for cells of several shapes. `mzi` is the 1x1 the table
    describes and the 2x2 whose `o2` is an input, and a cell of the
    user's own may be called `straight`.
    """
    declared = declarations.kinds.get(cell.kind)
    if declared is not None and declared.input_ports is not None:
        return declared.input_ports
    if OPTICAL_PORTS_BY_COMPONENT.get(cell.kind) == cell.optical_ports:
        return tuple(sorted(INPUT_PORTS_BY_COMPONENT[cell.kind]))
    return None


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

    found = _Found()
    for name in ends_of:
        cell = cells[name]
        ports = input_ports_of(cell, declarations)
        if ports is None:
            found.miss(
                header(KINDS, cell.kind),
                f"input_ports = []  # the ports the light enters by, of "
                f"{', '.join(sorted(cell.optical_ports))}; [] for an end of the circuit",
            )
        else:
            found.input_ports_by_component[cell.component] = ports
        _node_type(name, ports, ends_of[name], cells, declarations, found)
        _internal_delay(name, cell, ports, declarations, found)
    return DerivedTables(
        tables=DeclaredTables(
            node_types=found.node_types,
            internal_delays_um=found.internal_delays_um,
            input_ports_by_component=found.input_ports_by_component,
        ),
        missing=tuple("\n".join([entry, *lines]) for entry, lines in found.missing.items()),
        notes=tuple(found.notes.values()),
    )


@dataclass
class _Found:
    """The tables while they are derived; a thing is missed and noted once."""

    node_types: dict[str, str] = field(default_factory=dict)
    internal_delays_um: dict[str, float | str] = field(default_factory=dict)
    input_ports_by_component: dict[str, tuple[str, ...]] = field(default_factory=dict)
    #: the line that opens an entry of the `.toml` -> the lines missing under it
    missing: dict[str, list[str]] = field(default_factory=dict)
    notes: dict[str, str] = field(default_factory=dict)

    def miss(self, entry: str, line: str) -> None:
        lines = self.missing.setdefault(entry, [])
        if line not in lines:
            lines.append(line)

    def note(self, what: str, text: str) -> None:
        self.notes.setdefault(what, text)


def _node_type(
    name: str,
    ports: tuple[str, ...] | None,
    others: list[tuple[str, str]],
    cells: Mapping[str, CellOfFile],
    declarations: Declarations,
    found: _Found,
) -> None:
    declared = declarations.instances.get(name)
    if declared is not None and declared.node_type is not None:
        found.node_types[name] = declared.node_type
        return
    if ports != ():
        return  # no end of the circuit: a gate, as the analysis takes an instance without a type
    sides = {port_side(cells[other], port, declarations) for other, port in others}
    if sides == {INPUT}:
        found.node_types[name] = NodeType.INPUT.value
    elif sides == {OUTPUT}:
        found.node_types[name] = NodeType.OUTPUT.value
    elif any(input_ports_of(cells[other], declarations) is None for other, _port in others):
        return  # the kind at the other end is missing; with it this end is derived
    else:
        found.miss(
            header(INSTANCES, name),
            f'node_type = "input"  # or "output": its net meets '
            f"{' and '.join(f'{other},{port}' for other, port in others)}, "
            "which does not say",
        )


def _internal_delay(
    name: str,
    cell: CellOfFile,
    ports: tuple[str, ...] | None,
    declarations: Declarations,
    found: _Found,
) -> None:
    of_instance = declarations.instances.get(name)
    of_kind = declarations.kinds.get(cell.kind)
    if of_instance is not None and of_instance.internal_delay_um is not None:
        found.internal_delays_um[name] = of_instance.internal_delay_um
    elif of_kind is not None and of_kind.internal_delay_um is not None:
        found.internal_delays_um[name] = of_kind.internal_delay_um
    elif ports == ():
        found.internal_delays_um[name] = 0.0
    elif cell.length_by_rule_um is not None:
        found.internal_delays_um[name] = cell.length_by_rule_um
    elif cell.own_length_um is not None:
        found.internal_delays_um[name] = cell.own_length_um
        found.note(
            f"kind {cell.kind}",
            f"the internal delay of the kind '{cell.kind}' is the length its cell says of "
            f"itself ({cell.own_length_um:g} um); write {header(KINDS, cell.kind)} "
            "internal_delay_um when the light travels another length inside it",
        )
    else:
        found.miss(
            header(KINDS, cell.kind),
            "internal_delay_um = 0.0  # the length the light travels inside one, in um",
        )

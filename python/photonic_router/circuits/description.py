"""What the router read of a GDS circuit and derived for it, as text for the user.

Design note 0009, section 8. At every load of a GDS a few lines say
what was read (`short_report`). `--describe-circuit true` prints the
whole (`describe`, `full_report`): the kinds with their input ports and
internal delays and what says each, the ends of the circuit, the values
of the technology, what is missing for path-length matching and the
warnings; nothing is routed. For a GDS without a netlist it prints one
to fill in.
"""

from __future__ import annotations

import re
from collections.abc import Sequence

from photonic_router.circuit_error import CircuitError
from photonic_router.circuits.derived_tables import InstanceFacts, Source
from photonic_router.circuits.gds_source import GdsDescription, netlist_to_fill_in
from photonic_router.circuits.reader import Circuit, CircuitSource
from photonic_router.plm.path_length_graph import NodeType
from photonic_router.routing.options import RealizationOptions
from photonic_router.routing_layers import HEATER_METAL_OBSTACLE_LAYERS, OPTICAL_OBSTACLE_LAYERS

_NOT_KNOWN = "not known"
#: the node types an end of the circuit is listed under, and the word of each list
_ENDS = ((NodeType.INPUT, "input"), (NodeType.OUTPUT, "output"), (NodeType.SINK, "sink"))


def describe(source: CircuitSource) -> str:
    """What `--describe-circuit true` prints for a circuit; nothing is routed.

    The report of the circuit, or, for a GDS that has no netlist beside
    it, a netlist to fill in with a first line that says where to save it.
    An empty netlist counts as none: the shell makes one before the
    program runs when the output is sent to the netlist's own path
    (`... --describe-circuit true > chip.cir`).

    Raises:
        CircuitError: the circuit is not read from a GDS; what reading it
            raises (`CircuitSource.read`, `gds_source.netlist_to_fill_in`).
    """
    netlist = source.netlist_file
    has_no_netlist = (
        source.file is not None
        and netlist is not None
        and source.file.is_file()
        and (not netlist.is_file() or netlist.stat().st_size == 0)
    )
    if source.file is not None and has_no_netlist:
        return (
            f"* '{source.file}' has no netlist beside it. Save what follows as "
            f"'{netlist}' and join the ports.\n" + netlist_to_fill_in(source.file)
        )
    circuit = source.read()
    if circuit.description is None:
        raise CircuitError(
            f"'{source.name}' is a Python circuit; --describe-circuit describes a circuit "
            "that is read from a GDS"
        )
    return full_report(circuit, circuit.description)


def entries(count: int) -> str:
    """`1 entry`, `2 entries`: how many tables of the `.toml` are missing."""
    return f"{count} {'entry' if count == 1 else 'entries'}"


def short_report(circuit: Circuit) -> list[str]:
    """The lines of the load step of a run; none for a Python circuit."""
    description = circuit.description
    if description is None:
        return []
    ends = [
        _count(len(_ends(description, node_type)), word)
        for node_type, word in _ENDS
        if _ends(description, node_type) or node_type != NodeType.SINK
    ]
    undecided = len(_undecided(description))
    if undecided:
        ends.append(f"{undecided} undecided (input or output not known)")
    lines = [
        (
            f"Read from {description.gds_file.name} and {description.netlist_file.name}: "
            f"{_count(sum(description.instances_by_kind.values()), 'instance')} of "
            f"{_count(len(description.instances_by_kind), 'kind')}, "
            f"{_count(description.nets, 'net')}{_own_shapes(description)}"
        ),
        f"Ends of the circuit: {', '.join(ends)}",
    ]
    if description.nets_without_a_direction:
        lines.append(
            f"Nets of which the direction is not known: {description.nets_without_a_direction} "
            "(each is routed from the port the netlist names first)"
        )
    missing = len(circuit.missing_for_matching)
    if missing and circuit.toml_file is not None:
        lines.append(
            f"Missing for path-length matching: {entries(missing)} to write in "
            f"{circuit.toml_file.name} (--describe-circuit true shows "
            f"{'it' if missing == 1 else 'them'})"
        )
    return lines


def full_report(circuit: Circuit, description: GdsDescription) -> str:
    """The report of `--describe-circuit true` for a circuit read from a GDS."""
    toml = circuit.toml_file
    lines = [
        f"Circuit '{circuit.name}'",
        f"  layout:    {description.gds_file}",
        f"  netlist:   {description.netlist_file}",
        f"  .toml:     {toml} ({'read' if toml is not None and toml.is_file() else 'not there'})",
        (
            f"  instances: {sum(description.instances_by_kind.values())} of "
            f"{_count(len(description.instances_by_kind), 'kind')}{_own_shapes(description)}"
        ),
        f"  nets:      {description.nets}"
        + (
            f"; the direction of {description.nets_without_a_direction} is not known (each "
            "is routed from the port the netlist names first; path-length matching needs "
            "the direction)"
            if description.nets_without_a_direction
            else ""
        ),
        "",
        *_kinds(description),
        "",
        *_ends_of_the_circuit(description),
        "",
        *_technology(),
        "",
    ]
    missing = circuit.missing_for_matching
    if missing:
        lines.append(
            f"Missing for path-length matching: {entries(len(missing))}. Add what follows "
            "to the .toml with a value for each `?`:"
        )
        for entry in missing:
            lines += ["", *(f"  {line}" for line in entry.splitlines())]
    else:
        lines.append("Missing for path-length matching: nothing")
    if circuit.warnings:
        lines += ["", "Warnings:", *(f"  - {warning}" for warning in circuit.warnings)]
    lines += ["", "Nothing was routed."]
    return "\n".join(lines)


def _kinds(description: GdsDescription) -> list[str]:
    on_a_net = {facts.kind for facts in description.facts}
    lines = ["Kinds on a net (in brackets what says each value):"]
    if not on_a_net:
        lines.append("  none: the netlist joins no two ports")
    for kind in sorted(on_a_net):
        of_kind = [facts for facts in description.facts if facts.kind == kind]
        lines += [
            f"  {kind}, {len(of_kind)} of {_count(description.instances_by_kind[kind], 'instance')}",
            "    input ports:         "
            + _values(
                [
                    (None if f.input_ports is None else _ports(f.input_ports), f.input_ports_from)
                    for f in of_kind
                ]
            ),
            "    internal delay (um): "
            + _values(
                [
                    (
                        None if f.internal_delay_um is None else f"{f.internal_delay_um:.10g}",
                        f.internal_delay_from,
                    )
                    for f in of_kind
                ]
            ),
        ]
    off_a_net = sorted(set(description.instances_by_kind) - on_a_net)
    if off_a_net:
        lines += ["", f"Kinds on no net, of which nothing is asked: {', '.join(off_a_net)}"]
    return lines


def _ends_of_the_circuit(description: GdsDescription) -> list[str]:
    lines = ["Ends of the circuit (components the light enters by no port):"]
    for node_type, word in _ENDS:
        ends = _ends(description, node_type)
        if ends or node_type != NodeType.SINK:
            lines.append(f"  {word}s ({len(ends)}): {_names_with_sources(ends)}")
    others = sorted(
        (
            facts
            for facts in description.facts
            if facts.is_end and facts.node_type not in (None, *(n.value for n, _word in _ENDS))
        ),
        key=_natural,
    )
    if others:
        lines.append(
            f"  typed otherwise in the .toml ({len(others)}): "
            + ", ".join(f"{facts.name} ({facts.node_type})" for facts in others)
        )
    undecided = _undecided(description)
    if undecided:
        lines += [
            f"  undecided ({len(undecided)}): {', '.join(facts.name for facts in undecided)}",
            "    Whether such an end is an input or an output follows from the input ports of",
            "    the component at the other end of its net; or write `node_type` under",
            "    `[instances.<name>]` in the .toml.",
        ]
    return lines


def _technology() -> list[str]:
    width, layer = RealizationOptions().route_width_um, RealizationOptions().route_layer
    return [
        "Technology (fixed in the router):",
        f"  waveguide: {width:g} um wide on layer {layer[0]}/{layer[1]}",
        (
            f"  obstacles: the shapes on {_layers(OPTICAL_OBSTACLE_LAYERS)} and, unless "
            f"--include-heater-obstacles false, on {_layers(HEATER_METAL_OBSTACLE_LAYERS)}"
        ),
    ]


def _layers(layers: Sequence[tuple[int, int]]) -> str:
    return ", ".join(f"{number}/{datatype}" for number, datatype in layers)


def _count(count: int, word: str) -> str:
    return f"{count} {word}{'' if count == 1 else 's'}"


def _own_shapes(description: GdsDescription) -> str:
    """The clause for what the top cell draws itself; empty when it draws nothing."""
    if not description.own_shapes:
        return ""
    return "; the shapes the top cell draws itself are kept as one more instance"


def _natural(facts: InstanceFacts) -> list[tuple[int, str]]:
    """A key that sorts `gc_2` before `gc_10`."""
    return [
        (int(part), "") if part.isdigit() else (-1, part)
        for part in re.split(r"(\d+)", facts.name)
        if part
    ]


def _ends(description: GdsDescription, node_type: NodeType) -> list[InstanceFacts]:
    """The ends of the circuit of one node type, whether by the `.toml` or derived."""
    return sorted(
        (facts for facts in description.facts if facts.node_type == node_type.value),
        key=_natural,
    )


def _undecided(description: GdsDescription) -> list[InstanceFacts]:
    """The ends of the circuit of which nothing says whether they are an input or an output."""
    return sorted(
        (facts for facts in description.facts if facts.is_end and facts.node_type is None),
        key=_natural,
    )


def _names_with_sources(ends: Sequence[InstanceFacts]) -> str:
    """The names of ends with what says their side: once when it is one, else per name."""
    if not ends:
        return "none"
    sources = {facts.node_type_from for facts in ends}
    if len(sources) == 1:
        return f"{', '.join(facts.name for facts in ends)} [{_source(ends[0].node_type_from)}]"
    return ", ".join(f"{facts.name} [{_source(facts.node_type_from)}]" for facts in ends)


def _source(source: Source | None) -> str:
    return _NOT_KNOWN if source is None else source.value


def _ports(ports: tuple[str, ...]) -> str:
    return ", ".join(ports) or "none, an end of the circuit"


def _values(values: Sequence[tuple[str | None, Source | None]]) -> str:
    """One value of the instances of a kind, given per instance as its text (None: not
    known) and what says it: each different value once, with what says it and, when
    there are several, the number of instances that have it."""
    counts: dict[tuple[str | None, Source | None], int] = {}
    for value in values:
        counts[value] = counts.get(value, 0) + 1
    parts = []
    for (text, source), count in counts.items():
        shown = _NOT_KNOWN if text is None else f"{text} [{_source(source)}]"
        parts.append(shown if len(counts) == 1 else f"{shown} for {count}")
    return "; ".join(parts)

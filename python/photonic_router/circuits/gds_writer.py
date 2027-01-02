"""A circuit written as the GDS form the reader reads (design note 0014, section 3.1).

`write_circuit` writes three files of one name:

- `<name>.gds`: the placed, unrouted layout of the schematic;
- `<name>.cir`: its nets as a SPICE netlist (`netlist_of`);
- `<name>.toml`: the flags and settings of its run, the order of its
  nets (`[nets] order`) and, under `[kinds]` and `[instances]`, what the
  reader would not derive from the first two files by itself.

**The writer reads back what it wrote.** It does not know which entries
of the tables of the path-length analysis the reader derives; it reads
the files it wrote with the reader, compares the tables as the analysis
takes them (`_Taken`) with those of the circuit it was given and writes
an entry for each difference. Then it reads again and compares the whole
circuit: instances, the layout, the nets with their names, order and
direction, the tables, the flags and the settings. The order of the
instances is not compared: a layout hands them out in an order of its
own, in both forms of a circuit. A circuit that does
not come back as it was given is not written, and the error says what
differs (issue 270: an internal delay a Python table gives as `"auto"`
is written as the number it resolves to).

The files are written into a directory of their own beside the place
they go to and moved there when the circuit has come back, the GDS
last: the reader finds a circuit by its GDS, so a writer that was
killed leaves no circuit. Nothing is written over.

**What a top cell drew itself goes back into the top cell.** A circuit
read from a GDS carries the shapes its top cell drew (a frame, a strip
of waveguide) as one more instance without ports (`gds_source`). That
instance is no component: its shapes are written flat into the top
cell, where it stands, and it gets no line in the netlist. The reader
makes the instance of them again. The shapes that are compared with
what was read are those of the layout before that instance was taken
apart, so a writer that loses one of them writes nothing.

What the form does not keep: the name of a component, which the reader
gives anew at every reading (`gds_source`); the ports a schematic
names for the circuit as a whole (`schematic.netlist.ports`), for which
the three files have no place; and the texts of the top cell of a GDS,
which the reader does not read. Nothing in the router reads such ports
or texts, so the written circuit routes as the given one. The read-back
does not compare them, and `what_is_not_kept` says them for the caller
to show.
"""

from __future__ import annotations

import heapq
import os
import secrets
import shutil
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import klayout.db as kdb
from gdsfactory.component import Component
from gdsfactory.schematic import Schematic

from photonic_router.benchmark_metadata import (
    DeclaredTables,
    coerce_instance_component_name,
    resolve_internal_delays_for_instances,
)
from photonic_router.circuit_error import CircuitError
from photonic_router.circuits.declarations import INSTANCES, KINDS, NETS, header
from photonic_router.circuits.gds_source import is_own_shapes, kind_of, spice_word
from photonic_router.circuits.placement_file import toml_key, toml_string
from photonic_router.circuits.reader import Circuit, find_circuit
from photonic_router.plm.path_length_graph import NodeType, source_is_first_by_node_type
from photonic_router.port_roles import (
    component_port_role,
    component_port_sides,
    source_is_first,
)
from photonic_router.records.layout_from_schematic import layout_from_schematic

_GDS = ".gds"
_NETLIST = ".cir"
_TOML = ".toml"
#: how many differences an error names
_NAMED = 5


def write_circuit(
    gds_file: Path,
    circuit: Circuit,
    *,
    flags: Mapping[str, str] | None = None,
    settings: Mapping[str, str] | None = None,
) -> tuple[str, ...]:
    """Write `circuit` as `gds_file` with its netlist and `.toml` beside it, whole or not at all.

    Returns the lines it wrote under `[kinds]` and `[instances]`, for
    the caller to show: what the reader would have derived differently
    from the circuit it was given. Empty when the reader derives all of
    it.

    `flags` and `settings` are the defaults of its run as `CircuitSource`
    holds them: flag name without `--` and path of a setting, each to its
    value as text. A net without a name is written as `net_<n>`.

    The generic PDK of gdsfactory is activated and the cells of the
    files are registered with it, as by any reading of a GDS
    (`gds_source.circuit_of_gds`): the files are read back.

    Raises:
        CircuitError: `gds_file` does not end in `.gds`, or its name is
            no name of a circuit (letters, digits and `_`); one of the
            three files, or a Python file of the name, is there already;
            two nets have one name, capitals and small letters taken as
            one; the directory cannot be written; the reader
            refuses what was written, or the circuit does not come back
            as it was given.
    """
    flags, settings = dict(flags or {}), dict(settings or {})
    _check_the_place(gds_file)
    schematic = circuit.schematic
    net_names = names_of_the_nets(schematic)
    _check_the_net_names(gds_file, net_names)
    layout, shapes = _layout_to_write(schematic)
    components = {str(instance.name) for instance in layout.insts}
    kinds = {str(instance.name): kind_of(instance.cell) for instance in layout.insts}
    given = _Taken.of(schematic, circuit.tables)
    unfinished = gds_file.parent / f".{gds_file.stem}.{secrets.token_hex(4)}.unfinished"
    try:
        unfinished.mkdir()
    except OSError as error:
        raise CircuitError(f"{gds_file}: cannot be written: {error.strerror}") from error
    try:
        written = unfinished / gds_file.name
        layout.write_gds(written)
        written.with_suffix(_NETLIST).write_text(
            netlist_of(
                schematic,
                layout,
                gds_file.name,
                [name for name in lines_along_the_nets(schematic) if name in components],
            ),
            encoding="utf-8",
        )
        toml_file = written.with_suffix(_TOML)
        toml_file.write_text(_toml(flags, settings, net_names, ""), encoding="utf-8")
        first = _read_back(gds_file, written)
        declared = _declarations(given, _Taken.of(first.schematic, first.tables), kinds)
        if declared:
            toml_file.write_text(_toml(flags, settings, net_names, declared), encoding="utf-8")
        source = find_circuit(str(written))
        read = _read_back(gds_file, written)
        differs = [
            *_differences(schematic, net_names, layout, shapes, given, read),
            *(["the flags of its run"] if dict(source.flags) != flags else []),
            *(["the settings of its run"] if dict(source.settings) != settings else []),
        ]
        if differs:
            raise CircuitError(
                f"{gds_file}: not written: the circuit does not come back from the files as "
                f"it was given ({len(differs)} differences): {'; '.join(differs[:_NAMED])}"
            )
        _move_into_place(unfinished, gds_file)
        return tuple(line for line in declared.splitlines() if line)
    except OSError as error:
        raise CircuitError(f"{gds_file}: cannot be written: {error.strerror}") from error
    finally:
        shutil.rmtree(unfinished, ignore_errors=True)


def what_is_not_kept(circuit: Circuit) -> tuple[str, ...]:
    """What of `circuit` its written form does not hold and the read-back does not look at,
    one sentence each; nothing for most circuits.

    Not a refusal: the circuit is written without it. A caller shows
    the sentences to whoever asked for the file.
    """
    sentences: list[str] = []
    ports = [str(name) for name in circuit.schematic.netlist.ports]
    if ports:
        named = ", ".join(ports[:_NAMED]) + (
            f", and {len(ports) - _NAMED} more" if len(ports) > _NAMED else ""
        )
        sentences.append(
            f"The schematic names {len(ports)} port(s) of the circuit as a whole ({named}). "
            "The written form of a circuit has no place for them: the circuit that was written "
            "has none. The router reads no such port."
        )
    read_from = circuit.description
    if read_from is not None and read_from.own_texts:
        sentences.append(
            f"The top cell of '{read_from.gds_file.name}' holds {read_from.own_texts} text(s). "
            "The reader of a GDS does not read texts: the circuit that was written has none. "
            "The router reads no text."
        )
    return tuple(sentences)


def _layout_to_write(
    schematic: Schematic,
) -> tuple[Component, dict[tuple[int, int], kdb.Region]]:
    """The placed layout of `schematic`, with what a top cell drew itself as shapes of the top
    cell and not as an instance (`gds_source.is_own_shapes`); and what the layout drew per
    layer before that, which is what has to come back."""
    layout = layout_from_schematic(schematic)
    own = [instance for instance in layout.insts if is_own_shapes(str(instance.cell.name))]
    shapes = _shapes(layout)
    if own:
        # a region of a layout looks into the layout when it is asked: these are copied out,
        # so that they stay what the layout drew before it is changed
        shapes = {layer: _copied_out(region) for layer, region in shapes.items()}
    for instance in own:
        instance.instance.flatten()
    return layout, shapes


def _copied_out(region: kdb.Region) -> kdb.Region:
    copy = kdb.Region()
    copy.insert(region)
    return copy


def names_of_the_nets(schematic: Schematic) -> list[str]:
    """The name each net of `schematic` is written under: its own, or `net_<n>` when it has none."""
    return [
        str(net.name) if net.name else f"net_{index}" for index, net in enumerate(schematic.nets)
    ]


def netlist_of(
    schematic: Schematic, layout: Component, title: str, order: list[str], top: str = "top"
) -> str:
    """The nets of `schematic` as the text of a SPICE netlist for `layout`, its placed layout.

    One `.subckt` per cell with its ports, the circuit `top` with one
    line per instance in the order `order` names them (`lines_along_the_nets`), and every port no net
    connects as a net of its own that is a pin of `top`. The lines of
    the instances give the nets no order of their own; the order is said
    in the `.toml` (`[nets] order`).
    """
    net_of_port: dict[str, str] = {}
    for name, net in zip(names_of_the_nets(schematic), schematic.nets, strict=True):
        net_of_port[str(net.p1)] = name
        net_of_port[str(net.p2)] = name
    taken = {name.upper() for name in net_of_port.values()}
    cells: dict[str, tuple[str, ...]] = {}
    lines: list[str] = []
    open_ends: list[str] = []
    placed = {str(instance.name): instance for instance in layout.insts}
    for instance in (placed[name] for name in order):
        ports = tuple(str(port.name) for port in instance.cell.ports)
        cell = f"cell_{len(cells)}" if instance.cell.name not in cells else ""
        cells.setdefault(instance.cell.name, (cell, *ports))
        nets: list[str] = []
        for port in ports:
            key = f"{instance.name},{port}"
            if key not in net_of_port:
                net_of_port[key] = _not_taken(f"open_{instance.name}_{port}", taken)
                open_ends.append(net_of_port[key])
            nets.append(spice_word(net_of_port[key]))
        lines.append(
            f"X{spice_word(str(instance.name))} {' '.join(nets)} {cells[instance.cell.name][0]}"
        )
    text = [f"* nets of {title}"]
    for cell, *its_ports in cells.values():
        text += [f".subckt {cell} {' '.join(its_ports)}", ".ends"]
    text.append(f".subckt {top}")
    pins = [spice_word(net) for net in open_ends]
    text += ["+ " + " ".join(pins[at : at + 8]) for at in range(0, len(pins), 8)]
    return "\n".join([*text, *lines, ".ends", ""])


def lines_along_the_nets(schematic: Schematic) -> list[str]:
    """The instances in the order of their lines: the first end of every net before its second.

    The reader starts a net of which nothing says the direction at the
    end the netlist names first, so the lines say the direction of such
    a net. Among the instances that may come next the one the schematic
    names first is taken, so a schematic that is in such an order
    already keeps it. Where the nets run in a circle no order says them
    all; the instances of the circle follow in the order of the
    schematic, and `write_circuit` finds a net that came back turned
    when it reads the files back.
    """
    names = [str(name) for name in schematic.netlist.instances]
    place = {name: index for index, name in enumerate(names)}
    after: dict[str, set[str]] = {name: set() for name in names}
    waits_for = dict.fromkeys(names, 0)
    for net in schematic.nets:
        first, second = str(net.p1).split(",")[0], str(net.p2).split(",")[0]
        if first != second and first in after and second in after and second not in after[first]:
            after[first].add(second)
            waits_for[second] += 1
    free = [place[name] for name in names if waits_for[name] == 0]
    heapq.heapify(free)
    lines: list[str] = []
    while free:
        name = names[heapq.heappop(free)]
        lines.append(name)
        for other in after[name]:
            waits_for[other] -= 1
            if waits_for[other] == 0:
                heapq.heappush(free, place[other])
    written = set(lines)
    return [*lines, *(name for name in names if name not in written)]


def along_the_light(
    schematic: Schematic, tables: DeclaredTables, first: str, second: str
) -> tuple[str, str]:
    """The two ends of a net between `first` and `second` (`instance,port`), the one the
    light leaves by first.

    For a net nobody gave a direction (one drawn on the page): the
    rules are those of the reader of a GDS (`gds_source._Light`), asked
    with the tables of the circuit as the analysis takes them, so the
    net is written as it will be read. Undecided, `first` stays first.
    """
    (first_instance, first_port), (second_instance, second_port) = (
        first.split(","),
        second.split(","),
    )

    def node_type(instance: str) -> NodeType:
        try:
            return NodeType(tables.node_types.get(instance, NodeType.GATE))
        except ValueError:  # a type the analysis does not know decides nothing (issue 294)
            return NodeType.GATE

    def side(instance: str, port: str) -> str | None:
        component = coerce_instance_component_name(schematic.netlist.instances[instance]) or ""
        return component_port_role(component, port, tables.input_ports_by_component)

    as_written = source_is_first_by_node_type(node_type(first_instance), node_type(second_instance))
    if as_written is None:
        as_written = source_is_first(
            side(first_instance, first_port), side(second_instance, second_port)
        )
    return (second, first) if as_written is False else (first, second)


def _not_taken(name: str, taken: set[str]) -> str:
    free, number = name, 1
    while free.upper() in taken:
        number += 1
        free = f"{name}_{number}"
    taken.add(free.upper())
    return free


def _check_the_place(gds_file: Path) -> None:
    if gds_file.suffix != _GDS:
        raise CircuitError(f"{gds_file}: a circuit is written as a file that ends in {_GDS}")
    if not gds_file.stem or not all(
        sign == "_" or (sign.isascii() and sign.isalnum()) for sign in gds_file.stem
    ):
        raise CircuitError(
            f"{gds_file}: the name of a circuit is letters, digits and '_', which "
            f"'{gds_file.stem}' is not"
        )
    for ending in (_GDS, _NETLIST, _TOML, ".py"):
        there = gds_file.with_suffix(ending)
        if there.exists() or there.is_symlink():
            raise CircuitError(
                f"{gds_file}: not written: '{there.name}' is there already, and a circuit is "
                "never written over a file"
            )


def _check_the_net_names(gds_file: Path, names: list[str]) -> None:
    seen: dict[str, str] = {}
    for name in names:
        other = seen.get(name.upper())
        seen[name.upper()] = name
        if other is not None:
            raise CircuitError(
                f"{gds_file}: not written: two nets are named '{other}' and '{name}', and a "
                "netlist does not tell upper case from lower case"
            )


def _read_back(gds_file: Path, written: Path) -> Circuit:
    try:
        return find_circuit(str(written)).read()
    except CircuitError as refused:
        # the reader names the file it read, which is the unfinished one
        said = str(refused).replace(f"{written}: ", "").replace(str(written.parent), "")
        raise CircuitError(
            f"{gds_file}: not written: the reader does not take the circuit as it is written: "
            f"{said}"
        ) from refused


def _move_into_place(unfinished: Path, gds_file: Path) -> None:
    """The three files of `unfinished` at their place, the GDS last; none over a file."""
    moved: list[Path] = []
    try:
        for ending in (_NETLIST, _TOML, _GDS):
            target = gds_file.with_suffix(ending)
            # a link fails where a file is; a rename would write over it
            os.link(unfinished / target.name, target)
            moved.append(target)
    except BaseException:
        for target in moved:
            target.unlink(missing_ok=True)
        raise


@dataclass(frozen=True)
class _Taken:
    """The tables of a circuit as the path-length analysis takes them, per instance on a net.

    An instance no net touches is on no path of the light, and the
    reader derives nothing for it.

    The two forms of a circuit write the same thing differently: a
    Python table may leave out a gate and say `"auto"` for a delay, and
    the side of a port comes from the built-in table for the one and
    from an entry per component for the other.
    """

    #: instance -> its internal delay in um, resolved
    delays_um: Mapping[str, float]
    #: instance -> its node type; a gate when the table names none
    node_types: Mapping[str, str]
    #: instance -> the ports the light enters it by; none: an end, or a component nothing knows
    input_ports: Mapping[str, frozenset[str]]
    #: end of a net (`instance,port`) -> the side of the port; None: nothing says
    sides: Mapping[str, str | None]

    @classmethod
    def of(cls, schematic: Schematic, tables: DeclaredTables) -> _Taken:
        ends = [str(end) for net in schematic.nets for end in (net.p1, net.p2)]
        on_a_net = {end.split(",")[0] for end in ends}
        delays = resolve_internal_delays_for_instances(schematic, dict(tables.internal_delays_um))
        components = {
            str(name): coerce_instance_component_name(instance) or ""
            for name, instance in schematic.netlist.instances.items()
            if str(name) in on_a_net
        }
        input_ports = {}
        for name, component in components.items():
            sides = component_port_sides(component, tables.input_ports_by_component)
            input_ports[name] = frozenset() if sides is None else sides[0]
        return cls(
            delays_um={name: float(delays.get(name, 0.0)) for name in components},
            node_types={
                name: _text_of_a_node_type(tables.node_types.get(name, NodeType.GATE))
                for name in components
            },
            input_ports=input_ports,
            sides={
                end: component_port_role(
                    components.get(end.split(",")[0], ""),
                    end.split(",")[1],
                    tables.input_ports_by_component,
                )
                for end in ends
            },
        )


def _text_of_a_node_type(node_type: object) -> str:
    """A node type as a `.toml` writes it; one the analysis does not know stays as it is, and
    the reader refuses it when it is written."""
    return node_type.value if isinstance(node_type, NodeType) else str(node_type)


def _declarations(given: _Taken, read: _Taken, kinds: Mapping[str, str | None]) -> str:
    """The lines of `[kinds]` and `[instances]` that make the tables read those given.

    A value that every instance of a kind shares is written for the
    kind, any other for the instance. What cannot be said so (two
    instances of one kind with other input ports) is left to the second
    reading, which refuses the circuit.
    """
    of_kind: dict[str, list[str]] = {}
    of_instance: dict[str, list[str]] = {}
    by_kind: dict[str, list[str]] = {}
    for name, kind in kinds.items():
        if kind is not None and name in given.delays_um:
            by_kind.setdefault(kind, []).append(name)
    for kind, names in by_kind.items():
        of_kind[kind], by_instance = _of_one_kind(given, read, names)
        for name in names:
            if given.node_types[name] != read.node_types.get(name):
                of_instance.setdefault(name, []).append(
                    f"node_type = {toml_string(given.node_types[name])}"
                )
            if name in by_instance:
                of_instance.setdefault(name, []).append(
                    f"internal_delay_um = {given.delays_um[name]!r}"
                )
    text: list[str] = []
    for table, entries in ((KINDS, of_kind), (INSTANCES, of_instance)):
        for name, lines in entries.items():
            if lines:
                text += ["", header(table, name), *lines]
    return "\n".join(text)


def _of_one_kind(given: _Taken, read: _Taken, names: list[str]) -> tuple[list[str], list[str]]:
    """The lines of the entry of a kind whose instances are `names`, and the instances whose
    internal delay the entry does not say."""
    lines: list[str] = []
    if any(given.input_ports[name] != read.input_ports.get(name) for name in names) or any(
        given.sides[end] != read.sides.get(end) for end in given.sides if end.split(",")[0] in names
    ):
        ports = ", ".join(toml_string(port) for port in sorted(given.input_ports[names[0]]))
        lines.append(f"input_ports = [{ports}]")
    differing = [name for name in names if given.delays_um[name] != read.delays_um.get(name)]
    if differing and len({given.delays_um[name] for name in names}) == 1:
        return [*lines, f"internal_delay_um = {given.delays_um[names[0]]!r}"], []
    return lines, differing


def _toml(
    flags: Mapping[str, str], settings: Mapping[str, str], net_names: list[str], declared: str
) -> str:
    text = ["# written by photonic_router with the circuit of this name (the GDS and the netlist)"]
    if flags:
        text += ["", "[flags]"]
        text += [f"{toml_key(flag)} = {toml_string(value)}" for flag, value in flags.items()]
    if settings:
        text += ["", "[config]"]
        text += [
            f"{'.'.join(toml_key(part) for part in path.split('.'))} = {toml_string(value)}"
            for path, value in settings.items()
        ]
    if declared:
        text.append(declared)
    text += ["", f"[{NETS}]", "order = ["]
    text += [f"    {toml_string(name)}," for name in net_names]
    return "\n".join([*text, "]", ""])


def _differences(
    schematic: Schematic,
    net_names: list[str],
    layout: Component,
    shapes: Mapping[tuple[int, int], kdb.Region],
    given: _Taken,
    read: Circuit,
) -> list[str]:
    """What `read` has other than the circuit that was written (`layout` with its ports,
    `shapes` per layer); one text per thing."""
    differs: list[str] = []
    names = [str(name) for name in schematic.netlist.instances]
    read_names = [str(name) for name in read.schematic.netlist.instances]
    # not their order: a layout hands out its instances in an order of its own, which is the
    # order of the reader and of the layout a run places, whichever form the circuit has
    if sorted(names) != sorted(read_names):
        missing = sorted(set(names) ^ set(read_names))
        differs.append(
            f"the instances ({len(names)} given, {len(read_names)} read; "
            f"in one only: {', '.join(missing[:_NAMED])})"
        )
    nets = [
        (name, str(net.p1), str(net.p2))
        for name, net in zip(net_names, schematic.nets, strict=True)
    ]
    read_nets = [(str(net.name), str(net.p1), str(net.p2)) for net in read.schematic.nets]
    differs += _unequal("net", nets, read_nets)
    read_layout = layout_from_schematic(read.schematic)
    differs += _unequal("port", sorted(_ports(layout)), sorted(_ports(read_layout)))
    read_shapes = _shapes(read_layout)
    for layer in sorted(shapes.keys() | read_shapes.keys()):
        area = (shapes.get(layer, kdb.Region()) ^ read_shapes.get(layer, kdb.Region())).area()
        if area:
            differs.append(f"the shapes of layer {layer[0]}/{layer[1]} ({area} square dbu)")
    taken = _Taken.of(read.schematic, read.tables)
    for what, one, other in (
        ("internal delay", given.delays_um, taken.delays_um),
        ("node type", given.node_types, taken.node_types),
        ("input ports", given.input_ports, taken.input_ports),
        ("side of the port", given.sides, taken.sides),
    ):
        differs += [
            f"the {what} of '{name}' ({_shown(one[name])} given, {_shown(other.get(name))} read)"
            for name in one
            if one[name] != other.get(name)
        ]
    return differs


def _unequal(
    what: str, given: Sequence[tuple[object, ...]], read: Sequence[tuple[object, ...]]
) -> list[str]:
    if given == read:
        return []
    at = next(
        (
            index
            for index, (one, other) in enumerate(zip(given, read, strict=False))
            if one != other
        ),
        min(len(given), len(read)),
    )
    one = given[at] if at < len(given) else "none"
    other = read[at] if at < len(read) else "none"
    return [f"{what} {at + 1} of {len(given)} ({one} given, {other} read; {len(read)} read)"]


def _shown(value: object) -> str:
    if isinstance(value, frozenset):
        return "[" + ", ".join(sorted(value)) + "]"
    return str(value)


def _ports(layout: Component) -> list[tuple[str, str, int, int, float, int, str]]:
    """Every port of every instance: its place in nanometres, direction, width and type."""
    return [
        (
            str(instance.name),
            str(port.name),
            round(port.center[0] * 1000),
            round(port.center[1] * 1000),
            port.orientation % 360.0,
            round(port.width * 1000),
            str(port.port_type),
        )
        for instance in layout.insts
        for port in instance.ports
    ]


def _shapes(layout: Component) -> dict[tuple[int, int], kdb.Region]:
    """Per layer with shapes, everything the layout draws on it, the cells inside included."""
    inner = layout.kcl.layout
    shapes = {}
    for index in inner.layer_indexes():
        region = kdb.Region(inner.begin_shapes(layout.cell_index(), index))
        if not region.is_empty():
            info = inner.get_info(index)
            shapes[(info.layer, info.datatype)] = region
    return shapes

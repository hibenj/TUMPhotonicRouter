"""Nets and instances added and removed on the page: what the changes of a user are as a
circuit.

The page holds what the user changed since the circuit was loaded and
sends it with the save (note 0014, section 3.3). Places alone are a
placement file (`placing.py`). With a net or an instance added or
removed the circuit is another one, and it is saved whole: the schematic of the loaded
circuit with the changes applied goes to the writer
(`circuits/gds_writer.py`), which writes the three files and reads them
back. Nothing here knows the form of a file.

- The loaded circuit is never written, and the writer writes over no
  file: a name that is taken is refused, with the writer's sentence.
- A removed net is named; a drawn net is its two ports. Removed nets go
  first, so a port a removed net leaves free can take a drawn one.
- A drawn net is named `net_<n>` with the first number no net of the
  circuit has, comes last in the order of the nets, and points the way
  the reader will read it (`gds_writer.along_the_light`): the user is
  not asked for a direction.
- What is checked here is said before anything is built for the file:
  an instance or a port the circuit does not have, one port for both
  ends, a port that is an end of a net already. Whether a port is one
  the router joins (optical, of its width and layer) the reader says
  when the writer reads back, and the save is refused with its sentence.
- A removed instance is named, and the nets that end at it go with it.
  The nets that stay keep their order.
- An added instance is a copy of one the loaded circuit has (`like`):
  its component with its settings, and what the tables of the
  path-length analysis say of that instance (its node type, its
  internal delay). It stands where the page draws it. Its name is the
  user's: letters, digits and `_`, and one that no instance of the
  circuit has, whatever its capitals.
- An added instance of a kind the circuit does not have is of a kind
  the PDK offers (`pdk_kinds.py`), with the settings the PDK gives it,
  and has no entry in the tables.
- The order is: places, removed nets, removed instances, added
  instances, drawn nets. So a net can be drawn to an added instance,
  and a name a removed instance leaves free can be given again.
- A circuit given as a GDS has no placement file: every save of it,
  also one of places alone, is the whole circuit under a name of its
  own, and the file it was read from stays as it is (note 0014, slice
  4). One whose top cell draws shapes of its own the writer refuses.

Needs nothing beyond the router's own dependencies.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path

from gdsfactory.schematic import Instance, Net, Placement, Schematic

from photonic_router.benchmark_metadata import DeclaredTables, coerce_instance_component_name
from photonic_router.circuit_error import CircuitError
from photonic_router.circuits import Circuit, find_circuit, is_gds_circuit
from photonic_router.circuits.gds_source import is_own_shapes, ports_of
from photonic_router.circuits.gds_writer import (
    along_the_light,
    what_is_not_kept,
    write_circuit,
)
from photonic_router.circuits.placement_file import apply_places
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.ui import rules
from photonic_router.ui.circuit_data import why_no_net
from photonic_router.ui.pdk_kinds import instance_of, is_offered, not_offered
from photonic_router.ui.placing import Turn, place_where_drawn, places_of

#: the ending of the file a whole circuit is named by
_GDS = ".gds"
#: what a drawn net is named with its number
_NET = "net_"


@dataclass(frozen=True)
class Added:
    """An instance the user added: a copy of one the loaded circuit has, or one of a kind of
    the PDK."""

    #: the name the user gave it
    name: str
    #: the instance of the loaded circuit it is a copy of; "" for one of a kind of the PDK
    like: str
    #: where the page draws it
    at: Turn
    #: the kind of the PDK it is of, with the settings the PDK gives; "" for a copy
    kind: str = ""


@dataclass(frozen=True)
class Changes:
    """What the page changed since the circuit was loaded."""

    #: instance name to how far it was moved (`dx`, `dy` in micrometres)
    moves: Mapping[str, tuple[float, float]] = field(default_factory=dict)
    #: instance name to where the page draws one that was turned or mirrored
    turns: Mapping[str, Turn] = field(default_factory=dict)
    #: the names of the nets of the loaded circuit that were removed
    removed_nets: tuple[str, ...] = ()
    #: the two ends (`instance,port`) of every net that was drawn, in the order drawn
    drawn_nets: tuple[tuple[str, str], ...] = ()
    #: the names of the instances of the loaded circuit that were removed, with their nets
    removed_instances: tuple[str, ...] = ()
    #: the instances that were added, in the order added
    added: tuple[Added, ...] = ()

    @property
    def of_the_circuit(self) -> bool:
        """Whether the circuit itself was changed, and not only where its instances stand."""
        return bool(self.removed_nets or self.drawn_nets or self.removed_instances or self.added)


def circuit_file_named(name: str, directory: Path) -> Path:
    """The `.gds` of the whole circuit the user names `name`.

    Raises:
        CircuitError: `name` is not a name of letters, digits and `_`.
    """
    if rules.NAME.fullmatch(name):
        return (directory / f"{name}{_GDS}").resolve()
    raise CircuitError(
        f"'{name}' names no circuit: a circuit with a net or an instance added or removed is "
        "saved whole, as "
        f"<name>.gds, <name>.cir and <name>.toml in {directory}; give a name of letters, "
        "digits and '_'"
    )


def changed_circuit(source: str, changes: Changes, name: str) -> Circuit:
    """The circuit `source` with `changes` applied, under the name `name`.

    Raises:
        CircuitError: `source` cannot be read; nothing of a Python
            circuit but places was changed, which is a placement file;
            a move or a turn does not fit the circuit
            (`placing.places_of`); a
            removed net or instance is none of the circuit; an added
            instance is a copy of none of the circuit or has a name
            that is not of letters, digits and `_` or is taken; an end of a
            drawn net names an instance or a port the circuit does not
            have, is given for both ends, or is an end of a net
            already.
    """
    found = find_circuit(source)
    if not changes.of_the_circuit and not is_gds_circuit(found.file):
        raise CircuitError(
            "no net and no instance was added or removed: the places of a circuit alone are "
            "saved as a placement file"
        )
    circuit = found.read()
    # a copy: a module may hand out one schematic to every caller
    schematic = circuit.schematic.model_copy(deep=True)
    places = places_of(found, schematic.placements, changes.moves, changes.turns)
    apply_places(schematic, places, found.file or Path(source))
    for net_name in changes.removed_nets:
        _remove_the_net(schematic, net_name)
    # a copy: the tables of a module are the module's
    tables = DeclaredTables(
        node_types=dict(circuit.tables.node_types),
        internal_delays_um=dict(circuit.tables.internal_delays_um),
        input_ports_by_component=dict(circuit.tables.input_ports_by_component),
    )
    # what can be copied: the instances as loaded, also one that is removed
    loaded = dict(schematic.netlist.instances)
    for instance in changes.removed_instances:
        _remove_the_instance(schematic, tables, instance)
    for added in changes.added:
        _add_the_instance(schematic, tables, loaded, circuit.tables, added)
    if changes.drawn_nets:
        ports = _ports_by_instance(schematic)
        for first, second in changes.drawn_nets:
            _check_the_ends(schematic, ports, first, second)
            p1, p2 = along_the_light(schematic, tables, first, second)
            schematic.add_net(Net(p1=p1, p2=p2, name=_next_name(schematic)))
    return dataclasses.replace(circuit, name=name, schematic=schematic, tables=tables)


def save_changed(source: str, changes: Changes, target: Path) -> tuple[str, ...]:
    """Write the circuit `source` with `changes` applied as the GDS `target`, with its netlist
    and its `.toml`; the flags and settings of the run are those of `source`.

    Returns what of the circuit the written form does not keep
    (`gds_writer.what_is_not_kept`), for the page to say.

    Raises:
        CircuitError: as `changed_circuit` and `gds_writer.write_circuit`
            say; nothing is written then.
    """
    found = find_circuit(source)
    circuit = changed_circuit(source, changes, target.stem)
    write_circuit(target, circuit, flags=found.flags, settings=found.settings)
    return what_is_not_kept(circuit)


def _remove_the_net(schematic: Schematic, name: str) -> None:
    kept = [net for net in schematic.nets if str(net.name) != name]
    if len(kept) == len(schematic.nets):
        raise CircuitError(f"the circuit has no net '{name}'")
    schematic.nets[:] = kept
    schematic.netlist.routes.pop(name, None)


def _remove_the_instance(schematic: Schematic, tables: DeclaredTables, name: str) -> None:
    """Take the instance `name` out of `schematic` with the nets that end at it; the nets that
    stay keep their order."""
    if name not in schematic.netlist.instances:
        raise CircuitError(f"the circuit has no instance '{name}'")
    for net in list(schematic.nets):
        if name in (str(net.p1).partition(",")[0], str(net.p2).partition(",")[0]):
            _remove_the_net(schematic, str(net.name))
    del schematic.netlist.instances[name]
    schematic.placements.pop(name, None)
    tables.node_types.pop(name, None)
    tables.internal_delays_um.pop(name, None)


def _add_the_instance(
    schematic: Schematic,
    tables: DeclaredTables,
    loaded: Mapping[str, Instance],
    loaded_tables: DeclaredTables,
    added: Added,
) -> None:
    """Put the instance `added` into `schematic` under the name `added.name`, where the page
    draws it: a copy of the instance `added.like` of the loaded circuit (its instances
    `loaded`, its tables `loaded_tables`), or, when `added.kind` is said, one of that kind of
    the PDK with the settings the PDK gives and no entry in the tables."""
    name, like = added.name, added.like
    if added.kind:
        if not is_offered(added.kind):
            raise CircuitError(not_offered(added.kind))
    elif like not in loaded:
        raise CircuitError(
            f"the circuit has no instance '{like}', which '{name}' was to be a copy of"
        )
    if not added.kind and is_own_shapes(coerce_instance_component_name(loaded[like]) or ""):
        raise CircuitError(
            f"'{like}' is what the top cell of the GDS draws itself and no component: "
            f"'{name}' cannot be a copy of it"
        )
    if not rules.NAME.fullmatch(name):
        raise CircuitError(rules.no_name_of_an_instance(name))
    for taken in schematic.netlist.instances:
        if str(taken).upper() == name.upper():
            raise CircuitError(rules.instance_is_there(str(taken)))
    place = place_where_drawn(added.at)
    schematic.add_instance(
        name,
        # a kind of the PDK has the settings the PDK gives, and no entry in the tables: for
        # the analysis it is what the reader says of its kind
        instance_of(added.kind) if added.kind else loaded[like].model_copy(deep=True),
        Placement(x=place.x, y=place.y, rotation=place.rotation or 0.0, mirror=bool(place.mirror)),
    )
    if like in loaded_tables.node_types:
        tables.node_types[name] = loaded_tables.node_types[like]
    if like in loaded_tables.internal_delays_um:
        tables.internal_delays_um[name] = loaded_tables.internal_delays_um[like]


def _ports_by_instance(schematic: Schematic) -> dict[str, dict[str, str | None]]:
    """Instance -> port -> why no net ends at it (`circuit_data.why_no_net`), None when one
    can."""
    layout = layout_from_schematic(schematic)
    return {
        str(instance.name): {
            port: why_no_net(*what)
            for port, what in ports_of(instance.cell.kcl, instance.cell).items()
        }
        for instance in layout.insts
    }


def _check_the_ends(
    schematic: Schematic, ports: Mapping[str, Mapping[str, str | None]], first: str, second: str
) -> None:
    taken = {str(end): str(net.name) for net in schematic.nets for end in (net.p1, net.p2)}
    for end in (first, second):
        instance, comma, port = end.partition(",")
        if not comma or not instance or not port:
            raise CircuitError(f"'{end}' is no end of a net: an end is written <instance>,<port>")
        if instance not in ports:
            raise CircuitError(f"the circuit has no instance '{instance}'")
        if port not in ports[instance]:
            raise CircuitError(
                f"'{port}' is not a port of instance '{instance}', which has "
                f"{', '.join(ports[instance])}"
            )
        if end in taken:
            raise CircuitError(rules.port_has_a_net(end, taken[end]))
        if why := ports[instance][port]:
            # the reader would refuse it when the circuit is read back; said here, where
            # the end is known, and in the words the page has for it
            raise CircuitError(rules.no_net_ends_at(end, why))
    if first == second:
        raise CircuitError(f"a net joins two ports, and '{first}' was given for both ends")


def _next_name(schematic: Schematic) -> str:
    """`net_<n>` with the first number no net has, whatever its capitals: a netlist does not
    tell capitals apart."""
    taken = {str(net.name).upper() for net in schematic.nets}
    number = 1
    while f"{_NET}{number}".upper() in taken:
        number += 1
    return f"{_NET}{number}"

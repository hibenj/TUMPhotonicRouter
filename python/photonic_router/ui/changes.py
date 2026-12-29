"""Nets drawn and removed on the page: what the changes of a user are as a circuit.

The page holds what the user changed since the circuit was loaded and
sends it with the save (note 0014, section 3.3). Places alone are a
placement file (`placing.py`). With a net drawn or removed the circuit
is another one, and it is saved whole: the schematic of the loaded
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
- A circuit given as a GDS has no placement file: every save of it,
  also one of places alone, is the whole circuit under a name of its
  own, and the file it was read from stays as it is (note 0014, slice
  4). One whose top cell draws shapes of its own the writer refuses.

Needs nothing beyond the router's own dependencies.
"""

from __future__ import annotations

import dataclasses
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path

from gdsfactory.schematic import Net, Schematic

from photonic_router.circuit_error import CircuitError
from photonic_router.circuits import Circuit, find_circuit, is_gds_circuit
from photonic_router.circuits.gds_writer import along_the_light, write_circuit
from photonic_router.circuits.placement_file import apply_places
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.ui.placing import Turn, places_of

#: the name of a circuit that is saved whole: `<directory>/<name>.gds` with its two files
_NAME = re.compile(r"[A-Za-z0-9_]+")
#: the ending of the file a whole circuit is named by
_GDS = ".gds"
#: what a drawn net is named with its number
_NET = "net_"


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

    @property
    def of_the_circuit(self) -> bool:
        """Whether the circuit itself was changed, and not only where its instances stand."""
        return bool(self.removed_nets or self.drawn_nets)


def circuit_file_named(name: str, directory: Path) -> Path:
    """The `.gds` of the whole circuit the user names `name`.

    Raises:
        CircuitError: `name` is not a name of letters, digits and `_`.
    """
    if _NAME.fullmatch(name):
        return (directory / f"{name}{_GDS}").resolve()
    raise CircuitError(
        f"'{name}' names no circuit: a circuit with a net drawn or removed is saved whole, as "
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
            removed net is none of the circuit; an end of a drawn net
            names an instance or a port the circuit does not have, is
            given for both ends, or is an end of a net already.
    """
    found = find_circuit(source)
    if not changes.of_the_circuit and not is_gds_circuit(found.file):
        raise CircuitError(
            "no net was drawn or removed: the places of a circuit alone are saved as a "
            "placement file"
        )
    circuit = found.read()
    # a copy: a module may hand out one schematic to every caller
    schematic = circuit.schematic.model_copy(deep=True)
    places = places_of(found, schematic.placements, changes.moves, changes.turns)
    apply_places(schematic, places, found.file or Path(source))
    for net_name in changes.removed_nets:
        _remove_the_net(schematic, net_name)
    if changes.drawn_nets:
        ports = _ports_by_instance(schematic)
        for first, second in changes.drawn_nets:
            _check_the_ends(schematic, ports, first, second)
            p1, p2 = along_the_light(schematic, circuit.tables, first, second)
            schematic.add_net(Net(p1=p1, p2=p2, name=_next_name(schematic)))
    return dataclasses.replace(circuit, name=name, schematic=schematic)


def save_changed(source: str, changes: Changes, target: Path) -> None:
    """Write the circuit `source` with `changes` applied as the GDS `target`, with its netlist
    and its `.toml`; the flags and settings of the run are those of `source`.

    Raises:
        CircuitError: as `changed_circuit` and `gds_writer.write_circuit`
            say; nothing is written then.
    """
    found = find_circuit(source)
    circuit = changed_circuit(source, changes, target.stem)
    write_circuit(target, circuit, flags=found.flags, settings=found.settings)


def _remove_the_net(schematic: Schematic, name: str) -> None:
    kept = [net for net in schematic.nets if str(net.name) != name]
    if len(kept) == len(schematic.nets):
        raise CircuitError(f"the circuit has no net '{name}'")
    schematic.nets[:] = kept
    schematic.netlist.routes.pop(name, None)


def _ports_by_instance(schematic: Schematic) -> dict[str, tuple[str, ...]]:
    layout = layout_from_schematic(schematic)
    return {
        str(instance.name): tuple(str(port.name) for port in instance.ports)
        for instance in layout.insts
    }


def _check_the_ends(
    schematic: Schematic, ports: Mapping[str, tuple[str, ...]], first: str, second: str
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
            raise CircuitError(
                f"'{end}' is an end of the net '{taken[end]}' already; a port has one net"
            )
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

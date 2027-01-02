"""A circuit read from a GDS and a SPICE netlist beside it (design note 0009).

The GDS holds the components and where they are; a GDS without drawn
waveguides holds no nets, so they are read from a netlist (decision
0010). Read is a GDS that gdsfactory wrote: each cell carries the name
of the function that built it, which is the kind of the component, and
its ports. A cell without them (a GDS of another tool) is refused.

The shapes and the ports of a component are those of the file (note
0009, section 4): each cell an instance of the top cell uses is copied,
flat and with the shapes of every layer, into a cell of the active
layout, and that cell is registered with the active PDK under a name of
its own that begins with the kind. What the top cell draws itself is one
more such cell without ports. The circuit is a schematic of these
cells, so the flow builds from it the layout the file holds. No function
of a PDK is called, and a cell of the user's own script is read like
any other.

The netlist is SPICE as a comparison of layout and schematic reads it:

    .subckt mmi1x2 o1 o2 o3
    .ends
    .subckt top
    Xsplit n_in n_a n_b mmi1x2
    Xjoin  n_out n_a n_b mmi1x2
    .ends

An instance line is `X<instance in the GDS> <net of each port> <cell>`;
the `.subckt` line of the cell gives the order of its ports. A net is
two ports of two instances. A net with one port is an open end and has
to be a pin of the top circuit, so that a misspelt net name is found.

A net of a netlist has no direction and a netlist no declared order of
nets, and the flow reads both from a schematic: the first port of a net
is where the search starts, and nets of one depth are routed in the
order they are declared. The reader gives both (`_nets_of_netlist`): the
order of first appearance on the instance lines, and the direction of
the light by what is known of the two components (`_Light`).

SPICE does not tell upper case from lower case, and the reader used
(KLayout's) hands out every name in capitals. Names of the netlist are
therefore matched to the instances and ports of the GDS without regard
to case.

A name is a word of letters, digits and a few signs to that reader. A
name with another character is written in quotes: `X'mmi_-942000_0'`,
the name of an instance the file gives none, at a negative place
(`gds.instance_names`), holds a minus sign. `spice_word` writes a name
so, and a line that names an instance without the quotes it needs is
refused with that line and how to write it (`_name_to_quote`).

For a GDS that has no netlist yet, `netlist_to_fill_in` writes one in
which every port is an open end.
"""

from __future__ import annotations

import difflib
import functools
import hashlib
import math
import re
import tempfile
from collections import Counter
from collections.abc import Iterable, Iterator, Mapping
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import cast

import gdsfactory as gf
import kfactory as kf
import klayout.db as kdb
from gdsfactory.schematic import Instance, Net, Placement, Schematic

from photonic_router.circuit_error import CircuitError
from photonic_router.circuits.declarations import INSTANCES, KINDS, NETS, Declarations, header
from photonic_router.circuits.derived_tables import (
    CellOfFile,
    DerivedTables,
    InstanceFacts,
    derive_tables,
    port_side,
)
from photonic_router.gds.gds_circuit_components import Setting, internal_delay_um_by_rule
from photonic_router.gds.instance_names import name_of_instance
from photonic_router.plm.path_length_graph import NodeType, source_is_first_by_node_type
from photonic_router.port_roles import source_is_first
from photonic_router.routing.options import RealizationOptions

#: how far the scale of an instance may be from 1 and still be no scale
_SCALE_TOLERANCE = 1e-9

#: the copies made so far, by the name they are registered under (`_register`).
#: This is the one place that holds them: the entry of a PDK is a function
#: that looks the copy up here.
_COPIES: dict[str, gf.Component] = {}

#: the waveguide the router draws, which is not settable for a run
#: (design note 0009, section 7)
_WIDTH_UM = RealizationOptions().route_width_um
_LAYER = RealizationOptions().route_layer
#: how far the width of a port may be from `_WIDTH_UM` and still be it
_WIDTH_TOLERANCE_UM = 1e-6
#: how many ports the refusal of `_check_the_technology` names before it counts
_PORTS_NAMED = 8

#: the characters besides letters and digits that KLayout's SPICE reader takes in a name
#: without quotes (measured on 2026-12-16, each between two letters of an instance name)
_SIGNS_OF_A_WORD = "_!#$&+,./:<>[]|"
#: the line an error of that reader names
_LINE_OF_AN_ERROR = re.compile(r", line (\d+)")

#: the entries of the `info` of a copy that say what the cell it copies was built by and
#: with (`kind_of`, `_settings_of`)
_KIND_OF_THE_COPIED = "photonic_router_kind"
_SETTINGS_OF_THE_COPIED = "photonic_router_settings"

#: the name of the instance that carries what the top cell draws itself (`_own_shapes`)
OWN_SHAPES_INSTANCE = "shapes_of_the_top_cell"
#: how the name of the cell of that instance begins
_OWN_SHAPES_CELL = "top_cell_shapes_gds_"


@dataclass(frozen=True)
class GdsDescription:
    """What the reader saw of a file, kept for the reports of the circuit (`description.py`)."""

    gds_file: Path
    netlist_file: Path
    #: kind -> how many instances of the top cell are of it
    instances_by_kind: Mapping[str, int]
    #: the top cell draws shapes of its own, which the circuit carries as one more instance
    own_shapes: bool
    #: how many texts the top cell holds itself; the circuit does not carry them
    own_texts: int
    nets: int
    #: nets of which nothing says the direction, or the same of both ends; they start at
    #: the end the netlist names first
    nets_without_a_direction: int
    #: one per instance a net touches (`DerivedTables.facts`)
    facts: tuple[InstanceFacts, ...]


@dataclass(frozen=True)
class GdsCircuit:
    """A circuit read from a GDS: its schematic and its tables for the path-length analysis."""

    schematic: Schematic
    derived: DerivedTables
    description: GdsDescription
    #: what the user should know and the run does not end for
    warnings: tuple[str, ...] = ()


def circuit_of_gds(gds_file: Path, netlist_file: Path, declarations: Declarations) -> GdsCircuit:
    """The circuit of `gds_file` with the nets of `netlist_file`, and its tables.

    The generic PDK of gdsfactory is activated, in place of a PDK the
    caller had active, and the cells of the file are registered with it
    (`_registered_cell`). `declarations` are the tables `[kinds]` and
    `[instances]` of the `.toml` beside the file; they are checked
    against the file. The tables the path-length analysis reads are
    what they say and, where they say nothing, what the file gives
    (`derived_tables.derive_tables`).

    Raises:
        CircuitError: the GDS cannot be read or has not one top cell; an
            instance is an array or is scaled, two have one name, or one
            has the name of `OWN_SHAPES_INSTANCE`; a cell does
            not say which gdsfactory function built it; the netlist
            cannot be read, names an instance or a port the GDS does not
            have, or holds a net that is not two ports (and no pin of the
            top circuit); the `.toml` names a kind, an instance or a port
            the GDS does not have, or input ports that cannot be meant
            (`_check_the_input_ports`); a net ends at a port that is not
            optical or not of the router's width and layer
            (`_check_the_technology`).
    """
    _activate_the_pdk()
    with _layout_of(gds_file) as layout:
        return _circuit(gds_file, netlist_file, layout, declarations)


@contextmanager
def _layout_of(gds_file: Path) -> Iterator[kf.KCLayout]:
    """The file read into a layout of its own, which is deleted afterwards.

    Read into gdsfactory's layout, a cell of the file and the cell a PDK
    builds under the same name would be one cell.
    """
    layout = kf.KCLayout(f"photonic_router_gds_source_{id(object())}")
    try:
        try:
            layout.read(gds_file)
        except RuntimeError as error:
            raise CircuitError(f"{gds_file}: cannot be read as a layout: {error}") from error
        yield layout
    finally:
        layout.delete()


def _circuit(
    gds_file: Path, netlist_file: Path, layout: kf.KCLayout, declarations: Declarations
) -> GdsCircuit:
    tops = layout.top_kcells()
    if len(tops) != 1:
        names = ", ".join(sorted(str(cell.name) for cell in tops)) or "none"
        raise CircuitError(f"{gds_file}: a circuit is one top cell, the file has {names}")
    file_key = hashlib.sha1(gds_file.read_bytes(), usedforsecurity=False).hexdigest()[:8]
    schematic = Schematic()
    ports_by_instance: dict[str, tuple[str, ...]] = {}
    cells: dict[str, CellOfFile] = {}
    waveguides: dict[str, _Waveguides] = {}
    waveguides_of_cell: dict[int, _Waveguides] = {}
    for instance in tops[0].insts:
        trans = instance.dcplx_trans
        cell = layout.dkcells[instance.cell.cell_index()]
        # an instance the file gives no name has a name made of its cell and place
        name = name_of_instance(instance.instance)
        if name == OWN_SHAPES_INSTANCE:
            raise CircuitError(
                f"{gds_file}: an instance is named '{name}', the name the reader gives to "
                "what the top cell draws itself; give the instance another name"
            )
        if name in ports_by_instance:
            raise CircuitError(
                f"{gds_file}: two instances are named '{name}'; the netlist names the "
                "instances, so each needs a name of its own"
            )
        if instance.na > 1 or instance.nb > 1:
            raise CircuitError(
                f"{gds_file}: instance '{name}' is an array of "
                f"{instance.na * instance.nb} instances; "
                "an array is not read, place its instances one by one"
            )
        if not math.isclose(trans.mag, 1.0, abs_tol=_SCALE_TOLERANCE):
            raise CircuitError(
                f"{gds_file}: instance '{name}' is scaled by {trans.mag:g}; a scaled "
                "instance is not read"
            )
        component = _registered_cell(gds_file, file_key, cell)
        schematic.add_instance(
            name,
            Instance(component=component),
            placement_of_transformation(trans, cell.dbbox().left),
        )
        ports_by_instance[name] = tuple(str(port.name) for port in cell.ports)
        cells[name] = CellOfFile(
            kind=str(kind_of(cell)),
            component=component,
            optical_ports=frozenset(
                str(port.name) for port in cell.ports if port.port_type == "optical"
            ),
            length_by_rule_um=internal_delay_um_by_rule(str(kind_of(cell)), _settings_of(cell)),
            own_length_um=_own_length_um(cell),
        )
        index = instance.cell.cell_index()
        if index not in waveguides_of_cell:
            waveguides_of_cell[index] = _waveguides_of(layout, cell)
        waveguides[name] = waveguides_of_cell[index]
    own_shapes = _own_shapes(file_key, layout.dkcells[tops[0].cell_index()])
    if own_shapes is not None:
        schematic.add_instance(
            OWN_SHAPES_INSTANCE, Instance(component=own_shapes), Placement(x=0, y=0)
        )
    _check_against_the_file(gds_file, declarations, cells, own_shapes is not None)
    for net_name, (first, second) in _in_the_declared_order(
        declarations,
        _nets_of_netlist(gds_file, netlist_file, ports_by_instance, _Light(cells, declarations)),
    ):
        schematic.add_net(Net(p1=first, p2=second, name=net_name))
    nets = [(str(net.p1), str(net.p2)) for net in schematic.nets]
    _check_the_technology(gds_file, nets, waveguides)
    derived = derive_tables(cells, declarations, nets)
    light = _Light(cells, declarations)
    return GdsCircuit(
        schematic,
        derived,
        GdsDescription(
            gds_file=gds_file,
            netlist_file=netlist_file,
            instances_by_kind=dict(Counter(cell.kind for cell in cells.values())),
            own_shapes=own_shapes is not None,
            own_texts=_own_texts(layout.dkcells[tops[0].cell_index()]),
            nets=len(nets),
            nets_without_a_direction=sum(light.says(list(net)) is None for net in nets),
            facts=derived.facts,
        ),
        warnings=_cells_without_a_waveguide(nets, cells, waveguides),
    )


@dataclass(frozen=True)
class _Waveguides:
    """What a cell says of its ports and whether it draws on the router's layer."""

    #: port -> (port type, width in um, (layer, datatype))
    ports: Mapping[str, tuple[str, float, tuple[int, int]]]
    draws_on_the_layer: bool


def why_not_joined(port_type: str, width: float, layer: tuple[int, int]) -> str | None:
    """Why the router joins no net at a port of this type, width (um) and layer; None when it
    does.

    The one place of the rule: the router joins optical ports with a
    waveguide `_WIDTH_UM` wide on `_LAYER`. The reader refuses a net by
    it (`_check_the_technology`), the page offers the kinds of the PDK
    by it (`ui/pdk_kinds.py`) and refuses a net at a port by it
    (`ui/circuit_data.py`).
    """
    if port_type != "optical":
        return f"a port of the type '{port_type}'"
    if layer != _LAYER or not math.isclose(width, _WIDTH_UM, abs_tol=_WIDTH_TOLERANCE_UM):
        return f"{width:g} um on layer {layer[0]}/{layer[1]}"
    return None


def what_the_router_joins() -> str:
    """The rule of `why_not_joined` in words, as every sentence about a port says it."""
    return (
        f"the router joins optical ports {_WIDTH_UM:g} um wide on layer "
        f"{_LAYER[0]}/{_LAYER[1]} and no others"
    )


def ports_of(layout: kf.KCLayout, cell: kf.DKCell) -> dict[str, tuple[str, float, tuple[int, int]]]:
    """Port of `cell` -> (port type, width in um, (layer, datatype)), as `why_not_joined` asks."""
    ports = {}
    for port in cell.ports:
        info = layout.get_info(port.layer)
        ports[str(port.name)] = (
            str(port.port_type),
            float(port.width),
            (info.layer, info.datatype),
        )
    return ports


def _waveguides_of(layout: kf.KCLayout, cell: kf.DKCell) -> _Waveguides:
    ports = ports_of(layout, cell)
    layer = layout.layout.find_layer(*_LAYER)
    return _Waveguides(
        ports=ports,
        draws_on_the_layer=layer is not None and not cell.kdb_cell.begin_shapes_rec(layer).at_end(),
    )


def _check_the_technology(
    gds_file: Path, nets: Iterable[tuple[str, str]], waveguides: Mapping[str, _Waveguides]
) -> None:
    """Refuse a net that ends at a port the router's waveguide does not fit.

    The router joins optical ports with a waveguide `_WIDTH_UM` wide on
    `_LAYER`. A net at a port of another type, width or layer would be
    drawn all the same and reported as fine, so it is refused here,
    where it is first seen. Only the port is asked: a cell whose port
    fits and that draws on further layers the router does not take as
    obstacles (`routing_layers.py`) passes.
    """
    other = []
    for end in dict.fromkeys(end for net in nets for end in net):
        instance, port = end.split(",")
        if why := why_not_joined(*waveguides[instance].ports[port]):
            other.append(f"{end} ({why})")
    if other:
        more = f", and {len(other) - _PORTS_NAMED} more" if len(other) > _PORTS_NAMED else ""
        raise CircuitError(
            f"{gds_file}: {what_the_router_joins()}, and {len(other)} port(s) of the nets "
            f"are not such a port: {', '.join(other[:_PORTS_NAMED])}{more}"
        )


def _cells_without_a_waveguide(
    nets: Iterable[tuple[str, str]],
    cells: Mapping[str, CellOfFile],
    waveguides: Mapping[str, _Waveguides],
) -> tuple[str, ...]:
    """A warning per kind on a net whose cell draws nothing on the router's layer."""
    kinds = dict.fromkeys(
        cells[instance].kind
        for instance in dict.fromkeys(end.split(",")[0] for net in nets for end in net)
        if not waveguides[instance].draws_on_the_layer
    )
    return tuple(
        f"the cell of the kind '{kind}' has no shape on layer {_LAYER[0]}/{_LAYER[1]}, the "
        "layer of the router's waveguides: the router takes as obstacles only shapes on that "
        "layer and on the heater and metal layers, check that it sees this component"
        for kind in kinds
    )


def netlist_to_fill_in(gds_file: Path) -> str:
    """A netlist for `gds_file` in which every port is an open end, for the user to join.

    The netlist is read back with the file before it is returned
    (`circuit_of_gds`, so the generic PDK is activated and the cells of
    the file are registered): a file the reader refuses gets no netlist.

    Raises:
        CircuitError: what `circuit_of_gds` raises for the file; the top
            cell places no instance; a name of an instance or of a port
            is one a SPICE netlist does not hold.
    """
    text = _netlist_of_open_ends(gds_file)
    with tempfile.TemporaryDirectory() as folder:
        trial = Path(folder) / gds_file.with_suffix(".cir").name
        trial.write_text(text, encoding="utf-8")
        try:
            nets = circuit_of_gds(gds_file, trial, Declarations()).schematic.nets
        except CircuitError as error:
            if str(trial) not in str(error):
                raise
            said = str(error).replace(f"{trial}: ", "").replace(str(trial), "the netlist")
            raise _no_netlist_for(gds_file, f"read back, the netlist is refused: {said}") from error
    if nets:
        raise _no_netlist_for(gds_file, f"read back, {len(nets)} of its open ends are joined")
    return text


def _no_netlist_for(gds_file: Path, why: str) -> CircuitError:
    return CircuitError(
        f"{gds_file}: no netlist can be printed for it. A name of an instance or of a port "
        f"is one a SPICE netlist does not hold ({why})"
    )


def _netlist_of_open_ends(gds_file: Path) -> str:
    """The text of `netlist_to_fill_in`, of a file that is not checked."""
    subcircuits: dict[int, tuple[str, tuple[str, ...]]] = {}  # cell -> its name here, its ports
    taken = {"TOP"}  # SPICE does not tell upper case from lower case
    lines: list[str] = []
    open_ends: list[str] = []
    with _layout_of(gds_file) as layout:
        for instance in (instance for top in layout.top_kcells() for instance in top.insts):
            index = instance.cell.cell_index()
            if index not in subcircuits:
                cell = layout.dkcells[index]
                name = _not_taken(str(kind_of(cell) or cell.name), taken)
                subcircuits[index] = (name, tuple(str(port.name) for port in cell.ports))
            name, ports = subcircuits[index]
            instance_name = name_of_instance(instance.instance)
            nets = [_not_taken(f"{instance_name}_{port}", taken) for port in ports]
            open_ends += nets
            lines.append(" ".join([f"X{spice_word(instance_name)}", *map(spice_word, nets), name]))
    if not lines:
        raise CircuitError(f"{gds_file}: its top cell places no instance, so no port can be joined")
    text = [
        f"* The nets of {gds_file.name}, to fill in. Every port has a net of its own here,",
        "* which makes it an open end. To join two ports, give both the same net name.",
        (
            f"* The router joins optical ports {_WIDTH_UM:g} um wide on layer "
            f"{_LAYER[0]}/{_LAYER[1]}; leave the other"
        ),
        "* ports (electrical, vertical) as they are. The names under `.subckt top` are the",
        "* open ends; the name of a joined net may stay there or be taken out.",
    ]
    for name, ports in subcircuits.values():
        text += [" ".join([".subckt", name, *ports]), ".ends"]
    text.append(".subckt top")
    pins = [spice_word(net) for net in open_ends]
    text += ["+ " + " ".join(pins[at : at + 6]) for at in range(0, len(pins), 6)]
    return "\n".join([*text, *lines, ".ends", ""])


def spice_word(name: str) -> str:
    """`name` as a netlist holds it: as it is, or in quotes when it is no word of the reader.

    For the name of an instance (after the `X`) and of a net. The name
    of a cell at the end of an instance line is not written so: the
    reader keeps the quotes there. A name that holds a quote or a
    backslash itself is not read back as it is; `netlist_to_fill_in`
    finds that when it reads its netlist back.
    """
    return name if _is_a_word(name) else f"'{name}'"


def _is_a_word(name: str) -> bool:
    return bool(name) and all(
        (sign.isascii() and sign.isalnum()) or sign in _SIGNS_OF_A_WORD for sign in name
    )


def _name_to_quote(netlist_file: Path, error: RuntimeError) -> str:
    """What to write, when the line the reader failed at names an instance that needs quotes.

    The reader ends such a name at the first character it takes for no
    part of a word and counts the rest as a net, so its own message
    speaks of a pin count. Empty when the line is no such line.
    """
    at = _LINE_OF_AN_ERROR.search(str(error))
    lines = netlist_file.read_text(encoding="utf-8", errors="replace").splitlines()
    if at is None or not 1 <= int(at.group(1)) <= len(lines):
        return ""
    words = lines[int(at.group(1)) - 1].split()
    if not words or words[0][0] not in "Xx" or len(words[0]) == 1:
        return ""
    name = words[0][1:]
    if _is_a_word(name) or "'" in name or '"' in name:
        return ""
    return (
        f". Line {at.group(1)} names the instance '{name}', and a name with a character "
        f"other than letters, digits and {_SIGNS_OF_A_WORD} is written in quotes: X'{name}'"
    )


def _not_taken(name: str, taken: set[str]) -> str:
    """`name`, or `name_<n>` when a name of the netlist already reads the same; enters it."""
    free, number = name, 1
    while free.upper() in taken:
        number += 1
        free = f"{name}_{number}"
    taken.add(free.upper())
    return free


def _own_length_um(cell: kf.DKCell) -> float | None:
    """`length` of the cell's `info`, when it is a number of 0 or more."""
    length = cell.info.model_dump().get("length")
    if isinstance(length, bool) or not isinstance(length, (int, float)):
        return None
    return float(length) if math.isfinite(length) and length >= 0 else None


def _check_against_the_file(
    gds_file: Path, declarations: Declarations, cells: Mapping[str, CellOfFile], own_shapes: bool
) -> None:
    """Every kind, instance and port the `.toml` names is one of the GDS, and can be meant."""
    kinds = sorted({cell.kind for cell in cells.values()})
    for kind, entry in declarations.kinds.items():
        of_kind = {name: cell for name, cell in cells.items() if cell.kind == kind}
        if not of_kind:
            raise CircuitError(
                f"{declarations.file}: {header(KINDS, kind)}: '{gds_file.name}' has no "
                f"component of the kind '{kind}'; its kinds are {', '.join(kinds)}"
            )
        if entry.input_ports is not None:
            _check_the_input_ports(gds_file, declarations.file, kind, entry.input_ports, of_kind)
    for name in declarations.instances:
        if name in cells:
            continue
        where = f"{declarations.file}: {header(INSTANCES, name)}"
        if own_shapes and name == OWN_SHAPES_INSTANCE:
            raise CircuitError(
                f"{where}: '{name}' is what the top cell of '{gds_file.name}' draws itself "
                "and no component; it takes no entry"
            )
        # the netlist is matched without regard to case, this file is not
        close = [known for known in cells if known.lower() == name.lower()] or (
            difflib.get_close_matches(name, cells, n=3, cutoff=0.6)
        )
        known = f"did you mean {', '.join(close)}?" if close else f"it has {_some(cells)}"
        raise CircuitError(f"{where}: '{gds_file.name}' has no instance '{name}'; {known}")


def _check_the_input_ports(
    gds_file: Path,
    toml_file: Path | None,
    kind: str,
    input_ports: tuple[str, ...],
    of_kind: Mapping[str, CellOfFile],
) -> None:
    """The input ports declared for a kind fit every component of that kind in the file."""
    where = f"{toml_file}: {header(KINDS, kind)} input_ports"
    first_name, first = next(iter(of_kind.items()))
    for name, cell in of_kind.items():
        if cell.optical_ports != first.optical_ports:
            # one name stands for cells of several shapes (`mzi`: the 1x1 and the 2x2)
            raise CircuitError(
                f"{where}: the components of the kind '{kind}' in '{gds_file.name}' do not "
                f"all have the same optical ports ('{first_name}': {_ports(first)}; "
                f"'{name}': {_ports(cell)}), so one entry cannot name the input ports of both"
            )
    for port in input_ports:
        if port not in first.optical_ports:
            raise CircuitError(
                f"{where}: '{port}' is not an optical port of the kind '{kind}' in "
                f"'{gds_file.name}', which has {_ports(first)}"
            )
    if input_ports and len(input_ports) == len(first.optical_ports):
        raise CircuitError(
            f"{where}: every optical port of the kind '{kind}' is named, so the light "
            "could not leave it; an end of the circuit (a coupler) is written "
            "input_ports = []"
        )


def _ports(cell: CellOfFile) -> str:
    return ", ".join(sorted(cell.optical_ports)) or "none"


def _some(names: Iterable[str], count: int = 8) -> str:
    """The first names of a list, and how many more there are."""
    listed = list(names)
    more = f" and {len(listed) - count} more" if len(listed) > count else ""
    return ", ".join(listed[:count]) + more


@dataclass(frozen=True)
class _Light:
    """What says which way the light goes through a net of one file.

    The rules are those of the path-length graph, asked in its order: the
    node types of the two instances
    (`path_length_graph.source_is_first_by_node_type`), then the sides of
    the two ports (`port_roles.source_is_first`). The graph is built from
    the tables this reader returns, so it finds the same direction.
    """

    cells: Mapping[str, CellOfFile]
    declarations: Declarations

    def along(self, ends: list[str]) -> tuple[str, str]:
        """The two ends of a net, the one the light leaves by first."""
        first, second = ends
        # undecided, the netlist's order stands
        return (second, first) if self.says(ends) is False else (first, second)

    def says(self, ends: list[str]) -> bool | None:
        """Whether the light leaves the net by its first end; None when nothing decides it."""
        first, second = ends
        (first_instance, first_port), (second_instance, second_port) = (
            first.split(","),
            second.split(","),
        )
        as_written = source_is_first_by_node_type(
            self._node_type(first_instance), self._node_type(second_instance)
        )
        if as_written is None:
            as_written = source_is_first(
                self._role(first_instance, first_port), self._role(second_instance, second_port)
            )
        return as_written

    def _node_type(self, instance: str) -> NodeType:
        declared = self.declarations.instances.get(instance)
        if declared is None or declared.node_type is None:
            return NodeType.GATE  # as the graph takes an instance without a type
        return NodeType(declared.node_type)

    def _role(self, instance: str, port: str) -> str | None:
        """The side of a port, as the tables of the circuit say it (`derived_tables.port_side`)."""
        return port_side(self.cells[instance], port, self.declarations)


def _registered_cell(gds_file: Path, file_key: str, cell: kf.DKCell) -> str:
    """The name under which the active PDK builds a copy of `cell`; registers it once.

    The name is the kind of the component (the function that built the
    cell), then a key of the file's content and of the cell's name: the
    parts of the flow that tell a kind by the start of the name (a heater)
    still do, and the same cell of the same file is one cell however often
    the file is read.
    """
    kind = kind_of(cell)
    if not kind:
        raise CircuitError(
            f"{gds_file}: the cell '{cell.name}' does not say which gdsfactory function "
            "built it; only a GDS written by gdsfactory is read"
        )
    cell_key = hashlib.sha1(str(cell.name).encode(), usedforsecurity=False).hexdigest()[:8]
    return _register(f"{kind}_gds_{file_key}_{cell_key}", cell, whole=True)


def kind_of(cell: kf.DKCell) -> str | None:
    """The kind of the component `cell` is: the gdsfactory function that built it; None when
    the cell does not say.

    A cell gdsfactory built says it itself. A copy this module made of a
    cell of a file (`_flat_copy`) is built by no function, and gdsfactory
    would take an instance of a cell that names one by that function and
    not by the cell; such a copy says the kind of the cell it copies in
    its `info`, which is written with it, so a circuit read from a GDS
    can be written as a GDS and read again (issue 269).
    """
    kind = getattr(cell, "function_name", None) or cell.info.get(_KIND_OF_THE_COPIED)
    return str(kind) if kind else None


def _settings_of(cell: kf.DKCell) -> Mapping[str, Setting]:
    """The settings `cell` was built with, or those of the cell it is a copy of (`kind_of`)."""
    if getattr(cell, "function_name", None):
        settings: Mapping[str, Setting] = cell.settings.model_dump()
        return settings
    return cast("Mapping[str, Setting]", cell.info.get(_SETTINGS_OF_THE_COPIED) or {})


def _own_shapes(file_key: str, top: kf.DKCell) -> str | None:
    """The registered name of a cell with what the top cell draws itself; None when nothing.

    A frame, a marker or a waveguide drawn in the top cell is no component
    and no net, and it is part of the layout: the result has to hold it,
    and the router keeps clear of it where it is on a layer the router
    takes obstacles from (`routing_layers.py`). It becomes one more
    instance, without ports, at the origin. Texts are not copied, so a
    top cell that holds texts only draws nothing.
    """
    layout = top.kcl.layout
    if all(kdb.Region(top.kdb_cell.shapes(index)).is_empty() for index in layout.layer_indexes()):
        return None
    return _register(f"{_OWN_SHAPES_CELL}{file_key}", top, whole=False)


def _own_texts(top: kf.DKCell) -> int:
    """How many texts `top` holds itself, on every layer."""
    return sum(
        1
        for index in top.kcl.layout.layer_indexes()
        for _ in top.kdb_cell.shapes(index).each(kdb.Shapes.STexts)
    )


def is_own_shapes(cell_name: str) -> bool:
    """Whether the cell of this name holds what a top cell of a GDS draws itself
    (`_own_shapes`), and is no component."""
    return cell_name.startswith(_OWN_SHAPES_CELL)


def is_copy_of_a_cell_of_a_file(cell_name: str) -> bool:
    """Whether a cell of the active layout is a copy this module made of a cell of a GDS."""
    return cell_name in _COPIES


def _register(name: str, cell: kf.DKCell, *, whole: bool) -> str:
    """Register a copy of `cell` with the active PDK under `name`, and return `name`.

    The copy is made once for a name and used again as long as it lives
    (gdsfactory's `clear_cache` destroys it). The entry of the PDK holds
    no copy of its own: it looks the copy up in `_COPIES`, so a copy that
    was made anew is the one every schematic gets.
    """
    copy = _COPIES.get(name)
    if copy is None or copy.kdb_cell._destroyed():
        _COPIES[name] = _flat_copy(name, cell, whole=whole)
    gf.get_active_pdk().cells[name] = functools.partial(_COPIES.__getitem__, name)
    return name


def _flat_copy(name: str, cell: kf.DKCell, *, whole: bool) -> gf.Component:
    """A cell of the active layout with the shapes of `cell` on every layer, and its ports.

    `whole` takes the shapes of the cells inside `cell` too, flat: copied
    as cells, a cell of the file and the cell a PDK builds later under the
    same name are one cell, and that build fails (measured on 2026-12-10
    with `mzi`). Without `whole` only what `cell` draws itself is taken,
    and no port. Texts are not copied.
    """
    source = cell.kcl
    copy = gf.Component(name)
    to_target = kdb.ICplxTrans(source.dbu / copy.kcl.dbu)
    for layer_index in source.layout.layer_indexes():
        info = source.layout.get_info(layer_index)
        shapes = kdb.Region(
            source.layout.begin_shapes(cell.cell_index(), layer_index)
            if whole
            else cell.kdb_cell.shapes(layer_index)
        )
        if shapes.is_empty():
            continue
        target_index = copy.kcl.layout.layer(info.layer, info.datatype)
        copy.shapes(target_index).insert(shapes.transformed(to_target))
    for port in cell.ports if whole else ():
        info = source.layout.get_info(port.layer)
        copied = copy.add_port(
            name=str(port.name),
            center=(port.center[0], port.center[1]),
            width=port.width,
            orientation=port.orientation,
            layer=(info.layer, info.datatype),
            port_type=port.port_type,
        )
        copied.info.update(port.info.model_dump())
    copy.info.update(cell.info.model_dump())
    if whole:
        copy.info[_KIND_OF_THE_COPIED] = kind_of(cell)
        copy.info[_SETTINGS_OF_THE_COPIED] = _settings_of(cell)
    copy.lock()
    return copy


def placement_of_transformation(trans: kdb.DCplxTrans, cell_left_um: float) -> Placement:
    """The placement that `records.layout_from_schematic` turns into `trans`.

    Without a mirror the two say the same. With one, KLayout mirrors at
    the x axis and then turns, while the placement mirrors at the y axis
    and then turns, which differs by half a turn; and the mirror of a
    reference in the installed gdsfactory (kfactory's `dmirror`) moves
    it by twice the left edge of its cell besides, so the placement's
    place is the transformation's place with that taken back.

    The one place that knows this: the reader of a GDS turns every
    reference of the file into a placement with it, and the local page
    a component the user turned or mirrored (`ui/placing.py`).
    """
    if not trans.is_mirror():
        return Placement(x=trans.disp.x, y=trans.disp.y, rotation=trans.angle % 360.0)
    rotation = (trans.angle - 180.0) % 360.0
    turn = math.radians(rotation)
    return Placement(
        x=trans.disp.x + 2.0 * cell_left_um * math.cos(turn),
        y=trans.disp.y + 2.0 * cell_left_um * math.sin(turn),
        rotation=rotation,
        mirror=True,
    )


def _activate_the_pdk() -> None:
    """Activate the generic PDK, the one the flow routes with.

    The copies are registered with the active PDK, and a circuit read from
    a GDS imports no module that would activate one. Which PDK a GDS
    circuit is routed with becomes a choice with `--pdk` (note 0009,
    slice 6); until then it is this one, whatever was active before.
    """
    from gdsfactory.gpdk import get_generic_pdk

    get_generic_pdk().activate()


def _nets_of_netlist(
    gds_file: Path,
    netlist_file: Path,
    ports_by_instance: dict[str, tuple[str, ...]],
    light: _Light,
) -> list[tuple[str, tuple[str, str]]]:
    """The nets of the netlist's top circuit: name, and its two `instance,port`.

    Order and direction are what the flow reads from a schematic (note
    0009, section 6). The nets are in the order in which they first
    appear on the instance lines, top to bottom and left to right. A net
    points from the port the light leaves by to the port it enters by
    (`_Light`); where nothing says, or the same is said of both ends, it
    starts at the end the netlist names first.
    """
    netlist = kdb.Netlist()
    try:
        netlist.read(str(netlist_file), kdb.NetlistSpiceReader())
    except RuntimeError as error:
        raise CircuitError(
            f"{netlist_file}: cannot be read as a SPICE netlist: {error}"
            f"{_name_to_quote(netlist_file, error)}"
        ) from error
    top = _top_circuit(netlist_file, netlist)
    instance_of = _by_capitals(gds_file, "instance", ports_by_instance)
    pins = {pin.name() for pin in top.each_pin()}
    found: list[tuple[tuple[int, int], str, tuple[str, str]]] = []
    for net in top.each_net():
        ends: list[str] = []
        # the instance lines are numbered in file order, the ports of a line from the left
        in_file_order = sorted(
            net.each_subcircuit_pin(), key=lambda end: (end.subcircuit().id(), end.pin().id())
        )
        for end in in_file_order:
            written = end.subcircuit().name
            instance = instance_of.get(written)
            if instance is None:
                raise CircuitError(
                    f"{netlist_file}: instance '{written}' is not an instance of the GDS"
                )
            port_of = _by_capitals(gds_file, f"port of '{instance}'", ports_by_instance[instance])
            port = port_of.get(end.pin().name())
            if port is None and _is_undeclared(end.subcircuit().circuit_ref()):
                raise CircuitError(
                    f"{netlist_file}: the cell '{end.subcircuit().circuit_ref().name}' of "
                    f"instance '{instance}' has no `.subckt` line; that line gives the order "
                    f"of its ports ({', '.join(ports_by_instance[instance])})"
                )
            if port is None:
                raise CircuitError(
                    f"{netlist_file}: '{end.pin().name()}' is not a port of instance "
                    f"'{instance}', which has {', '.join(ports_by_instance[instance])}"
                )
            ends.append(f"{instance},{port}")
        if len(ends) == 2:
            first_seen = (in_file_order[0].subcircuit().id(), in_file_order[0].pin().id())
            found.append((first_seen, str(net.name), light.along(ends)))
        elif not (len(ends) <= 1 and net.name in pins):
            raise CircuitError(
                f"{netlist_file}: net '{net.name}' connects {len(ends)} ports "
                f"({', '.join(ends) or 'none'}); a net is two ports, and an open end is a "
                f"pin of the circuit '{top.name}'"
            )
    return [(name, ends) for _first_seen, name, ends in sorted(found)]


def _in_the_declared_order(
    declarations: Declarations, nets: list[tuple[str, tuple[str, str]]]
) -> list[tuple[str, tuple[str, str]]]:
    """`nets` in the order `[nets] order` of the `.toml` gives; as they are when it gives none.

    A netlist can only say the orders that follow its lines
    (`_nets_of_netlist`), and nets of one depth are routed in the order
    they are declared in. A circuit whose order is another one, as a
    Python circuit saved as a GDS, says it in the `.toml` (issue 268).
    A net that `order` names has its name as `order` writes it, capitals
    and small letters as they are there; the netlist gives every name
    in capitals.

    Raises:
        CircuitError: `order` names what is no net of two ports of the
            netlist, or leaves one out.
    """
    order = declarations.net_order
    if order is None:
        return nets
    by_capitals = {name.upper(): (name, ends) for name, ends in nets}
    where = f"{declarations.file}: [{NETS}] order"
    for name in order:
        if name.upper() not in by_capitals:
            raise CircuitError(
                f"{where} names '{name}', which is no net of two ports of the netlist; "
                f"its nets are {_some(name for name, _ends in nets)}"
            )
    left_out = sorted(set(by_capitals) - {name.upper() for name in order})
    if left_out:
        raise CircuitError(
            f"{where} leaves out {_some(left_out)}; it names every net of two ports of "
            f"the netlist once ({len(order)} of {len(nets)} named)"
        )
    # the name as `order` writes it: a netlist does not tell upper case from lower case
    return [(name, by_capitals[name.upper()][1]) for name in order]


def _is_undeclared(circuit: kdb.Circuit) -> bool:
    """Whether the netlist only uses `circuit`: the reader then numbers its pins from 1."""
    names = [pin.name() for pin in circuit.each_pin()]
    return names == [str(number) for number in range(1, len(names) + 1)]


def _top_circuit(netlist_file: Path, netlist: kdb.Netlist) -> kdb.Circuit:
    """The one circuit of the netlist that holds instances and is no part of another."""
    tops = [
        circuit
        for circuit in netlist.each_circuit_top_down()
        if not list(circuit.each_parent()) and list(circuit.each_subcircuit())
    ]
    if len(tops) != 1:
        names = ", ".join(circuit.name for circuit in tops) or "none"
        raise CircuitError(
            f"{netlist_file}: the netlist needs one top circuit with instances, found {names}"
        )
    return tops[0]


def _by_capitals(gds_file: Path, what: str, names: Iterable[str]) -> dict[str, str]:
    """`names` by their spelling in capitals, as the netlist reader hands names out."""
    by_capitals: dict[str, str] = {}
    for name in names:
        other = by_capitals.setdefault(name.upper(), name)
        if other != name:
            raise CircuitError(
                f"{gds_file}: it has '{other}' and '{name}' ({what}), which a SPICE "
                "netlist cannot tell apart"
            )
    return by_capitals

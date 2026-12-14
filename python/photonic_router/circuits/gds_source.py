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
the light by the kinds of the two components.

SPICE does not tell upper case from lower case, and the reader used
(KLayout's) hands out every name in capitals. Names of the netlist are
therefore matched to the instances and ports of the GDS without regard
to case.
"""

from __future__ import annotations

import functools
import hashlib
import math
from collections.abc import Iterable
from pathlib import Path

import gdsfactory as gf
import kfactory as kf
import klayout.db as kdb
from gdsfactory.schematic import Instance, Net, Placement, Schematic

from photonic_router.circuit_error import CircuitError
from photonic_router.port_roles import (
    OPTICAL_PORTS_BY_COMPONENT,
    component_port_role,
    source_is_first,
)

#: how far the scale of an instance may be from 1 and still be no scale
_SCALE_TOLERANCE = 1e-9

#: the copies made so far, by the name they are registered under (`_register`).
#: This is the one place that holds them: the entry of a PDK is a function
#: that looks the copy up here.
_COPIES: dict[str, gf.Component] = {}

#: the name of the instance that carries what the top cell draws itself (`_own_shapes`)
OWN_SHAPES_INSTANCE = "shapes_of_the_top_cell"


def schematic_of_gds(gds_file: Path, netlist_file: Path) -> Schematic:
    """The circuit of `gds_file` with the nets of `netlist_file`.

    The generic PDK of gdsfactory is activated, in place of a PDK the
    caller had active, and the cells of the file are registered with it
    (`_registered_cell`).

    Raises:
        CircuitError: the GDS cannot be read or has not one top cell; an
            instance is an array or is scaled, two have one name, or one
            has the name of `OWN_SHAPES_INSTANCE`; a cell does
            not say which gdsfactory function built it; the netlist
            cannot be read, names an instance or a port the GDS does not
            have, or holds a net that is not two ports (and no pin of the
            top circuit).
    """
    _activate_the_pdk()
    # A layout of its own: read into gdsfactory's layout, a cell of the file
    # and the cell a PDK builds under the same name would be one cell.
    layout = kf.KCLayout(f"photonic_router_gds_source_{id(object())}")
    try:
        try:
            layout.read(gds_file)
        except RuntimeError as error:
            raise CircuitError(f"{gds_file}: cannot be read as a layout: {error}") from error
        return _schematic(gds_file, netlist_file, layout)
    finally:
        layout.delete()


def _schematic(gds_file: Path, netlist_file: Path, layout: kf.KCLayout) -> Schematic:
    tops = layout.top_kcells()
    if len(tops) != 1:
        names = ", ".join(sorted(str(cell.name) for cell in tops)) or "none"
        raise CircuitError(f"{gds_file}: a circuit is one top cell, the file has {names}")
    file_key = hashlib.sha1(gds_file.read_bytes(), usedforsecurity=False).hexdigest()[:8]
    schematic = Schematic()
    ports_by_instance: dict[str, tuple[str, ...]] = {}
    kind_by_instance: dict[str, str | None] = {}
    for instance in tops[0].insts:
        trans = instance.dcplx_trans
        cell = layout.dkcells[instance.cell.cell_index()]
        # an instance the file gives no name has the name kfactory makes of its cell and place
        name = str(instance.name)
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
        schematic.add_instance(
            name,
            Instance(component=_registered_cell(gds_file, file_key, cell)),
            _placement(trans, cell.dbbox().left),
        )
        ports_by_instance[name] = tuple(str(port.name) for port in cell.ports)
        kind_by_instance[name] = _kind_with_known_ports(cell)
    own_shapes = _own_shapes(file_key, layout.dkcells[tops[0].cell_index()])
    if own_shapes is not None:
        schematic.add_instance(
            OWN_SHAPES_INSTANCE, Instance(component=own_shapes), Placement(x=0, y=0)
        )
    for net_name, (first, second) in _nets_of_netlist(
        gds_file, netlist_file, ports_by_instance, kind_by_instance
    ):
        schematic.add_net(Net(p1=first, p2=second, name=net_name))
    return schematic


def _registered_cell(gds_file: Path, file_key: str, cell: kf.DKCell) -> str:
    """The name under which the active PDK builds a copy of `cell`; registers it once.

    The name is the kind of the component (the function that built the
    cell), then a key of the file's content and of the cell's name: the
    parts of the flow that tell a kind by the start of the name (a heater)
    still do, and the same cell of the same file is one cell however often
    the file is read.
    """
    kind = getattr(cell, "function_name", None)
    if not kind:
        raise CircuitError(
            f"{gds_file}: the cell '{cell.name}' does not say which gdsfactory function "
            "built it; only a GDS written by gdsfactory is read"
        )
    cell_key = hashlib.sha1(str(cell.name).encode(), usedforsecurity=False).hexdigest()[:8]
    return _register(f"{kind}_gds_{file_key}_{cell_key}", cell, whole=True)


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
    return _register(f"top_cell_shapes_gds_{file_key}", top, whole=False)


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
    copy.lock()
    return copy


def _placement(trans: kdb.DCplxTrans, cell_left_um: float) -> Placement:
    """The placement that `records.layout_from_schematic` turns into `trans`.

    Without a mirror the two say the same. With one, KLayout mirrors at
    the x axis and then turns, while the placement mirrors at the y axis
    and then turns, which differs by half a turn; and the mirror of a
    reference in the installed gdsfactory (kfactory's `dmirror`) moves
    it by twice the left edge of its cell besides, so the placement's
    place is the transformation's place with that taken back.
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
    kind_by_instance: dict[str, str | None],
) -> list[tuple[str, tuple[str, str]]]:
    """The nets of the netlist's top circuit: name, and its two `instance,port`.

    Order and direction are what the flow reads from a schematic (note
    0009, section 6). The nets are in the order in which they first
    appear on the instance lines, top to bottom and left to right. A net
    points from the port the light leaves by to the port it enters by,
    by the ports of its two kinds (`port_roles`); where the kinds say
    nothing, or the same of both ends, it starts at the end the netlist
    names first.
    """
    netlist = kdb.Netlist()
    try:
        netlist.read(str(netlist_file), kdb.NetlistSpiceReader())
    except RuntimeError as error:
        raise CircuitError(f"{netlist_file}: cannot be read as a SPICE netlist: {error}") from error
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
            found.append((first_seen, str(net.name), _along_the_light(ends, kind_by_instance)))
        elif not (len(ends) <= 1 and net.name in pins):
            raise CircuitError(
                f"{netlist_file}: net '{net.name}' connects {len(ends)} ports "
                f"({', '.join(ends) or 'none'}); a net is two ports, and an open end is a "
                f"pin of the circuit '{top.name}'"
            )
    return [(name, ends) for _first_seen, name, ends in sorted(found)]


def _kind_with_known_ports(cell: kf.DKCell) -> str | None:
    """The kind of a cell when its optical ports are those `port_roles` lists for the kind.

    The kind is the bare name of the function that built the cell, and one
    name stands for cells of several shapes: `mzi` is the 1x1 the table
    describes and the 2x2 whose `o2` is an input, and a cell of the user's
    own may be called `straight`. Only a cell with exactly the optical
    ports of the table's entry takes its roles from it.
    """
    kind = str(cell.function_name)
    optical = frozenset(str(port.name) for port in cell.ports if port.port_type == "optical")
    return kind if OPTICAL_PORTS_BY_COMPONENT.get(kind) == optical else None


def _along_the_light(ends: list[str], kind_by_instance: dict[str, str | None]) -> tuple[str, str]:
    """The two ends of a net, the one the light leaves by first."""
    first, second = ends
    roles = []
    for end in (first, second):
        instance, port = end.split(",")
        kind = kind_by_instance[instance]
        roles.append(None if kind is None else component_port_role(kind, port))
    # the rule is the one of the path-length graph; undecided, the netlist's order stands
    return (second, first) if source_is_first(roles[0], roles[1]) is False else (first, second)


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

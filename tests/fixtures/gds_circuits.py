"""A circuit written as a GDS and a SPICE netlist beside it, as a user of gdsfactory has it."""

from __future__ import annotations

from pathlib import Path

import kfactory as kf
import klayout.db as kdb
from gdsfactory.schematic import Instance, Placement, Schematic
from photonic_router.circuits.gds_source import spice_word
from photonic_router.gds.instance_names import NAME_PROPERTY, name_of_instance
from photonic_router.records.layout_from_schematic import layout_from_schematic


def write_gds_and_netlist(schematic: Schematic, gds_file: Path, top: str = "top") -> Path:
    """Write the placed, unrouted layout of `schematic` to `gds_file` and its nets to the
    `.cir` beside it; returns the netlist's path.

    A net keeps its name when it has one and is `net_<n>` otherwise. A
    port that no net connects gets a net of its own, which is a pin of
    the top circuit.
    """
    layout = layout_from_schematic(schematic)
    layout.write_gds(gds_file)
    net_of_port: dict[str, str] = {}
    for index, net in enumerate(schematic.nets):
        name = net.name or f"net_{index}"
        net_of_port[net.p1] = name
        net_of_port[net.p2] = name
    cells: dict[str, tuple[str, ...]] = {}
    lines: list[str] = []
    open_ends: list[str] = []
    for instance in layout.insts:
        ports = tuple(str(port.name) for port in instance.cell.ports)
        cell = f"cell_{len(cells)}" if instance.cell.name not in cells else ""
        cells.setdefault(instance.cell.name, (cell, *ports))
        nets = []
        for port in ports:
            key = f"{instance.name},{port}"
            if key not in net_of_port:
                net_of_port[key] = f"open_{instance.name}_{port}"
                open_ends.append(net_of_port[key])
            nets.append(net_of_port[key])
        lines.append(f"X{instance.name} {' '.join(nets)} {cells[instance.cell.name][0]}")
    text = [f"* nets of {gds_file.name}"]
    for cell, *ports in cells.values():
        text += [f".subckt {cell} {' '.join(ports)}", ".ends"]
    text.append(f".subckt {top}")
    for index in range(0, len(open_ends), 8):
        text.append("+ " + " ".join(open_ends[index : index + 8]))
    text += [*lines, ".ends", ""]
    netlist_file = gds_file.with_suffix(".cir")
    netlist_file.write_text("\n".join(text), encoding="utf-8")
    return netlist_file


def components_in_a_row(components: dict[str, str], pitch_um: float = 300.0) -> Schematic:
    """A schematic of `components` (instance name -> gdsfactory component), in a row, no nets."""
    schematic = Schematic()
    for index, (name, component) in enumerate(components.items()):
        schematic.add_instance(
            name, Instance(component=component), Placement(x=index * pitch_um, y=0)
        )
    return schematic


def remove_shapes(gds_file: Path, layer: tuple[int, int]) -> None:
    """Rewrite `gds_file` without any shape on `layer`; cells, ports and settings stay."""
    layout = kf.KCLayout(f"without_{layer[0]}_{layer[1]}_{abs(hash(str(gds_file)))}")
    layout.read(gds_file)
    index = layout.layout.find_layer(*layer)
    if index is not None:
        for cell in layout.layout.each_cell():
            cell.shapes(index).clear()
    layout.write(gds_file)


def remove_instance_names(gds_file: Path, only: tuple[str, ...] | None = None) -> dict[str, str]:
    """Rewrite `gds_file` with no instance of its top cell named (or none of `only`), as a
    file of a tool that names none, and the netlist beside it, when there is one, with the
    names the reader then gives.

    Returns the new name of each instance by its old one. Cells, ports
    and shapes stay. A name that is no word of a netlist (a minus sign,
    of a negative place) is written in quotes.
    """
    layout = kdb.Layout()
    layout.read(str(gds_file))
    renamed: dict[str, str] = {}
    for instance in layout.top_cell().each_inst():
        old = str(instance.property(NAME_PROPERTY))
        if only is not None and old not in only:
            continue
        instance.delete_property(NAME_PROPERTY)
        renamed[old] = name_of_instance(instance)
    layout.write(str(gds_file))
    netlist_file = gds_file.with_suffix(".cir")
    if not netlist_file.is_file():
        return renamed
    lines = netlist_file.read_text(encoding="utf-8").splitlines()
    for index, line in enumerate(lines):
        words = line.split()
        if words and words[0].startswith("X") and words[0][1:] in renamed:
            lines[index] = " ".join([f"X{spice_word(renamed[words[0][1:]])}", *words[1:]])
    netlist_file.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return renamed

"""A circuit as it is placed, drawn by KLayout to images.

`CircuitView` holds the unrouted layout of a circuit in a KLayout view
without a window and draws any part of it to a PNG. The nets are drawn
as straight lines from port to port on a layer of the view's own copy
of the layout. The same view answers what a page lists: the instances
with their boxes and the nets with their ends.
"""

from __future__ import annotations

import threading
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING

import klayout.db as kdb
import klayout.lay as lay

from photonic_router.circuit_error import CircuitContentError
from photonic_router.circuits import Circuit
from photonic_router.records.layout_from_schematic import layout_from_schematic

if TYPE_CHECKING:
    from kfactory import DInstance

#: The layer the lines of the nets are drawn on, in the view's copy of the
#: layout only; nothing is written with it. A number no layer map in use
#: here has.
NET_LINE_LAYER = (65000, 0)
_NET_LINE_COLOUR = 0xC0392B
_BACKGROUND = "#ffffff"
#: the share of the circuit's larger side left free around it when the whole circuit is shown
_MARGIN = 0.04
#: the smallest and the largest side of an image, in pixels
MIN_PIXELS, MAX_PIXELS = 16, 4096


@dataclass(frozen=True)
class Box:
    """A rectangle of the layout, in micrometres."""

    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def width(self) -> float:
        """The extent in x."""
        return self.x1 - self.x0

    @property
    def height(self) -> float:
        """The extent in y."""
        return self.y1 - self.y0

    def as_list(self) -> list[float]:
        """`[x0, y0, x1, y1]`, for a page."""
        return [self.x0, self.y0, self.x1, self.y1]

    def fitted(self, width: int, height: int) -> Box:
        """The smallest box around this one, with the same centre, that has the shape of an image.

        An image of `width` by `height` pixels shows the returned box with
        the same scale in x and y. A box without extent gets one
        micrometre of it.
        """
        box_width, box_height = max(self.width, 1.0), max(self.height, 1.0)
        scale = max(box_width / width, box_height / height)
        half_width, half_height = scale * width / 2, scale * height / 2
        centre_x, centre_y = (self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2
        return Box(
            centre_x - half_width,
            centre_y - half_height,
            centre_x + half_width,
            centre_y + half_height,
        )


@dataclass(frozen=True)
class PlacedInstance:
    """One instance of the circuit, for the list of a page."""

    name: str
    #: the component as the circuit names it
    component: str
    box: Box


@dataclass(frozen=True)
class NetLine:
    """One net of the circuit as the line between its two ports."""

    name: str
    #: the two ends as the circuit writes them, `<instance>,<port>`
    source: str
    target: str
    #: from the centre of the one port to the centre of the other
    line: Box


class CircuitView:
    """The placed layout of one circuit, and images of it.

    Drawing is serialized: a KLayout view is one object with one state
    (its size and its box), and a server asks from several threads.
    """

    def __init__(self, circuit: Circuit) -> None:
        self.name = circuit.name
        placed = layout_from_schematic(circuit.schematic)
        component_of = {
            name: str(instance.component)
            for name, instance in circuit.schematic.netlist.instances.items()
        }
        placed_instances = {instance.name: instance for instance in placed.insts}
        self.instances = tuple(
            PlacedInstance(name, component_of[name], _box(instance.dbbox()))
            for name, instance in sorted(placed_instances.items())
        )
        self.nets = tuple(
            NetLine(
                str(net.name),
                net.p1,
                net.p2,
                Box(
                    *_port_centre(placed_instances, str(net.name), net.p1),
                    *_port_centre(placed_instances, str(net.name), net.p2),
                ),
            )
            for net in circuit.schematic.nets
        )
        #: what the reader said about the circuit
        self.warnings = tuple(circuit.warnings)

        self._layout = kdb.Layout()
        self._layout.dbu = placed.kcl.dbu
        top = self._layout.create_cell(circuit.name)
        top.copy_tree(placed.kdb_cell)
        lines = self._layout.layer(*NET_LINE_LAYER)
        for net_line in self.nets:
            line = net_line.line
            top.shapes(lines).insert(
                kdb.DPath([kdb.DPoint(line.x0, line.y0), kdb.DPoint(line.x1, line.y1)], 0)
            )
        bounds = top.dbbox()
        margin = _MARGIN * max(bounds.width(), bounds.height(), 1.0)
        #: the box that shows the whole circuit with a margin
        self.box = Box(
            bounds.left - margin, bounds.bottom - margin, bounds.right + margin, bounds.top + margin
        )
        self._lock = threading.Lock()
        self._view = lay.LayoutView()
        self._view.show_layout(self._layout, False)
        self._view.max_hier()
        self._view.add_missing_layers()
        for name, value in (
            ("background-color", _BACKGROUND),
            ("grid-visible", "false"),
            ("text-visible", "false"),
        ):
            self._view.set_config(name, value)
        self._colour_the_net_lines()

    def _colour_the_net_lines(self) -> None:
        layers = self._view.begin_layers()
        while not layers.at_end():
            properties = layers.current()
            if (properties.source_layer, properties.source_datatype) == NET_LINE_LAYER:
                coloured = properties.dup()
                coloured.frame_color = coloured.fill_color = _NET_LINE_COLOUR
                self._view.set_layer_properties(layers, coloured)
            layers.next()

    def image(self, box: Box, width: int, height: int) -> tuple[bytes, Box]:
        """A PNG of `width` by `height` pixels around `box`, and the box it shows.

        The shown box is `box.fitted(width, height)`: the image has one
        scale. `width` and `height` are held between `MIN_PIXELS` and
        `MAX_PIXELS`.
        """
        width = min(max(int(width), MIN_PIXELS), MAX_PIXELS)
        height = min(max(int(height), MIN_PIXELS), MAX_PIXELS)
        shown = box.fitted(width, height)
        with self._lock:
            self._view.resize(width, height)
            self._view.zoom_box(kdb.DBox(shown.x0, shown.y0, shown.x1, shown.y1))
            png = self._view.get_pixels_with_options(width, height).to_png_data()
        return bytes(png), shown


def _box(box: kdb.DBox) -> Box:
    return Box(box.left, box.bottom, box.right, box.top)


def _port_centre(instances: Mapping[str, DInstance], net: str, end: str) -> tuple[float, float]:
    """The centre of the port `<instance>,<port>` at which the net `net` ends.

    Raises:
        CircuitContentError: the layout has no such port. The run refuses
            such a circuit with the same class; the page does not show
            one the run would not route.
    """
    instance_name, _, port_name = end.partition(",")
    instance = instances.get(instance_name)
    ports = {} if instance is None else {port.name: port for port in instance.ports}
    port = ports.get(port_name)
    if port is None:
        raise CircuitContentError(f"net {net}: the layout has no {end}")
    x, y = port.center
    return float(x), float(y)

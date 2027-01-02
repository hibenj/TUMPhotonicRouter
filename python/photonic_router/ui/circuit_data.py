"""A circuit as the page draws it: kinds, instances, nets.

The page draws the circuit itself and is sent data, not images:

- `kinds`: one entry per placed cell (a component with its settings):
  what it is called, its box, its outline and its ports, in the
  coordinates of the cell.
- `instances`: one entry per placed component: its name, its kind and
  where the kind is put (`x`, `y`, `angle`, `mirror`: mirrored at the x
  axis of the cell first, then turned, then moved). Moving a component
  on the page changes `x` and `y` and nothing else.
- `nets`: one entry per net: its name and its two ends, each
  `<instance>,<port>`. The page draws a net as the line between the two
  ports, which it places with the two entries above.

Lengths are in micrometres, angles in degrees, counter-clockwise. The
names of the fields are the format: `ui/page.html` reads them.

Needs nothing beyond the router's own dependencies.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, TypedDict

import klayout.db as kdb

from photonic_router.circuit_error import CircuitContentError
from photonic_router.circuits import Circuit
from photonic_router.circuits.gds_source import (
    is_own_shapes,
    kind_of,
    ports_of,
    what_the_router_joins,
    why_not_joined,
)
from photonic_router.records.layout_from_schematic import layout_from_schematic

if TYPE_CHECKING:
    from kfactory import DKCell

#: The outline of a kind follows its shapes this closely, in micrometres;
#: the next tolerance is taken when an outline has more points than
#: `MAX_OUTLINE_POINTS`, and the box of the kind when the last one has.
OUTLINE_TOLERANCES_UM = (0.1, 0.5, 2.0)
MAX_OUTLINE_POINTS = 2000
#: digits after the point of a micrometre that are sent: a nanometre
_DIGITS = 3


class Port(TypedDict):
    """A port of a kind, in the coordinates of its cell."""

    name: str
    x: float
    y: float
    #: the direction the port faces, in degrees
    angle: float
    #: why no net can end at it, in the reader's words (`gds_source.why_not_joined`: the
    #: rule and what this port is), for the page to say when it is pressed; None for a
    #: port the router joins
    not_joined: str | None


class Kind(TypedDict):
    """A placed cell: what every instance of it looks like."""

    #: what a component of this kind is called: the function that built it (`mmi2x2`), or the
    #: name of its cell when nothing says. The page names a kind by it and proposes the name
    #: of an added instance from it.
    named: str
    #: whether it is a component; not so what the top cell of a GDS draws itself (a frame),
    #: which the circuit carries as one instance: it is moved and removed, and not added
    component: bool
    #: left, bottom, right, top
    box: list[float]
    #: closed polygons, each a list of `[x, y]`
    outline: list[list[list[float]]]
    ports: list[Port]


class Instance(TypedDict):
    """A placed component."""

    name: str
    #: the component as the netlist names it (`mmi2x2`)
    component: str
    #: the key of its entry in `kinds`
    kind: str
    x: float
    y: float
    angle: float
    mirror: bool


Net = TypedDict("Net", {"name": str, "from": str, "to": str})


class CircuitData(TypedDict):
    """One circuit as the page draws it (see the module)."""

    name: str
    kinds: dict[str, Kind]
    instances: list[Instance]
    nets: list[Net]
    #: what the reader said about the circuit
    warnings: list[str]


def placed_boxes(data: CircuitData) -> list[tuple[float, float, float, float]]:
    """The box of every instance of `data` where it is placed: left, bottom, right, top.

    By the rule of the format: the box of the kind mirrored at the x axis
    of the cell, then turned, then moved.
    """
    boxes = []
    for instance in data["instances"]:
        left, bottom, right, top = data["kinds"][instance["kind"]]["box"]
        angle = math.radians(instance["angle"])
        cos, sin = math.cos(angle), math.sin(angle)
        flip = -1.0 if instance["mirror"] else 1.0
        corners = [
            (
                cos * x - sin * flip * y + instance["x"],
                sin * x + cos * flip * y + instance["y"],
            )
            for x, y in ((left, bottom), (right, bottom), (right, top), (left, top))
        ]
        xs, ys = [x for x, _y in corners], [y for _x, y in corners]
        boxes.append((min(xs), min(ys), max(xs), max(ys)))
    return boxes


def _um(value: float) -> float:
    return round(float(value), _DIGITS)


def _outline(cell: DKCell) -> list[list[list[float]]]:
    """The outline of `cell`: its shapes on every layer as one figure, holes filled.

    Smoothed by the first tolerance of `OUTLINE_TOLERANCES_UM` that leaves
    at most `MAX_OUTLINE_POINTS` points; the box of the cell when none does.
    """
    layout = cell.kcl.layout
    shapes = kdb.Region()
    for layer in layout.layer_indexes():
        shapes += kdb.Region(cell.kdb_cell.begin_shapes_rec(layer))
    filled = kdb.Region(
        [kdb.Polygon(list(polygon.each_point_hull())) for polygon in shapes.merged()]
    )
    filled.merge()
    dbu = layout.dbu
    for tolerance in OUTLINE_TOLERANCES_UM:
        smooth = filled.smoothed(round(tolerance / dbu))
        if sum(polygon.num_points() for polygon in smooth.each()) <= MAX_OUTLINE_POINTS:
            return [
                [[_um(point.x * dbu), _um(point.y * dbu)] for point in polygon.each_point_hull()]
                for polygon in smooth.each()
            ]
    box = cell.dbbox()
    return [
        [
            [_um(box.left), _um(box.bottom)],
            [_um(box.right), _um(box.bottom)],
            [_um(box.right), _um(box.top)],
            [_um(box.left), _um(box.top)],
        ]
    ]


def why_no_net(port_type: str, width: float, layer: tuple[int, int]) -> str | None:
    """Why no net ends at a port of this type, width (um) and layer, as a port says it to the
    page and the server to a change: the reader's rule and what this port is; None when a
    net can."""
    why = why_not_joined(port_type, width, layer)
    return None if why is None else f"{what_the_router_joins()}, and this is {why}"


def kind_data(cell: DKCell) -> Kind:
    """The cell `cell` as the page draws every instance of it."""
    box = cell.dbbox()
    joined = ports_of(cell.kcl, cell)
    return {
        "named": kind_of(cell) or str(cell.name),
        "component": not is_own_shapes(str(cell.name)),
        "box": [_um(box.left), _um(box.bottom), _um(box.right), _um(box.top)],
        "outline": _outline(cell),
        "ports": [
            {
                "name": str(port.name),
                "x": _um(port.center[0]),
                "y": _um(port.center[1]),
                "angle": _um(port.orientation),
                "not_joined": why_no_net(*joined[str(port.name)]),
            }
            for port in cell.ports
        ],
    }


def circuit_data(circuit: Circuit) -> CircuitData:
    """`circuit` as the page draws it: placed as its schematic says, not routed.

    Raises:
        CircuitContentError: a net ends at an instance or a port the
            layout does not have. The run refuses such a circuit with the
            same class; the page shows none the run would not route.
    """
    placed = layout_from_schematic(circuit.schematic)
    component_of = {
        name: str(instance.component)
        for name, instance in circuit.schematic.netlist.instances.items()
    }
    kinds: dict[str, Kind] = {}
    instances: list[Instance] = []
    ports_of: dict[str, set[str]] = {}
    for instance in sorted(placed.insts, key=lambda placed_instance: placed_instance.name):
        cell = instance.cell
        if cell.name not in kinds:
            kinds[cell.name] = kind_data(cell)
        where = instance.dcplx_trans
        instances.append(
            {
                "name": instance.name,
                "component": component_of[instance.name],
                "kind": cell.name,
                "x": _um(where.disp.x),
                "y": _um(where.disp.y),
                "angle": _um(where.angle),
                "mirror": bool(where.mirror),
            }
        )
        ports_of[instance.name] = {port["name"] for port in kinds[cell.name]["ports"]}
    nets: list[Net] = []
    for net in circuit.schematic.nets:
        for end in (net.p1, net.p2):
            instance_name, _, port_name = end.partition(",")
            if port_name not in ports_of.get(instance_name, ()):
                raise CircuitContentError(f"net {net.name}: the layout has no {end}")
        nets.append({"name": str(net.name), "from": net.p1, "to": net.p2})
    return {
        "name": circuit.name,
        "kinds": kinds,
        "instances": instances,
        "nets": nets,
        "warnings": list(circuit.warnings),
    }

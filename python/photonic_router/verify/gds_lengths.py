"""The length of every net, measured in a written GDS file.

Design note 0010, section 3.1. Nothing here reads a record of the router:
the file is read with KLayout, and the caller says which two ports a net
joins.

- The **view** of a file (`GdsFileView`): the merged polygons of the top
  cell on the route layer (the merge undoes the split at 4000 vertices),
  and the ports of the top cell's instances. The name of an instance is
  its property 0; the place of a port is the instance's transformation
  applied to the port in the cell's `kfactory:ports:N` meta information.
- The **polygon of a net** is the merged polygon that has a cap at each
  of the net's two ports: an edge across the waveguide whose mid-point is
  the port, to `CAP_TOLERANCE_DBU`.
- The **length** is the mean of the two side lengths,
  `(perimeter - cap - cap) / 2`. For a strip drawn with mitred joins and
  square ends this is the length of its centre line: at a vertex that
  turns by an angle t the outer side gains `w tan(t/2)` and the inner
  side loses the same. The vertices of the file are rounded to its grid,
  each on its own; the measure is off by what that rounding adds up to
  (up to 43 nm on a net of 18.6 mm with 36,619 points, note 0010,
  section 3.1a).

A net that cannot be measured this way is reported with the reason and
without a number. That includes a polygon that is more than one strip:
it has to have exactly two ends of the width of its caps (a stub that
ends at no port is a third), and its area has to be the area of a strip
of the measured length (a shape grown onto its side, or two runs that
touch, are not). A bump smaller than `AREA_TOLERANCE_UM` of length is
not seen by these two; a join cut by a mitre limit is not detected (the
realization draws none).
"""

from __future__ import annotations

import math
import sys
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import klayout.db as kdb

if TYPE_CHECKING:
    from gdsfactory.schematic import Schematic

#: how far the mid-point of a cap may lie from its port, in database units
#: per axis (the two are rounded to the grid independently)
CAP_TOLERANCE_DBU = 1.0

#: how far the two caps of a net, and any other end of its polygon, may
#: differ in length, in database units
CAP_LENGTH_TOLERANCE_DBU = 2.0

#: how far area by width may be from the measured length before the
#: polygon is taken for more than a strip: absolute in um, plus a part of
#: the length (area by width is off by up to 0.13 % on a diagonal run)
AREA_TOLERANCE_UM = 1.0
AREA_TOLERANCE_PART = 0.005

_PORT_META_PREFIX = "kfactory:ports:"

#: the two ends of a net, each as (instance name, port name)
NetEnds = tuple[tuple[str, str], tuple[str, str]]


@dataclass(frozen=True)
class FilePort:
    """A port of an instance of the top cell, at its place in the top cell."""

    instance: str
    name: str
    x_dbu: int
    y_dbu: int
    port_type: str


@dataclass(frozen=True)
class NetLength:
    """The measured length of one net, or why there is none."""

    net: str
    length_um: float | None
    #: empty when the net was measured
    reason: str = ""

    @property
    def measured(self) -> bool:
        """Whether the net has a length."""
        return self.length_um is not None


@dataclass(frozen=True)
class _Cap:
    """An edge of a polygon that lies across the waveguide at a port."""

    polygon: int
    length_dbu: float


class GdsFileView:
    """What a length check reads of a written file: ports and route polygons."""

    def __init__(
        self,
        dbu: float,
        ports: Mapping[tuple[str, str], FilePort],
        polygons: list[kdb.Polygon],
        instances_named_twice: frozenset[str] = frozenset(),
    ) -> None:
        self.dbu = dbu
        self.ports = dict(ports)
        self.polygons = polygons
        #: instance names the file gives to more than one instance; none of
        #: their ports is in `ports`
        self.instances_named_twice = instances_named_twice
        self._caps = _caps_at_ports(polygons, self.ports)

    @classmethod
    def read(cls, gds_file: Path | str, route_layer: tuple[int, int] = (1, 0)) -> GdsFileView:
        """Read `gds_file`.

        Raises:
            ValueError: the file cannot be read as a layout, or it does not
                have exactly one top cell.
        """
        layout = kdb.Layout()
        try:
            layout.read(str(gds_file))
        except RuntimeError as error:
            raise ValueError(f"{gds_file}: cannot be read as a layout ({error})") from error
        tops = layout.top_cells()
        if len(tops) != 1:
            raise ValueError(f"{gds_file}: {len(tops)} top cells, expected one")
        top = tops[0]
        layer_index = layout.find_layer(*route_layer)
        region = kdb.Region() if layer_index is None else kdb.Region(top.shapes(layer_index))
        region.merge()
        ports, named_twice = _instance_ports(top)
        return cls(float(layout.dbu), ports, list(region.each()), named_twice)

    def caps_at(self, instance: str, port: str) -> list[_Cap]:
        """The caps that lie at a port (one for a net that is drawn to it)."""
        return self._caps.get((instance, port), [])

    def net_length(self, net: str, ends: NetEnds) -> NetLength:
        """The length of the polygon that joins the two ports of `ends`."""
        for end in ends:
            if end[0] in self.instances_named_twice:
                return NetLength(net, None, f"the file has two instances named {end[0]}")
            if end not in self.ports:
                return NetLength(net, None, f"the file has no port {end[0]},{end[1]}")
        first, second = (self.caps_at(*end) for end in ends)
        for end, caps in zip(ends, (first, second), strict=True):
            if len(caps) != 1:
                return NetLength(
                    net, None, f"{len(caps)} polygons end at port {end[0]},{end[1]}, expected one"
                )
        if first[0].polygon != second[0].polygon:
            return NetLength(net, None, "the two ports are not joined by one polygon")
        length_um, reason = self._strip_length(
            self.polygons[first[0].polygon], first[0].length_dbu, second[0].length_dbu
        )
        return NetLength(net, length_um, reason)

    def _strip_length(
        self, polygon: kdb.Polygon, cap_dbu: float, other_cap_dbu: float
    ) -> tuple[float | None, str]:
        """The length in um of a polygon with the two caps, or why it is not one strip."""
        if polygon.holes():
            return None, "the polygon has a hole (it closes on itself)"
        if abs(other_cap_dbu - cap_dbu) > CAP_LENGTH_TOLERANCE_DBU:
            return None, (
                f"the polygon is {cap_dbu * self.dbu:g} um wide at one port and "
                f"{other_cap_dbu * self.dbu:g} um at the other"
            )
        ends_of_polygon = _count_ends(polygon, cap_dbu)
        if ends_of_polygon != 2:
            return None, f"the polygon has {ends_of_polygon} ends, expected two"
        length_um = 0.5 * (float(polygon.perimeter()) - cap_dbu - other_cap_dbu) * self.dbu
        by_area_um = float(polygon.area()) * self.dbu / cap_dbu
        if abs(by_area_um - length_um) > AREA_TOLERANCE_UM + AREA_TOLERANCE_PART * length_um:
            return None, (
                f"the polygon is not one strip: its sides give {length_um:.3f} um and its "
                f"area {by_area_um:.3f} um"
            )
        return length_um, ""

    def net_lengths(self, nets: Mapping[str, NetEnds]) -> dict[str, NetLength]:
        """`net_length` for every net of `nets`, by net name."""
        return {name: self.net_length(name, ends) for name, ends in nets.items()}


def _count_ends(polygon: kdb.Polygon, cap_dbu: float) -> int:
    """How many ends a polygon has: edges as long as a cap between two corners that turn alike.

    A strip has two, its caps. A stub that leaves it and ends at no port
    is a third.
    """
    points = list(polygon.each_point_hull())
    count = len(points)
    ends = 0
    for index in range(count):
        a, b = points[index], points[(index + 1) % count]
        if abs(math.hypot(b.x - a.x, b.y - a.y) - cap_dbu) > CAP_LENGTH_TOLERANCE_DBU:
            continue
        before, after = points[index - 1], points[(index + 2) % count]
        turn_in = (a.x - before.x) * (b.y - a.y) - (a.y - before.y) * (b.x - a.x)
        turn_out = (b.x - a.x) * (after.y - b.y) - (b.y - a.y) * (after.x - b.x)
        # a hull runs clockwise in KLayout: at a convex corner it turns right
        if turn_in < 0 and turn_out < 0:
            ends += 1
    return ends


def _instance_ports(top: kdb.Cell) -> tuple[dict[tuple[str, str], FilePort], frozenset[str]]:
    """The ports of the top cell's named instances, in the top cell's coordinates.

    An array of instances and an instance without a name (property 0) have
    no ports here: a net that names one is reported as not measured. So is
    a net at an instance whose name the file gives twice; those names are
    the second value.
    """
    names = [
        instance.property(0)
        for instance in top.each_inst()
        if isinstance(instance.property(0), str)
    ]
    named_twice = frozenset(name for name in names if names.count(name) > 1)
    ports: dict[tuple[str, str], FilePort] = {}
    for instance in top.each_inst():
        name = instance.property(0)
        if not isinstance(name, str) or instance.is_regular_array() or name in named_twice:
            continue
        placed = instance.cplx_trans
        for meta in instance.cell.each_meta_info():
            if not meta.name.startswith(_PORT_META_PREFIX):
                continue
            value = meta.value
            if not isinstance(value, dict) or "name" not in value:
                continue
            trans = value.get("trans")
            if isinstance(trans, kdb.Trans):
                in_cell = kdb.ICplxTrans(trans)
            elif isinstance(value.get("dcplx_trans"), kdb.DCplxTrans):
                in_cell = kdb.ICplxTrans(value["dcplx_trans"], top.layout().dbu)
            else:
                continue
            at = (placed * in_cell).disp
            ports[(name, str(value["name"]))] = FilePort(
                instance=name,
                name=str(value["name"]),
                x_dbu=int(at.x),
                y_dbu=int(at.y),
                port_type=str(value.get("port_type", "")),
            )
    return ports, named_twice


def _caps_at_ports(
    polygons: list[kdb.Polygon], ports: Mapping[tuple[str, str], FilePort]
) -> dict[tuple[str, str], list[_Cap]]:
    """Per port, the polygon edges whose mid-point is the port.

    Mid-points are compared in doubled coordinates, so that an edge of odd
    length has an exact one.
    """
    reach = round(2 * CAP_TOLERANCE_DBU)
    by_place: dict[tuple[int, int], list[tuple[str, str]]] = {}
    for key, port in ports.items():
        for dx in range(-reach, reach + 1):
            for dy in range(-reach, reach + 1):
                by_place.setdefault((2 * port.x_dbu + dx, 2 * port.y_dbu + dy), []).append(key)
    caps: dict[tuple[str, str], list[_Cap]] = {}
    for index, polygon in enumerate(polygons):
        for edge in polygon.each_edge():
            keys = by_place.get((edge.p1.x + edge.p2.x, edge.p1.y + edge.p2.y))
            if keys is None:
                continue
            for key in keys:
                caps.setdefault(key, []).append(_Cap(index, float(edge.length())))
    return caps


def net_ends_of_schematic(schematic: Schematic) -> dict[str, NetEnds]:
    """The two ports of every net of a circuit, by net name (`<instance>,<port>` each).

    Raises:
        ValueError: a net has no name, two nets have one name, or an end
            is not `<instance>,<port>`.
    """
    ends: dict[str, NetEnds] = {}
    for net in schematic.nets:
        if not net.name:
            raise ValueError(f"the net {net.p1} to {net.p2} has no name")
        if str(net.name) in ends:
            raise ValueError(f"two nets are named {net.name}")
        pair = []
        for end in (net.p1, net.p2):
            instance, comma, port = str(end).partition(",")
            if not comma or not instance or not port:
                raise ValueError(f"net {net.name}: the end {end!r} is not <instance>,<port>")
            pair.append((instance, port))
        ends[str(net.name)] = (pair[0], pair[1])
    return ends


def report_net_lengths(circuit: str, gds_file: Path) -> int:
    """Print the length of every net of `circuit` in `gds_file` (the command `lengths`).

    One line per net, the measured length in um or why there is none,
    and a last line with the counts. Returns 0 when every net was
    measured and 1 otherwise.
    """
    # imported here: the measure above needs KLayout only
    from photonic_router.circuits import read_circuit

    view = GdsFileView.read(gds_file)
    lengths = view.net_lengths(net_ends_of_schematic(read_circuit(circuit).schematic))
    lines: list[str] = []
    for name in sorted(lengths):
        result = lengths[name]
        if result.length_um is None:
            lines.append(f"{name}: not measured: {result.reason}")
        else:
            lines.append(f"{name}: {result.length_um:.4f} um")
    measured = [result.length_um for result in lengths.values() if result.length_um is not None]
    lines.append(
        f"LENGTHS file={gds_file} nets={len(lengths)} measured={len(measured)} "
        f"not_measured={len(lengths) - len(measured)} total_um={sum(measured):.3f}"
    )
    sys.stdout.write("\n".join(lines) + "\n")
    return 0 if len(measured) == len(lengths) else 1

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

**A file with paths** (decision 0018; `records.centerline_paths` writes
them). The view also reads the layer `routing_layers.CENTERLINE_LAYER`:
per name (property 0 of a path) its pieces in the order of property 1,
joined into one list of integer points. In such a file

- the **length** of a net is the sum over the points of the path that
  has the net's name, times the database unit (`measure="path"`); the
  two ends of the path have to be the net's two ports, to
  `CAP_TOLERANCE_DBU`, so the path belongs to the circuit and not only
  to a name. A net whose path is missing or broken is not measured; it
  is not read from the polygon sides instead, since two measures in one
  file would hide the defect the layer is there to show;
- the **drawing** of a net is checked against its path (`net_drawing`):
  the polygon found by the caps, XOR the path widened to its width with
  flush ends, shrunk by one database unit, has to be empty. A net
  through a crossing component has a whole path and a polygon cut at
  the component: the polygons at its two ports are two, and each ends
  at a port of an instance that is no end of the net. Such a net is
  not checked here, and the reason names the instances and says who
  does compare it: the check of the circuit (`verify.gds_connectivity`,
  decision 0023), which takes the way through the instance off the
  path before it compares.

A file without a named path is measured from the polygon sides, every
net of it (`measure="sides"`), and no drawing is checked.

With pre-placed crossing grids a net through a grid is written as
pieces under the names `<net>__to_grid`, `<net>__via<i>` and
`<net>__from_grid` (`crossings.preplaced_crossing_grids`), each between
a port and a port of a tile, or between two tiles. The file holds no
line for the way through a tile, so the net as a whole is not measured;
`grid_pieces` finds the two ports of each piece by their place in the
file, and a piece is then measured and checked like a net.
"""

from __future__ import annotations

import itertools
import math
import re
import sys
from collections import Counter
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Literal

import klayout.db as kdb

from photonic_router.crossings.preplaced_crossing_grids import (
    FROM_GRID_SUFFIX,
    TO_GRID_SUFFIX,
    VIA_GRID_SUFFIX,
)
from photonic_router.gds.instance_names import name_of_instance
from photonic_router.records.centerline_paths import NET_NAME_PROPERTY, PIECE_NUMBER_PROPERTY
from photonic_router.routing_layers import CENTERLINE_LAYER

if TYPE_CHECKING:
    from gdsfactory.schematic import Schematic

#: the layer of the route polygons where a caller names no other
ROUTE_LAYER: tuple[int, int] = (1, 0)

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

#: what a length was read from: the path of the net, or the sides of its polygon
Measure = Literal["path", "sides"]

#: by how many database units the difference of a polygon and its widened
#: path is shrunk on every side before it counts: what is left is 2 units
#: wide or more
DRAWING_SHRINK_DBU = 1


@dataclass(frozen=True)
class FilePort:
    """A port of an instance of the top cell, at its place in the top cell."""

    x_dbu: int
    y_dbu: int
    #: the heading of the port in the top cell, in degrees from 0 to 360
    angle_deg: float = 0.0


@dataclass(frozen=True)
class FileInstance:
    """A named instance of the top cell."""

    #: the name of its cell
    cell: str
    #: its bounding box in the top cell, in database units
    box: kdb.Box


@dataclass(frozen=True)
class NetLength:
    """The measured length of one net, or why there is none."""

    net: str
    length_um: float | None
    #: empty when the net was measured
    reason: str = ""
    #: what the file is measured from; the same for every net of a file
    measure: Measure = "sides"

    @property
    def measured(self) -> bool:
        """Whether the net has a length."""
        return self.length_um is not None


@dataclass(frozen=True)
class NetPath:
    """The paths of one name on the centre-line layer, joined into one line."""

    name: str
    #: the points of the line in database units; empty when `reason` is set
    points: tuple[tuple[int, int], ...]
    width_dbu: int
    #: why the paths of the name are no one line; empty when they are
    reason: str = ""

    @property
    def length_dbu(self) -> float:
        """The length of the line, in database units."""
        return sum(
            math.hypot(end[0] - start[0], end[1] - start[1])
            for start, end in itertools.pairwise(self.points)
        )


#: the end of the reason of a drawing this measure does not compare because the net
#: runs through an added instance (issue 203, point 2)
COMPARED_BY_THE_CIRCUIT_CHECK = "; the check of the circuit compares such a drawing"


@dataclass(frozen=True)
class DrawingCheck:
    """Whether the polygon of one net is its path widened to its width."""

    net: str
    #: None when the net was not checked
    equal: bool | None
    #: why the drawing is not its path, or why it was not checked
    reason: str = ""
    #: the area left of the difference after the shrink, in um2
    left_over_um2: float = 0.0


@dataclass(frozen=True)
class GridPiece:
    """One path of a net that runs through a pre-placed crossing grid."""

    #: the name of the path: the net's name and a suffix
    name: str
    #: the two ports the path joins, found by their place; None with a `reason`
    ends: NetEnds | None
    reason: str = ""


@dataclass(frozen=True)
class _Cap:
    """An edge of a polygon that lies across the waveguide at a port."""

    polygon: int
    length_dbu: float


@dataclass(frozen=True)
class FilePaths:
    """What a file holds on its centre-line layer."""

    #: per name the joined line, or why the paths of the name are none
    by_name: Mapping[str, NetPath]
    #: shapes on the layer that are no path or have no name (property 0)
    shapes_of_no_net: int = 0


class GdsFileView:
    """What a check reads of a written file: ports, instances, route polygons and paths."""

    def __init__(
        self,
        dbu: float,
        ports: Mapping[tuple[str, str], FilePort],
        polygons: list[kdb.Polygon],
        instances_named_twice: frozenset[str],
        paths: FilePaths | None,
        layout: kdb.Layout,
    ) -> None:
        #: the layout the view was read from; it keeps `_placed` alive
        self._layout = layout
        self._placed: dict[str, kdb.Instance] = {
            name_of_instance(instance): instance for instance in layout.top_cell().each_inst()
        }
        #: the instances of the top cell by name (`gds.instance_names`: one
        #: without a name has the name made of its cell and place; of a
        #: name given twice, the last)
        self.instances = {
            name: FileInstance(instance.cell.name, instance.bbox())
            for name, instance in self._placed.items()
        }
        self.dbu = dbu
        self.ports = dict(ports)
        self.polygons = polygons
        #: instance names the file gives to more than one instance; none of
        #: their ports is in `ports`
        self.instances_named_twice = instances_named_twice
        paths = FilePaths({}) if paths is None else paths
        #: per name the line of its paths on the centre-line layer
        self.paths = dict(paths.by_name)
        self.shapes_of_no_net = paths.shapes_of_no_net
        self._caps = _caps_at_ports(polygons, self.ports)
        #: per polygon (index into `polygons`) the ports it has a cap at
        self.ports_of_polygon: dict[int, list[tuple[str, str]]] = {}
        for key, caps in self._caps.items():
            for cap in caps:
                self.ports_of_polygon.setdefault(cap.polygon, []).append(key)
        self._ports_by_place: dict[tuple[int, int], list[tuple[str, str]]] = {}
        for key, port in self.ports.items():
            self._ports_by_place.setdefault((port.x_dbu, port.y_dbu), []).append(key)
        #: the layer of the route polygons; `read` sets it to the layer it read
        self.route_layer: tuple[int, int] = ROUTE_LAYER
        self._caps_inside: dict[str, dict[tuple[str, str], list[_Cap]]] = {}
        #: what the top cell of the given file drew on the route layer and
        #: `read` set aside (`GivenTopShapes`); empty without one
        self.given_top_instance = ""
        self.given_top_shapes = kdb.Region()
        #: per name of a path the path and its polygon, once it was asked for (`widened`)
        self._widened: dict[str, tuple[NetPath, kdb.Polygon]] = {}

    @classmethod
    def read(
        cls,
        gds_file: Path | str,
        route_layer: tuple[int, int] = ROUTE_LAYER,
        centerline_layer: tuple[int, int] = CENTERLINE_LAYER,
        given_top: GivenTopShapes | None = None,
    ) -> GdsFileView:
        """Read `gds_file`.

        With `given_top` (a circuit read from a GDS whose top cell draws
        on the route layer) each shape of the top cell that is one of
        those shapes, point for point and once per shape, is no route
        polygon: it is kept as `given_top_shapes` under the instance name
        of `given_top`. Every other shape is a route polygon as before,
        one that overlaps or touches such a shape included.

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
        region, aside = kdb.Region(), kdb.Region()
        same_grid = given_top is not None and math.isclose(given_top.dbu, layout.dbu)
        left = Counter(given_top.shapes if given_top is not None and same_grid else ())
        for shape in () if layer_index is None else top.shapes(layer_index).each():
            polygon = shape.polygon
            if polygon is not None and left[polygon] > 0:
                left[polygon] -= 1
                aside.insert(polygon)
            elif polygon is not None:
                region.insert(polygon)
        region.merge()
        ports, named_twice = _instance_ports(top)
        paths_index = layout.find_layer(*centerline_layer)
        paths = FilePaths({}) if paths_index is None else _read_paths(top.shapes(paths_index))
        view = cls(float(layout.dbu), ports, list(region.each()), named_twice, paths, layout)
        view.route_layer = route_layer
        if given_top is not None:
            view.given_top_instance, view.given_top_shapes = given_top.instance, aside
        return view

    @property
    def has_paths(self) -> bool:
        """Whether the file names a path on its centre-line layer.

        Then every net of the file is measured from its path, and a file
        without one from the polygon sides.
        """
        return bool(self.paths)

    def layers(self) -> list[tuple[int, int]]:
        """The layers of the file, each as (layer, datatype)."""
        return [(info.layer, info.datatype) for info in self._layout.layer_infos()]

    def shapes_below_top(self, layer: tuple[int, int]) -> kdb.Region:
        """The shapes of the top cell's instances on `layer`, at their place in the top cell."""
        index = self._layout.find_layer(*layer)
        if index is None:
            return kdb.Region()
        shapes = self._layout.top_cell().begin_shapes_rec(index)
        shapes.min_depth = 1
        return kdb.Region(shapes)

    def boxes_of_the_instances(self) -> kdb.Region:
        """The box of every instance of the top cell, one named twice included. What
        `shapes_below_top` gives for a layer lies within them."""
        boxes = kdb.Region()
        for instance in self._layout.top_cell().each_inst():
            boxes.insert(instance.bbox())
        return boxes

    def instance_shapes(self, name: str, layer: tuple[int, int]) -> kdb.Region:
        """The shapes of the instance `name` on `layer`, at their place in the top cell."""
        index = self._layout.find_layer(*layer)
        if index is None or name not in self._placed:
            return kdb.Region()
        instance = self._placed[name]
        return kdb.Region(instance.cell.begin_shapes_rec(index)).transformed(instance.cplx_trans)

    def caps_at(self, instance: str, port: str) -> list[_Cap]:
        """The caps that lie at a port (one for a net that is drawn to it)."""
        return self._caps.get((instance, port), [])

    def ports_at(self, x_dbu: int, y_dbu: int) -> list[tuple[str, str]]:
        """The ports within `CAP_TOLERANCE_DBU` per axis of a place, sorted."""
        reach = int(CAP_TOLERANCE_DBU)
        return sorted(
            key
            for dx in range(-reach, reach + 1)
            for dy in range(-reach, reach + 1)
            for key in self._ports_by_place.get((x_dbu + dx, y_dbu + dy), [])
        )

    def instance_joins(self, port: tuple[str, str], other: tuple[str, str]) -> bool:
        """Whether one polygon of an instance's own shapes has a cap at both of its ports.

        The shapes are those of the instance of `port` on the route layer,
        merged; `other` is a port of the same instance.
        """
        name = port[0]
        if name not in self._caps_inside:
            shapes = self.instance_shapes(name, self.route_layer).merged()
            own = {key: value for key, value in self.ports.items() if key[0] == name}
            self._caps_inside[name] = _caps_at_ports(list(shapes.each()), own)
        inside = self._caps_inside[name]
        return bool(
            {cap.polygon for cap in inside.get(port, [])}
            & {cap.polygon for cap in inside.get(other, [])}
        )

    def widened(self, path: NetPath) -> kdb.Polygon:
        """The line of `path` widened to its width, as a polygon.

        Built once per path: the check of the circuit asks for it twice
        per net and the check of the lengths once more (issue 202). The
        polygon is not to be changed by the caller.
        """
        kept = self._widened.get(path.name)
        if kept is None or kept[0] is not path:
            polygon = kdb.Path([kdb.Point(x, y) for x, y in path.points], path.width_dbu).polygon()
            kept = self._widened[path.name] = (path, polygon)
        return kept[1]

    def net_length(self, net: str, ends: NetEnds) -> NetLength:
        """The length of the net `net` between the two ports of `ends`.

        In a file with paths the length of the path named `net`, which has
        to end at the two ports; in a file without, the length of the
        polygon that joins the two ports, from its sides.
        """
        measure: Measure = "path" if self.has_paths else "sides"
        reason = self._port_not_in_file(ends)
        if reason:
            return NetLength(net, None, reason, measure)
        if not self.has_paths:
            length_um, reason = self._side_length(ends)
            return NetLength(net, length_um, reason, measure)
        path = self._path_between(net, ends)
        if isinstance(path, str):
            return NetLength(net, None, path, measure)
        return NetLength(net, path.length_dbu * self.dbu, "", measure)

    def net_drawing(self, net: str, ends: NetEnds) -> DrawingCheck:
        """Whether the polygon of `net` is its path widened to the path's width.

        Not checked: a file without paths, a net without a usable path
        between its ports (`net_length` says why), and a net whose polygon
        is cut at an instance it runs through (a crossing component).
        Unequal, each with its reason: no one polygon joins the two ports,
        the path is not as wide as the polygon is at the ports, or the two
        differ by more than `DRAWING_SHRINK_DBU` removes.
        """
        if not self.has_paths:
            return DrawingCheck(net, None, "the file has no paths")
        path = self._port_not_in_file(ends) or self._path_between(net, ends)
        if isinstance(path, str):
            return DrawingCheck(net, None, path)
        caps = self._caps_of_one_polygon(ends)
        if isinstance(caps, str):
            cut_at = self._instances_the_polygon_is_cut_at(ends)
            if cut_at:
                return DrawingCheck(
                    net,
                    None,
                    f"the polygon is cut at {' and '.join(cut_at)}, which the net runs through"
                    f"{COMPARED_BY_THE_CIRCUIT_CHECK}",
                )
            return DrawingCheck(net, False, caps)
        for cap in caps:
            if abs(cap.length_dbu - path.width_dbu) > CAP_LENGTH_TOLERANCE_DBU:
                return DrawingCheck(
                    net,
                    False,
                    f"the path is {path.width_dbu * self.dbu:g} um wide and the polygon "
                    f"{cap.length_dbu * self.dbu:g} um at a port",
                )
        widened = self.widened(path)
        left = (kdb.Region(self.polygons[caps[0].polygon]) ^ kdb.Region(widened)).sized(
            -DRAWING_SHRINK_DBU
        )
        if left.is_empty():
            return DrawingCheck(net, True)
        area_um2 = float(left.area()) * self.dbu * self.dbu
        box = left.bbox()
        return DrawingCheck(
            net,
            False,
            f"the polygon and the widened path differ by {area_um2:.6f} um2 in {left.count()} "
            f"place(s) within ({box.left * self.dbu:.3f}, {box.bottom * self.dbu:.3f}) to "
            f"({box.right * self.dbu:.3f}, {box.top * self.dbu:.3f}) um",
            area_um2,
        )

    def grid_pieces(self, net: str, ends: NetEnds) -> list[GridPiece]:
        """The paths of `net` outside a pre-placed crossing grid, each with its two ports.

        Empty for a net that has a path of its own name or no piece. The
        ports of a piece are the ports of the file at the two ends of its
        path. The first and the last piece (`__to_grid`, `__from_grid`)
        have to end at a port of the net, and not both at the same one;
        a piece between two tiles (`__via<i>`) ends at two ports of
        other instances.
        """
        if net in self.paths:
            return []
        pieces: list[GridPiece] = []
        taken: set[tuple[str, str]] = set()
        for name in self._grid_piece_names(net):
            found = self._ports_at_the_ends(self.paths[name], prefer=ends)
            if isinstance(found, str):
                pieces.append(GridPiece(name, None, found))
                continue
            of_the_net = set(found) & set(ends)
            if not name.startswith(f"{net}{VIA_GRID_SUFFIX}") and (
                not of_the_net or of_the_net <= taken
            ):
                pieces.append(
                    GridPiece(name, None, f"the path ends at no port of its own of the net {net}")
                )
                continue
            taken |= of_the_net
            pieces.append(GridPiece(name, found))
        return pieces

    def _grid_piece_names(self, net: str) -> list[str]:
        """The names the file has of `<net>__to_grid`, `<net>__via<i>` in order, `<net>__from_grid`."""
        via = re.compile(re.escape(f"{net}{VIA_GRID_SUFFIX}") + r"(\d+)")
        between = sorted(
            (int(match.group(1)), name)
            for name in self.paths
            if (match := via.fullmatch(name)) is not None
        )
        first, last = f"{net}{TO_GRID_SUFFIX}", f"{net}{FROM_GRID_SUFFIX}"
        return [
            *([first] if first in self.paths else []),
            *(name for _, name in between),
            *([last] if last in self.paths else []),
        ]

    def _ports_at_the_ends(self, path: NetPath, prefer: NetEnds) -> NetEnds | str:
        """The two ports at the ends of `path`, one of `prefer` where several share a place."""
        if path.reason:
            return path.reason
        found: list[tuple[str, str]] = []
        for x, y in (path.points[0], path.points[-1]):
            here = self.ports_at(x, y)
            if not here:
                return f"the path ends at ({x * self.dbu:g}, {y * self.dbu:g}) um, where the file has no port"
            found.append(next((key for key in here if key in prefer), here[0]))
        return (found[0], found[1])

    def _port_not_in_file(self, ends: NetEnds) -> str:
        """Why an end of `ends` is no port of the file; empty when both are."""
        for end in ends:
            if end[0] in self.instances_named_twice:
                return f"the file has two instances named {end[0]}"
            if end not in self.ports:
                return f"the file has no port {end[0]},{end[1]}"
        return ""

    def _path_between(self, net: str, ends: NetEnds) -> NetPath | str:
        """The path named `net` when it runs between the two ports, or why there is none."""
        path = self.paths.get(net)
        if path is None:
            pieces = self._grid_piece_names(net)
            if pieces:
                return (
                    f"the net is drawn in {len(pieces)} piece(s) through a crossing grid "
                    f"({', '.join(pieces)}); the file holds no line for the way through the grid"
                )
            return f"the file has no path named {net}"
        if path.reason:
            return path.reason
        first, second = (self.ports[end] for end in ends)
        start, stop = path.points[0], path.points[-1]
        if (_at_port(start, first) and _at_port(stop, second)) or (
            _at_port(start, second) and _at_port(stop, first)
        ):
            return path
        for end, port in zip(ends, (first, second), strict=True):
            if not (_at_port(start, port) or _at_port(stop, port)):
                return (
                    f"the path runs from ({start[0] * self.dbu:g}, {start[1] * self.dbu:g}) to "
                    f"({stop[0] * self.dbu:g}, {stop[1] * self.dbu:g}) um and ends beside port "
                    f"{end[0]},{end[1]} at ({port.x_dbu * self.dbu:g}, {port.y_dbu * self.dbu:g}) um"
                )
        return "the two ends of the path are at one port"

    def _caps_of_one_polygon(self, ends: NetEnds) -> tuple[_Cap, _Cap] | str:
        """The caps at the two ports when one polygon joins them, or why none does."""
        first, second = (self.caps_at(*end) for end in ends)
        for end, caps in zip(ends, (first, second), strict=True):
            if len(caps) != 1:
                return f"{len(caps)} polygons end at port {end[0]},{end[1]}, expected one"
        if first[0].polygon != second[0].polygon:
            return "the two ports are not joined by one polygon"
        return first[0], second[0]

    def _instances_the_polygon_is_cut_at(self, ends: NetEnds) -> list[str]:
        """The instances between the two polygons of a net that is drawn through a component.

        Such a net has one polygon at each of its ports, the two are not
        one, and each ends at a port of an instance that is no end of the
        net: these instances, by name. Empty when the file does not show
        that, so a polygon that merely stops is not taken for a cut one.
        """
        first, second = (self.caps_at(*end) for end in ends)
        if len(first) != 1 or len(second) != 1 or first[0].polygon == second[0].polygon:
            return []
        of_the_net = {end[0] for end in ends}
        cut_at: set[str] = set()
        for cap in (first[0], second[0]):
            others = {
                instance
                for instance, _port in self.ports_of_polygon[cap.polygon]
                if instance not in of_the_net
            }
            if not others:
                return []
            cut_at |= others
        return sorted(cut_at)

    def _side_length(self, ends: NetEnds) -> tuple[float | None, str]:
        """The length in um of the polygon that joins the two ports, from its sides."""
        caps = self._caps_of_one_polygon(ends)
        if isinstance(caps, str):
            return None, caps
        return self.strip_length(
            self.polygons[caps[0].polygon], caps[0].length_dbu, caps[1].length_dbu
        )

    def strip_length(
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


def _at_port(point: tuple[int, int], port: FilePort) -> bool:
    """Whether an end of a path is the port, to `CAP_TOLERANCE_DBU` per axis."""
    return (
        abs(point[0] - port.x_dbu) <= CAP_TOLERANCE_DBU
        and abs(point[1] - port.y_dbu) <= CAP_TOLERANCE_DBU
    )


def _read_paths(shapes: kdb.Shapes) -> FilePaths:
    """The paths of a centre-line layer by name, each name's pieces joined (`_joined`)."""
    pieces: dict[str, list[tuple[object, kdb.Path]]] = {}
    shapes_of_no_net = 0
    for shape in shapes.each():
        name = shape.property(NET_NAME_PROPERTY)
        if not shape.is_path() or not isinstance(name, str) or not name:
            shapes_of_no_net += 1
            continue
        pieces.setdefault(name, []).append((shape.property(PIECE_NUMBER_PROPERTY), shape.path))
    return FilePaths(
        {name: _joined(name, of_name) for name, of_name in pieces.items()}, shapes_of_no_net
    )


def _joined(name: str, pieces: list[tuple[object, kdb.Path]]) -> NetPath:
    """The pieces of one name as one line, in the order of their numbers.

    The line has a reason and no points when the pieces are not the
    numbers 0 to n-1 once each (`_in_the_order_of_their_numbers`), when
    they differ in width, or when a piece does not begin where the one
    before ends.
    """
    ordered = _in_the_order_of_their_numbers(name, pieces)
    if isinstance(ordered, str):
        return NetPath(name, (), 0, ordered)
    widths = sorted({int(path.width) for path in ordered})
    if len(widths) != 1:
        return NetPath(
            name, (), 0, f"the pieces of the path differ in width: {widths} database units"
        )
    points: list[tuple[int, int]] = []
    for number, path in enumerate(ordered):
        of_piece = [(int(point.x), int(point.y)) for point in path.each_point()]
        if points and of_piece[0] != points[-1]:
            return NetPath(
                name,
                (),
                0,
                f"piece {number} of the path begins at {of_piece[0]} and piece {number - 1} "
                f"ends at {points[-1]} (database units)",
            )
        points += of_piece[1:] if points else of_piece
    if len(points) < 2:
        return NetPath(name, (), 0, f"the path has {len(points)} point(s)")
    return NetPath(name, tuple(points), widths[0])


def _in_the_order_of_their_numbers(
    name: str, pieces: list[tuple[object, kdb.Path]]
) -> list[kdb.Path] | str:
    """The paths of one name by their piece numbers, or why they are not the pieces of one line.

    The order of the paths in the file says nothing. A number is an
    integer, or the digits of one: a GDS file gives the value of a
    property back as a string. When every number from 0 is there the same
    number of times, the file holds that many whole paths of the name (a
    file routed twice keeps the old path beside the new one).
    """
    by_number: dict[int, list[kdb.Path]] = {}
    for number, path in pieces:
        if isinstance(number, bool) or not (
            isinstance(number, int) or (isinstance(number, str) and number.isdecimal())
        ):
            return f"a path named {name} has no piece number (property 1: {number!r})"
        by_number.setdefault(int(number), []).append(path)
    expected = list(range(len(by_number)))
    counts = {len(paths) for paths in by_number.values()}
    if counts != {1} and len(counts) == 1 and sorted(by_number) == expected:
        return f"the file has {counts.pop()} paths named {name}"
    twice = [number for number in sorted(by_number) if len(by_number[number]) > 1]
    if twice:
        return f"{len(by_number[twice[0]])} pieces of the path are numbered {twice[0]}"
    missing = [number for number in expected if number not in by_number]
    if missing:
        return f"the path has no piece numbered {missing[0]}"
    return [by_number[number][0] for number in expected]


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

    An instance without a name (property 0) has the name the reader of a
    GDS circuit gives it, made of its cell and place
    (`gds.instance_names.name_of_instance`). An array of instances has no
    ports here: a net that names one is reported as not measured. So is
    a net at an instance whose name the file gives twice, a made-up name
    included; those names are the second value.
    """
    names = Counter(name_of_instance(instance) for instance in top.each_inst())
    named_twice = frozenset(name for name, count in names.items() if count > 1)
    ports: dict[tuple[str, str], FilePort] = {}
    for instance in top.each_inst():
        name = name_of_instance(instance)
        if instance.is_regular_array() or name in named_twice:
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
            in_top = placed * in_cell
            ports[(name, str(value["name"]))] = FilePort(
                int(in_top.disp.x), int(in_top.disp.y), in_top.angle % 360.0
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
            keys = by_place.get((edge.x1 + edge.x2, edge.y1 + edge.y2))
            if keys is None:
                continue
            for key in keys:
                caps.setdefault(key, []).append(_Cap(index, float(edge.length())))
    return caps


@dataclass(frozen=True)
class GivenTopShapes:
    """What the top cell of a given GDS draws itself on the route layer."""

    #: the name the circuit has for these shapes (the reader's instance for them)
    instance: str
    #: the shapes as polygons, in database units of the given file
    shapes: tuple[kdb.Polygon, ...]
    dbu: float


def given_top_shapes(
    gds_file: Path | str, instance: str, route_layer: tuple[int, int] = ROUTE_LAYER
) -> GivenTopShapes | None:
    """The shapes the top cell of `gds_file` draws on `route_layer`; None when it draws none.

    None says that there is nothing to set aside, and only that.

    Raises:
        ValueError: the given file cannot be read as a layout, or it does
            not have exactly one top cell: what its top cell draws is
            then not known, and a check must not go on as if it drew
            nothing.
    """
    layout = kdb.Layout()
    try:
        layout.read(str(gds_file))
    except RuntimeError as error:
        raise ValueError(
            f"the given file {gds_file} cannot be read as a layout ({error})"
        ) from error
    if len(layout.top_cells()) != 1:
        raise ValueError(
            f"the given file {gds_file} has {len(layout.top_cells())} top cells, expected one"
        )
    index = layout.find_layer(*route_layer)
    if index is None:
        return None
    shapes = (shape.polygon for shape in layout.top_cell().shapes(index).each())
    polygons = tuple(polygon for polygon in shapes if polygon is not None)
    return GivenTopShapes(instance, polygons, float(layout.dbu)) if polygons else None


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


def rows_of_the_file(
    view: GdsFileView, nets: Mapping[str, NetEnds]
) -> tuple[dict[str, NetLength], dict[str, DrawingCheck], dict[str, str]]:
    """Length and drawing of every net of `nets` and of every piece through a crossing grid.

    The third value names the rows that are pieces, each with the net it
    is a piece of. The one place that measures the pieces: the command
    `lengths` and the local page (`ui.result_data`) both ask here.
    """
    lengths = view.net_lengths(nets)
    drawings = {name: view.net_drawing(name, ends) for name, ends in nets.items()}
    pieces: dict[str, str] = {}
    for net, ends in nets.items():
        for piece in view.grid_pieces(net, ends):
            pieces[piece.name] = net
            if piece.ends is None:
                lengths[piece.name] = NetLength(piece.name, None, piece.reason, "path")
                drawings[piece.name] = DrawingCheck(piece.name, None, piece.reason)
            else:
                lengths[piece.name] = view.net_length(piece.name, piece.ends)
                drawings[piece.name] = view.net_drawing(piece.name, piece.ends)
    return lengths, drawings, pieces


def _row(length: NetLength, drawing: DrawingCheck, has_paths: bool) -> str:
    """The line of one net or piece."""
    if length.length_um is None:
        return f"{length.net}: not measured: {length.reason}"
    line = f"{length.net}: {length.length_um:.4f} um"
    if not has_paths:
        return line
    if drawing.equal is None:
        return f"{line}, drawing not checked: {drawing.reason}"
    return (
        f"{line}, drawing equal" if drawing.equal else f"{line}, drawing unequal: {drawing.reason}"
    )


def report_net_lengths(circuit: str, gds_file: Path) -> int:
    """Print the length of every net of `circuit` in `gds_file` (the command `lengths`).

    One line per net, the measured length in um or why there is none, in a
    file with paths also whether the drawing is the path; after a net
    through a pre-placed crossing grid one line per piece of it. A last
    line with the counts: `measure` says what the lengths were read from,
    `drawing_checked` and `drawing_unequal` count nets and pieces, and
    `total_um` sums the nets. Returns 0 when every net was measured and no
    drawing is unequal, and 1 otherwise.
    """
    # imported here: reading a circuit loads every circuit source
    from photonic_router.circuits import read_circuit

    view = GdsFileView.read(gds_file)
    nets = net_ends_of_schematic(read_circuit(circuit).schematic)
    lengths, drawings, pieces = rows_of_the_file(view, nets)
    lines = [_row(lengths[name], drawings[name], view.has_paths) for name in sorted(lengths)]
    measured = [lengths[name].length_um for name in nets if lengths[name].measured]
    unequal = sum(1 for drawing in drawings.values() if drawing.equal is False)
    counts = (
        f"LENGTHS file={gds_file} nets={len(nets)} measured={len(measured)} "
        f"not_measured={len(nets) - len(measured)} "
        f"total_um={sum(length for length in measured if length is not None):.3f} "
        f"measure={'path' if view.has_paths else 'sides'} "
        f"drawing_checked={sum(1 for drawing in drawings.values() if drawing.equal is not None)} "
        f"drawing_unequal={unequal} shapes_of_no_net={view.shapes_of_no_net}"
    )
    if pieces:
        counts += (
            f" grid_pieces={len(pieces)} "
            f"grid_pieces_measured={sum(1 for name in pieces if lengths[name].measured)}"
        )
    sys.stdout.write("\n".join([*lines, counts]) + "\n")
    return 0 if len(measured) == len(nets) and unequal == 0 else 1

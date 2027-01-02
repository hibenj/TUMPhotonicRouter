"""The circuit read from a written GDS file: connectivity, crossings, overlaps.

Nothing here reads a record of the router. The file is read as a
`GdsFileView`; the caller says which two ports each net joins and which
instances the circuit names (`check_connectivity`, on a file that was
read; `check_written_connectivity` reads it; `report_connectivity` is
the command `python -m photonic_router connectivity <circuit> <gds file>`).

Terms. *At a port*: the mid-point of a polygon edge, or an end of a path,
within `CAP_TOLERANCE_DBU` per axis. *Added instance*: a named instance
of the top cell that the circuit does not name (a crossing component, a
crossing tile, a bend or a straight piece between tiles). *Straight
across*: the port of the same instance with the opposite heading (to
`THROUGH_ANGLE_TOLERANCE_DEG`) on the line through the port, off it by at
most `THROUGH_OFFSET_DBU`. *The way through* an added instance from one
of its ports: to the port straight across; where there is none, to the
one other port of the instance that has none either (the two ports of a
bend; the bend in a tile whose other two ports are straight across). No
such port, or two, is no way. *Abut*: a port of another added instance
at the same place (`CAP_TOLERANCE_DBU` per axis) with the opposite
heading. *Left over*: an area that is not empty after a shrink by
`LEFT_OVER_SHRINK_DBU` on every side.

**(a) Connectivity** (`not_connected`). From a net's first port: exactly
one merged route polygon has a cap there; it is one strip and ends at
exactly two port places; the other is the net's second port (done) or a
port of an added instance. The walk then takes the way through the
instance. It is a finding when the instance's own shapes on the route
layer, merged, have no one polygon with a cap at both ports, and when
another net took the port. At the port it leaves by, the walk goes on
with the one route polygon that has a cap there or, where there is none,
with the way through the one added instance whose port abuts; both, or
neither, is a finding. In a file with paths also: the polygons of the
walk XOR the net's paths widened to their width, less the strips between
each pair of ports straight across the net runs through, leave nothing
over. No path may lie on a way that is not straight across.

**(b) Crossings** (`meet_without_crossing`). Two nets may meet only in an
added instance, each on a way of its own through it. Findings: a merged
polygon that ends at ports of two nets (the polygons of two nets that
touch merge), and, in a file with paths, an area covered by two widened
paths that is left over and not inside an added instance both nets run
through. An added instance that carries fewer nets than it has pairs of
ports is a note.

**(c) Overlaps** (`route_on_instance`, `route_shape_of_no_net`). The
route polygons AND the shapes of the top cell's instances, on every
layer of the file but the centre-line layer, left over: a finding for
the net of the polygon and the instance, unless the instance owns a port
of the net or the net runs through it. What the top cell of a given GDS
drew on the route layer itself (`GdsFileView.given_top_shapes`, set
aside when the file is read with `GivenTopShapes`) is no route and
stands for a foreign instance of every net: a route polygon that
overlaps or touches it is a finding. A merged route polygon that no
walk reached and that ends at no port of a net (whose own finding would
name it) is a route shape of no net.

A file without paths is checked from its polygons alone; the two
comparisons with the paths are then not made (`paths=no`).

A file that cannot be read, or a circuit with a net that cannot be named
by its two ports, ends the command by an error. A run has no such end
after its file is written: `not_checked` gives the reason as the one
finding of a check that was not made.
"""

from __future__ import annotations

import json
import math
import re
import sys
import time
from collections.abc import Collection, Mapping, Sequence, Sized
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

import klayout.db as kdb
import numpy as np

from photonic_router.crossings.preplaced_crossing_grids import (
    FROM_GRID_SUFFIX,
    TO_GRID_SUFFIX,
    VIA_GRID_SUFFIX,
)
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.verify.gds_lengths import (
    CAP_TOLERANCE_DBU,
    GdsFileView,
    NetEnds,
    NetPath,
    given_top_shapes,
    net_ends_of_schematic,
)

#: how far the heading of the port straight across may be from the opposite heading
THROUGH_ANGLE_TOLERANCE_DEG = 0.5
#: how far the port straight across may lie off the line through the port,
#: in database units (ports at 45 degrees are rounded each on its own)
THROUGH_OFFSET_DBU = 2
#: by how many database units an area is shrunk on every side before it
#: counts: what is left over is 2 units wide or more
LEFT_OVER_SHRINK_DBU = 1

FindingKind = Literal[
    "not_connected",
    "meet_without_crossing",
    "route_on_instance",
    "route_shape_of_no_net",
    "not_checked",
]

_Port = tuple[str, str]
_PIECE_SUFFIX = re.compile(
    f"({re.escape(TO_GRID_SUFFIX)}|{re.escape(FROM_GRID_SUFFIX)}|{re.escape(VIA_GRID_SUFFIX)}\\d+)$"
)


@dataclass(frozen=True)
class FileFinding:
    """One thing the file does not hold of the circuit."""

    kind: FindingKind
    text: str
    nets: tuple[str, ...] = ()
    instances: tuple[str, ...] = ()
    at_um: tuple[float, float] | None = None


@dataclass(frozen=True)
class NetInFile:
    """One net as the walk over the route polygons found it."""

    net: str
    connected: bool
    #: the added instances the net runs through, in the order of the walk
    #: (an instance twice when the net runs through it twice)
    through: tuple[str, ...] = ()


def is_crossing(nets_through: Sized) -> bool:
    """Whether an added instance is a crossing, by the nets that run through it.

    A bend or a tile one net runs through is none. The one place that
    says so: the count of the summary and what a reader of the report
    counts per net (`ui.result_data`) both ask here.
    """
    return len(nets_through) >= 2


@dataclass(frozen=True)
class GdsConnectivityCheck:
    """The result of `check_connectivity` for one file."""

    gds_file: str
    #: False for a file without paths: the comparisons with the paths were not made
    has_paths: bool
    nets: tuple[NetInFile, ...]
    #: per added instance with ports, the nets that run through it, each once
    crossings: Mapping[str, tuple[str, ...]]
    findings: tuple[FileFinding, ...]
    notes: tuple[str, ...] = ()
    #: wall time of the parts in seconds
    times_s: Mapping[str, float] = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        """Whether the file holds the circuit."""
        return not self.findings

    def summary(self) -> dict[str, float | int | str | bool]:
        """The counts of the log line as values."""
        return {
            "passed": self.passed,
            "gds_file": self.gds_file,
            "nets": len(self.nets),
            "connected": sum(1 for net in self.nets if net.connected),
            "crossings": sum(1 for nets in self.crossings.values() if is_crossing(nets)),
            "nets_through_a_crossing": sum(1 for net in self.nets if net.through),
            "finding_count": len(self.findings),
            "paths": self.has_paths,
            "gds_connectivity_check_s": float(sum(self.times_s.values())),
        }

    def counts(self) -> str:
        """`passed=... nets=... connected=...` and the other counts, on one line."""
        values = self.summary()
        fields = (
            ("passed", "yes" if self.passed else "no"),
            *((key, str(values[key])) for key in ("nets", "connected", "crossings")),
            ("nets_through_a_crossing", str(values["nets_through_a_crossing"])),
            ("findings", str(len(self.findings))),
            ("paths", "yes" if self.has_paths else "no"),
            ("gds_connectivity_check_s", f"{values['gds_connectivity_check_s']:.2f}"),
        )
        return " ".join(f"{key}={value}" for key, value in fields)

    def log_line(self) -> str:
        """The one line of a run's log."""
        return f"gds connectivity check: {self.counts()}"

    def report_json(self) -> str:
        """The report as JSON text, under `connectivity`: `summary`, `findings`, `notes`,
        `times_s`, `nets` and `crossings`."""
        return json.dumps(
            {
                "connectivity": {
                    "summary": self.summary(),
                    "findings": [
                        {
                            "kind": finding.kind,
                            "nets": list(finding.nets),
                            "instances": list(finding.instances),
                            "at_um": finding.at_um,
                            "text": finding.text,
                        }
                        for finding in self.findings
                    ],
                    "notes": list(self.notes),
                    "times_s": dict(self.times_s),
                    "nets": [
                        {"net": net.net, "connected": net.connected, "through": list(net.through)}
                        for net in self.nets
                    ],
                    "crossings": {name: list(nets) for name, nets in self.crossings.items()},
                }
            },
            indent=2,
            sort_keys=True,
        )


@dataclass(frozen=True)
class _Step:
    """One polygon of a net's walk, from the port it was entered at to the port it ends at,
    and the ways through the added instances that follow it."""

    polygon: int
    entered: _Port
    left: _Port
    #: per added instance between this polygon and the next: the port entered, the port left
    ways: tuple[tuple[_Port, _Port], ...] = ()


def _at(port: _Port) -> str:
    return f"{port[0]},{port[1]}"


def _um(view: GdsFileView, x_dbu: float, y_dbu: float) -> tuple[float, float]:
    return (round(x_dbu * view.dbu, 3), round(y_dbu * view.dbu, 3))


def _straight_across(view: GdsFileView, port: _Port) -> _Port | None:
    """The nearest port of the same instance straight across from `port` (module docstring)."""
    here = view.ports[port]
    ux, uy = math.cos(math.radians(here.angle_deg)), math.sin(math.radians(here.angle_deg))
    found: list[tuple[float, _Port]] = []
    for other, there in view.ports.items():
        if other[0] != port[0] or other == port:
            continue
        turned = abs((there.angle_deg - here.angle_deg) % 360.0 - 180.0)
        dx, dy = there.x_dbu - here.x_dbu, there.y_dbu - here.y_dbu
        behind, beside = -(dx * ux + dy * uy), abs(dx * uy - dy * ux)
        if turned <= THROUGH_ANGLE_TOLERANCE_DEG and behind > 0 and beside <= THROUGH_OFFSET_DBU:
            found.append((behind, other))
    return min(found)[1] if found else None


def _way_through(view: GdsFileView, port: _Port) -> _Port | None:
    """The port the way through the instance of `port` leaves by (module docstring)."""
    across = _straight_across(view, port)
    if across is not None:
        return across
    alone = [
        other
        for other in view.ports
        if other[0] == port[0] and other != port and _straight_across(view, other) is None
    ]
    return alone[0] if len(alone) == 1 else None


def _abutting(view: GdsFileView, port: _Port, added: Collection[str]) -> list[_Port]:
    """The ports of other added instances that abut `port` (module docstring)."""
    here = view.ports[port]
    return [
        other
        for other in view.ports_at(here.x_dbu, here.y_dbu)
        if other[0] != port[0]
        and other[0] in added
        and abs((view.ports[other].angle_deg - here.angle_deg) % 360.0 - 180.0)
        <= THROUGH_ANGLE_TOLERANCE_DEG
    ]


def _ways_from(
    view: GdsFileView, net: str, via: _Port, added: Collection[str], net_of_port: dict[_Port, str]
) -> tuple[tuple[_Port, _Port], ...] | str:
    """The ways through the added instances that follow each other from the port `via`, up
    to a port a route polygon ends at; or why there is none."""
    ways: list[tuple[_Port, _Port]] = []
    while True:
        out = _way_through(view, via)
        if out is None:
            return f"{_at(via)} has no port straight across and no one other port without one"
        if not view.instance_joins(via, out):
            return f"the shapes of {via[0]} do not join its ports {via[1]} and {out[1]}"
        for port in (via, out):
            if net_of_port.setdefault(port, net) != net:
                return f"its way through {_at(via)} is also the way of {net_of_port[port]}"
            if any(port in way for way in ways):
                return "the walk through its added instances does not end"
        ways.append((via, out))
        abutting = _abutting(view, out, added)
        caps = len(view.caps_at(*out))
        if caps and not abutting:
            return tuple(ways)
        if caps or len(abutting) != 1:
            return (
                f"{caps} route polygon(s) end at port {_at(out)} and {len(abutting)} port(s) "
                "of other added instances abut it, expected one of the two"
            )
        via = abutting[0]


def _polygon_from(
    view: GdsFileView, net: str, port: _Port, net_of_polygon: dict[int, str]
) -> tuple[int, list[_Port]] | str:
    """The one strip that ends at `port` and the ports at its other end, or why there is none."""
    caps = view.caps_at(*port)
    if len(caps) != 1:
        return f"{len(caps)} route polygons end at port {_at(port)}, expected one"
    index, here = caps[0].polygon, view.ports[port]
    places: dict[tuple[int, int], list[_Port]] = {}
    for key in view.ports_of_polygon[index]:
        there = view.ports[key]
        if max(abs(there.x_dbu - here.x_dbu), abs(there.y_dbu - here.y_dbu)) > CAP_TOLERANCE_DBU:
            places.setdefault((there.x_dbu, there.y_dbu), []).append(key)
    if len(places) != 1:
        return f"the polygon at port {_at(port)} ends at {len(places) + 1} port(s), expected two"
    _, reason = view.strip_length(view.polygons[index], caps[0].length_dbu, caps[0].length_dbu)
    if reason:
        return f"the polygon at port {_at(port)} is not one strip: {reason}"
    if net_of_polygon.setdefault(index, net) != net:
        return f"its polygon at port {_at(port)} is also the polygon of {net_of_polygon[index]}"
    return index, next(iter(places.values()))


def _walk(
    view: GdsFileView,
    net: str,
    ends: NetEnds,
    added: Collection[str],
    net_of_polygon: dict[int, str],
    net_of_port: dict[_Port, str],
) -> list[_Step] | str:
    """Rule (a) on the polygons: the steps from the first port to the second, or why not."""
    for end in ends:
        if end[0] in view.instances_named_twice:
            return f"the file has two instances named {end[0]}"
        if end not in view.ports:
            return f"the file has no port {_at(end)}"
        if len(view.caps_at(*end)) != 1:
            return f"{len(view.caps_at(*end))} route polygons end at port {_at(end)}, expected one"
    steps: list[_Step] = []
    port, stop = ends
    for _ in range(len(view.polygons) + 1):
        found = _polygon_from(view, net, port, net_of_polygon)
        if isinstance(found, str):
            return found
        index, others = found
        if stop in others:
            return [*steps, _Step(index, port, stop)]
        via = next((key for key in others if key[0] in added), None)
        if via is None:
            return (
                f"the polygon from {_at(port)} ends at {_at(others[0])}, which is no port of "
                "the net and no port of an added instance"
            )
        ways = _ways_from(view, net, via, added, net_of_port)
        if isinstance(ways, str):
            return ways
        steps.append(_Step(index, port, via, ways))
        port = ways[-1][1]
    return "the walk over its polygons does not end"


def _lines(view: GdsFileView, net: str, ends: NetEnds) -> list[NetPath] | str:
    """The paths of `net`, whole or in the pieces through a crossing grid, or why none is usable."""
    if net in view.paths:
        length = view.net_length(net, ends)
        return [view.paths[net]] if length.measured else length.reason
    pieces = view.grid_pieces(net, ends)
    if not pieces:
        return "the file has no path of the net"
    unusable = next((piece.reason for piece in pieces if piece.ends is None), "")
    return unusable or [view.paths[piece.name] for piece in pieces]


def _drawing_differs(view: GdsFileView, net: str, ends: NetEnds, steps: list[_Step]) -> str:
    """Rule (a) on the paths: why the polygons of the walk are not the paths; empty when they are."""
    lines = _lines(view, net, ends)
    if isinstance(lines, str):
        return f"path: {lines}"
    drawn, lined, through = kdb.Region(), kdb.Region(), kdb.Region()
    for path in lines:
        lined.insert(view.widened(path))
    for step in steps:
        drawn.insert(view.polygons[step.polygon])
        for entered, out in step.ways:
            if _straight_across(view, entered) != out:
                continue
            a, b = view.ports[entered], view.ports[out]
            between = [kdb.Point(a.x_dbu, a.y_dbu), kdb.Point(b.x_dbu, b.y_dbu)]
            through.insert(kdb.Path(between, lines[0].width_dbu).polygon())
    left = (drawn ^ (lined - through)).sized(-LEFT_OVER_SHRINK_DBU)
    if left.is_empty():
        return ""
    box = left.bbox()
    return (
        "its polygons are not its paths widened, less the way through its added instances: "
        f"{left.area() * view.dbu * view.dbu:.4f} um2 in {left.count()} place(s) within "
        f"{_um(view, box.left, box.bottom)} to {_um(view, box.right, box.top)} um"
    )


def _polygons_of_two_nets(view: GdsFileView, nets: Mapping[str, NetEnds]) -> list[FileFinding]:
    """Rule (b) on the polygons: a merged polygon that ends at ports of two nets."""
    net_of_port = {end: name for name, ends in nets.items() for end in ends}
    findings = []
    for index, ports in sorted(view.ports_of_polygon.items()):
        carried = sorted({net_of_port[port] for port in ports if port in net_of_port})
        if len(carried) > 1:
            centre = view.polygons[index].bbox().center()
            findings.append(
                FileFinding(
                    "meet_without_crossing",
                    f"one route polygon ends at ports of {' and '.join(carried)}: the nets "
                    "touch outside an added instance",
                    tuple(carried),
                    at_um=_um(view, centre.x, centre.y),
                )
            )
    return findings


def _paths_that_meet(
    view: GdsFileView, through: Mapping[str, tuple[str, ...]]
) -> list[FileFinding]:
    """Rule (b) on the paths: an area two widened paths cover outside an instance both run through."""
    widened = {name: view.widened(path) for name, path in view.paths.items() if not path.reason}
    strips = kdb.Region()
    for polygon in widened.values():
        strips.insert(polygon)
    findings = []
    for piece in strips.merged(False, 2).sized(-LEFT_OVER_SHRINK_DBU).each():
        box, area = piece.bbox(), kdb.Region(piece)
        meeting = sorted(
            {
                _PIECE_SUFFIX.sub("", name)
                for name, polygon in widened.items()
                if polygon.bbox().touches(box) and not (kdb.Region(polygon) & area).is_empty()
            }
        )
        if len(meeting) == 2 and any(
            instance.box.contains(box.center())
            and all(name in through.get(net, ()) for net in meeting)
            for name, instance in view.instances.items()
        ):
            continue
        at_um = _um(view, box.center().x, box.center().y)
        findings.append(
            FileFinding(
                "meet_without_crossing",
                f"the paths of {' and '.join(meeting)} meet at {at_um} um and no added "
                "instance stands there that both run through",
                tuple(meeting),
                at_um=at_um,
            )
        )
    return findings


class _Boxes:
    """Boxes by their number, asked for those that touch a box.

    `touching` gives the numbers a loop over the boxes with `kdb.Box.touches` gives, in
    rising order: two boxes touch when they overlap or share a side or a corner, and an
    empty box touches none. The four sides are held as arrays, so that a question costs
    four comparisons of arrays and no call per box.
    """

    def __init__(self, boxes: Sequence[kdb.Box]) -> None:
        kept = [number for number, box in enumerate(boxes) if not box.empty()]
        self._numbers = np.array(kept, dtype=np.int64)
        sides = np.array(
            [[boxes[n].left, boxes[n].bottom, boxes[n].right, boxes[n].top] for n in kept],
            dtype=np.int64,
        ).reshape(len(kept), 4)
        self._left, self._bottom, self._right, self._top = sides.T

    def touching(self, box: kdb.Box) -> list[int]:
        if box.empty():
            return []
        touched = (
            (self._left <= box.right)
            & (self._right >= box.left)
            & (self._bottom <= box.top)
            & (self._top >= box.bottom)
        )
        return [int(number) for number in self._numbers[touched]]


def _routes_on_instances(
    view: GdsFileView,
    nets: Mapping[str, NetEnds],
    through: Mapping[str, tuple[str, ...]],
    net_of_polygon: Mapping[int, str],
) -> list[FileFinding]:
    """Rule (c): a route on the shapes of an instance that owns none of its ports and that
    it does not run through. One finding per net and instance, with the layers and the area."""
    routes = kdb.Region()
    for polygon in view.polygons:
        routes.insert(polygon)
    # The shapes of an instance lie within its box: the routes are cut to the boxes once,
    # and each layer is cut from what is left, which is the same area as the routes cut
    # with the layer (issue 202: the cut of all routes per layer was most of this rule).
    routes = routes & view.boxes_of_the_instances()
    names = list(view.instances)
    boxes_of_instances = _Boxes([view.instances[name].box for name in names])
    boxes_of_polygons = _Boxes([polygon.bbox() for polygon in view.polygons])
    # per (net or "", instance or ""): the first place, the layers, the area in dbu2
    hits: dict[tuple[str, str], tuple[kdb.Point, list[str], list[int]]] = {}
    for layer in view.layers():
        if layer == tuple(CENTERLINE_LAYER):
            continue
        for piece in (routes & view.shapes_below_top(layer)).sized(-LEFT_OVER_SHRINK_DBU).each():
            box, near = piece.bbox(), kdb.Region(piece.sized(LEFT_OVER_SHRINK_DBU + 1))
            touched = {
                names[number]
                for number in boxes_of_instances.touching(box)
                if not (view.instance_shapes(names[number], layer) & near).is_empty()
            }
            for index in boxes_of_polygons.touching(box):
                if (kdb.Region(view.polygons[index]) & near).is_empty():
                    continue
                net = net_of_polygon.get(index, "")
                own = {end[0] for end in nets.get(net, ())} | set(through.get(net, ()))
                for foreign in sorted(touched - own) if touched else [""]:
                    _, layers, areas = hits.setdefault((net, foreign), (box.center(), [], []))
                    layers.append(f"{layer[0]}/{layer[1]}")
                    areas.append(piece.area())
    return [
        FileFinding(
            "route_on_instance",
            f"{net or 'a route shape of no net'} lies on "
            f"{instance or 'an instance without a name'} on layer(s) "
            f"{', '.join(dict.fromkeys(layers))}, first at {_um(view, at.x, at.y)} um "
            f"({sum(areas) * view.dbu * view.dbu:.4f} um2 after the shrink)",
            (net,) if net else (),
            (instance,) if instance else (),
            _um(view, at.x, at.y),
        )
        for (net, instance), (at, layers, areas) in hits.items()
    ]


def _routes_on_the_given_top(
    view: GdsFileView, net_of_polygon: Mapping[int, str]
) -> list[FileFinding]:
    """Rule (c) for what the top cell of the given file drew on the route layer: a route
    polygon that overlaps or touches it. The shapes stand for a foreign instance of every net."""
    findings = []
    for index, polygon in enumerate(view.polygons):
        touched = view.given_top_shapes.interacting(kdb.Region(polygon))
        if touched.is_empty():
            continue
        net, at = net_of_polygon.get(index, ""), (kdb.Region(polygon) & touched).bbox()
        at = touched.bbox() if at.empty() else at
        findings.append(
            FileFinding(
                "route_on_instance",
                f"{net or 'a route shape of no net'} lies on or touches what the top cell "
                f"of the given file draws on the route layer ({view.given_top_instance}), "
                f"first at {_um(view, at.center().x, at.center().y)} um",
                (net,) if net else (),
                (view.given_top_instance,),
                _um(view, at.center().x, at.center().y),
            )
        )
    return findings


def _route_shapes_of_no_net(
    view: GdsFileView, nets: Mapping[str, NetEnds], net_of_polygon: Mapping[int, str]
) -> list[FileFinding]:
    """Rule (c): the merged route polygons no walk reached and that end at no port of a net."""
    of_a_net = {end for ends in nets.values() for end in ends}
    findings = []
    for index, polygon in enumerate(view.polygons):
        if index in net_of_polygon or of_a_net & set(view.ports_of_polygon.get(index, ())):
            continue
        box = polygon.bbox()
        findings.append(
            FileFinding(
                "route_shape_of_no_net",
                f"a polygon of the route layer within {_um(view, box.left, box.bottom)} to "
                f"{_um(view, box.right, box.top)} um belongs to no net",
                at_um=_um(view, box.center().x, box.center().y),
            )
        )
    return findings


def check_connectivity(
    view: GdsFileView,
    nets: Mapping[str, NetEnds],
    circuit_instances: Collection[str],
    gds_file: Path | str = "",
    read_s: float = 0.0,
) -> GdsConnectivityCheck:
    """Rules (a) to (c) of the module docstring on a file that was read.

    `nets` are the nets of the circuit, each with its two ports;
    `circuit_instances` the instance names of the circuit: every other
    named instance of the file is an added one. `read_s` is the time the
    read took, for `times_s`.
    """
    times_s = {"read": read_s}
    started = time.perf_counter()

    def timed(part: str) -> None:
        nonlocal started
        times_s[part] = time.perf_counter() - started
        started = time.perf_counter()

    added = set(view.instances) - set(circuit_instances)
    net_of_polygon: dict[int, str] = {}
    net_of_port: dict[_Port, str] = {}
    walks = {
        name: _walk(view, name, ends, added, net_of_polygon, net_of_port)
        for name, ends in sorted(nets.items())
    }
    timed("walk")
    problems = {name: walk for name, walk in walks.items() if isinstance(walk, str)}
    if view.has_paths:
        for name, walk in walks.items():
            if not isinstance(walk, str) and (
                reason := _drawing_differs(view, name, nets[name], walk)
            ):
                problems[name] = reason
    timed("drawings")
    findings = [
        FileFinding("not_connected", f"{name}: {reason}", (name,))
        for name, reason in sorted(problems.items())
    ]
    through = {
        name: tuple(entered[0] for step in walk for entered, _ in step.ways)
        for name, walk in walks.items()
        if not isinstance(walk, str)
    }
    port_count = {name: sum(1 for port in view.ports if port[0] == name) for name in added}
    crossings = {
        name: tuple(net for net, instances in through.items() if name in instances)
        for name in sorted(added)
        if port_count[name]
    }
    findings += _polygons_of_two_nets(view, nets)
    if view.has_paths:
        findings += _paths_that_meet(view, through)
    timed("crossings")
    findings += _routes_on_instances(view, nets, through, net_of_polygon)
    findings += _routes_on_the_given_top(view, net_of_polygon)
    findings += _route_shapes_of_no_net(view, nets, net_of_polygon)
    timed("overlaps")
    return GdsConnectivityCheck(
        str(gds_file),
        view.has_paths,
        tuple(NetInFile(name, name not in problems, through.get(name, ())) for name in walks),
        crossings,
        tuple(findings),
        tuple(
            f"the added instance {name} with {port_count[name]} ports carries "
            f"{len(of_instance)} net(s)"
            for name, of_instance in crossings.items()
            if len(of_instance) < max(port_count[name] // 2, 1)
        ),
        times_s,
    )


def not_checked(gds_file: Path | str, reason: str, read_s: float = 0.0) -> GdsConnectivityCheck:
    """The result for a file the rules could not be applied to: `reason` is its one finding."""
    finding = FileFinding("not_checked", f"the file was not checked: {reason}")
    return GdsConnectivityCheck(str(gds_file), False, (), {}, (finding,), times_s={"read": read_s})


def check_written_connectivity(
    gds_file: Path | str, nets: Mapping[str, NetEnds], circuit_instances: Collection[str]
) -> GdsConnectivityCheck:
    """Read `gds_file` and check it (`check_connectivity`).

    Raises:
        ValueError: the file cannot be read as a layout, as for the command.
    """
    started = time.perf_counter()
    view = GdsFileView.read(gds_file)
    return check_connectivity(
        view, nets, circuit_instances, gds_file, time.perf_counter() - started
    )


def report_connectivity(circuit: str, gds_file: Path) -> int:
    """Print what `gds_file` does not hold of `circuit` (the command `connectivity`).

    One line per finding and per note, and a last line `CONNECTIVITY ...`
    with the counts. Returns 0 when there is no finding and 1 otherwise.

    Raises:
        ValueError: the file, or the GDS of the circuit, cannot be read as a layout with
            one top cell, or a net cannot be named.
    """
    # imported here: reading a circuit loads every circuit source
    from photonic_router.circuits import is_gds_circuit, read_circuit

    started = time.perf_counter()
    given_top = None
    if is_gds_circuit(circuit):
        # imported here for the same reason
        from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE

        given_top = given_top_shapes(circuit, OWN_SHAPES_INSTANCE)
    view = GdsFileView.read(gds_file, given_top=given_top)
    read_s = time.perf_counter() - started
    schematic = read_circuit(circuit).schematic
    check = check_connectivity(
        view,
        net_ends_of_schematic(schematic),
        set(schematic.netlist.instances),
        gds_file,
        read_s,
    )
    lines = [f"FINDING {finding.kind}: {finding.text}" for finding in check.findings]
    lines += [f"NOTE {note}" for note in check.notes]
    lines.append(f"CONNECTIVITY file={gds_file} {check.counts()} notes={len(check.notes)}")
    sys.stdout.write("\n".join(lines) + "\n")
    return 0 if check.passed else 1

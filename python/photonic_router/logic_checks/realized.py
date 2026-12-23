"""Stage "realized": the polygons of the routed layout against the records they were made from.

`check_realized` reads the `RealizedNets` that `route_match_and_realize`
reports (`routing.stage_observer`): the routed layout, the records, the
route layer and width, and the crossing plan info with the crossing
components that were placed. A net's *polygons* are the polygons of the
layout's top cell on the route layer that hold more of this net's
centerline than of any other; lengths and coordinates are in um.

A net without crossing is one polygon from port to port. At a crossing
component both nets are cut: the component carries the light across, so a
net with k crossings is k + 1 polygons and its centerline runs through k
component footprints. A net with a meander (path-length matching) has the
meander in its centerline and carries the plan it came from beside it
(`meander_auto_plan`); it is checked like every other net.

`check_verified` reads phase 8's product before that: the records after
the repair loops and the realized crossings that are still illegal.

Errors:

- `realized.illegal_crossing_left`: phase 8 hands on a realized crossing
  that is still illegal after its repair rounds
- `realized.polygon_not_simple`: a polygon on the route layer is not a
  valid simple polygon
- `realized.net_without_polygon`: a record has no polygon
- `realized.polygon_without_net`: a polygon holds no record's centerline
- `realized.pieces_not_the_crossings`: a net does not have one polygon more
  than it has crossing components
- `realized.port_not_in_polygon`: the centre of a net's source or target
  port lies in none of the net's polygons
- `realized.centerline_uncovered`: a stretch of a centerline lies neither
  in the net's polygons nor in the footprint of one of its crossing
  components
- `realized.length_not_the_record`: the length of a net's polygons, their
  area divided by the route width, is not the length of the centerline
  inside them (to `LENGTH_TOLERANCE`, relative). It catches a wrong
  width and a missing or doubled piece; the length to the nanometre is
  held by the check of the written file in a run with matching
  (`verify.gds_length_check`)
- `realized.nets_overlap`: polygons of two nets overlap
- `realized.judged_piece_outside_route`: what the hand-off asked of the
  foreign shapes at a port before the search, and refuses a port for
  (`blocked_ports`), does not hold of the net's polygons and crossing
  footprints. The fan-out stub lies outside them, or they cover less of
  the slices of the start than a route that passes them: each by more
  than `JUDGED_PIECE_TOLERANCE_UM2`. Every end of every routed net the
  hand-off asked about is held against it; a net without a polygon as
  well, with nothing to lie in

Notes:

- `realized.net_with_meander`: a net whose polygon carries a meander
- `realized.start_not_asked`: an end of a routed net of which the
  hand-off asked nothing before the search (a port that does not face
  along the heading of its state, a bend radius of at most half a route
  width), so nothing is compared at it; one note per such end
"""

from __future__ import annotations

import math
from collections import Counter
from typing import Any

import shapely

from photonic_router.logic_checks.findings import ERROR, NOTE, Finding
from photonic_router.logic_checks.matching import check_layout_matching
from photonic_router.logic_checks.records import grid_line_length_um

EDGE_TOLERANCE_UM = 2e-3
"""Polygons are on the layout's database grid (1 nm); a centerline is not."""
UNCOVERED_TOLERANCE_UM = 1e-2
LENGTH_TOLERANCE = 5e-3
"""Relative; an arc is drawn as a polygon, 0.11 % is the most seen."""
OVERLAP_TOLERANCE_UM2 = 1e-6
JUDGED_PIECE_TOLERANCE_UM2 = 5e-3
"""The area of what the hand-off asked of the foreign shapes at a port
that may lie outside its route: half of the area the verifier lets a
route lie on a shape (`MIN_OBSTACLE_OVERLAP_AREA_UM2`). The edges of a
stub lie on the polygon's edges, which are on the database grid, and an
arc is drawn as a polygon."""


def route_layer_polygons(layout: Any, route_layer: tuple[int, int]) -> list[shapely.Polygon]:
    """The polygons of the layout's top cell on the route layer, in um."""
    dbu = float(layout.kcl.dbu)
    layer_index = layout.kcl.layout.layer(*route_layer)
    polygons = []
    for shape in layout.kdb_cell.shapes(layer_index).each():
        polygon = shape.polygon
        if polygon is None:
            continue
        hull = [(point.x * dbu, point.y * dbu) for point in polygon.each_point_hull()]
        holes = [
            [(point.x * dbu, point.y * dbu) for point in polygon.each_point_hole(index)]
            for index in range(polygon.holes())
        ]
        polygons.append(shapely.Polygon(hull, holes))
    return polygons


def check_verified(verified: Any) -> list[Finding]:
    """The statement about phase 8's product (a `VerifiedRecords`)."""
    return [
        Finding(
            "realized.illegal_crossing_left",
            ERROR,
            f"{item.get('net_name_a')} x {item.get('net_name_b')}",
            str(item.get("reason")),
        )
        for item in verified.illegal_realized_crossings
    ]


def check_realized(realized: Any) -> list[Finding]:
    """The statements about the realized polygons of `realized` (a `RealizedNets`)."""
    polygons = route_layer_polygons(realized.routed_layout, realized.route_layer)
    info = realized.crossing_plan_info
    components = (info.realized_crossing_components if info is not None else None) or []
    width_um = float(realized.route_width_um)
    findings = check_polygons(
        polygons,
        realized.records,
        width_um,
        components,
        getattr(realized, "judged_at_the_ports_by_net", None),
    )
    if realized.matched is not None:
        measured = polygon_lengths_um(polygons, realized.records, width_um, components)
        lengths = drawn_centerline_lengths_um(
            realized.records, float(realized.routed_layout.kcl.dbu)
        )
        findings.extend(
            check_layout_matching(
                realized.matched, {name: lengths[name] for name in measured if name in lengths}
            )
        )
    return findings


def drawn_centerline_lengths_um(records: list[Any], dbu_um: float) -> dict[str, float]:
    """Per net name, the length on the grid of the centre line its polygon is drawn from.

    The polygon of a net is its centre line widened to the route width
    (`records.polygon_realization`): the points of the record's
    `corrected_centerline_um`, a meander among them. The length of that
    line of points on the grid of the layout (`dbu_um`,
    `records.grid_line_length_um`) is the length the file holds; the area
    of the polygon by the route width is not (a meander
    of 10 mm is some 36 000 points, and the measure is off by up to a
    micrometre, issue 148). A net whose record has no centre line is left
    out.
    """
    lengths: dict[str, float] = {}
    for record in records:
        points = [(float(x), float(y)) for x, y in record.corrected_centerline_um or ()]
        if len(points) < 2:
            continue
        lengths[str(record.net_name)] = grid_line_length_um(points, dbu_um)
    return lengths


def polygon_lengths_um(
    polygons: list[shapely.Polygon],
    records: list[Any],
    route_width_um: float,
    crossing_components: list[Any],
) -> dict[str, float]:
    """Per net name, the length drawn on the route layer: polygon area by route width.

    The measure of `realized.length_not_the_record`, to its relative
    tolerance; the arrivals are compared on `drawn_centerline_lengths_um`.
    Only the nets whose polygons hold their whole length: a net through a
    crossing component is left out (the component's footprint is not a
    route polygon), and so is a net without a polygon.
    """
    valid = [polygon for polygon in polygons if polygon.is_valid]
    lines = [shapely.LineString(record.corrected_centerline_um) for record in records]
    pieces = _pieces_by_record(valid, lines)
    crossed = set(_footprints_by_net(crossing_components))
    return {
        str(record.net_name): sum(float(valid[index].area) for index in pieces[number])
        / route_width_um
        for number, record in enumerate(records)
        if number in pieces and str(record.net_name) not in crossed
    }


def check_polygons(
    polygons: list[shapely.Polygon],
    records: list[Any],
    route_width_um: float,
    crossing_components: list[Any],
    judged_at_the_ports_by_net: dict[str, tuple[Any, Any]] | None = None,
) -> list[Finding]:
    """`check_realized` on polygons that were already read from the layout.

    `crossing_components` are the records of the crossing components that
    were placed (`CrossingPlanInfo.realized_crossing_components`),
    `judged_at_the_ports_by_net` what the hand-off held against the foreign
    shapes at the ports (`RealizedNets.judged_at_the_ports_by_net`).
    """
    findings = [
        Finding("realized.polygon_not_simple", ERROR, f"polygon {index}", _where(polygon))
        for index, polygon in enumerate(polygons)
        if not polygon.is_valid
    ]
    polygons = [polygon for polygon in polygons if polygon.is_valid]
    lines = [shapely.LineString(record.corrected_centerline_um) for record in records]
    pieces = _pieces_by_record(polygons, lines)
    owned = {index for indices in pieces.values() for index in indices}
    findings.extend(
        Finding("realized.polygon_without_net", ERROR, f"polygon {index}", _where(polygon))
        for index, polygon in enumerate(polygons)
        if index not in owned
    )
    footprints = _footprints_by_net(crossing_components)
    for number, (record, line) in enumerate(zip(records, lines, strict=True)):
        own = [polygons[index] for index in pieces.get(number, ())]
        crossed = footprints.get(str(record.net_name), [])
        if own:
            findings.extend(_net_findings(record, line, own, crossed, route_width_um))
        else:
            findings.append(Finding("realized.net_without_polygon", ERROR, record.net_name))
        judged = (judged_at_the_ports_by_net or {}).get(str(record.net_name))
        if judged:
            findings.extend(_judged_piece_findings(record, own, crossed, route_width_um, judged))
    findings.extend(_overlap_findings(polygons, pieces, records))
    return findings


def _judged_piece_findings(
    record: Any,
    own: list[shapely.Polygon],
    footprints: list[shapely.Polygon],
    route_width_um: float,
    judged: tuple[Any, Any],
) -> list[Finding]:
    """What the hand-off held against the foreign shapes at the two ports of a net, against
    the net's polygons.

    `judged` are the two `JudgedAtAPort` of the net, source and target.
    The fan-out stub, as wide as a route, lies in the polygons, and of
    every slice of the start all but its spare area is covered by them.
    A net without a polygon is held against nothing, so each of these is
    a finding. An end of which nothing was asked is a note
    (`realized.start_not_asked`), so that what was not compared is counted.
    """
    body = shapely.union_all([polygon.buffer(EDGE_TOLERANCE_UM) for polygon in (*own, *footprints)])
    half_width_um = route_width_um / 2.0
    findings: list[Finding] = []
    for role, at_port in zip(("source", "target"), judged, strict=True):
        if not at_port.slices and len(at_port.stub_um) < 2:
            findings.append(Finding("realized.start_not_asked", NOTE, f"{record.net_name} {role}"))
        if len(at_port.stub_um) >= 2:
            stub = shapely.LineString(at_port.stub_um).buffer(half_width_um, cap_style="flat")
            outside_um2 = float(stub.difference(body).area)
            if outside_um2 > JUDGED_PIECE_TOLERANCE_UM2:
                findings.append(_outside(record, role, "fan-out stub", outside_um2, stub))
        if at_port.slices:
            # a route that passes a slice covers all of it but its spare area
            rings = [shapely.Polygon(piece.ring_um) for piece in at_port.slices]
            missing_um2 = math.fsum(
                max(0.0, float(ring.area - piece.spare_um2() - ring.intersection(body).area))
                for ring, piece in zip(rings, at_port.slices, strict=True)
            )
            if missing_um2 > JUDGED_PIECE_TOLERANCE_UM2:
                findings.append(
                    _outside(record, role, "start", missing_um2, shapely.union_all(rings))
                )
    return findings


def _outside(record: Any, role: str, name: str, outside_um2: float, area: Any) -> Finding:
    x_min, y_min, x_max, y_max = area.bounds
    return Finding(
        "realized.judged_piece_outside_route",
        ERROR,
        f"{record.net_name} {role} {name}",
        f"{outside_um2:.3f} um2 of it not covered by the route, in the box "
        f"({x_min:.3f}, {y_min:.3f}) .. ({x_max:.3f}, {y_max:.3f}) um",
    )


def _where(polygon: shapely.Polygon) -> str:
    x_min, y_min, x_max, y_max = polygon.bounds
    return f"box ({x_min:.3f}, {y_min:.3f}) .. ({x_max:.3f}, {y_max:.3f})"


def _pieces_by_record(
    polygons: list[shapely.Polygon], lines: list[shapely.LineString]
) -> dict[int, list[int]]:
    """Per record number, the polygons that hold more of its centerline than of any other."""
    tree = shapely.STRtree(lines)
    pieces: dict[int, list[int]] = {}
    for index, polygon in enumerate(polygons):
        grown = polygon.buffer(EDGE_TOLERANCE_UM)
        best, best_length = None, 0.0
        for number in sorted(int(candidate) for candidate in tree.query(grown)):
            length = float(grown.intersection(lines[number]).length)
            if length > best_length:
                best, best_length = number, length
        if best is not None:
            pieces.setdefault(best, []).append(index)
    return pieces


def _footprints_by_net(crossing_components: list[Any]) -> dict[str, list[shapely.Polygon]]:
    """Per net name, the footprints of its crossing components."""
    footprints: dict[str, list[shapely.Polygon]] = {}
    for component in crossing_components:
        footprint = shapely.Polygon(component["crossing_footprint_polygon_um"])
        for key in ("net_name_a", "net_name_b"):
            footprints.setdefault(str(component[key]), []).append(footprint)
    return footprints


def _net_findings(
    record: Any,
    line: shapely.LineString,
    own: list[shapely.Polygon],
    footprints: list[shapely.Polygon],
    route_width_um: float,
) -> list[Finding]:
    name = record.net_name
    findings: list[Finding] = []
    if len(own) != len(footprints) + 1:
        findings.append(
            Finding(
                "realized.pieces_not_the_crossings",
                ERROR,
                name,
                f"{len(own)} polygon(s), {len(footprints)} crossing component(s)",
            )
        )
    body = shapely.union_all([polygon.buffer(EDGE_TOLERANCE_UM) for polygon in own])
    for role, centre in (
        ("source", record.source_port_center_um),
        ("target", record.target_port_center_um),
    ):
        if centre is not None and not body.contains(shapely.Point(centre)):
            findings.append(Finding("realized.port_not_in_polygon", ERROR, f"{name} {role}"))
    polygon_um = sum(float(polygon.area) for polygon in own) / route_width_um
    if record.meander_auto_plan is not None:
        findings.append(Finding("realized.net_with_meander", NOTE, name))
    covered = shapely.union_all(
        [body, *(footprint.buffer(EDGE_TOLERANCE_UM) for footprint in footprints)]
    )
    uncovered_um = float(line.difference(covered).length)
    if uncovered_um > UNCOVERED_TOLERANCE_UM:
        findings.append(
            Finding(
                "realized.centerline_uncovered",
                ERROR,
                name,
                f"{uncovered_um:.3f} um outside its polygons and crossing footprints",
            )
        )
    expected_um = float(line.intersection(body).length)
    if abs(polygon_um - expected_um) > LENGTH_TOLERANCE * max(expected_um, 1.0):
        findings.append(
            Finding(
                "realized.length_not_the_record",
                ERROR,
                name,
                f"polygons {polygon_um:.3f} um, the centerline inside them {expected_um:.3f} um",
            )
        )
    return findings


def _overlap_findings(
    polygons: list[shapely.Polygon], pieces: dict[int, list[int]], records: list[Any]
) -> list[Finding]:
    owner = {index: number for number, indices in pieces.items() for index in indices}
    tree = shapely.STRtree(polygons)
    overlaps: Counter[tuple[int, int]] = Counter()
    for index, polygon in enumerate(polygons):
        for other in sorted(int(candidate) for candidate in tree.query(polygon)):
            if other <= index or owner.get(other) == owner.get(index):
                continue
            if index not in owner or other not in owner:
                continue
            if float(polygon.intersection(polygons[other]).area) > OVERLAP_TOLERANCE_UM2:
                first, second = sorted((owner[index], owner[other]))
                overlaps[(first, second)] += 1
    return [
        Finding(
            "realized.nets_overlap",
            ERROR,
            f"{records[first].net_name} x {records[second].net_name}",
            f"{count} pair(s) of polygons",
        )
        for (first, second), count in sorted(overlaps.items())
    ]

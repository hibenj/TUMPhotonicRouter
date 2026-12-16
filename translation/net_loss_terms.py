"""Per-net terms of an insertion-loss evaluation, counted on the finished routes.

This module only counts. It reads the routed records after the search and
writes one extra file next to the verification reports,
``build/verification/<benchmark>_net_loss_terms.json``; it changes no route,
no order, no geometry and no existing report. `scripts/results/insertion_loss.py`
turns the terms into decibels.

Per routed record (a net, or with pre-placed crossing tiles a route piece):

* ``length_um``: the record's length (the corrected centre line where the
  endpoints were corrected, otherwise the sum of the route's primitives),
* ``bend_degrees``: sum of the absolute turning of the route's primitives
  (45 degrees per 45-degree turn, 90 per 90-degree turn; the same count as
  ``_segment_bend_units`` in translation/route_rust_crossing_plan.py),
* ``centerline_turning_degrees``: sum of the absolute turning of the corrected
  centre line, where the record has one (it includes the small jogs of the
  endpoint correction; a second measure, not the default),
* ``crossing_count``: the crossings the run realized on this net, or null
  when the run routed without crossings (pre-placed tiles),
* the instance and port at both ends.

Per pre-placed element (crossing tile, corner tile, bare corner, static link):
its ports and, for each pair of ports that light passes between, the length,
bend degrees and crossing count inside the element. A crossing is passed
straight: the pair is the two opposite ports of the crossing.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

PREPLACED_ELEMENT_PREFIXES = ("crossing_tile_", "crossing_link_", "crossing_grid_stage")
_POSITION_TOLERANCE_UM = 0.02


def route_bend_degrees(route_obj: object) -> float:
    """Sum of absolute turning of the route's primitives, in degrees."""
    degrees = 0.0
    for raw_segment in getattr(route_obj, "segments", []) or []:
        try:
            kind = str(raw_segment.get("kind", ""))
        except AttributeError:
            continue
        if kind == "turn45":
            degrees += 45.0
        elif kind and kind != "straight":
            degrees += 90.0
    return degrees


def polyline_turning_degrees(points: Sequence[Sequence[float]]) -> float:
    """Sum of the absolute direction changes along a polyline, in degrees."""
    total = 0.0
    previous: float | None = None
    for a, b in zip(points, points[1:]):
        dx = float(b[0]) - float(a[0])
        dy = float(b[1]) - float(a[1])
        if dx * dx + dy * dy < 1e-18:
            continue
        heading = math.degrees(math.atan2(dy, dx))
        if previous is not None:
            total += abs((heading - previous + 180.0) % 360.0 - 180.0)
        previous = heading
    return total


def _port_xy(port: object) -> tuple[float, float]:
    center = getattr(port, "dcenter", None)
    if center is None:
        center = getattr(port, "center")
    return (float(center[0]), float(center[1]))


def _same_point(a: tuple[float, float], b: tuple[float, float]) -> bool:
    return (
        abs(a[0] - b[0]) <= _POSITION_TOLERANCE_UM and abs(a[1] - b[1]) <= _POSITION_TOLERANCE_UM
    )


def _turning_between_ports(port_in: object, port_out: object) -> float:
    """Turning of light that enters at ``port_in`` and leaves at ``port_out``
    (port orientations point out of the component)."""
    heading_in = float(getattr(port_in, "orientation")) + 180.0
    heading_out = float(getattr(port_out, "orientation"))
    return abs((heading_out - heading_in + 180.0) % 360.0 - 180.0)


def element_through_paths(cell: object) -> list[dict[str, object]]:
    """The light paths through one pre-placed element, port to port.

    The element is built from references only: PDK crossings (four ports,
    light passes between the two opposite ports), straights and bends (two
    ports). From each port of the element the chain of references is followed
    to the port where it leaves. A piece that cannot be followed is reported
    with ``resolved: false`` rather than guessed."""
    top_ports = {str(port.name): port for port in getattr(cell, "ports")}
    pieces: list[dict[str, Any]] = []
    for ref in getattr(cell, "insts"):
        ports = list(ref.ports)
        pieces.append({"ref": ref, "ports": ports, "xy": [_port_xy(p) for p in ports]})

    def partner_index(piece: dict[str, Any], index: int) -> int | None:
        ports = piece["ports"]
        if len(ports) == 2:
            return 1 - index
        if len(ports) == 4:
            opposite = (float(ports[index].orientation) + 180.0) % 360.0
            matches = [
                i
                for i, port in enumerate(ports)
                if i != index and abs((float(port.orientation) - opposite + 180.0) % 360.0 - 180.0) < 1.0
            ]
            return matches[0] if len(matches) == 1 else None
        return None

    paths: list[dict[str, object]] = []
    seen: set[str] = set()
    for name, port in top_ports.items():
        if name in seen:
            continue
        position = _port_xy(port)
        length_um = 0.0
        bend_degrees = 0.0
        crossing_count = 0
        resolved = True
        used: set[int] = set()
        leave: str | None = None
        while True:
            hit = None
            for piece_index, piece in enumerate(pieces):
                if piece_index in used:
                    continue
                for port_index, xy in enumerate(piece["xy"]):
                    if _same_point(xy, position):
                        hit = (piece_index, port_index)
                        break
                if hit is not None:
                    break
            if hit is None:
                resolved = False
                break
            piece_index, port_index = hit
            piece = pieces[piece_index]
            other = partner_index(piece, port_index)
            if other is None:
                resolved = False
                break
            used.add(piece_index)
            port_in, port_out = piece["ports"][port_index], piece["ports"][other]
            xy_in, xy_out = piece["xy"][port_index], piece["xy"][other]
            if len(piece["ports"]) == 4:
                crossing_count += 1
                length_um += math.hypot(xy_out[0] - xy_in[0], xy_out[1] - xy_in[1])
            else:
                turning = _turning_between_ports(port_in, port_out)
                info_length = None
                try:
                    info_length = float(piece["ref"].cell.info["length"])
                except (KeyError, TypeError, ValueError, AttributeError):
                    info_length = None
                if info_length is None:
                    if turning > 1e-6:
                        resolved = False
                        break
                    info_length = math.hypot(xy_out[0] - xy_in[0], xy_out[1] - xy_in[1])
                length_um += info_length
                bend_degrees += turning
            position = xy_out
            ends = [
                other_name
                for other_name, other_port in top_ports.items()
                if other_name != name and _same_point(_port_xy(other_port), position)
            ]
            if ends:
                leave = ends[0]
                break
        if leave is not None:
            seen.add(leave)
        seen.add(name)
        paths.append(
            {
                "ports": [name, leave],
                "length_um": length_um,
                "bend_degrees": bend_degrees,
                "crossing_count": crossing_count,
                "resolved": bool(resolved and leave is not None),
            }
        )
    return paths


def _preplaced_elements(schematic: object, unrouted_layout: object) -> list[dict[str, object]]:
    try:
        instance_names = list(schematic.netlist.instances)  # type: ignore[attr-defined]
    except AttributeError:
        return []
    wanted = {name for name in instance_names if str(name).startswith(PREPLACED_ELEMENT_PREFIXES)}
    if not wanted:
        return []
    paths_by_cell: dict[str, list[dict[str, object]]] = {}
    elements: list[dict[str, object]] = []
    for inst in getattr(unrouted_layout, "insts"):
        if inst.name not in wanted:
            continue
        cell = inst.cell
        if cell.name not in paths_by_cell:
            paths_by_cell[cell.name] = element_through_paths(cell)
        elements.append(
            {
                "instance": str(inst.name),
                "component": str(cell.name),
                "ports": {
                    str(port.name): {
                        "center_um": list(_port_xy(port)),
                        "orientation_deg": float(port.orientation),
                    }
                    for port in inst.ports
                },
                "through_paths": paths_by_cell[cell.name],
            }
        )
    elements.sort(key=lambda element: str(element["instance"]))
    return elements


def build_net_loss_terms(
    *,
    benchmark_name: str,
    schematic: object,
    unrouted_layout: object,
    routed_records: Iterable[object],
    crossing_plan_info: object,
) -> dict[str, object]:
    crossing_count_by_net_id: dict[int, int] | None = None
    crossing_count_source: str | None = None
    if isinstance(crossing_plan_info, Mapping) and bool(crossing_plan_info.get("enabled", False)):
        crossing_count_by_net_id = {}
        model = crossing_plan_info.get("insertion_loss_model")
        if isinstance(model, Mapping):
            crossing_count_source = str(model.get("crossing_count_source"))
        for entry in crossing_plan_info.get("insertion_loss_by_net", ()) or ():
            if isinstance(entry, Mapping) and entry.get("net_id") is not None:
                crossing_count_by_net_id[int(entry["net_id"])] = int(entry.get("crossing_count", 0))

    nets: list[dict[str, object]] = []
    for record in routed_records:
        route_obj = getattr(record, "route_obj", None)
        centerline = [
            (float(p[0]), float(p[1])) for p in (getattr(record, "corrected_centerline_um", ()) or ())
        ]
        net_id = getattr(record, "net_id", None)
        crossing_count: int | None = None
        if crossing_count_by_net_id is not None and net_id is not None:
            crossing_count = int(crossing_count_by_net_id.get(int(net_id), 0))
        source = getattr(record, "source")
        target = getattr(record, "target")
        nets.append(
            {
                "net_name": str(getattr(record, "net_name")),
                "net_id": int(net_id) if net_id is not None else None,
                "source": {"instance": str(source.instance), "port": str(source.port)},
                "target": {"instance": str(target.instance), "port": str(target.port)},
                "length_um": float(getattr(record, "total_length_um")),
                "primitive_length_um": float(getattr(route_obj, "total_length_um", float("nan"))),
                "bend_degrees": route_bend_degrees(route_obj),
                "centerline_turning_degrees": (
                    polyline_turning_degrees(centerline) if len(centerline) >= 2 else None
                ),
                "centerline_point_count": len(centerline),
                "crossing_count": crossing_count,
                "has_meander": getattr(record, "meander_auto_plan", None) is not None,
                "waypoint_cells": [
                    [int(p[0]), int(p[1])]
                    for p in (getattr(route_obj, "compressed_waypoints", ()) or ())
                ],
            }
        )
    return {
        "benchmark": str(benchmark_name),
        "bend_degrees_definition": (
            "sum of absolute turning of the route's primitives: 45 per 45-degree turn, "
            "90 per 90-degree turn"
        ),
        "crossing_count_source": crossing_count_source,
        "nets": nets,
        "preplaced_elements": _preplaced_elements(schematic, unrouted_layout),
    }


def write_net_loss_terms(
    *,
    benchmark_name: str,
    schematic: object,
    unrouted_layout: object,
    routed_records: Iterable[object],
    crossing_plan_info: object,
    output_dir: Path = Path("build") / "verification",
) -> Path | None:
    """Write the terms file. A failure here is printed and never stops a run."""
    try:
        payload = build_net_loss_terms(
            benchmark_name=benchmark_name,
            schematic=schematic,
            unrouted_layout=unrouted_layout,
            routed_records=routed_records,
            crossing_plan_info=crossing_plan_info,
        )
        output_path = output_dir / f"{benchmark_name.lower()}_net_loss_terms.json"
        output_dir.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(payload, sort_keys=True), encoding="utf-8")
    except Exception as exc:  # noqa: BLE001 - counting must never fail a routing run
        print(f"      - WARNING: net loss terms not written: {type(exc).__name__}: {exc}")
        return None
    print(f"      - Net loss terms JSON: {output_path}")
    return output_path

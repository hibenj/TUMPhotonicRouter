"""Pure geometry and grid-cell math for the Rust-backed photonic router."""

from __future__ import annotations

import contextlib
import json
import math
import re
from collections.abc import Callable, Iterable, Mapping
from typing import TYPE_CHECKING, NamedTuple, cast

from photonic_router.records.route_types import int_of
from photonic_router.static_obstacle_builder import floor_snap_to_grid

if TYPE_CHECKING:
    from photonic_router.records.crossing_plan_info import CrossingPlanInfo

_ILLEGAL_REALIZED_CROSSING_RE = re.compile(
    r"Illegal realized crossing:\s*net\s+"
    r"(?P<net_a>\d+)\s+intersects\s+net\s+"
    r"(?P<net_b>\d+)\s+at\s+\("
    r"(?P<x>[-+0-9.eE]+),\s*(?P<y>[-+0-9.eE]+)\)\s+"
    r"\((?P<reason>[^)]+)\)"
)


def format_route_indices(indices: set[int]) -> str:
    """Format a set of indices as sorted, comma-separated ranges such as ``1-3,7``.

    Returns ``<none>`` for an empty set.
    """
    if not indices:
        return "<none>"
    ranges: list[str] = []
    sorted_indices = sorted(indices)
    start = sorted_indices[0]
    previous = start
    for index in sorted_indices[1:]:
        if index == previous + 1:
            previous = index
            continue
        ranges.append(f"{start}" if start == previous else f"{start}-{previous}")
        start = index
        previous = index
    ranges.append(f"{start}" if start == previous else f"{start}-{previous}")
    return ",".join(ranges)


def _illegal_crossing_root_causes_from_texts(
    texts: Iterable[str | None],
) -> list[dict[str, object]]:
    root_causes: list[dict[str, object]] = []
    seen: set[tuple[int, int, float, float, str]] = set()
    for text in texts:
        if not text:
            continue
        for match in _ILLEGAL_REALIZED_CROSSING_RE.finditer(str(text)):
            try:
                net_a = int(match.group("net_a"))
                net_b = int(match.group("net_b"))
                x_um = float(match.group("x"))
                y_um = float(match.group("y"))
            except ValueError:
                continue
            reason = match.group("reason")
            key = (net_a, net_b, round(x_um, 6), round(y_um, 6), reason)
            if key in seen:
                continue
            seen.add(key)
            root_causes.append(
                {
                    "net_a": net_a,
                    "net_b": net_b,
                    "x_um": x_um,
                    "y_um": y_um,
                    "reason": reason,
                }
            )
    return root_causes


def format_illegal_crossing_root_causes_line(
    texts: Iterable[str | None],
) -> str | None:
    """Build the ``root_cause_illegal_crossings=`` log line from error texts, or None.

    The line lists as JSON every illegal realized crossing the texts mention (the two
    net ids, the point in um, the reason), each once. None if they mention none.
    """
    root_causes = _illegal_crossing_root_causes_from_texts(texts)
    if not root_causes:
        return None
    return "root_cause_illegal_crossings=" + json.dumps(root_causes, sort_keys=True)


def _int_list_of(value: object) -> list[int]:
    return [int_of(item) for item in cast(Iterable[object], value)]


def _repair_trace_entry(record: Mapping[str, object]) -> dict[str, object]:
    """The known keys of one repair trace record, each turned into its type.

    A number or a list of numbers that cannot be read is left out.
    """
    entry: dict[str, object] = {}
    for key in ("event", "route_order", "action"):
        if record.get(key) is not None:
            entry[key] = str(record[key])
    numbers: tuple[tuple[tuple[str, ...], Callable[[object], object]], ...] = (
        (("net_id", "repair_round"), int_of),
        (("candidate_blockers", "victim_order"), _int_list_of),
    )
    for keys, read in numbers:
        for key in keys:
            if record.get(key) is None:
                continue
            with contextlib.suppress(TypeError, ValueError):
                entry[key] = read(record[key])
    return entry


def format_native_repair_trace_lines(
    records: Iterable[Mapping[str, object]],
    *,
    tail: int = 16,
) -> list[str]:
    """Format the kernel's repair trace as two log lines.

    The first line gives the number of usable records, the second the last ``tail``
    of them as JSON. Only the known keys of a record are kept, coerced to str, int,
    list of int or bool; a value that cannot be coerced is left out. Returns an empty
    list if no record has a usable key.
    """
    normalized = [entry for entry in map(_repair_trace_entry, records) if entry]
    if not normalized:
        return []
    trace_tail = normalized[-tail:] if tail > 0 else []
    return [
        f"native_repair_trace_count={len(normalized)}",
        "native_repair_trace_tail=" + json.dumps(trace_tail, sort_keys=True),
    ]


def _points_are_collinear(
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
) -> bool:
    ab = (b[0] - a[0], b[1] - a[1])
    bc = (c[0] - b[0], c[1] - b[1])
    cross = ab[0] * bc[1] - ab[1] * bc[0]
    dot = ab[0] * bc[0] + ab[1] * bc[1]
    return abs(cross) < 1e-9 and dot >= -1e-9


def compress_centerline(
    points: tuple[tuple[float, float], ...],
) -> tuple[tuple[float, float], ...]:
    """Remove consecutive repeated points and points collinear with their two neighbours.

    A centerline of fewer than three points is returned unchanged.
    """
    if len(points) < 3:
        return points
    out: list[tuple[float, float]] = []
    for point in points:
        if len(out) >= 2 and _points_are_collinear(out[-2], out[-1], point):
            out.pop()
        if not out or out[-1] != point:
            out.append(point)
    return tuple(out)


def segment_bbox_um(
    segment: tuple[tuple[float, float], tuple[float, float]],
) -> tuple[float, float, float, float]:
    """Return the bounding box of a segment as (min_x, min_y, max_x, max_y) in um."""
    start, end = segment
    return (
        min(float(start[0]), float(end[0])),
        min(float(start[1]), float(end[1])),
        max(float(start[0]), float(end[0])),
        max(float(start[1]), float(end[1])),
    )


def um_bboxes_overlap(
    bbox_a: tuple[float, float, float, float],
    bbox_b: tuple[float, float, float, float],
    *,
    eps: float = 1.0e-9,
) -> bool:
    """Whether two (min_x, min_y, max_x, max_y) boxes overlap; touching within ``eps`` counts."""
    return not (
        bbox_a[2] < bbox_b[0] - eps
        or bbox_b[2] < bbox_a[0] - eps
        or bbox_a[3] < bbox_b[1] - eps
        or bbox_b[3] < bbox_a[1] - eps
    )


def _segments_are_perpendicular(
    segment_a: tuple[tuple[float, float], tuple[float, float]],
    segment_b: tuple[tuple[float, float], tuple[float, float]],
) -> bool:
    a0, a1 = segment_a
    b0, b1 = segment_b
    av = (a1[0] - a0[0], a1[1] - a0[1])
    bv = (b1[0] - b0[0], b1[1] - b0[1])
    return abs(av[0] * bv[0] + av[1] * bv[1]) < 1e-9


def physical_point_to_grid_cell(
    point: tuple[float, float],
    *,
    grid_size_um: float,
    origin_x_um: float,
    origin_y_um: float,
) -> tuple[int, int] | None:
    """Return the grid cell that contains a point given in um, or None.

    None if the grid size is not positive or a coordinate is not finite.
    """
    if grid_size_um <= 0.0:
        return None
    x, y = float(point[0]), float(point[1])
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    return (
        floor_snap_to_grid(x, float(origin_x_um), float(grid_size_um)),
        floor_snap_to_grid(y, float(origin_y_um), float(grid_size_um)),
    )


def grid_point_to_physical_um(
    point: tuple[float, float],
    *,
    grid_size_um: float,
    origin_x_um: float,
    origin_y_um: float,
) -> tuple[float, float]:
    """Map a point in grid coordinates to um as ``origin + coordinate * grid_size_um``.

    No half-cell offset is added: an integer coordinate maps to the lower-left corner
    of its cell, not to its center.
    """
    return (
        float(origin_x_um) + float(point[0]) * float(grid_size_um),
        float(origin_y_um) + float(point[1]) * float(grid_size_um),
    )


def point_distance_um(
    a: tuple[float, float],
    b: tuple[float, float],
) -> float:
    """Return the Euclidean distance between two points; in um for points in um."""
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def distance_beside_heading_um(
    point_um: tuple[float, float],
    on_line_um: tuple[float, float],
    heading: int,
) -> float:
    """How far a point lies beside the line through ``on_line_um`` along ``heading``, in um.

    ``heading`` is counted in eighths of a turn (0 east, 2 north). A route
    that ends on the line meets a port at the point only when this is 0.
    """
    angle = math.radians(45.0 * (int(heading) % 8))
    dx = float(point_um[0]) - float(on_line_um[0])
    dy = float(point_um[1]) - float(on_line_um[1])
    return abs(dx * math.sin(angle) - dy * math.cos(angle))


class FacingEnds(NamedTuple):
    """Two ends of a net that face each other: the second lies ahead of the first."""

    #: from the first port to the second along the heading
    ahead_um: float
    #: between the two ports across the heading, not negative
    beside_um: float
    #: between the cells of the two ends across the heading, not negative
    beside_cells: int
    #: "x" or "y": the axis across the heading
    across_axis: str


def facing_ends(
    source_state: tuple[int, int, int],
    target_state: tuple[int, int, int],
    source_um: tuple[float, float],
    target_um: tuple[float, float],
) -> FacingEnds | None:
    """How two ends of a net lie that face each other, or None when they do not.

    A state is (cell x, cell y, heading in eighths of a turn): where the
    route leaves its source and where it arrives. The ends face each other
    when both states have one heading along an axis and the target port
    (``target_um``) lies ahead of the source port (``source_um``) on it.
    """
    heading = int(source_state[2]) % 8
    if heading != int(target_state[2]) % 8 or heading % 2:
        return None
    along = (heading // 2) % 2
    across = 1 - along
    forward = 1.0 if heading in (0, 2) else -1.0
    ahead_um = (float(target_um[along]) - float(source_um[along])) * forward
    if ahead_um <= 0.0:
        return None
    return FacingEnds(
        ahead_um=ahead_um,
        beside_um=abs(float(target_um[across]) - float(source_um[across])),
        beside_cells=abs(int(target_state[across]) - int(source_state[across])),
        across_axis="xy"[across],
    )


def rounded_point(point: tuple[float, float]) -> list[float]:
    """Return a point as the list [x, y], rounded to six decimals."""
    return [round(float(point[0]), 6), round(float(point[1]), 6)]


def rounded_segment(
    segment: tuple[tuple[float, float], tuple[float, float]],
) -> list[list[float]]:
    """Return a segment as [[x, y], [x, y]], rounded to six decimals."""
    return [rounded_point(segment[0]), rounded_point(segment[1])]


def crossing_footprint_half_extent_um(
    *,
    crossing_plan_info: CrossingPlanInfo,
    grid_size_um: float,
) -> float:
    """Return half the side length of the square crossing footprint in um.

    Half the larger side of ``component_bbox_um`` if the plan's crossing device records
    a positive one, otherwise ``crossing_half_size_cells * grid_size_um``.
    """
    crossing_device = crossing_plan_info.crossing_device
    if isinstance(crossing_device, Mapping):
        component_bbox = crossing_device.get("component_bbox_um")
        if isinstance(component_bbox, (list, tuple)) and len(component_bbox) >= 2:
            try:
                footprint_um = max(float(component_bbox[0]), float(component_bbox[1]))
            except (TypeError, ValueError):
                footprint_um = 0.0
            if math.isfinite(footprint_um) and footprint_um > 0.0:
                return 0.5 * float(footprint_um)

    half_size_cells = max(0, int(crossing_plan_info.crossing_half_size_cells or 0))
    return float(half_size_cells) * float(grid_size_um)


def segment_length_um(
    segment: tuple[tuple[float, float], tuple[float, float]],
) -> float:
    """Return the length of a segment; in um for a segment in um."""
    start, end = segment
    return math.hypot(float(end[0]) - float(start[0]), float(end[1]) - float(start[1]))


def segment_unit_vector(
    segment: tuple[tuple[float, float], tuple[float, float]],
) -> tuple[float, float] | None:
    """Return the unit vector from the start to the end of a segment.

    None if the segment is shorter than 1e-9.
    """
    start, end = segment
    dx = float(end[0]) - float(start[0])
    dy = float(end[1]) - float(start[1])
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return None
    return (dx / length, dy / length)


def crossing_footprint_polygon(
    *,
    center: tuple[float, float],
    axis_u: tuple[float, float],
    axis_v: tuple[float, float],
    half_extent_um: float,
) -> list[tuple[float, float]]:
    """Return the four corners of the square crossing footprint in um.

    The square is centered at ``center`` and has sides of ``2 * half_extent_um`` along
    ``axis_u`` and ``axis_v``, which are assumed to be orthogonal unit vectors. The
    corners are in the order (-u, -v), (+u, -v), (+u, +v), (-u, +v).
    """
    cx, cy = center
    ux, uy = axis_u
    vx, vy = axis_v
    half = float(half_extent_um)
    return [
        (cx + sx * half * ux + sy * half * vx, cy + sx * half * uy + sy * half * vy)
        for sx, sy in ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))
    ]


def _segment_parameters_inside_square(
    start: tuple[float, float], delta: tuple[float, float], half: float, eps: float
) -> tuple[float, float] | None:
    """The parameter range of `start + t * delta`, t in [0, 1], inside the square of half side `half`.

    Liang-Barsky clipping against the four sides, each with tolerance
    ``eps``; None when the segment misses the square.
    """
    t0 = 0.0
    t1 = 1.0
    for p, q in (
        (-delta[0], start[0] + half),
        (delta[0], half - start[0]),
        (-delta[1], start[1] + half),
        (delta[1], half - start[1]),
    ):
        if abs(p) <= eps:
            if q < -eps:
                return None
            continue
        r = q / p
        if p < 0.0:
            if r > t1 + eps:
                return None
            t0 = max(t0, r)
        else:
            if r < t0 - eps:
                return None
            t1 = min(t1, r)
    return t0, t1


def segment_intersects_crossing_footprint_interior(
    segment: tuple[tuple[float, float], tuple[float, float]],
    *,
    center: tuple[float, float],
    axis_u: tuple[float, float],
    axis_v: tuple[float, float],
    half_extent_um: float,
    eps: float = 1e-9,
) -> bool:
    """Whether a segment passes through the interior of a square crossing footprint.

    The footprint is the square of `crossing_footprint_polygon` (same ``center``,
    axes and ``half_extent_um``, in um). A segment that only touches the boundary or
    runs along it, within ``eps``, does not count.
    """

    def to_local(point: tuple[float, float]) -> tuple[float, float]:
        dx = float(point[0]) - float(center[0])
        dy = float(point[1]) - float(center[1])
        return (dx * axis_u[0] + dy * axis_u[1], dx * axis_v[0] + dy * axis_v[1])

    p0 = to_local(segment[0])
    p1 = to_local(segment[1])
    half = float(half_extent_um)

    def strictly_inside(point: tuple[float, float]) -> bool:
        return abs(point[0]) < half - eps and abs(point[1]) < half - eps

    if strictly_inside(p0) or strictly_inside(p1):
        return True

    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    clipped = _segment_parameters_inside_square(p0, (dx, dy), half, eps)
    if clipped is None:
        return False
    t0, t1 = clipped
    if t1 <= t0 + eps:
        return False
    mid_t = 0.5 * (max(0.0, t0) + min(1.0, t1))
    midpoint = (p0[0] + mid_t * dx, p0[1] + mid_t * dy)
    return strictly_inside(midpoint)

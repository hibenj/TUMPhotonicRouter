"""A port whose route lies on a foreign shape wherever it is realised is refused before the search.

The one thing the hand-off holds against the shapes of other instances
(issue 187, step 2). The cells it opens at a port are not touched by it
(`handoff.states_and_openings`), and no port is refused for a distance:
a route closer to a foreign shape than `waveguide_clearance_um` is
reported by the verifier on the realised route
(`waveguide_foreign_distance`).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any, NamedTuple

import shapely
from gdsfactory.typings import Port

from photonic_router.records.route_records import center_of_port_um
from photonic_router.records.route_types import RouteJob
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.products import JudgedAtAPort
from photonic_router.routing.route_jobs import angle_to_step
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.shape_owners import PieceAtAForeignShape, Slice
from photonic_router.routing.state import SessionState

#: the most the orientation of a port may differ from the heading of its state for the start
#: of its route to be asked about along that heading, in degrees: 0.01 degrees are 0.0003 um
#: beside the line after one cell of 2 um
_SAME_HEADING_DEG = 0.01
#: the most the kernel turns a short run to meet its port, in degrees (the envelope of
#: `anchored_tilt_scale_candidate` in `crates/router-core/src/geometry_realization.rs`)
_TILT_OF_A_SHORT_RUN_DEG = 5.0
#: the slices to a cell in which the start of a route is asked whether it lies on a foreign
#: shape (`_Start.slices`): the margin of a slice is the one at its far end, and four to a
#: cell keep it within 0.16 um of the margin at its near end at a grid of 2 um and a radius of 6 um
_SLICES_PER_CELL = 4


@dataclass(frozen=True)
class BlockedPort:
    """A port whose net cannot start or end: every route of it lies on a foreign shape there."""

    net_name: str
    port_spec: str
    port_um: tuple[float, float]
    #: "The piece its route starts with", "The piece its route ends with"
    #: or "Its fan-out stub"
    what: str
    found: PieceAtAForeignShape

    def sentence(self) -> str:
        """The port, the owner of the shape and what was measured, as one sentence of the error."""
        found = self.found
        whose = "a shape the top cell draws" if found.owner is None else f"instance {found.owner}"
        return (
            f"No route for {self.net_name}: port {self.port_spec} at "
            f"({self.port_um[0]:g}, {self.port_um[1]:g}) um blocked by {whose}. "
            f"{self.what} lies on a shape of it on layer {found.layer} by "
            f"{found.overlap_um2:.3f} um2."
        )


class BlockedPortError(NoRouteError):
    """Nets end before the search: each has a port blocked by a foreign shape.

    `ports` lists every blocked port the error speaks of, one sentence
    each in the message.
    """

    def __init__(self, ports: Sequence[BlockedPort]) -> None:
        self.ports = tuple(ports)
        nets = len({port.net_name for port in self.ports})
        searched = "Nothing was searched." if nets == 1 else f"None of {nets} nets was searched."
        super().__init__(" ".join([*(port.sentence() for port in self.ports), searched]))

    def __reduce__(self) -> tuple[type[BlockedPortError], tuple[tuple[BlockedPort, ...]]]:
        """Built again from its ports when pickled or copied: the message is not an argument."""
        return type(self), (self.ports,)


def most_a_start_leaves_its_line_um(
    bend_radius_um: float, half_width_um: float, along_um: float
) -> float | None:
    """The most an edge of a realised route lies beside the straight edge, `along_um` from its port.

    A realised route begins at its port (or at the end of its fan-out
    stub) along the heading of its state. What follows is not known
    before the search: a straight run on the line of the port, a bend of
    the route, an offset bump that begins at the port (a net whose two
    ports lie on one row but not on one line; the stretch between a port
    and a crossing component on the first straight run, which
    `verify.endpoint_correction` realises by itself), or a short run
    turned onto its port. Two numbers of the realisation bound all of
    them:

    - No bend is tighter than the bend radius of the search,
      `bend_radius_cells` cells: the bends of a route and the four bends
      of an offset bump (`build_compact_four_bend_offset_bump` in
      `crates/router-core/src/geometry_realization.rs`) have that radius
      on the centre line, so the edge on the inside of a bend has the
      radius `r = bend_radius_um - half_width_um`. A circle of radius
      `r` that leaves a line as its tangent lies `r - sqrt(r^2 - s^2)`
      beside the line after `s` along it, about `s^2 / (2 r)`.
    - A short run is turned by at most `_TILT_OF_A_SHORT_RUN_DEG` degrees
      (`anchored_tilt_scale_candidate`, same file): an edge turned by
      that angle about the port lies `s * tan(angle)` beside the line
      after `s`, and `half_width_um * (1 / cos(angle) - 1)` at the port.

    The larger of the two is returned: 0.359 um at the default grid of
    2 um and bend radius of 6 um after one cell, with a route 0.5 um
    wide. None where `along_um` is not below `r`: a bend may then have
    turned the route away before it has come that far along the line,
    and nothing bounds it.
    """
    inner_um = float(bend_radius_um) - float(half_width_um)
    along_um = max(0.0, float(along_um))
    if inner_um <= 0.0 or along_um >= inner_um:
        return None
    tilt = math.radians(_TILT_OF_A_SHORT_RUN_DEG)
    return max(
        inner_um - math.sqrt(inner_um * inner_um - along_um * along_um),
        along_um * math.tan(tilt) + float(half_width_um) * (1.0 / math.cos(tilt) - 1.0),
    )


class _Start(NamedTuple):
    """What is held against the foreign shapes at one end of a net before a search, in um.

    `line_um` and `way` are the point at which the route begins (the
    port, or the end of its fan-out stub) and the unit vector along
    which it leaves; positions on that line are counted from `line_um`.
    """

    stub: tuple[tuple[float, float], ...]
    """The centre line of the fan-out stub, which is laid as it stands; empty without one."""
    line_um: tuple[float, float]
    way: tuple[float, float]
    half_width_um: float
    """Half the width of a route."""
    bend_radius_um: float
    """The bend radius of the search, on the centre line."""
    slice_um: float
    """The length of a slice: one cell along the line, in `_SLICES_PER_CELL` parts."""
    slice_count: int
    """The slices of the shortest straight move of the search."""

    def at(self, along_um: float, across_um: float = 0.0) -> tuple[float, float]:
        """The point `along_um` along the line and `across_um` to the left of it."""
        (x, y), (way_x, way_y) = self.line_um, self.way
        return (x + way_x * along_um - way_y * across_um, y + way_y * along_um + way_x * across_um)

    def reaches_um(self, other_end_um: tuple[float, float]) -> float:
        """How far along the line the route comes for certain before it can end, in um.

        A route leaves its start along the line and has no bend tighter
        than the bend radius, so within the slices it only moves on
        along the line, and it passes every position of them unless it
        ends first. It ends at the other end of its net. Where that
        point lies ahead within the slices (no further beside the line
        than half a route and the margin there), the route may end
        there, and what lies beyond it is asked of no route: the
        position of the other end along the line is returned. Infinite
        where the other end lies behind the start, beside the slices or
        beyond them.
        """
        (x, y), (way_x, way_y) = self.line_um, self.way
        along_um = (other_end_um[0] - x) * way_x + (other_end_um[1] - y) * way_y
        across_um = (other_end_um[1] - y) * way_x - (other_end_um[0] - x) * way_y
        length_um = self.slice_um * self.slice_count
        widest_um = most_a_start_leaves_its_line_um(
            self.bend_radius_um, self.half_width_um, min(length_um, along_um)
        )
        if along_um <= 0.0 or along_um >= length_um or widest_um is None:
            return math.inf
        return along_um if abs(across_um) <= self.half_width_um + widest_um else math.inf

    def slices(self, dbu_um: float, reach_um: float = math.inf) -> tuple[Slice, ...]:
        """The start of the route as slices that hold it wherever it is realised.

        The line of the port for the shortest straight move of the
        search, cut into slices of `slice_um`. A slice is as wide as a
        route and, to either side, the margin at its far end
        (`most_a_start_leaves_its_line_um`), rounded up to the database
        unit `dbu_um`: where a realised route passes the slice it lies
        in it.

        The slices end where the margin is no longer bounded, at the
        bend radius less half a route width along the line: with a bend
        radius of 2 um the start of one cell of 2 um is asked about for
        1.5 um, and with a bend radius of at most half a route width
        nothing is asked. They end as well before a slice that reaches
        beyond `reach_um` (`reaches_um`): the route may end before it
        has passed that slice.
        """
        slices: list[Slice] = []
        for number in range(self.slice_count):
            near_um, far_um = self.slice_um * number, self.slice_um * (number + 1)
            if far_um > reach_um + 1.0e-9:
                break
            margin_um = most_a_start_leaves_its_line_um(
                self.bend_radius_um, self.half_width_um, far_um
            )
            if margin_um is None:
                break
            margin_um = math.ceil(margin_um / dbu_um - 1.0e-9) * dbu_um
            half_um = self.half_width_um + margin_um
            slices.append(
                Slice(
                    (
                        self.at(near_um, half_um),
                        self.at(far_um, half_um),
                        self.at(far_um, -half_um),
                        self.at(near_um, -half_um),
                    ),
                    margin_um,
                )
            )
        return tuple(slices)

    def stub_piece(self) -> Slice:
        """The fan-out stub, as wide as a route, as one piece without a margin."""
        area = shapely.LineString(self.stub).buffer(self.half_width_um, cap_style="flat")
        if not isinstance(area, shapely.Polygon):
            # a line that crosses itself can widen into several pieces; a stub is straight
            raise TypeError(f"the stub of a port does not widen into one piece: {self.stub}")
        return Slice(tuple((float(x), float(y)) for x, y in area.exterior.coords[:-1]))


def _way_out_of_a_port(port: Port, grid_state: Any) -> tuple[float, float] | None:
    """The unit vector along which a route leaves `port`: the heading of its state.

    A multiple of 45 degrees, reversed at the target; the port's
    orientation says which of the two it is. None for a port without an
    orientation and for one whose orientation differs from the heading
    by more than `_SAME_HEADING_DEG`: how a route is realised at a port
    that does not face along a heading of the grid is not derived here
    (the logic check `reading.port_not_axis_aligned` reports such a port).
    """
    orientation = getattr(port, "orientation", None)
    if orientation is None:
        return None
    step_x, step_y = angle_to_step(int(grid_state.angle) % 8)
    length = math.hypot(step_x, step_y)
    faces = (math.cos(math.radians(float(orientation))), math.sin(math.radians(float(orientation))))
    along = (faces[0] * step_x + faces[1] * step_y) / length
    across = (faces[0] * step_y - faces[1] * step_x) / length
    if math.degrees(math.atan2(abs(across), abs(along))) > _SAME_HEADING_DEG:
        return None
    sign = 1.0 if along >= 0.0 else -1.0
    return (sign * step_x / length, sign * step_y / length)


def _end_of_a_route_um(port: Port, anchor: Any | None) -> tuple[float, float] | None:
    """The point at which the route of a net ends at `port`: the end of its fan-out stub, or the port."""
    if anchor is not None:
        stub = tuple(anchor.stub_centerline_um)
        return (float(stub[-1][0]), float(stub[-1][1])) if stub else None
    center = center_of_port_um(port)
    return None if center is None else (float(center[0]), float(center[1]))


def _start_at_a_port(
    settings: SessionSettings,
    state: SessionState,
    port: Port,
    grid_state: Any,
    anchor: Any | None,
) -> _Start | None:
    """What of a route at a port is held against the foreign shapes before the search.

    Two things, from the code that realises a route:

    - The fan-out stub of the port, when it has one: it is laid as it
      stands, and the route begins where it ends.
    - The start: the line of the port for the shortest straight move of
      the search, `straight_short_cells` cells
      (`require_terminal_straights` is set for every search in
      `crates/router-core/src/engine/search_calls.rs`). A realised route
      need not lie on that line: an offset bump or a bend may begin at
      the port. It passes every position of the start within
      `most_a_start_leaves_its_line_um` of the line, so the start is
      asked about in slices as wide as a route and that margin
      (`_Start.slices`).

    None is returned for a port without a centre or an orientation and
    for one that does not face along the heading of its state
    (`_way_out_of_a_port`): nothing is derived of a route there, and
    nothing is asked.
    """
    stub: tuple[tuple[float, float], ...] = ()
    if anchor is not None:
        stub = tuple((float(x), float(y)) for x, y in anchor.stub_centerline_um)
        if len(stub) < 2:
            return None
        (before_x, before_y), line_um = stub[-2], stub[-1]
        length = math.hypot(line_um[0] - before_x, line_um[1] - before_y)
        if length <= 0.0:
            return None
        way = ((line_um[0] - before_x) / length, (line_um[1] - before_y) / length)
    else:
        center = center_of_port_um(port)
        out = _way_out_of_a_port(port, grid_state)
        if center is None or out is None:
            return None
        line_um = (float(center[0]), float(center[1]))
        way = out
    step_um = float(state.obstacles.grid.grid_size_um) * (
        math.hypot(round(way[0]), round(way[1])) or 1.0
    )
    primitives = state.kernel.primitive_cfg
    return _Start(
        stub=stub,
        line_um=line_um,
        way=way,
        half_width_um=float(settings.route_width_um) / 2.0,
        bend_radius_um=float(state.obstacles.grid.grid_size_um) * int(primitives.bend_radius_cells),
        slice_um=step_um / _SLICES_PER_CELL,
        slice_count=_SLICES_PER_CELL
        * min(int(primitives.straight_short_cells), int(primitives.straight_long_cells)),
    )


def blocked_ports(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    grid_states: tuple[Any, Any],
) -> tuple[list[BlockedPort], tuple[JudgedAtAPort, JudgedAtAPort]]:
    """The ends of `job` whose route cannot start or end, and per end what was asked.

    `grid_states` are the two states of the job as the hand-off hands
    them to the search (`handoff.states_and_openings`).

    A port is refused for one thing only: every realised route of its net
    lies on a foreign shape there by more than
    `MIN_OBSTACLE_OVERLAP_AREA_UM2`, the verifier's
    `waveguide_obstacle_overlap`. The verifier, after the search, is the
    judge of a route; a refusal here is the same finding earlier and
    with the port named. Two questions per end (`_start_at_a_port`),
    both `ShapeOwners.lies_on`:

    - The fan-out stub, as wide as a route, lies on a foreign shape.
    - The start lies on a foreign shape wherever the route is realised
      within its margin. A shape across the line of the port counts as
      it lies; a shape that only reaches into the side of a straight
      route does not, a route that turns away at the port lies clear of
      it. The same is asked at a net whose straight route gets a bump:
      the margin holds a bump that begins at the port.

    The start is asked about as far as the route comes for certain: a
    net whose other end lies ahead within the start may end there, and
    the slices end before it (`_Start.reaches_um`).

    A distance below `waveguide_clearance_um` never refuses a port, and
    no cell is closed for one. One difference to the verifier in what is
    exempt: the two instances of the net are exempt here everywhere, and
    the verifier lets a route lie on them inside the window around their
    port only. A net whose route has to lie on its own other instance
    away from its port is not refused here; the verifier reports the
    route.
    """
    shape_owners = state.obstacles.shape_owners
    own = {job.inst1, job.inst2}
    ends = (
        (f"{job.inst1},{job.port1}", job.source_port, "The piece its route starts with"),
        (f"{job.inst2},{job.port2}", job.target_port, "The piece its route ends with"),
    )
    anchors = [state.fanout.anchor_by_port_spec.get(port_spec) for port_spec, _port, _what in ends]
    route_ends = [
        _end_of_a_route_um(port, anchor)
        for (_spec, port, _what), anchor in zip(ends, anchors, strict=True)
    ]
    blocked: list[BlockedPort] = []
    judged: list[JudgedAtAPort] = []
    for (port_spec, port, what), grid_state, anchor, other_end_um in zip(
        ends, grid_states, anchors, reversed(route_ends), strict=True
    ):
        start = _start_at_a_port(settings, state, port, grid_state, anchor)
        if start is None:
            judged.append(JudgedAtAPort())
            continue
        # where the other end of the net is not known, no position of the start is certain
        reach_um = start.reaches_um(other_end_um) if other_end_um is not None else 0.0
        slices = start.slices(shape_owners.dbu_um, reach_um)
        judged.append(JudgedAtAPort(slices=slices, stub_um=start.stub))
        found = shape_owners.lies_on([start.stub_piece()], own) if start.stub else None
        if found is not None:
            what = "Its fan-out stub"
        else:
            found = shape_owners.lies_on(slices, own)
        if found is not None:
            blocked.append(
                BlockedPort(
                    net_name=str(job.net_name),
                    port_spec=port_spec,
                    port_um=start.stub[0] if start.stub else start.line_um,
                    what=what,
                    found=found,
                )
            )
    return blocked, (judged[0], judged[1])

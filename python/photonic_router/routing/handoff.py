"""Phase 5: the final route jobs and the static handoff to the kernel."""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Collection, Mapping, Sequence
from dataclasses import dataclass, replace
from typing import Any, NamedTuple

import shapely
from gdsfactory.typings import Port

from photonic_router.config import ALL_NETS
from photonic_router.records.route_order import depth_by_node_from_jobs, order_route_jobs
from photonic_router.records.route_records import center_of_port_um
from photonic_router.records.route_types import RipupRerouteConfig, RouteJob
from photonic_router.routing import timing
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.products import (
    FinalJobs,
    RunPlan,
    StateOpenings,
    StaticHandoffCells,
    owner_of_lateral_position,
)
from photonic_router.routing.route_jobs import (
    angle_to_step,
    cell_in_grid,
    centerline_grid_cells,
    port_to_grid_state,
)
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.shape_owners import PieceAtAForeignShape, box_of_cells
from photonic_router.routing.state import SearchLog, SessionState
from photonic_router.static_obstacle_builder import (
    grid_cell_center,
    kernel_reads_rects,
)

_LOGGER = logging.getLogger(__name__)

#: two coordinates the kernel's realisation takes for one (`EPS` in
#: `crates/router-core/src/geometry_realization.rs`), in um
_KERNEL_EPS_UM = 1.0e-9


def _snap_nearly_collinear_states(
    state: SessionState,
    source_state: Any,
    target_state: Any,
    source_port: Port,
    target_port: Port,
    source_spec: str | None = None,
    target_spec: str | None = None,
) -> tuple[Any, Any, set[tuple[int, int]]]:
    """Line up two same-heading states that are nearly collinear, so a straight route can join them.

    Two ports facing the same way whose centers differ by at most two grid
    cells across the heading are joined by snapping the target onto the
    source's line. A snapped state must stay inside its port's share of a
    dense group's opening (`_filter_dense_port_opening`): the two inputs of
    an MMI sit 2 um apart and each opens only its own half of the runway, so a
    target moved into the neighbour's half can never be reached (the
    sender-and-receiver cut-out, 2026-10-06: a coupler 1 um above an MMI
    input). Then the source is snapped onto the target's line instead, if
    its own share allows; otherwise neither moves.
    """

    source_cell = (int(source_state.x), int(source_state.y))
    target_cell = (int(target_state.x), int(target_state.y))
    original_cells = {source_cell, target_cell}
    unchanged = (source_state, target_state, original_cells)
    source_angle = int(source_state.angle) % 8
    if source_angle != int(target_state.angle) % 8:
        return unchanged
    source_center = getattr(source_port, "center", None)
    target_center = getattr(target_port, "center", None)
    if source_center is None or target_center is None or source_angle not in {0, 2, 4, 6}:
        return unchanged

    # the coordinate along the heading and the one across it, and which way the heading runs
    along = 0 if source_angle in {0, 4} else 1
    across = 1 - along
    direction = 1 if source_angle in {0, 2} else -1
    grid_size = float(state.obstacles.grid.grid_size_um)
    max_snap_um = max(grid_size, 2.0 * grid_size)
    max_snap_cells = max(1, math.ceil(max_snap_um / grid_size))
    if (
        (float(target_center[along]) - float(source_center[along])) * direction <= 0.0
        or abs(float(target_center[across]) - float(source_center[across])) > max_snap_um
        or abs(target_cell[across] - source_cell[across]) > max_snap_cells
    ):
        return unchanged

    def moved_onto_the_line_of(other: tuple[int, int], cell: tuple[int, int], angle: int) -> Any:
        """The state at `cell` with its coordinate across the heading taken from `other`."""
        moved = [cell[0], cell[1]]
        moved[across] = other[across]
        return state.rust_backend.State(moved[0], moved[1], angle)

    snapped_target = moved_onto_the_line_of(source_cell, target_cell, int(target_state.angle))
    if _state_inside_dense_port_opening(state, target_spec, snapped_target):
        return source_state, snapped_target, original_cells
    snapped_source = moved_onto_the_line_of(target_cell, source_cell, int(source_state.angle))
    if _state_inside_dense_port_opening(state, source_spec, snapped_source):
        return snapped_source, target_state, original_cells
    return unchanged


def _state_inside_dense_port_opening(
    state: SessionState, port_spec: str | None, grid_state: Any
) -> bool:
    """Whether a state's cell belongs to the port's own dense-port opening (always, without one)."""

    if port_spec is None:
        return True
    cell = (int(grid_state.x), int(grid_state.y))
    return bool(_filter_dense_port_opening(state, port_spec, {cell}))


def _snap_same_heading_minimum_bend_offset(
    settings: SessionSettings,
    state: SessionState,
    source_state: Any,
    target_state: Any,
) -> tuple[Any, Any, set[tuple[int, int]]]:
    """Snap one-cell-short S-bend offsets to the nearest realizable target.

    With cardinal same-heading ports, two opposing 90-degree bend primitives
    impose a minimum perpendicular displacement of 2R. Physical port centers
    often land half a grid cell off that value. Without this snap, exact-cell
    routing can only satisfy the one-cell deficit by introducing a loop.
    """
    unchanged: tuple[Any, Any, set[tuple[int, int]]] = (source_state, target_state, set())
    source_angle = int(source_state.angle) % 8
    target_angle = int(target_state.angle) % 8
    min_offset_cells = 2 * int(state.kernel.radii.bend_radius_cells)
    if (
        settings.allow_45_degree_turns
        or source_angle != target_angle
        or min_offset_cells <= 0
        or source_angle not in {0, 2, 4, 6}
    ):
        return unchanged

    # the coordinate along the heading and the one across it, and which way the heading runs
    along = 0 if source_angle in {0, 4} else 1
    across = 1 - along
    direction = 1 if source_angle in {0, 2} else -1
    source_cell = (int(source_state.x), int(source_state.y))
    target_cell = (int(target_state.x), int(target_state.y))
    forward = (target_cell[along] - source_cell[along]) * direction
    offset = target_cell[across] - source_cell[across]
    if forward < min_offset_cells or offset == 0 or min_offset_cells - abs(offset) != 1:
        return unchanged
    snapped_offset_cells = min_offset_cells + 1
    snapped = [target_cell[0], target_cell[1]]
    snapped[across] = source_cell[across] + (
        snapped_offset_cells if offset > 0 else -snapped_offset_cells
    )
    snapped_target = state.rust_backend.State(snapped[0], snapped[1], target_angle)
    if not cell_in_grid(state, int(snapped_target.x), int(snapped_target.y)):
        return unchanged
    return source_state, snapped_target, {(int(snapped_target.x), int(snapped_target.y))}


def _filter_dense_port_opening(
    state: SessionState,
    port_spec: str,
    cells: set[tuple[int, int]],
) -> set[tuple[int, int]]:
    owner_group = state.ports.dense_lateral_owner_groups.get(port_spec)
    if owner_group is not None and cells:
        lateral_x, lateral_y, owners = owner_group
        filtered: set[tuple[int, int]] = set()
        for cell_x, cell_y in cells:
            center_x, center_y = grid_cell_center(cell_x, cell_y, state.obstacles.grid)
            lateral_position = center_x * lateral_x + center_y * lateral_y
            if owner_of_lateral_position(owners, lateral_position) == port_spec:
                filtered.add((cell_x, cell_y))
        return filtered

    return set(cells)


def _opened_cells_for_spec(
    state: SessionState,
    cells_by_spec: Mapping[str, set[tuple[int, int]]],
    port_spec: str,
) -> set[tuple[int, int]]:
    return _filter_dense_port_opening(
        state,
        port_spec,
        set(cells_by_spec.get(port_spec, set())),
    )


def _topological_net_route_order(
    settings: SessionSettings, state: SessionState, jobs: list[RouteJob]
) -> list[RouteJob]:
    """Route nets by `self.net_order` (`python/photonic_router/records/route_order.py`):
    source-instance depth first, then declaration order / grid span /
    planned crossing count; `span` alone orders by grid span across the
    depth layers. Depth comes from this batch's own net graph
    (`inst1 -> inst2` edges), not from optional benchmark metadata or the
    crossing plan, so every mode has it. The plan-based orders need the
    topology plan, which only `guided` builds
    (`crossing_plan_info.expected_crossings_by_net_id`).
    """
    depth_by_node = (
        settings.net_order_depth_by_node
        if settings.net_order_depth_by_node is not None
        else depth_by_node_from_jobs(jobs)
    )
    span_by_net_id: dict[int, int] | None = None
    if settings.net_order in ("topological-span", "span"):
        span_by_net_id = {int(job.net_id): _route_job_grid_span(state, job) for job in jobs}
    stub_by_net_id: dict[int, int] | None = None
    if settings.net_order == "topological-stub":
        stub_by_net_id = {}
        for job in jobs:
            lengths = []
            for spec in (f"{job.inst1},{job.port1}", f"{job.inst2},{job.port2}"):
                anchor = state.fanout.anchor_by_port_spec.get(spec)
                if anchor is not None:
                    lengths.append(len(anchor.stub_center_cells))
            stub_by_net_id[int(job.net_id)] = max(lengths) if lengths else 0
    planned_by_net_id: dict[int, int] | None = None
    if settings.net_order.startswith("plan-crossings"):
        plan_info = state.crossing_plan_info
        raw_counts = plan_info.expected_crossings_by_net_id
        if not plan_info.enabled or plan_info.reason is not None:
            # No plan was made. A plan without a crossing is a plan: every
            # net has zero planned crossings and the declaration order decides.
            raise ValueError(
                f"net_order {settings.net_order!r} needs the topology plan: run with "
                f"--crossing-mode guided (no plan: {plan_info.reason or 'crossings are off'})"
            )
        planned_by_net_id = {int(key): int(value) for key, value in raw_counts.items()}
    ordered = order_route_jobs(
        jobs,
        net_order=settings.net_order,
        depth_by_node=depth_by_node,
        span_by_net_id=span_by_net_id,
        planned_crossings_by_net_id=planned_by_net_id,
        stub_by_net_id=stub_by_net_id,
    )
    if settings.net_order != "topological":
        _LOGGER.info(f"      - net order: {settings.net_order}")
    return _debug_hoist_instance_first(settings, ordered)


def _route_job_grid_span(state: SessionState, route_job: RouteJob) -> int:
    source_state = port_to_grid_state(
        state,
        route_job.source_port,
        as_target=False,
    )
    target_state = port_to_grid_state(
        state,
        route_job.target_port,
        as_target=True,
    )
    return abs(int(source_state.x) - int(target_state.x)) + abs(
        int(source_state.y) - int(target_state.y)
    )


def _debug_hoist_instance_first(
    settings: SessionSettings, ordered: list[RouteJob]
) -> list[RouteJob]:
    """Debug-only reordering: `diagnostics.debug_route_first_instance=<name>`
    hoists every net touching the named instance to the front of the
    routing order (relative order preserved on both sides), so a dense
    group can be routed and debugged on empty dynamics in minutes
    instead of behind a 30-minute full-context prefix. Routing results
    under this knob are NOT comparable to stable runs -- ordering
    changes every downstream commit; diagnosis use only.
    """
    wanted_order = list(settings.config.diagnostics.debug_route_first_nets)
    if wanted_order:
        wanted = set(wanted_order)
        # the list's own order is binding (ordering experiments, 2026-09-04)
        rank = {net_id: position for position, net_id in enumerate(wanted_order)}
        hoisted = sorted(
            (job for job in ordered if int(job.net_id) in wanted),
            key=lambda job: rank[int(job.net_id)],
        )
        rest = [job for job in ordered if int(job.net_id) not in wanted]
        _LOGGER.info(
            f"      - DEBUG route order: {len(hoisted)} nets from the explicit "
            f"net-id list hoisted to the front, in list order (diagnosis only)"
        )
        return hoisted + rest
    instance = settings.config.diagnostics.debug_route_first_instance
    if not instance:
        return ordered
    hoisted = [job for job in ordered if instance in (job.inst1, job.inst2)]
    rest = [job for job in ordered if instance not in (job.inst1, job.inst2)]
    _LOGGER.info(
        f"      - DEBUG route order: {len(hoisted)} nets touching "
        f"{instance!r} hoisted to the front (diagnosis only)"
    )
    return hoisted + rest


def _endpoint_bump_candidate_open_cells_for_state(
    state: SessionState,
    grid_state: Any,
) -> set[tuple[int, int]]:
    """Cells a local endpoint bump may need opened against its own port pad."""
    base_x = int(grid_state.x)
    base_y = int(grid_state.y)
    step_x, step_y = angle_to_step(int(grid_state.angle) % 8)
    side_steps = ((-step_y, step_x), (step_y, -step_x))
    reach = max(1, int(state.kernel.radii.bend_radius_cells))
    axis_reach = 4 * reach
    lateral_reach = 2 * reach
    cells: set[tuple[int, int]] = set()
    for forward in range(-axis_reach, reach + 1):
        if forward == 0:
            continue
        x = base_x + step_x * forward
        y = base_y + step_y * forward
        if 0 <= x < int(state.obstacles.grid.width) and 0 <= y < int(state.obstacles.grid.height):
            cells.add((x, y))
    for side_x, side_y in side_steps:
        for lateral in range(1, lateral_reach + 1):
            for forward in range(-axis_reach, reach + 1):
                if forward == 0:
                    continue
                x = base_x + step_x * forward + side_x * lateral
                y = base_y + step_y * forward + side_y * lateral
                if 0 <= x < int(state.obstacles.grid.width) and 0 <= y < int(
                    state.obstacles.grid.height
                ):
                    cells.add((x, y))
    return cells


def _endpoint_grid_state(
    state: SessionState, port: Port, port_spec: str, *, as_target: bool
) -> tuple[Any, Any | None]:
    """Return the grid state a route starts or ends in at a port, and the port's fan-out anchor.

    With a fan-out anchor the state is the anchor's cell and heading, the
    heading reversed for a target. Without one (the second value is None)
    it is the port's own grid state, moved by the port's lane offset when
    it has one.
    """

    anchor = state.fanout.anchor_by_port_spec.get(port_spec)
    if anchor is not None:
        heading = int(anchor.physical_angle) + (4 if as_target else 0)
        return (
            state.rust_backend.State(int(anchor.state_x), int(anchor.state_y), heading % 8),
            anchor,
        )
    grid_state = port_to_grid_state(state, port, as_target=as_target)
    lane_offset = state.ports.state_lane_offsets.get((port_spec, as_target))
    if lane_offset is not None:
        grid_state = state.rust_backend.State(
            int(grid_state.x) + int(lane_offset[0]),
            int(grid_state.y) + int(lane_offset[1]),
            int(grid_state.angle),
        )
    return grid_state, None


def _box_of_an_endpoint_bump(state: SessionState, grid_state: Any) -> tuple[int, int, int, int]:
    """The box of cells `_endpoint_bump_candidate_open_cells_for_state` lies in, the state's cell included."""
    step_x, step_y = angle_to_step(int(grid_state.angle) % 8)
    reach = max(1, int(state.kernel.radii.bend_radius_cells))
    # forward from -4 * reach to reach along the step, sideways 2 * reach to either hand
    ahead, behind, beside = reach, 4 * reach, 2 * reach
    xs = (step_x * ahead, -step_x * behind)
    ys = (step_y * ahead, -step_y * behind)
    return (
        int(grid_state.x) + min(0, *xs) - abs(step_y) * beside,
        int(grid_state.y) + min(0, *ys) - abs(step_x) * beside,
        int(grid_state.x) + max(0, *xs) + abs(step_y) * beside,
        int(grid_state.y) + max(0, *ys) + abs(step_x) * beside,
    )


def _joined(
    first: tuple[int, int, int, int] | None, second: tuple[int, int, int, int] | None
) -> tuple[int, int, int, int] | None:
    if first is None or second is None:
        return first if second is None else second
    return (
        min(first[0], second[0]),
        min(first[1], second[1]),
        max(first[2], second[2]),
        max(first[3], second[3]),
    )


def _cell_of_um(state: SessionState, point: tuple[float, float]) -> tuple[int, int]:
    grid = state.obstacles.grid
    size = float(grid.grid_size_um)
    return (
        int((float(point[0]) - float(grid.origin[0])) // size),
        int((float(point[1]) - float(grid.origin[1])) // size),
    )


def _box_of_an_end(
    state: SessionState, port_spec: str, port: Any, grid_state: Any, anchor: Any | None
) -> tuple[int, int, int, int]:
    """A box that holds every cell `states_and_openings` may open at one port, and the port.

    The candidate cells of the port, whose box phase 4 recorded, its
    access cells, the cells of an endpoint bump with the cell of the
    state, the cell the port stands in and the cells of its fan-out stub.
    So the piece of the route that is certain at the port
    (`_certain_start`) lies in the box as well.
    """
    ports = state.ports
    box = ports.access_box_by_spec.get(port_spec)
    if box is None:
        candidate_cells = ports.access_candidate_cells_by_spec.get(port_spec, set())
        access_cells = ports.access_cells_by_spec.get(port_spec, set())
        box = _joined(
            box_of_cells(candidate_cells),
            None if access_cells <= candidate_cells else box_of_cells(access_cells),
        )
    x_min, y_min, x_max, y_max = _box_of_an_endpoint_bump(state, grid_state)
    center = center_of_port_um(port)
    if center is not None:
        x, y = _cell_of_um(state, center)
        x_min, y_min, x_max, y_max = min(x_min, x), min(y_min, y), max(x_max, x), max(y_max, y)
    joined = _joined(box, (x_min, y_min, x_max, y_max))
    if anchor is not None:
        joined = _joined(joined, box_of_cells(anchor.stub_center_cells))
    assert joined is not None
    return joined


class _Ends(NamedTuple):
    """The two ends of a job as `_states_of_the_ends` finds them."""

    specs: tuple[str, str]
    states: tuple[Any, Any]
    anchors: tuple[Any | None, Any | None]
    #: the cells of the states before a snap, and after it
    anchor_cells: set[tuple[int, int]]
    #: per end a box that holds its cells and the certain piece of its route
    boxes: tuple[tuple[int, int, int, int], tuple[int, int, int, int]]


def _cells_at_foreign_shapes(
    state: SessionState, job: RouteJob, cells: Collection[tuple[int, int]]
) -> Collection[tuple[int, int]]:
    """Those of the `cells` at one port that `job` does not open: the ones at a foreign shape.

    A cell the obstacle map holds static because of a shape of an instance
    that is neither end of the net, or of a shape the top cell draws: under
    the shape, or in the cells the map blocks around it for
    `waveguide_clearance_um`. Which cells those are is the map's answer, in
    whatever mode it was built (`ShapeOwners`). The band the map keeps
    beside a heater is not among them: a heater counts with its shape, and
    a clearance of its own at heaters is issue 217. The rounding of a
    distance to cells only narrows what the search may use here; whether a
    port is refused is not decided by cells (`_blocked_ports`).

    The cells blocked around the shapes of the net's own two instances
    stay open: the ports of one component lie closer together than any
    clearance.
    """
    return state.obstacles.shape_owners.cells_at_foreign_shapes(cells, {job.inst1, job.inst2})


def fanout_stub_cells_left_open(
    state: SessionState, job: RouteJob, port_spec: str
) -> set[tuple[int, int]]:
    """The cells around the fan-out stub of `port_spec` that its net `job` may open.

    The static cells of the stub without those at a shape of a foreign
    instance: the endpoint correction opens them on top of what
    `states_and_openings` gives, and takes the same filter. The cells the
    centre line of the stub passes stay: the stub is laid as it stands,
    and whether it may lie there is asked of its area (`_blocked_ports`).
    """
    cells = state.fanout.stub_static_cells_by_spec.get(port_spec)
    if not cells:
        return set()
    closed = set(_cells_at_foreign_shapes(state, job, cells))
    if not closed:
        return set(cells)
    anchor = state.fanout.anchor_by_port_spec.get(port_spec)
    if anchor is not None:
        closed.difference_update((int(x), int(y)) for x, y in anchor.stub_center_cells)
    return set(cells).difference(closed)


@dataclass(frozen=True)
class BlockedPort:
    """A port whose net cannot start or end: the certain piece of its route lies at a foreign shape."""

    net_name: str
    port_spec: str
    port_um: tuple[float, float]
    #: "The piece its route starts with", "The piece its route ends with"
    #: or "Its fan-out stub"
    what: str
    found: PieceAtAForeignShape
    clearance_um: float

    def sentence(self) -> str:
        """The port, the owner of the shape and what was measured, as one sentence of the error."""
        found = self.found
        whose = "a shape the top cell draws" if found.owner is None else f"instance {found.owner}"
        if found.overlap_um2 > 0.0:
            how = f"lies on a shape of it on layer {found.layer} by {found.overlap_um2:.3f} um2"
        else:
            how = (
                f"passes a shape of it at {found.distance_um:.3f} um, "
                f"below waveguide_clearance_um={self.clearance_um:g}"
            )
        return (
            f"No route for {self.net_name}: port {self.port_spec} at "
            f"({self.port_um[0]:g}, {self.port_um[1]:g}) um blocked by {whose}. "
            f"{self.what} {how}."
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


class _CertainStart(NamedTuple):
    """What of a route is certain at one end before a search, and the line it runs on from there.

    Lengths in um. `line_um` and `way` are the point and the unit vector of
    the line on which the route is realised as long as it runs straight
    from this end; positions on it are counted from `line_um`.
    """

    centerline: tuple[tuple[float, float], ...]
    """The centre line of the certain piece, from the port."""
    line_um: tuple[float, float]
    way: tuple[float, float]
    judged_um: float
    """How far along the line the certain piece reaches."""
    cell_edge_um: float
    """Where on the line the far edge of the cell of the state lies."""
    step_um: float
    """One cell further along the line: a cell's side, or its diagonal."""
    ahead_um: float
    """How far beyond the far edge of a cell the route may lie that runs through the cell."""
    to_row_um: tuple[float, float]
    """From a point of the line to the row of cells the search runs in."""
    runway: bool
    """Whether the cells ahead may be judged along the line (`_runway_cells_clear_of_foreign_shapes`)."""
    stub: bool
    """Whether the piece holds a fan-out stub."""


def _clearance_um(state: SessionState) -> float:
    config = state.obstacles.resolved_obstacle_config
    return max(0.0, float(getattr(config, "clearance_um", 0.0) or 0.0))


def _a_straight_route_gets_a_bump(
    state: SessionState, job: RouteJob, grid_states: tuple[Any, Any]
) -> bool:
    """Whether a route that runs straight from state to state is realised with a bump at a port.

    The two states face the same way, the target lies straight ahead of
    the source, and the two points the route is realised between
    (`routing_endpoint_center_um`) do not lie on one line along that way.
    The kernel then replaces the straight line by one with an offset bump
    that begins at the source or ends at the target
    (`try_apply_full_straight_offset_bump_correction` and
    `build_ordered_compact_offset_bump` in
    `crates/router-core/src/geometry_realization.rs`): at such a net
    no stretch at either port is known before the search.
    """
    source_state, target_state = grid_states
    angle = int(source_state.angle) % 8
    if angle != int(target_state.angle) % 8:
        return False
    step_x, step_y = angle_to_step(angle)
    delta_x = int(target_state.x) - int(source_state.x)
    delta_y = int(target_state.y) - int(source_state.y)
    if delta_x * step_y - delta_y * step_x != 0 or delta_x * step_x + delta_y * step_y <= 0:
        return False
    ends_um = []
    for spec, port in (
        (f"{job.inst1},{job.port1}", job.source_port),
        (f"{job.inst2},{job.port2}", job.target_port),
    ):
        anchor = state.fanout.anchor_by_port_spec.get(spec)
        ends_um.append(anchor.center_um if anchor is not None else center_of_port_um(port))
    if ends_um[0] is None or ends_um[1] is None:
        return False
    length = math.hypot(step_x, step_y)
    across_um = (
        (float(ends_um[1][0]) - float(ends_um[0][0])) * step_y
        - (float(ends_um[1][1]) - float(ends_um[0][1])) * step_x
    ) / length
    return abs(across_um) > _KERNEL_EPS_UM


def _certain_start(
    state: SessionState, port: Port, grid_state: Any, anchor: Any | None, *, bump: bool
) -> _CertainStart | None:
    """The piece of a route at a port that every route of the net contains, and its line.

    From the code that realises a route, not from a description of it:

    - The search leaves the source and arrives at the target with a
      straight move (`require_terminal_straights`, set for every search in
      `crates/router-core/src/engine/search_calls.rs`), the shortest of
      which is `straight_short_cells` long. On the grid a route so runs
      straight from the centre of the cell of its state for that length.
    - The realisation moves that run onto the port
      (`route_to_port_corrected_centerline_with_options_and_collision_check`
      in `crates/router-core/src/geometry_realization.rs`). Across the
      heading it shifts the run with the bend that follows it, so the run
      lies on the line of the port, however far the cell of the state
      lies beside that line (`absorb_endpoint_delta_into_existing_axis_runs`).
      Along the heading the run begins at the port, and its far end stays
      where it is, or moves with a diagonal run that takes up the offset
      (`diagonal_absorption_vectors`): back by the distance of the port
      from the centre of the cell along the heading, or back or forth by
      its distance across.

    So with the centre of the cell `along` um ahead of the port and
    `beside` um off its line, the route runs on the line of the port from
    the port for at least `straight + min(0, along - |beside|)` um, and a
    run through a cell may reach up to `|beside|` um beyond the cell's far
    edge. With a fan-out anchor the same holds from the anchor on, where
    the stub ends, and the stub lies as it was laid out.

    Nothing is certain, and None is returned, at a port without a centre
    or an orientation, where that length is not positive, and without an
    anchor where a straight route gets a bump (`bump`,
    `_a_straight_route_gets_a_bump`). With an anchor and a bump the stub
    alone is certain. Not known before the search and not covered: a
    crossing component on the first straight run of a route cuts the
    route there, and the stretch between the port and the crossing is
    realised by itself (`verify.endpoint_correction`), with a bump from
    the port on when it is straight and the port lies off its row. The
    logic check `realized.certain_piece_outside_route` holds every routed
    net against this.
    """
    grid = state.obstacles.grid
    cell_um = grid_cell_center(int(grid_state.x), int(grid_state.y), grid)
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
        orientation = getattr(port, "orientation", None)
        if center is None or orientation is None:
            return None
        line_um = (float(center[0]), float(center[1]))
        way = (
            math.cos(math.radians(float(orientation))),
            math.sin(math.radians(float(orientation))),
        )
    step_um = float(grid.grid_size_um) * (math.hypot(round(way[0]), round(way[1])) or 1.0)
    across = (-way[1], way[0])
    offset = (float(cell_um[0]) - line_um[0], float(cell_um[1]) - line_um[1])
    along = offset[0] * way[0] + offset[1] * way[1]
    beside = offset[0] * across[0] + offset[1] * across[1]
    primitives = state.kernel.primitive_cfg
    straight_um = step_um * min(
        int(primitives.straight_short_cells), int(primitives.straight_long_cells)
    )
    certain_um = 0.0 if bump else straight_um + min(0.0, along - abs(beside))
    if certain_um <= 0.0 and not stub:
        return None
    certain_um = max(0.0, certain_um)
    end = (line_um[0] + way[0] * certain_um, line_um[1] + way[1] * certain_um)
    return _CertainStart(
        centerline=(*stub, end) if stub and certain_um > 0.0 else stub or (line_um, end),
        line_um=line_um,
        way=way,
        judged_um=certain_um,
        cell_edge_um=along + step_um / 2.0,
        step_um=step_um,
        ahead_um=abs(beside),
        to_row_um=(across[0] * beside, across[1] * beside),
        runway=not bump,
        stub=bool(stub),
    )


def _blocked_ports(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    grid_states: tuple[Any, Any],
    anchors: tuple[Any | None, Any | None],
    foreign_near: Sequence[bool],
) -> tuple[list[BlockedPort], tuple[_CertainStart | None, _CertainStart | None]]:
    """The ends of `job` whose route cannot start or end, and per end what is certain there.

    Decided by the shapes, not by cells: the piece of the route at a port
    that every route of the net contains (`_certain_start`), as wide as a
    route, must not lie on a foreign shape, nor closer to a shape of a
    foreign instance than `waveguide_clearance_um`. Both are what the
    verifier reports of a realised route, measured the same way
    (`ShapeOwners.what_blocks`). A port is so refused only for a piece
    the verifier would report of every route of the net; what a route
    passes beyond that piece is the verifier's to report after routing.
    One difference: the hand-off knows the owners of pre-placed tiles
    (`--configuration tiles`) and measures their shapes, the verifier
    does not measure them.

    `foreign_near` says per end whether a foreign shape lies in the window
    of the box of that end (`_box_of_an_end`, `_foreign_near_the_ends`).
    With none there, the piece is not asked about: it lies in the box,
    and the window reaches the clearance and three cells beyond the box
    (`ShapeOwners.window_reach_um`), which holds a route up to six cells
    wide with its clearance.
    """
    bump = _a_straight_route_gets_a_bump(state, job, grid_states)
    starts = (
        _certain_start(state, job.source_port, grid_states[0], anchors[0], bump=bump),
        _certain_start(state, job.target_port, grid_states[1], anchors[1], bump=bump),
    )
    shape_owners = state.obstacles.shape_owners
    if not shape_owners.owners:
        return [], starts
    clearance_um = _clearance_um(state)
    half_width_um = float(settings.route_width_um) / 2.0
    own = {job.inst1, job.inst2}
    ends = (
        (f"{job.inst1},{job.port1}", "The piece its route starts with"),
        (f"{job.inst2},{job.port2}", "The piece its route ends with"),
    )
    blocked: list[BlockedPort] = []
    narrow = half_width_um <= 3.0 * float(state.obstacles.grid.grid_size_um)
    for (port_spec, what), start, near in zip(ends, starts, foreign_near, strict=True):
        if start is None or (narrow and not near):
            continue
        piece = shapely.LineString(start.centerline).buffer(half_width_um, cap_style="flat")
        found = shape_owners.what_blocks(piece, own, clearance_um)
        if found is None:
            continue
        blocked.append(
            BlockedPort(
                net_name=str(job.net_name),
                port_spec=port_spec,
                port_um=start.centerline[0],
                what="Its fan-out stub" if start.stub else what,
                found=found,
                clearance_um=clearance_um,
            )
        )
    return blocked, starts


def _cells_of_the_certain_piece(
    state: SessionState, start: _CertainStart
) -> tuple[tuple[int, int], ...]:
    """The cells the certain piece of a route runs through, where it is realised.

    The kernel holds the realised route against the static cells when it
    moves a route onto its ports, so these cells are open to the net:
    the shapes were asked about the piece (`_blocked_ports`). The piece
    may end on the far edge of a cell. The cell beyond that edge is not
    one of its cells, so the end is taken a thousandth of a cell before
    the edge.
    """
    centerline = start.centerline
    (before_x, before_y), (end_x, end_y) = centerline[-2], centerline[-1]
    length = math.hypot(end_x - before_x, end_y - before_y)
    if length <= 0.0:
        return centerline_grid_cells(state, centerline)
    back = min(length, float(state.obstacles.grid.grid_size_um) * 1e-3) / length
    end = (end_x - (end_x - before_x) * back, end_y - (end_y - before_y) * back)
    return centerline_grid_cells(state, [*centerline[:-1], end])


def _runway_cells_clear_of_foreign_shapes(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    start: _CertainStart,
    lane_cells: Collection[tuple[int, int]],
) -> set[tuple[int, int]]:
    """The cells straight ahead of a port that a route may run through, shape by shape.

    The run of a route straight out of its port is as little the search's
    to place as its first piece: the port stands where it stands. So the
    cells ahead in the row of the state, as far as the lane reaches, are
    judged by the shapes and not by cells, along the line the route is
    realised on (`_CertainStart.line_um`: the line of the port, which lies
    beside the row of a shifted state). A cell stays open when the
    stretch of that line a route through the cell may cover, from where
    the last stretch ended to `ahead_um` beyond the cell's far edge and
    as wide as a route, lies on no foreign shape and no closer to one
    than the clearance (`ShapeOwners.what_blocks`), up to the first
    stretch that does not. A foreign shape 3.5 um beside the line at a
    clearance of 3 um would otherwise close the row in front of the
    port, where the map rounds 3 um up to two cells of 2 um.

    With a cell of the row comes the cell the line passes beside it, the
    same cell unless the state is shifted: the search runs in the row,
    and the kernel holds the realised route, on the line, against the
    static cells when it moves the route onto its ports.

    Empty where the line is not known before the search (`runway`).
    """
    if not start.runway:
        return set()
    clearance_um = _clearance_um(state)
    half_width_um = float(settings.route_width_um) / 2.0
    own = {job.inst1, job.inst2}
    (line_x, line_y), (way_x, way_y) = start.line_um, start.way

    def at(position_um: float) -> tuple[float, float]:
        return (line_x + way_x * position_um, line_y + way_y * position_um)

    clear: set[tuple[int, int]] = set()
    judged_um = start.judged_um
    # the cell of the state first: the kernel opens it, and it is no cell of the lane
    for step in range(len(lane_cells) + 1):
        far_edge_um = start.cell_edge_um + step * start.step_um
        middle = at(far_edge_um - start.step_um / 2.0)
        cell = _cell_of_um(state, (middle[0] + start.to_row_um[0], middle[1] + start.to_row_um[1]))
        if step > 0 and cell not in lane_cells:
            break
        reach_um = far_edge_um + start.ahead_um
        if reach_um > judged_um:
            stretch = shapely.LineString([at(judged_um), at(reach_um)]).buffer(
                half_width_um, cap_style="flat"
            )
            if state.obstacles.shape_owners.what_blocks(stretch, own, clearance_um) is not None:
                break
            judged_um = reach_um
        clear.add(cell)
        clear.add(_cell_of_um(state, middle))
    return clear


def _cells_opened_at_the_ports(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    ends: Sequence[tuple[str, Any, _CertainStart | None, bool]],
) -> tuple[set[tuple[int, int]], set[tuple[int, int]], list[set[tuple[int, int]]]]:
    """The candidate cells and the access cells of the ports of `job`, and per port its bump cells.

    Without the cells at a foreign shape, except the cells of the certain
    piece of the route and those straight ahead of the port that the
    shapes leave clear (`_runway_cells_clear_of_foreign_shapes`): `elite_odl6` has a
    marker of the chip corner two cells from the cell of a pin's port,
    4 um from its line at a clearance of 3 um, and the cell the port
    stands in lies in the cells the map blocks around the marker. Where
    nothing is certain at a port before the search (`_certain_start`),
    no cell is taken out of the cells at a foreign shape.
    The cells are asked about port by port, so that the shapes are looked
    for around a port and not along the net, and only at a port with a
    foreign shape near. An end is the port, the state of the route there,
    what is certain of the route there and whether a foreign shape is near.
    """
    opened_candidate_cells: set[tuple[int, int]] = set()
    opened_cells_set: set[tuple[int, int]] = set()
    bump_open_cells: list[set[tuple[int, int]]] = []
    for port_spec, grid_state, start, foreign_near in ends:
        candidate_cells = _opened_cells_for_spec(
            state, state.ports.access_candidate_cells_by_spec, port_spec
        )
        access_cells = _opened_cells_for_spec(state, state.ports.access_cells_by_spec, port_spec)
        bump_cells = _endpoint_bump_candidate_open_cells_for_state(state, grid_state)
        bump_open_cells.append(bump_cells)
        if foreign_near:
            lane_cells = candidate_cells | access_cells
            closed = set(_cells_at_foreign_shapes(state, job, lane_cells | bump_cells))
            if closed and start is not None:
                # the certain piece was judged by the shapes (`_blocked_ports`), and so
                # is the run ahead of it: their cells are not judged by cells again
                closed.difference_update(_cells_of_the_certain_piece(state, start))
                closed -= _runway_cells_clear_of_foreign_shapes(
                    settings, state, job, start, lane_cells
                )
            candidate_cells.difference_update(closed)
            access_cells.difference_update(closed)
            bump_cells.difference_update(closed)
        # the cells of a port come as sets of their own: the first end's are taken as they are
        if opened_candidate_cells:
            opened_candidate_cells.update(candidate_cells)
        else:
            opened_candidate_cells = candidate_cells
        if opened_cells_set:
            opened_cells_set.update(access_cells)
        else:
            opened_cells_set = access_cells
    return opened_candidate_cells, opened_cells_set, bump_open_cells


def _states_of_the_ends(settings: SessionSettings, state: SessionState, job: RouteJob) -> _Ends:
    """The two grid states of a job, the anchors they come from and the boxes of their cells.

    A state comes from the port's fan-out anchor if it has one (the heading reversed
    for the target), otherwise from the port, shifted by its lane offset; two states
    without anchors may then be snapped onto a common line.
    """
    port1_spec = f"{job.inst1},{job.port1}"
    port2_spec = f"{job.inst2},{job.port2}"
    source_state, source_fanout_anchor = _endpoint_grid_state(
        state, job.source_port, port1_spec, as_target=False
    )
    target_state, target_fanout_anchor = _endpoint_grid_state(
        state, job.target_port, port2_spec, as_target=True
    )
    if source_fanout_anchor is None and target_fanout_anchor is None:
        source_state, target_state, original_anchor_cells = _snap_nearly_collinear_states(
            state,
            source_state,
            target_state,
            job.source_port,
            job.target_port,
            port1_spec,
            port2_spec,
        )
        source_state, target_state, snapped_anchor_cells = _snap_same_heading_minimum_bend_offset(
            settings, state, source_state, target_state
        )
        original_anchor_cells.update(snapped_anchor_cells)
    else:
        original_anchor_cells = {
            (int(source_state.x), int(source_state.y)),
            (int(target_state.x), int(target_state.y)),
        }
    original_anchor_cells.update(
        {
            (int(source_state.x), int(source_state.y)),
            (int(target_state.x), int(target_state.y)),
        }
    )
    return _Ends(
        (port1_spec, port2_spec),
        (source_state, target_state),
        (source_fanout_anchor, target_fanout_anchor),
        original_anchor_cells,
        (
            _box_of_an_end(state, port1_spec, job.source_port, source_state, source_fanout_anchor),
            _box_of_an_end(state, port2_spec, job.target_port, target_state, target_fanout_anchor),
        ),
    )


def _foreign_near_the_ends(
    state: SessionState, jobs: Sequence[RouteJob], ends: Sequence[_Ends]
) -> list[tuple[bool, bool]]:
    """Per job and end: whether a shape that is foreign to the net lies in the window of its box.

    One query of the index of the shapes for all ends
    (`ShapeOwners.owner_numbers_near`). With no foreign shape there,
    nothing else is asked at that port: no cell of it is static for one,
    and its certain piece lies on none and within the clearance of none.
    """
    shape_owners = state.obstacles.shape_owners
    if not shape_owners.owners:
        return [(False, False)] * len(jobs)
    near = shape_owners.owner_numbers_near([box for end in ends for box in end.boxes])
    return [
        (
            shape_owners.foreign_among(near[2 * index], (job.inst1, job.inst2)),
            shape_owners.foreign_among(near[2 * index + 1], (job.inst1, job.inst2)),
        )
        for index, job in enumerate(jobs)
    ]


def states_and_openings(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    ends: _Ends | None = None,
    foreign_near: tuple[bool, bool] | None = None,
) -> StateOpenings:
    """Compute the two grid states of a job and the cells opened for its endpoints.

    `ends` and `foreign_near` are the answers of `_states_of_the_ends` and
    `_foreign_near_the_ends` when the openings of many nets are computed,
    so that the shapes near all ports are asked about at once; without
    them this job is asked about by itself, with the same result.

    A state comes from the port's fan-out anchor if it has one (the heading reversed
    for the target), otherwise from the port, shifted by its lane offset; two states
    without anchors may then be snapped onto a common line.

    Returns:
        The source state, the target state, the opened candidate cells (the access
        candidate cells of both ports plus the endpoint-bump cells), the opened cells
        (the access cells of both ports) and the opened cells as a sorted list. Both
        cell sets also hold the cells of the two states and of the states
        before a snap, and exclude the fan-out stub cells of other ports. Of
        the cells of a port and of an endpoint bump, those at a shape of a
        foreign instance (`_cells_at_foreign_shapes`) are in neither; the
        cells of the states, of the certain piece of the route and of the
        clear run straight ahead of it are
        (`_cells_opened_at_the_ports`). Last, per end the centre line of
        the certain piece (`_certain_start`), empty where none is certain.

    Raises:
        BlockedPortError: the piece of the route that is certain at one
            of the two ports lies on a foreign shape or closer to one
            than the clearance (`_blocked_ports`).
    """
    if ends is None or foreign_near is None:
        ends = _states_of_the_ends(settings, state, job)
        (foreign_near,) = _foreign_near_the_ends(state, [job], [ends])
    (port1_spec, port2_spec), (source_state, target_state), anchors, anchor_cells, _boxes = ends
    blocked_ports, starts = _blocked_ports(
        settings, state, job, (source_state, target_state), anchors, foreign_near
    )
    if blocked_ports:
        raise BlockedPortError(blocked_ports)
    opened_candidate_cells, opened_cells_set, bump_open_cells = _cells_opened_at_the_ports(
        settings,
        state,
        job,
        (
            (port1_spec, source_state, starts[0], foreign_near[0]),
            (port2_spec, target_state, starts[1], foreign_near[1]),
        ),
    )
    # the cells of the states are opened whatever the map blocks around a foreign shape
    # there: the kernel opens them anyway, and `_blocked_ports` has asked the shapes
    opened_candidate_cells.update(anchor_cells)
    opened_cells_set.update(anchor_cells)
    if state.fanout.stub_static_cells:
        current_fanout_stub_open_cells: set[tuple[int, int]] = set()
        current_fanout_stub_open_cells.update(
            state.fanout.stub_static_cells_by_spec.get(port1_spec, set())
        )
        current_fanout_stub_open_cells.update(
            state.fanout.stub_static_cells_by_spec.get(port2_spec, set())
        )
        allowed_fanout_stub_open_cells = current_fanout_stub_open_cells | anchor_cells
        foreign_fanout_stub_static_cells = (
            state.fanout.stub_static_cells - allowed_fanout_stub_open_cells
        )
        opened_candidate_cells.difference_update(foreign_fanout_stub_static_cells)
        opened_cells_set.difference_update(foreign_fanout_stub_static_cells)
    source_endpoint_bump_open_cells, target_endpoint_bump_open_cells = bump_open_cells
    opened_candidate_cells.update(source_endpoint_bump_open_cells)
    opened_candidate_cells.update(target_endpoint_bump_open_cells)
    trace_endpoint_bumps = settings.router_config.diagnostics.trace_endpoint_bump_nets
    if trace_endpoint_bumps is not None and (
        trace_endpoint_bumps == ALL_NETS or str(int(job.net_id)) in trace_endpoint_bumps
    ):
        _LOGGER.info(
            "endpoint_open_trace "
            f"net_id={int(job.net_id)} "
            f"source_state=({int(source_state.x)},{int(source_state.y)},{int(source_state.angle)}) "
            f"target_state=({int(target_state.x)},{int(target_state.y)},{int(target_state.angle)}) "
            f"source_bump_open={len(source_endpoint_bump_open_cells)} "
            f"target_bump_open={len(target_endpoint_bump_open_cells)} "
            f"opened_candidate={len(opened_candidate_cells)} "
            f"has_112_243={(112, 243) in opened_candidate_cells}"
        )
    return StateOpenings(
        source_state,
        target_state,
        opened_candidate_cells,
        opened_cells_set,
        sorted(opened_cells_set),
        (
            starts[0].centerline if starts[0] is not None else (),
            starts[1].centerline if starts[1] is not None else (),
        ),
    )


def _in_routing_order(
    settings: SessionSettings, state: SessionState, route_jobs: list[RouteJob]
) -> list[RouteJob]:
    """Step 1: order the jobs and renumber them when repair is enabled.

    Without repair the declaration order stays: plain A* cannot recover
    from a net that a changed order routes into a committed one.
    """
    repair_enabled = (settings.ripup_reroute_config or RipupRerouteConfig()).enabled
    if repair_enabled:
        route_jobs = _topological_net_route_order(settings, state, route_jobs)
        # Renumber so `route_index` is the execution position, layer by
        # layer. Everything a person points at by index -- the
        # `Routing [i/N]` lines, `--debug-svgs <selector>`,
        # `--debug-stop-after-route N`, a partial GDS "up to the failure"
        # -- then follows the order the nets are actually routed in,
        # instead of the schematic's declaration order (which, with
        # pre-placed crossing grids, lists every `__from_grid` stub after
        # every `__to_grid` one, so a stop-after cut used to drop nets
        # that had already been routed). `net_id` is untouched: it is
        # the identity the obstacle map and bookkeeping key on.
        route_jobs = [
            replace(job, route_index=position) for position, job in enumerate(route_jobs, start=1)
        ]
    return route_jobs


def _hand_static_cells_to_kernel(
    settings: SessionSettings,
    state: SessionState,
) -> StaticHandoffCells:
    """Step 2: give the kernel the static map, the port reservations and the die keep-out.

    Raises:
        RuntimeError: the loaded kernel lacks one of the static-geometry calls.
    """
    obstacle_map = state.obstacles.obstacle_map
    port_runway_static_cells: set[tuple[int, int]] = set()
    for cells in state.ports.runway_cells_by_spec.values():
        port_runway_static_cells.update(cells)
    debug_port_keepout_cells = set(port_runway_static_cells)
    debug_port_keepout_cells.update(state.fanout.stub_static_cells)
    blocked_cells_before_port_reservations = set(state.kernel.static.raw_static_cells)
    blocked_cells_before_port_reservations.update(port_runway_static_cells)
    blocked_cells_before_port_reservations.update(state.fanout.stub_static_cells)

    t_static_handoff_start = timing.pipeline_timer_start(settings)
    blocked_rects_for_diagnostics: list[tuple[int, int, int, int]] = []
    blocked_static_rects = [
        (int(rect[0]), int(rect[1]), int(rect[2]), int(rect[3]))
        for rect in obstacle_map.blocked_static_rects
    ]
    blocked_rects_for_diagnostics = list(blocked_static_rects)
    if kernel_reads_rects(obstacle_map):
        if not hasattr(state.kernel.router, "set_static_rects"):
            raise RuntimeError(
                "The loaded photonic_router._rust extension does not expose "
                "PyPhotonicRouter.set_static_rects. Rebuild it with "
                "`maturin develop --release`; otherwise bounding_boxes mode "
                "cannot use compact static rectangles."
            )
        state.kernel.router.set_static_rects(blocked_static_rects)
    else:
        state.kernel.router.set_static_cells(sorted(state.kernel.static.raw_static_cells))
    if port_runway_static_cells or state.fanout.stub_static_cells:
        if not hasattr(state.kernel.router, "add_static_cells"):
            raise RuntimeError(
                "The loaded photonic_router._rust extension does not expose "
                "PyPhotonicRouter.add_static_cells. Rebuild it with "
                "`maturin develop --release`."
            )
        state.kernel.router.add_static_cells(
            sorted(port_runway_static_cells | state.fanout.stub_static_cells)
        )
    # Chip-boundary keepout: the grid padding outside the routable die
    # (`StaticObstacleMapData.routable_bbox`) is static, so no route can
    # leave the chip (e.g. east of the output couplers) and come back.
    chip_boundary_rects = [
        (int(rect[0]), int(rect[1]), int(rect[2]), int(rect[3]))
        for rect in obstacle_map.chip_boundary_rects
    ]
    if chip_boundary_rects:
        if not hasattr(state.kernel.router, "add_static_rects"):
            raise RuntimeError(
                "The loaded photonic_router._rust extension does not expose "
                "PyPhotonicRouter.add_static_rects. Rebuild it with "
                "`maturin develop --release`."
            )
        state.kernel.router.add_static_rects(chip_boundary_rects)
        blocked_rects_for_diagnostics.extend(chip_boundary_rects)
        if settings.verbose_route_diagnostics:
            _LOGGER.info(
                "  Chip-boundary keepout: "
                f"routable_bbox={getattr(obstacle_map, 'routable_bbox', None)} "
                f"rects={chip_boundary_rects}"
            )
    # The kernel keeps the routable box itself too: the second try of its
    # endpoint correction checks its line against the box, to half a cell
    # like the photonic verification, which the keepout cells cannot say.
    routable_bbox = getattr(obstacle_map, "routable_bbox", None)
    if routable_bbox is not None:
        state.kernel.router.set_routable_bbox_um(tuple(float(value) for value in routable_bbox))
    timing.record_pipeline_timing(settings, state, "static_map_handoff", t_static_handoff_start)

    return StaticHandoffCells(
        debug_port_keepout_cells=debug_port_keepout_cells,
        blocked_cells_before_port_reservations=blocked_cells_before_port_reservations,
        blocked_rects_for_diagnostics=blocked_rects_for_diagnostics,
    )


def _jobs_of_this_run(settings: SessionSettings, full_route_jobs: list[RouteJob]) -> list[RouteJob]:
    """Step 3: cut the ordered jobs down to what the debug limits let this run route.

    Raises:
        ValueError: `debug_stop_after_route_index` exceeds the number of jobs.
    """
    route_jobs = full_route_jobs
    full_route_count = len(full_route_jobs)
    if (
        settings.debug_stop_after_route_index is not None
        and int(settings.debug_stop_after_route_index) > full_route_count
    ):
        raise ValueError(
            "debug_stop_after_route_index exceeds route count "
            f"({settings.debug_stop_after_route_index} > {full_route_count})"
        )
    if settings.debug_stop_after_route_index is not None:
        stop_index = int(settings.debug_stop_after_route_index)
        route_jobs = [job for job in full_route_jobs if int(job.route_index) <= stop_index]
        if settings.verbose_route_diagnostics or settings.debug_route_indices is not None:
            _LOGGER.info(
                f"  Debug stop-after-route active: routing {len(route_jobs)} "
                f"of {full_route_count} full-context routes"
            )
    debug_execution_limit = settings.config.diagnostics.debug_execution_limit
    if debug_execution_limit is not None:
        original_route_job_count = len(route_jobs)
        route_jobs = route_jobs[:debug_execution_limit]
        if settings.verbose_route_diagnostics or settings.debug_route_indices is not None:
            _LOGGER.info(
                "  Debug execution limit active: routing "
                f"{len(route_jobs)} of {original_route_job_count} selected "
                "routes in actual execution order"
            )

    return route_jobs


def _precompute_openings(
    settings: SessionSettings, state: SessionState, route_jobs: list[RouteJob]
) -> tuple[dict[int, StateOpenings], dict[int, list[tuple[int, int]]]]:
    """Step 5: per net the endpoint states with their opened cells, and the exempt cells.

    Raises:
        RuntimeError: the loaded kernel lacks the clearance-exempt batch call.
    """
    if not hasattr(state.kernel.router, "build_dynamic_clearance_exempt_cells_for_routes"):
        extension_path = getattr(state.rust_backend, "__file__", "<unknown>")
        raise RuntimeError(
            "The loaded photonic_router._rust extension does not expose "
            "PyPhotonicRouter.build_dynamic_clearance_exempt_cells_for_routes. "
            "Rebuild it with `maturin develop --release`. "
            f"Loaded extension: {extension_path}"
        )

    t_state_opening_precompute_start = timing.pipeline_timer_start(settings)
    state_openings_by_id: dict[int, StateOpenings] = {}
    blocked_ports: list[BlockedPort] = []
    ends = [_states_of_the_ends(settings, state, job) for job in route_jobs]
    foreign_near = _foreign_near_the_ends(state, route_jobs, ends)
    for job, ends_of_job, near in zip(route_jobs, ends, foreign_near, strict=True):
        try:
            state_openings_by_id[int(job.net_id)] = states_and_openings(
                settings, state, job, ends_of_job, near
            )
        except BlockedPortError as blocked:
            blocked_ports.extend(blocked.ports)
    if blocked_ports:
        # every blocked port of the circuit in one error, not the first net's alone
        raise BlockedPortError(blocked_ports)
    timing.record_pipeline_timing(
        settings,
        state,
        "state_opening_precompute",
        t_state_opening_precompute_start,
    )
    clearance_exempt_inputs = [
        (int(net_id), state_openings[0], state_openings[1], state_openings[4])
        for net_id, state_openings in state_openings_by_id.items()
    ]
    t_clearance_exempt_batch_start = timing.pipeline_timer_start(settings)
    clearance_exempt_cells_by_id = {
        int(net_id): [(int(cell[0]), int(cell[1])) for cell in cells]
        for net_id, cells in state.kernel.router.build_dynamic_clearance_exempt_cells_for_routes(
            clearance_exempt_inputs,
            int(state.kernel.radii.commit_radius_cells),
            int(state.kernel.lanes.port_lane_length_cells),
        )
    }
    timing.record_pipeline_timing(
        settings,
        state,
        "clearance_exempt_batch",
        t_clearance_exempt_batch_start,
    )

    return state_openings_by_id, clearance_exempt_cells_by_id


def finalize_route_jobs_and_static_handoff(
    settings: SessionSettings,
    state: SessionState,
    route_jobs: list[RouteJob],
) -> FinalJobs:
    """Phase 5: order the jobs, hand the static cells to the kernel, prepare the run.

    Stores two frozen records, `state.static_cells` (what the kernel was
    given beyond the obstacle map) and `state.run` (the jobs of this run
    and what was precomputed for them), and starts the search's log
    (`state.search`), which phase 6 fills. Returns the jobs of this run and the
    clock reading from before the precomputation, so that the search time
    the caller measures covers it.
    """
    full_route_jobs = _in_routing_order(settings, state, route_jobs)
    state.static_cells = _hand_static_cells_to_kernel(settings, state)
    route_jobs = _jobs_of_this_run(settings, full_route_jobs)

    route_order = [job.net_id for job in route_jobs]
    collect_timing = (
        settings.debug_timing
        or settings.collect_route_stats
        or settings.collect_attempt_diagnostics
    )
    track_dynamic_cells = state.obstacles.diagnostics_enabled
    state.search = SearchLog.start(route_order, track_dynamic_cells=track_dynamic_cells)
    t_astar_start = 0.0
    if collect_timing:
        t_astar_start = time.perf_counter()

    state_openings_by_id, clearance_exempt_cells_by_id = _precompute_openings(
        settings, state, route_jobs
    )
    state.run = RunPlan(
        route_order=route_order,
        route_jobs_by_id={job.net_id: job for job in route_jobs},
        full_route_jobs_by_route_index={int(job.route_index): job for job in full_route_jobs},
        state_openings_by_id=state_openings_by_id,
        clearance_exempt_cells_by_id=clearance_exempt_cells_by_id,
        realization_grid_spec=(
            int(state.obstacles.grid.width),
            int(state.obstacles.grid.height),
            float(state.obstacles.grid.grid_size_um),
            float(state.kernel.frame.origin_x_um),
            float(state.kernel.frame.origin_y_um),
        ),
        repair_config=settings.ripup_reroute_config or RipupRerouteConfig(),
        collect_timing=collect_timing,
        track_dynamic_cells=track_dynamic_cells,
    )
    return FinalJobs(route_jobs, t_astar_start)

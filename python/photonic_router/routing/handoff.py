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
    JudgedAtAPort,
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
from photonic_router.routing.shape_owners import PieceAtAForeignShape, Slice, box_of_cells
from photonic_router.routing.state import SearchLog, SessionState
from photonic_router.static_obstacle_builder import (
    grid_cell_center,
    kernel_reads_rects,
    physical_to_grid,
)

_LOGGER = logging.getLogger(__name__)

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


def _box_of_an_end(
    state: SessionState, port_spec: str, port: Any, grid_state: Any, anchor: Any | None
) -> tuple[int, int, int, int]:
    """A box that holds every cell `states_and_openings` may open at one port, and the port.

    The candidate cells of the port, whose box phase 4 recorded, its
    access cells, the cells of an endpoint bump with the cell of the
    state, the cell the port stands in and the cells of its fan-out stub.
    So what is held against the foreign shapes at the port
    (`_start_at_a_port`) lies in the box or within a cell of it.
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
        x, y = physical_to_grid(float(center[0]), float(center[1]), state.obstacles.grid)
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
    #: per end a box that holds its cells and the port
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
    """A port whose net cannot start or end: every route of it lies at a foreign shape there."""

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


class _Start(NamedTuple):
    """What is held against the foreign shapes at one end of a net before a search.

    Lengths in um. `line_um` and `way` are the point at which the route
    begins (the port, or the end of its fan-out stub) and the unit vector
    along which it leaves; positions on that line are counted from
    `line_um`.
    """

    stub: tuple[tuple[float, float], ...]
    """The centre line of the fan-out stub, which is laid as it stands; empty without one."""
    line_um: tuple[float, float]
    way: tuple[float, float]
    half_width_um: float
    """Half the width of a route."""
    bend_radius_um: float
    """The bend radius of the search, on the centre line."""
    start_um: float
    """How far along the line the start of the route is asked whether it lies on a foreign
    shape (`slices`): the shortest straight move of the search."""
    cell_edge_um: float
    """Where on the line the far edge of the cell of the state lies."""
    step_um: float
    """One cell further along the line: a cell's side, or its diagonal."""
    to_row_um: tuple[float, float]
    """From a point of the line to the row of cells the search runs in."""
    bump: bool
    """Whether a straight route of the net gets a bump (`_a_straight_route_gets_a_bump`)."""

    def at(self, along_um: float, across_um: float = 0.0) -> tuple[float, float]:
        """The point `along_um` along the line and `across_um` to the left of it."""
        (x, y), (way_x, way_y) = self.line_um, self.way
        return (x + way_x * along_um - way_y * across_um, y + way_y * along_um + way_x * across_um)

    def margin_um(self, along_um: float) -> float | None:
        """`most_a_start_leaves_its_line_um` of this start, `along_um` along the line."""
        return most_a_start_leaves_its_line_um(self.bend_radius_um, self.half_width_um, along_um)

    def slices(self, from_um: float, to_um: float) -> tuple[Slice, ...] | None:
        """The line between two positions as slices that hold the route wherever it is realised.

        A slice is `_SLICES_PER_CELL` to a cell long and as wide as a
        route and its margin at the far end of the slice to either side.
        Where a realised route passes the slice it lies in it, so of the
        area of the slice all but twice the margin times its length is
        route (`Slice.spare_um2`), wherever in the slice the route lies.
        The margin of a slice is the one at its far end.

        None where the margin is not bounded up to `to_um`.
        """
        count = max(1, math.ceil((to_um - from_um) / self.step_um * _SLICES_PER_CELL - 1e-9))
        slices: list[Slice] = []
        for number in range(count):
            near_um = from_um + (to_um - from_um) * number / count
            far_um = from_um + (to_um - from_um) * (number + 1) / count
            margin_um = self.margin_um(far_um)
            if margin_um is None:
                return None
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

    def judged(self) -> JudgedAtAPort:
        """What was held against the shapes, for the logic check on the realised route."""
        return JudgedAtAPort(slices=self.slices(0.0, self.start_um) or (), stub_um=self.stub)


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


def _start_at_a_port(
    settings: SessionSettings,
    state: SessionState,
    port: Port,
    grid_state: Any,
    anchor: Any | None,
    *,
    bump: bool,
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
    (`_way_out_of_a_port`): nothing is derived of a route there.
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
        out = _way_out_of_a_port(port, grid_state)
        if center is None or out is None:
            return None
        line_um = (float(center[0]), float(center[1]))
        way = out
    size_um = float(grid.grid_size_um)
    step_um = size_um * (math.hypot(round(way[0]), round(way[1])) or 1.0)
    across = (-way[1], way[0])
    offset = (float(cell_um[0]) - line_um[0], float(cell_um[1]) - line_um[1])
    along = offset[0] * way[0] + offset[1] * way[1]
    beside = offset[0] * across[0] + offset[1] * across[1]
    primitives = state.kernel.primitive_cfg
    straight_um = step_um * min(
        int(primitives.straight_short_cells), int(primitives.straight_long_cells)
    )
    return _Start(
        stub=stub,
        line_um=line_um,
        way=way,
        half_width_um=float(settings.route_width_um) / 2.0,
        bend_radius_um=size_um * int(primitives.bend_radius_cells),
        start_um=straight_um,
        cell_edge_um=along + step_um / 2.0,
        step_um=step_um,
        to_row_um=(across[0] * beside, across[1] * beside),
        bump=bump,
    )


def _blocked_ports(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    grid_states: tuple[Any, Any],
    anchors: tuple[Any | None, Any | None],
    foreign_near: Sequence[bool],
) -> tuple[list[BlockedPort], tuple[_Start | None, _Start | None]]:
    """The ends of `job` whose route cannot start or end, and per end what was held against the shapes.

    A port is refused for one thing only: every realised route of its net
    lies on a foreign shape there by more than
    `MIN_OBSTACLE_OVERLAP_AREA_UM2`, the verifier's
    `waveguide_obstacle_overlap`. The verifier, after the search, is the
    judge of a route; a refusal here is the same finding earlier and
    with the port named. Two tests per end (`_start_at_a_port`):

    - The fan-out stub, as wide as a route, lies on a foreign shape
      (`ShapeOwners.lies_on`).
    - The start lies on a foreign shape wherever the route is realised
      within its margin (`ShapeOwners.certainly_lies_on`). A shape
      across the line of the port counts as it lies; a shape that only
      reaches into the side of a straight route does not, a route that
      turns away at the port lies clear of it.

    A distance below `waveguide_clearance_um` never refuses a port. The
    straight approach to a port is where the placement puts it: with end
    components side by side 2 um apart, every route into one passes its
    neighbour at 1.5 um, and no route can do better. The verifier
    reports that distance on the realised route
    (`waveguide_foreign_distance`), as it does without this rule.

    The area on a shape is added up here from the polygons of one owner,
    not by the verifier's boolean of regions, against the same
    threshold. One difference in what is measured: the hand-off knows
    the owners of pre-placed tiles (`--configuration tiles`) and
    measures their shapes, the verifier does not measure them.

    `foreign_near` says per end whether a foreign shape lies in the window
    of the box of that end (`_box_of_an_end`, `_foreign_near_the_ends`).
    With none there, nothing is asked at that end: what is asked about
    lies in the box or within a cell of it, and the window reaches the
    clearance and three cells beyond the box
    (`ShapeOwners.window_reach_um`), which holds a route up to six cells
    wide.
    """
    bump = _a_straight_route_gets_a_bump(state, job, grid_states)
    starts = (
        _start_at_a_port(settings, state, job.source_port, grid_states[0], anchors[0], bump=bump),
        _start_at_a_port(settings, state, job.target_port, grid_states[1], anchors[1], bump=bump),
    )
    shape_owners = state.obstacles.shape_owners
    if not shape_owners.owners:
        return [], starts
    own = {job.inst1, job.inst2}
    ends = (
        (f"{job.inst1},{job.port1}", "The piece its route starts with"),
        (f"{job.inst2},{job.port2}", "The piece its route ends with"),
    )
    blocked: list[BlockedPort] = []
    narrow = float(settings.route_width_um) <= 6.0 * float(state.obstacles.grid.grid_size_um)
    for (port_spec, what), start, near in zip(ends, starts, foreign_near, strict=True):
        if start is None or (narrow and not near):
            continue
        found: PieceAtAForeignShape | None = None
        if start.stub:
            found = shape_owners.lies_on(
                shapely.LineString(start.stub).buffer(start.half_width_um, cap_style="flat"), own
            )
        if found is not None:
            what = "Its fan-out stub"
        else:
            found = shape_owners.certainly_lies_on(start.slices(0.0, start.start_um) or (), own)
        if found is None:
            continue
        blocked.append(
            BlockedPort(
                net_name=str(job.net_name),
                port_spec=port_spec,
                port_um=start.stub[0] if start.stub else start.line_um,
                what=what,
                found=found,
            )
        )
    return blocked, starts


def _cells_ahead_of_a_port(
    state: SessionState, start: _Start, lane_cells: Collection[tuple[int, int]]
) -> set[tuple[int, int]]:
    """The cells of the straight approach to a port: they are not closed at a foreign shape.

    The run of a route straight out of its port is not the search's to
    place: the port stands where the placement puts it. So the cell of
    the state and the cells ahead of it in its row, as far as the lane
    of the port reaches, stay open as they are without this rule, also
    where a foreign shape lies closer than the clearance beside them or
    on them. End components side by side 2 um apart leave every route
    into one of them 1.5 um from its neighbour; closed, the row would
    leave the net without a route, and open, the verifier reports the
    distance on the realised route. `elite_odl6` has a marker of the
    chip corner two cells from the cell of a pin's port, 4 um from its
    line at a clearance of 3 um.

    With a cell of the row comes the cell the line of the port passes
    beside it, the same cell unless the state is shifted: the search runs
    in the row, and the kernel holds the realised route, on the line,
    against the static cells when it moves the route onto its ports. The
    cells of the fan-out stub and of the start of the route
    (`_Start.start_um`) are among the cells as well.
    """
    grid = state.obstacles.grid
    cells: set[tuple[int, int]] = set()
    # the cell of the state first: the kernel opens it, and it is no cell of the lane
    for step in range(len(lane_cells) + 1):
        on_line = start.at(start.cell_edge_um + (step - 0.5) * start.step_um)
        cell = physical_to_grid(
            on_line[0] + start.to_row_um[0], on_line[1] + start.to_row_um[1], grid
        )
        if step > 0 and cell not in lane_cells:
            break
        cells.add(cell)
        cells.add(physical_to_grid(on_line[0], on_line[1], grid))
    if len(start.stub) >= 2:
        cells.update(centerline_grid_cells(state, start.stub))
    # the cells of the start itself, from the port on: the cell the port stands in may lie
    # before the cell of the state. An end on the far edge of a cell is not in the next cell
    short_um = start.start_um - float(grid.grid_size_um) * 1e-3
    cells.update(centerline_grid_cells(state, [start.at(0.0), start.at(short_um)]))
    return cells


def _cells_opened_at_the_ports(
    state: SessionState,
    job: RouteJob,
    ends: Sequence[tuple[str, Any, _Start | None, bool]],
) -> tuple[set[tuple[int, int]], set[tuple[int, int]], list[set[tuple[int, int]]]]:
    """The candidate cells and the access cells of the ports of `job`, and per port its bump cells.

    Without the cells at a foreign shape (`_cells_at_foreign_shapes`),
    except the cells of the straight approach to the port
    (`_cells_ahead_of_a_port`): closed are the cells that are a choice of
    the search, beside the line of the port and for an endpoint bump.
    No cell is closed at a net whose straight route gets a bump
    (`_Start.bump`), nor at a port of which nothing is derived
    (`_start_at_a_port` gives None): the bump is laid beside the row,
    where it finds room is not known before the search, and a row closed
    in front of such a port leaves the net without a route (a foreign
    shape 4.1 um beside the row at a clearance of 3 um closes it, the map
    rounds 3 um up to two cells of 2 um).
    The cells are asked about port by port, so that the shapes are looked
    for around a port and not along the net, and only at a port with a
    foreign shape near. An end is the port, the state of the route there,
    what is held against the shapes there and whether a foreign shape is near.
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
        if foreign_near and start is not None and not start.bump:
            lane_cells = candidate_cells | access_cells
            closed = set(_cells_at_foreign_shapes(state, job, lane_cells | bump_cells))
            if closed:
                closed -= _cells_ahead_of_a_port(state, start, lane_cells)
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
    and the start of its route lies on none.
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
        cells of the states and the cells a route needs to leave its port
        are (`_cells_opened_at_the_ports`). Last, per end what was held
        against the foreign shapes (`_start_at_a_port`).

    Raises:
        BlockedPortError: every route of the net lies on a foreign shape
            at one of the two ports (`_blocked_ports`).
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
            starts[0].judged() if starts[0] is not None else JudgedAtAPort(),
            starts[1].judged() if starts[1] is not None else JudgedAtAPort(),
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

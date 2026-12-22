"""Phase 5: the final route jobs and the static handoff to the kernel."""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, replace
from typing import Any

from gdsfactory.typings import Port

from photonic_router.config import ALL_NETS
from photonic_router.crossings.preplaced_crossing_grids import is_grid_element
from photonic_router.records.route_order import depth_by_node_from_jobs, order_route_jobs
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
from photonic_router.routing.route_jobs import angle_to_step, cell_in_grid, port_to_grid_state
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.shape_owners import (
    AROUND_A_SHAPE,
    IN_THE_BOX_OF_A_SHAPE,
    UNDER_A_SHAPE,
    CellsAtForeignShapes,
)
from photonic_router.routing.state import SearchLog, SessionState
from photonic_router.static_obstacle_builder import (
    grid_cell_center,
    heater_clearance_applies,
    kernel_reads_rects,
)

_LOGGER = logging.getLogger(__name__)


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


def _cells_at_foreign_shapes(
    state: SessionState,
    job: RouteJob,
    cells: Iterable[tuple[int, int]],
    *,
    around: Sequence[tuple[int, int]] = (),
) -> CellsAtForeignShapes:
    """Those of `cells` that `job` does not open: the ones at a shape of a foreign instance.

    `around` names a cell at each of the two ports, so that the shapes are
    looked for around a port and not along the whole net.

    A cell the kernel holds static because of a shape of an instance that
    is neither end of the net, or of a shape the top cell draws: under
    the shape, or in the cells the obstacle map blocks around it. Which
    cells those are is the map's answer, in whatever mode and with
    whatever clearances it was built (`ShapeOwners`); the verifier draws
    the same line between own and foreign when it measures the distance of
    a route to foreign shapes.

    The net's own two instances are treated otherwise. The cells blocked
    around their shapes stay open: the ports of one component lie closer
    together than any clearance. And a cell under one of their shapes is
    closed only when it lies under a foreign shape too, not for the cells
    blocked around one: the piece of a route from its port to the cell in
    front of it lies in such a cell, and where the component stands is not
    the route's to choose (`elite_odl6`: a marker of the chip corner two
    cells from the cell of a pin's port, 4 um from its centre line at a
    clearance of 3 um).

    A net that ends at an element of a pre-placed crossing grid (a tile or
    a pre-wired link) stays out of the other elements of the grids, and
    not out of the cells blocked around them: the tile router places the
    elements at its own pitch, a link abuts the tile it wires, and the
    port of a tile lies within any clearance of its neighbours
    (`multiportmmi_8x8` with tiles at 3 um: ten ports of tiles, each two
    cells from the link at the next port of its tile).
    """
    own = {job.inst1, job.inst2}
    return state.obstacles.shape_owners.cells_at_foreign_shapes(
        cells,
        own,
        around=around,
        body_only=is_grid_element if any(is_grid_element(name) for name in own) else None,
    )


def fanout_stub_cells_left_open(
    state: SessionState, job: RouteJob, port_spec: str
) -> set[tuple[int, int]]:
    """The cells around the fan-out stub of `port_spec` that its net `job` may open.

    The static cells of the stub without those at a shape of a foreign
    instance: the endpoint correction opens them on top of what
    `states_and_openings` gives, and takes the same filter.
    """
    cells = state.fanout.stub_static_cells_by_spec.get(port_spec)
    if not cells:
        return set()
    return set(cells).difference(_cells_at_foreign_shapes(state, job, cells))


@dataclass(frozen=True)
class BlockedPort:
    """A port whose net cannot start or end: a cell of its way lies at a foreign shape."""

    net_name: str
    port_spec: str
    #: the instance the shape belongs to; None for a shape the top cell draws
    owner: str | None
    cell: tuple[int, int]
    center_um: tuple[float, float]
    #: what of the net lies in the cell: "its route starts", "its route ends"
    #: or "its fan-out stub passes"
    what: str
    #: how the cell lies to the shape (`shape_owners.UNDER_A_SHAPE`, ...)
    where: str

    def sentence(self) -> str:
        """The port, the shape's owner and the cell, as one sentence of the error."""
        whose = "a shape the top cell draws" if self.owner is None else f"instance {self.owner}"
        where = {
            UNDER_A_SHAPE: "lies under a shape of it",
            IN_THE_BOX_OF_A_SHAPE: "lies in the bounding box of a shape of it",
            AROUND_A_SHAPE: "is one of the cells the obstacle map blocks around a shape of it",
        }[self.where]
        return (
            f"No route for {self.net_name}: port {self.port_spec} blocked by {whose}. "
            f"The cell {self.what} in, {self.cell} around "
            f"({self.center_um[0]:g}, {self.center_um[1]:g}) um, {where}."
        )


class BlockedPortError(NoRouteError):
    """Nets end before the search: each has a port blocked by a foreign shape.

    `ports` lists every blocked port the error speaks of, one sentence
    each in the message.
    """

    def __init__(self, ports: Sequence[BlockedPort], clearances: str) -> None:
        self.ports = tuple(ports)
        self.clearances = clearances
        nets = len({port.net_name for port in self.ports})
        searched = "Nothing was searched." if nets == 1 else f"None of {nets} nets was searched."
        around = any(port.where == AROUND_A_SHAPE for port in self.ports)
        super().__init__(
            " ".join(
                [
                    *(port.sentence() for port in self.ports),
                    *([clearances] if around else []),
                    searched,
                ]
            )
        )


def _clearances_of_the_map(state: SessionState) -> str:
    """The clearances the obstacle map was built with, as a sentence of the error."""
    config = state.obstacles.resolved_obstacle_config
    grid_size_um = float(state.obstacles.grid.grid_size_um)
    text = (
        f"The map keeps {float(config.clearance_um):g} um to a shape"
        if config is not None
        else "The map keeps its clearance to a shape"
    )
    if config is not None and heater_clearance_applies(config):
        text += f" and {float(config.heater_clearance_um or 0.0):g} um beside a heater"
    return f"{text}, in cells of {grid_size_um:g} um."


def _blocked_ports(
    state: SessionState,
    job: RouteJob,
    grid_states: tuple[Any, Any],
    anchors: tuple[Any | None, Any | None],
    at_foreign_shapes: CellsAtForeignShapes,
) -> list[BlockedPort]:
    """The ends of `job` whose route cannot start or end, at most one finding per end.

    The kernel opens the cells of the two states of a search by itself
    (`anchor_open_cells` in `crates/router-core/src/search/mod.rs`), so a
    net with such a state must not reach it: its route would go through
    the foreign shape, or closer to it than the map allows. The stub of a
    fan-out anchor is laid as it stands, from the port to the anchor; a
    cell of it at a foreign shape blocks the port in the same way.
    """
    ends = (
        (f"{job.inst1},{job.port1}", "its route starts"),
        (f"{job.inst2},{job.port2}", "its route ends"),
    )
    blocked: list[BlockedPort] = []
    for (port_spec, what), grid_state, anchor in zip(ends, grid_states, anchors, strict=True):
        candidates = [((int(grid_state.x), int(grid_state.y)), what)]
        if anchor is not None:
            candidates.extend(
                ((int(cell[0]), int(cell[1])), "its fan-out stub passes")
                for cell in anchor.stub_center_cells
            )
        for cell, what_lies_there in candidates:
            if cell not in at_foreign_shapes:
                continue
            center_um = grid_cell_center(cell[0], cell[1], state.obstacles.grid)
            blocked.append(
                BlockedPort(
                    net_name=str(job.net_name),
                    port_spec=port_spec,
                    owner=at_foreign_shapes.owner_by_cell[cell],
                    cell=cell,
                    center_um=(float(center_um[0]), float(center_um[1])),
                    what=what_lies_there,
                    where=at_foreign_shapes.where_by_cell[cell],
                )
            )
            break
    return blocked


def states_and_openings(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
) -> StateOpenings:
    """Compute the two grid states of a job and the cells opened for its endpoints.

    A state comes from the port's fan-out anchor if it has one (the heading reversed
    for the target), otherwise from the port, shifted by its lane offset; two states
    without anchors may then be snapped onto a common line.

    Returns:
        The source state, the target state, the opened candidate cells (the access
        candidate cells of both ports plus the endpoint-bump cells), the opened cells
        (the access cells of both ports) and the opened cells as a sorted list. Both
        cell sets also hold the cells of the two states and of the states
        before a snap, and exclude the fan-out stub cells of other ports. The
        cells at a shape of a foreign instance (`_cells_at_foreign_shapes`)
        are taken out of both last, so a cell of a state before a snap that
        lies at one is not in them.

    Raises:
        BlockedPortError: the cell of one of the two states, or a cell of
            the fan-out stub of one of the two ports, lies at a foreign shape.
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
    source_anchor_cell = (int(source_state.x), int(source_state.y))
    target_anchor_cell = (int(target_state.x), int(target_state.y))
    opened_candidate_cells = set(
        _opened_cells_for_spec(state, state.ports.access_candidate_cells_by_spec, port1_spec)
    )
    opened_candidate_cells.update(
        _opened_cells_for_spec(state, state.ports.access_candidate_cells_by_spec, port2_spec)
    )
    opened_candidate_cells.update(original_anchor_cells)
    opened_candidate_cells.update({source_anchor_cell, target_anchor_cell})

    opened_cells_set = set(
        _opened_cells_for_spec(state, state.ports.access_cells_by_spec, port1_spec)
    )
    opened_cells_set.update(
        _opened_cells_for_spec(state, state.ports.access_cells_by_spec, port2_spec)
    )
    opened_cells_set.update(original_anchor_cells)
    opened_cells_set.update({source_anchor_cell, target_anchor_cell})
    if state.fanout.stub_static_cells:
        current_fanout_stub_open_cells: set[tuple[int, int]] = set()
        current_fanout_stub_open_cells.update(
            state.fanout.stub_static_cells_by_spec.get(port1_spec, set())
        )
        current_fanout_stub_open_cells.update(
            state.fanout.stub_static_cells_by_spec.get(port2_spec, set())
        )
        allowed_fanout_stub_open_cells = (
            current_fanout_stub_open_cells
            | original_anchor_cells
            | {source_anchor_cell, target_anchor_cell}
        )
        foreign_fanout_stub_static_cells = (
            state.fanout.stub_static_cells - allowed_fanout_stub_open_cells
        )
        opened_candidate_cells.difference_update(foreign_fanout_stub_static_cells)
        opened_cells_set.difference_update(foreign_fanout_stub_static_cells)
    source_endpoint_bump_open_cells = _endpoint_bump_candidate_open_cells_for_state(
        state, source_state
    )
    target_endpoint_bump_open_cells = _endpoint_bump_candidate_open_cells_for_state(
        state, target_state
    )
    opened_candidate_cells.update(source_endpoint_bump_open_cells)
    opened_candidate_cells.update(target_endpoint_bump_open_cells)
    # the cells of the two states and of the fan-out stubs are asked about by name:
    # the kernel opens the first and lays the second whether they are listed or not
    anchors = (source_fanout_anchor, target_fanout_anchor)
    named_cells = {source_anchor_cell, target_anchor_cell}
    for anchor in anchors:
        if anchor is not None:
            named_cells.update((int(cell[0]), int(cell[1])) for cell in anchor.stub_center_cells)
    at_foreign_shapes = _cells_at_foreign_shapes(
        state,
        job,
        opened_candidate_cells | opened_cells_set | named_cells,
        around=(source_anchor_cell, target_anchor_cell),
    )
    blocked_ports = _blocked_ports(
        state, job, (source_state, target_state), anchors, at_foreign_shapes
    )
    if blocked_ports:
        raise BlockedPortError(blocked_ports, _clearances_of_the_map(state))
    opened_candidate_cells.difference_update(at_foreign_shapes)
    opened_cells_set.difference_update(at_foreign_shapes)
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
    for job in route_jobs:
        try:
            state_openings_by_id[int(job.net_id)] = states_and_openings(settings, state, job)
        except BlockedPortError as blocked:
            blocked_ports.extend(blocked.ports)
    if blocked_ports:
        # every blocked port of the circuit in one error, not the first net's alone
        raise BlockedPortError(blocked_ports, _clearances_of_the_map(state))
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

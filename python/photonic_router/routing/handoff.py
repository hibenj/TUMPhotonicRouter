"""Phase 5: the final route jobs and the static handoff to the kernel."""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, replace
from typing import Any

from gdsfactory.typings import Port

from photonic_router.config import ALL_NETS
from photonic_router.records.route_order import (
    PLAN_ORDER_PREFIX,
    depth_by_node_from_jobs,
    order_route_jobs,
)
from photonic_router.records.route_types import RipupRerouteConfig, RouteJob
from photonic_router.routing import timing
from photonic_router.routing.blocked_ports import BlockedPort, BlockedPortError, blocked_ports
from photonic_router.routing.products import (
    FinalJobs,
    JudgedAtAPort,
    RunPlan,
    StateOpenings,
    StaticHandoffCells,
    owner_of_lateral_position,
)
from photonic_router.routing.route_jobs import angle_to_step, cell_in_grid, port_to_grid_state
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.state import SearchLog, SessionState
from photonic_router.static_obstacle_builder import grid_cell_center

_LOGGER = logging.getLogger(__name__)

#: the ports that end in a cell before any snap (`end_cells_of`)
EndCells = Mapping[tuple[int, int], frozenset[str]]


@dataclass(frozen=True)
class EndsOfANet:
    """What a snap of one net has to know about ports: its own two, and where all end."""

    #: the port the net starts at; None when no port is named (a port then has no
    #: share of a dense group to stay in)
    source_spec: str | None = None
    #: the port the net ends at
    target_spec: str | None = None
    #: the ports that end in a cell, of every net of the run; None when no other net is known
    end_cells: EndCells | None = None


def _snap_nearly_collinear_states(
    state: SessionState,
    source_state: Any,
    target_state: Any,
    source_port: Port,
    target_port: Port,
    ends: EndsOfANet | None = None,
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

    A snapped state also neither lands on nor passes the cell in which a
    port of another net ends (`ends.end_cells`): two nets cannot hold one cell,
    and an end moved past its neighbour's has changed places with it, so
    one of the two nets is left without a route (issue 243, 2027-01-02: a
    coupler up to two rows below the upper input of an MMI that it feeds;
    the two inputs are 1.25 um apart and have a row each). The other end
    is tried then, as above.
    """

    ends = ends or EndsOfANet()
    source_spec, target_spec = ends.source_spec, ends.target_spec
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
    if _state_inside_dense_port_opening(
        state, target_spec, snapped_target
    ) and not _passes_the_end_of_another_net(ends, target_cell, snapped_target):
        return source_state, snapped_target, original_cells
    snapped_source = moved_onto_the_line_of(target_cell, source_cell, int(source_state.angle))
    if _state_inside_dense_port_opening(
        state, source_spec, snapped_source
    ) and not _passes_the_end_of_another_net(ends, source_cell, snapped_source):
        return snapped_source, target_state, original_cells
    return unchanged


def _passes_the_end_of_another_net(
    ends: EndsOfANet, from_cell: tuple[int, int], grid_state: Any
) -> bool:
    """Whether a state moved from `from_cell` to `grid_state` lands on, or passes, a cell
    in which a port that is neither end of this net ends.

    The cells are those the ports have before any snap (`end_cells_of`);
    where another net's end is itself moved to is not read. Passing counts
    as landing does: an end moved to the far side of its neighbour's end
    has changed places with it, and the two nets would have to cross in
    front of the ports.

    Raises:
        ValueError: the move is not along one axis.
    """
    if not ends.end_cells:
        return False
    to_cell = (int(grid_state.x), int(grid_state.y))
    if from_cell[0] != to_cell[0] and from_cell[1] != to_cell[1]:
        raise ValueError(f"a snap moves an end along one axis, not from {from_cell} to {to_cell}")
    step = (
        (to_cell[0] > from_cell[0]) - (to_cell[0] < from_cell[0]),
        (to_cell[1] > from_cell[1]) - (to_cell[1] < from_cell[1]),
    )
    own_ports = {ends.source_spec, ends.target_spec}
    cell = from_cell
    while cell != to_cell:
        cell = (cell[0] + step[0], cell[1] + step[1])
        if ends.end_cells.get(cell, frozenset()) - own_ports:
            return True
    return False


def end_cells_of(state: SessionState, jobs: Iterable[RouteJob]) -> EndCells:
    """The cell each end of `jobs` has before any snap, with the ports that end in it.

    It is the cell of `_endpoint_grid_state`: the fan-out anchor, or the
    port's own cell moved by its lane offset. A snap of one net reads it
    so that it neither takes nor passes the cell of another net's end.
    """
    cells: dict[tuple[int, int], set[str]] = {}
    for job in jobs:
        for port, port_spec, as_target in (
            (job.source_port, f"{job.inst1},{job.port1}", False),
            (job.target_port, f"{job.inst2},{job.port2}", True),
        ):
            grid_state, _anchor = _endpoint_grid_state(state, port, port_spec, as_target=as_target)
            cells.setdefault((int(grid_state.x), int(grid_state.y)), set()).add(port_spec)
    return {cell: frozenset(ports) for cell, ports in cells.items()}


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
    ends: EndsOfANet | None = None,
) -> tuple[Any, Any, set[tuple[int, int]]]:
    """Snap one-cell-short S-bend offsets to the nearest realizable target.

    With cardinal same-heading ports, two opposing 90-degree bend primitives
    impose a minimum perpendicular displacement of 2R. Physical port centers
    often land half a grid cell off that value. Without this snap, exact-cell
    routing can only satisfy the one-cell deficit by introducing a loop.
    The target is not moved onto or past the cell in which a port of
    another net ends (`ends.end_cells`, as in `_snap_nearly_collinear_states`).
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
    if _passes_the_end_of_another_net(ends or EndsOfANet(), target_cell, snapped_target):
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
    if settings.net_order.startswith(PLAN_ORDER_PREFIX):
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


def states_and_openings(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    end_cells: EndCells | None = None,
) -> StateOpenings:
    """Compute the two grid states of a job and the cells opened for its endpoints.

    A state comes from the port's fan-out anchor if it has one (the heading reversed
    for the target), otherwise from the port, shifted by its lane offset; two states
    without anchors may then be snapped onto a common line. `end_cells`
    (`end_cells_of` over every job of the run) keeps such a snap off the
    cell in which another net ends; without it no other net is known.

    Returns:
        The source state, the target state, the opened candidate cells (the access
        candidate cells of both ports plus the endpoint-bump cells), the opened cells
        (the access cells of both ports) and the opened cells as a sorted list. Both
        cell sets also contain the anchor cells,
        and exclude the fan-out stub cells of other ports.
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
        ends = EndsOfANet(port1_spec, port2_spec, end_cells)
        source_state, target_state, original_anchor_cells = _snap_nearly_collinear_states(
            state, source_state, target_state, job.source_port, job.target_port, ends
        )
        source_state, target_state, snapped_anchor_cells = _snap_same_heading_minimum_bend_offset(
            settings, state, source_state, target_state, ends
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
    if blocked_static_rects:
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
    settings: SessionSettings,
    state: SessionState,
    route_jobs: list[RouteJob],
    all_jobs: list[RouteJob],
) -> tuple[
    dict[int, StateOpenings],
    dict[int, list[tuple[int, int]]],
    dict[int, tuple[JudgedAtAPort, JudgedAtAPort]],
]:
    """Step 5: per net the endpoint states with their opened cells, and the exempt cells.

    With the states of a net known, its two ports are asked whether a
    route can start there at all (`blocked_ports`); the third value is
    what was asked per net and end. The cells a net opens do not depend
    on the answer. `all_jobs` are the jobs of the circuit, also those a
    debug run leaves out: a state is kept off the end of every other net.

    Raises:
        RuntimeError: the loaded kernel lacks the clearance-exempt batch call.
        BlockedPortError: every route of a net lies on a foreign shape at
            one of its ports; the error names every such port of the run.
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
    judged_by_id: dict[int, tuple[JudgedAtAPort, JudgedAtAPort]] = {}
    blocked: list[BlockedPort] = []
    end_cells = end_cells_of(state, all_jobs)
    for job in route_jobs:
        openings = states_and_openings(settings, state, job, end_cells)
        state_openings_by_id[int(job.net_id)] = openings
        blocked_of_job, judged_by_id[int(job.net_id)] = blocked_ports(
            settings, state, job, (openings.source_state, openings.target_state)
        )
        blocked.extend(blocked_of_job)
    if blocked:
        raise BlockedPortError(blocked)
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

    return state_openings_by_id, clearance_exempt_cells_by_id, judged_by_id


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

    state_openings_by_id, clearance_exempt_cells_by_id, judged_by_id = _precompute_openings(
        settings, state, route_jobs, full_route_jobs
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
        judged_at_the_ports_by_id=judged_by_id,
    )
    return FinalJobs(route_jobs, t_astar_start)

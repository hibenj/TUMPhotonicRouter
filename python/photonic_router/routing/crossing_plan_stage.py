"""Phase 4: the crossing plan and the port footprints."""

from __future__ import annotations

import logging
import math
from typing import Any, NamedTuple

from gdsfactory.typings import Port

from photonic_router.crossings.crossing_components import bbox_bounds_um
from photonic_router.crossings.crossing_plan_record import (
    CrossingPlanRequest,
    build_crossing_plan_info,
)
from photonic_router.records.crossing_plan_info import CrossingPlanInfo
from photonic_router.records.obstacle_config import port_type_name
from photonic_router.records.route_records import center_of_port_um
from photonic_router.records.route_types import RouteJob
from photonic_router.routing import timing
from photonic_router.routing.products import (
    PlannedJobs,
    PortFootprints,
    owner_of_lateral_position,
)
from photonic_router.routing.route_jobs import (
    angle_to_step,
    cell_in_grid,
    dense_fanout_min_ports,
    fanout_stub_bend_steps,
    is_dense_source_fanout_instance,
    orientation_to_angle,
    port_access_rule_for,
    port_to_grid_state,
    state_cell_center_um,
)
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.state import SessionState
from photonic_router.static_obstacle_builder import grid_cell_center, physical_to_grid

_LOGGER = logging.getLogger(__name__)


def _cell_in_raw_static(state: SessionState, cell: tuple[int, int]) -> bool:
    if cell in state.kernel.static.raw_static_cells:
        return True
    x, y = cell
    return any(
        rect_min_x <= x <= rect_max_x
        for rect_min_x, rect_max_x in state.kernel.raw_static_rect_ranges_by_y.get(y, ())
    )


def cells_in_raw_static_geometry(
    state: SessionState,
    cells: set[tuple[int, int]],
) -> set[tuple[int, int]]:
    """Return those of ``cells`` that lie in the raw static obstacle geometry of the kernel state.

    A cell counts if it is one of the raw static cells or lies inside one of the raw
    static rectangles.
    """
    return {cell for cell in cells if _cell_in_raw_static(state, cell)}


def _resolve_port_footprint_cells(
    settings: SessionSettings,
    state: SessionState,
    *,
    instance_name: str,
    port_name: str,
    port: Port,
) -> tuple[int, int]:
    """Return (length_cells, half_width_cells) sizing this port's access/keepout region."""
    rule = port_access_rule_for(
        settings,
        instance_name=instance_name,
        port_name=port_name,
        port=port,
    )
    if rule is not None:
        grid_size = float(state.obstacles.grid.grid_size_um)
        length_cells = max(
            1,
            math.ceil(max(0.0, float(rule.access_length_um)) / grid_size),
        )
        half_width_cells = max(
            0,
            math.ceil((max(0.0, float(rule.access_width_um)) / 2.0) / grid_size),
        )
        return length_cells, half_width_cells

    if is_dense_source_fanout_instance(settings, state, instance_name):
        return int(state.kernel.lanes.stub_port_lane_length_cells), int(
            state.kernel.lanes.stub_port_lane_half_width_cells
        )
    # A dense TARGET port with a real, pre-committed static stub
    # (`_build_static_fanout_target_anchors`) is in exactly the same
    # position as a dense source port with one: the stub's own committed
    # waveguide already protects the approach, so the generic port-lane
    # reservation below would only be redundant. Reuse the same
    # stub-scoped knobs (the settings `fanout.stub_port_lane_*`) rather
    # than introducing separate target-only ones.
    if f"{instance_name},{port_name}" in state.fanout.anchor_by_port_spec:
        return int(state.kernel.lanes.stub_port_lane_length_cells), int(
            state.kernel.lanes.stub_port_lane_half_width_cells
        )
    return int(state.kernel.lanes.port_lane_length_cells), int(
        state.kernel.lanes.port_lane_half_width_cells
    )


def _instance_ref_by_name(state: SessionState, instance_name: str) -> Any | None:
    try:
        instances = state.routed_layout.insts
    except (AttributeError, TypeError):
        return None
    for instance in instances:
        if getattr(instance, "name", None) == instance_name:
            return instance
    return None


def _static_columns_in_row(state: SessionState, cell_y: int, min_x: int, max_x: int) -> set[int]:
    """Columns ``min_x..max_x`` of row ``cell_y`` that hold static geometry.

    The explicit static cells of the row and the columns its heater opening
    rectangles cover.
    """

    xs: set[int] = set()
    xs.update(
        cell_x
        for cell_x in state.kernel.raw_static_cells_by_y.get(cell_y, set())
        if min_x <= int(cell_x) <= max_x
    )
    for rect_min_x, rect_max_x in state.kernel.heater_opening_rect_ranges_by_y.get(cell_y, ()):
        start_x = max(min_x, int(rect_min_x))
        end_x = min(max_x, int(rect_max_x))
        if start_x <= end_x:
            xs.update(range(start_x, end_x + 1))
    return xs


def _clamped_cell_window(
    state: SessionState,
    low_um: tuple[float, float],
    high_um: tuple[float, float],
    margin_cells: int,
) -> tuple[int, int, int, int]:
    """``(min_x, max_x, min_y, max_y)`` of the cells from `low_um` to `high_um`, widened
    by `margin_cells` and clamped to the grid; empty when a minimum exceeds its maximum."""
    min_cell = physical_to_grid(low_um[0], low_um[1], state.obstacles.grid)
    max_cell = physical_to_grid(high_um[0], high_um[1], state.obstacles.grid)
    return (
        max(0, min_cell[0] - margin_cells),
        min(state.kernel.frame.grid_width - 1, max_cell[0] + margin_cells),
        max(0, min_cell[1] - margin_cells),
        min(state.kernel.frame.grid_height - 1, max_cell[1] + margin_cells),
    )


def _opening_margin_cells(state: SessionState, grid_size: float) -> int:
    """How far around the instance the opening reaches: the larger clearance, plus a cell."""
    heater_clearance_um = getattr(
        state.obstacles.resolved_obstacle_config, "heater_clearance_um", None
    )
    opening_margin_um = max(
        float(state.kernel.radii.route_clearance_um),
        0.0 if heater_clearance_um is None else float(heater_clearance_um),
    )
    return math.ceil(opening_margin_um / grid_size) + 1


def _in_box(point_um: tuple[float, float], box: tuple[float, float, float, float]) -> bool:
    """Whether the point lies in ``(left, right, bottom, top)``, edges included."""
    return box[0] <= point_um[0] <= box[1] and box[2] <= point_um[1] <= box[3]


def _windows_of_an_instance(
    state: SessionState, instance_name: str
) -> (
    tuple[tuple[float, float, float, float], tuple[int, int, int, int], tuple[int, int, int, int]]
    | None
):
    """The windows `_instance_static_geometry_open_cells` works in, or None without one.

    The box of the instance in um (left, bottom, right, top), the cells of
    it widened by half a cell (min_x, max_x, min_y, max_y), and the cells
    searched for static geometry: those widened by the margin of the
    opening, as x_min, y_min, x_max, y_max. Every cell the function
    returns lies in the last.
    """
    ref = _instance_ref_by_name(state, instance_name)
    if ref is None:
        return None
    bounds = bbox_bounds_um(ref)
    if bounds is None:
        return None
    left, bottom, right, top = bounds
    grid_size = float(state.obstacles.grid.grid_size_um)
    if grid_size <= 0.0:
        return None
    bbox_margin = 0.5 * grid_size
    low_um = (float(left) - bbox_margin, float(bottom) - bbox_margin)
    high_um = (float(right) + bbox_margin, float(top) + bbox_margin)
    min_x, max_x, min_y, max_y = _clamped_cell_window(state, low_um, high_um, 0)
    if min_x > max_x or min_y > max_y:
        return None
    opening_margin_cells = _opening_margin_cells(state, grid_size)
    search = (
        max(0, min_x - opening_margin_cells),
        max(0, min_y - opening_margin_cells),
        min(state.kernel.frame.grid_width - 1, max_x + opening_margin_cells),
        min(state.kernel.frame.grid_height - 1, max_y + opening_margin_cells),
    )
    return (left, bottom, right, top), (min_x, max_x, min_y, max_y), search


def _instance_static_geometry_open_cells(
    state: SessionState,
    *,
    instance_name: str,
    center_um: tuple[float, float],
    orientation: float | None,
    searched: dict[str, tuple[int, int, int, int]],
) -> set[tuple[int, int]]:
    """Static cells of the port's own instance to open on the port-facing side.

    `searched` takes, by the name of the instance, the box of cells the
    cells were looked for in: every returned cell lies in it.

    Only called for ports whose access rule declares
    ``opens_instance_static_geometry`` (today: heater optical ports, whose
    metal pad sits on the port-facing side and would otherwise block the
    access runway). The margin covers the clearance-expanded blocked
    rectangles as well, so the opening matches what the obstacle map
    actually blocks. Never call this on the strength of a rule merely
    existing: the pre-placed crossing grids register a zero-size runway
    rule, and opening their interior let a net hook through the grid
    (``benes_16x16`` grid mode, route 74, 2026-08-27).
    """
    if orientation is None:
        return set()
    windows = _windows_of_an_instance(state, instance_name)
    if windows is None:
        return set()
    (left, bottom, right, top), (min_x, max_x, min_y, max_y), search = windows
    search_min_x, search_min_y, search_max_x, search_max_y = search
    searched[instance_name] = search
    grid_size = float(state.obstacles.grid.grid_size_um)
    bbox_margin = 0.5 * grid_size
    opening_margin_cells = _opening_margin_cells(state, grid_size)

    angle_rad = math.radians(float(orientation))
    dir_x = math.cos(angle_rad)
    dir_y = math.sin(angle_rad)
    if not math.isfinite(dir_x) or not math.isfinite(dir_y):
        return set()

    opening_margin_distance = float(opening_margin_cells) * grid_size + bbox_margin
    opening_left = float(left) - opening_margin_distance
    opening_right = float(right) + opening_margin_distance
    opening_bottom = float(bottom) - opening_margin_distance
    opening_top = float(top) + opening_margin_distance

    opening = (opening_left, opening_right, opening_bottom, opening_top)
    body = (left - bbox_margin, right + bbox_margin, bottom - bbox_margin, top + bbox_margin)
    candidate_cells: set[tuple[int, int]] = set()
    for cell_y in range(search_min_y, search_max_y + 1):
        for cell_x in _static_columns_in_row(state, cell_y, search_min_x, search_max_x):
            inside_instance_bbox = min_x <= int(cell_x) <= max_x and min_y <= int(cell_y) <= max_y
            cell_center = state_cell_center_um(state, int(cell_x), int(cell_y))
            outward_distance = (cell_center[0] - float(center_um[0])) * dir_x + (
                cell_center[1] - float(center_um[1])
            ) * dir_y
            if _in_box(cell_center, opening) or (
                (not inside_instance_bbox or _in_box(cell_center, body))
                and outward_distance >= -bbox_margin
            ):
                candidate_cells.add((int(cell_x), int(cell_y)))

    return candidate_cells


class _PortAccess(NamedTuple):
    """Step 2's tables, before they join the phase's record."""

    cells_by_spec: dict[str, set[tuple[int, int]]]
    candidate_cells_by_spec: dict[str, set[tuple[int, int]]]
    rule_by_spec: dict[str, str | None]
    runway_cells_by_spec: dict[str, set[tuple[int, int]]]
    candidate_box_by_spec: dict[str, tuple[int, int, int, int]]


def _cells_and_their_box(
    raw_cells: Any,
) -> tuple[set[tuple[int, int]], tuple[int, int, int, int] | None]:
    """The cells the kernel returned for one port as a set, and x_min, y_min, x_max, y_max of them."""
    # the binding returns a list of pairs of int, so the cells need no conversion
    cells: set[tuple[int, int]] = set(raw_cells)
    if not cells:
        return cells, None
    columns, rows = zip(*raw_cells, strict=True)
    return cells, (min(columns), min(rows), max(columns), max(rows))


def _boxes_with_the_cells_of_a_rule(
    state: SessionState,
    extra_open_cells_by_spec: dict[str, set[tuple[int, int]]],
    searched_by_instance: dict[str, tuple[int, int, int, int]],
    box_by_spec: dict[str, tuple[int, int, int, int]],
) -> dict[str, tuple[int, int, int, int]]:
    """Per port whose rule opens cells of its own: a box of the footprint and those cells.

    The cells of a rule lie in the box their instance was searched in
    (`_instance_static_geometry_open_cells`), so the box is the one of
    the footprint joined with that, without a pass over the cells.
    """
    boxes: dict[str, tuple[int, int, int, int]] = {}
    for port_spec, extra_open_cells in extra_open_cells_by_spec.items():
        if not extra_open_cells:
            continue
        box = searched_by_instance[state.endpoints.ports_by_spec[port_spec][0]]
        footprint = box_by_spec.get(port_spec, box)
        boxes[port_spec] = (
            min(box[0], footprint[0]),
            min(box[1], footprint[1]),
            max(box[2], footprint[2]),
            max(box[3], footprint[3]),
        )
    return boxes


def _footprints_of_the_kernel(
    state: SessionState,
    port_footprint_inputs: list[tuple[str, float, float, float | None, int, int]],
    raw_footprint_cells_by_spec: dict[str, set[tuple[int, int]]],
) -> dict[str, tuple[int, int, int, int]]:
    """Fill in the footprint cells of every port from the kernel; return the box of each."""
    box_by_spec: dict[str, tuple[int, int, int, int]] = {}
    for port_spec, raw_cells in state.kernel.router.build_port_footprint_cells(
        port_footprint_inputs
    ):
        cells, box = _cells_and_their_box(raw_cells)
        raw_footprint_cells_by_spec[str(port_spec)] = cells
        if box is not None:
            box_by_spec[str(port_spec)] = box
    return box_by_spec


def _endpoint_state_for_lane_assignment(state: SessionState, port: Port, *, as_target: bool) -> Any:
    return port_to_grid_state(
        state,
        port,
        as_target=as_target,
    )


def _build_crossing_plan(
    settings: SessionSettings,
    state: SessionState,
    route_jobs: list[RouteJob],
) -> CrossingPlanInfo:
    """Step 1: the crossing plan of the session, with the fan-out facts it records.

    Prints the crossing configuration when crossings are enabled.
    """
    t_crossing_context_start = timing.pipeline_timer_start(settings)
    plan = CrossingPlanInfo.from_dict(
        build_crossing_plan_info(
            rust_backend=state.rust_backend,
            router=state.kernel.router,
            schematic=settings.schematic,
            unrouted_layout=settings.unrouted_layout,
            placement_analysis=settings.placement_analysis,
            route_jobs=route_jobs,
            request=CrossingPlanRequest(
                enable_crossings=settings.enable_crossings,
                crossing_mode=settings.crossing_mode,
                crossing_loss=float(settings.crossing_loss),
                crossing_search_loss=float(settings.crossing_search_loss),
                crossing_half_size_cells=int(state.obstacles.resolved_crossing_half_size_cells),
                guidance_net_names=settings.crossing_guidance_net_names,
                plan_config=settings.config.crossing_plan,
            ),
        )
    )
    plan.crossing_mode = settings.crossing_mode
    if bool(settings.enable_crossings):
        # The exact configuration must be visible in stdout (harness step 0):
        # which of discover / the guided router ran, and with which prices.
        guidance = plan.guidance
        guidance_text = (
            f" planned_pairs={guidance['planned_pair_count']}"
            f" planned_loss={guidance['planned_crossing_loss']:.1f}"
            f" budget={'1/pair' if guidance['single_discounted_crossing_per_pair'] else 'unlimited'}"
            if isinstance(guidance, dict)
            else ""
        )
        _LOGGER.info(
            f"      - crossing search: mode={settings.crossing_mode}"
            f" search_loss={float(plan.crossing_search_loss):.1f}"
            f"{guidance_text}"
        )
    plan.bend_runout_cells_per_crossing = int(state.kernel.radii.bend_radius_cells)
    plan.fanout_stub_bend_degrees = 45 * int(fanout_stub_bend_steps(settings))
    plan.required_straight_margin_cells_per_crossing = int(
        state.obstacles.resolved_crossing_half_size_cells
    ) + int(state.kernel.radii.bend_radius_cells)
    plan.fanout_access_mode = settings.fanout_access_mode_normalized
    plan.fanout_anchor_port_count = len(state.fanout.anchor_by_port_spec)
    plan.fanout_anchor_net_ids = sorted(state.fanout.anchor_net_ids)
    plan.fanout_anchor_source_net_ids = sorted(state.fanout.anchor_source_net_ids)
    plan.fanout_anchor_target_net_ids = sorted(state.fanout.anchor_target_net_ids)
    plan.fanout_stub_center_cell_count = len(state.fanout.stub_center_cells)
    plan.fanout_stub_static_cell_count = len(state.fanout.stub_static_cells)
    plan.fanout_stub_centerlines_um = [
        {
            "port_spec": anchor.port_spec,
            "anchor_cell": [int(anchor.state_x), int(anchor.state_y)],
            "physical_angle": int(anchor.physical_angle) % 8,
            "centerline_um": [
                [float(point[0]), float(point[1])] for point in anchor.stub_centerline_um
            ],
        }
        for anchor in sorted(
            state.fanout.anchor_by_port_spec.values(),
            key=lambda item: item.port_spec,
        )
    ]
    plan.crossing_device = state.obstacles.crossing_device_info
    timing.record_pipeline_timing(settings, state, "crossing_context", t_crossing_context_start)
    return plan


def _build_port_access(
    settings: SessionSettings,
    state: SessionState,
    dense_port_runway_length_by_spec: dict[str, int],
) -> _PortAccess:
    """Step 2: one footprint per port, and what the port's own net may open of it.

    Raises:
        RuntimeError: the loaded kernel has no `build_port_footprint_cells`.
        ValueError: a port has no finite center coordinate.
    """
    if not hasattr(state.kernel.router, "build_port_footprint_cells"):
        extension_path = getattr(state.rust_backend, "__file__", "<unknown>")
        raise RuntimeError(
            "The loaded photonic_router._rust extension does not expose "
            "PyPhotonicRouter.build_port_footprint_cells. Rebuild it with "
            "`maturin develop --release`. "
            f"Loaded extension: {extension_path}"
        )

    port_rule_extra_open_cells_by_spec: dict[str, set[tuple[int, int]]] = {}
    searched_by_instance: dict[str, tuple[int, int, int, int]] = {}
    access_rule_by_spec: dict[str, str | None] = {}
    access_cells_by_spec: dict[str, set[tuple[int, int]]] = {}
    access_candidate_cells_by_spec: dict[str, set[tuple[int, int]]] = {}
    t_port_opening_prep_start = timing.pipeline_timer_start(settings)
    port_opening_inputs: list[
        tuple[str, float, float, float | None, str | None, float | None, float | None]
    ] = []
    for port_spec, (instance_name, port_name, port) in state.endpoints.ports_by_spec.items():
        fanout_anchor = state.fanout.anchor_by_port_spec.get(port_spec)
        center = fanout_anchor.center_um if fanout_anchor is not None else center_of_port_um(port)
        if center is None:
            raise ValueError(f"Port {port_spec!r} has no finite center coordinate")
        orientation_value = getattr(port, "orientation", None)
        orientation = None if orientation_value is None else float(orientation_value)
        port_type = port_type_name(port)
        rule = port_access_rule_for(
            settings,
            instance_name=instance_name,
            port_name=port_name,
            port=port,
        )
        access_length_um = None if rule is None else float(rule.access_length_um)
        access_width_um = None if rule is None else float(rule.access_width_um)
        access_rule_by_spec[port_spec] = None if rule is None else rule.component_name_pattern
        port_rule_extra_open_cells_by_spec[port_spec] = (
            _instance_static_geometry_open_cells(
                state,
                instance_name=instance_name,
                center_um=(float(center[0]), float(center[1])),
                orientation=orientation,
                searched=searched_by_instance,
            )
            if rule is not None and rule.opens_instance_static_geometry
            else set()
        )
        port_opening_inputs.append(
            (
                port_spec,
                float(center[0]),
                float(center[1]),
                orientation,
                port_type,
                access_length_um,
                access_width_um,
            )
        )
    timing.record_pipeline_timing(settings, state, "port_opening_prep", t_port_opening_prep_start)

    t_port_opening_batch_start = timing.pipeline_timer_start(settings)

    # One raw footprint per port, from the single unified sizing computation
    # (`_resolve_port_footprint_cells` plus the dense-runway length
    # override: an explicit custom access rule wins over a dense-runway
    # override).
    raw_footprint_cells_by_spec: dict[str, set[tuple[int, int]]] = {}
    port_footprint_inputs: list[tuple[str, float, float, float | None, int, int]] = []
    for item in port_opening_inputs:
        port_spec = str(item[0])
        raw_footprint_cells_by_spec[port_spec] = set()
        _spec, x_um, y_um, orientation, port_type, access_length_um, access_width_um = item
        instance_name, port_name, port = state.endpoints.ports_by_spec[port_spec]
        custom_access = access_length_um is not None or access_width_um is not None
        if not custom_access and port_type is not None and str(port_type) != "optical":
            continue
        length_cells, half_width_cells = _resolve_port_footprint_cells(
            settings,
            state,
            instance_name=instance_name,
            port_name=port_name,
            port=port,
        )
        custom_runway_length = dense_port_runway_length_by_spec.get(port_spec)
        if custom_runway_length is not None and not custom_access:
            length_cells = max(1, int(custom_runway_length))
        port_footprint_inputs.append(
            (
                port_spec,
                float(x_um),
                float(y_um),
                orientation,
                int(length_cells),
                int(half_width_cells),
            )
        )

    candidate_box_by_spec = _footprints_of_the_kernel(
        state, port_footprint_inputs, raw_footprint_cells_by_spec
    )
    # a rule's own cells may lie outside the footprint the kernel sized
    candidate_box_by_spec |= _boxes_with_the_cells_of_a_rule(
        state, port_rule_extra_open_cells_by_spec, searched_by_instance, candidate_box_by_spec
    )

    for port_spec, raw_footprint_cells in raw_footprint_cells_by_spec.items():
        access_cells_by_spec[port_spec] = raw_footprint_cells - cells_in_raw_static_geometry(
            state, raw_footprint_cells
        )
        access_candidate_cells_by_spec[port_spec] = set(raw_footprint_cells)
        extra_open_cells = port_rule_extra_open_cells_by_spec.get(port_spec, set())
        if extra_open_cells:
            access_cells_by_spec[port_spec].update(extra_open_cells)
            access_candidate_cells_by_spec[port_spec].update(extra_open_cells)
    runway_cells_by_spec = {
        port_spec: set(cells) for port_spec, cells in raw_footprint_cells_by_spec.items()
    }
    timing.record_pipeline_timing(settings, state, "port_opening_batch", t_port_opening_batch_start)

    return _PortAccess(
        access_cells_by_spec,
        access_candidate_cells_by_spec,
        access_rule_by_spec,
        runway_cells_by_spec,
        candidate_box_by_spec,
    )


def _lateral_positions_by_angle(
    state: SessionState, port_specs: set[str]
) -> dict[int, list[tuple[str, float]]]:
    """Group an instance's ports by heading, each with its position across that heading.

    A port with a static fan-out stub is taken at the stub's anchor.
    """
    groups: dict[int, list[tuple[str, float]]] = {}
    for port_spec in port_specs:
        _inst, _port_name, port = state.endpoints.ports_by_spec[port_spec]
        fanout_anchor = state.fanout.anchor_by_port_spec.get(port_spec)
        angle = (
            int(fanout_anchor.physical_angle) % 8
            if fanout_anchor is not None
            else orientation_to_angle(getattr(port, "orientation", None), flip=False)
        )
        step_x, step_y = angle_to_step(angle)
        lateral_x, lateral_y = -step_y, step_x
        center = fanout_anchor.center_um if fanout_anchor is not None else center_of_port_um(port)
        if center is None or (lateral_x == 0 and lateral_y == 0):
            continue
        lateral_position = float(center[0]) * lateral_x + float(center[1]) * lateral_y
        groups.setdefault(angle, []).append((port_spec, lateral_position))
    return groups


def _build_dense_lateral_owner_groups(
    settings: SessionSettings,
    state: SessionState,
    endpoint_port_specs_by_instance: dict[str, set[str]],
) -> dict[str, tuple[float, float, tuple[tuple[str, float], ...]]]:
    """Step 3: the ports of each dense group facing one way, by their lateral position.

    Returns the owner group per port spec: the lateral direction and every
    port of the group with its position along it. A cell in front of the
    group belongs to the port nearest to it (`handoff._filter_dense_port_opening`).
    """
    owner_groups: dict[
        str,
        tuple[float, float, tuple[tuple[str, float], ...]],
    ] = {}
    for _instance_name, port_specs in endpoint_port_specs_by_instance.items():
        if len(port_specs) < dense_fanout_min_ports(settings):
            continue
        groups = _lateral_positions_by_angle(state, port_specs)
        for angle, group in groups.items():
            if len(group) <= 1:
                continue
            step_x, step_y = angle_to_step(angle)
            lateral_x, lateral_y = -step_y, step_x
            owner_group = tuple(sorted(group, key=lambda item: item[1]))
            for owned_port_spec, _lateral_position in owner_group:
                owner_groups[owned_port_spec] = (
                    float(lateral_x),
                    float(lateral_y),
                    owner_group,
                )
    return owner_groups


def _endpoints_by_grid_state(
    state: SessionState, route_jobs: list[RouteJob]
) -> dict[tuple[int, int, int], list[tuple[str, bool, Port]]]:
    """The endpoints of all jobs by the grid state (x, y, heading) they map to."""
    endpoint_ports_by_key: dict[tuple[int, int, int], list[tuple[str, bool, Port]]] = {}
    for job in route_jobs:
        for port_spec, port, as_target in (
            (f"{job.inst1},{job.port1}", job.source_port, False),
            (f"{job.inst2},{job.port2}", job.target_port, True),
        ):
            grid_state = _endpoint_state_for_lane_assignment(state, port, as_target=as_target)
            key = (int(grid_state.x), int(grid_state.y), int(grid_state.angle) % 8)
            endpoint_ports_by_key.setdefault(key, []).append((port_spec, as_target, port))
    return endpoint_ports_by_key


def _cells_of_run(
    base: tuple[int, int], lateral: tuple[int, int], first_lane: int, count: int
) -> list[tuple[int, int]]:
    """The cells of `count` adjacent lanes across a heading, the lane 0 being `base`."""
    return [
        (base[0] + lateral[0] * lane, base[1] + lateral[1] * lane)
        for lane in range(first_lane, first_lane + count)
    ]


def _misfit_of_run(
    state: SessionState,
    cells: list[tuple[int, int]],
    positions: dict[tuple[str, bool], float],
    lateral: tuple[int, int],
    owner_groups: dict[str, tuple[float, float, tuple[tuple[str, float], ...]]],
) -> tuple[int, float]:
    """How many ports get a lane of another port; the farthest port from its lane's centre.

    `cells` are the lanes of the endpoints in `positions`, in their order.
    The distance is measured along `lateral`, like the positions: in um
    for the four straight headings, and by the same factor too large for
    every run of a diagonal one.
    """
    lanes_of_others = 0
    farthest = 0.0
    for (cell_x, cell_y), ((port_spec, _as_target), position) in zip(
        cells, positions.items(), strict=True
    ):
        center_x, center_y = grid_cell_center(cell_x, cell_y, state.obstacles.grid)
        owner_group = owner_groups.get(port_spec)
        if owner_group is not None:
            # a group measures across the way its ports look, which for a
            # target is the other way round than `lateral`
            across_x, across_y, owners = owner_group
            position_in_group = center_x * across_x + center_y * across_y
            if owner_of_lateral_position(owners, position_in_group) != port_spec:
                lanes_of_others += 1
        farthest = max(farthest, abs(center_x * lateral[0] + center_y * lateral[1] - position))
    return lanes_of_others, farthest


def _positions_across(
    endpoints: list[tuple[str, bool, Port]], lateral: tuple[int, int]
) -> dict[tuple[str, bool], float]:
    """One entry per endpoint with its port's position along `lateral`, in that order."""

    def _position(item: tuple[str, bool, Port]) -> float:
        center = center_of_port_um(item[2])
        if center is None:
            return 0.0
        return center[0] * lateral[0] + center[1] * lateral[1]

    positions: dict[tuple[str, bool], float] = {}
    for item in sorted(endpoints, key=_position):
        positions.setdefault((item[0], item[1]), _position(item))
    return positions


def _assign_lane_offsets(
    state: SessionState,
    route_jobs: list[RouteJob],
    owner_groups: dict[str, tuple[float, float, tuple[tuple[str, float], ...]]],
) -> dict[tuple[str, bool], tuple[int, int]]:
    """Step 4: spread the endpoints that would share one grid cell and heading.

    The endpoints get adjacent lanes in the order of their ports across
    the heading. Which lanes is chosen among the runs that contain the
    shared cell, stay in the grid and take the cell of no other endpoint
    with this heading: first the run in which the fewest ports get a lane
    that belongs to another port of their dense group (`owner_groups`;
    the hand-off lets a net open only the cells of its own port), then
    the one that leaves the farthest port nearest to the centre of its
    lane, then the one that begins in the shared cell. Without such a
    run (a third port in the cell beside, the edge of the grid) the lanes
    begin in the shared cell, as they did before this choice existed; two
    endpoints may then end in one cell, and the search reports the net
    that cannot be routed.

    The run may therefore begin before the shared cell. Begun in it
    always, the first port of a pair that lay at the far side of its
    cell got the lane of its neighbour, and its net could not open the
    cells in front of it (issue 172).
    """
    endpoint_ports_by_key = _endpoints_by_grid_state(state, route_jobs)
    lane_offsets: dict[tuple[str, bool], tuple[int, int]] = {}
    for (base_x, base_y, angle), endpoints in endpoint_ports_by_key.items():
        step_x, step_y = angle_to_step(angle)
        lateral = (-step_y, step_x)
        if lateral == (0, 0):
            continue
        positions = _positions_across(endpoints, lateral)
        if len(positions) <= 1:
            continue
        base = (base_x, base_y)
        runs = {
            first_lane: _cells_of_run(base, lateral, first_lane, len(positions))
            for first_lane in range(0, -len(positions), -1)
        }
        # a free run stays in the grid and off the cells of the other endpoints
        free_runs = [
            first_lane
            for first_lane, cells in runs.items()
            if all(
                cell_in_grid(state, x, y)
                and ((x, y) == base or (x, y, angle) not in endpoint_ports_by_key)
                for x, y in cells
            )
        ]
        # `min` keeps the first of equal runs: the one that begins in the shared cell.
        # Without a free run the lanes begin there, as they always did.
        first_lane = min(
            free_runs,
            key=lambda run: _misfit_of_run(state, runs[run], positions, lateral, owner_groups),
            default=0,
        )
        for endpoint_key, (cell_x, cell_y) in zip(positions, runs[first_lane], strict=True):
            if cell_in_grid(state, cell_x, cell_y):
                lane_offsets[endpoint_key] = (cell_x - base_x, cell_y - base_y)
    return lane_offsets


def build_crossing_plan_and_port_footprints(
    settings: SessionSettings,
    state: SessionState,
    route_jobs: list[RouteJob],
    endpoint_port_specs_by_instance: dict[str, set[str]],
    dense_port_runway_length_by_spec: dict[str, int],
) -> PlannedJobs:
    """Phase 4: plan the crossings and resolve the footprint of every port.

    Stores the crossing plan (`state.crossing_plan_info`, which later phases
    extend) and one `PortFootprints` (`state.ports`). Returns the jobs,
    unchanged.
    """
    state.crossing_plan_info = _build_crossing_plan(settings, state, route_jobs)
    access = _build_port_access(settings, state, dense_port_runway_length_by_spec)
    owner_groups = _build_dense_lateral_owner_groups(
        settings, state, endpoint_port_specs_by_instance
    )
    normal_runway_cells: set[tuple[int, int]] = set()
    for cells in access.runway_cells_by_spec.values():
        normal_runway_cells.update(cells)
    state.ports = PortFootprints(
        access_cells_by_spec=access.cells_by_spec,
        access_candidate_cells_by_spec=access.candidate_cells_by_spec,
        access_rule_by_spec=access.rule_by_spec,
        runway_cells_by_spec=access.runway_cells_by_spec,
        normal_runway_cells=normal_runway_cells,
        dense_lateral_owner_groups=owner_groups,
        state_lane_offsets=_assign_lane_offsets(state, route_jobs, owner_groups),
        access_box_by_spec=access.candidate_box_by_spec,
    )
    return PlannedJobs(route_jobs)

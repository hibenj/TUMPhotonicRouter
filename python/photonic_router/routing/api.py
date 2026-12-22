"""The module-level routing API: the full match-and-realize pipeline, the static
fan-out anchor query and the path-length-matching re-export wrappers."""

from __future__ import annotations

import logging
import time
from collections.abc import Callable
from contextlib import closing
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, cast

from gdsfactory.component import Component
from gdsfactory.schematic import Schematic

from photonic_router.circuit_error import CircuitError
from photonic_router.crossings.crossing_components import (
    place_realized_crossing_components,
)
from photonic_router.crossings.crossing_plan_record import (
    write_crossing_debug_artifacts,
)
from photonic_router.gds.gds_write_options import centerline_paths_on
from photonic_router.plm import meander_planning as _meander_impl
from photonic_router.plm.claim_rounds import (
    ClaimRounds,
    ReroutedNet,
    RerouteReport,
    match_with_room_claims,
)
from photonic_router.plm.grid_closing import close_groups_on_the_grid
from photonic_router.plm.matching_failure import (
    AcceptanceInfo,
    MatchingFailedError,
    failed_group_names,
    failed_matching_text,
    group_by_failed_edge,
    unmet_edge_count,
)
from photonic_router.plm.meander_planning import MeanderPlanningSpace
from photonic_router.plm.path_length_diagnostics import (
    analysis_to_info_dict,
    format_path_length_acceptance_failure,
    matching_group_diagnostics_to_info,
    output_matching_diagnostics_to_info,
    path_length_acceptance_summary,
)
from photonic_router.plm.path_length_requirements import (
    analyze_path_length_matching,
    build_requirement_delay_candidates,
    compute_group_lifted_requirements,
    compute_output_matching_requirements,
    delay_candidate_to_dict,
    merge_missing_length_requirements,
    minimum_four_bend_extra_length_um,
    requirement_to_dict,
)
from photonic_router.plm.room_claim import RoomClaim, room_claim_of
from photonic_router.records import fallbacks
from photonic_router.records.centerline_paths import shape_count_on_layer
from photonic_router.records.crossing_plan_info import CrossingPlanInfo
from photonic_router.records.file_grid import layout_database_unit_um
from photonic_router.records.obstacle_config import (
    resolve_obstacle_config,
    with_bbox_cell_materialization,
    with_obstacle_mode,
)
from photonic_router.records.polygon_realization import (
    RealizationGeometry,
    realize_routed_net_records,
)
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_records import build_port_alignment_diagnostics
from photonic_router.records.route_types import (
    MeanderInsertionConfig,
    MeanderInsertionReport,
    OpticalRouteClearancePolicy,
    RoutedNetRecord,
    RouteRustPipelineResult,
    RustRouteDebugArtifacts,
    as_float,
)
from photonic_router.routing import stage_observer
from photonic_router.routing.options import CircuitMetadata, MatchingOptions, SessionOptions
from photonic_router.routing.products import MatchedLengths, RealizedNets
from photonic_router.routing.route_jobs import build_route_jobs_and_fanout_clustering

# re-exported here as part of the module-level routing API
from photonic_router.routing.router_setup import (  # noqa: F401
    DENSE_OBSTACLE_CELL_CAP_MARGIN,
    configure_router_and_grid,
    dense_obstacle_cell_cap,
)
from photonic_router.routing.session import RouteNetsRustSession
from photonic_router.static_obstacle_builder import (
    build_static_obstacle_map,
    load_rust_backend,
)

_LOGGER = logging.getLogger(__name__)


def analyze_meander_insertion_for_requirements(
    *args: Any, **kwargs: Any
) -> tuple[list[RoutedNetRecord], MeanderInsertionReport]:
    """Plan the meanders with this module's backend loader; see the function in `plm`."""
    _meander_impl.load_rust_backend = load_rust_backend
    return _meander_impl.analyze_meander_insertion_for_requirements(*args, **kwargs)


def _meander_planning_space(
    unrouted_layout: Component,
    debug_artifacts: RustRouteDebugArtifacts,
    options: SessionOptions,
) -> tuple[MeanderPlanningSpace, OpticalRouteClearancePolicy]:
    """The grid and the static cells the meander boxes are checked against, and the clearances.

    Raises:
        RuntimeError: the session left no realization grid.
    """
    realization = options.realization
    if debug_artifacts.realization_grid_spec is None:
        raise RuntimeError("Missing realization grid spec from routing phase.")
    resolved_user_obstacle_config = resolve_obstacle_config(
        options.obstacle_config,
        route_layer=realization.route_layer,
        include_heater_obstacles=options.include_heater_obstacles,
    )
    meander_route_clearance_um = max(
        0.0,
        as_float(
            getattr(resolved_user_obstacle_config, "clearance_um", 0.0),
            0.0,
        ),
    )
    meander_clearance_policy = OpticalRouteClearancePolicy.from_dimensions(
        route_width_um=float(realization.route_width_um),
        grid_size_um=float(debug_artifacts.realization_grid_spec[2]),
        route_clearance_um=meander_route_clearance_um,
    )
    # Meander box legality should use real routed-layer geometry, not
    # conservative component bboxes. Keep static obstacles strict: source
    # and target access openings are valid for route entry/exit only, not
    # for placing meander boxes.
    meander_obstacle_config = with_obstacle_mode(
        resolved_user_obstacle_config,
        obstacle_mode="rasterized_polygons",
        clear_port_open_cells_from_static=False,
        populate_obstacle_map=False,
        materialize_cell_sets=False,
    )
    meander_obstacle_map = build_static_obstacle_map(
        unrouted_layout,
        config=meander_obstacle_config,
    )
    meander_static_blocked_cell_handle = getattr(
        meander_obstacle_map,
        "rust_blocked_cell_handle",
        None,
    )
    # The grid padding outside the routable box is static for a meander as
    # it is for a route (`handoff.py` hands the same rects to the router).
    keep_out_rects = [
        (int(rect[0]), int(rect[1]), int(rect[2]), int(rect[3]))
        for rect in meander_obstacle_map.chip_boundary_rects
    ]
    if meander_static_blocked_cell_handle is not None:
        if keep_out_rects:
            meander_static_blocked_cell_handle = (
                meander_static_blocked_cell_handle.merged_with_rects(
                    keep_out_rects,
                    int(meander_obstacle_map.grid.width),
                    int(meander_obstacle_map.grid.height),
                )
            )
        meander_static_blocked_cells = None
    else:
        meander_static_blocked_cells = set(meander_obstacle_map.blocked_cells) | {
            (x, y)
            for x_lo, y_lo, x_hi, y_hi in keep_out_rects
            for x in range(x_lo, x_hi + 1)
            for y in range(y_lo, y_hi + 1)
        }
    space = MeanderPlanningSpace(
        realization_grid_spec=debug_artifacts.realization_grid_spec,
        allow_45_degree_turns=debug_artifacts.realization_allow_45_degree_turns,
        bend_radius_cells=debug_artifacts.realization_bend_radius_cells,
        # The layout the routes are drawn into is a copy of this one
        # (`RouteNetsRustSession`), in the same database unit.
        dbu_um=layout_database_unit_um(unrouted_layout),
        static_blocked_cells=meander_static_blocked_cells,
        static_blocked_cell_handle=meander_static_blocked_cell_handle,
        route_occupancy_radius_cells=meander_clearance_policy.plm_registered_route_keepout_radius_cells,
        meander_box_clearance_radius_cells=meander_clearance_policy.plm_candidate_box_clearance_radius_cells,
    )
    return space, meander_clearance_policy


def _judge_matching(
    analysis: Any,
    meander_report: MeanderInsertionReport,
    *,
    requirements: Any,
    lifted_groups: Any,
    output_matching_info: Any,
    declared_unmatched: tuple[str, ...],
    analysis_info: Any,
) -> None:
    """Compare what the meanders reached with what was asked, and fail the run if it is not enough.

    The diagnostics per group and the acceptance go into `analysis_info`.
    A group that stays unequal is accepted when the benchmark declared it
    (decision 11); the run then says so and goes on.

    Raises:
        MatchingFailedError: a group the benchmark did not declare stays
            unmatched. Its text names the groups and, per requirement
            without a plan, what the room report measured
            (`matching_failure.failed_matching_text`); it carries
            `analysis_info`, the report, the number of nets that keep a
            residual in those groups and the claim the rule of
            `plm/room_claim.py` makes for it. No net is routed again
            here; `_match_with_room_claims` acts on the claim.
    """
    matching_group_diagnostics = matching_group_diagnostics_to_info(
        analysis,
        meander_report,
        adjusted_requirements=requirements,
        lifted_groups=lifted_groups,
    )
    output_matching_diagnostics = output_matching_diagnostics_to_info(
        output_matching_info,
        meander_report,
        analysis=analysis,
    )
    acceptance_summary = path_length_acceptance_summary(
        matching_group_diagnostics + output_matching_diagnostics
    )
    analysis_info["matching_group_diagnostics"] = matching_group_diagnostics
    analysis_info["output_matching_diagnostics"] = output_matching_diagnostics
    analysis_info["path_length_acceptance"] = acceptance_summary
    if not acceptance_summary["passed"]:
        declared = frozenset(declared_unmatched)
        undeclared = _undeclared_failed_groups(acceptance_summary, declared)
        analysis_info["path_length_declared_unmatched_groups"] = sorted(declared)
        if undeclared:
            acceptance = cast("AcceptanceInfo", acceptance_summary)
            undeclared_groups = frozenset(undeclared)
            raise MatchingFailedError(
                failed_matching_text(
                    format_path_length_acceptance_failure(acceptance_summary, reasons=False),
                    undeclared,
                    meander_report,
                    acceptance,
                ),
                analysis_info=analysis_info,
                meander_report=meander_report,
                room_claim=room_claim_of(
                    meander_report,
                    analysis,
                    group_by_failed_edge(acceptance, undeclared_groups),
                ),
                unmet_count=unmet_edge_count(acceptance, undeclared_groups),
            )
        # Decision 11 (2026-11-05): the benchmark declares the groups it
        # leaves unmatched on purpose; the run finishes and reports them
        # (SUMMARY plm_over_tolerance).
        failure = format_path_length_acceptance_failure(acceptance_summary)
        _LOGGER.info(f"      - WARNING: {failure} (declared unmatched groups)")


def _close_on_the_grid(
    analysis: Any,
    records: list[RoutedNetRecord],
    meander_report: MeanderInsertionReport,
    *,
    closing: tuple[float, str | None],
    analysis_info: Any,
    pipeline_timings_s: dict[str, float],
) -> tuple[list[RoutedNetRecord], MeanderInsertionReport]:
    """Close the planned groups on the grid of the file; the records and the report after it.

    `closing` is the database unit in um and the output scope (None
    without output matching). The walks and the moves go into
    `analysis_info` (``grid_closing``) and the run's log, the time into
    `pipeline_timings_s`.

    Raises:
        GridClosingError: a group cannot be closed (`close_groups_on_the_grid`).
    """
    dbu_um, output_scope = closing
    t_start = time.perf_counter()
    closed = close_groups_on_the_grid(
        analysis, records, meander_report, dbu_um=dbu_um, output_scope=output_scope
    )
    pipeline_timings_s["grid_closing"] = time.perf_counter() - t_start
    info = closed.to_info_dict()
    analysis_info["grid_closing"] = info
    _LOGGER.info(
        f"      - grid closing: walks={info['walks']} nets_moved={info['nets_moved']} "
        f"largest_tip_move_dbu={info['largest_tip_move_dbu']} "
        f"time_s={pipeline_timings_s['grid_closing']:.4f}"
    )
    return closed.records, closed.report


@dataclass(frozen=True)
class _Matching:
    """What path-length matching hands to the realization and to the run's result."""

    #: the records with the meanders planned on them
    records: list[RoutedNetRecord]
    #: the analysis, the requirements and the report in the form the GDS meta info takes
    analysis_info: Any
    requirements_info: Any
    meander_report: MeanderInsertionReport
    meander_report_info: Any
    matched: MatchedLengths


def _match_path_lengths(
    unrouted_layout: Component,
    schematic: Schematic,
    debug_artifacts: RustRouteDebugArtifacts,
    options: SessionOptions,
    *,
    matching: MatchingOptions,
    metadata: CircuitMetadata,
    pipeline_timings_s: dict[str, float],
) -> _Matching:
    """Analyse the path lengths of the routed nets, plan the meanders and judge the result.

    The steps: the arrival analysis and the missing lengths per net, lifted
    to what a meander can insert and merged with the output matching when
    that is asked for; the obstacle map the meander boxes are checked
    against; the meander planning; the acceptance, which fails the run for
    a group that stays unequal and was not declared so. Adds its timings to
    `pipeline_timings_s` and reports stage `matched`.

    Raises:
        RuntimeError: the session left no realization grid.
        MatchingFailedError: a group the benchmark did not declare stays
            unmatched (`_judge_matching`).
    """
    records_for_realization = debug_artifacts.routed_net_records
    t_analysis_start = time.perf_counter()
    analysis, requirements = analyze_path_length_matching(
        schematic,
        routed_net_records=records_for_realization,
        node_types=metadata.node_types,
        internal_delays_um=metadata.internal_delays_um,
        input_ports_by_component=metadata.input_ports_by_component,
    )
    pipeline_timings_s["path_length_analysis"] = time.perf_counter() - t_analysis_start
    analysis_info = analysis_to_info_dict(analysis)
    raw_requirements = list(requirements)
    min_insertable_extra_um = minimum_four_bend_extra_length_um(
        grid_size_um=float(debug_artifacts.realization_grid_spec[2])
        if debug_artifacts.realization_grid_spec is not None
        else 0.0,
        bend_radius_cells=debug_artifacts.realization_bend_radius_cells,
    )
    requirements, lifted_groups = compute_group_lifted_requirements(
        analysis,
        minimum_insertable_extra_um=min_insertable_extra_um,
    )
    lifted_requirements = list(requirements)
    output_requirements: list[Any] = []
    output_matching_info = {
        "enabled": bool(matching.path_length_match_outputs),
        "target_output_arrival_um": 0.0,
        "output_count": 0,
        "requirements": [],
        "outputs": [],
    }
    if matching.path_length_match_outputs:
        output_requirements, output_matching_info = compute_output_matching_requirements(
            analysis,
            existing_requirements=lifted_requirements,
            scope=matching.path_length_output_scope,
        )
        requirements = merge_missing_length_requirements(
            lifted_requirements,
            output_requirements,
        )
    requirement_delay_candidates = build_requirement_delay_candidates(
        analysis,
        requirements,
    )
    analysis_info["raw_requirements"] = [requirement_to_dict(req) for req in raw_requirements]
    analysis_info["lifted_requirements"] = [requirement_to_dict(req) for req in lifted_requirements]
    analysis_info["output_matching"] = output_matching_info
    analysis_info["output_requirements"] = [requirement_to_dict(req) for req in output_requirements]
    analysis_info["requirements"] = [requirement_to_dict(req) for req in requirements]
    analysis_info["requirement_delay_candidates"] = [
        {
            "edge": requirement_to_dict(req)["edge"],
            "candidates": [
                delay_candidate_to_dict(candidate)
                for candidate in requirement_delay_candidates.get(req.edge_key, [])
            ],
        }
        for req in requirements
    ]
    analysis_info["matching_groups"] = lifted_groups
    analysis_info["minimum_insertable_extra_length_um"] = float(min_insertable_extra_um)
    requirements_info = [requirement_to_dict(req) for req in requirements]
    t_meander_obstacle_start = time.perf_counter()
    space, meander_clearance_policy = _meander_planning_space(
        unrouted_layout, debug_artifacts, options
    )
    analysis_info["clearance_policy"] = meander_clearance_policy.to_debug_dict()
    pipeline_timings_s["meander_obstacle_map"] = time.perf_counter() - t_meander_obstacle_start

    meander_config = MeanderInsertionConfig(
        max_meander_height_um=float(matching.path_length_meander_height_um),
    )
    analysis_info["meander_config"] = {
        "min_candidate_straight_length_um": float(meander_config.min_candidate_straight_length_um),
        "max_meander_height_um": float(meander_config.max_meander_height_um),
        "auto_meander_endpoint_inset_um": (
            None
            if meander_config.auto_meander_endpoint_inset_um is None
            else float(meander_config.auto_meander_endpoint_inset_um)
        ),
        "endpoint_inset_policy": (
            "adaptive" if meander_config.auto_meander_endpoint_inset_um is None else "fixed"
        ),
    }

    t_meander_planning_start = time.perf_counter()
    records_for_realization, meander_report = analyze_meander_insertion_for_requirements(
        records_for_realization,
        requirements,
        config=meander_config,
        requirement_delay_candidates=requirement_delay_candidates,
        debug_meanders=matching.debug_meanders,
        space=space,
    )
    pipeline_timings_s["meander_planning"] = time.perf_counter() - t_meander_planning_start
    output_scope = matching.path_length_output_scope if matching.path_length_match_outputs else None
    records_for_realization, meander_report = _close_on_the_grid(
        analysis,
        records_for_realization,
        meander_report,
        closing=(space.dbu_um, output_scope),
        analysis_info=analysis_info,
        pipeline_timings_s=pipeline_timings_s,
    )
    meander_report_info = meander_report.to_info_dict()
    _judge_matching(
        analysis,
        meander_report,
        requirements=requirements,
        lifted_groups=lifted_groups,
        output_matching_info=output_matching_info,
        declared_unmatched=matching.path_length_declared_unmatched_groups,
        analysis_info=analysis_info,
    )
    matched = MatchedLengths(
        analysis=analysis,
        records=list(records_for_realization),
        meander_report=meander_report,
        declared_unmatched_groups=tuple(matching.path_length_declared_unmatched_groups),
        output_scope=output_scope,
    )
    stage_observer.notify("matched", None, matched)
    return _Matching(
        records=list(records_for_realization),
        analysis_info=analysis_info,
        requirements_info=requirements_info,
        meander_report=meander_report,
        meander_report_info=meander_report_info,
        matched=matched,
    )


def _realize(
    routed_layout: Component,
    records: list[RoutedNetRecord],
    debug_artifacts: RustRouteDebugArtifacts,
    options: SessionOptions,
) -> tuple[RustRouteDebugArtifacts, CrossingPlanInfo | None]:
    """Draw the records into the layout and place the crossing components.

    Returns the artifacts with the crossing plan as the realization left it,
    and that plan.

    Raises:
        RuntimeError: the session left no realization grid.
    """
    debug = options.debug
    realization = options.realization
    if debug_artifacts.realization_grid_spec is None:
        raise RuntimeError("Missing realization grid spec from routing phase.")

    crossing_plan_info = debug_artifacts.crossing_plan_info
    plan_info = (
        CrossingPlanInfo.from_dict(crossing_plan_info)
        if isinstance(crossing_plan_info, dict)
        else None
    )
    realize_routed_net_records(
        routed_layout,
        records,
        crossing_plan_info=plan_info.to_dict() if plan_info is not None else None,
        geometry=RealizationGeometry(
            route_width_um=realization.route_width_um,
            route_layer=realization.route_layer,
            realization_grid_spec=debug_artifacts.realization_grid_spec,
            centerline_paths=centerline_paths_on(realization.centerline_layer),
        ),
    )
    if plan_info is not None:
        place_realized_crossing_components(routed_layout, plan_info)
        write_crossing_debug_artifacts(
            debug_path=Path(debug.debug_dir) if debug.debug_dir is not None else None,
            debug_prefix=debug.debug_prefix,
            crossing_plan_info=plan_info,
        )
        # The phases above wrote into `plan_info`, not into the mapping the
        # artifacts still carry: hand the updated plan back to them.
        debug_artifacts = replace(
            debug_artifacts,
            crossing_plan_info=plan_info.to_dict(),
        )
    return debug_artifacts, plan_info


def _refuse_shapes_on_the_centerline_layer(
    unrouted_layout: Component, centerline_layer: tuple[int, int] | None
) -> None:
    """End the run when the circuit itself draws on the layer of the centre-line paths.

    The paths of the run would stand beside shapes of the circuit on one
    layer, and a reader of the file could not tell them apart. Without a
    layer (None) no path is written and the layout is not looked at.

    Raises:
        CircuitError: the layout holds a shape on ``centerline_layer``.
    """
    if centerline_layer is None:
        return
    count = shape_count_on_layer(unrouted_layout, centerline_layer)
    if count:
        layer, datatype = centerline_layer
        raise CircuitError(
            f"the circuit draws {count} shape(s) on layer {layer}/{datatype}, the layer the "
            "router writes the centre line of every net on. Route without those paths "
            "(--centerline-paths false) or move the shapes to another layer."
        )


def _run_the_session(
    session: RouteNetsRustSession,
    options: SessionOptions,
    pipeline_timings_s: dict[str, float],
    t_route_nets_start: float,
) -> tuple[Component, RustRouteDebugArtifacts]:
    """Route the nets of a session; the layout and the artifacts of the routing.

    The time of the routing, counted from `t_route_nets_start` (taken
    before the session was built, as before the session had a life of its
    own), and of its phases goes into `pipeline_timings_s`. With checked
    endpoint correction on, the artifacts carry the port alignment
    diagnostics of the records.
    """
    debug = options.debug
    routed_layout, debug_artifacts = session.run()
    pipeline_timings_s["route_nets"] = time.perf_counter() - t_route_nets_start
    _take_route_nets_timings(debug_artifacts, pipeline_timings_s)
    if debug.debug_timing and debug.verbose_route_diagnostics:
        _LOGGER.info(
            "      - Optical net routing phase "
            f"(obstacle map + A* + repairs): {pipeline_timings_s['route_nets']:.4f} s"
        )

    if options.realization.enable_checked_endpoint_correction:
        t_endpoint_correction_start = time.perf_counter()
        debug_artifacts = _with_port_alignment_diagnostics(debug_artifacts)
        pipeline_timings_s["route_endpoint_correction"] = (
            time.perf_counter() - t_endpoint_correction_start
        )
    return routed_layout, debug_artifacts


def _take_route_nets_timings(
    debug_artifacts: RustRouteDebugArtifacts, pipeline_timings_s: dict[str, float]
) -> None:
    """Copy the session's own timings into the pipeline's, as ``route_nets.<name>``."""
    route_nets_timings = getattr(debug_artifacts, "route_nets_timings_s", {})
    if isinstance(route_nets_timings, dict):
        for name, elapsed_s in route_nets_timings.items():
            try:
                pipeline_timings_s[f"route_nets.{name}"] = float(elapsed_s)
            except (TypeError, ValueError):
                continue


def _with_port_alignment_diagnostics(
    debug_artifacts: RustRouteDebugArtifacts,
) -> RustRouteDebugArtifacts:
    """The artifacts with the port alignment diagnostics of their records.

    Raises:
        RuntimeError: the session left no realization grid.
    """
    # Endpoint correction is part of the live routing phase, where the
    # router still owns the committed dynamic obstacle map. Do not run a
    # second correction pass here: the realization-only router built for
    # debug artifacts has no committed nets and cannot safely validate bump
    # candidates against neighboring routes.
    if debug_artifacts.realization_grid_spec is None:
        raise RuntimeError("Missing realization grid spec from routing phase.")
    return replace(
        debug_artifacts,
        port_alignment_diagnostics=build_port_alignment_diagnostics(
            debug_artifacts.routed_net_records,
            realization_grid_spec=debug_artifacts.realization_grid_spec,
        ),
    )


def _record_edge(record: RoutedNetRecord) -> RoutedEdgeKey:
    return RoutedEdgeKey(net_name=record.net_name, source=record.source, target=record.target)


def _reroute_a_claim(
    session: RouteNetsRustSession,
    claim: RoomClaim,
    debug_artifacts: RustRouteDebugArtifacts,
    options: SessionOptions,
    pipeline_timings_s: dict[str, float],
) -> tuple[RerouteReport, RustRouteDebugArtifacts | None]:
    """Route the nets of a claim again; what came of it and the artifacts after it.

    The session rips the nets up and routes them in one batch, in the
    claim's order, and makes its records, phase 8 and its artifacts again
    (`RouteNetsRustSession.reroute`); the port alignment diagnostics and
    the session's timings are taken from the new artifacts. This is the
    named second way `plm.room_claim`, counted once per call. The time
    goes into `pipeline_timings_s` as ``path_length_claim_reroute``, added
    up over the rounds. No artifacts are returned (None) when the batch
    did not route every net.
    """
    record_by_edge = {_record_edge(record): record for record in debug_artifacts.routed_net_records}
    before = [record_by_edge[edge] for edge in claim.edges]
    net_ids = [-1 if record.net_id is None else int(record.net_id) for record in before]
    if -1 in net_ids:
        raise RuntimeError("a net of the room claim has a record without a net id")
    fallbacks.take("plm.room_claim")
    t_start = time.perf_counter()
    outcome, rerouted = session.reroute(net_ids)
    if rerouted is not None:
        _take_route_nets_timings(rerouted, pipeline_timings_s)
        if options.realization.enable_checked_endpoint_correction:
            rerouted = _with_port_alignment_diagnostics(rerouted)
    pipeline_timings_s["path_length_claim_reroute"] = pipeline_timings_s.get(
        "path_length_claim_reroute", 0.0
    ) + (time.perf_counter() - t_start)
    if rerouted is None:
        failed = next(
            (
                record.net_name
                for record, net_id in zip(before, net_ids, strict=True)
                if net_id == outcome.failed_net_id
            ),
            None,
        )
        return (
            RerouteReport(
                routed=False,
                nets=tuple(
                    ReroutedNet(record.net_name, float(record.total_length_um), None, True)
                    for record in before
                ),
                failure=(
                    f"{outcome.failure_text()}" + ("" if failed is None else f", the net {failed}")
                ),
            ),
            None,
        )
    after_by_edge = {_record_edge(record): record for record in rerouted.routed_net_records}
    nets: list[ReroutedNet] = []
    for record in before:
        after = after_by_edge[_record_edge(record)]
        nets.append(
            ReroutedNet(
                record.net_name,
                float(record.total_length_um),
                float(after.total_length_um),
                # a record without a centre line (checked endpoint correction off)
                # says nothing of its line: it counts as moved, so the matching runs
                not after.corrected_centerline_um
                or tuple(after.corrected_centerline_um) != tuple(record.corrected_centerline_um),
            )
        )
    return RerouteReport(routed=True, nets=tuple(nets)), rerouted


def _match_with_room_claims(
    session: RouteNetsRustSession,
    match_on: Callable[[RustRouteDebugArtifacts, dict[str, float]], _Matching],
    debug_artifacts: RustRouteDebugArtifacts,
    options: SessionOptions,
    *,
    max_rounds: int,
    pipeline_timings_s: dict[str, float],
) -> tuple[_Matching, RustRouteDebugArtifacts]:
    """Match the path lengths, and let a matching without room claim it back from the routing.

    `match_on` is one matching (`_match_path_lengths`) on the artifacts it
    is given, with its timings into the dict it is given. When it fails
    and names a claim (`plm/room_claim.py`), the session routes the
    claim's nets again and the lengths are matched again from scratch on
    the new records, for at most `max_rounds` rounds
    (`MatchingOptions.path_length_claim_rounds`) and by the rules of
    `plm/claim_rounds.py`. With `max_rounds` at 0 it is one call of
    `match_on` and nothing else.

    Returns the matching that passed and the artifacts it read: those
    given, or those of the last reroute. The timings of the matchings are
    added up over the rounds. When a round was made, the rounds are the
    entry ``room_claims`` of the analysis, of the passing matching and of
    the failure alike.

    Raises:
        MatchingFailedError: the failure the loop ends by
            (`claim_rounds.match_with_room_claims`).
    """
    held = [debug_artifacts]

    def match() -> _Matching:
        timings_s: dict[str, float] = {}
        try:
            return match_on(held[0], timings_s)
        finally:
            for name, elapsed_s in timings_s.items():
                pipeline_timings_s[name] = pipeline_timings_s.get(name, 0.0) + elapsed_s

    def reroute(claim: RoomClaim) -> RerouteReport:
        answer, rerouted = _reroute_a_claim(session, claim, held[0], options, pipeline_timings_s)
        if rerouted is not None:
            held[0] = rerouted
        return answer

    rounds: ClaimRounds | None
    try:
        matched, rounds = match_with_room_claims(
            match,
            reroute,
            max_rounds=max_rounds,
            # a run that makes no round asks nothing of the session
            refusal=session.why_no_reroute() if max_rounds > 0 else None,
        )
    except MatchingFailedError as failure:
        rounds = failure.claim_rounds
        if rounds is not None and rounds.rounds:
            failure.analysis_info["room_claims"] = rounds.to_info_dict()
        raise
    if rounds is not None:
        matched.analysis_info["room_claims"] = rounds.to_info_dict()
    return matched, held[0]


def route_match_and_realize(
    unrouted_layout: Component,
    schematic: Schematic,
    options: SessionOptions | None = None,
    *,
    matching: MatchingOptions | None = None,
    metadata: CircuitMetadata | None = None,
) -> RouteRustPipelineResult:
    """Route the nets, match the path lengths when asked to, and realize.

    The three steps are: the routing session (`RouteNetsRustSession.run`,
    with the realization deferred), the path-length analysis and the
    meander insertion when `matching.enable_path_length_matching` is set,
    and the realization of the routes into polygons. The session is open
    from the first step to the end of the second and closed before the
    third: a matching that fails for lack of room may have the session
    route nets again (`_match_with_room_claims`).

    Args:
        unrouted_layout: the component with placed instances and no routes.
        schematic: the schematic whose nets are routed.
        options: the session's options; None is the default session.
            `realization.defer_realization` is set by this function.
        matching: what path-length matching does; None leaves it off.
        metadata: what the benchmark declares about its circuit, for the
            path-length analysis.

    Raises:
        CircuitError: `realization.centerline_layer` is set and the layout
            draws on that layer itself; nothing is routed.
    """
    options = options if options is not None else SessionOptions()
    matching = matching if matching is not None else MatchingOptions()
    metadata = metadata if metadata is not None else CircuitMetadata()
    debug = options.debug
    realization = options.realization
    _refuse_shapes_on_the_centerline_layer(unrouted_layout, realization.centerline_layer)
    route_obstacle_config = options.obstacle_config
    if debug.debug_dir is None:
        route_obstacle_config = with_bbox_cell_materialization(
            options.obstacle_config,
            materialize_bbox_cells=False,
            populate_obstacle_map=False,
        )

    pipeline_timings_s: dict[str, float] = {}
    t_route_nets_start = time.perf_counter()
    session = RouteNetsRustSession(
        unrouted_layout,
        schematic,
        replace(
            options,
            obstacle_config=route_obstacle_config,
            realization=replace(realization, defer_realization=True),
        ),
    )
    # The session stays open through the matching and is closed before the
    # routes are drawn, also when the routing or the matching raises: the
    # kernel still holds every committed route while the lengths are matched.
    with closing(session):
        routed_layout, debug_artifacts = _run_the_session(
            session, options, pipeline_timings_s, t_route_nets_start
        )
        matching_result: _Matching | None = None
        records_for_realization = debug_artifacts.routed_net_records
        if matching.enable_path_length_matching:
            matching_result, debug_artifacts = _match_with_room_claims(
                session,
                lambda artifacts, timings_s: _match_path_lengths(
                    unrouted_layout,
                    schematic,
                    artifacts,
                    options,
                    matching=matching,
                    metadata=metadata,
                    pipeline_timings_s=timings_s,
                ),
                debug_artifacts,
                options,
                max_rounds=matching.path_length_claim_rounds,
                pipeline_timings_s=pipeline_timings_s,
            )
            records_for_realization = matching_result.records
            # The artifacts are what the photonic verification reads. Until
            # 2026-12-02 they kept the records from before the matching, so the
            # meanders were drawn and never verified.
            debug_artifacts = replace(
                debug_artifacts, routed_net_records=list(records_for_realization)
            )
        judged_at_the_ports_by_net = session.judged_at_the_ports_by_net()

    t_realization_start = time.perf_counter()
    debug_artifacts, plan_info = _realize(
        routed_layout, records_for_realization, debug_artifacts, options
    )
    t_realization_end = time.perf_counter()
    pipeline_timings_s["route_realization"] = t_realization_end - t_realization_start
    if debug.debug_timing and debug.verbose_route_diagnostics:
        _LOGGER.info(
            "      - Optical route realization phase: "
            f"{pipeline_timings_s['route_realization']:.4f} s"
        )

    stage_observer.notify(
        "realized",
        None,
        RealizedNets(
            routed_layout=routed_layout,
            records=list(records_for_realization),
            route_layer=realization.route_layer,
            route_width_um=float(realization.route_width_um),
            crossing_plan_info=plan_info,
            matched=matching_result.matched if matching_result is not None else None,
            judged_at_the_ports_by_net=judged_at_the_ports_by_net,
        ),
    )
    return RouteRustPipelineResult(
        routed_layout=routed_layout,
        debug_artifacts=debug_artifacts,
        path_length_analysis_info=getattr(matching_result, "analysis_info", None),
        meander_requirements_info=getattr(matching_result, "requirements_info", None),
        meander_insertion_report_info=getattr(matching_result, "meander_report_info", None),
        meander_insertion_report=getattr(matching_result, "meander_report", None),
        pipeline_timings_s=pipeline_timings_s,
        matched=matching_result.matched if matching_result is not None else None,
    )


def static_fanout_anchors_um(
    unrouted_layout: Component,
    schematic: Schematic,
    options: SessionOptions | None = None,
) -> dict[str, tuple[float, float]]:
    """The router's static fan-out anchors for ``unrouted_layout`` WITHOUT routing.

    Runs the same setup a routing session performs before its first search
    (static obstacle map, grid, route jobs, dense-port clustering) and returns
    ``{port_spec: (x_um, y_um)}`` for every port that gets a static stub -- the
    point a route to/from that port actually starts from. Pre-placed crossing
    structures (the tile router) put their entry tiles on these rows so the
    stub and the tile line up without a jog. ``options`` must match the
    routing run's (fan-out access mode, bend radius, obstacle configuration),
    otherwise the anchors differ.
    """
    session = RouteNetsRustSession(unrouted_layout, schematic, options)
    state = session.prepare()
    build_route_jobs_and_fanout_clustering(session.settings, state, schematic.netlist.routes)
    return {
        spec: (float(anchor.center_um[0]), float(anchor.center_um[1]))
        for spec, anchor in state.fanout.anchor_by_port_spec.items()
    }


def _undeclared_failed_groups(
    acceptance_summary: dict[str, object], declared: frozenset[str]
) -> list[str]:
    """Node names of the groups the acceptance failed that the benchmark did not
    declare unmatched (decision 11): the realized-spread failures and the
    residual failures alike."""
    return [
        name
        for name in failed_group_names(cast("AcceptanceInfo", acceptance_summary))
        if name not in declared
    ]

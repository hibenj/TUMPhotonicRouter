"""Phase 6: the native kernel dispatch and its per-route bookkeeping."""

from __future__ import annotations

import logging
import time
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any, NoReturn, TypedDict, cast

from photonic_router.gds.debug_artifacts import (
    ensure_dir,
)
from photonic_router.gds.instance_boxes import overlap_of_instances
from photonic_router.records import fallbacks
from photonic_router.records.grid_geometry import (
    compress_centerline,
    facing_ends,
)
from photonic_router.records.route_records import (
    append_centerline_points,
    center_of_port_um,
    centerline_tuple,
)
from photonic_router.records.route_types import (
    AttemptOutcome,
    RouteJob,
    RouteTimingBucket,
    route_attempt_record_from_route,
)
from photonic_router.routing import timing
from photonic_router.routing.diagnostics import (
    export_route_svg,
    route_attempt_diagnostics,
    route_cells_from_router,
    route_engine_summary,
    state_openings_for_job,
    write_failed_log,
)
from photonic_router.routing.job_diagnostics import write_route_diagnostics
from photonic_router.routing.route_jobs import orientation_to_angle
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.state import SessionState
from photonic_router.static_obstacle_builder import missing_room_at_chip_edge

_LOGGER = logging.getLogger(__name__)

# `route_many_with_negotiated_repair_and_commit`'s own round budget --
# LiDAR's `runNRR` default. It is the only round budget. A round is a pass
# over the whole queue with a global rip-up at the end (LiDAR's
# `ripupfailedNets`).
NEGOTIATED_MAX_ROUNDS = 10


def timing_start(state: SessionState) -> float:
    """Return a ``time.perf_counter`` start time, or 0.0 if the run does not collect timing."""
    return time.perf_counter() if state.run.collect_timing else 0.0


def _record_native_batch_timings(
    settings: SessionSettings, state: SessionState, batch_result: dict[str, Any]
) -> None:
    if not settings.collect_pipeline_timing:
        return
    raw_timings = batch_result.get("timings_s")
    if raw_timings is None:
        return
    for raw_name, raw_elapsed_s in dict(raw_timings).items():
        try:
            elapsed_s = float(raw_elapsed_s)
        except (TypeError, ValueError):
            continue
        name = f"native_batch_{raw_name}"
        state.route_nets_timings_s[name] = state.route_nets_timings_s.get(name, 0.0) + elapsed_s


class _LongStraightCongestionRecord(TypedDict):
    """One long straight the kernel marked as congestion, as the batch result reports it."""

    net_id: int
    start: tuple[int, int]
    end: tuple[int, int]
    length_um: float
    marked_cells: int


def _report_long_straight_congestion(
    settings: SessionSettings, state: SessionState, batch_result: dict[str, Any]
) -> None:
    # The kernel builds these dicts in `long_straight_congestion_records`
    # (router-py `lib.rs`) with exactly the keys of the TypedDict.
    records = list(
        cast(
            Iterable[_LongStraightCongestionRecord],
            batch_result.get("long_straight_congestion", []),
        )
    )
    if not records or not settings.verbose_route_diagnostics:
        return
    grouped: dict[int, list[_LongStraightCongestionRecord]] = {}
    for record in records:
        try:
            net_id = int(record.get("net_id", -1))
        except (TypeError, ValueError):
            continue
        grouped.setdefault(net_id, []).append(record)
    _LOGGER.info("      - Long-straight congestion contributors:")
    for net_id in sorted(grouped):
        job = state.run.route_jobs_by_id.get(net_id)
        label = job.net_name if job is not None else f"net_id={net_id}"
        route_index = job.route_index if job is not None else "?"
        segments = grouped[net_id]
        marked_cells = sum(int(segment.get("marked_cells", 0) or 0) for segment in segments)
        lengths = ", ".join(
            f"{float(segment.get('length_um', 0.0) or 0.0):.1f}um" for segment in segments
        )
        _LOGGER.info(
            "        "
            f"route[{route_index}] {label}: "
            f"{len(segments)} long straight(s), "
            f"marked_cells={marked_cells}, lengths=[{lengths}]"
        )


def _fanout_stubbed_centerline(
    state: SessionState,
    job: RouteJob,
    route_obj: Any,
) -> tuple[tuple[float, float], ...]:
    """Eagerly stitch a SOURCE fanout stub onto a route's own centerline.

    Deliberately does NOT do the same for a TARGET fanout stub: a
    target stub's anchor is not guaranteed to land exactly on a grid
    cell (a plain straight stub can only correct the forward axis, not
    the lateral one -- see `_straight_static_stub_centerline_um`), so
    stitching it in eagerly here would mark the record "already fully
    corrected" and skip the real endpoint-correction pass needed to
    close that gap. Instead, `record_route` points this net's own
    effective target port at the anchor's exact position
    (`target_port_center_um_override`), letting ordinary endpoint
    correction resolve it the same way it would for any ordinary port,
    and `append_target_fanout_stubs_after_correction` appends the
    fixed, pre-built anchor-to-true-port segment once that correction
    has completed.
    """
    source_anchor = state.fanout.anchor_by_port_spec.get(f"{job.inst1},{job.port1}")
    if source_anchor is None:
        return ()
    route_primitive_centerline = getattr(state.kernel.router, "route_primitive_centerline", None)
    try:
        if route_primitive_centerline is not None:
            route_centerline = centerline_tuple(route_primitive_centerline(route_obj))
        else:
            route_centerline = ()
    except (TypeError, ValueError):
        route_centerline = ()
    if len(route_centerline) < 2:
        return ()
    points: list[tuple[float, float]] = []
    append_centerline_points(points, source_anchor.stub_centerline_um)
    append_centerline_points(points, route_centerline)
    centerline = compress_centerline(tuple(points))
    return centerline if len(centerline) >= 2 else ()


def routing_endpoint_center_um(
    state: SessionState,
    job: RouteJob,
    *,
    source: bool,
) -> tuple[float, float] | None:
    """Return the position in um at which the route of a job starts (``source``) or ends.

    This is the center of the port's fan-out anchor if it has one, otherwise the
    center of the port itself, which is None if the port has no center.
    """
    if source:
        port_spec = f"{job.inst1},{job.port1}"
        anchor = state.fanout.anchor_by_port_spec.get(port_spec)
        return anchor.center_um if anchor is not None else center_of_port_um(job.source_port)
    port_spec = f"{job.inst2},{job.port2}"
    anchor = state.fanout.anchor_by_port_spec.get(port_spec)
    return anchor.center_um if anchor is not None else center_of_port_um(job.target_port)


def clearance_exempt_cells_for_job(state: SessionState, job: RouteJob) -> list[tuple[int, int]]:
    """Return the clearance-exempt cells computed for the job's net, or an empty list."""
    return state.run.clearance_exempt_cells_by_id.get(int(job.net_id), [])


def native_route_jobs(state: SessionState, jobs: Iterable[RouteJob]) -> list[Any]:
    """The kernel's `RouteJob` objects for `route_many_with_negotiated_repair_and_commit`.

    One job per Python `RouteJob`, in the order given: the net id, the two grid
    states and the opened port cells of the static hand-off
    (`state.run.state_openings_by_id`), the clearance-exempt cells of the
    batch, and the two routing
    endpoint centers (the fan-out anchor where one exists, the port center
    otherwise). The first routing, the detour pass and the two verify-repair
    passes all pack their batches here; `job.opened_cells` on the result is the
    opened-cell list the callers record with the route.
    """
    rust_route_job = state.rust_backend.RouteJob
    native_jobs: list[Any] = []
    for job in jobs:
        source_state, target_state, _, _, opened_cells = state_openings_for_job(state, job)
        native_jobs.append(
            rust_route_job(
                net_id=int(job.net_id),
                source=source_state,
                target=target_state,
                opened_cells=opened_cells,
                clearance_exempt_cells=clearance_exempt_cells_for_job(state, job),
                source_port_um=routing_endpoint_center_um(state, job, source=True),
                target_port_um=routing_endpoint_center_um(state, job, source=False),
            )
        )
    return native_jobs


def record_route(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    route_obj: Any,
    opened_cells: list[tuple[int, int]],
    *,
    corrected_centerline_um: tuple[tuple[float, float], ...] = (),
    corrected_total_length_um: float | None = None,
) -> None:
    """Record a committed route in the run's bookkeeping, with a centerline in um if one is known.

    Without a ``corrected_centerline_um`` the stub of a source fan-out anchor is
    joined in front of the route's own centerline. If that gives nothing and checked
    endpoint correction is off, the kernel's primitive centerline and its length are
    recorded. For a target port with a fan-out anchor the anchor's center is recorded
    as the target port center. The route's cells are recorded only if the run tracks
    dynamic cells.
    """
    if not corrected_centerline_um:
        corrected_centerline_um = _fanout_stubbed_centerline(state, job, route_obj)
    if not corrected_centerline_um and not settings.enable_checked_endpoint_correction:
        try:
            corrected_centerline_um = centerline_tuple(
                state.kernel.router.route_primitive_centerline(route_obj)
            )
        except (TypeError, ValueError):
            corrected_centerline_um = ()
        if corrected_centerline_um:
            try:
                corrected_total_length_um = float(
                    state.kernel.router.centerline_length_um(list(corrected_centerline_um))
                )
            except (TypeError, ValueError):
                corrected_total_length_um = None
    target_anchor = state.fanout.anchor_by_port_spec.get(f"{job.inst2},{job.port2}")
    target_port_center_um_override = target_anchor.center_um if target_anchor is not None else None
    state.search.bookkeeping.record_route(
        job,
        route_obj,
        opened_cells,
        route_cells=route_cells_from_router(state, job.net_id)
        if state.run.track_dynamic_cells
        else None,
        corrected_centerline_um=corrected_centerline_um,
        corrected_total_length_um=corrected_total_length_um,
        target_port_center_um_override=target_port_center_um_override,
    )


def _finalize_committed_route(
    settings: SessionSettings,
    state: SessionState,
    job: RouteJob,
    route_obj: Any,
    opened_cells: list[tuple[int, int]],
    *,
    should_print_route: bool,
    diag_txt: Path | None,
) -> None:
    expanded_states = int(getattr(route_obj, "expanded_states", 0))
    state.search.total_expanded_states += expanded_states
    if expanded_states == 0:
        state.search.simple_route_count += 1

    if state.obstacles.diagnostics_enabled:
        write_route_diagnostics(
            settings,
            state,
            job=job,
            openings=state_openings_for_job(state, job),
            diag_txt=diag_txt,
            route_obj=route_obj,
        )

    export_route_svg(
        settings,
        state,
        job,
        route_obj,
        opened_cells=opened_cells,
    )

    if should_print_route:
        _LOGGER.info(f"ok {route_engine_summary(route_obj)}")


def _batch_job_debug_tables(
    settings: SessionSettings,
    state: SessionState,
    route_jobs: list[RouteJob],
    batch_jobs: list[Any],
) -> tuple[dict[int, list[tuple[int, int]]], dict[int, tuple[bool, Path | None]]]:
    """Per net id: the cells opened for the job, and how its result is reported.

    The second table says whether the route is printed (verbose routes, or
    a route selected for debugging) and where its diagnostics text goes
    (None without a debug directory, or when the route is neither selected
    nor attempt diagnostics are collected). Prints the "Routing [i/n]" line
    start of every printed route and creates the routes directory.
    """

    batch_opened_cells_by_id: dict[int, list[tuple[int, int]]] = {}
    batch_debug_by_id: dict[int, tuple[bool, Path | None]] = {}
    for job, native_job in zip(route_jobs, batch_jobs, strict=True):
        route_selected_for_debug = (
            settings.debug_route_indices is None or job.route_index in settings.debug_route_indices
        )
        should_print_route = settings.verbose_route_diagnostics and route_selected_for_debug
        if settings.debug_route_indices is not None and route_selected_for_debug:
            should_print_route = True
        if should_print_route:
            _LOGGER.info(
                f"  Routing [{job.route_index}/{len(route_jobs)}] "
                f"{job.net_name}: {job.inst1},{job.port1} -> {job.inst2},{job.port2}..."
            )
        route_dir = (
            state.obstacles.debug_path / "routes"
            if state.obstacles.debug_path is not None
            else None
        )
        diag_txt: Path | None = None
        if (
            state.obstacles.debug_path is not None
            and (route_selected_for_debug or settings.collect_attempt_diagnostics)
            and route_dir is not None
        ):
            ensure_dir(route_dir)
            diag_txt = route_dir / f"{settings.debug_prefix}_{job.net_name}_diagnostics.txt"
        batch_opened_cells_by_id[int(job.net_id)] = native_job.opened_cells
        batch_debug_by_id[int(job.net_id)] = (should_print_route, diag_txt)
    return batch_opened_cells_by_id, batch_debug_by_id


def _record_batch_attempts(
    settings: SessionSettings,
    state: SessionState,
    raw_attempts: list[Any],
    per_attempt_elapsed_s: float,
) -> None:
    """Record every route attempt of a batch in ``state.search``.

    A successful attempt whose route came from the full-grid search counts
    the named fallback ``routing.full_grid_search``, in every run.
    With timing collected, each attempt is added to its timing bucket and
    gets an attempt record (with diagnostics when those are collected);
    ``per_attempt_elapsed_s`` is the batch time divided by the number of
    attempts. A successful attempt outside the ``normal_route`` bucket is
    also written as a debug SVG when its route is selected for debugging.
    """

    for raw_attempt in raw_attempts:
        attempt = dict(raw_attempt)
        net_id = int(attempt["net_id"])
        job = state.run.route_jobs_by_id[net_id]
        route_obj = attempt.get("route")
        if route_obj is None:
            route_obj = None
        failed = bool(attempt.get("failed", False))
        bucket_name = str(attempt.get("bucket_name", "normal_route"))
        error_text = str(attempt.get("error")) if attempt.get("error") is not None else None
        repair_round_raw = attempt.get("repair_round")
        repair_round = int(repair_round_raw) if repair_round_raw is not None else None
        attempt_index = len(state.search.attempt_records) + 1
        # The kernel writes both lists from `Vec<u64>` (router-py `convert.rs`).
        candidate_blockers = [
            int(value) for value in cast(list[int], attempt.get("candidate_blockers", []))
        ]
        ripup_ids = [int(value) for value in cast(list[int], attempt.get("ripup_ids", []))]
        if (
            route_obj is not None
            and not failed
            and bucket_name != "normal_route"
            and state.obstacles.debug_path is not None
            and (
                settings.debug_route_indices is None
                or job.route_index in settings.debug_route_indices
            )
        ):
            export_route_svg(
                settings,
                state,
                job,
                route_obj,
                suffix=f"_attempt{attempt_index}_{bucket_name}",
            )
        if (
            route_obj is not None
            and not failed
            and bool(getattr(route_obj, "used_full_grid_fallback", False))
        ):
            fallbacks.take("routing.full_grid_search")
        if state.run.collect_timing:
            bucket = state.search.timing_buckets.setdefault(
                bucket_name,
                RouteTimingBucket(),
            )
            if route_obj is not None and not failed:
                bucket.record_route(
                    per_attempt_elapsed_s,
                    route_obj,
                )
            else:
                bucket.record_elapsed(
                    per_attempt_elapsed_s,
                    failed=failed,
                )
            state.search.attempt_records.append(
                route_attempt_record_from_route(
                    job,
                    attempt_index=attempt_index,
                    bucket_name=bucket_name,
                    repair_round=repair_round,
                    elapsed_s=per_attempt_elapsed_s,
                    outcome=AttemptOutcome(
                        route_obj=route_obj if route_obj is not None and not failed else None,
                        failed=failed,
                        error=error_text,
                    ),
                    diagnostics=route_attempt_diagnostics(
                        settings,
                        state,
                        job,
                        route_obj if route_obj is not None and not failed else None,
                        candidate_blockers=candidate_blockers,
                        ripup_ids=ripup_ids,
                    )
                    if settings.collect_attempt_diagnostics
                    else None,
                )
            )


#: cells a port needs towards the chip edge beyond the bend radius (measured, issue 180)
_CELLS_BEYOND_THE_BEND = 2


class NoRouteError(RuntimeError):
    """A net finds no route.

    The command line ends such a run with the message and an exit code of
    its own, no traceback (`cli.run_as_program`).
    """


class NoRoomAtChipEdgeError(NoRouteError):
    """A net is not routed and one of its ports faces the chip edge without room to turn."""


def _overlap_of_the_instances(state: SessionState, job: RouteJob) -> str | None:
    """The sentence on the two instances of `job` when their bounding boxes overlap, or None."""
    if job.inst1 == job.inst2:
        return None
    placed = {str(instance.name): instance for instance in state.routed_layout.insts}
    if job.inst1 not in placed or job.inst2 not in placed:
        return None
    shared = overlap_of_instances(placed[job.inst1], placed[job.inst2])
    if shared is None:
        return None
    return f"The bounding boxes of {job.inst1} and {job.inst2} overlap by {shared}."


def _port_without_room_at_chip_edge(state: SessionState, job: RouteJob) -> str | None:
    """The sentence on a port of `job` that faces the chip edge too closely, or None.

    A route leaves a port one cell in front of it (`port_to_grid_state`)
    and turns within the bend radius. Measured, a port routes from the bend
    radius plus two cells of room on and never below (issue 180: ten
    settings of grid, bend radius, clearance and 45 degree turns); the
    second cell is measured, not derived from the kernel. A port with a
    fan-out stub starts elsewhere and is not judged.
    """
    routable_bbox = getattr(state.obstacles.obstacle_map, "routable_bbox", None)
    if routable_bbox is None:
        return None
    needed_cells = int(state.kernel.radii.bend_radius_cells) + _CELLS_BEYOND_THE_BEND
    for instance, name, port in (
        (job.inst1, job.port1, job.source_port),
        (job.inst2, job.port2, job.target_port),
    ):
        spec = f"{instance},{name}"
        if spec in state.fanout.anchor_by_port_spec:
            continue
        lacks = missing_room_at_chip_edge(
            state.obstacles.grid,
            routable_bbox,
            (float(port.center[0]), float(port.center[1])),
            orientation_to_angle(port.orientation),
            needed_cells,
        )
        if lacks is not None:
            add_um = lacks.needed_um - lacks.room_um
            return (
                f"Port {spec} faces the {lacks.edge} chip edge with {lacks.room_um:g} um of "
                f"room in front of it; a route needs {lacks.needed_um:g} um there to turn "
                f"away (the bend radius and {_CELLS_BEYOND_THE_BEND} cells of the grid). "
                f"`--chip-add-{lacks.axis}-um` adds room: {add_um:g} um more is enough for this port."
            )
    return None


def _offset_two_bends_cannot_make(
    state: SessionState, job: RouteJob, source_state: Any, target_state: Any
) -> str | None:
    """The sentence on two facing ports of `job` whose sideways offset two bends cannot make, or None.

    A turn of the kernel ends its bend radius in cells beside the line it
    left (`make_turn` in `crates/router-core/src/primitives.rs`), so two
    turns move a route sideways by twice that or more, and a route between
    two ports that face each other with a smaller offset has to go around
    the line between them. Measured (issue 213, the defaults): the way
    around is four bends and was found from 34 um between the ports and
    12 um of room beside them on; in a chip that is the box of the two
    components there is none. The offset is counted between the cells the
    search was given, so two ports it lined up (`handoff.py`) are not
    judged, and a port with a fan-out stub starts elsewhere and is not
    judged either.
    """
    specs = (f"{job.inst1},{job.port1}", f"{job.inst2},{job.port2}")
    if any(spec in state.fanout.anchor_by_port_spec for spec in specs):
        return None
    source_um = center_of_port_um(job.source_port)
    target_um = center_of_port_um(job.target_port)
    if source_um is None or target_um is None:
        return None
    facing = facing_ends(
        (int(source_state.x), int(source_state.y), int(source_state.angle)),
        (int(target_state.x), int(target_state.y), int(target_state.angle)),
        source_um,
        target_um,
    )
    least_cells = 2 * int(state.kernel.radii.bend_radius_cells)
    if facing is None or not 0 < facing.beside_cells < least_cells:
        return None
    least_um = least_cells * float(state.obstacles.grid.grid_size_um)
    cells = "1 cell" if facing.beside_cells == 1 else f"{facing.beside_cells} cells"
    return (
        f"Ports {specs[0]} and {specs[1]} face each other {facing.ahead_um:g} um apart with a "
        f"sideways offset of {facing.beside_um:g} um ({cells} of the grid). Two bends move a "
        f"route sideways by {least_cells} cells ({least_um:g} um, twice the bend radius) or "
        "more, so these ports are joined only by a way around the line between them, and "
        "that needs room beside and between the ports: "
        f"`--chip-add-{facing.across_axis}-um` adds room beside them."
    )


def _raise_for_unrouted_net(
    settings: SessionSettings,
    state: SessionState,
    batch_result: Mapping[str, Any],
    route_jobs: list[RouteJob],
    batch_debug_by_id: Mapping[int, tuple[bool, Path | None]],
) -> NoReturn:
    """Write the diagnostics and the failed log of the batch's unrouted net and raise.

    Raises ``NoRouteError`` with the net, its two grid states and the
    kernel's error; with the kernel's error alone when the batch names no
    net that has a job. When a port of the net faces the chip edge without
    room to turn, the error is a ``NoRoomAtChipEdgeError`` that says so;
    when the boxes of its two instances overlap, one more line names that,
    and when its two ports face each other with a sideways offset two bends
    cannot make, one more line names that.
    """

    failed_net_id = int(batch_result.get("failed_net_id", -1))
    failed_job = state.run.route_jobs_by_id.get(failed_net_id)
    error_text = str(batch_result.get("error", "No route found"))
    if failed_job is None:
        raise NoRouteError(error_text)
    openings = state_openings_for_job(state, failed_job)
    source_state = openings.source_state
    target_state = openings.target_state
    should_print_route, diag_txt = batch_debug_by_id.get(
        failed_net_id,
        (False, None),
    )
    if not should_print_route:
        _LOGGER.info(
            f"  Routing [{failed_job.route_index}/{len(route_jobs)}] "
            f"{failed_job.net_name}: {failed_job.inst1},{failed_job.port1} -> "
            f"{failed_job.inst2},{failed_job.port2}... failed"
        )
    write_route_diagnostics(
        settings,
        state,
        job=failed_job,
        openings=openings,
        diag_txt=diag_txt,
        error_text=error_text,
    )
    write_failed_log(settings, state, failed_job, openings, error_text)
    message = (
        f"No route found for {failed_job.net_name}: "
        f"{failed_job.inst1},{failed_job.port1} -> {failed_job.inst2},{failed_job.port2}. "
        f"source=({source_state.x}, {source_state.y}, {source_state.angle}), "
        f"target=({target_state.x}, {target_state.y}, {target_state.angle}), "
        f"allow_45_degree_turns={settings.allow_45_degree_turns}. "
        f"error={error_text}"
    )
    overlap = _overlap_of_the_instances(state, failed_job)
    if overlap is not None:
        # the room at the chip edge is not judged then: with room added the
        # net of two overlapping instances still finds no route (measured)
        raise NoRouteError(f"{message}\n{overlap}")
    no_room = _port_without_room_at_chip_edge(state, failed_job)
    if no_room is not None:
        raise NoRoomAtChipEdgeError(f"{message}\n{no_room}")
    small_offset = _offset_two_bends_cannot_make(state, failed_job, source_state, target_state)
    if small_offset is not None:
        raise NoRouteError(f"{message}\n{small_offset}")
    raise NoRouteError(message)


def dispatch_native_routing(
    settings: SessionSettings, state: SessionState, route_jobs: list[RouteJob]
) -> None:
    """Route the jobs in one kernel batch with negotiated rip-up repair and record the results.

    With repair disabled the batch runs one round without rip-up, which is plain
    in-order routing. Every attempt and every committed route of the batch is recorded
    in ``state.search``, with timing and the per-route debug files where enabled.

    Raises:
        RuntimeError: If the Rust extension lacks the batch entry point, or if a net
            could not be routed; its diagnostics and failed log are written first.
    """
    # Repair on (the default, every benchmark needs it): the negotiated
    # rip-up loop over NEGOTIATED_MAX_ROUNDS rounds. Repair off (a
    # diagnostic/test baseline): the same loop with one round and
    # `no_ripup`, which is plain in-order routing with no local rip-up and no
    # requeue; with one round every net has `failed_count == 0`, so the
    # loop's history weight stays 0.0 and its searches are unbounded.
    repair_enabled = bool(state.run.repair_config.enabled)
    max_rounds = NEGOTIATED_MAX_ROUNDS if repair_enabled else 1
    no_ripup = not repair_enabled
    if not hasattr(state.kernel.router, "route_many_with_negotiated_repair_and_commit"):
        raise RuntimeError(
            "The loaded photonic_router._rust extension does not expose "
            "PyPhotonicRouter.route_many_with_negotiated_repair_and_commit. Rebuild it "
            "with `maturin develop --release`; the Python routing fallbacks have been removed."
        )
    t_batch_job_pack_start = timing.pipeline_timer_start(settings)
    batch_jobs = native_route_jobs(state, route_jobs)
    batch_opened_cells_by_id, batch_debug_by_id = _batch_job_debug_tables(
        settings, state, route_jobs, batch_jobs
    )
    timing.record_pipeline_timing(settings, state, "batch_job_pack", t_batch_job_pack_start)

    batch_start = timing_start(state)
    # The LiDAR-style negotiated rip-up loop, the only batch routing and
    # repair engine (made the default by the owner on 2026-09-16; the
    # older repair chain is gone).
    raw_batch_result = state.kernel.router.route_many_with_negotiated_repair_and_commit(
        batch_jobs,
        state.kernel.radii.block_radius_cells,
        state.kernel.radii.commit_radius_cells,
        state.kernel.radii.core_commit_radius_cells,
        max_rounds,
        float(state.run.repair_config.history_weight),
        int(state.run.repair_config.history_increment),
        no_ripup=no_ripup,
    )
    batch_elapsed_s = time.perf_counter() - batch_start if state.run.collect_timing else 0.0
    timing.record_pipeline_timing(settings, state, "native_route_batch", batch_start)
    t_batch_result_processing_start = timing.pipeline_timer_start(settings)
    batch_result = dict(raw_batch_result)
    state.search.native_repair_trace = [
        dict(record)
        for record in cast(
            Iterable[Mapping[str, object]],
            batch_result.get("repair_trace", []),
        )
    ]
    _record_native_batch_timings(settings, state, batch_result)
    _report_long_straight_congestion(settings, state, batch_result)
    raw_attempts = list(cast(Iterable[Any], batch_result.get("attempts", [])))
    per_attempt_elapsed_s = batch_elapsed_s / max(1, len(raw_attempts))
    _record_batch_attempts(settings, state, raw_attempts, per_attempt_elapsed_s)

    state.search.repair_count += int(batch_result.get("repair_count", 0) or 0)
    raw_routes = list(cast(Iterable[Any], batch_result.get("routes", [])))
    for raw_entry in raw_routes:
        entry = dict(raw_entry)
        net_id = int(entry["net_id"])
        route_obj = entry["route"]
        job = state.run.route_jobs_by_id[net_id]
        opened_cells = batch_opened_cells_by_id[net_id]
        record_route(settings, state, job, route_obj, opened_cells)
        should_print_route, diag_txt = batch_debug_by_id[net_id]
        _finalize_committed_route(
            settings,
            state,
            job,
            route_obj,
            opened_cells,
            should_print_route=should_print_route,
            diag_txt=diag_txt,
        )
    timing.record_pipeline_timing(
        settings,
        state,
        "batch_result_processing",
        t_batch_result_processing_start,
    )

    if str(batch_result.get("status", "")) != "routed":
        _raise_for_unrouted_net(settings, state, batch_result, route_jobs, batch_debug_by_id)

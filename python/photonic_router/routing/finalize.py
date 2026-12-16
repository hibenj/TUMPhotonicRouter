"""Phase 7: the routed-net records and the endpoint-correction application passes."""

from __future__ import annotations

import logging
import time
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import replace
from typing import Any, TypedDict, cast

from photonic_router.crossings.crossing_verification import (
    populate_realized_intersections_from_native_crossing_events,
)
from photonic_router.records import fallbacks
from photonic_router.records.file_grid import layout_database_unit_um
from photonic_router.records.grid_geometry import (
    compress_centerline,
    distance_beside_heading_um,
    facing_ends,
)
from photonic_router.records.route_records import (
    EndpointCorrectionRouter,
    append_centerline_points,
    center_of_port_um,
    centerline_tuple,
    with_centerline,
)
from photonic_router.records.route_types import (
    EndpointCorrectionCategory,
    NetEndpointCorrectionClassification,
    RoutedNetRecord,
    RouteJob,
)
from photonic_router.routing import timing
from photonic_router.routing.dispatch import (
    clearance_exempt_cells_for_job,
    routing_endpoint_center_um,
    state_openings_for_job,
    timing_start,
)
from photonic_router.routing.products import RoutedRecords
from photonic_router.routing.route_jobs import state_cell_center_um
from photonic_router.routing.settings import SessionSettings
from photonic_router.routing.state import SessionState
from photonic_router.verify.endpoint_correction import (
    EndpointClearance,
    EndpointCorrectionScope,
    EndpointCorrectionSetup,
    apply_crossing_aware_endpoint_correction_to_record,
    dedupe_centerline,
    legal_crossing_points_by_net_id,
    merge_terminal_corrected_route_centerline,
    primitive_centerline_for_record,
)

_LOGGER = logging.getLogger(__name__)


def _endpoint_correction_crossing_net_ids(
    settings: SessionSettings, state: SessionState
) -> set[int]:
    """Net ids involved in any crossing, per `router.crossing_events()`.

    Shared by `_apply_checked_endpoint_corrections_for_net_ids` and
    `_apply_checked_fanout_stub_endpoint_corrections_for_net_ids`.
    Not used by `_apply_crossing_aware_endpoint_corrections_for_net_ids`,
    which uses a separate, independently-derived notion of "has a
    crossing" (`_current_crossing_points_by_net_id()`) that carries
    actual crossing points, not just event membership.
    """
    crossing_net_ids: set[int] = set()
    if settings.enable_crossings:
        # No broad `except Exception` around `router.crossing_events()`:
        # a failure here means crossing detection is
        # broken, which should stop the run loudly, not be silently
        # treated as "no crossings" and let every net fall through to
        # the unrestricted corrector as if crossings were disabled.
        for raw_event in cast(Iterable[Any], state.kernel.router.crossing_events()):
            if not isinstance(raw_event, Mapping):
                try:
                    raw_event = dict(cast(Any, raw_event))
                except (TypeError, ValueError):
                    continue
            for key in ("net_id", "partner_net_id"):
                try:
                    crossing_net_ids.add(int(cast(Any, raw_event.get(key))))
                except (TypeError, ValueError):
                    continue
    return crossing_net_ids


def _classify_net_for_endpoint_correction(
    settings: SessionSettings,
    state: SessionState,
    net_id: int,
    *,
    crossing_net_ids: set[int],
) -> NetEndpointCorrectionClassification | None:
    """Classify one net for endpoint-correction dispatch.

    Holds the per-net guard conditions that
    `_apply_checked_endpoint_corrections_for_net_ids` and
    `_apply_checked_fanout_stub_endpoint_corrections_for_net_ids`
    share. Returns `None` only when the net has no record or
    job at all in this session's bookkeeping, which every caller
    already treats as "skip" today.

    This only decides which of pass 1 (unrestricted), pass 2
    (fanout-stub partial), pass 3 (crossing-aware), or no pass at all
    applies. It deliberately does not also decide whether the
    resolved source/target ports are usable (`None`/`None`): that
    check differs between pass 1 (resolves both sides unconditionally)
    and pass 2 (resolves only the non-stub side, since the stub side
    is deliberately left as `None`), so each pass still performs its
    own port-resolution check after using this classification to
    decide whether it owns the net at all.
    """
    net_id = int(net_id)
    record = state.search.bookkeeping.records_by_id.get(net_id)
    job = state.run.route_jobs_by_id.get(net_id)
    if record is None or job is None:
        return None

    source_has_fanout_stub = net_id in state.fanout.anchor_source_net_ids
    target_has_fanout_stub = net_id in state.fanout.anchor_target_net_ids
    has_crossing = settings.enable_crossings and net_id in crossing_net_ids

    if has_crossing:
        return NetEndpointCorrectionClassification(
            category=EndpointCorrectionCategory.CROSSING_AWARE,
            has_crossing=True,
            source_has_fanout_stub=source_has_fanout_stub,
            target_has_fanout_stub=target_has_fanout_stub,
        )

    # Pass 1 skips any fanout-anchor net that has already been given a
    # corrected centerline by the earlier fanout-stub pre-correction
    # stage (upstream of all three passes), deferring it to pass 2. A
    # fanout-anchor net that has *not* yet been given one -- an edge
    # case, since pre-correction is expected to have already run by
    # this point -- falls through to UNRESTRICTED below instead; that
    # is kept on purpose and is not a bug.
    already_fanout_precorrected = net_id in state.fanout.anchor_net_ids and bool(
        record.corrected_centerline_um
    )
    if already_fanout_precorrected:
        if source_has_fanout_stub and target_has_fanout_stub:
            category = EndpointCorrectionCategory.ALREADY_CORRECTED_NO_OP
        elif source_has_fanout_stub:
            category = EndpointCorrectionCategory.FANOUT_STUB_SOURCE_ONLY
        elif target_has_fanout_stub:
            category = EndpointCorrectionCategory.FANOUT_STUB_TARGET_ONLY
        else:
            # net_id in fanout_anchor_net_ids is constructed as exactly
            # the union of the source/target subsets today, so this is
            # unreachable; if that invariant ever changes, treat it the
            # same as the no-op category rather than guess silently.
            category = EndpointCorrectionCategory.ALREADY_CORRECTED_NO_OP
        return NetEndpointCorrectionClassification(
            category=category,
            has_crossing=False,
            source_has_fanout_stub=source_has_fanout_stub,
            target_has_fanout_stub=target_has_fanout_stub,
        )

    return NetEndpointCorrectionClassification(
        category=EndpointCorrectionCategory.UNRESTRICTED,
        has_crossing=False,
        source_has_fanout_stub=source_has_fanout_stub,
        target_has_fanout_stub=target_has_fanout_stub,
    )


def _fail_endpoint_correction(
    state: SessionState,
    net_id: int,
    record: RoutedNetRecord,
    message: str,
    *,
    elapsed_s: float,
    print_warnings: bool,
    clear_centerline: bool,
) -> None:
    """Store a failed endpoint correction on the net's record.

    ``message`` becomes the record's ``endpoint_correction_error`` and is
    printed as a warning when asked; with timing collected, ``elapsed_s``
    is booked as a failed attempt. ``clear_centerline`` also empties the
    record's corrected centerline.
    """

    if state.run.collect_timing:
        state.search.timing_buckets["endpoint_correction"].record_elapsed(elapsed_s, failed=True)
    if print_warnings:
        _LOGGER.info("WARNING: " + message)
    if clear_centerline:
        # Every net reaching this point was already excluded from
        # crossing handling above (crossing_net_ids), regardless of
        # settings.enable_crossings, so there is no later pass that will
        # still process it and no reason to withhold recording this
        # failure. The error stored below is what geometry realization
        # reports when it stops on a record without a corrected centerline
        # (python/photonic_router/records/polygon_realization.py).
        record = replace(record, corrected_centerline_um=())
    state.search.bookkeeping.records_by_id[net_id] = replace(
        record, endpoint_correction_error=message
    )


_CorrectionJob = tuple[
    int,
    Any,
    list[tuple[int, int]],
    list[tuple[int, int]],
    tuple[float, float] | None,
    tuple[float, float] | None,
]


def _unrestricted_correction_jobs(
    settings: SessionSettings, state: SessionState, net_ids: Iterable[int]
) -> list[_CorrectionJob]:
    """The endpoint correction jobs of the nets without a crossing and without a fan-out stub.

    A net neither of whose ends has a port centre gets no job.
    """
    correction_jobs: list[_CorrectionJob] = []
    crossing_net_ids = _endpoint_correction_crossing_net_ids(settings, state)
    for net_id in [int(net_id) for net_id in net_ids]:
        classification = _classify_net_for_endpoint_correction(
            settings, state, net_id, crossing_net_ids=crossing_net_ids
        )
        if (
            classification is None
            or classification.category != EndpointCorrectionCategory.UNRESTRICTED
        ):
            continue
        record = state.search.bookkeeping.records_by_id[net_id]
        job = state.run.route_jobs_by_id[net_id]
        source_port = routing_endpoint_center_um(state, job, source=True)
        target_port = routing_endpoint_center_um(state, job, source=False)
        if source_port is None and target_port is None:
            continue
        _source_state, _target_state, opened_candidate_cells, _, _ = state_openings_for_job(
            state, job
        )
        correction_jobs.append(
            (
                int(net_id),
                record.route_obj,
                sorted(opened_candidate_cells),
                clearance_exempt_cells_for_job(state, job),
                source_port,
                target_port,
            )
        )
    return correction_jobs


def _how_the_ends_lie(state: SessionState, job: RouteJob, record: RoutedNetRecord) -> str:
    """How far the route on the grid passes beside each port of `job`, as a sentence.

    For two ports that face each other also how far apart they are and
    their sideways offset. Empty when the route has no states or a port
    has no centre.
    """
    states = list(getattr(record.route_obj, "states", None) or ())
    source_um = routing_endpoint_center_um(state, job, source=True)
    target_um = routing_endpoint_center_um(state, job, source=False)
    if not states or source_um is None or target_um is None:
        return ""
    first = (int(states[0].x), int(states[0].y), int(states[0].angle))
    last = (int(states[-1].x), int(states[-1].y), int(states[-1].angle))
    beside_source_um = distance_beside_heading_um(
        source_um, state_cell_center_um(state, first[0], first[1]), first[2]
    )
    beside_target_um = distance_beside_heading_um(
        target_um, state_cell_center_um(state, last[0], last[1]), last[2]
    )
    sentence = (
        f" The route found on the grid passes {beside_source_um:g} um beside "
        f"{job.inst1},{job.port1} and {beside_target_um:g} um beside {job.inst2},{job.port2}"
    )
    facing = facing_ends(first, last, source_um, target_um)
    if facing is not None:
        sentence += (
            f"; the two ports face each other {facing.ahead_um:g} um apart with a "
            f"sideways offset of {facing.beside_um:g} um"
        )
    return sentence + "."


def _checked_correction_failure(
    state: SessionState, job: RouteJob, record: RoutedNetRecord, reason: object
) -> str:
    """The message of a net whose checked correction failed: its ports, the reason, how the ends lie."""
    return (
        f"Checked grid-to-port endpoint correction skipped for net {job.net_name!r} "
        f"({job.inst1},{job.port1} -> {job.inst2},{job.port2}): "
        f"{reason}.{_how_the_ends_lie(state, job, record)}"
    )


def _take_checked_corrections(
    state: SessionState,
    raw_corrections: Iterable[Any],
    *,
    elapsed_per_job_s: float,
    print_warnings: bool,
) -> list[int]:
    """Write the kernel's corrections into the records; returns the nets it could not correct.

    A correction with an error or without a centerline fails its net
    (`_fail_endpoint_correction`); a correction for a net the run does not
    know is passed over.
    """
    failed_net_ids: list[int] = []
    for raw_correction in raw_corrections:
        correction = dict(raw_correction)
        net_id = int(correction["net_id"])
        record = state.search.bookkeeping.records_by_id.get(net_id)
        job = state.run.route_jobs_by_id.get(net_id)
        if record is None or job is None:
            continue
        error = correction.get("error")
        centerline = () if error is not None else centerline_tuple(correction.get("centerline"))
        if not centerline:
            reason = (
                error if error is not None else "endpoint correction returned an invalid centerline"
            )
            _fail_endpoint_correction(
                state,
                net_id,
                record,
                _checked_correction_failure(state, job, record, reason),
                elapsed_s=elapsed_per_job_s,
                print_warnings=print_warnings,
                clear_centerline=True,
            )
            failed_net_ids.append(net_id)
            continue
        if state.run.collect_timing:
            state.search.timing_buckets["endpoint_correction"].record_elapsed(elapsed_per_job_s)
        state.search.bookkeeping.records_by_id[net_id] = replace(
            with_centerline(record, centerline, layout_database_unit_um(state.routed_layout)),
            endpoint_correction_error=None,
        )
    return failed_net_ids


def _require_checked_corrections(state: SessionState) -> None:
    """Raise `RuntimeError` when the loaded kernel is too old for the checked correction."""
    if not hasattr(state.kernel.router, "apply_checked_endpoint_corrections"):
        raise RuntimeError(
            "The loaded photonic_router._rust extension does not expose "
            "PyPhotonicRouter.apply_checked_endpoint_corrections. "
            "Rebuild it with `maturin develop --release`."
        )


def _note_second_tries(state: SessionState, corrections: Iterable[Any]) -> None:
    """Count and log the nets whose correction the kernel's second try gave.

    The kernel takes the second try only after its chain of corrections
    has failed for the net; each one is the fallback
    `endpoint.pieces_inside_turns`.
    """
    for correction in corrections:
        if not correction["second_try"]:
            continue
        fallbacks.take("endpoint.pieces_inside_turns")
        net_id = int(correction["net_id"])
        job = state.run.route_jobs_by_id.get(net_id)
        _LOGGER.info(
            f"Endpoint correction of net {job.net_name if job is not None else net_id!r}: "
            "no straight run of the route takes up the offset between the grid and the "
            "port; the second try took it up with the straight pieces inside and between "
            "the turns (fallback endpoint.pieces_inside_turns)."
        )


def _kernel_checked_corrections(
    settings: SessionSettings,
    state: SessionState,
    correction_jobs: list[_CorrectionJob],
    *,
    timing_name: str | None,
) -> tuple[Iterable[Any], float]:
    """Let the kernel correct the ends of the jobs, checked against the grid.

    Returns its corrections, one mapping per job, and the seconds one job
    took (0 when the run collects no timing). With ``timing_name`` the
    call is recorded as a pipeline step of that name. A correction that
    the kernel's second try gave is counted and logged
    (`_note_second_tries`).
    """
    correction_start = timing_start(state)
    raw_corrections = state.kernel.router.apply_checked_endpoint_corrections(
        correction_jobs,
        float(settings.route_width_um),
        int(state.kernel.radii.core_commit_radius_cells),
        True,
    )
    correction_elapsed_s = (
        time.perf_counter() - correction_start if state.run.collect_timing else 0.0
    )
    if timing_name is not None:
        timing.record_pipeline_timing(settings, state, timing_name, correction_start)
    corrections = list(raw_corrections)
    _note_second_tries(state, corrections)
    return corrections, correction_elapsed_s / max(1, len(correction_jobs))


def _apply_checked_endpoint_corrections_for_net_ids(
    settings: SessionSettings,
    state: SessionState,
    net_ids: Iterable[int],
    *,
    record_pipeline_timing: bool = True,
    print_warnings: bool = False,
) -> list[int]:
    """Correct the ends of the nets without a crossing and without a stub, checked by the kernel.

    Returns the net ids the kernel could not correct. Does nothing when
    the checked endpoint correction is off.
    """
    if not settings.enable_checked_endpoint_correction:
        return []
    _require_checked_corrections(state)
    t_endpoint_correction_pack_start = timing.pipeline_timer_start(settings)
    correction_jobs = _unrestricted_correction_jobs(settings, state, net_ids)
    if record_pipeline_timing:
        timing.record_pipeline_timing(
            settings,
            state,
            "endpoint_correction_pack",
            t_endpoint_correction_pack_start,
        )
    if not correction_jobs:
        return []
    raw_corrections, elapsed_per_job_s = _kernel_checked_corrections(
        settings,
        state,
        correction_jobs,
        timing_name="endpoint_correction_native" if record_pipeline_timing else None,
    )
    t_endpoint_correction_processing_start = timing.pipeline_timer_start(settings)
    failed_net_ids = _take_checked_corrections(
        state,
        raw_corrections,
        elapsed_per_job_s=elapsed_per_job_s,
        print_warnings=print_warnings,
    )
    if record_pipeline_timing:
        timing.record_pipeline_timing(
            settings,
            state,
            "endpoint_correction_processing",
            t_endpoint_correction_processing_start,
        )
    return failed_net_ids


def _fanout_stub_correction_jobs(
    settings: SessionSettings, state: SessionState, net_ids: Iterable[int]
) -> tuple[list[_CorrectionJob], dict[int, tuple[RoutedNetRecord, bool, bool]]]:
    """The endpoint correction jobs of the nets that end in a fan-out stub.

    Returns the kernel's job tuples and, per net id, the net's record and
    whether its source and its target have a stub. Only nets of the three
    stub categories get a job; a net with a crossing belongs to the
    crossing-aware pass. A stubbed source is not corrected (its port is
    None); the cells of the net's own stubs are opened for the correction.
    """

    correction_jobs: list[_CorrectionJob] = []
    job_context_by_id: dict[int, tuple[RoutedNetRecord, bool, bool]] = {}
    requested_net_ids = [int(net_id) for net_id in net_ids]
    crossing_net_ids = _endpoint_correction_crossing_net_ids(settings, state)
    for net_id in requested_net_ids:
        # A fanout stub is already a corrected endpoint adapter. When the
        # routed net also contains a crossing, the unrestricted native
        # endpoint corrector may move geometry on the protected side of the
        # crossing before we merge it back into the stubbed centerline. Let
        # the crossing-aware pass splice only the source->first-crossing or
        # last-crossing->target segment instead -- this pass's
        # classification puts any crossing net (and any both-sides-stub
        # net) into a category other than the two this pass owns, so
        # both exclusions fall out of the single category check below.
        classification = _classify_net_for_endpoint_correction(
            settings, state, net_id, crossing_net_ids=crossing_net_ids
        )
        # ALREADY_CORRECTED_NO_OP (source *and* target stubbed) dates from
        # the eager-stitch design in which both sides were pre-stitched;
        # a target stub is no longer, so such a net still needs its
        # target corrected to the anchor exactly like TARGET_ONLY.
        if classification is None or classification.category not in (
            EndpointCorrectionCategory.FANOUT_STUB_SOURCE_ONLY,
            EndpointCorrectionCategory.FANOUT_STUB_TARGET_ONLY,
            EndpointCorrectionCategory.ALREADY_CORRECTED_NO_OP,
        ):
            continue
        record = state.search.bookkeeping.records_by_id[net_id]
        job = state.run.route_jobs_by_id[net_id]
        source_has_fanout_stub = classification.source_has_fanout_stub
        target_has_fanout_stub = classification.target_has_fanout_stub

        source_port = (
            None if source_has_fanout_stub else routing_endpoint_center_um(state, job, source=True)
        )
        # A TARGET fanout stub is not eagerly stitched: the record's
        # target is the anchor's exact point and the search's grid state
        # still has to be corrected to it, otherwise the fixed stub gets
        # spliced onto the raw cell center and the last segment is
        # slanted (realization rejects it as an unsupported terminal
        # stub). Same reasoning as the crossing-aware pass's
        # `correct_target=True`; only SOURCE stubs are pre-stitched.
        target_port = routing_endpoint_center_um(state, job, source=False)
        if source_port is None and target_port is None:
            continue
        _, _, opened_candidate_cells, _, _ = state_openings_for_job(state, job)
        if source_has_fanout_stub:
            opened_candidate_cells.update(
                state.fanout.stub_static_cells_by_spec.get(f"{job.inst1},{job.port1}", set())
            )
        if target_has_fanout_stub:
            opened_candidate_cells.update(
                state.fanout.stub_static_cells_by_spec.get(f"{job.inst2},{job.port2}", set())
            )
        clearance_exempt_cells = clearance_exempt_cells_for_job(state, job)
        correction_jobs.append(
            (
                int(net_id),
                record.route_obj,
                sorted(opened_candidate_cells),
                clearance_exempt_cells,
                source_port,
                target_port,
            )
        )
        job_context_by_id[int(net_id)] = (
            record,
            source_has_fanout_stub,
            target_has_fanout_stub,
        )
    return correction_jobs, job_context_by_id


_Centerline = tuple[tuple[float, float], ...]


def _stub_merge_failure_message(
    net_name: str,
    existing_baseline: _Centerline,
    route_baseline: _Centerline,
    corrected_route: _Centerline,
    frozen: tuple[bool, bool],
) -> str:
    """The error text of a corrected route that could not be merged into the stub centerline.

    Names the lengths and the end points of the three centerlines and which
    ends are frozen (source, target).
    """

    route_start = route_baseline[0] if route_baseline else None
    route_end = route_baseline[-1] if route_baseline else None
    existing_start = existing_baseline[0] if existing_baseline else None
    existing_end = existing_baseline[-1] if existing_baseline else None
    corrected_start = corrected_route[0] if corrected_route else None
    corrected_end = corrected_route[-1] if corrected_route else None
    return (
        "Checked fanout-stub endpoint correction skipped for net "
        f"{net_name!r}: could not merge corrected route segment "
        "back into static stub centerline "
        f"(existing_len={len(existing_baseline)}, "
        f"route_len={len(route_baseline)}, "
        f"corrected_len={len(corrected_route)}, "
        f"freeze_source={frozen[0]}, "
        f"freeze_target={frozen[1]}, "
        f"existing_start={existing_start}, existing_end={existing_end}, "
        f"route_start={route_start}, route_end={route_end}, "
        f"corrected_start={corrected_start}, corrected_end={corrected_end})"
    )


def _take_fanout_stub_corrections(
    state: SessionState,
    raw_corrections: Iterable[Any],
    job_context_by_id: Mapping[int, tuple[RoutedNetRecord, bool, bool]],
    *,
    elapsed_per_job_s: float,
    print_warnings: bool,
) -> list[int]:
    """Merge the kernel's corrections into the stubbed centerlines; returns the nets that failed.

    The corrected route is joined to the stub of each frozen end
    (`merge_terminal_corrected_route_centerline`). A correction with an
    error, or one that cannot be joined, fails its net and leaves its
    centerline as it was.
    """
    failed_net_ids: list[int] = []
    for raw_correction in raw_corrections:
        correction = dict(raw_correction)
        net_id = int(correction["net_id"])
        context = job_context_by_id.get(net_id)
        job = state.run.route_jobs_by_id.get(net_id)
        if context is None or job is None:
            continue
        record, source_has_fanout_stub, target_has_fanout_stub = context
        error = correction.get("error")
        message = (
            None
            if error is None
            else "Checked fanout-stub endpoint correction skipped for net "
            f"{job.net_name!r}: {error}"
        )
        merged_centerline: tuple[tuple[float, float], ...] = ()
        if error is None:
            corrected_route = dedupe_centerline(centerline_tuple(correction.get("centerline")))
            route_baseline = primitive_centerline_for_record(
                record,
                router=state.kernel.router,
                prefer_corrected_baseline=False,
            )
            existing_baseline = dedupe_centerline(record.corrected_centerline_um)
            merged_centerline = merge_terminal_corrected_route_centerline(
                existing_baseline=existing_baseline,
                route_baseline=route_baseline,
                corrected_route_centerline=corrected_route,
                freeze_source=source_has_fanout_stub,
                freeze_target=target_has_fanout_stub,
            )
            if len(merged_centerline) < 2:
                message = _stub_merge_failure_message(
                    job.net_name,
                    existing_baseline,
                    route_baseline,
                    corrected_route,
                    (source_has_fanout_stub, target_has_fanout_stub),
                )
        if message is not None:
            _fail_endpoint_correction(
                state,
                net_id,
                record,
                message,
                elapsed_s=elapsed_per_job_s,
                print_warnings=print_warnings,
                clear_centerline=False,
            )
            failed_net_ids.append(net_id)
            continue
        if state.run.collect_timing:
            state.search.timing_buckets["endpoint_correction"].record_elapsed(elapsed_per_job_s)
        state.search.bookkeeping.records_by_id[net_id] = replace(
            with_centerline(
                record, merged_centerline, layout_database_unit_um(state.routed_layout)
            ),
            endpoint_correction_error=None,
        )
    return failed_net_ids


def _apply_checked_fanout_stub_endpoint_corrections_for_net_ids(
    settings: SessionSettings,
    state: SessionState,
    net_ids: Iterable[int],
    *,
    record_pipeline_timing: bool = True,
    print_warnings: bool = False,
) -> list[int]:
    """Correct the free ends of the nets that end in a fan-out stub, checked by the kernel.

    Returns the net ids that could not be corrected. Does nothing when the
    checked endpoint correction is off or the run has no fan-out stubs.
    """
    if not settings.enable_checked_endpoint_correction or not state.fanout.anchor_net_ids:
        return []
    _require_checked_corrections(state)
    t_endpoint_correction_pack_start = timing.pipeline_timer_start(settings)
    correction_jobs, job_context_by_id = _fanout_stub_correction_jobs(settings, state, net_ids)
    if record_pipeline_timing:
        timing.record_pipeline_timing(
            settings,
            state,
            "fanout_stub_endpoint_correction_pack",
            t_endpoint_correction_pack_start,
        )
    if not correction_jobs:
        return []
    raw_corrections, elapsed_per_job_s = _kernel_checked_corrections(
        settings,
        state,
        correction_jobs,
        timing_name="fanout_stub_endpoint_correction_native" if record_pipeline_timing else None,
    )
    t_endpoint_correction_processing_start = timing.pipeline_timer_start(settings)
    failed_net_ids = _take_fanout_stub_corrections(
        state,
        raw_corrections,
        job_context_by_id,
        elapsed_per_job_s=elapsed_per_job_s,
        print_warnings=print_warnings,
    )
    if record_pipeline_timing:
        timing.record_pipeline_timing(
            settings,
            state,
            "fanout_stub_endpoint_correction_processing",
            t_endpoint_correction_processing_start,
        )
    return failed_net_ids


def _current_crossing_points_by_net_id(
    settings: SessionSettings, state: SessionState
) -> dict[int, list[tuple[float, float]]]:
    if not settings.enable_crossings:
        return {}
    # Not caught, as in `_endpoint_correction_crossing_net_ids` above: an
    # error here must not read as "no net has crossing points".
    raw_events = list(cast(Iterable[Any], state.kernel.router.crossing_events()))
    if not raw_events:
        return {}
    raw_verdicts = list(cast(Iterable[Any], state.kernel.router.crossing_verdicts()))
    populate_realized_intersections_from_native_crossing_events(
        crossing_plan_info=state.crossing_plan_info,
        routed_records_by_net_id=state.search.bookkeeping.records_by_id,
        native_crossing_events=raw_events,
        realization_grid_spec=state.run.realization_grid_spec,
        native_crossing_verdicts=raw_verdicts,
    )
    return legal_crossing_points_by_net_id(state.crossing_plan_info.to_dict())


def _route_target_grid_center_um(
    state: SessionState,
    route_obj: object | None,
) -> tuple[float, float] | None:
    if route_obj is None:
        return None
    raw_state = getattr(route_obj, "reached_target", None)
    if raw_state is None:
        states = getattr(route_obj, "states", None)
        try:
            raw_state = cast(Any, states)[-1]
        except (TypeError, IndexError):
            return None
    try:
        return state_cell_center_um(state, int(raw_state.x), int(raw_state.y))
    except (AttributeError, TypeError, ValueError):
        return None


def _route_target_angle(
    route_obj: object | None,
) -> int | None:
    if route_obj is None:
        return None
    raw_state = getattr(route_obj, "reached_target", None)
    if raw_state is None:
        states = getattr(route_obj, "states", None)
        try:
            raw_state = cast(Any, states)[-1]
        except (TypeError, IndexError):
            return None
    try:
        return int(raw_state.angle) % 8
    except (AttributeError, TypeError, ValueError):
        return None


class _BumpRoom(TypedDict):
    """What `_bump_room` returns; lengths in um."""

    distance_to_target_um: float
    crossing_half_um: float
    available_um: float
    required_bump_um: float
    satisfies: bool


def _bump_room(
    distance_to_target_um: float, crossing_half_um: float, required_bump_um: float, eps: float
) -> _BumpRoom:
    """The room between a crossing and the target against the room a bump needs (um).

    The available room is the distance less the crossing's half size, at
    least 0; ``satisfies`` says whether it reaches the required room within
    ``eps``. Lengths are rounded to six decimals.
    """

    available_um = max(0.0, distance_to_target_um - crossing_half_um)
    return {
        "distance_to_target_um": round(float(distance_to_target_um), 6),
        "crossing_half_um": round(float(crossing_half_um), 6),
        "available_um": round(float(available_um), 6),
        "required_bump_um": round(float(required_bump_um), 6),
        "satisfies": bool(available_um + eps >= required_bump_um),
    }


def _print_terminal_bump_checks(
    net_label: str, target_text: str, checks: Sequence[Mapping[str, object]]
) -> None:
    """Print the trace lines of one net: its target, then one line per same-axis crossing."""

    _LOGGER.info(
        f"terminal_bump_distance_check {net_label} {target_text} same_axis_crossings={len(checks)}"
    )
    for item in checks:
        _LOGGER.info(
            "terminal_bump_distance_check "
            f"{net_label} "
            f"crossing={item['crossing_um']} "
            f"available_um={item['available_um']} "
            f"required_um={item['required_bump_um']} "
            f"satisfies={item['satisfies']}"
        )


def _record_terminal_bump_distance_check_candidates(
    settings: SessionSettings,
    state: SessionState,
    crossing_points_by_net_id: Mapping[int, list[tuple[float, float]]],
    net_ids: Iterable[int],
) -> None:
    """Record where a terminal bump distance check would become active.

    This is diagnostic-only: the router behavior is unchanged.  The check
    is axis-specific: horizontal target approaches care only about
    physical-port-vs-grid y offset, while vertical target approaches care
    only about physical-port-vs-grid x offset.  If a realized crossing sits
    on that same target axis, a future A* guard must make sure the
    remaining terminal segment is long enough to insert the required bump
    geometry.
    """

    trace_tokens = settings.config.diagnostics.trace_terminal_bump_distance_checks
    trace_all = "*" in trace_tokens
    grid_size = float(state.obstacles.grid.grid_size_um)
    eps = max(1e-6, grid_size * 1e-6)
    axis_eps = max(1e-6, grid_size * 0.25)
    crossing_half_um = float(state.crossing_plan_info.crossing_half_size_cells or 0) * grid_size
    required_bump_um = 4.0 * float(state.kernel.radii.bend_radius_cells) * grid_size

    target_x_offset_nets: list[dict[str, object]] = []
    target_y_offset_nets: list[dict[str, object]] = []
    active_checks: list[dict[str, object]] = []

    for raw_net_id in net_ids:
        net_id = int(raw_net_id)
        record = state.search.bookkeeping.records_by_id.get(net_id)
        job = state.run.route_jobs_by_id.get(net_id)
        if record is None or job is None or record.target_port_center_um is None:
            continue
        target_grid_um = _route_target_grid_center_um(state, record.route_obj)
        if target_grid_um is None:
            continue
        target_port_um = record.target_port_center_um
        target_dx_um = float(target_port_um[0]) - float(target_grid_um[0])
        target_dy_um = float(target_port_um[1]) - float(target_grid_um[1])
        target_angle = _route_target_angle(record.route_obj)
        target_axis = (
            "horizontal"
            if target_angle in (0, 4)
            else "vertical"
            if target_angle in (2, 6)
            else "diagonal"
        )

        net_entry = {
            "net_id": int(net_id),
            "net_name": str(record.net_name),
            "target_port": f"{job.inst2},{job.port2}",
            "target_port_um": [
                round(float(target_port_um[0]), 6),
                round(float(target_port_um[1]), 6),
            ],
            "target_grid_um": [
                round(float(target_grid_um[0]), 6),
                round(float(target_grid_um[1]), 6),
            ],
            "target_dx_um": round(float(target_dx_um), 6),
            "target_dy_um": round(float(target_dy_um), 6),
            "target_angle": None if target_angle is None else int(target_angle),
            "target_axis": target_axis,
        }
        target_x_active = target_axis == "vertical" and abs(target_dx_um) > eps
        target_y_active = target_axis == "horizontal" and abs(target_dy_um) > eps
        if target_x_active:
            target_x_offset_nets.append(net_entry)
        if target_y_active:
            target_y_offset_nets.append(net_entry)
        if not target_x_active and not target_y_active:
            continue

        for crossing_point in crossing_points_by_net_id.get(net_id, []):
            crossing_x = float(crossing_point[0])
            crossing_y = float(crossing_point[1])
            if target_x_active and abs(crossing_x - float(target_grid_um[0])) <= axis_eps:
                active_checks.append(
                    {
                        **net_entry,
                        "axis": "target_x",
                        "crossing_um": [round(crossing_x, 6), round(crossing_y, 6)],
                        **_bump_room(
                            abs(float(target_grid_um[1]) - crossing_y),
                            crossing_half_um,
                            required_bump_um,
                            eps,
                        ),
                    }
                )
            if target_y_active and abs(crossing_y - float(target_grid_um[1])) <= axis_eps:
                active_checks.append(
                    {
                        **net_entry,
                        "axis": "target_y",
                        "crossing_um": [round(crossing_x, 6), round(crossing_y, 6)],
                        **_bump_room(
                            abs(float(target_grid_um[0]) - crossing_x),
                            crossing_half_um,
                            required_bump_um,
                            eps,
                        ),
                    }
                )

        if trace_all or record.net_name in trace_tokens or str(net_id) in trace_tokens:
            _print_terminal_bump_checks(
                f"net={record.net_name} id={net_id}",
                (
                    f"target_port={job.inst2},{job.port2} "
                    f"target_port={target_port_um} target_grid={target_grid_um} "
                    f"target_axis={target_axis} "
                    f"target_dx={target_dx_um:.6f} target_dy={target_dy_um:.6f}"
                ),
                [item for item in active_checks if item["net_id"] == int(net_id)],
            )

    state.crossing_plan_info.terminal_bump_target_x_offset_nets = target_x_offset_nets
    state.crossing_plan_info.terminal_bump_target_x_offset_net_count = len(target_x_offset_nets)
    state.crossing_plan_info.terminal_bump_target_y_offset_nets = target_y_offset_nets
    state.crossing_plan_info.terminal_bump_target_y_offset_net_count = len(target_y_offset_nets)
    failed_checks = [check for check in active_checks if not bool(check.get("satisfies"))]
    state.crossing_plan_info.terminal_bump_distance_checks = active_checks
    state.crossing_plan_info.terminal_bump_distance_check_count = len(active_checks)
    state.crossing_plan_info.terminal_bump_distance_failures = failed_checks
    state.crossing_plan_info.terminal_bump_distance_failure_count = len(failed_checks)


def _crossing_correction_scope_and_clearance(
    state: SessionState, net_id: int, job: RouteJob, record: RoutedNetRecord
) -> tuple[EndpointCorrectionScope, EndpointClearance]:
    """Which ends of a crossing net are corrected, and the cells its correction may use."""
    source_has_fanout_stub = net_id in state.fanout.anchor_source_net_ids
    target_has_fanout_stub = net_id in state.fanout.anchor_target_net_ids
    record_has_fanout_stub = net_id in state.fanout.anchor_net_ids
    _, _, opened_candidate_cells, _, _ = state_openings_for_job(state, job)
    if source_has_fanout_stub:
        opened_candidate_cells.update(
            state.fanout.stub_static_cells_by_spec.get(f"{job.inst1},{job.port1}", set())
        )
    if target_has_fanout_stub:
        opened_candidate_cells.update(
            state.fanout.stub_static_cells_by_spec.get(f"{job.inst2},{job.port2}", set())
        )
    clearance_exempt_cells = clearance_exempt_cells_for_job(state, job)
    scope = EndpointCorrectionScope(
        correct_source=not source_has_fanout_stub,
        # Unlike a source fanout stub (always eagerly, fully
        # pre-stitched to the true port by
        # `_fanout_stubbed_centerline`, so its side never needs
        # further correction), a TARGET fanout stub's own
        # `record.target_port_center_um` is deliberately pointed
        # at the anchor's own exact position, not the true port
        # (see `RouteBookkeeping.record_route`'s
        # `target_port_center_um_override`) -- so the target side
        # of a crossing-aware net always still needs correction
        # too, regardless of whether it has a fanout stub.
        correct_target=True,
        prefer_corrected_baseline=(record_has_fanout_stub and bool(record.corrected_centerline_um)),
    )
    clearance = EndpointClearance(
        opened_cells=opened_candidate_cells,
        exempt_cells=clearance_exempt_cells,
        core_radius_cells=int(state.kernel.radii.core_commit_radius_cells),
    )
    return scope, clearance


def _apply_crossing_aware_endpoint_corrections_for_net_ids(
    settings: SessionSettings,
    state: SessionState,
    net_ids: Iterable[int],
    *,
    record_pipeline_timing: bool = True,
    print_warnings: bool = False,
) -> list[int]:
    if not settings.enable_checked_endpoint_correction or not settings.enable_crossings:
        return []
    crossing_points_by_net_id = _current_crossing_points_by_net_id(settings, state)
    if not crossing_points_by_net_id:
        return []
    requested_net_ids = [int(net_id) for net_id in net_ids]
    _record_terminal_bump_distance_check_candidates(
        settings,
        state,
        crossing_points_by_net_id,
        requested_net_ids,
    )

    t_endpoint_correction_start = timing.pipeline_timer_start(settings)
    failed_net_ids: list[int] = []
    for raw_net_id in requested_net_ids:
        net_id = int(raw_net_id)
        crossing_points = crossing_points_by_net_id.get(net_id, [])
        if not crossing_points:  # noqa: SIM102 (the comment below is the inner condition's reason)
            # A net classified crossing-aware (the crossing plan expected
            # it to cross something) but with zero REALIZED crossing
            # points normally just gets skipped here entirely, on the
            # assumption it will be corrected some other way. That
            # assumption silently breaks for a net whose target has a
            # dense-fanout static stub (`target_has_fanout_stub`):
            # `record.target_port_center_um` was deliberately pointed at
            # the stub anchor's own exact position (not the true port)
            # specifically so THIS correction machinery would reconcile
            # it, but skipping here means nothing ever does.
            # `apply_crossing_aware_endpoint_correction_to_record`
            # already has its own correct, generic handling for empty
            # `crossing_points` (falls back to plain
            # `apply_port_endpoint_corrections`), so only nets that
            # actually need it are let through here; every other net
            # without a realized crossing point is skipped.
            if net_id not in state.fanout.anchor_net_ids:
                continue
        record = state.search.bookkeeping.records_by_id.get(net_id)
        job = state.run.route_jobs_by_id.get(net_id)
        if record is None or job is None:
            continue

        scope, clearance = _crossing_correction_scope_and_clearance(state, net_id, job, record)
        start_s = timing_start(state)
        updated = apply_crossing_aware_endpoint_correction_to_record(
            record,
            router=cast(EndpointCorrectionRouter, state.kernel.router),
            crossing_points=crossing_points,
            setup=EndpointCorrectionSetup(
                realization_grid_spec=state.run.realization_grid_spec,
                route_width_um=float(settings.route_width_um),
                dbu_um=layout_database_unit_um(state.routed_layout),
                allow_unchecked_bumps=False,
                log_failures=print_warnings,
                crossing_plan_info=state.crossing_plan_info.to_dict(),
                diagnostics=settings.config.diagnostics,
            ),
            scope=scope,
            clearance=clearance,
        )
        failed = updated.endpoint_correction_error is not None
        if state.run.collect_timing:
            state.search.timing_buckets["endpoint_correction"].record_elapsed(
                time.perf_counter() - start_s,
                failed=failed,
            )
        if failed:
            failed_net_ids.append(net_id)
        state.search.bookkeeping.records_by_id[net_id] = updated

    if record_pipeline_timing:
        timing.record_pipeline_timing(
            settings,
            state,
            "crossing_endpoint_correction",
            t_endpoint_correction_start,
        )
    return failed_net_ids


def apply_unrestricted_and_fanout_stub_endpoint_corrections_for_net_ids(
    settings: SessionSettings,
    state: SessionState,
    net_ids: Iterable[int],
    *,
    record_pipeline_timing: bool = True,
    print_warnings: bool = False,
) -> list[int]:
    """Pass 1 and pass 2 together: every net in `net_ids` not involved
    in a crossing gets either the unrestricted corrector or the
    fanout-stub-partial corrector, whichever `_classify_net_for_endpoint_correction`
    calls for; a net involved in a crossing is left untouched here (see
    `_apply_all_endpoint_corrections_for_net_ids` below for where that
    net gets handled). Both passes filter by classification themselves,
    so both are called with the same, unfiltered `net_ids` list.

    `reroute.rip_up_and_reroute`, through which the crossing repair of
    `verify_repair.py` and the detour pass of `detour_pass.py` route nets
    again after the first routing, calls this pair for the rerouted nets,
    not the crossing-aware pass.
    """
    net_id_list = [int(net_id) for net_id in net_ids]
    failed_net_ids = list(
        _apply_checked_endpoint_corrections_for_net_ids(
            settings,
            state,
            net_id_list,
            record_pipeline_timing=record_pipeline_timing,
            print_warnings=print_warnings,
        )
    )
    failed_net_ids.extend(
        _apply_checked_fanout_stub_endpoint_corrections_for_net_ids(
            settings,
            state,
            net_id_list,
            record_pipeline_timing=record_pipeline_timing,
            print_warnings=print_warnings,
        )
    )
    return failed_net_ids


def _apply_all_endpoint_corrections_for_net_ids(
    settings: SessionSettings,
    state: SessionState,
    net_ids: Iterable[int],
    *,
    print_warnings: bool = False,
) -> list[int]:
    """The one entry point for endpoint correction, telling the whole
    story top to bottom: every net not involved in a crossing gets the
    unrestricted or fanout-stub-partial corrector (whichever its
    classification calls for -- see `_classify_net_for_endpoint_correction`
    and `apply_unrestricted_and_fanout_stub_endpoint_corrections_for_net_ids`
    above); every net involved in a crossing instead gets the separate,
    checked, per-segment crossing-aware corrector, which either succeeds
    or fails honestly with `RoutedNetRecord.endpoint_correction_error`
    set -- there is no unchecked fallback strategy.

    This function is not used by `reroute.rip_up_and_reroute` (the
    crossing repair and the detour pass), which calls only the first two
    passes (see
    `apply_unrestricted_and_fanout_stub_endpoint_corrections_for_net_ids`).
    """
    net_id_list = [int(net_id) for net_id in net_ids]
    failed_net_ids = apply_unrestricted_and_fanout_stub_endpoint_corrections_for_net_ids(
        settings,
        state,
        net_id_list,
        print_warnings=print_warnings,
    )
    failed_net_ids.extend(
        _apply_crossing_aware_endpoint_corrections_for_net_ids(
            settings,
            state,
            net_id_list,
            print_warnings=print_warnings,
        )
    )
    return failed_net_ids


def append_target_fanout_stubs_after_correction(
    state: SessionState, net_ids: Iterable[int] | None = None
) -> None:
    """Splice each target-anchored net's fixed stub onto its corrected route.

    For every recorded net, or only for those of `net_ids`: a pass that
    routes nets again (`reroute.rip_up_and_reroute`) names the nets it
    recorded anew, because the others carry their stub already.

    `record_route`/`RouteBookkeeping.record_route` pointed any
    target-anchored net's own `target_port_center_um` at the anchor's
    exact position (not the true physical port) specifically so that
    the endpoint-correction pass just run in `finalize_routing_results`
    would resolve the search's grid state to that exact point using
    the same machinery every ordinary port already relies on. Now that
    correction is done, append the fixed, pre-built stub segment
    (already known exactly -- `anchor.stub_centerline_um`, reversed --
    no further correction needed for it) to reach the true port, and
    restore `target_port_center_um` to the true port so downstream
    verification and reporting see the net's real, declared endpoint.
    """
    chosen = None if net_ids is None else {int(net_id) for net_id in net_ids}
    for net_id, record in list(state.search.bookkeeping.records_by_id.items()):
        if chosen is not None and int(net_id) not in chosen:
            continue
        target_spec = f"{record.target.instance},{record.target.port}"
        anchor = state.fanout.anchor_by_port_spec.get(target_spec)
        if anchor is None:
            continue
        centerline = list(record.corrected_centerline_um)
        if len(centerline) < 2:
            continue
        endpoint_entry = state.endpoints.ports_by_spec.get(target_spec)
        if endpoint_entry is None:
            continue
        _inst, _port_name, port = endpoint_entry
        true_port_um = center_of_port_um(port)
        if true_port_um is None:
            continue
        points = list(centerline)
        append_centerline_points(points, [true_port_um])
        new_centerline = compress_centerline(tuple(points))
        if len(new_centerline) < 2:
            continue
        state.search.bookkeeping.records_by_id[net_id] = replace(
            with_centerline(record, new_centerline, layout_database_unit_um(state.routed_layout)),
            target_port_center_um=true_port_um,
        )


def finalize_routing_results(
    settings: SessionSettings,
    state: SessionState,
    route_jobs: list[RouteJob],
    t_astar_start: float,
) -> RoutedRecords:
    """Apply checked endpoint corrections, assemble routed-net records, and print the debug timing breakdown.

    Computes `astar_elapsed_s` from `t_astar_start` (see
    `_finalize_route_jobs_and_static_handoff`'s docstring for why that reading was
    taken before the caller's own precompute work, not at native-dispatch
    time). Applies checked endpoint corrections if `settings.enable_checked_endpoint_correction`,
    assembles `routed_net_records` from `state.search.bookkeeping` and raises
    `RuntimeError` if any duplicate net record was produced, then — only if
    `settings.debug_timing and settings.verbose_route_diagnostics` — prints the per-bucket A*
    timing breakdown. Returns the assembled records and `astar_elapsed_s` for the
    final verification/realization phases.
    """
    astar_elapsed_s = 0.0
    if state.run.collect_timing:
        astar_elapsed_s = time.perf_counter() - t_astar_start

    if settings.enable_checked_endpoint_correction:
        _apply_all_endpoint_corrections_for_net_ids(
            settings,
            state,
            list(state.search.bookkeeping.route_order),
            print_warnings=(
                settings.collect_attempt_diagnostics
                or state.obstacles.diagnostics_enabled
                or settings.verbose_route_diagnostics
            ),
        )
    append_target_fanout_stubs_after_correction(state)

    t_record_assembly_start = timing.pipeline_timer_start(settings)
    routed_net_records = state.search.bookkeeping.ordered_records()
    routed_record_keys = [
        (
            record.net_name,
            record.source.instance,
            record.source.port,
            record.target.instance,
            record.target.port,
        )
        for record in routed_net_records
    ]
    duplicate_record_keys = [key for key, count in Counter(routed_record_keys).items() if count > 1]
    if duplicate_record_keys:
        formatted = ", ".join(
            f"{name}:{src_i},{src_p}->{dst_i},{dst_p}"
            for name, src_i, src_p, dst_i, dst_p in duplicate_record_keys[:8]
        )
        raise RuntimeError(f"Duplicate routed records generated: {formatted}")
    timing.record_pipeline_timing(settings, state, "record_assembly", t_record_assembly_start)

    if settings.debug_timing and settings.verbose_route_diagnostics:
        _LOGGER.info(f"      - A* route-search loop time: {astar_elapsed_s:.4f} s")
        _LOGGER.info(
            "      - Route search stats: "
            f"simple={state.search.simple_route_count}/{len(route_jobs)}, "
            f"expanded_states={state.search.total_expanded_states}, "
            f"repairs={state.search.repair_count}"
        )
        _LOGGER.info("      - A* timing breakdown by operation:")
        # The buckets the kernel produces today (`NativeRouteAttempt.bucket_name`
        # in src/engine/) plus the Python-side endpoint correction.
        for bucket_name in (
            "normal_route",
            "probe_route",
            "braid_ripup",
            "endpoint_correction",
        ):
            bucket = state.search.timing_buckets[bucket_name]
            if bucket.calls == 0:
                continue
            line = (
                f"        {bucket_name}: calls={bucket.calls}, "
                f"ok={bucket.successes}, fail={bucket.failures}, "
                f"time={bucket.elapsed_s:.4f}s"
            )
            has_route_stats = (
                bucket.expanded_states
                or bucket.generated_neighbors
                or bucket.heap_pushes
                or bucket.heap_pops
                or bucket.window_attempts
                or bucket.footprint_checks
                or bucket.dense_grid_build_time_us
                or bucket.max_window_area_cells
                or bucket.full_grid_fallbacks
            )
            if has_route_stats:
                line += (
                    f", expanded={bucket.expanded_states}, "
                    f"generated={bucket.generated_neighbors}, "
                    f"heap_pushes={bucket.heap_pushes}, "
                    f"heap_pops={bucket.heap_pops}, "
                    f"duplicate_skips={bucket.skipped_duplicate_heap_entries}, "
                    f"windows={bucket.window_attempts}, "
                    f"max_window={bucket.max_window_area_cells}, "
                    f"legality_checks={bucket.obstacle_clearance_checks}, "
                    f"footprint_checks={bucket.footprint_checks}, "
                    f"rect_checks={bucket.footprint_rect_checks}, "
                    f"dense_cells={bucket.dense_grid_cells}, "
                    f"dense_build={bucket.dense_grid_build_time_us / 1_000_000.0:.4f}s, "
                    f"search_loop={bucket.search_loop_time_us / 1_000_000.0:.4f}s, "
                    f"obstacle_prepare={bucket.obstacle_map_prepare_time_us / 1_000_000.0:.4f}s, "
                    f"simple_probe={bucket.simple_route_time_us / 1_000_000.0:.4f}s, "
                    f"commit_prepare={bucket.commit_prepare_time_us / 1_000_000.0:.4f}s, "
                    f"commit={bucket.commit_time_us / 1_000_000.0:.4f}s, "
                    f"neighbor_time={bucket.neighbor_generation_time_us / 1_000_000.0:.4f}s, "
                    f"heap_time={bucket.heap_operation_time_us / 1_000_000.0:.4f}s, "
                    f"legality_time={bucket.legality_check_time_us / 1_000_000.0:.4f}s, "
                    f"reconstruction_time={bucket.reconstruction_time_us / 1_000_000.0:.4f}s, "
                    f"full_grid_fallbacks={bucket.full_grid_fallbacks}"
                )
            _LOGGER.info(line)

    return RoutedRecords(routed_net_records, astar_elapsed_s)

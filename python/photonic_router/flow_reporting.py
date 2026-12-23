"""Console reporting helpers for routing_flow.

This module keeps timing and debug-output formatting out of the top-level flow
orchestrator. It should not change routing state.
"""

from __future__ import annotations

import contextlib
import glob
import logging
import os
import secrets
import webbrowser
from collections.abc import Mapping
from pathlib import Path

from gdsfactory.component import Component

from photonic_router.circuits.gds_result import write_file_with_routes
from photonic_router.circuits.reader import is_gds_circuit
from photonic_router.electrical import ElectricalRoutingResult
from photonic_router.gds.gds_write_options import gds_save_options
from photonic_router.records import fallbacks
from photonic_router.records.route_types import (
    RouteRustPipelineResult,
    RouteSearchSummary,
    RustRouteDebugArtifacts,
)
from photonic_router.routing.options import DEFAULT_OUTPUT_DIR

_LOGGER = logging.getLogger(__name__)


def route_attempt_as_dict(record: object) -> dict[str, object]:
    """Return a route attempt record as a new dict.

    Accepts a record with an as_dict() method (RouteAttemptRecord) or a
    dict. Anything else, and a record whose as_dict() does not return a
    dict, gives an empty dict.
    """
    as_dict = getattr(record, "as_dict", None)
    if callable(as_dict):
        result = as_dict()
        if isinstance(result, dict):
            return dict(result)
    if isinstance(record, dict):
        return dict(record)
    return {}


def _route_attempt_float(record: dict[str, object], key: str) -> float:
    value = record.get(key, 0.0)
    try:
        if isinstance(value, (int, float, str, bytes, bytearray)):
            return float(value)
    except (TypeError, ValueError):
        pass
    return 0.0


def _route_attempt_int(record: dict[str, object], key: str) -> int:
    value = record.get(key, 0)
    try:
        if isinstance(value, bool):
            return int(value)
        if isinstance(value, (int, float, str, bytes, bytearray)):
            return int(value)
    except (TypeError, ValueError):
        pass
    return 0


def _route_attempt_duration_s(record: dict[str, object]) -> float:
    route_search_s = _route_attempt_float(record, "route_search_total_time_s")
    if route_search_s > 0.0:
        return route_search_s
    return _route_attempt_float(record, "elapsed_s")


def _format_slowest_route_attempt_lines(
    records: list[dict[str, object]],
    *,
    limit: int = 8,
) -> list[str]:
    timed_records = [record for record in records if _route_attempt_duration_s(record) > 0.0]
    if not timed_records:
        return []

    slowest = sorted(
        timed_records,
        key=_route_attempt_duration_s,
        reverse=True,
    )[: max(1, int(limit))]
    lines: list[str] = []
    for record in slowest:
        elapsed_s = _route_attempt_duration_s(record)
        route_index = _route_attempt_int(record, "route_index")
        attempt_index = _route_attempt_int(record, "attempt_index")
        expanded_states = _route_attempt_int(record, "expanded_states")
        generated_neighbors = _route_attempt_int(record, "generated_neighbors")
        window_attempts = _route_attempt_int(record, "window_attempts")
        dense_grid_cells = _route_attempt_int(record, "dense_grid_cells")
        search_loop_time_s = _route_attempt_float(record, "search_loop_time_s")
        simple_route_time_s = _route_attempt_float(record, "simple_route_time_s")
        commit_time_s = _route_attempt_float(record, "commit_time_s")
        full_grid = bool(record.get("used_full_grid_fallback", False))
        status = "failed" if bool(record.get("failed", False)) else "ok"
        route_kind = "simple" if bool(record.get("used_simple_route", False)) else "astar"
        parts = [
            f"#{attempt_index}",
            f"route[{route_index}]",
            str(record.get("net_name", "<unknown>")),
            str(record.get("bucket_name", "<unknown>")),
            f"{elapsed_s:.4f}s",
            status,
            route_kind,
            f"expanded={expanded_states}",
            f"generated={generated_neighbors}",
            f"windows={window_attempts}",
        ]
        if dense_grid_cells:
            parts.append(f"dense_cells={dense_grid_cells}")
        if search_loop_time_s > 0.0:
            parts.append(f"search_loop={search_loop_time_s:.4f}s")
        if simple_route_time_s > 0.0:
            parts.append(f"simple_probe={simple_route_time_s:.4f}s")
        if commit_time_s > 0.0:
            parts.append(f"commit={commit_time_s:.4f}s")
        if full_grid:
            parts.append("full_grid")
        lines.append("            - " + ", ".join(parts))
    return lines


def _format_slowest_route_net_lines(
    records: list[dict[str, object]],
    *,
    limit: int = 8,
) -> list[str]:
    grouped: dict[tuple[int, str], dict[str, object]] = {}
    for record in records:
        elapsed_s = _route_attempt_duration_s(record)
        if elapsed_s <= 0.0:
            continue
        route_index = _route_attempt_int(record, "route_index")
        net_name = str(record.get("net_name", "<unknown>"))
        key = (route_index, net_name)
        group = grouped.setdefault(
            key,
            {
                "route_index": route_index,
                "net_name": net_name,
                "elapsed_s": 0.0,
                "attempts": 0,
                "failures": 0,
                "expanded_states": 0,
                "generated_neighbors": 0,
                "buckets": set(),
            },
        )
        group["elapsed_s"] = _route_attempt_float(group, "elapsed_s") + elapsed_s
        group["attempts"] = _route_attempt_int(group, "attempts") + 1
        group["failures"] = _route_attempt_int(group, "failures") + int(
            bool(record.get("failed", False))
        )
        group["expanded_states"] = _route_attempt_int(
            group,
            "expanded_states",
        ) + _route_attempt_int(
            record,
            "expanded_states",
        )
        group["generated_neighbors"] = _route_attempt_int(
            group,
            "generated_neighbors",
        ) + _route_attempt_int(
            record,
            "generated_neighbors",
        )
        buckets = group["buckets"]
        if isinstance(buckets, set):
            buckets.add(str(record.get("bucket_name", "<unknown>")))

    if not grouped:
        return []

    slowest = sorted(
        grouped.values(),
        key=lambda group: _route_attempt_float(group, "elapsed_s"),
        reverse=True,
    )[: max(1, int(limit))]
    lines: list[str] = []
    for group in slowest:
        buckets = group.get("buckets", set())
        bucket_text = (
            "/".join(sorted(buckets)) if isinstance(buckets, set) and buckets else "<unknown>"
        )
        parts = [
            f"route[{_route_attempt_int(group, 'route_index')}]",
            str(group["net_name"]),
            f"{_route_attempt_float(group, 'elapsed_s'):.4f}s",
            f"attempts={_route_attempt_int(group, 'attempts')}",
            f"failures={_route_attempt_int(group, 'failures')}",
            f"expanded={_route_attempt_int(group, 'expanded_states')}",
            f"generated={_route_attempt_int(group, 'generated_neighbors')}",
            f"buckets={bucket_text}",
        ]
        lines.append("            - " + ", ".join(parts))
    return lines


def cleanup_debug_artifacts(benchmark_name: str, directory: Path = DEFAULT_OUTPUT_DIR) -> None:
    """Remove stale debug artifacts for a benchmark in `directory` before writing fresh ones."""
    prefix = benchmark_name.lower()
    for pattern in (
        f"static_obstacles/{prefix}_*.svg",
        f"routes/{prefix}_*.svg",
        f"routes/{prefix}_*_diagnostics.txt",
        f"routes/{prefix}_*_FAILED.txt",
        f"crossings/{prefix}_*.json",
        f"crossings/{prefix}_*.txt",
        f"verification/{prefix}_*.json",
        f"electrical/{prefix}_*.svg",
    ):
        for path in directory.glob(pattern):
            with contextlib.suppress(OSError):
                path.unlink()


def report_partial_debug_artifacts(
    benchmark_name: str,
    *,
    debug_svgs_enabled: bool,
    open_in_browser: bool = False,
    directory: Path = DEFAULT_OUTPUT_DIR,
) -> None:
    """Print the debug artifacts that exist in `directory` after a failed run.

    The SVGs are opened in the browser only with `open_in_browser`.
    """
    if not debug_svgs_enabled:
        return
    prefix = benchmark_name.lower()
    build_dir = directory
    obstacle_dir = build_dir / "static_obstacles"
    routes_dir = build_dir / "routes"
    electrical_dir = build_dir / "electrical"
    obstacle_svgs = sorted(obstacle_dir.glob(f"{prefix}_*.svg")) if obstacle_dir.exists() else []
    route_svgs = sorted(routes_dir.glob(f"{prefix}_*.svg")) if routes_dir.exists() else []
    electrical_svgs = (
        sorted(electrical_dir.glob(f"{prefix}_*.svg")) if electrical_dir.exists() else []
    )
    failed_logs = sorted(routes_dir.glob(f"{prefix}_*_FAILED.txt")) if routes_dir.exists() else []

    _LOGGER.info("      - Partial debug artifacts:")
    _LOGGER.info(f"        static obstacle SVGs: {len(obstacle_svgs)}")
    _LOGGER.info(f"        route SVGs: {len(route_svgs)}")
    _LOGGER.info(f"        electrical SVGs: {len(electrical_svgs)}")
    _LOGGER.info(f"        failure logs: {len(failed_logs)}")
    for failed_log in failed_logs:
        _LOGGER.info(f"        failure log: {failed_log}")

    if open_in_browser:
        _open_svgs_in_browser([*obstacle_svgs, *route_svgs, *electrical_svgs])


def _open_svgs_in_browser(svg_paths: list[Path]) -> None:
    """Open each existing SVG in a browser tab (`--open-debug-svgs` only)."""
    try:
        for svg_path in svg_paths:
            if svg_path.exists():
                webbrowser.open_new_tab(svg_path.resolve().as_uri())
    except (OSError, webbrowser.Error) as e:
        _LOGGER.info(f"      - Warning: failed to open the SVGs in the browser: {e}")


def report_optical_timing(
    *,
    route_result: RouteRustPipelineResult,
    route_summary: RouteSearchSummary,
    route_attempt_records: list[dict[str, object]],
    route_time_s: float,
) -> None:
    """Print the detailed optical routing timing report."""
    timings = route_result.pipeline_timings_s
    route_nets_time = float(timings.get("route_nets", 0.0))
    plm_analysis_time = float(timings.get("path_length_analysis", 0.0))
    plm_obstacle_time = float(timings.get("meander_obstacle_map", 0.0))
    plm_planning_time = float(timings.get("meander_planning", 0.0))
    route_endpoint_correction_time = float(timings.get("route_endpoint_correction", 0.0))
    realization_time = float(timings.get("route_realization", 0.0))
    plm_total = plm_analysis_time + plm_obstacle_time + plm_planning_time
    known_substage_time = (
        route_nets_time + route_endpoint_correction_time + plm_total + realization_time
    )
    overhead_time = max(0.0, route_time_s - known_substage_time)
    _LOGGER.info(
        "      - Optical routing stage time "
        f"(net routing + PLM + realization): {route_time_s:.4f} s"
    )
    _LOGGER.info(f"        - net routing phase (obstacles + A* + repairs): {route_nets_time:.4f} s")
    _report_route_nets_subtimings(timings, route_nets_time)
    _LOGGER.info(
        "          route search: "
        f"astar_loop={float(route_summary.astar_elapsed_s):.4f}s, "
        f"attempts={int(route_summary.route_attempts)}, "
        f"failures={int(route_summary.failed_attempts)}, "
        f"simple={int(route_summary.simple_route_count)}/"
        f"{int(route_summary.route_count)}, "
        f"repairs={int(route_summary.repair_count)}"
    )
    endpoint_correction_time_s = float(route_summary.endpoint_correction_time_s)
    if endpoint_correction_time_s > 0.0:
        _LOGGER.info(
            "          endpoint correction: "
            f"time={endpoint_correction_time_s:.4f}s, "
            f"calls={int(route_summary.endpoint_correction_calls)}, "
            f"failures={int(route_summary.endpoint_correction_failures)}"
        )
    _LOGGER.info(
        "          A* counters: "
        f"expanded={int(route_summary.expanded_states)}, "
        f"generated={int(route_summary.generated_neighbors)}, "
        f"heap_pushes={int(route_summary.heap_pushes)}, "
        f"heap_pops={int(route_summary.heap_pops)}, "
        f"footprint_checks={int(route_summary.footprint_checks)}, "
        f"rect_checks={int(route_summary.footprint_rect_checks)}, "
        f"full_grid_fallbacks={int(route_summary.full_grid_fallbacks)}"
    )
    _LOGGER.info(
        "          Crossing hot path: "
        f"no_contact={int(route_summary.crossing_hotpath_no_contact)}, "
        f"contact_checks={int(route_summary.crossing_hotpath_contact_checks)}, "
        f"static_rejects={int(route_summary.crossing_hotpath_static_rejects)}, "
        f"no_owner={int(route_summary.crossing_hotpath_no_owner_contacts)}, "
        f"single_owner={int(route_summary.crossing_hotpath_single_owner_contacts)}, "
        f"multi_owner={int(route_summary.crossing_hotpath_multi_owner_contacts)}, "
        f"candidate_checks={int(route_summary.crossing_candidate_checks)}, "
        f"accepted={int(route_summary.crossing_accepted)}, "
        f"accepted_planned={int(route_summary.crossing_accepted_planned)}, "
        f"accepted_over_budget={int(route_summary.crossing_accepted_over_budget)}"
    )
    _LOGGER.info(
        "          Crossing hot path detail: "
        f"witness_cells={int(route_summary.crossing_hotpath_witness_cells_scanned)}, "
        f"partner_segments={int(route_summary.crossing_hotpath_partner_segment_checks)}, "
        f"bbox_rejects={int(route_summary.crossing_hotpath_partner_segment_bbox_rejects)}, "
        f"intersections={int(route_summary.crossing_hotpath_intersection_hits)}, "
        f"total={float(route_summary.crossing_hotpath_total_time_us) / 1_000_000.0:.4f}s, "
        f"owner_scan={float(route_summary.crossing_hotpath_owner_scan_time_us) / 1_000_000.0:.4f}s, "
        f"segments={float(route_summary.crossing_hotpath_segment_time_us) / 1_000_000.0:.4f}s, "
        f"reservation={float(route_summary.crossing_hotpath_reservation_time_us) / 1_000_000.0:.4f}s"
    )
    _report_astar_timed_ops(route_summary)
    _report_slowest_routes(route_attempt_records)
    if plm_total > 0.0:
        _LOGGER.info(
            "        - path-length matching phase: "
            f"{plm_total:.4f} s "
            f"(analysis={plm_analysis_time:.4f}s, "
            f"meander_obstacles={plm_obstacle_time:.4f}s, "
            f"meander_planning={plm_planning_time:.4f}s)"
        )
    if route_endpoint_correction_time > 0.0:
        _LOGGER.info(
            f"        - route endpoint correction phase: {route_endpoint_correction_time:.4f} s"
        )
    _LOGGER.info(f"        - route realization phase: {realization_time:.4f} s")
    if overhead_time > 1.0e-3:
        _LOGGER.info(f"        - stage overhead/reporting: {overhead_time:.4f} s")


def _report_route_nets_subtimings(timings: Mapping[str, float], route_nets_time: float) -> None:
    route_nets_subtimings = {
        str(name).removeprefix("route_nets."): float(elapsed_s)
        for name, elapsed_s in dict(timings).items()
        if str(name).startswith("route_nets.")
    }
    if not route_nets_subtimings:
        return
    ordered_subtiming_names = (
        "obstacle_map",
        "router_setup",
        "route_job_build",
        "port_opening_prep",
        "port_opening_batch",
        "static_map_handoff",
        "state_opening_precompute",
        "clearance_exempt_batch",
        "batch_job_pack",
        "native_route_batch",
        "batch_result_processing",
        "endpoint_correction_pack",
        "endpoint_correction_native",
        "endpoint_correction_processing",
        "record_assembly",
        "realized_crossing_native_events",
        "realized_crossing_insertion_loss",
        "realized_crossing_verify_intersections",
        "realized_crossing_realized_loss",
        "realized_crossing_refresh_total",
        "photonic_probe_copy",
        "photonic_probe_realize",
        "photonic_probe_crossing_place",
        "photonic_probe_layout_total",
        "photonic_probe_verify",
        "photonic_refresh_total",
        "final_verification_block",
        "direct_realization",
        "debug_artifact_assembly",
    )
    known_route_nets_s = sum(route_nets_subtimings.values())
    parts = [
        f"{name}={route_nets_subtimings[name]:.4f}s"
        for name in ordered_subtiming_names
        if route_nets_subtimings.get(name, 0.0) > 0.0
    ]
    route_nets_other_s = max(0.0, route_nets_time - known_route_nets_s)
    if route_nets_other_s > 1.0e-4:
        parts.append(f"other={route_nets_other_s:.4f}s")
    _LOGGER.info("          route_nets split: " + ", ".join(parts))
    _report_native_repair_timings(route_nets_subtimings)


def _report_native_repair_timings(route_nets_subtimings: dict[str, float]) -> None:
    native_repair_timing_names = (
        "ripup",
        "repair_failed_net_wall",
        "reroute_victims_wall",
        "repair_probe_victim_selection",
    )
    native_repair_timings = {
        name: float(route_nets_subtimings.get(f"native_batch_{name}", 0.0))
        for name in native_repair_timing_names
    }
    native_repair_total_s = sum(native_repair_timings.values())
    if native_repair_total_s <= 0.0:
        return
    native_search_s = float(route_nets_subtimings.get("native_batch_route_search_total", 0.0))
    native_dense_astar_s = float(route_nets_subtimings.get("native_batch_dense_astar", 0.0))
    _LOGGER.info(
        "          native repair profile: "
        f"ripup={native_repair_timings['ripup']:.4f}s, "
        f"current={native_repair_timings['repair_failed_net_wall']:.4f}s, "
        f"victims={native_repair_timings['reroute_victims_wall']:.4f}s, "
        f"selection={native_repair_timings['repair_probe_victim_selection']:.4f}s, "
        f"repair_total={native_repair_total_s:.4f}s, "
        f"native_search={native_search_s:.4f}s, "
        f"dense_astar={native_dense_astar_s:.4f}s"
    )


def _report_astar_timed_ops(route_summary: RouteSearchSummary) -> None:
    _LOGGER.info(
        "          A* timed ops: "
        f"dense_build={float(route_summary.dense_grid_build_time_us) / 1_000_000.0:.4f}s, "
        f"search_loop={float(route_summary.search_loop_time_us) / 1_000_000.0:.4f}s, "
        f"obstacle_prepare={float(route_summary.obstacle_map_prepare_time_us) / 1_000_000.0:.4f}s, "
        f"simple_probe={float(route_summary.simple_route_time_us) / 1_000_000.0:.4f}s, "
        f"commit_prepare={float(route_summary.commit_prepare_time_us) / 1_000_000.0:.4f}s, "
        f"commit={float(route_summary.commit_time_us) / 1_000_000.0:.4f}s, "
        f"neighbor={float(route_summary.neighbor_generation_time_us) / 1_000_000.0:.4f}s, "
        f"heap={float(route_summary.heap_operation_time_us) / 1_000_000.0:.4f}s, "
        f"legality={float(route_summary.legality_check_time_us) / 1_000_000.0:.4f}s, "
        f"reconstruction={float(route_summary.reconstruction_time_us) / 1_000_000.0:.4f}s"
    )
    timed_search_s = float(route_summary.search_loop_time_us) / 1_000_000.0
    measured_inner_s = (
        float(route_summary.neighbor_generation_time_us)
        + float(route_summary.heap_operation_time_us)
        + float(route_summary.legality_check_time_us)
    ) / 1_000_000.0
    route_overhead_s = (
        float(route_summary.obstacle_map_prepare_time_us)
        + float(route_summary.simple_route_time_us)
        + float(route_summary.commit_prepare_time_us)
        + float(route_summary.commit_time_us)
    ) / 1_000_000.0
    if timed_search_s > 0.0:
        _LOGGER.info(
            "          A* loop attribution: "
            f"measured_inner={measured_inner_s:.4f}s, "
            f"other={max(0.0, timed_search_s - measured_inner_s):.4f}s, "
            f"route_overhead={route_overhead_s:.4f}s"
        )


def _report_slowest_routes(route_attempt_records: list[dict[str, object]]) -> None:
    slowest_net_lines = _format_slowest_route_net_lines(
        route_attempt_records,
        limit=8,
    )
    if slowest_net_lines:
        _LOGGER.info("          slowest route nets:")
        for line in slowest_net_lines:
            _LOGGER.info(line)
    slowest_attempt_lines = _format_slowest_route_attempt_lines(
        route_attempt_records,
        limit=8,
    )
    if slowest_attempt_lines:
        _LOGGER.info("          slowest route attempts:")
        for line in slowest_attempt_lines:
            _LOGGER.info(line)


def report_debug_svgs(
    *,
    debug_artifacts: RustRouteDebugArtifacts,
    electrical_result: ElectricalRoutingResult | None,
    debug_route_indices: set[int] | None,
    open_in_browser: bool = False,
) -> None:
    """Report the written debug SVGs.

    They are opened in the default browser only with `open_in_browser`: a
    large circuit writes hundreds of files of several megabytes each, and
    that many tabs exhaust the memory of a workstation.
    """
    if debug_artifacts.obstacle_svg is not None:
        _LOGGER.info(f"      - Obstacle SVG: {debug_artifacts.obstacle_svg}")
    if debug_route_indices is None:
        if debug_artifacts.route_svgs:
            _LOGGER.info(f"      - Route SVGs: {len(debug_artifacts.route_svgs)} files")
    else:
        selected = _format_debug_route_indices(debug_route_indices)
        _LOGGER.info(
            f"      - Route SVGs: {len(debug_artifacts.route_svgs)} "
            f"selected file(s), route indices: {selected}"
        )

    svgs: list[object] = []
    if debug_artifacts.obstacle_svg is not None:
        svgs.append(debug_artifacts.obstacle_svg)
    svgs.extend(debug_artifacts.route_svgs or ())
    if electrical_result is not None:
        svgs.extend(electrical_result.debug_artifacts.values())
    if open_in_browser:
        _open_svgs_in_browser([Path(str(svg)) for svg in svgs])


def routed_gds_file(benchmark_name: str, directory: Path = DEFAULT_OUTPUT_DIR) -> Path:
    """The file a run that writes into `directory` writes its routed layout to."""
    return directory / f"routed_{benchmark_name}.gds"


def write_or_show_routed_layout(
    *,
    benchmark_name: str,
    routed_layout: Component,
    show_klayout: bool,
    circuit_file: Path | None = None,
    directory: Path = DEFAULT_OUTPUT_DIR,
) -> Path | None:
    """Show the final layout in KLayout or write the benchmark GDS.

    Returns the file that was written, None when the layout was shown.

    A circuit read from a GDS is written as that file with the routes
    added (`circuits/gds_result.py`), so that the cells of the file stand
    in the result as they were given. When that cannot be, the routed
    layout itself is written: the fallback `output.flat_copies`.

    The file is whole or is not there: the layout is written into
    `unfinished_file_of` beside it and moved to its name at the end. A
    write that fails leaves the file of an earlier run as it was. A
    process that is ended while it writes leaves that neighbouring file
    behind (`unfinished_routed_<name>_<process>_<random>.gds`). The run
    removes nothing; who started the process can (`unfinished_files_of`),
    and the local page does for the runs it ended.
    """
    if show_klayout:
        try:
            _LOGGER.info("      - Opening routed layout in KLayout...")
            routed_layout.show()
        except (OSError, RuntimeError, ValueError) as e:
            _LOGGER.info(f"      - Warning: failed to open layout in KLayout: {e}")
        return None

    _LOGGER.info("      - Write GDS...")
    out_file = routed_gds_file(benchmark_name, directory)
    out_file.parent.mkdir(parents=True, exist_ok=True)
    # Written beside its place and moved there when it is whole: a run that is ended
    # while it writes leaves the file of the run before as it was, or none, never a half.
    unfinished = unfinished_file_of(out_file)
    try:
        _write_layout(routed_layout, unfinished, out_file, circuit_file)
        unfinished.replace(out_file)
    finally:
        unfinished.unlink(missing_ok=True)
    return out_file


def unfinished_file_of(out_file: Path) -> Path:
    """A file to write a layout into before it is moved to `out_file`; another with every call.

    In the same directory, so that the move is one step of the file
    system, and with the ending of `out_file`, which says the format.
    Its name holds the process and a random part: two runs that write the
    same name into one directory, in two processes or in two threads,
    each write a file of their own, and the layout under the name is the
    whole one of the run that moved last. It begins with `unfinished_`:
    a search for the layouts of a directory (`routed_*.gds`, as the
    scripts under `scripts/results/` do it) does not find one that a
    killed process left behind.
    """
    own = f"{os.getpid()}_{secrets.token_hex(4)}"
    return out_file.with_name(f"unfinished_{out_file.stem}_{own}{out_file.suffix}")


def unfinished_files_of(out_file: Path, process: int) -> list[Path]:
    """The files `unfinished_file_of(out_file)` named in the process `process` that are there.

    For the one who started that process and saw it end: a process that
    was ended while it wrote leaves its file behind, and only its starter
    knows that nothing writes into it any more.
    """
    pattern = f"unfinished_{glob.escape(out_file.stem)}_{process}_????????{out_file.suffix}"
    return sorted(out_file.parent.glob(pattern))


def _write_layout(
    routed_layout: Component, into: Path, out_file: Path, circuit_file: Path | None
) -> None:
    """Write the routed layout into `into`; `out_file` is the name the messages give it."""
    if circuit_file is not None and is_gds_circuit(circuit_file):
        if write_file_with_routes(circuit_file, routed_layout, into):
            return
        fallbacks.take("output.flat_copies")
        _LOGGER.warning(
            f"{circuit_file}: the file could not be written with the routes added (the "
            "routed layout does not hold one copy for each instance of the file at its "
            "place, the file changed, its database unit is no whole fraction of the "
            f"routed layout's, or the router added an array), so {out_file} holds flat "
            "copies of the cells in place of the cells of the file"
        )
    routed_layout.write_gds(into, save_options=gds_save_options())


def _format_debug_route_indices(indices: set[int]) -> str:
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

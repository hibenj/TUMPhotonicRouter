"""The photonic routing flow: two entry points over the stage modules.

`route_benchmark(config, options)` reads the circuit named in
`options.loading` (`photonic_router.circuits`) and hands it to
`route_circuit(circuit, config, options)`, which runs every stage after
the load:

1. Translate the schematic to an unrouted layout
2. Optionally place topology-derived crossing grids (the tile router)
3. Route the optical nets with the Rust router backend
4. Verify, report path-length matching, optionally route heater metal
5. Write (or show) the routed layout; a run with path-length matching reads
   the written file back and checks it (`flow_gds_check`)

Both take the two objects the flow is configured with and nothing else: the
`RoutingConfig` (the router's own settings) and the `FlowOptions`
(the flow-level choices, `photonic_router.flow_options`). Neither reads the
process environment and neither knows about a command line - the command line
is `photonic_router.cli`, which builds both objects and calls
`route_benchmark`.
"""

from __future__ import annotations

import logging
import time
import traceback
import warnings
from collections.abc import Mapping
from dataclasses import dataclass, fields, replace
from pathlib import Path

from gdsfactory.component import Component
from gdsfactory.schematic import Schematic

from photonic_router.circuits import (
    Circuit,
    CircuitError,
    find_circuit,
    is_gds_circuit,
    read_circuit,
)
from photonic_router.circuits.description import entries, short_report
from photonic_router.config import RoutingConfig
from photonic_router.crossings.crossing_modes import is_guided_mode
from photonic_router.electrical import ElectricalRoutingResult
from photonic_router.flow_config import (
    build_static_obstacle_config,
    debug_artifact_routing_options,
    parse_debug_svg_selector,
    resolve_legacy_display_options,
)
from photonic_router.flow_electrical import run_electrical_routing_step
from photonic_router.flow_gds_check import (
    ENDED_BEFORE_THE_GDS,
    WrittenFile,
    check_written_gds,
    report_gds_not_checked,
)
from photonic_router.flow_optical import (
    OpticalRoutingStageResult,
    OpticalStageInputs,
    build_optical_routing_stage_config,
    run_photonic_routing_stage,
)
from photonic_router.flow_options import (
    FlowOptions,
    LoadingOptions,
)
from photonic_router.flow_plm import (
    attach_and_report_path_length_matching,
    forget_failed_matching_report,
    report_failed_path_length_matching,
)
from photonic_router.flow_reporting import (
    cleanup_debug_artifacts,
    report_debug_svgs,
    write_or_show_routed_layout,
)
from photonic_router.flow_stats import (
    FlowRun,
    RoutingFlowStats,
    format_flow_summary_line,
    populate_route_stats,
    record_initial_route_stats,
)
from photonic_router.flow_verification import (
    FinalCheckSettings,
    verify_and_attach_photonic_reports,
)
from photonic_router.gds.route_overview_svg import (
    layout_overview_shapes,
    realized_extra_um_by_net,
    write_routes_overview_svg,
)
from photonic_router.logic_checks.stages import verify_stages
from photonic_router.placement_analysis import PlacementAnalysis, analyze_placement
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.records import fallbacks
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.records.route_order import default_net_order
from photonic_router.routing import stage_observer
from photonic_router.routing.options import (
    CrossingOptions,
    PortAccessOptions,
    RealizationOptions,
    SessionOptions,
)
from photonic_router.routing.products import LoadedDesign
from photonic_router.run_result import (
    RunEnd,
    RunNotInOrderError,
    RunResult,
    end_of_error,
    result_of_run,
    result_without_a_run,
)
from photonic_router.static_obstacle_builder import StaticObstacleMapConfig


@dataclass(frozen=True)
class _SchematicLink:
    """One link of the benchmark's netlist, as the instances it joins (for the depth)."""

    inst1: str
    inst2: str


def _depth_by_node_from_schematic(schematic: Schematic) -> dict[str, int]:
    """Instance depth (hops from a true source) on the benchmark's own
    netlist, before any splitting by the tile router."""
    from photonic_router.records.route_order import depth_by_node_from_jobs

    jobs = []
    for bundle in schematic.netlist.routes.values():
        for port1_spec, port2_spec in bundle.links.items():
            inst1 = str(port1_spec).split(",")[0]
            inst2 = str(port2_spec).split(",")[0]
            jobs.append(_SchematicLink(inst1=inst1, inst2=inst2))
    return depth_by_node_from_jobs(jobs)


def _component_bbox_um(component: Component) -> tuple[float, float, float, float]:
    """A gdsfactory component's bounding box as (xmin, ymin, xmax, ymax) in um."""
    box = component.bbox()
    return (float(box.left), float(box.bottom), float(box.right), float(box.top))


def _what_matching_lacks(circuit: Circuit) -> str:
    """The message that ends a run with matching on for a circuit whose tables have gaps."""
    lines = "\n\n".join(circuit.missing_for_matching)
    return (
        f"the path-length matching of '{circuit.name}' needs "
        f"{entries(len(circuit.missing_for_matching))} that neither the GDS nor its `.toml` "
        f"holds. Add what follows to '{circuit.toml_file}' with a value for each `?`, or "
        f"route without matching (--path-length-matching false):\n\n{lines}"
    )


def _load_benchmark_stage(
    *,
    benchmark_name: str,
    source: str,
    total_steps: int,
    stats: RoutingFlowStats | None,
    debug_meanders: bool,
) -> Circuit:
    """Read the circuit and record the load-stage stats/output."""
    step_load_start = time.perf_counter()
    _LOGGER.info(f"\n[1/{total_steps}] Loading benchmark: {benchmark_name}...")
    circuit = read_circuit(source)
    schematic = circuit.schematic
    for line in short_report(circuit):
        _LOGGER.info(f"      - {line}")
    for warning in circuit.warnings:
        _LOGGER.warning(f"      - {warning}")
    step_load_end = time.perf_counter()
    if stats is not None:
        stats.instance_count = len(schematic.netlist.instances)
        stats.net_count = len(schematic.netlist.routes)
        stats.step_times_s["load_benchmark"] = step_load_end - step_load_start
    _LOGGER.info("      \u2713 Schematic loaded")
    _LOGGER.info(f"      - Load time: {step_load_end - step_load_start:.4f} s")
    if debug_meanders:
        _LOGGER.info(f"      - Instances: {list(schematic.netlist.instances.keys())}")
        _LOGGER.info(f"      - Placements: {list(schematic.placements.keys())}")
    else:
        _LOGGER.info(f"      - Instances: {len(schematic.netlist.instances)}")
        _LOGGER.info(f"      - Placements: {len(schematic.placements)}")
    return circuit


def _layout_from_schematic_stage(
    *,
    schematic: Schematic,
    total_steps: int,
    stats: RoutingFlowStats | None,
    debug_timing: bool,
) -> Component:
    """Translate the schematic to an unrouted layout and report layout metadata."""
    step_layout_start = time.perf_counter()
    _LOGGER.info(f"\n[2/{total_steps}] Translating schematic to layout...")
    unrouted_layout = layout_from_schematic(schematic)
    step_layout_end = time.perf_counter()
    if stats is not None:
        stats.step_times_s["layout_from_schematic"] = step_layout_end - step_layout_start
    _LOGGER.info(f"      \u2713 Layout generated: {unrouted_layout.name}")
    bbox = unrouted_layout.bbox
    _LOGGER.info(f"      - Bounding box: {bbox() if callable(bbox) else bbox}")
    if debug_timing:
        _LOGGER.info(f"      - Translation time: {step_layout_end - step_layout_start:.4f} s")
    return unrouted_layout


def _placement_analysis_stage(
    *,
    schematic: Schematic,
    unrouted_layout: Component,
    total_steps: int,
    stats: RoutingFlowStats | None,
    design: str = "placed design",
) -> tuple[PlacementAnalysis, float]:
    """Analyse a placed design once; the stages below read the result (`placement_analysis.py`).

    Returns the analysis and the seconds it took.
    """
    _LOGGER.info(f"\n[2a/{total_steps}] Analysing the {design}...")
    t_start = time.perf_counter()
    analysis = analyze_placement(schematic, unrouted_layout)
    elapsed = time.perf_counter() - t_start
    if stats is not None:
        stats.step_times_s["placement_analysis"] = (
            stats.step_times_s.get("placement_analysis", 0.0) + elapsed
        )
    lines = [analysis.summary(), analysis.passage_summary()]
    _LOGGER.info("\n".join(f"      - {line}" for line in lines if line is not None))
    return analysis, elapsed


def _print_flow_header(benchmark_name: str) -> None:
    _LOGGER.info(f"\n{'=' * 60}")
    _LOGGER.info(f"Routing Flow: {benchmark_name}")
    _LOGGER.info(f"{'=' * 60}")


def _print_flow_footer(summary_line: str) -> None:
    _LOGGER.info(summary_line)
    _LOGGER.info(f"\n{'=' * 60}\n")


_LOGGER = logging.getLogger(__name__)

#: start of the warning a run logs when the tile router is asked for on a design
#: that is not band-layered and the standard router routes it instead
STANDARD_ROUTER_FALLBACK = "fallback to the standard router"


def _standard_router_fallback(analysis: PlacementAnalysis) -> bool:
    """Whether a run with pre-placed crossing grids routes with the standard router instead.

    Pre-placed crossing grids need a band-layered design: every net
    confined to the band between two adjacent component columns. A design
    with nets outside that model (the path-length-matching benchmarks, a
    Clements mesh) is routed with the standard router, as
    `--configuration discover` routes it, and the run says so in a warning
    (owner, 2026-11-22: `guided` and `tiles` are meant for the Benes and
    ADEPT designs). The analysis is read for this question only; the
    standard router gets no plan.
    """
    demand = analysis.crossing_demand
    if not demand.outside:
        return False
    reasons = ", ".join(
        f"{reason}: {len(nets)}" for reason, nets in sorted(demand.outside_by_reason().items())
    )
    _LOGGER.warning(
        "%s: pre-placed crossing grids need a band-layered design, this one has "
        "%d net(s) outside the band model (%s); no crossing grid is placed",
        STANDARD_ROUTER_FALLBACK,
        len(demand.outside),
        reasons,
    )
    fallbacks.take("flow.standard_router")
    return True


def _preplaced_crossing_grids_stage(
    *,
    design: LoadedDesign,
    analysis: PlacementAnalysis,
    analysis_seconds: float,
    total_steps: int,
    stats: RoutingFlowStats | None,
    router_probe_options: SessionOptions | None = None,
    config: RoutingConfig,
) -> tuple[Schematic, Component, dict[str, object], frozenset[str], frozenset[str] | None]:
    """Replace the schematic/layout with the crossing-grid-derived pair.

    The fourth element names the nets of layers without a feasible pre-placed
    structure; the flow routes them with the guided crossing search. The
    fifth element is the dense-fanout-instance set the stage computed for its
    own static-fanout probe (`None` when none), which `route_circuit`
    folds into the routing-stage config so the actual routing run's fan-out
    access agrees with the probe's.

    Every interstage crossing of the benchmark comes from its placement
    (`analysis.crossing_demand`, the band demand), is realized as a pre-wired
    crossing grid instance placed in the layer's free band, and the interstage nets are split into
    crossing-free stubs. Downstream stages see an ordinary schematic and
    layout.

    The stage needs a band-layered design: every net confined to the band
    between two adjacent component columns. A design with nets outside that
    model (`CrossingDemand.require_band_layered`) is refused here with the
    nets and reasons, before anything is placed. `_route_circuit` does
    not get here with such a design: it routes it with the standard router
    (`_standard_router_fallback`).
    """
    from photonic_router.crossings.preplaced_crossing_grids import (
        derive_preplaced_crossing_layout,
        preplaced_crossing_grid_metrics,
    )

    _LOGGER.info(f"\n[2b/{total_steps}] Placing placement-derived crossing grids...")
    t_start = time.perf_counter()
    demand = analysis.crossing_demand
    try:
        demand.require_band_layered()
    except ValueError as exc:
        raise RuntimeError(
            f"pre-placed crossing grids need a band-layered design: {exc}; "
            "route with --crossing-mode discover or guided"
        ) from exc
    derived = derive_preplaced_crossing_layout(
        design.schematic,
        design.unrouted_layout,
        demand.stage_schedule(),
        router_probe_options=router_probe_options,
        config=config.crossing_grid,
    )
    metrics = preplaced_crossing_grid_metrics(derived)
    if derived.placed_crossing_count != derived.expected_crossing_count:
        raise RuntimeError(
            "pre-placed crossing grids realized "
            f"{derived.placed_crossing_count} crossing component(s) but the topology "
            f"expects {derived.expected_crossing_count}"
        )
    # The reported build time (`preplaced_build_s` of the result tables) has
    # always included the demand the tiles are placed from.
    elapsed = time.perf_counter() - t_start + analysis_seconds
    if stats is not None:
        stats.step_times_s["preplaced_crossing_grids"] = elapsed
    _LOGGER.info(
        f"      - Grids: {metrics['grid_count']} placed, "
        f"{metrics['crossing_component_count']} crossing component(s) "
        f"(topology expects {metrics['expected_crossing_count']}), "
        f"{metrics['split_net_count']} interstage net(s) split into stubs; "
        f"{len(derived.schematic.netlist.routes)} route(s) to route ({elapsed:.2f}s)"
    )
    return (
        derived.schematic,
        derived.unrouted_layout,
        {"preplaced_crossing_grids": metrics},
        frozenset(derived.router_fallback_net_names),
        derived.dense_fanout_instances,
    )


def _run(
    config: RoutingConfig, options: FlowOptions
) -> tuple[RunResult, Component | None, Exception | None]:
    """One run: its result, and the layout and the error themselves for a caller in this process.

    This is the human entry point underneath the command line (D6): the flow
    header, the benchmark load, the flow timer and the footer, with every
    routing stage in `route_circuit`. A run that ends by an error ends
    here, and so does one that never began because its circuit could not
    be read (no such module, a circuit file that raises): for that one
    no SUMMARY line is printed, by its name as by its path, and the
    result holds the fields of a line no stage filled. The error is handed on,
    as text in the result and as itself beside it; nothing is swallowed.
    That is the second `except Exception` of the package, beside
    `cli.run_as_program` (rule 4.9 of `docs/standards/CODING.md` names
    both). `KeyboardInterrupt` and `SystemExit` are not caught; the
    SUMMARY line is printed before they go on.

    The collector in `options.stats` is set back to an empty one first:
    one that was used for a run before says nothing of that run in this
    one.
    """
    benchmark_name = options.loading.benchmark_name
    # Every run ends with the SUMMARY line, so every run has a stats
    # record; per-route collection stays behind `collect_route_stats`.
    stats = options.stats.stats or RoutingFlowStats()
    unused = RoutingFlowStats()
    for item in fields(RoutingFlowStats):
        setattr(stats, item.name, getattr(unused, item.name))
    options = replace(options, stats=replace(options.stats, stats=stats))
    debug_svgs, _show_klayout = resolve_legacy_display_options(
        debug_svgs=options.debug.debug_svgs,
        show_klayout=options.output.show_klayout,
        show_unrouted=options.output.show_unrouted,
        show_routed=options.output.show_routed,
        show_debug_svgs=options.debug.show_debug_svgs,
        show_static_obstacles_svg=options.debug.show_static_obstacles_svg,
    )
    debug_svgs_enabled, _debug_route_indices = parse_debug_svg_selector(debug_svgs)
    total_steps = 4 if options.electrical.enable_electrical_routing else 3

    _print_flow_header(benchmark_name)

    stats.benchmark_name = benchmark_name
    stats.path_length_matching_requested = options.path_length.enable_path_length_matching
    stats.electrical_routing_requested = options.electrical.enable_electrical_routing

    t_flow_start = time.perf_counter()

    if debug_svgs_enabled:
        cleanup_debug_artifacts(benchmark_name, options.output.directory)

    routed_layout: Component | None = None
    error: Exception | None = None
    # a run begins when its circuit is read; before that there is no SUMMARY line
    began = False
    try:
        circuit = _load_benchmark_stage(
            benchmark_name=benchmark_name,
            source=options.loading.source,
            total_steps=total_steps,
            stats=stats,
            debug_meanders=options.debug.debug_meanders,
        )
        began = True
        routed_layout = route_circuit(circuit, config, options)
        if options.debug.debug_timing:
            total = time.perf_counter() - t_flow_start
            _LOGGER.info(f"\nTiming summary for {benchmark_name}:\n  total: {total:.4f} s")
    except Exception as raised:  # noqa: BLE001 (handed on, not swallowed; see the docstring)
        stats.run_failed = True
        error = raised
    except BaseException:
        # an interrupt: a run that began still ends with its SUMMARY line
        stats.run_failed = True
        stats.total_time_s = float(time.perf_counter() - t_flow_start)
        if began:
            _print_flow_footer(format_flow_summary_line(stats))
        raise
    stats.total_time_s = float(time.perf_counter() - t_flow_start)
    result = result_of_run(stats, error=error)
    # Every run ends with the SUMMARY line, a failed one too: the stages
    # that did not run print `-` (merge review 2026-10-05).
    if began:
        _print_flow_footer(result.summary_line)
    try:
        return result, routed_layout, error
    finally:
        # The traceback of the error holds this frame, and this frame (and
        # through it the one of the caller) would hold the error: without
        # this the session of a failed run lives until the next collection
        # of cycles.
        del error


def _say(error: Exception) -> None:
    """Log the error a run ended by, for a caller that gets it as a value and prints nothing.

    One line as the command line writes it; for a defect the traceback
    first, as text: a log record that a handler keeps holds no frame of
    the run.
    """
    if end_of_error(error) is RunEnd.DEFECT:
        first_line = next(iter(str(error).splitlines()), "")
        _LOGGER.error("".join(traceback.format_exception(error)).rstrip())
        _LOGGER.error(f"internal error: {type(error).__name__}: {first_line}")
    else:
        _LOGGER.error(f"error: {error}")


def run_benchmark(config: RoutingConfig, options: FlowOptions) -> RunResult:
    """Load the benchmark named in `options.loading`, route it and say how the run ended.

    Returns for every run, also for one that ended by an error (a circuit
    that cannot be read, a net without a route, a defect): the end and the
    text of the error are in the result (`run_result.RunResult`), and the
    error is logged in one line, a defect with its traceback. Raises
    nothing of a run; `KeyboardInterrupt` and `SystemExit` go through.
    """
    result, _layout, error = _run(config, options)
    try:
        if error is not None:
            _say(error)
        return result
    finally:
        # as in `_run`: the frames of the error lead back to this one
        del error


def route_benchmark(config: RoutingConfig, options: FlowOptions) -> Component:
    """Load the benchmark named in `options.loading`, route it and return the layout.

    The same run as `run_benchmark`, for a caller that wants the layout of
    a run in order and an error for every other run.

    Raises:
        RunNotInOrderError: the run finished without an error and its
            verdict is `ok=no`; raised after the SUMMARY line and the GDS,
            and it carries the layout.
        Exception: the error that ended the run, as it was raised.
    """
    result, routed_layout, error = _run(config, options)
    if error is not None:
        raise error
    if routed_layout is None:
        raise AssertionError("a run without an error has a layout")
    if result.not_in_order:
        raise RunNotInOrderError(result.not_in_order_message(), routed_layout=routed_layout)
    return routed_layout


def _settings_of_file(
    path: str | Path, config: RoutingConfig | None, options: FlowOptions | None, *, stacklevel: int
) -> tuple[RoutingConfig, FlowOptions]:
    """The configuration and the options the circuit in the file `path` is routed with.

    `config` and `options` default to `RoutingConfig()` and `FlowOptions()`.
    The `[flags]` and `[config]` of a `.toml` beside the file are the
    command line's and are not applied here: a `UserWarning` names them,
    raised `stacklevel` frames above this one.

    Raises:
        CircuitError: there is no such file, or it is not a circuit.
    """
    found = find_circuit(str(path))
    if found.flags or found.settings:
        warnings.warn(
            f"the .toml beside '{path}' is not applied in a call from Python; the command line "
            f"would apply flags: {', '.join(found.flags) or 'none'}; "
            f"settings: {', '.join(found.settings) or 'none'}",
            UserWarning,
            stacklevel=stacklevel,
        )
    loading = LoadingOptions(benchmark_name=found.name, circuit_file=found.file)
    return config or RoutingConfig(), replace(options or FlowOptions(), loading=loading)


def run_file(
    path: str | Path, config: RoutingConfig | None = None, options: FlowOptions | None = None
) -> RunResult:
    """Route the circuit in the file `path`, write `build/routed_<name>.gds`, say how the run ended.

    The call from Python that returns in every case: the result holds the
    verdict, the written file and, for a run that ended by an error, its
    end and the text of the error (`run_result.RunResult`). A file that is
    not there or is not a circuit is such an end too (`WRONG_INPUT`), with
    no run begun and no SUMMARY line printed. What is raised is a wrong
    call, not a run.
    """
    try:
        config, options = _settings_of_file(path, config, options, stacklevel=3)
    except CircuitError as unreadable:
        _say(unreadable)
        return result_without_a_run(Path(str(path)).stem, unreadable)
    return run_benchmark(config, options)


def route_file(
    path: str | Path, config: RoutingConfig | None = None, options: FlowOptions | None = None
) -> Component:
    """Route the circuit in the file `path` and write `build/routed_<name>.gds`.

    The same run as `run_file`, for a caller that wants the layout of a
    run in order and an error for every other run.

    Raises:
        CircuitError: there is no such file, or it is not a circuit.
        RunNotInOrderError: as `route_benchmark`.
        Exception: the error that ended the run, as it was raised.
    """
    config, options = _settings_of_file(path, config, options, stacklevel=3)
    return route_benchmark(config, options)


def _check_grids_stand_alone(*, crossing_mode: str, enable_crossings: bool) -> None:
    """Refuse pre-placed crossing grids together with another way of crossing.

    Raises:
        ValueError: the guided mode or the crossing-aware search is on as well.
    """
    if is_guided_mode(crossing_mode):
        raise ValueError(
            "preplaced_crossing_grids (the tile router) and crossing_mode "
            "'guided' (the guided router) are alternatives; "
            "run exactly one of discover / guided / preplaced grids."
        )
    if enable_crossings:
        raise ValueError(
            "preplaced_crossing_grids and enable_crossings are mutually exclusive: "
            "pre-placed grids resolve every crossing before routing, so the router "
            "must run with crossings disabled."
        )


@dataclass(frozen=True)
class _CrossingSetup:
    """What the stages before the search settle about crossings, and the design they leave."""

    #: the design to route: the benchmark's, or the one with crossing tiles
    schematic: Schematic
    unrouted_layout: Component
    #: the configuration with what the crossing-grid stage folds into it
    config: RoutingConfig
    enable_crossings: bool
    crossing_mode: str
    net_order: str
    net_order_depth_by_node: dict[str, int] | None
    #: metadata of the pre-placed grids for the reports, if grids were placed
    report_metadata: Mapping[str, object] | None
    #: the nets the guided search is restricted to in a mixed run
    guidance_net_names: frozenset[str] | None
    #: the crossing plan for the guided search; `discover` gets none
    placement_analysis: PlacementAnalysis | None


def _crossing_setup(
    schematic: Schematic,
    unrouted_layout: Component,
    config: RoutingConfig,
    options: FlowOptions,
    *,
    total_steps: int,
    obstacle_config: StaticObstacleMapConfig,
) -> _CrossingSetup:
    """Settle the crossing configuration of a run and build the design it routes.

    The three variants are alternatives: `discover` (no plan), the guided
    search (a plan from the placement analysis) and
    pre-placed crossing grids, which replace the design by one with
    crossing tiles and hand the layers no structure fits back to the
    guided search. A design that is not band-layered is routed by the
    standard router instead of with grids.

    Raises:
        ValueError: pre-placed grids were asked for together with the
            guided mode or with crossings enabled.
    """
    optical = options.optical
    obstacles = options.obstacles
    stats = options.stats.stats
    # The stages below negotiate the crossing configuration between them, so
    # these four start as the option values and are then rebound.
    enable_crossings = options.crossings_enabled()
    crossing_mode = optical.crossing_mode
    preplaced_crossing_grids = options.preplaced_grids.preplaced_crossing_grids
    original_analysis: PlacementAnalysis | None = None
    original_analysis_seconds = 0.0
    if preplaced_crossing_grids:
        _check_grids_stand_alone(crossing_mode=crossing_mode, enable_crossings=enable_crossings)
        original_analysis, original_analysis_seconds = _placement_analysis_stage(
            schematic=schematic,
            unrouted_layout=unrouted_layout,
            total_steps=total_steps,
            stats=stats,
        )
        if _standard_router_fallback(original_analysis):
            preplaced_crossing_grids = False
            enable_crossings = options.preplaced_grids.standard_router_crossings
    net_order = optical.net_order
    if net_order is None:
        net_order = default_net_order(
            preplaced_crossing_grids=preplaced_crossing_grids,
            guided=bool(enable_crossings) and is_guided_mode(crossing_mode),
        )
    if preplaced_crossing_grids:  # noqa: SIM102 (the comment below is the inner condition's reason)
        # The tile router (2026-09-17, multiportmmi_128x128): the fan-in /
        # fan-out nets of dense multi-port instances route without the
        # long-straight congestion penalty so that their lanes can pack in
        # parallel; every other net keeps the benchmark's weight. Part of the
        # configuration since the ADEPT 128x128 run that only converged this
        # way; `--set search.long_straight_exempt_dense_fanout=false` keeps
        # the old behaviour.
        if config.search.long_straight_exempt_dense_fanout is None:
            config = replace(
                config,
                search=replace(config.search, long_straight_exempt_dense_fanout=True),
            )
    # The tile router splits nets into tile stubs; keep the net order's depth
    # layers those of the original netlist (see `SearchOptions.net_order_depth_by_node`).
    net_order_depth_by_node: dict[str, int] | None = (
        _depth_by_node_from_schematic(schematic) if preplaced_crossing_grids else None
    )
    report_metadata: Mapping[str, object] | None = None
    crossing_guidance_net_names: frozenset[str] | None = None
    if preplaced_crossing_grids and original_analysis is not None:
        (
            schematic,
            unrouted_layout,
            report_metadata,
            crossing_guidance_net_names,
            dense_fanout_instances,
        ) = _preplaced_crossing_grids_stage(
            design=LoadedDesign(schematic, unrouted_layout),
            analysis=original_analysis,
            analysis_seconds=original_analysis_seconds,
            total_steps=total_steps,
            stats=stats,
            # The column grid puts its entry tiles on the router's static
            # fan-out anchors, so the probe must see the routing run's
            # configuration.
            router_probe_options=SessionOptions(
                port_access=PortAccessOptions(fanout_access_mode=optical.fanout_access_mode),
                realization=RealizationOptions(bend_radius_um=options.layout.bend_radius_um),
                obstacle_config=obstacle_config,
                include_heater_obstacles=obstacles.include_heater_obstacles,
                config=config,
            ),
            config=config,
        )
        # The stage's own static-fanout probe computed which source
        # instances get the 2-port dense-fanout threshold (see
        # `_derive_crossing_tiles`); the actual routing run must agree, so
        # the set is folded into the configuration here.
        config = replace(
            config, fanout=replace(config.fanout, dense_fanout_instances=dense_fanout_instances)
        )
        if crossing_guidance_net_names:
            fallbacks.take("crossings.layer_to_router", len(crossing_guidance_net_names))
            # Mixed run: tiled layers stay crossing-free, the fallback layers
            # get the guided search restricted to their nets.
            enable_crossings = True
            crossing_mode = "guided"
            _LOGGER.info(
                "      - crossing structure: router fallback for "
                f"{len(crossing_guidance_net_names)} net(s) -> crossings enabled "
                "(guided, guidance restricted to those nets)"
            )
    if options.path_length.enable_path_length_matching and enable_crossings:
        # Decision 10 (2026-11-05): not a target; every stable configuration
        # runs crossings off, the combination is unverified.
        _LOGGER.info(
            "      - WARNING: path-length matching with the crossing-aware search on is "
            "not a supported combination; the stable configurations run --crossings false"
        )
    # The guided search (the guided router, and the tile router's router fallback
    # on its derived design) is the only reader of the analysis below this
    # point; `discover` must not see a plan and gets none.
    placement_analysis: PlacementAnalysis | None = None
    if enable_crossings and is_guided_mode(crossing_mode):
        placement_analysis, _seconds = _placement_analysis_stage(
            schematic=schematic,
            unrouted_layout=unrouted_layout,
            total_steps=total_steps,
            stats=stats,
            design="design with crossing tiles" if preplaced_crossing_grids else "placed design",
        )
    return _CrossingSetup(
        schematic=schematic,
        unrouted_layout=unrouted_layout,
        config=config,
        enable_crossings=enable_crossings,
        crossing_mode=crossing_mode,
        net_order=net_order,
        net_order_depth_by_node=net_order_depth_by_node,
        report_metadata=report_metadata,
        guidance_net_names=crossing_guidance_net_names,
        placement_analysis=placement_analysis,
    )


def _write_routes_overview(
    benchmark_name: str, optical_result: OpticalRoutingStageResult, directory: Path
) -> None:
    """Write `<directory>/routes/<benchmark>_overview.svg` and say what it shows."""
    route_result = optical_result.route_result
    debug_artifacts = optical_result.debug_artifacts
    # The routes overview (route-overview plan, 2026-10-05): every routed
    # waveguide with its realized length (routed plus the meander drawn
    # on it, the bookkeeping by physical edge) and a legend with the
    # totals and the chip dimensions, next to the per-route SVGs.
    overview_path = directory / "routes" / f"{benchmark_name.lower()}_overview.svg"
    overview = write_routes_overview_svg(
        overview_path,
        benchmark_name=benchmark_name,
        records=list(getattr(debug_artifacts, "routed_net_records", []) or []),
        realized_extra_um_by_net=realized_extra_um_by_net(
            getattr(route_result, "meander_insertion_report_info", None)
        ),
        routable_bbox_um=getattr(debug_artifacts, "routable_bbox_um", None),
        layout_bbox_um=_component_bbox_um(optical_result.routed_layout),
        shapes=layout_overview_shapes(optical_result.routed_layout),
    )
    _LOGGER.info(
        f"      - Routes overview SVG: {overview_path} "
        f"({overview.route_count} routes, routed {overview.routed_length_um:.1f} um, "
        f"meander {overview.meander_length_um:.1f} um, "
        f"total {overview.total_length_um:.1f} um)"
    )


def route_circuit(circuit: Circuit, config: RoutingConfig, options: FlowOptions) -> Component:
    """Route one circuit that was read: every stage after the load.

    With `options.debug.verify_stages` every stage's product is checked by
    the logic harness as it is handed on, and an error ends the run
    (`logic_checks.stages.StageVerificationError`).

    Raises:
        CircuitError: path-length matching is on and the tables of a GDS
            circuit have gaps (`Circuit.missing_for_matching`), and nothing
            is routed; or the centre-line paths are on and the circuit
            draws on their layer (`routing.api.route_match_and_realize`),
            before a net is routed.
        MatchingFailedError: a group of paths stays unequal that is not
            declared so; the groups are counted in the statistics and the
            report of the matching is written first
            (`flow_plm.report_failed_path_length_matching`), and no layout
            is drawn or written.
    """
    if options.path_length.enable_path_length_matching:
        # the report of an earlier failed matching is not this run's
        forget_failed_matching_report(options.loading.benchmark_name, options.output.directory)
    if options.path_length.enable_path_length_matching and circuit.missing_for_matching:
        raise CircuitError(_what_matching_lacks(circuit))
    reached_the_write: list[Path | None] = []
    try:
        if not options.debug.verify_stages:
            return _route_circuit(circuit, config, options, reached_the_write)
        with verify_stages():
            return _route_circuit(circuit, config, options, reached_the_write)
    except MatchingFailedError as failure:
        # The acceptance of the matching ended the run before the layout was
        # drawn (section 2.17 of the architecture): no GDS is written, and
        # what the matching found is reported and written beside the other
        # reports. The program ends with exit code 1 and the text of the
        # error (`cli.run_as_program`). An error of the reporting itself is
        # a warning, the named second way `plm.failure_not_reported`: the
        # run ends by the failure of the matching.
        try:
            report_failed_path_length_matching(
                benchmark_name=options.loading.benchmark_name,
                failure=failure,
                debug_meanders=options.debug.debug_meanders,
                stats=options.stats.stats,
                directory=options.output.directory,
            )
        except Exception:
            fallbacks.take("plm.failure_not_reported")
            _LOGGER.warning("the failed path-length matching was not reported", exc_info=True)
        report_gds_not_checked(ENDED_BEFORE_THE_GDS, matching=True)
        raise
    except Exception:
        if not reached_the_write:
            # no GDS was written (a failed photonic verification, a net
            # without a route): nothing to check. An error after the write,
            # the check's own included, is not this.
            report_gds_not_checked(
                ENDED_BEFORE_THE_GDS, matching=options.path_length.enable_path_length_matching
            )
        raise
    finally:
        if reached_the_write and options.stats.stats is not None:
            options.stats.stats.gds_file = reached_the_write[0]


def _route_circuit(
    circuit: Circuit,
    config: RoutingConfig,
    options: FlowOptions,
    reached_the_write: list[Path | None],
) -> Component:
    """The stages of `route_circuit`.

    `reached_the_write` gets one entry when the layout was written or shown,
    the file or None for a layout that was shown, so that the caller can
    tell an error before the write from one after it and name the file.

    Keep the body below as the stage outline; detailed behavior belongs in the
    stage modules and the small helpers above.
    """
    fallbacks.reset()
    schematic = circuit.schematic
    benchmark_name = options.loading.benchmark_name
    stats = options.stats.stats
    debug = options.debug
    optical = options.optical
    obstacles = options.obstacles
    debug_svgs, show_klayout = resolve_legacy_display_options(
        debug_svgs=debug.debug_svgs,
        show_klayout=options.output.show_klayout,
        show_unrouted=options.output.show_unrouted,
        show_routed=options.output.show_routed,
        show_debug_svgs=debug.show_debug_svgs,
        show_static_obstacles_svg=debug.show_static_obstacles_svg,
    )
    debug_svgs_enabled, debug_route_indices = parse_debug_svg_selector(debug_svgs)
    total_steps = 4 if options.electrical.enable_electrical_routing else 3
    run = FlowRun(benchmark_name, total_steps, stats, debug.debug_timing, options.output.directory)

    route_static_obstacle_config, waveguide_clearance_um, _heater_clearance_um = (
        build_static_obstacle_config(
            static_obstacle_config=obstacles.static_obstacle_config,
            grid_size_um=obstacles.grid_size_um,
            waveguide_clearance_um=obstacles.waveguide_clearance_um,
            heater_clearance_um=obstacles.heater_clearance_um,
            obstacle_clearance_um=obstacles.obstacle_clearance_um,
            chip_add_x_um=obstacles.chip_add_x_um,
            chip_add_y_um=obstacles.chip_add_y_um,
        )
    )
    debug_dir, route_debug_indices = debug_artifact_routing_options(
        debug_svgs_enabled=debug_svgs_enabled,
        debug_route_indices=debug_route_indices,
        collect_attempt_diagnostics=debug.collect_attempt_diagnostics,
        directory=options.output.directory,
    )

    unrouted_layout = _layout_from_schematic_stage(
        schematic=schematic,
        total_steps=total_steps,
        stats=stats,
        debug_timing=debug.debug_timing,
    )
    stage_observer.notify("loaded", None, LoadedDesign(schematic, unrouted_layout))
    setup = _crossing_setup(
        schematic,
        unrouted_layout,
        config,
        options,
        total_steps=total_steps,
        obstacle_config=route_static_obstacle_config,
    )
    schematic, unrouted_layout, config = setup.schematic, setup.unrouted_layout, setup.config
    record_initial_route_stats(stats)
    optical_config = build_optical_routing_stage_config(
        options,
        config,
        OpticalStageInputs(
            crossings=CrossingOptions(
                enable_crossings=setup.enable_crossings,
                crossing_mode=setup.crossing_mode,
                crossing_half_size_cells=int(optical.crossing_half_size_cells),
                crossing_guidance_net_names=setup.guidance_net_names,
                placement_analysis=setup.placement_analysis,
            ),
            net_order=setup.net_order,
            net_order_depth_by_node=setup.net_order_depth_by_node,
            obstacle_config=route_static_obstacle_config,
            debug_dir=debug_dir,
            debug_route_indices=route_debug_indices,
            debug_svgs_enabled=debug_svgs_enabled,
        ),
    )
    optical_result = run_photonic_routing_stage(
        benchmark_name=benchmark_name,
        schematic=schematic,
        tables=circuit.tables,
        unrouted_layout=unrouted_layout,
        total_steps=total_steps,
        config=optical_config,
    )
    route_result = optical_result.route_result
    routed_layout = optical_result.routed_layout
    debug_artifacts = optical_result.debug_artifacts
    if stats is not None:
        populate_route_stats(
            stats,
            route_result=route_result,
            debug_artifacts=debug_artifacts,
            route_summary=optical_result.route_summary,
            route_attempt_records=optical_result.route_attempt_records,
            route_time_s=optical_result.route_time_s,
        )
    electrical_result: ElectricalRoutingResult | None = None

    t_verify_start = time.perf_counter()
    verify_and_attach_photonic_reports(
        run=run,
        design=LoadedDesign(schematic, unrouted_layout),
        routed_layout=routed_layout,
        debug_artifacts=debug_artifacts,
        settings=FinalCheckSettings(
            include_heater_obstacles=obstacles.include_heater_obstacles,
            debug_stop_after_route_index=debug.debug_stop_after_route_index,
            write_gds_on_failure=config.write_gds_on_photonic_verification_failure,
            waveguide_clearance_um=waveguide_clearance_um,
        ),
        extra_report_metadata=setup.report_metadata,
    )
    if debug.debug_timing:
        # Performance pass 2026-09-03 (P5): the non-routing phases were an
        # un-itemised 16 % of a multiportmmi_32x32 run.
        _LOGGER.info(f"      - Verification time: {time.perf_counter() - t_verify_start:.4f} s")
    stage_observer.notify("checked", None, routed_layout)

    t_plm_start = time.perf_counter()
    attach_and_report_path_length_matching(
        routed_layout=routed_layout,
        route_result=route_result,
        debug_meanders=debug.debug_meanders,
        stats=stats,
    )
    if debug.debug_timing:
        _LOGGER.info(
            f"      - Path-length-matching report time: {time.perf_counter() - t_plm_start:.4f} s"
        )

    if options.electrical.enable_electrical_routing:
        routed_layout, electrical_result = run_electrical_routing_step(
            run=run,
            schematic=schematic,
            routed_layout=routed_layout,
            electrical_config=options.electrical.electrical_config,
            debug_dir=debug_dir,
            debug_svgs_enabled=debug_svgs_enabled,
        )
        stage_observer.notify("electrical", None, electrical_result)
    stage_observer.notify("done", None, routed_layout)

    if debug_svgs_enabled:
        _write_routes_overview(benchmark_name, optical_result, options.output.directory)
        report_debug_svgs(
            debug_artifacts=debug_artifacts,
            electrical_result=electrical_result,
            debug_route_indices=debug_route_indices,
            open_in_browser=debug.open_debug_svgs,
        )

    t_write_start = time.perf_counter()
    gds_file = write_or_show_routed_layout(
        benchmark_name=benchmark_name,
        routed_layout=routed_layout,
        show_klayout=show_klayout,
        circuit_file=options.loading.circuit_file,
        directory=options.output.directory,
    )
    reached_the_write.append(gds_file)
    if debug.debug_timing:
        _LOGGER.info(f"      - GDS write time: {time.perf_counter() - t_write_start:.4f} s")
    given_gds = options.loading.circuit_file
    # The run reads the file it wrote back and checks it: the circuit as it
    # was given in every run (decision 0023), the lengths in a run with
    # matching (decision 0015). What does not hold enters the verdict.
    check_written_gds(
        run=run,
        given=circuit.schematic,
        schematic=schematic,
        route_result=route_result,
        routed_layout=routed_layout,
        written=WrittenFile(
            gds_file,
            paths_written=options.output.write_centerline_paths,
            debug_stop_after_route_index=debug.debug_stop_after_route_index,
        ),
        given_gds=given_gds if is_gds_circuit(given_gds) else None,
    )

    return routed_layout

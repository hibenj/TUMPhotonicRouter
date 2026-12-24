"""Flow options: every flow-level choice as one frozen tree, grouped by the
stage that consumes it.

`FlowOptions` is the second argument of `photonic_router.flow.route_benchmark`
and `route_circuit`; the first is the `RoutingConfig` built by
`photonic_router.config_loading.build_config`. The split is deliberate:
`RoutingConfig` carries the router's own settings, `FlowOptions` carries the
flow-level choices - which benchmark, which stages run, which artifacts are
written.

`FlowOptions()` is the default flow. `FlowOptions.from_names` builds the tree
from leaf field names for a caller that sets a few of them, such as a script
or a test.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields, replace
from pathlib import Path

from photonic_router.electrical import ElectricalRoutingConfig
from photonic_router.flow_config import (
    SCRIPT_ALLOW_45_DEGREE_TURNS,
    SCRIPT_BENCHMARK,
    SCRIPT_BEND_RADIUS_UM,
    SCRIPT_CHIP_ADD_X_UM,
    SCRIPT_CHIP_ADD_Y_UM,
    SCRIPT_CLEAR_PORT_OPEN_CELLS_FROM_STATIC,
    SCRIPT_CROSSING_MODE,
    SCRIPT_ENABLE_CROSSINGS,
    SCRIPT_FANOUT_ACCESS_MODE,
    SCRIPT_GRID_SIZE_UM,
    SCRIPT_HEATER_CLEARANCE_UM,
    SCRIPT_INCLUDE_HEATER_OBSTACLES,
    SCRIPT_MAX_ITERATIONS,
    SCRIPT_OBSTACLE_MODE,
    SCRIPT_PATH_LENGTH_CLAIM_ROUNDS,
    SCRIPT_PATH_LENGTH_MEANDER_HEIGHT_UM,
    SCRIPT_PROACTIVE_CONGESTION_RADIUS_CELLS,
    SCRIPT_PROACTIVE_CONGESTION_WEIGHT,
    SCRIPT_ROUTING_WINDOW_SCALE,
    SCRIPT_WAVEGUIDE_CLEARANCE_UM,
    DebugSvgSelector,
)
from photonic_router.flow_stats import RoutingFlowStats
from photonic_router.records.route_types import RipupRerouteConfig
from photonic_router.routing.options import DEFAULT_OUTPUT_DIR
from photonic_router.static_obstacle_builder import StaticObstacleMapConfig


@dataclass(frozen=True)
class LoadingOptions:
    """Stage 1, `load_benchmark`: which circuit the flow routes."""

    #: the circuit's name: outputs and reports are named after it
    benchmark_name: str = SCRIPT_BENCHMARK
    #: the Python file, the GDS or the placement file the circuit is read
    #: from, when it was given by its path; None reads the module
    #: `benchmarks.<benchmark_name>`
    circuit_file: Path | None = None

    @property
    def source(self) -> str:
        """What the reader of circuits is given: the file's path, or the name."""
        return self.benchmark_name if self.circuit_file is None else str(self.circuit_file)


@dataclass(frozen=True)
class LayoutOptions:
    """Waveguide geometry the layout and every routing stage must agree on.

    Read by the optical stage's primitive library, and `bend_radius_um` also by
    the pre-placed crossing grid stage's static-fan-out probe, which has to see
    the routing run's own geometry.
    """

    allow_45_degree_turns: bool = SCRIPT_ALLOW_45_DEGREE_TURNS
    bend_radius_um: float = SCRIPT_BEND_RADIUS_UM


@dataclass(frozen=True)
class ObstacleOptions:
    """The static optical obstacle map (`map_config`).

    `include_heater_obstacles` decides whether the heater/metal layers are
    obstacles at all, so the optical stage, the verification stage and the
    pre-placed grid probe all read it from here.
    """

    #: a whole map configuration, for a caller that builds its own; it
    #: then stands in place of the fields below. None, the default and
    #: what the command line gives, has the flow build the map from them.
    static_obstacle_config: StaticObstacleMapConfig | None = None
    obstacle_mode: str = SCRIPT_OBSTACLE_MODE
    clear_port_open_cells_from_static: bool = SCRIPT_CLEAR_PORT_OPEN_CELLS_FROM_STATIC
    grid_size_um: float = SCRIPT_GRID_SIZE_UM
    waveguide_clearance_um: float | None = None
    heater_clearance_um: float | None = SCRIPT_HEATER_CLEARANCE_UM
    #: an older name of `waveguide_clearance_um`, taken when the options
    #: are built: its value goes into that field where that field is None,
    #: and this one reads None afterwards. The clearance is in one field.
    obstacle_clearance_um: float | None = None
    chip_add_x_um: float = SCRIPT_CHIP_ADD_X_UM
    chip_add_y_um: float = SCRIPT_CHIP_ADD_Y_UM
    include_heater_obstacles: bool = SCRIPT_INCLUDE_HEATER_OBSTACLES

    def __post_init__(self) -> None:
        """Put a clearance given under its older name into the one field of the clearance."""
        if self.obstacle_clearance_um is not None:
            if self.waveguide_clearance_um is None:
                object.__setattr__(
                    self, "waveguide_clearance_um", float(self.obstacle_clearance_um)
                )
            object.__setattr__(self, "obstacle_clearance_um", None)

    def map_config(self) -> tuple[StaticObstacleMapConfig, float, float]:
        """The configuration of the obstacle map, and the two clearances it is built with.

        The clearances resolved: the waveguide clearance is
        `waveguide_clearance_um`, else the default of the run; the heater
        clearance is the waveguide clearance when it is None. The map is `static_obstacle_config`
        when the caller gave one, else it is built from the fields here,
        which is the one place that reads them.
        """
        waveguide_clearance_um = self.waveguide_clearance_um
        if waveguide_clearance_um is None:
            waveguide_clearance_um = SCRIPT_WAVEGUIDE_CLEARANCE_UM
        heater_clearance_um = self.heater_clearance_um
        if heater_clearance_um is None:
            heater_clearance_um = float(waveguide_clearance_um)
        config = self.static_obstacle_config or StaticObstacleMapConfig(
            grid_size_um=float(self.grid_size_um),
            obstacle_mode=self.obstacle_mode,
            clearance_um=float(waveguide_clearance_um),
            heater_clearance_um=float(heater_clearance_um),
            chip_add_x_um=float(self.chip_add_x_um),
            chip_add_y_um=float(self.chip_add_y_um),
            clear_port_open_cells_from_static=self.clear_port_open_cells_from_static,
        )
        return config, float(waveguide_clearance_um), float(heater_clearance_um)


@dataclass(frozen=True)
class PreplacedCrossingGridOptions:
    """The tile router: the pre-placed crossing grid stage (stage 2b).

    `standard_router_crossings` is `enable_crossings` of the standard router
    for this design: what the run uses when the design is not band-layered
    and the flow routes it with the standard router instead
    (`flow.STANDARD_ROUTER_FALLBACK`).
    """

    preplaced_crossing_grids: bool = False
    standard_router_crossings: bool = SCRIPT_ENABLE_CROSSINGS


@dataclass(frozen=True)
class OpticalStageOptions:
    """`build_optical_routing_stage_config`: the optical routing stage."""

    #: None is the default of the run: crossings are allowed, unless the
    #: pre-placed grids resolve every crossing already
    #: (`FlowOptions.crossings_enabled`)
    enable_crossings: bool | None = None
    crossing_mode: str = SCRIPT_CROSSING_MODE
    crossing_half_size_cells: int = 0
    fanout_access_mode: str | None = SCRIPT_FANOUT_ACCESS_MODE
    proactive_congestion_weight: float = SCRIPT_PROACTIVE_CONGESTION_WEIGHT
    proactive_congestion_radius_cells: int = SCRIPT_PROACTIVE_CONGESTION_RADIUS_CELLS
    use_indexed_heap: bool = False
    enable_simple_routes: bool = True
    primitive_ordering: str = "library"
    heuristic_mode: str = "heading_aware"
    net_order: str | None = None
    #: > 0 runs the detour pass after routing with this factor; 0 (default) off
    detour_pass_factor: float = 0.0
    heap_tie_breaker: str = "smaller_g"
    max_iterations: int = SCRIPT_MAX_ITERATIONS
    routing_window_scale: float | None = SCRIPT_ROUTING_WINDOW_SCALE
    ripup_reroute_config: RipupRerouteConfig | None = None


@dataclass(frozen=True)
class VerificationOptions:
    """`verify_and_attach_photonic_reports`: the post-route verification stage.

    Deliberately empty: the stage always runs, and its three inputs come from
    elsewhere - `obstacles.include_heater_obstacles`,
    `debug.debug_stop_after_route_index` and
    `RoutingConfig.write_gds_on_photonic_verification_failure`. The group is
    named so the boundary is visible in the option tree.
    """


@dataclass(frozen=True)
class PathLengthMatchingOptions:
    """`attach_and_report_path_length_matching` and the optical stage's
    path-length requirements."""

    enable_path_length_matching: bool = False
    path_length_match_outputs: bool = False
    #: node names of groups the design leaves unmatched on purpose (decision 11,
    #: 2026-11-05): a residual there is reported (SUMMARY plm_over_tolerance),
    #: a residual in any other group fails the run; default none (strict)
    path_length_declared_unmatched_groups: tuple[str, ...] = ()
    #: which outputs `--path-length-match-outputs` aligns with each other: ``all``
    #: (every output to the latest) or ``depth`` (only outputs of the same depth)
    path_length_output_scope: str = "all"
    path_length_meander_height_um: float = SCRIPT_PATH_LENGTH_MEANDER_HEIGHT_UM
    #: how many rounds a matching that fails for lack of room may rip up and route
    #: again the nets of its claim (the net without room for a comb, the nets
    #: that hold the room beside it, the other nets into the same node), 0 to 3; 0 makes
    #: no round
    path_length_claim_rounds: int = SCRIPT_PATH_LENGTH_CLAIM_ROUNDS


@dataclass(frozen=True)
class ElectricalOptions:
    """`run_electrical_routing_step`: the heater-metal routing stage."""

    enable_electrical_routing: bool = False
    electrical_config: ElectricalRoutingConfig | None = None


@dataclass(frozen=True)
class DebugArtifactOptions:
    """Debug artifacts and verbosity: SVGs, timings, per-net prints.

    `show_debug_svgs` and `show_static_obstacles_svg` are the legacy aliases
    `resolve_legacy_display_options` folds into `debug_svgs`.
    """

    debug_svgs: DebugSvgSelector = False
    show_debug_svgs: DebugSvgSelector | None = None
    show_static_obstacles_svg: bool | None = None
    #: also open the written obstacle, route and electrical SVGs in the
    #: browser; without it they are only written
    open_debug_svgs: bool = False
    debug_timing: bool = False
    debug_stop_after_route_index: int | None = None
    debug_meanders: bool = False
    verbose_routes: bool = False
    collect_attempt_diagnostics: bool = False
    #: check what every stage hands on (`logic_checks.stages.verify_stages`); an
    #: error ends the run
    verify_stages: bool = False


@dataclass(frozen=True)
class OutputOptions:
    """`write_or_show_routed_layout`: where the routed layout goes, and what it holds
    beside the routes.

    `show_routed` and `show_unrouted` are the legacy aliases
    `resolve_legacy_display_options` folds into `show_klayout`.
    """

    show_klayout: bool = False
    #: the directory the run writes into, relative to where it runs unless
    #: it is absolute: the routed GDS, the folders of the reports
    #: (verification, crossings) and of the debug artefacts (routes,
    #: static_obstacles, electrical). It is made when it is not there. A
    #: string given here is turned into a path when the options are built.
    directory: Path = DEFAULT_OUTPUT_DIR
    #: write each net's centre line on the grid of the file as a path on
    #: the layer `routing_layers.CENTERLINE_LAYER` (201/0), beside its
    #: polygon; the length of a path is the length the net books
    write_centerline_paths: bool = True
    show_routed: bool | None = None
    show_unrouted: bool | None = None

    def __post_init__(self) -> None:
        """Hold the directory as a path, whatever it was given as."""
        object.__setattr__(self, "directory", Path(self.directory))


@dataclass(frozen=True)
class StatsOptions:
    """The optional legacy stats collector filled in place by the stages."""

    collect_route_stats: bool = False
    stats: RoutingFlowStats | None = None


@dataclass(frozen=True)
class FlowOptions:
    """Every flow-level choice, grouped by consuming stage."""

    loading: LoadingOptions = field(default_factory=LoadingOptions)
    layout: LayoutOptions = field(default_factory=LayoutOptions)
    obstacles: ObstacleOptions = field(default_factory=ObstacleOptions)
    preplaced_grids: PreplacedCrossingGridOptions = field(
        default_factory=PreplacedCrossingGridOptions
    )
    optical: OpticalStageOptions = field(default_factory=OpticalStageOptions)
    verification: VerificationOptions = field(default_factory=VerificationOptions)
    path_length: PathLengthMatchingOptions = field(default_factory=PathLengthMatchingOptions)
    electrical: ElectricalOptions = field(default_factory=ElectricalOptions)
    debug: DebugArtifactOptions = field(default_factory=DebugArtifactOptions)
    output: OutputOptions = field(default_factory=OutputOptions)
    stats: StatsOptions = field(default_factory=StatsOptions)

    def crossings_enabled(self) -> bool:
        """Whether the router may cross: `optical.enable_crossings` where
        it is set, else on, and off with the pre-placed crossing grids."""
        if self.optical.enable_crossings is not None:
            return self.optical.enable_crossings
        if self.preplaced_grids.preplaced_crossing_grids:
            return False
        return SCRIPT_ENABLE_CROSSINGS

    @classmethod
    def from_names(cls, **values: object) -> FlowOptions:
        """Build the options from leaf field names, each put into its group.

        `FlowOptions.from_names(benchmark_name="heater_s_mod", debug_timing=True)`
        is the default flow with those two values. A leaf name is declared by
        exactly one group.

        Raises:
            TypeError: a name is not a field of any group.
        """
        options = cls()
        remaining = dict(values)
        for group in fields(cls):
            group_value = getattr(options, group.name)
            own = {
                leaf.name: remaining.pop(leaf.name)
                for leaf in fields(group_value)
                if leaf.name in remaining
            }
            if own:
                options = replace(options, **{group.name: replace(group_value, **own)})
        if remaining:
            raise TypeError(f"{sorted(remaining)} is not a flow option")
        return options

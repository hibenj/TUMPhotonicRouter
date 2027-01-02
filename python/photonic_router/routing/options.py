"""The options of one routing session, grouped by what reads them.

`SessionOptions` is the one argument that carries a caller's choices into
`route_nets_rust` and `route_match_and_realize`; the flow builds it from its
`FlowOptions` (`flow_optical.py`) and names every choice of a run. Every
record is frozen and every field has a default, so `SessionOptions()` is a
session: the bare one, with no crossings, no heater obstacles, a budget of
500,000 expansions and no search window scale. Those are the values of the
routing layer for a session entered without the flow, as the tests do; the
defaults of a run are the ones of `FlowOptions`, and
`tests/test_session_options.py` names every option the two differ in. `SessionSettings.from_options` (`settings.py`) validates
the options and resolves them into the record the routing phases read.

`MatchingOptions` and `CircuitMetadata` are the two further inputs of
`route_match_and_realize`: what path-length matching should do, and what
the benchmark knows about its circuit beyond the netlist.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from photonic_router.config import RoutingConfig
from photonic_router.placement_analysis import PlacementAnalysis
from photonic_router.records.obstacle_config import ObstacleConfigInput
from photonic_router.records.route_types import (
    DEFAULT_MEANDER_MAX_HEIGHT_UM,
    DEFAULT_PATH_LENGTH_CLAIM_ROUNDS,
    RipupRerouteConfig,
)
from photonic_router.routing_layers import ROUTE_LAYER, ROUTE_WIDTH_UM


@dataclass(frozen=True)
class SearchOptions:
    """The single-net search and the order in which nets are routed."""

    #: False omits the +-45-degree turn primitives
    allow_45_degree_turns: bool = True
    #: benchmark-only queue experiment; measured slower than the default heap
    use_indexed_heap: bool = False
    #: False skips the straight/L/Z candidates and sends every net to A*
    enable_simple_routes: bool = True
    #: benchmark-only primitive iteration order: "library",
    #: "long_straight_first" or "target_biased"
    primitive_ordering: str = "library"
    #: "distance" or "heading_aware"
    heuristic_mode: str = "heading_aware"
    heap_tie_breaker: str = "smaller_g"
    #: soft cost per blocked side-neighbour cell beside a straight move
    proactive_congestion_weight: float = 0.0
    #: sideways radius, in cells, in which those neighbours are counted
    proactive_congestion_radius_cells: int = 0
    #: state expansions allowed per route attempt
    max_iterations: int = 500_000
    routing_window_scale: float | None = None
    #: net order within the topological layers (`records/route_order.py`)
    net_order: str = "topological"
    #: instance depths of the original netlist for the net order; `tiles`
    #: passes them because the tile stubs of its derived netlist would
    #: scramble the layers
    net_order_depth_by_node: dict[str, int] | None = None
    #: > 0 runs the detour pass after routing with this factor
    detour_pass_factor: float = 0.0


@dataclass(frozen=True)
class CrossingOptions:
    """Whether routes may cross and what the search knows about crossings."""

    enable_crossings: bool = False
    crossing_loss: float = 0.0
    #: "discover" (the search discovers the crossings) or "guided" (the crossing plan guides it)
    crossing_mode: str = "discover"
    #: keep-out half size of a crossing in cells; 0 derives it from the cell
    crossing_half_size_cells: int = 0
    #: the tile router's router fallback: the nets the guided search may plan
    #: crossings between; None means every net
    crossing_guidance_net_names: frozenset[str] | None = None
    #: the flow's analysis of the design for the guided search; None for
    #: `discover`, and for a guided session that analyses the design itself
    placement_analysis: PlacementAnalysis | None = None


@dataclass(frozen=True)
class PortAccessOptions:
    """How routes leave and reach the ports of dense instances."""

    #: "static-stubs" (pre-routed fan-out stubs to virtual anchors, the
    #: default when None) or "off"
    fanout_access_mode: str | None = None


#: where a run writes when nothing else is said, relative to where it runs
DEFAULT_OUTPUT_DIR = Path("build")


@dataclass(frozen=True)
class DebugOptions:
    """Debug artifacts, printing and the collection of statistics."""

    #: directory for the debug SVGs; None writes none
    debug_dir: str | Path | None = None
    #: directory of what every session writes, whether or not it writes
    #: debug SVGs (the record of the crossings, in its folder crossings).
    #: None is `debug_dir` when that is set and `DEFAULT_OUTPUT_DIR`
    #: otherwise; `SessionSettings` resolves it once. The flow sets both
    #: to the output directory of the run.
    output_dir: str | Path | None = None
    debug_prefix: str = "route"
    #: 1-based net indices that get a per-route SVG; None means every net
    debug_route_indices: set[int] | None = None
    #: 1-based index after which routing stops; keep-outs and the crossing
    #: context are still built from the whole netlist
    debug_stop_after_route_index: int | None = None
    debug_timing: bool = False
    #: per-net progress and the search's timing buckets; failures always print
    verbose_route_diagnostics: bool = False
    collect_route_stats: bool = False
    collect_attempt_diagnostics: bool = False


@dataclass(frozen=True)
class RealizationOptions:
    """The geometry of a realized route and when it is realized."""

    route_width_um: float = ROUTE_WIDTH_UM
    route_layer: tuple[int, int] = ROUTE_LAYER
    #: the layer each net's centre line is written on as a path
    #: (`records/centerline_paths.py`); None writes no path
    centerline_layer: tuple[int, int] | None = None
    #: minimum bend radius, rounded up to whole cells; None uses the default
    bend_radius_um: float | None = None
    #: True keeps the routes and skips the polygons, for transforms that run
    #: before realization (path-length matching)
    defer_realization: bool = False
    #: False skips the checked grid-to-port correction pass
    enable_checked_endpoint_correction: bool = True


@dataclass(frozen=True)
class SessionOptions:
    """Everything a caller chooses for one routing session."""

    search: SearchOptions = field(default_factory=SearchOptions)
    crossings: CrossingOptions = field(default_factory=CrossingOptions)
    port_access: PortAccessOptions = field(default_factory=PortAccessOptions)
    debug: DebugOptions = field(default_factory=DebugOptions)
    realization: RealizationOptions = field(default_factory=RealizationOptions)
    #: the static obstacle map's configuration; None uses the builder's default
    obstacle_config: ObstacleConfigInput = None
    include_heater_obstacles: bool = False
    ripup_reroute_config: RipupRerouteConfig | None = None
    #: the typed configuration tree; None is the default `RoutingConfig()`
    config: RoutingConfig | None = None


@dataclass(frozen=True)
class MatchingOptions:
    """What path-length matching does after the routes are found."""

    enable_path_length_matching: bool = False
    #: also align the outputs with each other
    path_length_match_outputs: bool = False
    #: node names of groups the design leaves unmatched on purpose; a
    #: residual there is reported, a residual anywhere else fails the run
    path_length_declared_unmatched_groups: tuple[str, ...] = ()
    #: "all" (every output to the latest) or "depth" (per depth)
    path_length_output_scope: str = "all"
    path_length_meander_height_um: float = DEFAULT_MEANDER_MAX_HEIGHT_UM
    #: how many rounds a matching that fails for lack of room may rip up and
    #: route again the nets of its claim (`plm/claim_rounds.py`), at most
    #: `MAX_PATH_LENGTH_CLAIM_ROUNDS`; 0 makes no round
    path_length_claim_rounds: int = DEFAULT_PATH_LENGTH_CLAIM_ROUNDS
    #: True makes the meander planner build its profile (timers, counters,
    #: per-candidate attempts); the plans do not depend on it
    debug_meanders: bool = False


@dataclass(frozen=True)
class CircuitMetadata:
    """What a benchmark declares about its circuit beyond the netlist.

    Read by the path-length analysis; every field may be None.
    """

    node_types: dict[str, str] | None = None
    internal_delays_um: dict[str, float] | None = None
    input_ports_by_component: dict[str, tuple[str, ...]] | None = None

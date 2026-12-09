"""Typed configuration mirroring the Rust `RouterConfig` (`src/config.rs`).

The Rust kernel reads no environment variable. Every setting of the kernel
is a typed field here, passed explicitly into
`rust_backend.PyPhotonicRouter`. These frozen dataclasses mirror the Rust
structs field-for-field and default-for-default; `RouterConfig.to_rust`
builds the flat-keyword `rust_backend.RouterConfig` the binding expects. A
setting is set in Python, by `--set` on the command line or in the
`[config]` table of a benchmark's file (`config_loading.py`); no
environment variable sets one.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

#: `NetNameTrace` (Rust `crate::config::NetNameTrace`), represented without a
#: dedicated class: `None` = no trace, the literal string `"*"` = every net,
#: a tuple of net-id strings = exactly those nets.
NetNameTrace = "None | tuple[str, ...] | str"

ALL_NETS: str = "*"


@dataclass(frozen=True)
class NegotiationConfig:
    """Mirrors Rust `NegotiationConfig`."""

    #: the iteration cap of a fresh net's first attempt in the
    #: two-step sequence (first attempt, then one retry at `budget_first_retry`). Since 2026-11-09 the
    #: first attempt runs at the retry budget right away and this cap decides whether a failed first
    #: attempt still gets the retry: only when every search of the attempt stayed within it. Routes are
    #: identical to the two-step sequence.
    budget_first: int = 2_000_000
    #: expansion budget of a fresh net's merged first
    #: attempt and of its retry.
    budget_first_retry: int = 10_000_000
    #: expansion budget of every attempt of a net that has
    #: already failed a round; the last round is unbounded.
    budget_retry: int = 30_000_000
    crossing_free_unplanned: bool = True
    disable_braid_repair: bool = False
    #: Ablation switch:
    #: in the post-rip-up guided search (the mixed case: the probe reported legal and illegal
    #: partners) price only the legal partners the probe named, without the source-column
    #: widening.
    disable_source_column_widening: bool = False
    #: Ablation switch: run
    #: the post-rip-up search unguided even when the probe reported legal partners.
    disable_post_ripup_guidance: bool = False
    #: Ablation switch: skip
    #: the engine's straight/L/Z probe before the A* search.
    disable_simple_route_probe: bool = False
    #: Ablation switch: weight
    #: the history cost on every attempt, not only after a net has failed once.
    history_on_first_attempt: bool = False


@dataclass(frozen=True)
class SearchOverrides:
    """Mirrors Rust `SearchOverrides`. `None` means "no override" for every
    field, not any particular value."""

    astar_timeout_ms: int | None = None
    max_dense_states: int | None = None
    long_straight_congestion_weight: float | None = None
    #: which Rust `NetSearch` engine routes
    #: a single net -- `"astar"` (default) or `"grid-dijkstra"`. Unlike the
    #: three above this one is never "unset"; the Rust binding rejects any
    #: other value.
    engine: str = "astar"


@dataclass(frozen=True)
class KernelDiagnostics:
    """Mirrors Rust `KernelDiagnostics`. Every field is off/unset by
    default, except `trace_crossing_candidate_max` (120, matching the
    kernel's own fallback)."""

    native_progress: bool = False
    native_repair_diag: bool = False
    search_failure_diag: bool = False
    search_failure_map: tuple[int, ...] | None = None
    chain_diag: bool = False
    hot_loop_timing: bool = False
    window_reachability_diag: bool = False
    move_diag: bool = False
    move_diag_cell: tuple[int, int] | None = None
    pop_diag_below_y: int | None = None
    probe_cells: tuple[tuple[int, int], ...] = ()
    trace_crossing: bool = False
    trace_crossing_net: int | None = None
    trace_crossing_candidates: bool = False
    trace_crossing_candidate_max: int = 120
    trace_crossing_level1: bool = False
    trace_crossing_pending: bool = False
    trace_crossing_pending_threshold: int | None = None
    trace_crossing_perp_reject_threshold: int | None = None
    trace_partner_net: int | None = None
    trace_plain_route_net: int | None = None
    # `None` (no trace), `config.ALL_NETS` ("*", every net), or a tuple of
    # net-id strings -- see `NetNameTrace` above.
    trace_endpoint_bump_nets: tuple[str, ...] | str | None = None
    trace_endpoint_correction_net: int | None = None
    crossing_mismatch_dump: bool = False
    crossing_mismatch_dump_net: int | None = None
    crossing_mismatch_fatal: bool = False
    analysis_crossing_partner_counters: bool = False


@dataclass(frozen=True)
class CrossingPlanConfig:
    """The prices of a crossing in the search
    (`python/photonic_router/crossings/crossing_plan_record.py`). A field
    that is unset keeps the default named with it."""

    #: Finite and not negative. Unset: 200.0
    #: (`DEFAULT_COLLISION_CROSSING_SEARCH_LOSS_UM`).
    collision_crossing_search_loss_um: float | None = None
    #: Finite and not negative. Unset: 0.0
    #: (`DEFAULT_PLANNED_CROSSING_SEARCH_LOSS_UM`).
    planned_crossing_search_loss_um: float | None = None


@dataclass(frozen=True)
class CrossingGridConfig:
    """The geometry of the pre-placed crossing grids
    (`python/photonic_router/crossings/preplaced_crossing_grids.py`,
    `crossing_grid_geometry_from_config` and `place_column_grid`). A length
    that is unset keeps the default of `CrossingGridGeometry`, named with it."""

    #: Unset: 50.0.
    band_margin_um: float | None = None
    #: Unset: 5.0.
    bend_radius_um: float | None = None
    #: Unset: 14.0.
    column_lead_um: float | None = None
    #: Unset: 16.0.
    column_pitch_um: float | None = None
    #: Unset: 14.0.
    corner_margin_um: float | None = None
    #: The layers the standard router routes in place of a tile structure;
    #: empty by default.
    router_layers: frozenset[int] = frozenset()
    #: Print the placement of the column grid.
    trace_column_grid: bool = False


@dataclass(frozen=True)
class FanoutAccessConfig:
    """How the ports of a dense fan-out are reached (`python/photonic_router/routing/`)."""

    #: Instance names. Unset means no override. The pre-placed
    #: crossing-grid stage computes this set and the flow folds it into the
    #: configuration of the routing stage (see
    #: `python/photonic_router/crossings/preplaced_crossing_grids.py`'s `_derive_crossing_tiles`).
    dense_fanout_instances: frozenset[str] | None = None
    #: At least 2. Unset: 3.
    dense_fanout_min_ports: int | None = None
    #: Set, it wins over the fan-out access mode of the session's options;
    #: unset, that one is used. Aliases are resolved where it is read.
    fanout_access_mode: str | None = None
    #: One of the words of `fanout_stub_bend_steps`. Unset: `"90"`.
    fanout_stub_bend_degrees: str | None = None
    #: Not negative. Unset: `max(3, bend_radius_cells + 3)`.
    fanout_stub_forward_cells: int | None = None
    #: Not negative. Unset: 1.
    fanout_stub_x_offset_cells: int | None = None
    #: Not negative. Unset: 0.
    stub_port_lane_half_width_cells: int | None = None
    #: Not negative. Unset: 0.
    stub_port_lane_length_cells: int | None = None


@dataclass(frozen=True)
class SearchTuning:
    """The tuning of the single-net search that the package sets (`python/photonic_router/routing/`)."""

    min_bend_weight: float = 12.0
    #: `"smaller_g"` or `"larger_g"`. Unset: the tie breaker of the
    #: session's options.
    heap_tie_breaker: str | None = None
    #: Unset, the flow sets it to True when the pre-placed crossing grids
    #: are enabled; where it is read, only True counts.
    long_straight_exempt_dense_fanout: bool | None = None
    #: Not negative. Unset: the kernel's default, which since 2026-11-05 is
    #: 0, the first window only. The paper's ladder is 3 (with the fallback
    #: below switched on); the ablation variant `paper_ladder` sets both.
    routing_window_max_expansions: int | None = None
    #: Unset: the kernel's default, off since 2026-11-05. On restores the
    #: paper's full-grid fallback after the ladder.
    routing_window_fallback_full_grid: bool | None = None


@dataclass(frozen=True)
class FlowDiagnostics:
    """The diagnostics of the package (`python/photonic_router/routing/` and
    `python/photonic_router/verify/endpoint_correction.py`)."""

    #: At least 1.
    debug_execution_limit: int | None = None
    debug_route_first_instance: str = ""
    #: Net ids, in the order given; empty by default.
    debug_route_first_nets: tuple[int, ...] = ()
    #: Net names; empty by default.
    trace_endpoint_correction_nets: frozenset[str] = frozenset()
    trace_fanout_stubs: bool = False
    trace_grid: bool = False
    #: The name of the instance whose runways are traced.
    trace_runway_instance: str | None = None
    #: Net names, `"*"` for every net; empty by default.
    trace_terminal_bump_distance_checks: frozenset[str] = frozenset()


@dataclass(frozen=True)
class RouterConfig:
    """Mirrors Rust `RouterConfig`: the top-level configuration tree passed
    explicitly into `rust_backend.PyPhotonicRouter`."""

    negotiation: NegotiationConfig = field(default_factory=NegotiationConfig)
    search: SearchOverrides = field(default_factory=SearchOverrides)
    diagnostics: KernelDiagnostics = field(default_factory=KernelDiagnostics)

    def to_rust(self, rust_backend: Any) -> Any:
        """Build `rust_backend.RouterConfig(**flat_kwargs)` -- the flat,
        group-prefixed keyword constructor that `PyRouterConfig`
        (`crates/router-py/src/types.rs`) exposes."""
        n = self.negotiation
        s = self.search
        d = self.diagnostics
        if d.trace_endpoint_bump_nets == ALL_NETS:
            bump_nets: list[str] | None = None
            bump_all = True
        elif d.trace_endpoint_bump_nets is None:
            bump_nets = None
            bump_all = False
        else:
            bump_nets = list(d.trace_endpoint_bump_nets)
            bump_all = False
        return rust_backend.RouterConfig(
            negotiation_budget_first=n.budget_first,
            negotiation_budget_first_retry=n.budget_first_retry,
            negotiation_budget_retry=n.budget_retry,
            negotiation_crossing_free_unplanned=n.crossing_free_unplanned,
            negotiation_disable_braid_repair=n.disable_braid_repair,
            negotiation_disable_source_column_widening=n.disable_source_column_widening,
            negotiation_disable_post_ripup_guidance=n.disable_post_ripup_guidance,
            negotiation_disable_simple_route_probe=n.disable_simple_route_probe,
            negotiation_history_on_first_attempt=n.history_on_first_attempt,
            search_astar_timeout_ms=s.astar_timeout_ms,
            search_max_dense_states=s.max_dense_states,
            search_long_straight_congestion_weight=s.long_straight_congestion_weight,
            search_engine=s.engine,
            diag_native_progress=d.native_progress,
            diag_native_repair_diag=d.native_repair_diag,
            diag_search_failure_diag=d.search_failure_diag,
            diag_search_failure_map=(
                list(d.search_failure_map) if d.search_failure_map is not None else None
            ),
            diag_chain_diag=d.chain_diag,
            diag_hot_loop_timing=d.hot_loop_timing,
            diag_window_reachability_diag=d.window_reachability_diag,
            diag_move_diag=d.move_diag,
            diag_move_diag_cell=d.move_diag_cell,
            diag_pop_diag_below_y=d.pop_diag_below_y,
            diag_probe_cells=list(d.probe_cells),
            diag_trace_crossing=d.trace_crossing,
            diag_trace_crossing_net=d.trace_crossing_net,
            diag_trace_crossing_candidates=d.trace_crossing_candidates,
            diag_trace_crossing_candidate_max=d.trace_crossing_candidate_max,
            diag_trace_crossing_level1=d.trace_crossing_level1,
            diag_trace_crossing_pending=d.trace_crossing_pending,
            diag_trace_crossing_pending_threshold=d.trace_crossing_pending_threshold,
            diag_trace_crossing_perp_reject_threshold=d.trace_crossing_perp_reject_threshold,
            diag_trace_partner_net=d.trace_partner_net,
            diag_trace_plain_route_net=d.trace_plain_route_net,
            diag_trace_endpoint_bump_nets=bump_nets,
            diag_trace_endpoint_bump_all_nets=bump_all,
            diag_trace_endpoint_correction_net=d.trace_endpoint_correction_net,
            diag_crossing_mismatch_dump=d.crossing_mismatch_dump,
            diag_crossing_mismatch_dump_net=d.crossing_mismatch_dump_net,
            diag_crossing_mismatch_fatal=d.crossing_mismatch_fatal,
            diag_analysis_crossing_partner_counters=d.analysis_crossing_partner_counters,
        )


@dataclass(frozen=True)
class RoutingConfig:
    """The top-level Python-side configuration tree, threaded explicitly from `route_benchmark`
    down to `RouteNetsRustSession` (whose `.router` field is `RouterConfig`,
    the Rust-boundary configuration)."""

    router: RouterConfig = field(default_factory=RouterConfig)
    crossing_plan: CrossingPlanConfig = field(default_factory=CrossingPlanConfig)
    crossing_grid: CrossingGridConfig = field(default_factory=CrossingGridConfig)
    fanout: FanoutAccessConfig = field(default_factory=FanoutAccessConfig)
    search: SearchTuning = field(default_factory=SearchTuning)
    diagnostics: FlowDiagnostics = field(default_factory=FlowDiagnostics)
    #: Write the GDS of a run although its photonic verification failed
    #: (`python/photonic_router/flow_verification.py`).
    write_gds_on_photonic_verification_failure: bool = False


__all__ = [
    "ALL_NETS",
    "CrossingGridConfig",
    "CrossingPlanConfig",
    "FanoutAccessConfig",
    "FlowDiagnostics",
    "KernelDiagnostics",
    "NegotiationConfig",
    "RouterConfig",
    "RoutingConfig",
    "SearchOverrides",
    "SearchTuning",
]

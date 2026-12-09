//! Typed configuration for the router. The algorithms read these structs
//! and never read the environment themselves.
//!
//! Python holds the same tree (`python/photonic_router/config.py`), reads a
//! value from text where one is given (`setting_values.py`) and passes the
//! values in. These structs are plain data: one field per setting, each
//! with its default, and no merging. A comment names a field by the path
//! the setting has in Python, `router.<group>.<field>`.

use crate::error::RouterError;

/// Negotiated-repair engine parameters
/// (the settings `router.negotiation.*`),
/// read in `src/engine/negotiation/`.
#[derive(Clone, Debug, PartialEq)]
pub struct NegotiationConfig {
    /// `router.negotiation.budget_first`: the iteration cap of a fresh net's first negotiated
    /// attempt in the two-step sequence (first attempt, then one retry at `budget_first_retry`).
    /// Since 2026-11-09 the first attempt runs at the retry budget right away and this cap decides
    /// whether a failed first attempt still gets the retry: only when every search of the attempt
    /// stayed within it (the retry is the identical search with the larger cap, so a first attempt
    /// that went beyond this cap and failed is the retry's own failure). Routes are identical to
    /// the two-step sequence; see `engine/negotiation/budget.rs`.
    pub budget_first: u64,
    /// `router.negotiation.budget_first_retry`: expansion budget of a fresh net's merged first
    /// attempt and of its retry (see `budget_first`).
    pub budget_first_retry: u64,
    /// `router.negotiation.budget_retry`: expansion budget for every
    /// retry after the first.
    pub budget_retry: u64,
    /// `router.negotiation.crossing_free_unplanned`: a switch, on by default.
    pub crossing_free_unplanned: bool,
    /// `router.negotiation.disable_braid_repair`: a switch, off by default.
    pub disable_braid_repair: bool,
    /// `router.negotiation.disable_source_column_widening`: off by default. Ablation switch:
    /// in the post-rip-up guided search (the mixed case: the probe reported legal and illegal
    /// partners) price only the legal partners the probe named, without the source-column
    /// widening.
    pub disable_source_column_widening: bool,
    /// `router.negotiation.disable_post_ripup_guidance`: off by default. Ablation switch:
    /// run the post-rip-up search unguided even when the probe reported legal partners, so
    /// the effect of the mixed-case guidance can be measured.
    pub disable_post_ripup_guidance: bool,
    /// `router.negotiation.disable_simple_route_probe`: off by default. Ablation switch:
    /// skip the engine's straight/L/Z probe before the A* search.
    pub disable_simple_route_probe: bool,
    /// `router.negotiation.history_on_first_attempt`: off by default. Ablation switch:
    /// weight the history cost on every attempt, not only after a net has failed once.
    pub history_on_first_attempt: bool,
}

impl Default for NegotiationConfig {
    fn default() -> Self {
        Self {
            budget_first: 2_000_000,
            budget_first_retry: 10_000_000,
            budget_retry: 30_000_000,
            crossing_free_unplanned: true,
            disable_braid_repair: false,
            disable_source_column_widening: false,
            disable_post_ripup_guidance: false,
            disable_simple_route_probe: false,
            history_on_first_attempt: false,
        }
    }
}

/// `RouterConfig::search.engine` selecting `crate::search::AStarSearch`.
pub const SEARCH_ENGINE_ASTAR: &str = "astar";
/// `RouterConfig::search.engine` selecting `crate::search::GridDijkstraSearch`.
pub const SEARCH_ENGINE_GRID_DIJKSTRA: &str = "grid-dijkstra";

/// Search-kernel overrides
/// (the settings `router.search.*`). The three
/// numeric ones are unset-sensitive: `None` means "no override", not any
/// particular value.
#[derive(Clone, Debug, PartialEq)]
pub struct SearchOverrides {
    /// `router.search.astar_timeout_ms`: timeout in milliseconds.
    /// `None` = no timeout.
    pub astar_timeout_ms: Option<u64>,
    /// `router.search.max_dense_states`: `None` = the kernel's own
    /// `AStarConfig::default().max_dense_states`.
    pub max_dense_states: Option<usize>,
    /// `router.search.long_straight_congestion_weight`: `None` = no
    /// penalty.
    pub long_straight_congestion_weight: Option<f64>,
    /// `router.search.engine`: which `crate::search::NetSearch`
    /// implementation routes a single net. `SEARCH_ENGINE_ASTAR` (the
    /// default) selects `AStarSearch`, `SEARCH_ENGINE_GRID_DIJKSTRA` the
    /// `GridDijkstraSearch` oracle engine; the Python binding
    /// (`PyRouterConfig::new`) rejects every other value at construction,
    /// and `Router::new` keeps A* for one.
    pub engine: String,
}

impl Default for SearchOverrides {
    fn default() -> Self {
        Self {
            astar_timeout_ms: None,
            max_dense_states: None,
            long_straight_congestion_weight: None,
            engine: SEARCH_ENGINE_ASTAR.to_string(),
        }
    }
}

/// Endpoint-bump net-name trace selector
/// (`router.diagnostics.trace_endpoint_bump_nets`): unset, `*` (all nets), or a
/// list of net names.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum NetNameTrace {
    /// No net is traced (the setting is unset).
    #[default]
    None,
    /// Every net is traced (`*`).
    All,
    /// Only the listed nets are traced. An entry is compared with the
    /// net's id written as a decimal number.
    Names(Vec<String>),
}

/// Every diagnostic and trace setting of the search kernel and the
/// engine (`router.diagnostics.*`). All are off/unset by default, except
/// `trace_crossing_candidate_max` (default 120).
#[derive(Clone, Debug, PartialEq)]
pub struct KernelDiagnostics {
    /// `router.diagnostics.native_progress`: a switch, off by default.
    pub native_progress: bool,
    /// `router.diagnostics.native_repair_diag`: a switch, off by default.
    pub native_repair_diag: bool,
    /// `router.diagnostics.search_failure_diag`: a switch, off by default.
    pub search_failure_diag: bool,
    /// `router.diagnostics.search_failure_map`: four or five numbers
    /// (`cx,cy,half_w,half_h[,step]`); `None` = unset (falls back to the
    /// bounding-box default at the print site).
    pub search_failure_map: Option<Vec<i32>>,
    /// `router.diagnostics.chain_diag`: a switch, off by default.
    pub chain_diag: bool,
    /// `router.diagnostics.hot_loop_timing`: a switch, off by default.
    pub hot_loop_timing: bool,
    /// `router.diagnostics.window_reachability_diag`: a switch. Runs a
    /// cell-level reachability test per search window and logs its verdict
    /// next to the window's outcome; it changes output and time, not routes.
    pub window_reachability_diag: bool,
    /// `router.diagnostics.move_diag`: a switch (the boolean-gated call sites).
    pub move_diag: bool,
    /// `router.diagnostics.move_diag_cell`: a cell `x,y` (the cell-gated call
    /// site); `None` if unset.
    pub move_diag_cell: Option<(i32, i32)>,
    /// `router.diagnostics.pop_diag_below_y`: a row of the grid.
    pub pop_diag_below_y: Option<i32>,
    /// `router.diagnostics.probe_cells`: cells `x,y`.
    pub probe_cells: Vec<(i32, i32)>,
    /// `router.diagnostics.trace_crossing`: a switch (OR'd with
    /// `trace_crossing_net` matching the current net at each call site).
    pub trace_crossing: bool,
    /// `router.diagnostics.trace_crossing_net`: a net id.
    pub trace_crossing_net: Option<u64>,
    /// `router.diagnostics.trace_crossing_candidates`: a switch, off by default.
    pub trace_crossing_candidates: bool,
    /// `router.diagnostics.trace_crossing_candidate_max`: a count,
    /// default 120.
    pub trace_crossing_candidate_max: usize,
    /// `router.diagnostics.trace_crossing_level1`: a switch, off by default.
    pub trace_crossing_level1: bool,
    /// `router.diagnostics.trace_crossing_pending`: a switch, off by default.
    pub trace_crossing_pending: bool,
    /// `router.diagnostics.trace_crossing_pending_threshold`: a count.
    pub trace_crossing_pending_threshold: Option<usize>,
    /// `router.diagnostics.trace_crossing_perp_reject_threshold`: a
    /// count.
    pub trace_crossing_perp_reject_threshold: Option<usize>,
    /// `router.diagnostics.trace_partner_net`: a net id.
    pub trace_partner_net: Option<u64>,
    /// `router.diagnostics.trace_plain_route_net`: a net id.
    pub trace_plain_route_net: Option<u64>,
    /// `router.diagnostics.trace_endpoint_bump_nets`: net names, or `*`
    /// for all.
    pub trace_endpoint_bump_nets: NetNameTrace,
    /// `router.diagnostics.trace_endpoint_correction_net`: a net id.
    pub trace_endpoint_correction_net: Option<u64>,
    /// `router.diagnostics.crossing_mismatch_dump`: a switch, off by default.
    pub crossing_mismatch_dump: bool,
    /// `router.diagnostics.crossing_mismatch_dump_net`: the one net whose
    /// mismatches are dumped; `None` = every net.
    pub crossing_mismatch_dump_net: Option<u64>,
    /// `router.diagnostics.crossing_mismatch_fatal`: a switch, off by default.
    pub crossing_mismatch_fatal: bool,
    /// `router.diagnostics.analysis_crossing_partner_counters`: a
    /// switch, off by default.
    pub analysis_crossing_partner_counters: bool,
}

impl Default for KernelDiagnostics {
    fn default() -> Self {
        Self {
            native_progress: false,
            native_repair_diag: false,
            search_failure_diag: false,
            search_failure_map: None,
            chain_diag: false,
            hot_loop_timing: false,
            window_reachability_diag: false,
            move_diag: false,
            move_diag_cell: None,
            pop_diag_below_y: None,
            probe_cells: Vec::new(),
            trace_crossing: false,
            trace_crossing_net: None,
            trace_crossing_candidates: false,
            trace_crossing_candidate_max: 120,
            trace_crossing_level1: false,
            trace_crossing_pending: false,
            trace_crossing_pending_threshold: None,
            trace_crossing_perp_reject_threshold: None,
            trace_partner_net: None,
            trace_plain_route_net: None,
            trace_endpoint_bump_nets: NetNameTrace::None,
            trace_endpoint_correction_net: None,
            crossing_mismatch_dump: false,
            crossing_mismatch_dump_net: None,
            crossing_mismatch_fatal: false,
            analysis_crossing_partner_counters: false,
        }
    }
}

/// Top-level configuration tree passed explicitly from Python; the Rust
/// code does not read the environment itself.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouterConfig {
    /// Parameters of the negotiated-repair engine.
    pub negotiation: NegotiationConfig,
    /// Overrides of the single-net search and the choice of search engine.
    pub search: SearchOverrides,
    /// Diagnostic and trace switches; all off or unset by default.
    pub diagnostics: KernelDiagnostics,
}

/// The routing grid: its size in cells, the cell pitch and the origin of
/// cell (0, 0) in micrometers. Plain data; the Python `GridSpec` binding
/// rejects `grid_size_um <= 0` before one reaches the router.
#[derive(Clone, Debug, PartialEq)]
pub struct GridSpec {
    /// Number of cells along x.
    pub width: u32,
    /// Number of cells along y.
    pub height: u32,
    /// Cell pitch in micrometers; `GridSpec::new` rejects a value that is
    /// not positive.
    pub grid_size_um: f64,
    /// X coordinate, in micrometers, of the lower-left corner of cell
    /// (0, 0).
    pub origin_x_um: f64,
    /// Y coordinate, in micrometers, of the lower-left corner of cell
    /// (0, 0).
    pub origin_y_um: f64,
}

impl GridSpec {
    /// The grid, or `RouterError::Config` for a non-positive cell pitch
    /// (the Python `GridSpec` constructor's `ValueError`).
    pub fn new(
        width: u32,
        height: u32,
        grid_size_um: f64,
        origin_x_um: f64,
        origin_y_um: f64,
    ) -> Result<Self, RouterError> {
        if grid_size_um <= 0.0 {
            return Err(RouterError::Config("grid_size_um must be > 0".to_string()));
        }
        Ok(Self {
            width,
            height,
            grid_size_um,
            origin_x_um,
            origin_y_um,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn negotiation_defaults_match_todays_constants() {
        let cfg = NegotiationConfig::default();
        assert_eq!(cfg.budget_first, 2_000_000);
        assert_eq!(cfg.budget_first_retry, 10_000_000);
        assert_eq!(cfg.budget_retry, 30_000_000);
        assert!(cfg.crossing_free_unplanned);
        assert!(!cfg.disable_braid_repair);
        assert!(!cfg.disable_source_column_widening);
        assert!(!cfg.disable_post_ripup_guidance);
    }

    #[test]
    fn search_overrides_default_to_no_override() {
        let cfg = SearchOverrides::default();
        assert_eq!(cfg.astar_timeout_ms, None);
        assert_eq!(cfg.max_dense_states, None);
        assert_eq!(cfg.long_straight_congestion_weight, None);
        assert_eq!(cfg.engine, SEARCH_ENGINE_ASTAR);
    }

    #[test]
    fn kernel_diagnostics_default_matches_todays_defaults() {
        let cfg = KernelDiagnostics::default();
        assert!(!cfg.native_progress);
        assert!(!cfg.native_repair_diag);
        assert!(!cfg.search_failure_diag);
        assert_eq!(cfg.search_failure_map, None);
        assert!(!cfg.chain_diag);
        assert!(!cfg.hot_loop_timing);
        assert!(!cfg.window_reachability_diag);
        assert!(!cfg.move_diag);
        assert_eq!(cfg.move_diag_cell, None);
        assert_eq!(cfg.pop_diag_below_y, None);
        assert!(cfg.probe_cells.is_empty());
        assert!(!cfg.trace_crossing);
        assert_eq!(cfg.trace_crossing_net, None);
        assert!(!cfg.trace_crossing_candidates);
        assert_eq!(cfg.trace_crossing_candidate_max, 120);
        assert!(!cfg.trace_crossing_level1);
        assert!(!cfg.trace_crossing_pending);
        assert_eq!(cfg.trace_crossing_pending_threshold, None);
        assert_eq!(cfg.trace_crossing_perp_reject_threshold, None);
        assert_eq!(cfg.trace_partner_net, None);
        assert_eq!(cfg.trace_plain_route_net, None);
        assert_eq!(cfg.trace_endpoint_bump_nets, NetNameTrace::None);
        assert_eq!(cfg.trace_endpoint_correction_net, None);
        assert!(!cfg.crossing_mismatch_dump);
        assert_eq!(cfg.crossing_mismatch_dump_net, None);
        assert!(!cfg.crossing_mismatch_fatal);
        assert!(!cfg.analysis_crossing_partner_counters);
    }

    #[test]
    fn router_config_default_composes_group_defaults() {
        let cfg = RouterConfig::default();
        assert_eq!(cfg.negotiation, NegotiationConfig::default());
        assert_eq!(cfg.search, SearchOverrides::default());
        assert_eq!(cfg.diagnostics, KernelDiagnostics::default());
    }
}

//! One interface for a single-net search: `NetSearch`.
//!
//! # Search engines
//!
//! Every single-net search in this crate goes through the `NetSearch` trait
//! (one method, `search(&SearchEnvironment, &SearchRequest) -> SearchOutcome`).
//! Two implementations exist:
//!
//! * `AStarSearch` (`astar/mod.rs`), the production engine: the full A*
//!   with its heuristic, routing windows and crossing support, all
//!   reached through one `run_search` body.
//! * `GridDijkstraSearch` (`grid_dijkstra.rs`), a uniform-cost search over
//!   the same state space, built by calling the A* kernel's own building
//!   blocks with a zero heuristic, no routing window and no crossing hook.
//!   It proves the seam is real and serves as an optimality oracle in
//!   tests; it does not serve crossing requests.
//!
//! To add a third engine: implement `NetSearch` in its own module here,
//! and give it a name in `search_engine_for` (`engine/mod.rs`),
//! which boxes the engine `RouterConfig::search.engine` selects. The
//! accepted names are validated in `PyRouterConfig::new`.
//!
//! `state` and `geometry` hold the search-state/result types and the
//! grid-polyline geometry helpers both engines share; `astar` is the A*
//! implementation's own module tree.

pub mod astar;
pub mod geometry;
pub mod grid_dijkstra;
pub mod state;
#[cfg(test)]
pub(crate) mod test_support;

use crate::obstacle_map::{pack_xy, CellKey, ObstacleMap};
use crate::primitives::PrimitiveLibrary;
use astar::config::AStarConfig;
use astar::crossing_rules::CrossingSearchConfig;
use rustc_hash::FxHashSet;
use state::{RouteResult, RouteSearchStats, SearchFailure, State};

pub use astar::AStarSearch;
pub use grid_dijkstra::GridDijkstraSearch;

/// The cells a search may treat as open regardless of ownership: the
/// request's own `port_open_cells` plus the source and target cells. Both
/// engines build this set the same way and hand it to the kernel's dense
/// grid construction as its `port_open_cells` argument.
pub(crate) fn anchor_open_cells(
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
) -> FxHashSet<CellKey> {
    let mut anchor_open_cells = FxHashSet::default();
    if let Some(port_open_cells) = port_open_cells {
        anchor_open_cells.extend(port_open_cells.iter().copied());
    }
    anchor_open_cells.insert(pack_xy(source.x, source.y));
    anchor_open_cells.insert(pack_xy(target.x, target.y));
    anchor_open_cells
}

/// The obstacle map and primitive library a search runs against. Neither
/// switches on anything by itself -- every request against the same
/// environment sees the same map and the same primitive set.
pub struct SearchEnvironment<'a> {
    /// The map whose static and dynamic occupancy the search reads.
    pub obstacle_map: &'a ObstacleMap,
    /// The moves the search may take, with the grid size in micrometers.
    pub primitives: &'a PrimitiveLibrary,
}

/// Present on a `SearchRequest` to widen the search past its normal
/// clearance halo (used by repair to let a route brush past a net it is
/// about to rip up). `radius_cells` is the widened halo radius;
/// `clearance_exempt_cells` are the cells exempt from the ordinary
/// clearance check regardless of radius. Absent (`SearchRequest::dynamic_expansion
/// == None`) means the plain clearance rule applies.
pub struct DynamicExpansion<'a> {
    /// Radius, in cells, around every dynamically blocked cell that this
    /// search also treats as blocked. 0 or less adds nothing.
    pub radius_cells: i32,
    /// Cells that stay open in spite of dynamic blockage unless they hold
    /// the core of a committed route. `None` exempts no cell.
    pub clearance_exempt_cells: Option<&'a FxHashSet<CellKey>>,
}

/// Present on a `SearchRequest` to search for a route that crosses one or
/// more named partner nets, per `config`. `reservation_open_cells` are
/// the cells a crossing reservation may cover although they are occupied
/// (with the source and the target cell, which the search adds); the set
/// is independent of `SearchRequest::port_open_cells`, and a caller that
/// wants the two equal passes the same set twice.
/// Absent (`SearchRequest::crossing == None`) means no crossing support at
/// all: `NoCrossingHook` rather than `LiveCrossingHook`.
pub struct CrossingSearch<'a> {
    /// The crossing rules and the partner nets that may be crossed.
    pub config: &'a CrossingSearchConfig,
    /// Occupied cells a crossing reservation may cover anyway.
    pub reservation_open_cells: &'a FxHashSet<CellKey>,
}

/// One single-net search request. `port_open_cells` are the cells the
/// search may treat as open regardless of ownership (typically the two
/// endpoints' own port footprints); it is read by every variant. See
/// `DynamicExpansion` and `CrossingSearch` for what their presence switches
/// on.
pub struct SearchRequest<'a> {
    /// The state the route starts from.
    pub source: State,
    /// The state the route should end in, subject to the target tolerance
    /// and the accepted target headings of `config`.
    pub target: State,
    /// Cells the search may treat as open. The source and target cells are
    /// always added; `None` adds no others.
    pub port_open_cells: Option<&'a FxHashSet<CellKey>>,
    /// Widened dynamic blockage for this search. `None` applies the plain
    /// clearance rule.
    pub dynamic_expansion: Option<DynamicExpansion<'a>>,
    /// Crossing support for this search. `None` searches without it.
    pub crossing: Option<CrossingSearch<'a>>,
    /// The search settings for this call.
    pub config: &'a AStarConfig,
}

/// The result of one search call: `route` is `None` on failure, and
/// `stats.failure` then names the cause; `stats` carries the search's real
/// counters on every path (a request rejected by an entry guard reports
/// zeros).
pub struct SearchOutcome {
    /// The route found; `None` on any failure.
    pub route: Option<RouteResult>,
    /// The counters of the search, on success and on failure.
    pub stats: RouteSearchStats,
}

impl SearchOutcome {
    /// The outcome of a search that ran: a route carries no failure, and a
    /// search without a route names one (`NotSearched` where no attempt
    /// set it).
    pub(crate) fn of(mut route: Option<RouteResult>, mut stats: RouteSearchStats) -> Self {
        match route.as_mut() {
            Some(route) => {
                route.stats.failure = None;
                stats.failure = None;
            }
            None => {
                stats.failure.get_or_insert(SearchFailure::NotSearched);
            }
        }
        Self { route, stats }
    }
}

/// A pluggable single-net search algorithm: `AStarSearch` (production) and
/// `GridDijkstraSearch` (the oracle that proves the seam). See the module
/// doc comment above for how to add another.
pub trait NetSearch {
    /// Run one single-net search for `request` against `env`.
    fn search(&self, env: &SearchEnvironment, request: &SearchRequest) -> SearchOutcome;
}

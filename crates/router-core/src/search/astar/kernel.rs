//! The unified A* kernel loop: `run`, generic over a
//! `CrossingLegalityHook`, plus its open-set/node types and
//! route reconstruction. This is the single search kernel the whole crate
//! runs single-net routing through, whether crossings are enabled or not.
//! The loop body is a sequence of named steps: the kernel entry point is
//! `run`, and the expansion, insert-or-improve and eager post-crossing
//! completion steps live in `expansion.rs`.

use crate::obstacle_map::{pack_xy, unpack_xy, CellKey, ObstacleMap};
use crate::primitives::PrimitiveLibrary;
use crate::search::astar::config::{
    AStarConfig, HeapTieBreaker, NO_GENERATION, NO_HEAP_POSITION, NO_PARENT,
};
use crate::search::astar::cost;
use crate::search::astar::crossing_rules::{
    CrossingExtension, CrossingLegalityHook, CrossingMoveOutcome,
};
use crate::search::astar::dense::{DenseRoutingGrid, DenseSearchStorage};
use crate::search::astar::diagnostics::{
    print_probe_success_report, print_search_failure_report, search_timed_out,
    should_check_timeout, trace_search_timeout, ExploredBox, SearchFailureEnv, SearchFailureState,
    CURRENT_SEARCH_SEQ,
};
use crate::search::astar::expansion::{
    candidate_moves, complete_crossing_corridor, goal_reached, move_is_legal,
    push_or_improve_dense, push_or_improve_extended, within_target_tolerance, CandidateMove,
    CompletedCorridor, LegalMove, MoveContext, MoveDiagnostics, MoveVerdict, PrimitiveTables,
};
use crate::search::astar::heuristic::{target_angle_acceptance, SearchHeuristic};
use crate::search::astar::window::{window_area, RoutingBounds};
use crate::search::geometry::{
    compress_grid_waypoints, polyline_self_intersects, push_if_different,
};
use crate::search::state::{find_primitive, RouteResult, RouteSearchStats, SearchFailure, State};
use rustc_hash::{FxHashMap, FxHashSet};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::time::Instant;

#[derive(Clone, Copy, Debug)]
pub(crate) struct OpenEntry {
    pub(crate) f_score: f64,
    pub(crate) tie_score: f64,
    pub(crate) g_score: f64,
    pub(crate) counter: u32,
    pub(crate) generation: u32,
    pub(crate) idx: usize,
}

impl Eq for OpenEntry {}

impl PartialEq for OpenEntry {
    fn eq(&self, other: &Self) -> bool {
        self.f_score == other.f_score && self.counter == other.counter
    }
}

impl Ord for OpenEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .partial_cmp(&self.f_score)
            .unwrap_or(Ordering::Equal)
            .then_with(|| {
                other
                    .tie_score
                    .partial_cmp(&self.tie_score)
                    .unwrap_or(Ordering::Equal)
            })
            .then_with(|| other.counter.cmp(&self.counter))
    }
}

impl PartialOrd for OpenEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub(crate) struct IndexedOpenSet {
    pub(crate) heap: Vec<OpenEntry>,
    pub(crate) positions: Vec<usize>,
}

impl IndexedOpenSet {
    pub(crate) fn new(state_count: usize) -> Self {
        Self {
            heap: Vec::new(),
            positions: vec![NO_HEAP_POSITION; state_count],
        }
    }

    pub(crate) fn len(&self) -> usize {
        self.heap.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.heap.is_empty()
    }

    pub(crate) fn push_or_decrease(&mut self, entry: OpenEntry) -> bool {
        let Some(position) = self.positions.get(entry.idx).copied() else {
            return false;
        };
        if position == NO_HEAP_POSITION {
            self.heap.push(entry);
            let new_position = self.heap.len() - 1;
            self.positions[entry.idx] = new_position;
            self.sift_up(new_position);
            return true;
        }

        if !entry_is_better(&entry, &self.heap[position]) {
            return false;
        }
        self.heap[position] = entry;
        self.sift_up(position);
        true
    }

    pub(crate) fn pop(&mut self) -> Option<OpenEntry> {
        if self.is_empty() {
            return None;
        }
        let popped = self.heap.swap_remove(0);
        self.positions[popped.idx] = NO_HEAP_POSITION;
        if !self.heap.is_empty() {
            self.positions[self.heap[0].idx] = 0;
            self.sift_down(0);
        }
        Some(popped)
    }

    pub(crate) fn peek(&self) -> Option<&OpenEntry> {
        self.heap.first()
    }

    pub(crate) fn sift_up(&mut self, mut position: usize) {
        while position > 0 {
            let parent = (position - 1) / 2;
            if !entry_is_better(&self.heap[position], &self.heap[parent]) {
                break;
            }
            self.swap_positions(position, parent);
            position = parent;
        }
    }

    pub(crate) fn sift_down(&mut self, mut position: usize) {
        loop {
            let left = position * 2 + 1;
            let right = left + 1;
            let mut best = position;
            if left < self.heap.len() && entry_is_better(&self.heap[left], &self.heap[best]) {
                best = left;
            }
            if right < self.heap.len() && entry_is_better(&self.heap[right], &self.heap[best]) {
                best = right;
            }
            if best == position {
                break;
            }
            self.swap_positions(position, best);
            position = best;
        }
    }

    pub(crate) fn swap_positions(&mut self, a: usize, b: usize) {
        self.heap.swap(a, b);
        self.positions[self.heap[a].idx] = a;
        self.positions[self.heap[b].idx] = b;
    }
}

pub(crate) fn entry_is_better(candidate: &OpenEntry, current: &OpenEntry) -> bool {
    candidate.cmp(current) == Ordering::Greater
}

/// Builds the per-search dense obstacle grid and per-search state storage
/// for one bounded window: `DenseSearchStorage` (g-costs, parent links,
/// the closed bitset) and `DenseRoutingGrid` (blocked/history/congestion
/// bitmaps, expanded for dynamic obstacles and opened port cells). Returns
/// `None`, with `stats.dense_grid_build_failures` incremented, if either
/// construction fails -- unchanged from the loop's own inline checks
/// (dense_storage_cap logs under `search_failure_diag`; the grid's own
/// build failure does not). `ignores_dynamic_obstacles` is threaded
/// through unchanged; it is only consulted later, by the pop-diagnostic.
/// Shared with `crate::search::grid_dijkstra`, which builds the same grid
/// for its own single full-grid attempt.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn build_search_grid(
    obstacle_map: &ObstacleMap,
    bounds: RoutingBounds,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
    ignores_dynamic_obstacles: bool,
    source: State,
    target: State,
    stats: &mut RouteSearchStats,
) -> Option<(DenseSearchStorage, DenseRoutingGrid, bool)> {
    let Some(storage) = DenseSearchStorage::new(bounds, config.max_dense_states) else {
        // Silent before 2026-09-16: a window whose 8 x area exceeds
        // `max_dense_states` failed with 0 expansions and no trace
        // (multiportmmi_128x128, heater-to-MMI nets). Now counted and,
        // under `router.diagnostics.search_failure_diag`, reported.
        stats.dense_grid_build_failures += 1;
        if config.diagnostics.search_failure_diag {
            let area = window_area(bounds) as u64;
            eprintln!(
                    "search-failure kind=dense_storage_cap window=[{}..{}]x[{}..{}] area_cells={} states={} max_dense_states={} source=({},{}) target=({},{})",
                    bounds.min_x,
                    bounds.max_x,
                    bounds.min_y,
                    bounds.max_y,
                    area,
                    area * 8,
                    config.max_dense_states,
                    source.x,
                    source.y,
                    target.x,
                    target.y
                );
        }
        return None;
    };
    stats.dense_search_states = storage.state_count();
    stats.dense_search_storage_bytes = storage.allocated_bytes();
    let dense_grid = match DenseRoutingGrid::from_obstacle_map_with_dynamic_expansion(
        obstacle_map,
        bounds,
        port_open_cells,
        config.max_dense_obstacle_cells,
        config.ignore_dynamic_obstacles,
        config.history_weight > 0.0,
        config.long_straight_congestion_weight > 0.0,
        dynamic_expansion_radius_cells,
        dynamic_clearance_exempt_cells,
    ) {
        Some(grid) => grid,
        None => {
            stats.dense_grid_build_failures += 1;
            return None;
        }
    };
    stats.dense_grid_cells = dense_grid.blocked_count();
    stats.dense_grid_build_time_us = dense_grid.build_time_us();
    Some((storage, dense_grid, ignores_dynamic_obstacles))
}

/// Seeds the source state (g = 0) into Tier 1's open set, exactly like a
/// plain A* seeding its start node -- the source can never itself carry
/// crossing bookkeeping, so this never touches Tier 2. Returns the
/// source's dense-array index, needed again at goal reconstruction. Shared
/// with `crate::search::grid_dijkstra`, whose zero heuristic makes the
/// seeded `f_score` equal to the source's g-cost of 0.
pub(crate) fn seed_open_set(
    storage: &mut DenseSearchStorage,
    tier1_open: &mut OpenSet,
    source: State,
    search_heuristic: &SearchHeuristic,
    config: &AStarConfig,
    stats: &mut RouteSearchStats,
    counter: &mut u32,
) -> Option<usize> {
    let source_idx = storage.state_to_idx(source)?;
    storage.g_costs[source_idx] = 0.0;
    let source_generation = next_search_generation(counter)?;
    storage.best_generation[source_idx] = source_generation;
    stats.best_cost_updates += 1;
    tier1_open.push(OpenEntry {
        f_score: cost::heuristic_estimate(search_heuristic, source),
        tie_score: heap_tie_score(0.0, config.heap_tie_breaker),
        g_score: 0.0,
        counter: source_generation,
        generation: source_generation,
        idx: source_idx,
    });
    stats.heap_pushes += 1;
    stats.max_heap_size = stats.max_heap_size.max(tier1_open.len());
    Some(source_idx)
}

#[inline]
pub(crate) fn heap_tie_score(g_score: f64, tie_breaker: HeapTieBreaker) -> f64 {
    match tie_breaker {
        HeapTieBreaker::SmallerG => g_score,
        HeapTieBreaker::LargerG => -g_score,
    }
}

pub(crate) fn next_search_generation(counter: &mut u32) -> Option<u32> {
    if *counter == NO_GENERATION {
        return None;
    }
    let current = *counter;
    *counter = counter.checked_add(1)?;
    Some(current)
}

pub(crate) enum OpenSet {
    Duplicate(BinaryHeap<OpenEntry>),
    Indexed(IndexedOpenSet),
}

impl OpenSet {
    pub(crate) fn new(use_indexed_heap: bool, state_count: usize) -> Self {
        if use_indexed_heap {
            Self::Indexed(IndexedOpenSet::new(state_count))
        } else {
            Self::Duplicate(BinaryHeap::new())
        }
    }

    pub(crate) fn push(&mut self, entry: OpenEntry) -> bool {
        match self {
            Self::Duplicate(heap) => {
                heap.push(entry);
                true
            }
            Self::Indexed(heap) => heap.push_or_decrease(entry),
        }
    }

    pub(crate) fn pop(&mut self) -> Option<OpenEntry> {
        match self {
            Self::Duplicate(heap) => heap.pop(),
            Self::Indexed(heap) => heap.pop(),
        }
    }

    pub(crate) fn peek(&self) -> Option<&OpenEntry> {
        match self {
            Self::Duplicate(heap) => heap.peek(),
            Self::Indexed(heap) => heap.peek(),
        }
    }

    pub(crate) fn len(&self) -> usize {
        match self {
            Self::Duplicate(heap) => heap.len(),
            Self::Indexed(heap) => heap.len(),
        }
    }
}

// The single A* search kernel for single-net routing. Every production
// call site reaches it via `crate::search::AStarSearch`'s `NetSearch` impl;
// the crate's own stable `route_single_net_with_config`-family entry
// points delegate to it as well.
//
// Every step behaves exactly like a plain, crossing-unaware A* search --
// dense-array `DenseSearchStorage`/`OpenSet` state, no extra bookkeeping --
// until an accepted primitive's destination is blocked or the current state
// already carries a non-default `CrossingExtension` (meaning its own path
// has already crossed something). Only then does the kernel consult a
// pluggable `CrossingLegalityHook` and, if it accepts, store the resulting
// state in a small side table (Tier 2) instead of the dense array (Tier 1).
// `NoCrossingHook` (crossings disabled) never does real work in that hook at
// all, so crossing-disabled routing is the same code path a plain kernel
// would have been, at the same cost; `LiveCrossingHook` (crossings enabled)
// reuses the real crossing-legality functions (`crossing_no_contact_outcome`,
// `crossing_move_outcome_with_segments`) unchanged.
//
// Two design points worth knowing when reading this module:
// - Tier 1 honors `AStarConfig::use_indexed_heap` via the plain `OpenSet`/`IndexedOpenSet`
//   types (which gained a `peek` method for this). Tier 2 (a small minority
//   of states in any real search) uses a plain `BinaryHeap<OpenEntry>` --
//   never slower than what the old crossing kernel used unconditionally for
//   *every* state. The two heaps are merged each iteration by peeking both
//   and popping whichever holds the better candidate.
// - `unified_candidate_hits_active_local_crossing_reservation` (the local
//   self-overlap guard preventing a route from illegally crossing the same
//   partner twice) walks `UnifiedExtendedNode`'s own parent chain and stops
//   the instant it reaches a Tier-1 (dense) ancestor, since Tier-1 states
//   structurally never carry a reservation -- bounded by how far into an
//   active crossing corridor the current state is, not by the whole route.
// - `CrossingExtension::straight_run_cells` is tracked for Tier-1 states too
//   (via the `dense_straight_run` side array, gated on the `H::TRACKS_STRAIGHT_RUN`
//   associated const so it costs nothing when crossings are disabled) --
//   not just for Tier-2 ones. A route's straight-run margin going into its
//   *first* crossing depends on geometry from before that crossing ever
//   started, so a state that has never crossed anything still needs an
//   accurate count the instant it tries to. Migration's own benchmark
//   ladder is what caught this: `benes_4x4` started failing with
//   `"insufficient_straight_margin"` crossing rejections until this was
//   added, because the earlier bounded-prototype fixtures never had a long
//   enough straight approach to expose the gap.

/// Identifies a state the unified kernel has reached: either a Tier-1
/// dense-array index, or an index into the Tier-2 `UnifiedExtendedNode`
/// arena. Reused as the `idx` payload of the existing `OpenEntry` for
/// both tiers' open sets -- exactly how today's crossing kernel already
/// reuses `OpenEntry.idx` to mean "index into its own `nodes` arena"
/// rather than a dense grid index.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum UnifiedOpenRef {
    Dense(usize),
    Extended(usize),
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum UnifiedParentRef {
    Dense(usize),
    Extended(usize),
}

pub(crate) struct UnifiedExtendedNode {
    pub(crate) state: State,
    pub(crate) extension: CrossingExtension,
    pub(crate) parent: UnifiedParentRef,
    pub(crate) primitive_id: u16,
    pub(crate) g_score: f64,
    pub(crate) active_local_reservation_keys: Vec<CellKey>,
    pub(crate) pending_local_reservation_keys: Vec<CellKey>,
    /// Cumulative legalized crossings along this node's parent chain.
    /// Maintained only under `router.diagnostics.search_failure_diag` (0
    /// otherwise); powers the best-crossing-path dump on failure.
    pub(crate) crossings: u16,
    /// Index (into the extended arena) of the nearest node on this node's
    /// parent chain, itself included, that carries a reservation key;
    /// `NO_RESERVATION_ANCESTOR` when no node up to the Tier-1 root does.
    /// The two parent-chain walks (own-window re-entry, own window
    /// overlap) follow these links, so they visit only the key-bearing
    /// nodes of a chain instead of every node (measured on 2026-11-05:
    /// with a cumulative flag per node instead of this link, the two walks
    /// were 41 % of a discover run's instructions, because every chain
    /// below a crossing kept the flag). Same nodes checked, same answers.
    pub(crate) reservation_ancestor: u32,
    /// Bounding box of `active_local_reservation_keys` (empty when the list
    /// is). The own-window re-entry check tests a candidate's witness cells
    /// against this box before scanning the keys, so a chain of several
    /// reservation windows costs a few comparisons per candidate instead of
    /// keys x witnesses (measured on 2026-11-05: that product was 17 % of
    /// the instructions of a discover run). Pure prefilter, same answers.
    pub(crate) active_key_bounds: KeyBounds,
}

/// Inclusive bounding box of a set of packed cell keys; `min > max` when
/// the set is empty.
#[derive(Clone, Copy, Debug)]
pub(crate) struct KeyBounds {
    pub(crate) min_x: i32,
    pub(crate) min_y: i32,
    pub(crate) max_x: i32,
    pub(crate) max_y: i32,
}

impl KeyBounds {
    pub(crate) fn of(keys: &[CellKey]) -> Self {
        let mut bounds = Self {
            min_x: i32::MAX,
            min_y: i32::MAX,
            max_x: i32::MIN,
            max_y: i32::MIN,
        };
        for &key in keys {
            let (x, y) = unpack_xy(key);
            bounds.min_x = bounds.min_x.min(x);
            bounds.min_y = bounds.min_y.min(y);
            bounds.max_x = bounds.max_x.max(x);
            bounds.max_y = bounds.max_y.max(y);
        }
        bounds
    }

    #[inline]
    pub(crate) fn contains(&self, x: i32, y: i32) -> bool {
        x >= self.min_x && x <= self.max_x && y >= self.min_y && y <= self.max_y
    }
}

pub(crate) const NO_RESERVATION_ANCESTOR: u32 = u32::MAX;

/// The `reservation_ancestor` link of a node about to be pushed at index
/// `own_idx` with the given keys and parent.
pub(crate) fn reservation_ancestor_from(
    own_idx: usize,
    parent: UnifiedParentRef,
    active: &[CellKey],
    pending: &[CellKey],
    extended_nodes: &[UnifiedExtendedNode],
) -> u32 {
    if !active.is_empty() || !pending.is_empty() {
        return u32::try_from(own_idx).unwrap_or(NO_RESERVATION_ANCESTOR);
    }
    match parent {
        UnifiedParentRef::Dense(_) => NO_RESERVATION_ANCESTOR,
        UnifiedParentRef::Extended(idx) => extended_nodes[idx].reservation_ancestor,
    }
}

/// Iterates the key-bearing nodes of `current`'s parent chain, nearest
/// first, following the `reservation_ancestor` links.
pub(crate) fn reservation_nodes(
    current: UnifiedOpenRef,
    extended_nodes: &[UnifiedExtendedNode],
) -> impl Iterator<Item = &UnifiedExtendedNode> {
    let mut cursor = match current {
        UnifiedOpenRef::Extended(ext_idx) => extended_nodes[ext_idx].reservation_ancestor,
        UnifiedOpenRef::Dense(_) => NO_RESERVATION_ANCESTOR,
    };
    std::iter::from_fn(move || {
        if cursor == NO_RESERVATION_ANCESTOR {
            return None;
        }
        let node = &extended_nodes[cursor as usize];
        cursor = match node.parent {
            UnifiedParentRef::Dense(_) => NO_RESERVATION_ANCESTOR,
            UnifiedParentRef::Extended(idx) => extended_nodes[idx].reservation_ancestor,
        };
        Some(node)
    })
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
/// The A* search itself: build the dense search grid and the per-angle
/// primitive tables, seed the open set, then per iteration pop the best
/// entry across the two open tiers, stop on the goal, generate the
/// primitive moves, check each one's legality, compute its step cost and
/// push or improve the resulting entry. The timeout and iteration-budget
/// checks sit at the top of the iteration; every diagnostic mechanism is
/// behind its own `KernelDiagnostics` flag.
pub(crate) fn run<H: CrossingLegalityHook>(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    routing_bounds: Option<RoutingBounds>,
    stats: &mut RouteSearchStats,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
    hook: &H,
) -> Option<RouteResult> {
    // Until this attempt ends in the loop below, it has not searched: every
    // early return of the setup leaves this reason, not that of an earlier
    // attempt.
    stats.failure = Some(SearchFailure::NotSearched);
    let bounds = search_bounds(obstacle_map, routing_bounds, source, target)?;
    let (storage, dense_grid, ignore_dyn_flag) = build_search_grid(
        obstacle_map,
        bounds,
        port_open_cells,
        config,
        dynamic_expansion_radius_cells,
        dynamic_clearance_exempt_cells,
        hook.ignores_dynamic_obstacles(),
        source,
        target,
        stats,
    )?;
    if config.diagnostics.window_reachability_diag {
        trace_window_reachability(&dense_grid, obstacle_map, source, target, config);
    }
    let search_heuristic = SearchHeuristic::new(target, primitives, config);
    let tables = PrimitiveTables::build(
        primitives,
        config.bend_weight,
        config.proactive_congestion_radius_cells,
    );
    let accepted_target_angles = target_angle_acceptance(target, config);
    // Everything a single move's legality check reads that never
    // changes during the search (see `expansion::move_is_legal`).
    let move_context = MoveContext {
        dense_grid: &dense_grid,
        config,
        hook,
        bounds,
        source,
        target,
        target_tolerance: config.target_tolerance_cells.max(0),
        accepted_target_angles: &accepted_target_angles,
    };
    let expansion = ExpansionEnv {
        move_context: &move_context,
        tables: &tables,
        heuristic: &search_heuristic,
        obstacle_map,
        port_open_cells,
        grid_size_um: primitives.grid_size_um(),
    };
    let mut frontier = Frontier::new::<H>(storage, config);
    let probe_cells: Vec<(i32, i32)> = config.diagnostics.probe_cells.clone();
    let mut diag = SearchDiagnostics::new(config, &probe_cells);
    // Everything the failure and probe reports read that never changes
    // during the search (see `diagnostics::print_search_failure_report`).
    let failure_env = SearchFailureEnv {
        search_seq: diag.search_seq,
        obstacle_map,
        port_open_cells,
        dense_grid: &dense_grid,
        source,
        target,
        bounds,
        probe_cells: &probe_cells,
        failure_map: config.diagnostics.search_failure_map.as_deref(),
    };
    let source_idx = seed_open_set(
        &mut frontier.storage,
        &mut frontier.tier1_open,
        source,
        &search_heuristic,
        config,
        stats,
        &mut frontier.counter,
    )?;

    let mut iterations = 0usize;
    let ending = SearchEnd {
        config,
        loop_start: config.collect_detailed_timing.then(Instant::now),
        timeout_start: (config.max_search_time_ms > 0).then(Instant::now),
        failure_env: &failure_env,
        whole_map: routing_bounds.is_none(),
    };

    while let Some((entry, current_ref)) = frontier.pop_best() {
        stats.heap_pops += 1;
        iterations += 1;
        if let Some(kind) = ending.limit_reached(iterations) {
            ending.abandon(kind, iterations, &frontier, &diag, stats);
            return None;
        }
        let Some((state, current_extension, current_g)) =
            frontier.popped_state::<H>(&entry, current_ref, &mut diag, ignore_dyn_flag, stats)
        else {
            continue;
        };

        let at_goal = goal_reached(&move_context, state, current_extension);
        if diag.failure_diag && !at_goal && within_target_tolerance(&move_context, state) {
            diag.note_goal_miss(accepted_target_angles[state.angle as usize]);
        }
        if at_goal {
            ending.add_loop_time(stats);
            return route_to_goal(
                &failure_env,
                source_idx,
                (state, current_ref, current_g),
                primitives,
                &diag,
                &frontier,
                stats,
            );
        }

        frontier.close(current_ref, state, current_extension, current_g)?;
        stats.expanded_states += 1;
        if diag.failure_diag {
            diag.explored.note(state);
        }
        expand_state(
            &expansion,
            &mut frontier,
            &mut diag,
            (state, current_extension, current_g, current_ref),
            stats,
        )?;
    }

    ending.abandon("open_set_exhausted", iterations, &frontier, &diag, stats);
    None
}

/// The clocks of one search and the way it ends without a route.
struct SearchEnd<'a> {
    config: &'a AStarConfig,
    loop_start: Option<Instant>,
    timeout_start: Option<Instant>,
    failure_env: &'a SearchFailureEnv<'a>,
    /// The search has no window: its bounds are the map.
    whole_map: bool,
}

impl SearchEnd<'_> {
    fn add_loop_time(&self, stats: &mut RouteSearchStats) {
        if let Some(loop_start) = self.loop_start.as_ref() {
            stats.search_loop_time_us += loop_start.elapsed().as_micros();
        }
    }

    /// The limit the search has run into, if any: the iteration cap or,
    /// checked every few iterations, the time limit.
    #[inline]
    fn limit_reached(&self, iterations: usize) -> Option<&'static str> {
        if iterations > self.config.max_iterations {
            return Some("iteration_cap");
        }
        if should_check_timeout(iterations, self.config)
            && search_timed_out(self.timeout_start.as_ref(), self.config)
        {
            return Some("timeout");
        }
        None
    }

    /// The search ends without a route: the loop time, the timeout trace
    /// and the failure report.
    fn abandon(
        &self,
        kind: &str,
        iterations: usize,
        frontier: &Frontier,
        diag: &SearchDiagnostics,
        stats: &mut RouteSearchStats,
    ) {
        self.add_loop_time(stats);
        stats.failure = Some(match kind {
            "timeout" => SearchFailure::TimedOut,
            "iteration_cap" => SearchFailure::BudgetRanOut,
            _ if self.whole_map => SearchFailure::NoRoute,
            _ => SearchFailure::WindowExhausted,
        });
        if kind == "timeout" {
            trace_search_timeout(
                "unified_astar",
                self.config,
                stats,
                iterations,
                frontier.open_len(),
            );
        }
        diag.report_failure(self.failure_env, kind, iterations, frontier, stats);
    }
}

/// The window of a search: the given bounds when both ends lie in them,
/// the whole map when none are given.
fn search_bounds(
    obstacle_map: &ObstacleMap,
    routing_bounds: Option<RoutingBounds>,
    source: State,
    target: State,
) -> Option<RoutingBounds> {
    let Some(bounds) = routing_bounds else {
        return Some(RoutingBounds {
            min_x: 0,
            max_x: obstacle_map.width() - 1,
            min_y: 0,
            max_y: obstacle_map.height() - 1,
        });
    };
    if !bounds.contains(source.x, source.y) || !bounds.contains(target.x, target.y) {
        return None;
    }
    Some(bounds)
}

/// `reachability_diag`: whether the target is reachable in the window at
/// all, by a breadth-first walk over its free cells.
#[cold]
fn trace_window_reachability(
    dense_grid: &DenseRoutingGrid,
    obstacle_map: &ObstacleMap,
    source: State,
    target: State,
    config: &AStarConfig,
) {
    let (reachable, bfs_us, visited) =
        cell_reachability(dense_grid, obstacle_map, source, target, config);
    eprintln!(
        "window-reachability-bfs reachable={} bfs_us={} visited={} cells={}",
        reachable,
        bfs_us,
        visited,
        dense_grid.width as i64 * dense_grid.height as i64
    );
}

/// The route to the goal state, with the reconstruction time in its
/// statistics when detailed timing is collected.
fn route_to_goal(
    failure_env: &SearchFailureEnv<'_>,
    source_idx: usize,
    (state, reached, reached_g): (State, UnifiedOpenRef, f64),
    primitives: &PrimitiveLibrary,
    diag: &SearchDiagnostics,
    frontier: &Frontier,
    stats: &mut RouteSearchStats,
) -> Option<RouteResult> {
    // Harness: probe cells report on SUCCESS too (where did the
    // search go / not go), not only on failure.
    print_probe_success_report(&mut std::io::stderr(), failure_env, state, &diag.probe_ring);
    let reconstruction_start = diag.collect_detailed_timing.then(Instant::now);
    let mut route = match reconstruct_route_unified(
        source_idx,
        reached,
        reached_g,
        failure_env.target,
        primitives,
        stats.clone(),
        &frontier.storage,
        &frontier.extended_nodes,
    ) {
        Ok(route) => route,
        Err(refusal) => return refusal.count(stats),
    };
    if let Some(reconstruction_start) = reconstruction_start {
        route.stats.reconstruction_time_us += reconstruction_start.elapsed().as_micros();
    }
    Some(route)
}

/// What one expansion reads that never changes during the search.
struct ExpansionEnv<'a, H: CrossingLegalityHook> {
    move_context: &'a MoveContext<'a, H>,
    tables: &'a PrimitiveTables<'a>,
    heuristic: &'a SearchHeuristic,
    obstacle_map: &'a ObstacleMap,
    port_open_cells: Option<&'a FxHashSet<CellKey>>,
    grid_size_um: f64,
}

/// The two open tiers and the per-state bookkeeping of one search.
struct Frontier {
    storage: DenseSearchStorage,
    tier1_open: OpenSet,
    tier2_open: BinaryHeap<OpenEntry>,
    /// Tier 1's own `straight_run_cells` count, needed the instant a
    /// Tier-1 state first attempts a crossing (its `CrossingExtension` is
    /// otherwise always the default, but a crossing's straight-run margin
    /// depends on the geometry leading up to that point, not just from
    /// the moment a crossing corridor starts). Compiled away entirely
    /// when `H::TRACKS_STRAIGHT_RUN` is `false` (crossings disabled).
    dense_straight_run: Vec<i32>,
    extended_nodes: Vec<UnifiedExtendedNode>,
    /// Merged best-cost + closed bookkeeping for extension-carrying states
    /// ((best_g, closed)): in discover mode the straight-run tracking
    /// makes most states extended, and the previous two separate hash
    /// structures cost two probes per touch plus rehash growth from empty
    /// (measured ~10% of kernel time). Pre-sized to skip the growth
    /// ladder; semantics identical.
    /// Capacity from the window: in discover mode nearly every touched state
    /// is extended, and growing from 4096 by doubling cost 5 % of a run in
    /// rehashes (perf 2026-10-30). One eighth of the state count (one
    /// heading per cell) is a safe first size, capped so a full-grid window
    /// cannot reserve gigabytes; the map still grows when it must.
    extended_state: FxHashMap<(State, CrossingExtension), (f64, bool)>,
    counter: u32,
}

impl Frontier {
    fn new<H: CrossingLegalityHook>(storage: DenseSearchStorage, config: &AStarConfig) -> Self {
        let dense_straight_run: Vec<i32> = if H::TRACKS_STRAIGHT_RUN {
            vec![0; storage.state_count()]
        } else {
            Vec::new()
        };
        let extended_capacity = (storage.state_count() / 8).clamp(4096, 1 << 22);
        let tier1_open = OpenSet::new(config.use_indexed_heap, storage.state_count());
        Self {
            storage,
            tier1_open,
            tier2_open: BinaryHeap::new(),
            dense_straight_run,
            extended_nodes: Vec::new(),
            extended_state: FxHashMap::with_capacity_and_hasher(
                extended_capacity,
                Default::default(),
            ),
            counter: 0,
        }
    }

    fn open_len(&self) -> usize {
        self.tier1_open.len() + self.tier2_open.len()
    }

    /// Pop the best entry across the two open tiers; a tie goes to tier 1.
    #[inline]
    fn pop_best(&mut self) -> Option<(OpenEntry, UnifiedOpenRef)> {
        let take_tier1 = match (self.tier1_open.peek(), self.tier2_open.peek()) {
            (Some(t1), Some(t2)) => entry_is_better(t1, t2) || t1 == t2,
            (Some(_), None) => true,
            (None, Some(_)) => false,
            (None, None) => return None,
        };
        if take_tier1 {
            let entry = self.tier1_open.pop().expect("peeked Some above");
            let idx = entry.idx;
            Some((entry, UnifiedOpenRef::Dense(idx)))
        } else {
            let entry = self.tier2_open.pop().expect("peeked Some above");
            let idx = entry.idx;
            Some((entry, UnifiedOpenRef::Extended(idx)))
        }
    }

    /// The state of a popped entry with its extension and cost; `None`
    /// for an entry that a better one superseded or whose state is closed.
    #[inline]
    fn popped_state<H: CrossingLegalityHook>(
        &self,
        entry: &OpenEntry,
        current_ref: UnifiedOpenRef,
        diag: &mut SearchDiagnostics,
        ignore_dyn_flag: bool,
        stats: &mut RouteSearchStats,
    ) -> Option<(State, CrossingExtension, f64)> {
        match current_ref {
            UnifiedOpenRef::Dense(idx) => {
                if self.storage.best_generation[idx] != entry.generation {
                    stats.skipped_duplicate_heap_entries += 1;
                    stats.stale_generation_heap_entries += 1;
                    return None;
                }
                if self.storage.closed.get(idx) {
                    stats.skipped_duplicate_heap_entries += 1;
                    stats.closed_heap_entries += 1;
                    return None;
                }
                let straight_run_cells = if H::TRACKS_STRAIGHT_RUN {
                    self.dense_straight_run[idx]
                } else {
                    0
                };
                Some((
                    self.storage.idx_to_state(idx),
                    CrossingExtension {
                        straight_run_cells,
                        ..CrossingExtension::default()
                    },
                    self.storage.g_costs[idx],
                ))
            }
            UnifiedOpenRef::Extended(ext_idx) => {
                let node = &self.extended_nodes[ext_idx];
                let key = (node.state, node.extension);
                let bookkeeping = self.extended_state.get(&key).copied();
                if let Some(th) = diag.pop_diag_below_y {
                    if node.state.y < th && diag.pop_diag_lines < 200 {
                        diag.pop_diag_lines += 1;
                        eprintln!("pop-diag seq={} ignore_dyn={} tier2 pop state=({},{},{}) g={:.1} bookkeeping={:?} pending={}", diag.search_seq, ignore_dyn_flag, node.state.x, node.state.y, node.state.angle, entry.g_score, bookkeeping, node.extension.pending_after_crossing_cells);
                    }
                }
                if entry.g_score > bookkeeping.map_or(f64::INFINITY, |(g, _)| g) + 1.0e-9 {
                    stats.skipped_duplicate_heap_entries += 1;
                    stats.stale_generation_heap_entries += 1;
                    return None;
                }
                if bookkeeping.is_some_and(|(_, closed)| closed) {
                    stats.skipped_duplicate_heap_entries += 1;
                    stats.closed_heap_entries += 1;
                    return None;
                }
                Some((node.state, node.extension, node.g_score))
            }
        }
    }

    /// Close the state that is expanded next. `None` is the dense
    /// storage's refusal, which abandons the search.
    #[inline]
    fn close(
        &mut self,
        current_ref: UnifiedOpenRef,
        state: State,
        extension: CrossingExtension,
        g_score: f64,
    ) -> Option<()> {
        match current_ref {
            UnifiedOpenRef::Dense(idx) => self.storage.closed.set(idx)?,
            UnifiedOpenRef::Extended(_) => {
                self.extended_state
                    .entry((state, extension))
                    .and_modify(|(_, closed)| *closed = true)
                    .or_insert((g_score, true));
            }
        }
        Some(())
    }
}

/// The switches and counters of one search's diagnostics.
struct SearchDiagnostics {
    /// Search-failure diagnosis (owner request 2026-09-01, after a failed
    /// search's "why" -- proven-empty reachable space vs iteration cap vs
    /// timeout -- was invisible and cost a day of misdirected budget
    /// experiments): under `router.diagnostics.search_failure_diag` every
    /// failing search prints its termination kind plus the bounding box of
    /// the explored region, which localizes the wall the frontier dies at.
    failure_diag: bool,
    /// `AStarConfig::collect_detailed_timing`, for the reconstruction time.
    collect_detailed_timing: bool,
    explored: ExploredBox,
    /// Target-ring diagnosis (owner request 2026-09-02): for the 5x5 cells
    /// around the target, count what happened to every successor attempt
    /// landing there, so a failing search names the check that seals the
    /// goal entry instead of leaving it to interpretation.
    /// Slots: 0=generated 1=accepted 2=footprint 3=hook 4=closed 5=pruned 6=reservation
    target_ring: [[u32; 7]; 25],
    goal_miss_angle: u32,
    goal_miss_hook: u32,
    /// Blocker lines are capped PER ring/probe slot (not globally), so
    /// landings from one side cannot starve the others of diagnostics.
    ring_blocker_lines: FxHashMap<usize, u32>,
    /// Names the branch that abandons an eager completion chain (the
    /// silent killer of consecutive crossings), under
    /// `KernelDiagnostics::chain_diag`.
    chain_diag: bool,
    move_diag_cell: Option<(i32, i32)>,
    /// Per-process search sequence number so diagnostic lines from
    /// different searches can be told apart in a shared stderr stream.
    search_seq: u64,
    /// `KernelDiagnostics::pop_diag_below_y = Some(y)` logs every Tier-2
    /// push/pop/skip whose state lies below that y (first 200).
    pop_diag_below_y: Option<i32>,
    pop_diag_lines: u32,
    /// Best-crossing-path tracking (owner request 2026-09-02): remember
    /// the accepted state with the most legalized crossings so a failing
    /// search can dump that path -- its endpoint is the first crossing
    /// the search could not get past.
    /// (Dense/Tier-1 states are crossing-free by construction -- their
    /// parents are always dense -- so only extended nodes carry counts.)
    best_crossings: u16,
    best_crossing_ref: Option<usize>,
    /// Probe cells (`KernelDiagnostics::probe_cells`) get the same
    /// landing counters as the target ring: slot 25.. in
    /// `target_ring`-like storage.
    probe_index: FxHashMap<(i32, i32), usize>,
    probe_ring: Vec<[u32; 7]>,
}

impl SearchDiagnostics {
    fn new(config: &AStarConfig, probe_cells: &[(i32, i32)]) -> Self {
        static SEARCH_SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let search_seq = SEARCH_SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        CURRENT_SEARCH_SEQ.with(|c| c.set(search_seq));
        Self {
            failure_diag: config.diagnostics.search_failure_diag,
            collect_detailed_timing: config.collect_detailed_timing,
            explored: ExploredBox::new(),
            target_ring: [[0u32; 7]; 25],
            goal_miss_angle: 0,
            goal_miss_hook: 0,
            ring_blocker_lines: FxHashMap::default(),
            chain_diag: config.diagnostics.chain_diag,
            move_diag_cell: config.diagnostics.move_diag_cell,
            search_seq,
            pop_diag_below_y: config.diagnostics.pop_diag_below_y,
            pop_diag_lines: 0,
            best_crossings: 0,
            best_crossing_ref: None,
            probe_index: probe_cells
                .iter()
                .enumerate()
                .map(|(i, cell)| (*cell, 25 + i))
                .collect(),
            probe_ring: vec![[0u32; 7]; probe_cells.len()],
        }
    }

    /// Count a state inside the target tolerance that is not the goal:
    /// at a heading the target does not accept, or kept out by the hook.
    fn note_goal_miss(&mut self, heading_accepted: bool) {
        if heading_accepted {
            self.goal_miss_hook += 1;
        } else {
            self.goal_miss_angle += 1;
        }
    }

    /// The failure report of a search that ends without a route, when the
    /// search-failure diagnostics are on.
    fn report_failure(
        &self,
        env: &SearchFailureEnv<'_>,
        kind: &str,
        iterations: usize,
        frontier: &Frontier,
        stats: &RouteSearchStats,
    ) {
        if !self.failure_diag {
            return;
        }
        print_search_failure_report(
            &mut std::io::stderr(),
            env,
            kind,
            &SearchFailureState {
                iterations,
                explored: self.explored,
                target_ring: &self.target_ring,
                probe_ring: &self.probe_ring,
                goal_miss_angle: self.goal_miss_angle,
                goal_miss_hook: self.goal_miss_hook,
                best_crossings: self.best_crossings,
                best_crossing_ref: self.best_crossing_ref,
                storage: &frontier.storage,
                extended_nodes: &frontier.extended_nodes,
            },
            stats,
        );
    }
}

/// Generate the moves of a closed state, check each one's legality and
/// push or improve the entry it leads to. `None` abandons the search (a
/// coordinate or generation overflow).
fn expand_state<H: CrossingLegalityHook>(
    env: &ExpansionEnv<'_, H>,
    frontier: &mut Frontier,
    diag: &mut SearchDiagnostics,
    (state, current_extension, current_g, current_ref): (
        State,
        CrossingExtension,
        f64,
        UnifiedOpenRef,
    ),
    stats: &mut RouteSearchStats,
) -> Option<()> {
    let move_context = env.move_context;
    let config = move_context.config;
    let tables = env.tables;
    let angle = state.angle as usize;
    let neighbor_loop_start =
        (config.collect_detailed_timing && config.diagnostics.hot_loop_timing).then(Instant::now);
    let mut neighbor_loop_heap_time_us = 0u128;
    let mut neighbor_loop_legality_time_us = 0u128;
    let switches = DiagSwitches {
        failure_diag: diag.failure_diag,
        chain_diag: diag.chain_diag,
        search_seq: diag.search_seq,
        pop_diag_below_y: diag.pop_diag_below_y,
    };
    let move_diag_cell = diag.move_diag_cell;

    for candidate in candidate_moves(
        tables.buckets[angle],
        &tables.metadata[angle],
        &tables.profiles[angle],
        &tables.crossings[angle],
        &tables.lateral[angle],
        state,
        move_context.target,
        env.grid_size_um,
        config.primitive_ordering,
    ) {
        stats.generated_neighbors += 1;
        stats.primitive_generated_by_class[candidate.class] += 1;

        let mut move_diagnostics = MoveDiagnostics {
            failure_diag: switches.failure_diag,
            move_diag_cell,
            search_seq: switches.search_seq,
            obstacle_map: env.obstacle_map,
            port_open_cells: env.port_open_cells,
            target: move_context.target,
            probe_index: &diag.probe_index,
            target_ring: &mut diag.target_ring,
            probe_ring: &mut diag.probe_ring,
            ring_blocker_lines: &mut diag.ring_blocker_lines,
        };
        // Every reject rule this move must pass, in the kernel's own
        // order, plus the tier it lands in. A `None` here is the old
        // `checked_add` `?`: a coordinate overflow abandons the search.
        let (legal, hook_outcome) = match move_is_legal(
            move_context,
            state,
            current_extension,
            &candidate,
            &mut move_diagnostics,
            stats,
            &mut neighbor_loop_legality_time_us,
        )? {
            MoveVerdict::Illegal(_) => continue,
            MoveVerdict::Tier1(legal) => (legal, None),
            MoveVerdict::Tier2(legal, outcome, extra_cost) => (legal, Some((outcome, extra_cost))),
        };
        let Some((outcome, extra_cost)) = hook_outcome else {
            // Tier 1: identical fast path to today's plain kernel --
            // dense array storage, no crossing bookkeeping, no hook call.
            let UnifiedOpenRef::Dense(current_dense_idx) = current_ref else {
                unreachable!(
                    "tier-1 fast path only runs from a default-extension \
                         state, which is always stored densely"
                );
            };
            push_or_improve_dense(
                move_context,
                env.heuristic,
                &mut frontier.storage,
                &mut frontier.tier1_open,
                &mut frontier.dense_straight_run,
                &mut frontier.counter,
                state,
                current_extension,
                current_g,
                current_dense_idx,
                &candidate,
                &legal,
                &mut move_diagnostics,
                stats,
                &mut neighbor_loop_heap_time_us,
            )?;
            continue;
        };
        push_tier2_move(
            env,
            frontier,
            (state, current_extension, current_g, current_ref),
            (&candidate, &legal),
            (&outcome, extra_cost),
            switches,
            (&mut diag.best_crossings, &mut diag.best_crossing_ref),
            &mut diag.pop_diag_lines,
            &mut move_diagnostics,
            stats,
            &mut neighbor_loop_heap_time_us,
        )?;
    }
    if let Some(neighbor_loop_start) = neighbor_loop_start {
        let neighbor_loop_elapsed_us = neighbor_loop_start.elapsed().as_micros();
        stats.neighbor_generation_time_us += neighbor_loop_elapsed_us
            .saturating_sub(neighbor_loop_heap_time_us)
            .saturating_sub(neighbor_loop_legality_time_us);
    }
    Some(())
}

/// A move the legality hook accepted: complete its post-crossing corridor
/// when it leaves a straight run owed, then key the state it leads to and
/// push it on the Tier-2 heap. `None` abandons the search.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
fn push_tier2_move<H: CrossingLegalityHook>(
    env: &ExpansionEnv<'_, H>,
    frontier: &mut Frontier,
    (state, current_extension, current_g, current_ref): (
        State,
        CrossingExtension,
        f64,
        UnifiedOpenRef,
    ),
    (candidate, legal): (&CandidateMove<'_>, &LegalMove),
    (outcome, extra_cost): (&CrossingMoveOutcome, f64),
    switches: DiagSwitches,
    (best_crossings, best_crossing_ref): (&mut u16, &mut Option<usize>),
    pop_diag_lines: &mut u32,
    move_diagnostics: &mut MoveDiagnostics<'_>,
    stats: &mut RouteSearchStats,
    neighbor_loop_heap_time_us: &mut u128,
) -> Option<()> {
    let move_context = env.move_context;
    let tables = env.tables;
    let next_extension = CrossingExtension::from_outcome(outcome);

    if next_extension.pending_after_crossing_cells > 0 {
        let Some(chain) = complete_crossing_corridor(
            move_context,
            tables,
            &mut frontier.extended_nodes,
            state,
            current_g,
            current_ref,
            candidate,
            legal,
            next_extension,
            outcome,
            extra_cost,
            switches.chain_diag,
            move_diagnostics,
            stats,
        ) else {
            return Some(());
        };
        return push_completed_corridor(
            env,
            frontier,
            chain,
            candidate.class,
            switches,
            (best_crossings, best_crossing_ref),
            pop_diag_lines,
            move_diagnostics,
            stats,
        );
    }

    push_or_improve_extended(
        move_context,
        env.heuristic,
        &mut frontier.extended_nodes,
        &mut frontier.extended_state,
        &mut frontier.tier2_open,
        frontier.tier1_open.len(),
        &mut frontier.counter,
        state,
        current_extension,
        current_g,
        current_ref,
        candidate,
        legal,
        next_extension,
        outcome,
        extra_cost,
        best_crossings,
        best_crossing_ref,
        move_diagnostics,
        stats,
        neighbor_loop_heap_time_us,
    )?;
    Some(())
}

/// The diagnostic switches an expansion reads.
#[derive(Clone, Copy)]
struct DiagSwitches {
    failure_diag: bool,
    chain_diag: bool,
    search_seq: u64,
    pop_diag_below_y: Option<i32>,
}

/// Key the end of a completed post-crossing corridor and push it on the
/// Tier-2 heap, unless its state is closed or booked at a cost no higher.
/// `None` is the generation overflow, which abandons the search.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
fn push_completed_corridor<H: CrossingLegalityHook>(
    env: &ExpansionEnv<'_, H>,
    frontier: &mut Frontier,
    chain: CompletedCorridor,
    primitive_class: usize,
    switches: DiagSwitches,
    (best_crossings, best_crossing_ref): (&mut u16, &mut Option<usize>),
    pop_diag_lines: &mut u32,
    move_diagnostics: &mut MoveDiagnostics<'_>,
    stats: &mut RouteSearchStats,
) -> Option<()> {
    let config = env.move_context.config;
    let DiagSwitches {
        failure_diag,
        chain_diag,
        search_seq,
        pop_diag_below_y,
    } = switches;
    let CompletedCorridor {
        last_idx,
        state: chain_state,
        extension: chain_extension,
        g_score: chain_g,
    } = chain;
    let chain_ring = move_diagnostics.ring_index(chain_state.x, chain_state.y);
    let final_key = (chain_state, chain_extension);
    let final_bookkeeping = frontier.extended_state.get(&final_key).copied();
    if final_bookkeeping.is_some_and(|(_, closed)| closed) {
        if chain_diag {
            eprintln!(
                "chain-final seq={} closed state=({},{},{}) g={:.1}",
                search_seq, chain_state.x, chain_state.y, chain_state.angle, chain_g
            );
        }
        stats.primitive_closed_rejects_by_class[primitive_class] += 1;
        if let Some(i) = chain_ring {
            move_diagnostics.count_landing(i, 4);
        }
        return Some(());
    }
    if chain_g >= final_bookkeeping.map(|(g, _)| g).unwrap_or(f64::INFINITY) {
        if chain_diag {
            eprintln!(
                "chain-final seq={} cost_pruned state=({},{},{}) g={:.1} existing={:.1}",
                search_seq,
                chain_state.x,
                chain_state.y,
                chain_state.angle,
                chain_g,
                final_bookkeeping.map(|(g, _)| g).unwrap_or(f64::INFINITY)
            );
        }
        stats.primitive_cost_pruned_by_class[primitive_class] += 1;
        if let Some(i) = chain_ring {
            move_diagnostics.count_landing(i, 5);
        }
        return Some(());
    }
    frontier.extended_state.insert(final_key, (chain_g, false));
    if let Some(th) = pop_diag_below_y {
        if chain_state.y < th && *pop_diag_lines < 200 {
            *pop_diag_lines += 1;
            eprintln!(
                "pop-diag seq={} chain-final PUSH state=({},{},{}) g={:.1}",
                search_seq, chain_state.x, chain_state.y, chain_state.angle, chain_g
            );
        }
    }
    stats.primitive_accepted_by_class[primitive_class] += 1;
    if let Some(i) = chain_ring {
        move_diagnostics.count_landing(i, 1);
    }
    if failure_diag {
        let count = frontier.extended_nodes[last_idx].crossings;
        if count > *best_crossings || best_crossing_ref.is_none() {
            *best_crossings = count;
            *best_crossing_ref = Some(last_idx);
        }
    }
    stats.best_cost_updates += 1;
    stats.parent_updates += 1;
    let generation = next_search_generation(&mut frontier.counter)?;
    frontier.tier2_open.push(OpenEntry {
        f_score: chain_g + cost::heuristic_estimate(env.heuristic, chain_state),
        tie_score: heap_tie_score(chain_g, config.heap_tie_breaker),
        g_score: chain_g,
        counter: generation,
        generation,
        idx: last_idx,
    });
    stats.heap_pushes += 1;
    stats.max_heap_size = stats.max_heap_size.max(frontier.open_len());
    Some(())
}

/// Why the path to a reached goal did not become a route.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum RouteRefusal {
    /// The parent links do not lead back to the source: an error of the
    /// search's own bookkeeping.
    BrokenChain,
    /// The path crosses itself. The search does not know this while it
    /// runs: a state holds no path, so the check is made once, on the first
    /// path that reaches the goal, and the search ends without a route even
    /// where a dearer path that does not cross itself exists.
    CrossesItself,
}

impl RouteRefusal {
    /// Counts a path refused for crossing itself; `None` either way.
    pub(crate) fn count(self, stats: &mut RouteSearchStats) -> Option<RouteResult> {
        if self == RouteRefusal::CrossesItself {
            stats.self_crossing_refusals += 1;
            stats.failure = Some(SearchFailure::PathCrossesItself);
        }
        None
    }
}

pub(crate) fn route_result_from_step_chain(
    mut states_reversed: Vec<State>,
    mut primitive_steps_reversed: Vec<(State, u16)>,
    primitives: &PrimitiveLibrary,
    total_cost: f64,
    requested_target: State,
    stats: RouteSearchStats,
) -> Result<RouteResult, RouteRefusal> {
    states_reversed.reverse();
    primitive_steps_reversed.reverse();

    let source = *states_reversed.first().ok_or(RouteRefusal::BrokenChain)?;
    let reached_target = *states_reversed.last().ok_or(RouteRefusal::BrokenChain)?;
    let mut primitive_ids = Vec::with_capacity(primitive_steps_reversed.len());
    let mut cells = Vec::new();
    let mut seen_cells = FxHashSet::default();
    let mut ordered_path = Vec::new();
    push_if_different(&mut ordered_path, (source.x, source.y));
    let mut total_length_um = 0.0;

    for (origin, primitive_id) in primitive_steps_reversed {
        let primitive = find_primitive(primitives, origin.angle, primitive_id)
            .ok_or(RouteRefusal::BrokenChain)?;
        primitive_ids.push(primitive_id);
        total_length_um += primitive.length_um;
        for (dx, dy) in primitive.footprint.iter().copied() {
            let cell = (origin.x + dx, origin.y + dy);
            push_if_different(&mut ordered_path, cell);
            if seen_cells.insert(pack_xy(cell.0, cell.1)) {
                cells.push(cell);
            }
        }
    }
    push_if_different(&mut ordered_path, (reached_target.x, reached_target.y));
    let compressed_waypoints = compress_grid_waypoints(&ordered_path);
    if polyline_self_intersects(&compressed_waypoints) {
        return Err(RouteRefusal::CrossesItself);
    }

    Ok(RouteResult {
        states: states_reversed,
        primitives: primitive_ids,
        cells,
        compressed_waypoints,
        total_length_um,
        total_cost,
        requested_target,
        reached_target,
        stats,
    })
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn reconstruct_route_unified(
    source_idx: usize,
    reached: UnifiedOpenRef,
    reached_g: f64,
    requested_target: State,
    primitives: &PrimitiveLibrary,
    stats: RouteSearchStats,
    storage: &DenseSearchStorage,
    extended_nodes: &[UnifiedExtendedNode],
) -> Result<RouteResult, RouteRefusal> {
    let reached_target = match reached {
        UnifiedOpenRef::Dense(idx) => storage.idx_to_state(idx),
        UnifiedOpenRef::Extended(ext_idx) => {
            extended_nodes
                .get(ext_idx)
                .ok_or(RouteRefusal::BrokenChain)?
                .state
        }
    };
    let mut states_reversed = vec![reached_target];
    let mut primitive_steps_reversed = Vec::new();
    let mut cursor = reached;

    loop {
        match cursor {
            UnifiedOpenRef::Dense(idx) => {
                if idx == source_idx {
                    break;
                }
                let parent_idx_u32 = *storage
                    .parent_idx
                    .get(idx)
                    .ok_or(RouteRefusal::BrokenChain)?;
                if parent_idx_u32 == NO_PARENT {
                    return Err(RouteRefusal::BrokenChain);
                }
                let parent_idx = usize::try_from(parent_idx_u32)
                    .ok()
                    .ok_or(RouteRefusal::BrokenChain)?;
                let previous = storage.idx_to_state(parent_idx);
                let primitive_id = *storage
                    .parent_primitive
                    .get(idx)
                    .ok_or(RouteRefusal::BrokenChain)?;
                primitive_steps_reversed.push((previous, primitive_id));
                states_reversed.push(previous);
                cursor = UnifiedOpenRef::Dense(parent_idx);
            }
            UnifiedOpenRef::Extended(ext_idx) => {
                let node = extended_nodes
                    .get(ext_idx)
                    .ok_or(RouteRefusal::BrokenChain)?;
                match node.parent {
                    UnifiedParentRef::Dense(parent_idx) => {
                        let previous = storage.idx_to_state(parent_idx);
                        primitive_steps_reversed.push((previous, node.primitive_id));
                        states_reversed.push(previous);
                        cursor = UnifiedOpenRef::Dense(parent_idx);
                    }
                    UnifiedParentRef::Extended(parent_ext_idx) => {
                        let previous = extended_nodes
                            .get(parent_ext_idx)
                            .ok_or(RouteRefusal::BrokenChain)?
                            .state;
                        primitive_steps_reversed.push((previous, node.primitive_id));
                        states_reversed.push(previous);
                        cursor = UnifiedOpenRef::Extended(parent_ext_idx);
                    }
                }
            }
        }
    }

    route_result_from_step_chain(
        states_reversed,
        primitive_steps_reversed,
        primitives,
        reached_g,
        requested_target,
        stats,
    )
}

/// Diagnostic only. Necessary
/// condition for a window to contain a route: an 8-connected path of cells
/// inside the dense grid from the source cell to a cell within the target
/// tolerance whose intermediate cells are passable. A cell is impassable
/// only when the dense grid blocks it AND the obstacle map calls it static:
/// dynamic cells (and the extra dynamic clearance) may be legalized as a
/// crossing, port-open cells are already free in the dense grid, and the
/// source and the goal cells count regardless. Returns (reachable,
/// microseconds, visited cells).
fn cell_reachability(
    dense_grid: &DenseRoutingGrid,
    obstacle_map: &ObstacleMap,
    source: State,
    target: State,
    config: &AStarConfig,
) -> (bool, u128, usize) {
    let start = Instant::now();
    let bounds = dense_grid.bounds;
    let width = (bounds.max_x - bounds.min_x + 1) as usize;
    let height = (bounds.max_y - bounds.min_y + 1) as usize;
    let tolerance = config.target_tolerance_cells.max(0);
    let is_goal =
        |x: i32, y: i32| (x - target.x).abs() <= tolerance && (y - target.y).abs() <= tolerance;
    if !bounds.contains(source.x, source.y) {
        return (false, start.elapsed().as_micros(), 0);
    }
    let mut visited = vec![false; width * height];
    let idx = |x: i32, y: i32| (y - bounds.min_y) as usize * width + (x - bounds.min_x) as usize;
    let mut queue: std::collections::VecDeque<(i32, i32)> = std::collections::VecDeque::new();
    visited[idx(source.x, source.y)] = true;
    queue.push_back((source.x, source.y));
    let mut count = 1usize;
    while let Some((x, y)) = queue.pop_front() {
        if is_goal(x, y) {
            return (true, start.elapsed().as_micros(), count);
        }
        for dy in -1..=1 {
            for dx in -1..=1 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                let (nx, ny) = (x + dx, y + dy);
                if !bounds.contains(nx, ny) || visited[idx(nx, ny)] {
                    continue;
                }
                if dense_grid.is_blocked(nx, ny)
                    && obstacle_map.is_static_blocked(nx, ny)
                    && !is_goal(nx, ny)
                {
                    continue;
                }
                visited[idx(nx, ny)] = true;
                count += 1;
                queue.push_back((nx, ny));
            }
        }
    }
    (false, start.elapsed().as_micros(), count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::KernelDiagnostics;
    use crate::primitives::PrimitiveGeometry;
    use crate::search::astar::config::PrimitiveOrdering;
    use crate::search::astar::crossing_rules::CrossingSearchConfig;
    use crate::search::astar::crossing_rules::CrossingSearchPartner;
    use crate::search::astar::route_single_net_with_config;
    use crate::search::test_support::*;

    #[test]
    fn terminal_straight_requirement_rejects_immediate_port_bends() {
        let map = ObstacleMap::new(8, 8);
        let library = primitive_library();
        let result = route_single_net_with_config(
            &map,
            &library,
            State::new(1, 1, 0),
            State::new(3, 3, 2),
            None,
            &AStarConfig {
                diagnostics: KernelDiagnostics::default(),
                enable_simple_routes: false,
                require_terminal_straights: true,
                ..AStarConfig::default()
            },
        )
        .expect("route should exist with straight launch and landing");

        let first_primitive = library
            .get_primitives_for_angle(result.states[0].angle)
            .iter()
            .find(|p| p.id == result.primitives[0])
            .expect("first primitive should exist");
        let last_start_angle = result.states[result.states.len() - 2].angle;
        let last_primitive = library
            .get_primitives_for_angle(last_start_angle)
            .iter()
            .find(|p| p.id == *result.primitives.last().unwrap())
            .expect("last primitive should exist");

        assert!(matches!(
            first_primitive.geometry,
            PrimitiveGeometry::Straight { .. }
        ));
        assert!(matches!(
            last_primitive.geometry,
            PrimitiveGeometry::Straight { .. }
        ));
    }

    #[test]
    fn terminal_straight_requirement_rejects_immediate_port_bends_in_crossing_kernel() {
        let map = ObstacleMap::new(16, 16);
        let library = primitive_library();
        let crossing = CrossingSearchConfig {
            diagnostics: KernelDiagnostics::default(),
            net_id: 1,
            partners: vec![CrossingSearchPartner {
                net_id: 2,
                waypoints: vec![(12, 12), (14, 12)],
                target_terminal_bump_guard: None,
                crossing_loss_override: None,
                single_discounted_crossing: false,
                registered_crossing_centres: Vec::new(),
            }],
            crossing_half_size_cells: 0,
            bend_runout_cells: 0,
            crossing_loss: 0.0,
            terminal_bump_guard: None,
        };
        let result = test_search(&TestSearch {
            obstacle_map: &map,
            primitives: &library,
            source: State::new(1, 1, 0),
            target: State::new(3, 3, 2),
            port_open_cells: None,
            reservation_open_cells: None,
            config: &AStarConfig {
                diagnostics: KernelDiagnostics::default(),
                enable_simple_routes: false,
                require_terminal_straights: true,
                ..AStarConfig::default()
            },
            dynamic_expansion: Some((0, None)),
            crossing: Some(&crossing),
        })
        .0
        .expect("route should exist with straight launch and landing");

        let first_primitive = library
            .get_primitives_for_angle(result.states[0].angle)
            .iter()
            .find(|p| p.id == result.primitives[0])
            .expect("first primitive should exist");
        let last_start_angle = result.states[result.states.len() - 2].angle;
        let last_primitive = library
            .get_primitives_for_angle(last_start_angle)
            .iter()
            .find(|p| p.id == *result.primitives.last().unwrap())
            .expect("last primitive should exist");

        assert!(matches!(
            first_primitive.geometry,
            PrimitiveGeometry::Straight { .. }
        ));
        assert!(matches!(
            last_primitive.geometry,
            PrimitiveGeometry::Straight { .. }
        ));
    }

    #[test]
    fn reconstruction_uses_primitive_ids_and_preserves_cells() {
        let map = ObstacleMap::new(10, 5);
        let library = primitive_library();
        let result = route_single_net_with_config(
            &map,
            &library,
            State::new(1, 1, 0),
            State::new(5, 1, 0),
            None,
            &AStarConfig {
                diagnostics: KernelDiagnostics::default(),
                enable_simple_routes: false,
                ..AStarConfig::default()
            },
        )
        .expect("route should exist");

        assert!(!result.primitives.is_empty());
        for primitive_id in &result.primitives {
            assert!(*primitive_id > 0);
        }

        let mut expected_cells = Vec::new();
        let mut seen_cells = FxHashSet::default();
        for (idx, primitive_id) in result.primitives.iter().enumerate() {
            let origin = result.states[idx];
            let primitive = library
                .get_primitives_for_angle(origin.angle)
                .iter()
                .find(|p| p.id == *primitive_id)
                .expect("primitive id should resolve in library");
            for (dx, dy) in primitive.footprint.iter().copied() {
                let cell = (origin.x + dx, origin.y + dy);
                if seen_cells.insert(pack_xy(cell.0, cell.1)) {
                    expected_cells.push(cell);
                }
            }
        }

        assert_eq!(result.cells, expected_cells);
    }

    #[test]
    fn indexed_heap_matches_duplicate_heap_on_forced_detour() {
        let mut map = ObstacleMap::new(180, 80);
        for y in 4..=72 {
            if !(42..=50).contains(&y) {
                map.add_static_cell(85, y);
            }
        }
        let library = primitive_library_no45_bend2();
        let source = State::new(12, 20, 0);
        let target = State::new(160, 20, 0);
        let base_config = AStarConfig {
            max_iterations: 500_000,
            require_target_angle: false,
            enable_simple_routes: false,
            routing_window_fallback_full_grid: true,
            ..AStarConfig::default()
        };

        let duplicate_route =
            route_single_net_with_config(&map, &library, source, target, None, &base_config)
                .expect("duplicate-entry heap route should exist");
        let indexed_route = route_single_net_with_config(
            &map,
            &library,
            source,
            target,
            None,
            &AStarConfig {
                diagnostics: KernelDiagnostics::default(),
                use_indexed_heap: true,
                ..base_config
            },
        )
        .expect("indexed heap route should exist");

        assert_eq!(indexed_route.reached_target, duplicate_route.reached_target);
        assert!((indexed_route.total_cost - duplicate_route.total_cost).abs() < 1.0e-9);
        assert_eq!(indexed_route.stats.skipped_duplicate_heap_entries, 0);
        assert_eq!(indexed_route.stats.stale_generation_heap_entries, 0);
        assert!(duplicate_route.stats.stale_generation_heap_entries > 0);
        assert!(indexed_route.stats.max_heap_size <= duplicate_route.stats.max_heap_size);
    }

    #[test]
    fn primitive_ordering_modes_preserve_route_cost_on_forced_detour() {
        let mut map = ObstacleMap::new(180, 80);
        for y in 4..=72 {
            if !(42..=50).contains(&y) {
                map.add_static_cell(85, y);
            }
        }
        let library = primitive_library_no45_bend2();
        let source = State::new(12, 20, 0);
        let target = State::new(160, 20, 0);
        let base_config = AStarConfig {
            max_iterations: 500_000,
            require_target_angle: false,
            enable_simple_routes: false,
            routing_window_fallback_full_grid: true,
            ..AStarConfig::default()
        };
        let baseline =
            route_single_net_with_config(&map, &library, source, target, None, &base_config)
                .expect("baseline route should exist");

        for primitive_ordering in [
            PrimitiveOrdering::LongStraightFirst,
            PrimitiveOrdering::TargetBiased,
        ] {
            let result = route_single_net_with_config(
                &map,
                &library,
                source,
                target,
                None,
                &AStarConfig {
                    diagnostics: KernelDiagnostics::default(),
                    primitive_ordering,
                    ..base_config.clone()
                },
            )
            .expect("ordered route should exist");
            assert_eq!(result.reached_target, baseline.reached_target);
            assert!((result.total_cost - baseline.total_cost).abs() < 1.0e-9);
        }
    }

    #[test]
    fn heap_tie_breaker_modes_preserve_route_cost_on_forced_detour() {
        let mut map = ObstacleMap::new(180, 80);
        for y in 4..=72 {
            if !(42..=50).contains(&y) {
                map.add_static_cell(85, y);
            }
        }
        let library = primitive_library_no45_bend2();
        let source = State::new(12, 20, 0);
        let target = State::new(160, 20, 0);
        let base_config = AStarConfig {
            max_iterations: 500_000,
            require_target_angle: false,
            enable_simple_routes: false,
            routing_window_fallback_full_grid: true,
            ..AStarConfig::default()
        };
        let baseline =
            route_single_net_with_config(&map, &library, source, target, None, &base_config)
                .expect("baseline route should exist");

        let larger_g = route_single_net_with_config(
            &map,
            &library,
            source,
            target,
            None,
            &AStarConfig {
                diagnostics: KernelDiagnostics::default(),
                heap_tie_breaker: HeapTieBreaker::LargerG,
                ..base_config
            },
        )
        .expect("larger-g route should exist");

        assert_eq!(larger_g.reached_target, baseline.reached_target);
        assert!((larger_g.total_cost - baseline.total_cost).abs() < 1.0e-9);
    }

    #[test]
    fn detailed_timing_is_opt_in() {
        let map = ObstacleMap::new(12, 5);
        let library = primitive_library();
        let result = route_single_net_with_config(
            &map,
            &library,
            State::new(1, 2, 0),
            State::new(8, 2, 0),
            None,
            &AStarConfig {
                diagnostics: KernelDiagnostics::default(),
                use_routing_window: false,
                enable_simple_routes: false,
                collect_detailed_timing: true,
                ..AStarConfig::default()
            },
        )
        .expect("route should exist with direct A* run");

        assert!(result.stats.heap_pushes > 0);
        assert!(result.stats.heap_pops > 0);
        assert!(
            result.stats.neighbor_generation_time_us
                + result.stats.heap_operation_time_us
                + result.stats.legality_check_time_us
                + result.stats.reconstruction_time_us
                > 0
        );
    }
}

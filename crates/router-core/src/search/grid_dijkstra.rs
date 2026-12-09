//! The second `NetSearch` implementation: `GridDijkstraSearch`, a
//! uniform-cost (Dijkstra) search over the same `State` space, with the
//! same primitive moves, the same legality rules and the same step costs
//! as the A* engine -- because it runs them, by calling the A* kernel's own
//! building blocks (`astar::kernel::{build_search_grid, seed_open_set,
//! OpenSet, reconstruct_route_unified}`, `astar::expansion::{PrimitiveTables,
//! candidate_moves, move_is_legal, goal_reached, push_or_improve_dense}`,
//! and through those `astar::cost::step_cost`). Nothing here is a copy of
//! them.
//!
//! What it deliberately does *not* have, and why each is what makes it an
//! oracle rather than a second production engine:
//!
//! * **No heuristic.** `SearchHeuristic::zero` makes `f = g`, so states
//!   come off the open set in non-decreasing g order: the first time the
//!   goal test accepts a popped state, its g-cost is the cheapest any legal
//!   path to it can have under these same step costs. That is the property
//!   the A* engine's route cost is compared against in the tests below.
//! * **No routing window.** One attempt over the full grid bounds, so no
//!   route is ever lost to a window that was too small.
//! * **No crossing support.** The hook is `NoCrossingHook`, so `move_is_legal`
//!   can only ever return `Tier1` or `Illegal` and the kernel's Tier-2
//!   (crossing) machinery is unreachable. A `SearchRequest` carrying a
//!   `crossing` part is refused outright, with
//!   `RouteSearchStats::unsupported_request = 1`.
//! * **No shortcuts.** Every request runs the real search, so a
//!   fixture's cost is the search's own answer.
//!
//! Dynamic expansion *is* supported: its radius and clearance-exempt cells
//! are arguments of the shared `build_search_grid`, so they cost nothing
//! extra here.

use crate::obstacle_map::ObstacleMap;
use crate::primitives::PrimitiveLibrary;
use crate::search::astar::config::AStarConfig;
use crate::search::astar::crossing_rules::{CrossingExtension, NoCrossingHook};
use crate::search::astar::dense::DenseSearchStorage;
use crate::search::astar::expansion::{
    candidate_moves, goal_reached, move_is_legal, push_or_improve_dense, MoveContext,
    MoveDiagnostics, MoveVerdict, PrimitiveTables,
};
use crate::search::astar::heuristic::{target_angle_acceptance, SearchHeuristic};
use crate::search::astar::kernel::{
    build_search_grid, reconstruct_route_unified, seed_open_set, OpenSet, UnifiedOpenRef,
};
use crate::search::astar::window::{effective_max_iterations, RoutingBounds};
use crate::search::state::{RouteResult, RouteSearchStats, SearchFailure};
use crate::search::{
    anchor_open_cells, NetSearch, SearchEnvironment, SearchOutcome, SearchRequest,
};
use rustc_hash::FxHashMap;

/// The uniform-cost oracle engine. Selected by
/// `RouterConfig::search.engine == "grid-dijkstra"`.
pub struct GridDijkstraSearch;

impl NetSearch for GridDijkstraSearch {
    fn search(&self, env: &SearchEnvironment, request: &SearchRequest) -> SearchOutcome {
        if request.crossing.is_some() {
            // Not a search failure: this engine has no crossing hook at
            // all, so the request was never searched.
            return SearchOutcome {
                route: None,
                stats: RouteSearchStats {
                    unsupported_request: 1,
                    failure: Some(SearchFailure::Rejected),
                    ..RouteSearchStats::default()
                },
            };
        }
        let mut stats = RouteSearchStats::default();
        let route = run_dijkstra(env, request, &mut stats);
        SearchOutcome::of(route, stats)
    }
}

/// The search loop: build the shared dense grid over the full map, seed the
/// source, then pop the cheapest open state, stop on the kernel's own goal
/// test, and expand it with the kernel's own candidate moves, legality
/// rules and insert-or-improve step. `None` is returned for every failure
/// (infeasible, iteration cap or expansion budget reached, or a grid the
/// dense storage cap refuses).
fn run_dijkstra(
    env: &SearchEnvironment,
    request: &SearchRequest,
    stats: &mut RouteSearchStats,
) -> Option<RouteResult> {
    let obstacle_map: &ObstacleMap = env.obstacle_map;
    let primitives: &PrimitiveLibrary = env.primitives;
    let source = request.source;
    let target = request.target;
    let config: &AStarConfig = request.config;

    let bounds = RoutingBounds {
        min_x: 0,
        max_x: obstacle_map.width() - 1,
        min_y: 0,
        max_y: obstacle_map.height() - 1,
    };
    // As in the A* kernel: not searched until the loop below ends.
    stats.failure = Some(SearchFailure::NotSearched);
    if !bounds.contains(source.x, source.y) || !bounds.contains(target.x, target.y) {
        return None;
    }

    let hook = NoCrossingHook;
    let anchor_open_cells = anchor_open_cells(source, target, request.port_open_cells);
    let dynamic_expansion_radius_cells = request
        .dynamic_expansion
        .as_ref()
        .map_or(0, |dynamic| dynamic.radius_cells);
    let dynamic_clearance_exempt_cells = request
        .dynamic_expansion
        .as_ref()
        .and_then(|dynamic| dynamic.clearance_exempt_cells);

    let (storage, dense_grid, _ignores_dynamic_obstacles) = build_search_grid(
        obstacle_map,
        bounds,
        Some(&anchor_open_cells),
        config,
        dynamic_expansion_radius_cells,
        dynamic_clearance_exempt_cells,
        false,
        source,
        target,
        stats,
    )?;

    let heuristic = SearchHeuristic::zero(target, primitives);
    let tables = PrimitiveTables::build(
        primitives,
        config.bend_weight,
        config.proactive_congestion_radius_cells,
    );
    let accepted_target_angles = target_angle_acceptance(target, config);
    let move_context = MoveContext {
        dense_grid: &dense_grid,
        config,
        hook: &hook,
        bounds,
        source,
        target,
        target_tolerance: config.target_tolerance_cells.max(0),
        accepted_target_angles: &accepted_target_angles,
    };

    let mut ignored = IgnoredDiagnostics::default();
    let mut diagnostics = ignored.for_search(obstacle_map, request);
    let open = OpenSet::new(config.use_indexed_heap, storage.state_count());
    let mut frontier = Frontier {
        storage,
        open,
        dense_straight_run: Vec::new(),
        counter: 0,
    };
    let source_idx = seed_open_set(
        &mut frontier.storage,
        &mut frontier.open,
        source,
        &heuristic,
        config,
        stats,
        &mut frontier.counter,
    )?;

    // One full-grid attempt, capped exactly like the A* engine's own
    // full-grid attempt: `config.max_iterations`, narrowed by whatever
    // `config.total_expansion_budget` still allows.
    let max_iterations = effective_max_iterations(config, stats);
    let mut iterations = 0usize;

    while let Some(entry) = frontier.open.pop() {
        stats.heap_pops += 1;
        iterations += 1;
        if iterations > max_iterations {
            stats.failure = Some(SearchFailure::BudgetRanOut);
            return None;
        }
        let idx = entry.idx;
        if frontier.superseded(idx, entry.generation, stats) {
            continue;
        }
        let state = frontier.storage.idx_to_state(idx);
        let current_g = frontier.storage.g_costs[idx];

        // Every state this engine reaches is crossing-free by construction.
        if goal_reached(&move_context, state, CrossingExtension::default()) {
            return match reconstruct_route_unified(
                source_idx,
                UnifiedOpenRef::Dense(idx),
                current_g,
                target,
                primitives,
                stats.clone(),
                &frontier.storage,
                &[],
            ) {
                Ok(route) => Some(route),
                Err(refusal) => refusal.count(stats),
            };
        }

        frontier.storage.closed.set(idx)?;
        stats.expanded_states += 1;
        frontier.expand(
            &move_context,
            &tables,
            &heuristic,
            (idx, current_g),
            primitives.grid_size_um(),
            &mut diagnostics,
            stats,
        )?;
    }

    stats.failure = Some(SearchFailure::NoRoute);
    None
}

/// The diagnostics the shared legality/insert helpers write into. This
/// engine runs none of the kernel's diagnostic reports, so the counters
/// are allocated once and never read.
#[derive(Default)]
struct IgnoredDiagnostics {
    probe_index: FxHashMap<(i32, i32), usize>,
    target_ring: [[u32; 7]; 25],
    probe_ring: Vec<[u32; 7]>,
    ring_blocker_lines: FxHashMap<usize, u32>,
}

impl IgnoredDiagnostics {
    fn for_search<'a>(
        &'a mut self,
        obstacle_map: &'a ObstacleMap,
        request: &'a SearchRequest,
    ) -> MoveDiagnostics<'a> {
        MoveDiagnostics {
            failure_diag: false,
            move_diag_cell: None,
            search_seq: 0,
            obstacle_map,
            port_open_cells: request.port_open_cells,
            target: request.target,
            probe_index: &self.probe_index,
            target_ring: &mut self.target_ring,
            probe_ring: &mut self.probe_ring,
            ring_blocker_lines: &mut self.ring_blocker_lines,
        }
    }
}

/// The dense storage with its open set.
struct Frontier {
    storage: DenseSearchStorage,
    open: OpenSet,
    /// `NoCrossingHook::TRACKS_STRAIGHT_RUN` is `false`, so the shared
    /// insert-or-improve step never indexes this array -- same empty vector
    /// the A* kernel passes with crossings disabled.
    dense_straight_run: Vec<i32>,
    counter: u32,
}

impl Frontier {
    /// Whether a popped entry is no longer the best one of its state or its
    /// state is closed already.
    fn superseded(&self, idx: usize, generation: u32, stats: &mut RouteSearchStats) -> bool {
        if self.storage.best_generation[idx] != generation {
            stats.skipped_duplicate_heap_entries += 1;
            stats.stale_generation_heap_entries += 1;
            return true;
        }
        if self.storage.closed.get(idx) {
            stats.skipped_duplicate_heap_entries += 1;
            stats.closed_heap_entries += 1;
            return true;
        }
        false
    }

    /// Expand the state at `idx` with the kernel's own candidate moves,
    /// legality rules and insert-or-improve step.
    #[expect(
        clippy::too_many_arguments,
        reason = "predates the coding standard; the arguments are not yet grouped into a struct"
    )]
    fn expand(
        &mut self,
        move_context: &MoveContext<'_, NoCrossingHook>,
        tables: &PrimitiveTables<'_>,
        heuristic: &SearchHeuristic,
        (idx, current_g): (usize, f64),
        grid_size_um: f64,
        diagnostics: &mut MoveDiagnostics<'_>,
        stats: &mut RouteSearchStats,
    ) -> Option<()> {
        let state = self.storage.idx_to_state(idx);
        let current_extension = CrossingExtension::default();
        let angle = state.angle as usize;
        for candidate in candidate_moves(
            tables.buckets[angle],
            &tables.metadata[angle],
            &tables.profiles[angle],
            &tables.crossings[angle],
            &tables.lateral[angle],
            state,
            move_context.target,
            grid_size_um,
            move_context.config.primitive_ordering,
        ) {
            stats.generated_neighbors += 1;
            stats.primitive_generated_by_class[candidate.class] += 1;
            let mut legality_time_us = 0u128;
            let legal = match move_is_legal(
                move_context,
                state,
                current_extension,
                &candidate,
                diagnostics,
                stats,
                &mut legality_time_us,
            )? {
                MoveVerdict::Illegal(_) => continue,
                MoveVerdict::Tier1(legal) => legal,
                MoveVerdict::Tier2(..) => unreachable!(
                    "NoCrossingHook::evaluate always returns None, so no move can be \
                     legalized into the kernel's crossing tier"
                ),
            };
            let mut heap_time_us = 0u128;
            push_or_improve_dense(
                move_context,
                heuristic,
                &mut self.storage,
                &mut self.open,
                &mut self.dense_straight_run,
                &mut self.counter,
                state,
                current_extension,
                current_g,
                idx,
                &candidate,
                &legal,
                diagnostics,
                stats,
                &mut heap_time_us,
            )?;
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::negotiation::loop_::NegotiationParams;
    use crate::engine::test_support::{small_test_router_with_router_config, test_router_config};
    use crate::engine::NativeRouteJob;
    use crate::obstacle_map::CellKey;
    use crate::search;
    use crate::search::astar::config::HeuristicMode;
    use crate::search::state::State;
    use crate::search::test_support::{
        crossing_search_fixture, dynamic_expansion_request_fixture, plain_request_fixture,
        primitive_library, primitive_library_no45_bend1,
    };
    use rustc_hash::FxHashSet;

    /// Routes one request with both engines and returns `(astar_cost,
    /// dijkstra_cost)`; both must find a route.
    fn both_engine_costs(env: &SearchEnvironment, request: &SearchRequest) -> (f64, f64) {
        let astar = search::AStarSearch
            .search(env, request)
            .route
            .expect("A* should route this fixture");
        let dijkstra = GridDijkstraSearch
            .search(env, request)
            .route
            .expect("the Dijkstra engine should route this fixture");
        (astar.total_cost, dijkstra.total_cost)
    }

    /// Oracle check on the plain fixture of
    /// `net_search_plain_request_takes_the_dense_kernel_path`. A* and the
    /// Dijkstra both run a real search; both reach the same cost.
    #[test]
    fn dijkstra_matches_the_astar_cost_on_the_plain_fixture() {
        let (map, library, source, target, config) = plain_request_fixture();
        let env = search::SearchEnvironment {
            obstacle_map: &map,
            primitives: &library,
        };
        let request = search::SearchRequest {
            source,
            target,
            port_open_cells: None,
            dynamic_expansion: None,
            crossing: None,
            config: &config,
        };
        let (astar_cost, dijkstra_cost) = both_engine_costs(&env, &request);
        assert_eq!(dijkstra_cost, astar_cost, "plain fixture route cost");
    }

    /// Oracle check on the dynamic-expansion fixture of
    /// `net_search_dynamic_expansion_request_takes_the_dense_kernel_path`:
    /// the widened halo and the clearance-exempt cell reach the Dijkstra
    /// through the same `build_search_grid` call the A* kernel makes.
    #[test]
    fn dijkstra_matches_the_astar_cost_on_the_dynamic_expansion_fixture() {
        let (map, library, source, target, config, exempt_cells) =
            dynamic_expansion_request_fixture();
        let env = search::SearchEnvironment {
            obstacle_map: &map,
            primitives: &library,
        };
        let request = search::SearchRequest {
            source,
            target,
            port_open_cells: None,
            dynamic_expansion: Some(search::DynamicExpansion {
                radius_cells: 1,
                clearance_exempt_cells: Some(&exempt_cells),
            }),
            crossing: None,
            config: &config,
        };
        let (astar_cost, dijkstra_cost) = both_engine_costs(&env, &request);
        assert_eq!(
            dijkstra_cost, astar_cost,
            "dynamic expansion fixture route cost"
        );
    }

    /// A small generator of repeatable numbers for the random maps below
    /// (the multiplier and increment of Knuth's MMIX).
    struct Numbers(u64);

    impl Numbers {
        fn below(&mut self, bound: u64) -> u64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 33) % bound
        }
    }

    /// What the two engines made of the same random requests.
    #[derive(Debug, Default)]
    struct Comparison {
        /// both found a route, of the same cost
        same_cost: usize,
        /// neither found a route, and neither refused a path
        no_route: usize,
        /// at least one engine reached the goal by a path that crosses
        /// itself and returned no route for it
        refused: usize,
        /// the engines differ and no refusal explains it
        unexplained: Vec<String>,
    }

    /// Routes `cases` random requests with both engines: a 24 x 18 map with
    /// up to a quarter of its cells static, and a source and a target on
    /// free cells with one of the `headings`.
    fn compare_on_random_maps(
        seed: u64,
        cases: usize,
        library: &PrimitiveLibrary,
        headings: &[u8],
        config: &AStarConfig,
    ) -> Comparison {
        let (width, height) = (24_i32, 18_i32);
        let mut numbers = Numbers(seed);
        let mut comparison = Comparison::default();
        for case in 0..cases {
            let mut map = ObstacleMap::new(width, height);
            let pick = |numbers: &mut Numbers| {
                (
                    2 + numbers.below(width as u64 - 4) as i32,
                    2 + numbers.below(height as u64 - 4) as i32,
                    headings[numbers.below(headings.len() as u64) as usize],
                )
            };
            let (sx, sy, sa) = pick(&mut numbers);
            let (tx, ty, ta) = pick(&mut numbers);
            let walls = numbers.below((width * height / 4) as u64);
            for _ in 0..walls {
                let x = numbers.below(width as u64) as i32;
                let y = numbers.below(height as u64) as i32;
                // keep the two ends and the cells around them free
                if (x - sx).abs().max((y - sy).abs()) > 1 && (x - tx).abs().max((y - ty).abs()) > 1
                {
                    map.add_static_cell(x, y);
                }
            }
            let env = search::SearchEnvironment {
                obstacle_map: &map,
                primitives: library,
            };
            let request = search::SearchRequest {
                source: State::new(sx, sy, sa),
                target: State::new(tx, ty, ta),
                port_open_cells: None,
                dynamic_expansion: None,
                crossing: None,
                config,
            };
            let astar = search::AStarSearch.search(&env, &request);
            let dijkstra = GridDijkstraSearch.search(&env, &request);
            let refused =
                astar.stats.self_crossing_refusals + dijkstra.stats.self_crossing_refusals > 0;
            let costs = (
                astar.route.map(|route| route.total_cost),
                dijkstra.route.map(|route| route.total_cost),
            );
            match costs {
                (Some(found), Some(cheapest)) if (found - cheapest).abs() <= 1e-9 => {
                    comparison.same_cost += 1;
                }
                (None, None) if !refused => comparison.no_route += 1,
                (None, _) | (_, None) if refused => comparison.refused += 1,
                _ => comparison.unexplained.push(format!(
                    "case {case}: ({sx}, {sy}, {sa}) to ({tx}, {ty}, {ta}), costs {costs:?}"
                )),
            }
        }
        comparison
    }

    /// The search proper, without the window and without the simple
    /// routes.
    fn search_proper(heuristic_mode: HeuristicMode, bend_weight: f64) -> AStarConfig {
        AStarConfig {
            require_target_angle: true,
            use_routing_window: false,
            enable_simple_routes: false,
            heuristic_mode,
            bend_weight,
            ..AStarConfig::default()
        }
    }

    const AXIS_HEADINGS: [u8; 4] = [0, 2, 4, 6];
    const ALL_HEADINGS: [u8; 8] = [0, 1, 2, 3, 4, 5, 6, 7];

    /// The property the closed set rests on: with any of the three
    /// heuristics the A* search finds a route where one exists, at the cost
    /// of the cheapest. 300 random maps per heuristic, bend weight and
    /// library, 3,600 in all.
    ///
    /// One exception is known and counted apart: a search whose first path
    /// to the goal crosses itself returns no route (`RouteRefusal`), in
    /// either engine. Which of several paths of the same cost comes first
    /// differs between the engines, so one can refuse where the other
    /// routes.
    #[test]
    fn astar_finds_the_cheapest_route_on_random_maps() {
        let libraries = [
            (
                "no 45-degree turns",
                primitive_library_no45_bend1(),
                &AXIS_HEADINGS[..],
            ),
            ("45-degree turns", primitive_library(), &ALL_HEADINGS[..]),
        ];
        let modes = [
            HeuristicMode::Distance,
            HeuristicMode::HeadingAware,
            HeuristicMode::DiagonalAware,
        ];
        let mut seed = 2026;
        let (mut same_cost, mut refused) = (0, 0);
        for (name, library, headings) in &libraries {
            for mode in modes {
                for bend_weight in [1.0, 12.0] {
                    seed += 1;
                    let config = search_proper(mode, bend_weight);
                    let found = compare_on_random_maps(seed, 300, library, headings, &config);
                    assert!(
                        found.unexplained.is_empty(),
                        "{name}, {mode:?}, bend weight {bend_weight}: {:?}",
                        found.unexplained
                    );
                    same_cost += found.same_cost;
                    refused += found.refused;
                }
            }
        }
        // The comparison is of routes, not of failures: most cases route.
        assert!(same_cost > 3_000, "{same_cost} of 3,600 cases routed");
        // The known exception; a search that avoids its own path brings
        // this to zero, and then this line goes.
        assert!(refused > 0, "no path was refused for crossing itself");
    }

    /// The known exception on one map: the source looks east and the target
    /// lies three cells ahead and looks north, so every route is a loop. The
    /// A* search reaches the goal first by a loop that crosses itself and
    /// returns no route; a route of the same cost that does not cross
    /// itself exists, and the Dijkstra engine comes to it first.
    #[test]
    fn a_first_path_that_crosses_itself_ends_the_search_without_a_route() {
        let walls = [(15, 11), (15, 13), (17, 16), (18, 17)];
        let mut map = ObstacleMap::new(24, 18);
        for (x, y) in walls {
            map.add_static_cell(x, y);
        }
        let library = primitive_library_no45_bend1();
        let env = search::SearchEnvironment {
            obstacle_map: &map,
            primitives: &library,
        };
        let config = search_proper(HeuristicMode::HeadingAware, 1.0);
        let request = search::SearchRequest {
            source: State::new(12, 15, 0),
            target: State::new(15, 15, 2),
            port_open_cells: None,
            dynamic_expansion: None,
            crossing: None,
            config: &config,
        };
        let astar = search::AStarSearch.search(&env, &request);
        assert!(astar.route.is_none());
        assert_eq!(astar.stats.self_crossing_refusals, 1);
        assert_eq!(astar.stats.failure, Some(SearchFailure::PathCrossesItself));
        let dijkstra = GridDijkstraSearch.search(&env, &request);
        assert_eq!(dijkstra.stats.self_crossing_refusals, 0);
        assert_eq!(dijkstra.route.map(|route| route.total_cost), Some(23.0));
    }

    /// A wall across the map at x = 10 with one gap far from the straight
    /// line, and a request from one side of it to the other.
    fn walled_request(gap: bool) -> (ObstacleMap, State, State) {
        let mut map = ObstacleMap::new(40, 40);
        for y in 0..40 {
            if !(gap && (34..=37).contains(&y)) {
                map.add_static_cell(10, y);
            }
        }
        (map, State::new(5, 20, 0), State::new(15, 20, 0))
    }

    fn failure_of(
        engine: &dyn NetSearch,
        map: &ObstacleMap,
        (source, target): (State, State),
        config: &AStarConfig,
    ) -> Option<SearchFailure> {
        let library = primitive_library_no45_bend1();
        let env = search::SearchEnvironment {
            obstacle_map: map,
            primitives: &library,
        };
        let request = search::SearchRequest {
            source,
            target,
            port_open_cells: None,
            dynamic_expansion: None,
            crossing: None,
            config,
        };
        let outcome = engine.search(&env, &request);
        assert_eq!(outcome.route.is_none(), outcome.stats.failure.is_some());
        outcome.stats.failure
    }

    /// A search without a route says why, and only `NoRoute` says that
    /// none exists: the same wall gives four reasons, by what the search
    /// was allowed.
    #[test]
    fn a_search_without_a_route_names_its_reason() {
        let whole_map = search_proper(HeuristicMode::HeadingAware, 1.0);
        let one_small_window = AStarConfig {
            use_routing_window: true,
            routing_window_min_margin_cells: 3,
            routing_window_scale: 0.0,
            routing_window_max_expansions: 0,
            routing_window_fallback_full_grid: false,
            ..whole_map.clone()
        };
        let ten_iterations = AStarConfig {
            max_iterations: 10,
            ..whole_map.clone()
        };
        let refused = AStarConfig {
            target_tolerance_cells: -1,
            ..whole_map.clone()
        };
        // A first window that is searched to its end, then a second whose
        // grid is refused: the reason is that of the second.
        let second_window_refused = AStarConfig {
            routing_window_scale: 0.3,
            routing_window_max_expansions: 1,
            routing_window_growth: 4.0,
            max_dense_states: 1_000,
            ..one_small_window.clone()
        };

        let (closed, source, target) = walled_request(false);
        let (open, _, _) = walled_request(true);
        let ends = (source, target);
        let astar = &search::AStarSearch;

        assert_eq!(failure_of(astar, &open, ends, &whole_map), None);
        assert_eq!(
            failure_of(astar, &closed, ends, &whole_map),
            Some(SearchFailure::NoRoute)
        );
        assert_eq!(
            failure_of(astar, &open, ends, &one_small_window),
            Some(SearchFailure::WindowExhausted)
        );
        assert_eq!(
            failure_of(astar, &open, ends, &ten_iterations),
            Some(SearchFailure::BudgetRanOut)
        );
        assert_eq!(
            failure_of(astar, &open, ends, &refused),
            Some(SearchFailure::Rejected)
        );
        assert_eq!(
            failure_of(astar, &open, ends, &second_window_refused),
            Some(SearchFailure::NotSearched)
        );

        let dijkstra = &GridDijkstraSearch;
        assert_eq!(failure_of(dijkstra, &open, ends, &whole_map), None);
        assert_eq!(
            failure_of(dijkstra, &closed, ends, &whole_map),
            Some(SearchFailure::NoRoute)
        );
        assert_eq!(
            failure_of(dijkstra, &open, ends, &ten_iterations),
            Some(SearchFailure::BudgetRanOut)
        );
    }

    /// A crossing request is not a search this engine can run: no route,
    /// and the marker that says so rather than "search failed".
    #[test]
    fn a_crossing_request_is_reported_unsupported() {
        let (map, library, source, target, config, crossing) = crossing_search_fixture();
        let reservation_open_cells: FxHashSet<CellKey> = FxHashSet::default();
        let env = search::SearchEnvironment {
            obstacle_map: &map,
            primitives: &library,
        };
        let request = search::SearchRequest {
            source,
            target,
            port_open_cells: None,
            dynamic_expansion: None,
            crossing: Some(search::CrossingSearch {
                config: &crossing,
                reservation_open_cells: &reservation_open_cells,
            }),
            config: &config,
        };
        let outcome = GridDijkstraSearch.search(&env, &request);
        assert!(outcome.route.is_none(), "no route for a crossing request");
        assert_eq!(outcome.stats.unsupported_request, 1);
        assert_eq!(outcome.stats.failure, Some(SearchFailure::Rejected));
        assert_eq!(
            outcome.stats.expanded_states, 0,
            "the request must not have been searched at all"
        );
        // The A* engine does route this same fixture, so the refusal is
        // this engine's own limit, not the fixture's.
        let astar = search::AStarSearch.search(&env, &request);
        assert!(astar.route.is_some());
        assert_eq!(astar.stats.unsupported_request, 0);
    }

    /// The seam end to end: a router built with `search_engine =
    /// "grid-dijkstra"` routes a two-net job list through the negotiated
    /// repair loop, so the second engine is reached by the production call
    /// path and not only by a direct `NetSearch::search` call.
    #[test]
    fn the_dijkstra_engine_routes_a_two_net_job_list_through_the_negotiated_loop() {
        let router_config = test_router_config(crate::config::SEARCH_ENGINE_GRID_DIJKSTRA);
        let mut router = small_test_router_with_router_config(Some(router_config));
        let jobs = vec![
            NativeRouteJob::new(
                1,
                State::new(1, 2, 0),
                State::new(17, 2, 0),
                Vec::new(),
                Vec::new(),
                None,
                None,
            ),
            NativeRouteJob::new(
                2,
                State::new(1, 12, 0),
                State::new(17, 12, 0),
                Vec::new(),
                Vec::new(),
                None,
                None,
            ),
        ];
        let params = NegotiationParams {
            block_radius_cells: 0,
            commit_radius_cells: None,
            core_radius_cells: None,
            max_rounds: 4,
            history_weight: 2.0,
            history_increment: 1,
            no_ripup: false,
        };
        let (batch, _counters) = router
            .run_negotiated_batch(jobs, &params)
            .expect("the negotiated loop must not raise");
        // The binding's result `status` is "routed" exactly when no net
        // failed, and its `routes` hold one entry per job in `final_routes`.
        assert!(batch.failed_net_id.is_none(), "both nets must route");
        assert_eq!(batch.final_routes.len(), 2, "one committed route per net");
    }
}

//! Fixtures and helper functions shared by several of the search test
//! modules under `src/search/`: primitive libraries, route/stats
//! equivalence assertions, and the six test-only wrappers over the four
//! `unified_kernel` wrappers that give the pre-Slice-1 free-function call
//! sites their old signatures back (see the comment on the wrapper group
//! below). Moved out of `src/astar.rs`'s single `mod tests` (Milestone 3,
//! Slice 2); pure code motion, no behaviour change.

use crate::obstacle_map::{pack_xy, CellKey, ObstacleMap};
use crate::primitives::{
    create_photonic_primitive_library, Primitive, PrimitiveGeometry, PrimitiveLibrary,
    PrimitiveLibraryConfig,
};
use crate::search;
use crate::search::astar::config::AStarConfig;
use crate::search::astar::crossing_rules::CrossingSearchConfig;
use crate::search::state::{RouteResult, RouteSearchStats, State};
use crate::search::NetSearch;
use rustc_hash::FxHashSet;

pub(crate) fn primitive_library() -> PrimitiveLibrary {
    create_photonic_primitive_library(PrimitiveLibraryConfig {
        grid_size_um: 1.0,
        straight_short_cells: 1,
        straight_long_cells: 4,
        bend_radius_cells: 1,
        allow_45_degree_turns: true,
    })
}

/// A plain 4-connected unit-step grid library: every state can step one
/// cell in any cardinal direction at uniform cost, with no bends and no
/// diagonal moves. Not photonic; it gives crossing-rule tests a topology in
/// which a straight corridor is the only route shape.
pub(crate) fn grid4_unit_grid_primitive_library_for_tests(grid_size_um: f64) -> PrimitiveLibrary {
    assert!(grid_size_um > 0.0, "grid_size_um must be positive");
    let mut next_id = 0u16;
    let mut primitives_per_angle = Vec::with_capacity(8);
    for start_angle in 0..8u8 {
        let mut primitives = Vec::with_capacity(4);
        for (end_angle, dir) in [(0u8, (1, 0)), (2, (0, 1)), (4, (-1, 0)), (6, (0, -1))] {
            primitives.push(Primitive {
                id: next_id,
                start_angle,
                end_angle,
                dx: dir.0,
                dy: dir.1,
                footprint: vec![(0, 0), dir],
                length_um: grid_size_um,
                bend_cost: 0.0,
                geometry: PrimitiveGeometry::Straight {
                    length_um: grid_size_um,
                },
            });
            next_id += 1;
        }
        primitives_per_angle.push(primitives);
    }
    PrimitiveLibrary::new(primitives_per_angle, grid_size_um)
}

/// Benchmark-like library: grid 1.0, bend radius 3, 45-degree turns.
pub(crate) fn primitive_library_bend3() -> PrimitiveLibrary {
    create_photonic_primitive_library(PrimitiveLibraryConfig {
        grid_size_um: 1.0,
        straight_short_cells: 1,
        straight_long_cells: 4,
        bend_radius_cells: 3,
        allow_45_degree_turns: true,
    })
}

pub(crate) fn primitive_library_no45_bend2() -> PrimitiveLibrary {
    create_photonic_primitive_library(PrimitiveLibraryConfig {
        grid_size_um: 1.0,
        straight_short_cells: 1,
        straight_long_cells: 4,
        bend_radius_cells: 2,
        allow_45_degree_turns: false,
    })
}

pub(crate) fn primitive_library_no45_bend1() -> PrimitiveLibrary {
    create_photonic_primitive_library(PrimitiveLibraryConfig {
        grid_size_um: 1.0,
        straight_short_cells: 1,
        straight_long_cells: 4,
        bend_radius_cells: 1,
        allow_45_degree_turns: false,
    })
}

pub(crate) fn pack_cells_for_test(cells: &[(i32, i32)]) -> FxHashSet<CellKey> {
    cells.iter().map(|&(x, y)| pack_xy(x, y)).collect()
}

// The three `NetSearch` request fixtures. Introduced for the `net_search_*`
// tests in `src/search/astar/mod.rs` (Milestone 3, Slice 3) and moved here
// in Slice 4 so the second engine's tests (`src/search/grid_dijkstra.rs`)
// run the same geometry against the same A* settings rather than a copy of
// it.

/// An empty 12x5 map and a straight, unobstructed source-to-target pair:
/// the fixture of `net_search_plain_request_takes_the_shortcut_path`.
pub(crate) fn plain_request_fixture() -> (ObstacleMap, PrimitiveLibrary, State, State, AStarConfig)
{
    (
        ObstacleMap::new(12, 5),
        primitive_library_no45_bend1(),
        State::new(1, 2, 0),
        State::new(8, 2, 0),
        AStarConfig {
            require_target_angle: true,
            ..AStarConfig::default()
        },
    )
}

/// `plain_request_fixture` with net 1 committed on (4, 1) and that cell
/// exempted from the clearance check: the fixture of
/// `net_search_dynamic_expansion_request_takes_the_dense_kernel_path`. The
/// returned cell set is the request's `clearance_exempt_cells`.
pub(crate) fn dynamic_expansion_request_fixture() -> (
    ObstacleMap,
    PrimitiveLibrary,
    State,
    State,
    AStarConfig,
    FxHashSet<CellKey>,
) {
    let (mut map, library, source, target, config) = plain_request_fixture();
    assert!(map.commit_route_with_clearance_overlap(1, &[(4, 1)], &[(4, 1)], &[]));
    let exempt_cells = pack_cells_for_test(&[(4, 1)]);
    (map, library, source, target, config, exempt_cells)
}

/// A 20x14 corridor between two static walls with net 1 committed straight
/// across it: the fixture of both `net_search_*_crossing_*` tests, whose
/// request can only reach the target by crossing net 1.
pub(crate) fn crossing_search_fixture() -> (
    ObstacleMap,
    PrimitiveLibrary,
    State,
    State,
    AStarConfig,
    CrossingSearchConfig,
) {
    let mut map = ObstacleMap::new(20, 14);
    for x in 3..=13 {
        map.add_static_cell(x, 5);
        map.add_static_cell(x, 7);
    }
    let partner_cells: Vec<(i32, i32)> = (2..=10).map(|y| (8, y)).collect();
    assert!(map.commit_route_with_clearance_and_allowed_core_overlaps(
        1,
        &partner_cells,
        &partner_cells,
        &[],
        &FxHashSet::default()
    ));

    let crossing = CrossingSearchConfig {
        diagnostics: crate::config::KernelDiagnostics::default(),
        net_id: 2,
        partners: vec![
            crate::search::astar::crossing_rules::CrossingSearchPartner {
                net_id: 1,
                waypoints: vec![(8, 2), (8, 10)],
                target_terminal_bump_guard: None,
                crossing_loss_override: None,
                single_discounted_crossing: false,
                registered_crossing_centres: Vec::new(),
            },
        ],
        crossing_half_size_cells: 0,
        bend_runout_cells: 0,
        crossing_loss: 3.0,
        terminal_bump_guard: None,
    };
    let config = AStarConfig {
        use_routing_window: false,
        enable_simple_routes: false,
        require_target_angle: false,
        ..AStarConfig::default()
    };

    (
        map,
        primitive_library_no45_bend1(),
        State::new(2, 6, 0),
        State::new(14, 6, 0),
        config,
        crossing,
    )
}

// The six deleted free functions (the old single-net search trait's
// free-function twins, see Milestone 3 Slice 1 of
// `.agent/execplans/2026-09-22-modular-readable-router-restructure.md`)
// had dozens of test call sites below that exercised them by their old
// signature. Rather than build a `SearchRequest`/`SearchEnvironment` by
// hand at each one, these test-only helpers build the request once,
// per shape, and keep the old signature so each call site's own
// behaviour-under-test stays exactly as it was.

pub(crate) fn test_route_single_net_with_config_reporting_stats(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    out_stats: &mut RouteSearchStats,
) -> Option<RouteResult> {
    let env = search::SearchEnvironment {
        obstacle_map,
        primitives,
    };
    let request = search::SearchRequest {
        source,
        target,
        port_open_cells,
        dynamic_expansion: None,
        crossing: None,
        config,
    };
    let outcome = search::AStarSearch.search(&env, &request);
    *out_stats = outcome.stats;
    outcome.route
}

pub(crate) fn test_route_single_net_with_dynamic_expansion_config(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
) -> Option<RouteResult> {
    let env = search::SearchEnvironment {
        obstacle_map,
        primitives,
    };
    let request = search::SearchRequest {
        source,
        target,
        port_open_cells,
        dynamic_expansion: Some(search::DynamicExpansion {
            radius_cells: dynamic_expansion_radius_cells,
            clearance_exempt_cells: dynamic_clearance_exempt_cells,
        }),
        crossing: None,
        config,
    };
    search::AStarSearch.search(&env, &request).route
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn test_route_single_net_with_dynamic_expansion_config_reporting_stats(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
    out_stats: &mut RouteSearchStats,
) -> Option<RouteResult> {
    let env = search::SearchEnvironment {
        obstacle_map,
        primitives,
    };
    let request = search::SearchRequest {
        source,
        target,
        port_open_cells,
        dynamic_expansion: Some(search::DynamicExpansion {
            radius_cells: dynamic_expansion_radius_cells,
            clearance_exempt_cells: dynamic_clearance_exempt_cells,
        }),
        crossing: None,
        config,
    };
    let outcome = search::AStarSearch.search(&env, &request);
    *out_stats = outcome.stats;
    outcome.route
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn test_route_single_net_with_collision_crossing_config(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    reservation_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
    crossing: &CrossingSearchConfig,
) -> Option<RouteResult> {
    test_route_single_net_with_collision_crossing_config_with_stats(
        obstacle_map,
        primitives,
        source,
        target,
        port_open_cells,
        reservation_open_cells,
        config,
        dynamic_expansion_radius_cells,
        dynamic_clearance_exempt_cells,
        crossing,
    )
    .0
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn test_route_single_net_with_collision_crossing_config_with_stats(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    reservation_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
    crossing: &CrossingSearchConfig,
) -> (Option<RouteResult>, RouteSearchStats) {
    let env = search::SearchEnvironment {
        obstacle_map,
        primitives,
    };
    // A test that names no reservation set means the port set, and one
    // that names neither means the empty set; the request itself always
    // carries one.
    let empty_reservation_fallback: FxHashSet<CellKey> = FxHashSet::default();
    let reservation_open_cells = reservation_open_cells
        .or(port_open_cells)
        .unwrap_or(&empty_reservation_fallback);
    let request = search::SearchRequest {
        source,
        target,
        port_open_cells,
        dynamic_expansion: Some(search::DynamicExpansion {
            radius_cells: dynamic_expansion_radius_cells,
            clearance_exempt_cells: dynamic_clearance_exempt_cells,
        }),
        crossing: Some(search::CrossingSearch {
            config: crossing,
            reservation_open_cells,
        }),
        config,
    };
    let outcome = search::AStarSearch.search(&env, &request);
    (outcome.route, outcome.stats)
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn test_route_single_net_with_crossing_config(
    obstacle_map: &ObstacleMap,
    primitives: &PrimitiveLibrary,
    source: State,
    target: State,
    port_open_cells: Option<&FxHashSet<CellKey>>,
    config: &AStarConfig,
    dynamic_expansion_radius_cells: i32,
    dynamic_clearance_exempt_cells: Option<&FxHashSet<CellKey>>,
    crossing: &CrossingSearchConfig,
) -> Option<RouteResult> {
    let env = search::SearchEnvironment {
        obstacle_map,
        primitives,
    };
    // The reservation set of this helper is the port set.
    let no_port_open_cells: FxHashSet<CellKey> = FxHashSet::default();
    let request = search::SearchRequest {
        source,
        target,
        port_open_cells,
        dynamic_expansion: Some(search::DynamicExpansion {
            radius_cells: dynamic_expansion_radius_cells,
            clearance_exempt_cells: dynamic_clearance_exempt_cells,
        }),
        crossing: Some(search::CrossingSearch {
            config: crossing,
            reservation_open_cells: port_open_cells.unwrap_or(&no_port_open_cells),
        }),
        config,
    };
    search::AStarSearch.search(&env, &request).route
}

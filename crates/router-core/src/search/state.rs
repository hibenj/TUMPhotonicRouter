//! Search state and result types: `State` (grid position plus heading),
//! `RouteResult`, `RouteSearchStats`, and the small helper that looks up a
//! primitive by id.

use crate::obstacle_map::NetId;
use crate::primitives::PrimitiveLibrary;
use crate::search::astar::config::PRIMITIVE_TRANSITION_CLASS_COUNT;
use rustc_hash::FxHashMap;

/// Router search state: grid position plus 45-degree heading index.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct State {
    /// Grid column, in cells.
    pub x: i32,
    /// Grid row, in cells.
    pub y: i32,
    /// Heading index 0..=7 in 45-degree steps: 0 is east, counted
    /// counter-clockwise (see `crate::primitives::DIRECTIONS`).
    pub angle: u8,
}

impl State {
    /// Build a state; `angle` is reduced modulo 8.
    pub fn new(x: i32, y: i32, angle: u8) -> Self {
        Self {
            x,
            y,
            angle: angle % 8,
        }
    }
}

/// Result of one successful single-net route.
#[derive(Clone, Debug)]
pub struct RouteResult {
    /// The states along the route in order: the source first, the reached
    /// target last.
    pub states: Vec<State>,
    /// Ids (`Primitive::id`) of the primitives taken, in route order; each
    /// one starts at the heading of the state before it.
    pub primitives: Vec<u16>,
    /// Grid cells covered by the footprints of those primitives, in route
    /// order, each cell listed once.
    pub cells: Vec<(i32, i32)>,
    /// The route's centre line as grid points with collinear points
    /// dropped: the source cell, every cell where the direction changes,
    /// and the reached target cell.
    pub compressed_waypoints: Vec<(i32, i32)>,
    /// Sum of the primitives' `length_um`, in micrometers.
    pub total_length_um: f64,
    /// Accumulated search cost of the reached state: the length in
    /// micrometers plus the weighted bend, history, congestion and crossing
    /// terms. A simple route reports its length here.
    pub total_cost: f64,
    /// The target state the caller asked for.
    pub requested_target: State,
    /// The state the route ends in. It can differ from `requested_target`
    /// within the target tolerance and the accepted target headings.
    pub reached_target: State,
    /// Counters and timings of the search that produced the route.
    pub stats: RouteSearchStats,
}

/// Counters and timings of one single-net search call. Counters add up over
/// all routing-window attempts of the call unless a field says "last".
/// Fields ending in `_time_us` are microseconds and stay 0 unless
/// `AStarConfig::collect_detailed_timing` is set, except where noted.
#[derive(Clone, Debug, Default)]
pub struct RouteSearchStats {
    /// Search attempts made: one per distinct routing window tried, plus
    /// one for the full-grid fallback. 0 when routing windows are off.
    pub window_attempts: u32,
    /// True when every window failed and the search was retried on the full
    /// grid.
    pub used_full_grid_fallback: bool,
    /// Smallest x of the last window tried, in cells (inclusive). The
    /// full-grid fallback records the whole map.
    pub last_window_min_x: i32,
    /// Largest x of the last window tried, in cells (inclusive).
    pub last_window_max_x: i32,
    /// Smallest y of the last window tried, in cells (inclusive).
    pub last_window_min_y: i32,
    /// Largest y of the last window tried, in cells (inclusive).
    pub last_window_max_y: i32,
    /// Area of the last window tried, in cells.
    pub last_window_area_cells: i64,
    /// States taken off the open set, closed and expanded.
    pub expanded_states: usize,
    /// Candidate moves generated from expanded states, before any legality
    /// check.
    pub generated_neighbors: usize,
    /// Entries pushed onto the open set, the source seed included.
    pub heap_pushes: usize,
    /// Entries popped from the open set, discarded ones included.
    pub heap_pops: usize,
    /// Popped entries discarded without expansion: the sum of
    /// `stale_generation_heap_entries` and `closed_heap_entries`.
    pub skipped_duplicate_heap_entries: usize,
    /// Popped entries discarded because a cheaper entry for the same state
    /// had been pushed after them.
    pub stale_generation_heap_entries: usize,
    /// Popped entries discarded because their state was already closed.
    pub closed_heap_entries: usize,
    /// Largest number of entries the open set held at once.
    pub max_heap_size: usize,
    /// States in the dense search storage of the last attempt (window cells
    /// times 8 headings).
    pub dense_search_states: usize,
    /// Bytes allocated for that storage.
    pub dense_search_storage_bytes: usize,
    /// Times a state's best known cost was set or lowered, the source seed
    /// included.
    pub best_cost_updates: usize,
    /// Times a state's parent was set: every best-cost update except the
    /// source seed.
    pub parent_updates: usize,
    /// Footprint collision checks of candidate moves against the dense
    /// grid; counted at the same places as `primitive_footprint_checks`.
    pub obstacle_clearance_checks: usize,
    /// Moves rejected because they end outside the routing window.
    pub window_rejects: usize,
    /// Moves rejected because their footprint is blocked and no crossing
    /// rule admits them, or because they run into a crossing reservation of
    /// the same route.
    pub footprint_rejects: usize,
    /// Diagonal moves whose compact halo touched a blocked cell while their
    /// own footprint was free (see the Tier-1 gate in the unified kernel).
    pub diagonal_halo_contacts: usize,
    /// Candidate moves generated, per primitive transition class. Index 0
    /// is the short straight, 1 the long straight, 2 the 45-degree bend, 3
    /// the 90-degree bend; the same indexing holds for every `*_by_class`
    /// field.
    pub primitive_generated_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// Moves ending outside the routing window, per class.
    pub primitive_bounds_rejects_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// Moves ending in an already closed state, per class.
    pub primitive_closed_rejects_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// Moves dropped because they do not lower the cost of the state they
    /// reach, per class.
    pub primitive_cost_pruned_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// Footprint collision checks, per class.
    pub primitive_footprint_checks_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// `footprint_rejects`, per class.
    pub primitive_footprint_rejects_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// Moves that lowered the cost of the state they reach and were queued,
    /// per class.
    pub primitive_accepted_by_class: [usize; PRIMITIVE_TRANSITION_CLASS_COUNT],
    /// Footprint collision checks of candidate moves.
    pub primitive_footprint_checks: usize,
    /// Footprint cells covered by those checks (a count of cells).
    pub primitive_footprint_cells_tested: usize,
    /// Footprint checks answered by one rectangle or line query because the
    /// footprint fills its bounding box.
    pub primitive_footprint_rect_checks: usize,
    /// Footprint rejects of moves whose footprint fills its bounding box.
    pub primitive_footprint_rect_rejects: usize,
    /// Moves evaluated by the crossing rules that touch no other net
    /// (footprint and halo free).
    pub crossing_hotpath_no_contact: usize,
    /// Moves evaluated by the crossing rules as a possible contact with
    /// another net.
    pub crossing_hotpath_contact_checks: usize,
    /// Contact checks rejected because a witness cell is a static obstacle
    /// that is not among the port-open cells.
    pub crossing_hotpath_static_rejects: usize,
    /// Contact checks that found no other net on the move's witness cells.
    pub crossing_hotpath_no_owner_contacts: usize,
    /// Contact checks that found exactly one other net.
    pub crossing_hotpath_single_owner_contacts: usize,
    /// Contact checks that found two or more other nets.
    pub crossing_hotpath_multi_owner_contacts: usize,
    /// Witness cells examined while looking for the nets a move touches.
    pub crossing_hotpath_witness_cells_scanned: usize,
    /// Pairs of a route segment and a partner segment tested for an
    /// intersection.
    pub crossing_hotpath_partner_segment_checks: usize,
    /// Of those pairs, the ones dismissed because their bounding boxes do
    /// not overlap.
    pub crossing_hotpath_partner_segment_bbox_rejects: usize,
    /// Of those pairs, the ones that intersect.
    pub crossing_hotpath_intersection_hits: usize,
    /// Time spent in contact checks, in microseconds.
    pub crossing_hotpath_total_time_us: u128,
    /// Part of that time spent finding the contacted nets.
    pub crossing_hotpath_owner_scan_time_us: u128,
    /// Part of that time spent intersecting route and partner segments.
    pub crossing_hotpath_segment_time_us: u128,
    /// Part of that time spent checking and booking crossing reservations.
    pub crossing_hotpath_reservation_time_us: u128,
    /// Intersections of a move with a partner route examined as crossing
    /// candidates; counted together with
    /// `crossing_hotpath_intersection_hits`.
    pub crossing_candidate_checks: usize,
    /// Crossings accepted on candidate moves during the search, not only
    /// those of the final route.
    pub crossing_accepted: usize,
    /// Moves rejected because a bend touches the core of another net.
    pub crossing_reject_non_straight: usize,
    /// Crossings rejected because route and partner are not perpendicular.
    pub crossing_reject_not_perpendicular: usize,
    /// Crossings rejected because a required straight margin is too short
    /// (other than the route's own run after the crossing, see
    /// `crossing_reject_pending_straight`) or a terminal bump guard is not
    /// met.
    pub crossing_reject_margin: usize,
    /// Moves rejected because they touch the core of a net that is not one
    /// of the search's crossing partners.
    pub crossing_reject_unexpected_owner: usize,
    /// Accepted crossings with a partner carrying a `crossing_loss_override`
    /// (a planned pair in crossing-guided mode).
    pub crossing_accepted_planned: usize,
    /// Accepted crossings with a budgeted planned partner that was already
    /// crossed on the path (priced at the full `crossing_loss`).
    pub crossing_accepted_over_budget: usize,
    /// Contacts with a partner that no legal intersection explains, where a
    /// partner segment was found at the contact and none of them was
    /// non-perpendicular.
    pub crossing_reject_unmatched_centerline: usize,
    /// Contacts rejected for the remaining reasons: a witness cell out of
    /// bounds or statically blocked, a blocked crossing footprint, a
    /// crossing too close to a registered crossing element, a missing
    /// crossing event, or a contact with no partner segment.
    pub crossing_reject_unmatched_footprint: usize,
    /// Moves rejected over the straight run required after a crossing: a
    /// move other than that straight while the run is still owed, or a
    /// crossing whose run after it would be too short.
    pub crossing_reject_pending_straight: usize,
    /// Crossing rejected because its +-half_size reservation window overlaps
    /// a window of an earlier crossing of the same route (elements would
    /// overlap; the post-search `crossing_events_have_disjoint_reservations`
    /// check would discard the whole route).
    pub crossing_reject_reservation_overlap: usize,
    // Analysis-only partner breakdowns. These are disabled in normal routing
    // unless `router.diagnostics.analysis_crossing_partner_counters` is on.
    /// Rejected crossings per partner net id (margin, reservation,
    /// footprint and pending-straight rejects; not the non-perpendicular
    /// ones). Empty unless the analysis counters are on.
    pub crossing_perpendicular_reject_by_partner: FxHashMap<NetId, usize>,
    /// Per partner net id, crossings rejected because the route's straight
    /// run after the crossing is too short. Empty unless the analysis
    /// counters are on.
    pub crossing_after_margin_by_partner: FxHashMap<NetId, usize>,
    // Active repair metric: counts the first partner whose accepted crossing
    // cannot complete the required post-crossing straight.
    /// Per partner net id, moves rejected while the straight run owed after
    /// crossing that partner was still open.
    pub crossing_pending_straight_by_partner: FxHashMap<NetId, usize>,
    /// Attempts given up before searching because the window needs more
    /// than `max_dense_states` states or its dense grid could not be built
    /// (for example over `max_dense_obstacle_cells`).
    pub dense_grid_build_failures: usize,
    /// Area of the largest window tried, in cells.
    pub max_window_area_cells: i64,
    /// Blocked cells in the dense grid of the last attempt.
    pub dense_grid_cells: usize,
    /// Wall time of the whole search call, in microseconds, added to the
    /// route it returns.
    pub route_search_total_time_us: u128,
    /// Time to build the dense grid of the last attempt, in microseconds.
    /// Measured even without detailed timing.
    pub dense_grid_build_time_us: u128,
    /// Time spent in the main search loop, in microseconds.
    pub search_loop_time_us: u128,
    /// Engine time spent setting up the call's obstacle data before the
    /// search, in microseconds.
    pub obstacle_map_prepare_time_us: u128,
    /// Engine time spent trying a simple route before the search, in
    /// microseconds.
    pub simple_route_time_us: u128,
    /// Engine time spent building the cells to commit for the route
    /// (blocked and core cells), in microseconds.
    pub commit_prepare_time_us: u128,
    /// Engine time spent committing the route to the obstacle map, in
    /// microseconds.
    pub commit_time_us: u128,
    /// Time in the neighbour loop without its heap and legality parts, in
    /// microseconds. Also needs the hot-loop timing diagnostic.
    pub neighbor_generation_time_us: u128,
    /// Time pushing onto the open set, in microseconds. Also needs the
    /// hot-loop timing diagnostic.
    pub heap_operation_time_us: u128,
    /// Time in footprint collision checks, in microseconds. Also needs the
    /// hot-loop timing diagnostic.
    pub legality_check_time_us: u128,
    /// Time rebuilding the route from the parent links, in microseconds.
    pub reconstruction_time_us: u128,
    /// 1 when the engine that handled the request cannot serve that kind of
    /// request at all and returned no route for that reason alone (today:
    /// `crate::search::GridDijkstraSearch` given a `SearchRequest` with a
    /// `crossing` part). 0 everywhere else, including every ordinary search
    /// failure. Nothing but the engine's own tests reads it.
    pub unsupported_request: u32,
    /// Searches that reached the goal by a path that crosses itself and
    /// returned no route for that reason (`RouteRefusal::CrossesItself`).
    /// Not counted for the simple routes. Read by the search's tests.
    pub self_crossing_refusals: u32,
    /// Why the search found no route: how its last attempt ended. `None`
    /// when it found one.
    pub failure: Option<SearchFailure>,
}

/// Why a search found no route. Of these only `NoRoute` says that none
/// exists; after every other one a search with a larger window, more
/// budget or more time may still find one.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SearchFailure {
    /// The request was not searched: an entry guard refused it, or the
    /// engine cannot serve its kind.
    Rejected,
    /// Every state that can be reached on the whole map was expanded.
    NoRoute,
    /// Every state that can be reached inside the last window was expanded;
    /// the map outside it was not searched.
    WindowExhausted,
    /// The cap on iterations or the expansion budget of the call ran out.
    BudgetRanOut,
    /// The time limit of the search ran out.
    TimedOut,
    /// The first path to the goal crosses itself (`RouteRefusal`).
    PathCrossesItself,
    /// The search could not be set up or ended on an error of its own
    /// bookkeeping (no window holds both ends, the dense grid was refused,
    /// a broken chain of parents).
    NotSearched,
}

pub(crate) fn find_primitive(
    primitives: &PrimitiveLibrary,
    start_angle: u8,
    primitive_id: u16,
) -> Option<&crate::primitives::Primitive> {
    primitives
        .get_primitives_for_angle(start_angle)
        .iter()
        .find(|p| p.id == primitive_id)
}

/// Unit tests for `State` and the search-statistics defaults.
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn state_new_keeps_the_position_and_normalises_the_heading_modulo_eight() {
        let state = State::new(3, -4, 2);
        assert_eq!((state.x, state.y, state.angle), (3, -4, 2));
        // 8 is one full turn: it normalises to 0, and 9 to 1.
        assert_eq!(State::new(0, 0, 8).angle, 0);
        assert_eq!(State::new(0, 0, 9).angle, 1);
        assert_eq!(State::new(0, 0, 15).angle, 7);
        assert_eq!(State::new(0, 0, 16).angle, 0);
    }

    #[test]
    fn state_new_normalises_a_negative_heading_as_its_unsigned_byte() {
        // `angle` is a `u8`, so a negative heading can only reach
        // `State::new` as its two's-complement byte, and `% 8` is taken of
        // that: -1 arrives as 255 and normalises to 7, -3 as 253 and
        // normalises to 5, -8 as 248 and normalises to 0. Those are the
        // same values as `(-1).rem_euclid(8)` and friends, because 256 is
        // a multiple of 8 -- the type, not a normalisation step, is what
        // makes a negative heading well-defined here.
        assert_eq!(State::new(0, 0, (-1i32) as u8).angle, 7);
        assert_eq!(State::new(0, 0, (-3i32) as u8).angle, 5);
        assert_eq!(State::new(0, 0, (-8i32) as u8).angle, 0);
    }

    #[test]
    fn state_is_compared_and_hashed_on_all_three_fields() {
        assert_eq!(State::new(1, 2, 3), State::new(1, 2, 11));
        assert_ne!(State::new(1, 2, 3), State::new(1, 2, 4));
        assert_ne!(State::new(1, 2, 3), State::new(2, 1, 3));
    }

    #[test]
    fn route_search_stats_default_is_all_zeros_and_empty() {
        let stats = RouteSearchStats::default();
        assert_eq!(stats.window_attempts, 0);
        assert!(!stats.used_full_grid_fallback);
        assert_eq!(stats.expanded_states, 0);
        assert_eq!(stats.generated_neighbors, 0);
        assert_eq!(stats.heap_pushes, 0);
        assert_eq!(stats.heap_pops, 0);
        assert_eq!(stats.max_heap_size, 0);
        assert_eq!(stats.last_window_area_cells, 0);
        assert_eq!(stats.diagonal_halo_contacts, 0);
        assert_eq!(stats.crossing_candidate_checks, 0);
        assert_eq!(stats.crossing_accepted, 0);
        assert_eq!(stats.route_search_total_time_us, 0);
        assert_eq!(stats.crossing_hotpath_total_time_us, 0);
        assert!(stats.crossing_perpendicular_reject_by_partner.is_empty());
        assert!(stats.crossing_after_margin_by_partner.is_empty());
        assert!(stats.crossing_pending_straight_by_partner.is_empty());
    }

    #[test]
    fn route_search_stats_default_zeros_every_per_primitive_class_array() {
        let stats = RouteSearchStats::default();
        for (name, counters) in [
            ("generated", stats.primitive_generated_by_class),
            ("bounds_rejects", stats.primitive_bounds_rejects_by_class),
            ("closed_rejects", stats.primitive_closed_rejects_by_class),
            ("cost_pruned", stats.primitive_cost_pruned_by_class),
            (
                "footprint_checks",
                stats.primitive_footprint_checks_by_class,
            ),
            (
                "footprint_rejects",
                stats.primitive_footprint_rejects_by_class,
            ),
            ("accepted", stats.primitive_accepted_by_class),
        ] {
            assert_eq!(counters.len(), PRIMITIVE_TRANSITION_CLASS_COUNT);
            assert!(
                counters.iter().all(|value| *value == 0),
                "primitive_{name}_by_class must default to all zeros, got {counters:?}"
            );
        }
    }

    #[test]
    fn unsupported_request_defaults_to_zero() {
        // Only an engine's own tests read this field; it is 1 exactly when
        // the engine cannot serve that kind of request at all.
        assert_eq!(RouteSearchStats::default().unsupported_request, 0);
    }
}

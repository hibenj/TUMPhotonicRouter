//! The values a batch hands through the engine: the route job of one net,
//! the attempt and trace records, the batch timings, the committed batch
//! state and the result of an endpoint correction.

use rustc_hash::{FxHashMap, FxHashSet};

use crate::obstacle_map::CellKey;
use crate::search::state::RouteResult;

use crate::engine::*;
use crate::search::state::State;

/// One net to route: its two grid states, the cells opened and exempted for
/// it and its two port positions. The negotiated loop takes a list of
/// these, in routing order.
#[derive(Clone)]
pub struct NativeRouteJob {
    /// The net's id, the key of its committed route.
    pub net_id: u64,
    /// The grid cell and heading the route starts from.
    pub source: State,
    /// The grid cell the route ends in; the angle is the arrival heading.
    pub target: State,
    /// The cells opened for this net, typically its two port footprints:
    /// its searches may enter them although they are static obstacles.
    pub opened_cells: Vec<(i32, i32)>,
    /// `opened_cells` as packed cell keys.
    pub opened_cell_keys: FxHashSet<CellKey>,
    /// The cells where other nets' clearance halos are ignored for this net
    /// (its port approaches, see `route_dynamic_clearance_exempt_cells`).
    /// Empty: no exemption.
    pub clearance_exempt_cells: Vec<(i32, i32)>,
    /// `clearance_exempt_cells` as packed cell keys.
    pub clearance_exempt_cell_keys: FxHashSet<CellKey>,
    /// Static cells taken off the obstacle map once this net is routed and
    /// committed, as packed keys (the `foreign_keepout_cleanup_cells` of
    /// the Python `RouteJob`). Empty: nothing is removed.
    pub static_cleanup_cell_keys: FxHashSet<CellKey>,
    /// Position of the source routing endpoint in um, `None` when the
    /// caller supplies none.
    pub source_port_um: Option<(f64, f64)>,
    /// Position of the target routing endpoint in um, `None` when the
    /// caller supplies none.
    pub target_port_um: Option<(f64, f64)>,
}

impl NativeRouteJob {
    /// A job from its parts. The three cell lists are also packed into
    /// their key sets; `static_cleanup_cells` is kept as keys only.
    #[expect(
        clippy::too_many_arguments,
        reason = "predates the coding standard; the arguments are not yet grouped into a struct"
    )]
    pub fn new(
        net_id: u64,
        source: State,
        target: State,
        opened_cells: Vec<(i32, i32)>,
        clearance_exempt_cells: Vec<(i32, i32)>,
        static_cleanup_cells: Vec<(i32, i32)>,
        source_port_um: Option<(f64, f64)>,
        target_port_um: Option<(f64, f64)>,
    ) -> Self {
        let opened_cell_keys = pack_cells(&opened_cells);
        let clearance_exempt_cell_keys = pack_cells(&clearance_exempt_cells);
        let static_cleanup_cell_keys = pack_cells(&static_cleanup_cells);
        Self {
            net_id,
            source,
            target,
            opened_cells,
            opened_cell_keys,
            clearance_exempt_cells,
            clearance_exempt_cell_keys,
            static_cleanup_cell_keys,
            source_port_um,
            target_port_um,
        }
    }
}

/// The record of one search of a batch, found or failed. The batch result
/// lists them in the order the searches ran.
#[derive(Clone)]
pub struct NativeRouteAttempt {
    /// The kind of search, which is also the timing bucket it counts in:
    /// `normal_route`, `probe_route` or `braid_ripup`.
    pub bucket_name: &'static str,
    /// The net that was searched.
    pub net_id: u64,
    /// The route found, `None` when the attempt failed.
    pub route: Option<RouteResult>,
    /// True when the attempt produced no committed route.
    pub failed: bool,
    /// The failure message, `None` on success.
    pub error: Option<String>,
    /// `Some(0)` for the searches of a braid rip-up, `None` for every other
    /// attempt.
    pub repair_round: Option<u32>,
    /// The victim of the braid rip-up this search belongs to; empty for
    /// every other attempt.
    pub candidate_blockers: Vec<u64>,
    /// The net ripped up for this search (the braid rip-up's victim); empty
    /// for every other attempt.
    pub ripup_ids: Vec<u64>,
}

/// One step of a batch's rip-up bookkeeping (a local or global rip-up, a
/// history clear). The batch result returns them as `repair_trace`.
#[derive(Clone, Debug)]
pub struct NativeRepairTraceEvent {
    /// What happened: `local_ripup`, `global_ripup` or `history_clear`. The
    /// `event` key of the Python dictionary.
    pub event_name: &'static str,
    /// The engine that emitted the event; `Some("negotiated")` on every
    /// event of the current engine.
    pub route_order: Option<&'static str>,
    /// The rule that ran: `ripup_illegal_partners`,
    /// `ripup_failed_and_blockers` or `epoch_boundary`.
    pub action: Option<&'static str>,
    /// The blocked net of a local rip-up; for a global rip-up and a history
    /// clear the first net that ended the round unrouted.
    pub net_id: u64,
    /// The round of the negotiated loop, counted from 1.
    pub repair_round: Option<u32>,
    /// Not set by the current engine; always `None`.
    pub repair_set_index: Option<u64>,
    /// Local rip-up: the nets ripped up for the blocked net. Global rip-up:
    /// the nets that ended the round unrouted. Empty for a history clear.
    pub candidate_blockers: Vec<u64>,
    /// Not filled by the current engine; always empty.
    pub ripup_ids: Vec<u64>,
    /// Global rip-up: the blockers ripped up, in rip order. Empty for the
    /// other events.
    pub victim_order: Vec<u64>,
    /// Not set by the current engine; always `None`.
    pub victim_first: Option<bool>,
    /// Not set by the current engine; always `None`.
    pub reverse_victim_order: Option<bool>,
    /// Not set by the current engine; always `None`.
    pub success: Option<bool>,
    /// Not set by the current engine; always `None`.
    pub error: Option<String>,
}

/// Where the time of one batch went, in microseconds. Every field stays 0
/// unless detailed timing is collected (`collect_detailed_timing` of the A*
/// parameters). The binding reports them in seconds as `timings_s`.
#[derive(Default)]
pub struct NativeBatchTimings {
    /// Never written by the current engine; always 0.
    pub route_job_unpack_us: u128,
    /// Sum of `obstacle_map_prepare_time_us` over the routes found: setting
    /// up a search's view of the obstacle map.
    pub obstacle_map_prepare_us: u128,
    /// Sum of `route_search_total_time_us` over the routes found: the whole
    /// search call.
    pub route_search_total_us: u128,
    /// Sum of `simple_route_time_us` over the routes found: the
    /// simple-route candidates tried before the kernel search.
    pub simple_route_candidate_us: u128,
    /// Sum of `search_loop_time_us` over the routes found: the kernel's
    /// search loop.
    pub dense_astar_us: u128,
    /// Sum of `commit_prepare_time_us` over the routes found: building the
    /// cells a commit registers.
    pub commit_cell_build_us: u128,
    /// Sum of `commit_time_us` over the routes found: the commit on the
    /// obstacle map.
    pub commit_update_dynamic_map_us: u128,
    /// Wall time of the loop's plain route-and-commit calls (the
    /// `normal_route` attempts), failed ones included.
    pub normal_route_wall_us: u128,
    /// Wall time of the probe searches (a net routed as if no other net
    /// were there), failed ones included.
    pub probe_route_wall_us: u128,
    /// Wall time of routing a net while its braid partner is ripped up,
    /// failed calls included.
    pub repair_failed_net_wall_us: u128,
    /// Wall time of rerouting ripped-up braid partners: the plain search
    /// and, when it fails, the repair search.
    pub reroute_victims_wall_us: u128,
    /// The part of `normal_route_wall_us` spent in calls that failed.
    pub normal_route_failed_wall_us: u128,
    /// The part of `probe_route_wall_us` spent in probes that found no
    /// path.
    pub probe_route_failed_wall_us: u128,
    /// The part of `repair_failed_net_wall_us` spent in calls that failed.
    pub repair_failed_net_failed_wall_us: u128,
    /// The part of `reroute_victims_wall_us` spent in searches that failed.
    pub reroute_victims_failed_wall_us: u128,
    /// Time a probe spent after its search: finding the probe route's
    /// crossings and ordering the candidate blockers.
    pub repair_probe_victim_selection_us: u128,
    /// Never written by the current engine; always 0.
    pub repair_state_reset_us: u128,
    /// Time spent taking braid victims' routes off the map.
    pub ripup_us: u128,
    /// Never written by the current engine; always 0.
    pub history_update_us: u128,
    /// Time the Python binding spent converting routes to `RouteResult`
    /// objects.
    pub route_result_construction_us: u128,
    /// Time the Python binding spent filling the result dictionary.
    pub python_return_dict_us: u128,
}

impl NativeBatchTimings {
    pub(crate) fn add_route_result_stats(&mut self, route: &RouteResult) {
        self.obstacle_map_prepare_us += route.stats.obstacle_map_prepare_time_us;
        self.route_search_total_us += route.stats.route_search_total_time_us;
        self.simple_route_candidate_us += route.stats.simple_route_time_us;
        self.dense_astar_us += route.stats.search_loop_time_us;
        self.commit_cell_build_us += route.stats.commit_prepare_time_us;
        self.commit_update_dynamic_map_us += route.stats.commit_time_us;
    }

    pub(crate) fn add_route_result_stats_if(&mut self, enabled: bool, route: &RouteResult) {
        if enabled {
            self.add_route_result_stats(route);
        }
    }
}

/// What a batch has committed and recorded so far. The negotiated loop
/// returns it; the binding turns it into the Python result dictionary.
#[derive(Default)]
pub struct RepairBatchState {
    /// The committed route of every net currently routed, by net id; a
    /// ripped-up net is removed.
    pub final_routes: FxHashMap<u64, RouteResult>,
    /// Every search of the batch, in the order they ran.
    pub attempts: Vec<NativeRouteAttempt>,
    /// The rip-ups and history clears of the batch, in order.
    pub repair_trace: Vec<NativeRepairTraceEvent>,
    /// Number of braid rip-ups in which the net was rerouted and its
    /// partner either rerouted too or left ripped. A pass that is rolled
    /// back afterwards still counts.
    pub repair_count: u32,
    /// The net the batch failed on: the net whose probe found no path, or
    /// the first net still queued when the rounds ran out. `None`: every
    /// net routed.
    pub failed_net_id: Option<u64>,
    /// The message of that failure, `None` when every net routed.
    pub failed_error: Option<String>,
    /// Where the time went, see `NativeBatchTimings`.
    pub timings: NativeBatchTimings,
}

pub(crate) struct ProbeState {
    pub(crate) probe_route: RouteResult,
    pub(crate) crossing_repair_enabled: bool,
    pub(crate) probe_crossing_events: Vec<CrossingEvent>,
    pub(crate) probe_realized_crossing_violations: Vec<InvalidCrossingIntersection>,
    pub(crate) candidate_blockers: Vec<u64>,
    /// Crossings disabled (contribution 2, or crossings off): the
    /// committed nets whose centerline the probe's free path geometrically
    /// intersects. Every one of them must move for this net to route, so
    /// `ripup_illegal_crossing_partners` rips them all (2026-09-16,
    /// multiportmmi_128x128 fan-out: the old single-candidate fallback
    /// ripped a halo neighbour and 17 of 20 post-rip-up searches failed).
    pub(crate) probe_intersecting_partners: Vec<u64>,
}

pub(crate) enum PlainRouteOutcome {
    Routed,
    NotResolved,
}

/// Result of `try_ripup_single_victim_and_reroute_with`: both nets routed
/// (`Both`), the net routed but the victim could not be rerouted and, on
/// request, stays ripped with the net's new route kept (`NetOnly`), or the
/// attempt was rolled back entirely (`Failed`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum VictimRerouteOutcome {
    Both,
    NetOnly,
    Failed,
}

/// Result of one `try_braid_repair` pass: the pair was repaired (`Kept`),
/// rolled back to the braid (`Failed`), or -- the negotiated engine's
/// escalation (2026-09-15 fan-out analysis, Milestone 8 of
/// `.agent/execplans/2026-09-14-lidar-style-negotiated-ripup-endgame.md`)
/// -- the net now holds its braid-free route and the partner stays ripped
/// for the caller to re-queue (`VictimRipped`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BraidRepairOutcome {
    Kept(u64),
    Failed(u64),
    VictimRipped(u64),
}

/// The result of an endpoint correction: the centerline that meets the port
/// positions and the candidate that produced it.
pub struct NativeEndpointCorrection {
    /// The corrected centerline in um.
    pub centerline: Vec<(f64, f64)>,
    /// True when an offset-bump candidate was accepted and committed to the
    /// router; false for a correction without a bump and for a call that
    /// only tests.
    pub committed_bump: bool,
    /// Index of the accepted candidate in the list of candidates tried,
    /// `None` when the correction needed no candidate.
    pub candidate_index: Option<usize>,
    /// Label of the accepted candidate; `normal_segment` for the plain
    /// correction of a centerline segment, `None` for the correction of a
    /// route without bump candidates.
    pub candidate_label: Option<String>,
}

pub(crate) const LONG_STRAIGHT_CONGESTION_MIN_UM: f64 = 200.0;

pub(crate) const LONG_STRAIGHT_CONGESTION_LATERAL_RADIUS_CELLS: i32 = 5;

pub(crate) const LONG_STRAIGHT_CONGESTION_AMOUNT: u32 = 1;

pub(crate) const NEGOTIATED_BUDGET_BRAID: u64 = 10_000_000;

pub(crate) const NEGOTIATED_BRAID_MAX_PASSES: u32 = 4;

pub(crate) const NEGOTIATED_PROBE_GUIDANCE_LOSS: f64 = 0.0;

/// Unit tests for the job and batch-state constructors, Milestone 6
/// Slice 3 of
/// `.agent/execplans/2026-09-22-modular-readable-router-restructure.md`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::test_support::fresh_repair_batch_state;
    use crate::obstacle_map::pack_xy;

    #[test]
    fn native_route_job_new_maps_every_argument_to_its_field() {
        let job = NativeRouteJob::new(
            7,
            State::new(1, 2, 0),
            State::new(3, 4, 4),
            vec![(1, 2), (2, 2)],
            vec![(5, 5)],
            vec![(6, 6), (6, 6)],
            Some((1.5, 2.5)),
            None,
        );
        assert_eq!(job.net_id, 7);
        assert_eq!((job.source.x, job.source.y, job.source.angle), (1, 2, 0));
        assert_eq!((job.target.x, job.target.y, job.target.angle), (3, 4, 4));
        assert_eq!(job.opened_cells, vec![(1, 2), (2, 2)]);
        assert_eq!(job.clearance_exempt_cells, vec![(5, 5)]);
        assert_eq!(job.source_port_um, Some((1.5, 2.5)));
        assert_eq!(job.target_port_um, None);
    }

    #[test]
    fn native_route_job_new_packs_each_cell_list_into_its_key_set() {
        let job = NativeRouteJob::new(
            7,
            State::new(1, 2, 0),
            State::new(3, 4, 4),
            vec![(1, 2), (2, 2)],
            vec![(5, 5)],
            // The static-cleanup cells are kept only as keys, and the
            // duplicate collapses there.
            vec![(6, 6), (6, 6)],
            None,
            None,
        );
        assert_eq!(job.opened_cell_keys.len(), 2);
        assert!(job.opened_cell_keys.contains(&pack_xy(1, 2)));
        assert!(job.opened_cell_keys.contains(&pack_xy(2, 2)));
        assert_eq!(job.clearance_exempt_cell_keys.len(), 1);
        assert!(job.clearance_exempt_cell_keys.contains(&pack_xy(5, 5)));
        assert_eq!(job.static_cleanup_cell_keys.len(), 1);
        assert!(job.static_cleanup_cell_keys.contains(&pack_xy(6, 6)));
    }

    #[test]
    fn native_batch_timings_default_is_all_zeros() {
        let timings = NativeBatchTimings::default();
        for (name, value) in [
            ("route_job_unpack_us", timings.route_job_unpack_us),
            ("obstacle_map_prepare_us", timings.obstacle_map_prepare_us),
            ("route_search_total_us", timings.route_search_total_us),
            (
                "simple_route_candidate_us",
                timings.simple_route_candidate_us,
            ),
            ("dense_astar_us", timings.dense_astar_us),
            ("commit_cell_build_us", timings.commit_cell_build_us),
            (
                "commit_update_dynamic_map_us",
                timings.commit_update_dynamic_map_us,
            ),
            ("normal_route_wall_us", timings.normal_route_wall_us),
            ("probe_route_wall_us", timings.probe_route_wall_us),
            (
                "repair_failed_net_wall_us",
                timings.repair_failed_net_wall_us,
            ),
            ("reroute_victims_wall_us", timings.reroute_victims_wall_us),
            (
                "normal_route_failed_wall_us",
                timings.normal_route_failed_wall_us,
            ),
            (
                "probe_route_failed_wall_us",
                timings.probe_route_failed_wall_us,
            ),
            (
                "repair_failed_net_failed_wall_us",
                timings.repair_failed_net_failed_wall_us,
            ),
            (
                "reroute_victims_failed_wall_us",
                timings.reroute_victims_failed_wall_us,
            ),
            (
                "repair_probe_victim_selection_us",
                timings.repair_probe_victim_selection_us,
            ),
            ("repair_state_reset_us", timings.repair_state_reset_us),
            ("ripup_us", timings.ripup_us),
            ("history_update_us", timings.history_update_us),
            (
                "route_result_construction_us",
                timings.route_result_construction_us,
            ),
            ("python_return_dict_us", timings.python_return_dict_us),
        ] {
            assert_eq!(value, 0, "{name} must default to zero");
        }
    }

    #[test]
    fn a_fresh_repair_batch_state_starts_empty_with_no_failure_recorded() {
        let batch = fresh_repair_batch_state();
        assert!(batch.final_routes.is_empty());
        assert!(batch.attempts.is_empty());
        assert!(batch.repair_trace.is_empty());
        assert_eq!(batch.repair_count, 0);
        assert_eq!(batch.failed_net_id, None);
        assert_eq!(batch.failed_error, None);
        assert_eq!(batch.timings.route_search_total_us, 0);
    }
}

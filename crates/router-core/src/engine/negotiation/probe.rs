use rustc_hash::{FxHashMap, FxHashSet};

use crate::search::state::RouteResult;

use crate::engine::*;

/// Widens a probe-guided search's priced-at-zero partner set structurally
/// (2026-09-15 15:00 Decision Log entry of
/// `.agent/execplans/2026-09-14-lidar-style-negotiated-ripup-endgame.md`,
/// "Slice result 15:40" paragraph): `probe_partners` alone crosses only
/// some lanes of a fan-out bundle a real route must cross (the probe's
/// free path, routed with every committed net removed, can thread between
/// the rest), so the search keeps sweeping the unpriced remainder. Returns
/// `probe_partners` unioned with every other committed net (present in
/// `committed`) whose job shares `source.x` with any partner in
/// `probe_partners`, excluding `net_id` itself -- sorted and deduplicated.
pub(crate) fn widen_probe_partners_by_source_column(
    probe_partners: &[u64],
    job_by_id: &FxHashMap<u64, NativeRouteJob>,
    source_layer_indices_by_x: &FxHashMap<i32, Vec<usize>>,
    native_jobs: &[NativeRouteJob],
    committed: &FxHashMap<u64, RouteResult>,
    net_id: u64,
) -> Vec<u64> {
    let mut widened: FxHashSet<u64> = probe_partners.iter().copied().collect();
    for &partner_id in probe_partners {
        let Some(partner_job) = job_by_id.get(&partner_id) else {
            continue;
        };
        let Some(column_indices) = source_layer_indices_by_x.get(&partner_job.source.x) else {
            continue;
        };
        for &index in column_indices {
            let Some(column_job) = native_jobs.get(index) else {
                continue;
            };
            let column_net_id = column_job.net_id;
            if column_net_id == net_id {
                continue;
            }
            if committed.contains_key(&column_net_id) {
                widened.insert(column_net_id);
            }
        }
    }
    let mut result: Vec<u64> = widened.into_iter().collect();
    result.sort_unstable();
    result
}

/// Splits a probe's crossing partners into legal and illegal sets, so the
/// negotiated loop's legal-only probe-guided step and its mixed-case
/// post-rip-up guided step (2026-09-15 16:25 Decision Log entry of
/// `.agent/execplans/2026-09-14-lidar-style-negotiated-ripup-endgame.md`,
/// "Slice result 16:25" paragraph, follow-up (2)) agree on what counts as
/// "legal" for the same probe. `illegal` is the deduplicated partner ids of
/// `probe.probe_realized_crossing_violations`, in first-appearance order;
/// `legal` is the deduplicated partner ids of `probe.probe_crossing_events`
/// that are not in `illegal`, also in first-appearance order -- a partner
/// crossed both legally and illegally (two different crossing points) is
/// illegal only, never both.
pub(crate) fn split_probe_partners(probe: &ProbeState) -> (Vec<u64>, Vec<u64>) {
    let mut illegal: Vec<u64> = Vec::new();
    let mut illegal_seen: FxHashSet<u64> = FxHashSet::default();
    for violation in &probe.probe_realized_crossing_violations {
        if illegal_seen.insert(violation.partner_net_id) {
            illegal.push(violation.partner_net_id);
        }
    }
    let mut legal: Vec<u64> = Vec::new();
    let mut legal_seen: FxHashSet<u64> = FxHashSet::default();
    for event in &probe.probe_crossing_events {
        let partner = event.partner_net_id;
        if illegal_seen.contains(&partner) {
            continue;
        }
        if legal_seen.insert(partner) {
            legal.push(partner);
        }
    }
    (legal, illegal)
}

/// The committed nets that may have to give way to a probed net, each
/// with the best (lowest) priority it was named with.
struct CandidateBlockers<'a> {
    net_id: u64,
    final_routes: &'a FxHashMap<u64, RouteResult>,
    priority: FxHashMap<u64, u8>,
}

impl CandidateBlockers<'_> {
    /// Name a blocker; the net itself and nets without a committed route
    /// are none.
    fn add(&mut self, owner: u64, priority: u8) {
        if owner == self.net_id || !self.final_routes.contains_key(&owner) {
            return;
        }
        self.priority
            .entry(owner)
            .and_modify(|existing| *existing = (*existing).min(priority))
            .or_insert(priority);
    }

    /// The blockers by priority, then by their place in the routing order.
    fn in_order(self, order_by_id: &FxHashMap<u64, usize>) -> Vec<u64> {
        let mut candidate_blockers: Vec<u64> = self.priority.keys().copied().collect();
        candidate_blockers.sort_unstable_by_key(|owner| {
            (
                self.priority.get(owner).copied().unwrap_or(u8::MAX),
                order_by_id.get(owner).copied().unwrap_or(usize::MAX),
            )
        });
        candidate_blockers
    }
}

/// What a probe route crosses; all empty when crossings are not repaired.
struct ProbeCrossings {
    /// The committed nets the probe may cross.
    allowed_partners: FxHashSet<u64>,
    events: Vec<CrossingEvent>,
    realized_violations: Vec<InvalidCrossingIntersection>,
    grid_violations: Vec<InvalidCrossingIntersection>,
}

impl Router {
    pub(crate) fn probe_net_for_repair(
        &mut self,
        batch: &mut RepairBatchState,
        job: &NativeRouteJob,
        order_by_id: &FxHashMap<u64, usize>,
        args: &SearchArgs,
    ) -> Result<ProbeState, ()> {
        let SearchRadii {
            block_radius_cells,
            commit_radius_cells,
            ..
        } = args.radii;
        let probe_route = self.probe_route(batch, job, args)?;

        let victim_selection_start = native_batch_timer(args.collect_native_timing);
        let owner_lookup_radius_cells =
            block_radius_cells.max(commit_radius_cells.unwrap_or(block_radius_cells));
        let dynamic_probe_owners =
            self.dynamic_owners_for_native_route(&probe_route, owner_lookup_radius_cells);
        let crossing_repair_enabled = self.crossing_context.is_enabled();
        let crossings = match self.probe_crossings(
            job,
            &probe_route,
            owner_lookup_radius_cells,
            &batch.final_routes,
        ) {
            Ok(crossings) => crossings,
            Err(error) => {
                batch.failed_net_id = Some(job.net_id);
                batch.failed_error = Some(error);
                return Err(());
            }
        };
        let mut blockers = CandidateBlockers {
            net_id: job.net_id,
            final_routes: &batch.final_routes,
            priority: FxHashMap::default(),
        };
        if crossing_repair_enabled {
            self.add_crossing_blockers(job, &crossings, dynamic_probe_owners, &mut blockers);
        } else {
            for owner in dynamic_probe_owners {
                blockers.add(owner, 1);
            }
        }
        let probe_intersecting_partners: Vec<u64> = if crossing_repair_enabled {
            Vec::new()
        } else {
            let partners = self.committed_partners_intersecting_route(
                job.net_id,
                &probe_route,
                job.source_port_um,
                job.target_port_um,
            );
            for partner_id in &partners {
                blockers.add(*partner_id, 0);
            }
            partners
                .into_iter()
                .filter(|partner_id| batch.final_routes.contains_key(partner_id))
                .collect()
        };
        let candidate_blockers = blockers.in_order(order_by_id);
        if args.trace {
            eprintln!(
                "{}native_repair_probe net={} allowed_partners={} crossing_events={} grid_violations={} realized_violations={} realized_reasons={:?} candidate_blockers={:?}",
                trace_t(self.negotiated_batch_start),
                job.net_id,
                crossings.allowed_partners.len(),
                crossings.events.len(),
                crossings.grid_violations.len(),
                crossings.realized_violations.len(),
                crossings
                    .realized_violations
                    .iter()
                    .map(|violation| (violation.partner_net_id, violation.reason))
                    .collect::<Vec<_>>(),
                candidate_blockers,
            );
        }
        // The allowed partners and the grid violations stay here: the
        // first feeds the probe's crossing events and grid violations, the
        // second the candidate blockers (priority 1), and nothing
        // downstream read either (phase 3 slice A, 2026-10).
        let probe = ProbeState {
            probe_route,
            crossing_repair_enabled,
            probe_crossing_events: crossings.events,
            probe_realized_crossing_violations: crossings.realized_violations,
            candidate_blockers,
            probe_intersecting_partners,
        };
        batch.timings.repair_probe_victim_selection_us +=
            native_batch_elapsed_us(victim_selection_start);
        Ok(probe)
    }

    /// Route the net as if no other net were there and record the attempt;
    /// a net without such a route fails the batch.
    fn probe_route(
        &mut self,
        batch: &mut RepairBatchState,
        job: &NativeRouteJob,
        args: &SearchArgs,
    ) -> Result<RouteResult, ()> {
        let probe_start = native_batch_timer(args.collect_native_timing);
        let probe_result = self.route_single_net_ignore_dynamic_native(
            job.source,
            job.target,
            &job.opened_cell_keys,
            args.long_straight_weight_override,
        );
        let probe_elapsed_us = native_batch_elapsed_us(probe_start);
        batch.timings.probe_route_wall_us += probe_elapsed_us;
        let attempt = |route: Option<RouteResult>, error: Option<String>| NativeRouteAttempt {
            bucket_name: "probe_route",
            net_id: job.net_id,
            failed: route.is_none(),
            route,
            error,
            repair_round: None,
            candidate_blockers: Vec::new(),
            ripup_ids: Vec::new(),
        };
        match probe_result {
            Ok(route) => {
                batch
                    .timings
                    .add_route_result_stats_if(args.collect_native_timing, &route);
                batch.attempts.push(attempt(Some(route.clone()), None));
                Ok(route)
            }
            Err(error) => {
                batch.timings.probe_route_failed_wall_us += probe_elapsed_us;
                batch.attempts.push(attempt(None, Some(error.clone())));
                batch.failed_net_id = Some(job.net_id);
                batch.failed_error = Some(error);
                Err(())
            }
        }
    }

    /// The crossings of a probe route with the committed nets around it.
    fn probe_crossings(
        &self,
        job: &NativeRouteJob,
        probe_route: &RouteResult,
        owner_lookup_radius_cells: i32,
        final_routes: &FxHashMap<u64, RouteResult>,
    ) -> Result<ProbeCrossings, String> {
        let crossing_repair_enabled = self.crossing_context.is_enabled();
        let allowed_partners: FxHashSet<u64> = if crossing_repair_enabled {
            self.lidar_probe_partner_lookup_set(
                job.net_id,
                probe_route,
                owner_lookup_radius_cells,
                final_routes,
            )
        } else {
            FxHashSet::default()
        };
        // The probe route's crossings are found on the physical centerline,
        // so a crossing that lands exactly on a cell corner between two
        // 45-degree diagonals is detected.
        let events = if crossing_repair_enabled && !allowed_partners.is_empty() {
            self.realized_crossing_events_for_route(
                job.net_id,
                probe_route,
                &allowed_partners,
                job.source_port_um,
                job.target_port_um,
            )?
        } else {
            Vec::new()
        };
        // Pre-commit probe: `probe_route` has not been committed (it comes
        // from `route_single_net_ignore_dynamic_native`, ignoring dynamic
        // obstacles entirely), so it cannot have registered crossing
        // events yet -- `events` above is this probe's own view of which
        // crossings it would register on a real commit.
        let realized_violations = if crossing_repair_enabled {
            self.crossing_violations_for_route_with_ports(
                job.net_id,
                probe_route,
                job.source_port_um,
                job.target_port_um,
                Some(&job.opened_cell_keys),
                false,
            )?
        } else {
            Vec::new()
        };
        self.dump_crossing_mismatch(
            job.net_id,
            probe_route,
            job.source_port_um,
            job.target_port_um,
            &realized_violations,
        );
        let grid_violations = if crossing_repair_enabled && !allowed_partners.is_empty() {
            self.invalid_crossing_intersections_for_route(
                job.net_id,
                probe_route,
                &allowed_partners,
            )
        } else {
            Vec::new()
        };
        Ok(ProbeCrossings {
            allowed_partners,
            events,
            realized_violations,
            grid_violations,
        })
    }

    /// Name the blockers of a probe when crossings are repaired: the
    /// dynamic owners under the route that it does not cross legally and
    /// the partners of an illegal crossing first (priority 0), the
    /// partners whose crossings cannot be reserved after them.
    fn add_crossing_blockers(
        &self,
        job: &NativeRouteJob,
        crossings: &ProbeCrossings,
        dynamic_probe_owners: Vec<u64>,
        blockers: &mut CandidateBlockers<'_>,
    ) {
        let legal_crossed_partners = Self::crossing_partner_ids_from_events(&crossings.events);
        for owner in dynamic_probe_owners {
            if !legal_crossed_partners.contains(&owner) {
                blockers.add(owner, 0);
            }
        }
        for invalid in &crossings.grid_violations {
            blockers.add(invalid.partner_net_id, 1);
        }
        for invalid in &crossings.realized_violations {
            blockers.add(invalid.partner_net_id, 0);
        }
        for partner_id in Self::crossing_partners_with_overlapping_reservations(&crossings.events) {
            blockers.add(partner_id, 1);
        }
        let reservation_blockers = self.crossing_reservation_blockers(
            job.net_id,
            &crossings.events,
            Some(&job.opened_cell_keys),
        );
        for owner in reservation_blockers.dynamic_blockers {
            blockers.add(owner, 0);
        }
        if reservation_blockers.has_static_blocker {
            for event in &crossings.events {
                blockers.add(event.partner_net_id, 1);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::test_support::*;
    use crate::search::state::State;

    /// Structural widening (2026-09-15 15:00 Decision Log entry, "Slice
    /// result 15:40" paragraph): probe partners `{5}` where jobs 5, 6 and 7
    /// share `source.x` 100 and job 8 has `source.x` 200. All of 5, 6 and 8
    /// are committed; 7 is not. The widened set must be `{5, 6}`: 7 is
    /// dropped for not being committed and 8 for being in a different
    /// source column, leaving the probe's own partner (5) plus the one
    /// other committed same-column net (6).
    #[test]
    fn widen_probe_partners_by_source_column_adds_same_source_column_committed_nets() {
        let native_jobs = vec![
            NativeRouteJob::new(
                5,
                State::new(100, 0, 0),
                State::new(100, 10, 0),
                Vec::new(),
                Vec::new(),
                Vec::new(),
                None,
                None,
            ),
            NativeRouteJob::new(
                6,
                State::new(100, 1, 0),
                State::new(100, 11, 0),
                Vec::new(),
                Vec::new(),
                Vec::new(),
                None,
                None,
            ),
            NativeRouteJob::new(
                7,
                State::new(100, 2, 0),
                State::new(100, 12, 0),
                Vec::new(),
                Vec::new(),
                Vec::new(),
                None,
                None,
            ),
            NativeRouteJob::new(
                8,
                State::new(200, 0, 0),
                State::new(200, 10, 0),
                Vec::new(),
                Vec::new(),
                Vec::new(),
                None,
                None,
            ),
        ];
        let job_by_id: FxHashMap<u64, NativeRouteJob> = native_jobs
            .iter()
            .cloned()
            .map(|job| (job.net_id, job))
            .collect();
        let mut source_layer_indices_by_x: FxHashMap<i32, Vec<usize>> = FxHashMap::default();
        for (index, job) in native_jobs.iter().enumerate() {
            source_layer_indices_by_x
                .entry(job.source.x)
                .or_default()
                .push(index);
        }
        let mut committed: FxHashMap<u64, RouteResult> = FxHashMap::default();
        committed.insert(5, empty_test_route());
        committed.insert(6, empty_test_route());
        committed.insert(8, empty_test_route());
        // Net 7 is intentionally left uncommitted.

        let widened = widen_probe_partners_by_source_column(
            &[5],
            &job_by_id,
            &source_layer_indices_by_x,
            &native_jobs,
            &committed,
            4,
        );
        assert_eq!(widened, vec![5, 6]);
    }

    /// An empty probe partner set widens to an empty set (nothing to widen
    /// from).
    #[test]
    fn widen_probe_partners_by_source_column_with_empty_probe_set_returns_empty() {
        let native_jobs = vec![NativeRouteJob::new(
            5,
            State::new(100, 0, 0),
            State::new(100, 10, 0),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            None,
            None,
        )];
        let job_by_id: FxHashMap<u64, NativeRouteJob> = native_jobs
            .iter()
            .cloned()
            .map(|job| (job.net_id, job))
            .collect();
        let mut source_layer_indices_by_x: FxHashMap<i32, Vec<usize>> = FxHashMap::default();
        for (index, job) in native_jobs.iter().enumerate() {
            source_layer_indices_by_x
                .entry(job.source.x)
                .or_default()
                .push(index);
        }
        let mut committed: FxHashMap<u64, RouteResult> = FxHashMap::default();
        committed.insert(5, empty_test_route());

        let widened = widen_probe_partners_by_source_column(
            &[],
            &job_by_id,
            &source_layer_indices_by_x,
            &native_jobs,
            &committed,
            4,
        );
        assert!(widened.is_empty());
    }

    /// 2026-09-15 16:25 Decision Log entry of
    /// `.agent/execplans/2026-09-14-lidar-style-negotiated-ripup-endgame.md`,
    /// follow-up (2): a probe with crossing events against {5, 6, 7} and a
    /// realized violation against 7 must split into legal {5, 6} and
    /// illegal {7} -- the negotiated loop's legal-only probe-guided step
    /// and its mixed-case post-rip-up guided step both build their
    /// guidance set from this split, so they must agree on it.
    #[test]
    fn split_probe_partners_separates_legal_from_illegal_partners() {
        let events: Vec<CrossingEvent> = [5u64, 6, 7]
            .into_iter()
            .map(|partner_net_id| CrossingEvent {
                net_id: 4,
                partner_net_id,
                point: (0.0, 0.0),
                route_segment: ((0, 0), (1, 1)),
                partner_segment: ((0, 0), (1, 1)),
                route_angle: 0,
                partner_angle: 1,
                reservation_keys: FxHashSet::default(),
            })
            .collect();
        let probe = ProbeState {
            probe_route: empty_test_route(),
            crossing_repair_enabled: true,
            probe_crossing_events: events,
            probe_realized_crossing_violations: vec![InvalidCrossingIntersection {
                net_id: 4,
                partner_net_id: 7,
                point: (0.0, 0.0),
                reason: "not_perpendicular",
            }],
            candidate_blockers: Vec::new(),
            probe_intersecting_partners: Vec::new(),
        };

        let (legal, illegal) = split_probe_partners(&probe);
        assert_eq!(
            legal,
            vec![5, 6],
            "legal must be events not among the violations"
        );
        assert_eq!(
            illegal,
            vec![7],
            "illegal must be exactly the violation partners"
        );
    }
}

use std::time::Instant;

use rustc_hash::FxHashSet;

#[cfg(test)]
use crate::config::RouterConfig;
use crate::crossings::{CrossingConfig, CrossingGuidance};
use crate::geometry_realization::GeometryGridSpec;
use crate::obstacle_map::{pack_xy, unpack_xy, CellKey};
use crate::search::astar::config::AStarConfig;
use crate::search::astar::crossing_rules::{CrossingSearchConfig, CrossingSearchPartner};
use crate::search::astar::simple_route::{
    try_simple_route_with_config, try_simple_route_with_dynamic_expansion_config,
};
use crate::search::state::{RouteResult, RouteSearchStats, State};
use crate::search::{CrossingSearch, DynamicExpansion, SearchEnvironment, SearchRequest};

#[cfg(test)]
use crate::config::SearchOverrides;
use crate::engine::*;
#[cfg(test)]
use crate::static_obstacle_builder::StaticGridSpec;

/// The order in which one route-and-commit call tries the plain search
/// and the collision-crossing search. This is the one behavioral
/// difference between the `Plain` and `Repair` kinds of a `SearchCall`.
/// Both orders are intentional (confirmed by the owner) and must stay
/// different. See `Router::upfront_collision_crossing_partner_ids`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CollisionCrossingTryOrder {
    /// Try the plain, non-crossing A* attempt first; a discover
    /// collision-crossing search (the full, unwindowed partner set) is
    /// only attempted afterward, if that plain attempt fails. Used by
    /// fresh/native routing, where crossings are the exception, not the
    /// default outcome, so the cheaper non-crossing case should be tried
    /// first.
    PlainFirst,
    /// Consult collision-crossing partners immediately, before any plain
    /// fallback. Used by repair, where the very fact that repair is
    /// running already means normal routing already failed once for this
    /// net, making congestion (and therefore a needed crossing) more
    /// likely from the start.
    CrossingFirst,
}

/// What the two validation levels say about a collision-crossing route.
struct CollisionCrossingValidation {
    /// The route has events, no unresolved grid crossing, and its events
    /// meet the partner constraints.
    satisfies: bool,
    route_has_no_unresolved_grid_crossings: bool,
    realized_violations: Vec<InvalidCrossingIntersection>,
}

/// The times `search_and_commit` adds to the statistics of the route it
/// returns; all zero unless detailed timing is collected.
struct StageTimings {
    collect: bool,
    obstacle_map_prepare_us: u128,
    simple_route_us: u128,
    commit_prepare_us: u128,
    commit_us: u128,
}

impl StageTimings {
    fn new(collect: bool) -> Self {
        Self {
            collect,
            obstacle_map_prepare_us: 0,
            simple_route_us: 0,
            commit_prepare_us: 0,
            commit_us: 0,
        }
    }

    fn start(&self) -> Option<Instant> {
        native_batch_timer(self.collect)
    }

    fn add_all_to(&self, stats: &mut RouteSearchStats) {
        if self.collect {
            stats.obstacle_map_prepare_time_us += self.obstacle_map_prepare_us;
            stats.simple_route_time_us += self.simple_route_us;
            stats.commit_prepare_time_us += self.commit_prepare_us;
            stats.commit_time_us += self.commit_us;
        }
    }
}

/// What the stages of one `search_and_commit` read.
struct SearchSetup<'a> {
    call: &'a SearchCall<'a>,
    /// The call's search configuration, terminal straights required.
    cfg: AStarConfig,
    source_state: State,
    target_state: State,
    /// The opened cells without those another net's route lies on, when
    /// that differs from the job's opened cells.
    opened_search_owned: Option<FxHashSet<CellKey>>,
    /// The job's opened cells, as the validations and the commit read them.
    validation_opened_cell_keys: FxHashSet<CellKey>,
    /// The job's clearance-exempt cells at a positive block radius.
    dynamic_clearance_exempt_keys: Option<&'a FxHashSet<CellKey>>,
}

impl SearchSetup<'_> {
    /// The opened cells the searches read.
    fn opened_search(&self) -> &FxHashSet<CellKey> {
        self.opened_search_owned
            .as_ref()
            .unwrap_or(&self.call.job.opened_cell_keys)
    }
}

/// How the simple probe of a call ended.
enum ProbeOutcome {
    /// The probe's route is committed.
    Committed(Box<RouteResult>),
    /// No route, or one the map rejected. `halo_only_conflict`: the
    /// rejected route lay on other nets' clearance halos only, on no core.
    Open { halo_only_conflict: bool },
    /// The probe's route was committed and taken back, with the reason:
    /// its centre line could not be recorded or its crossings were not
    /// valid. The call goes on to the searches; when they fail too, the
    /// reason is added to their error.
    Refused(String),
}

impl Router {
    /// The cached baseline `AStarConfig` with one call's overrides applied.
    /// `None` keeps the baseline for the three `Option` overrides; the
    /// fail-fast `total_expansion_budget` and the long-straight weight are
    /// the call's own (`SearchCall::budget`,
    /// `SearchCall::long_straight_weight_override`), `None` outside the
    /// negotiated loop.
    pub fn astar_config(
        &self,
        ignore_dynamic_obstacles: Option<bool>,
        enable_simple_routes: Option<bool>,
        history_weight: Option<f64>,
        total_expansion_budget: Option<u64>,
        long_straight_weight_override: Option<f64>,
    ) -> Result<AStarConfig, String> {
        let mut cfg = self
            .astar_cfg_cached
            .as_ref()
            .map_err(|err| err.clone())?
            .clone();
        if let Some(ignore_dynamic_obstacles) = ignore_dynamic_obstacles {
            cfg.ignore_dynamic_obstacles = ignore_dynamic_obstacles;
        }
        if let Some(enable_simple_routes) = enable_simple_routes {
            cfg.enable_simple_routes = enable_simple_routes;
        }
        if let Some(history_weight) = history_weight {
            cfg.history_weight = history_weight;
        }
        if let Some(budget) = total_expansion_budget {
            cfg.total_expansion_budget = Some(budget);
        }
        if let Some(weight) = long_straight_weight_override {
            cfg.long_straight_congestion_weight = weight;
        }
        Ok(cfg)
    }

    /// Builds the per-search crossing config. The guided router (crossing-guided
    /// search) enters here and only here: when guidance is set, every partner
    /// that forms a planned pair with `net_id` gets the planned crossing
    /// price as its `crossing_loss_override`; without guidance (discover)
    /// no partner carries an override and pricing is the baseline's.
    pub(crate) fn crossing_search_config(
        &self,
        net_id: u64,
        mut partners: Vec<CrossingSearchPartner>,
        crossing_cfg: &CrossingConfig,
        target: State,
        target_port_um: Option<(f64, f64)>,
        crossing_loss_override: Option<f64>,
    ) -> CrossingSearchConfig {
        if let Some(guidance) = self.crossing_context.guidance() {
            for partner in &mut partners {
                if guidance.is_planned_pair(net_id, partner.net_id) {
                    partner.crossing_loss_override = Some(guidance.planned_crossing_loss);
                    partner.single_discounted_crossing =
                        guidance.single_discounted_crossing_per_pair;
                }
            }
        }
        CrossingSearchConfig {
            diagnostics: self.router_config.diagnostics.clone(),
            net_id,
            partners,
            crossing_half_size_cells: crossing_cfg.crossing_half_size_cells,
            bend_runout_cells: self.primitive_cfg.bend_radius_cells,
            crossing_loss: crossing_loss_override.unwrap_or(crossing_cfg.crossing_loss),
            terminal_bump_guard: self.terminal_bump_guard_for_target(target, target_port_um),
        }
    }

    /// The temporary guidance for one probe-guided search
    /// (`route_many_with_negotiated_repair_and_commit`'s probe-guided step):
    /// the union of the existing guidance's planned pairs, if any (the
    /// topology plan, under guided mode; empty under
    /// discover), with `(net_id, p)` for every `p` in
    /// `probe_partner_ids` (the probe's own free-path crossing partners).
    /// `CrossingGuidance` carries a single loss for every pair it holds, so
    /// this temporary guidance also re-prices the plan's own pairs at
    /// `min(existing_loss, NEGOTIATED_PROBE_GUIDANCE_LOSS)` for the
    /// duration of this one search -- a no-op under the guided router's
    /// default (the plan's pairs are already priced at 0).
    pub(crate) fn temporary_probe_guided_guidance(
        &self,
        net_id: u64,
        probe_partner_ids: &[u64],
    ) -> CrossingGuidance {
        let existing = self.crossing_context.guidance();
        let mut pairs: Vec<(u64, u64)> = existing.map(CrossingGuidance::pairs).unwrap_or_default();
        pairs.extend(
            probe_partner_ids
                .iter()
                .map(|&partner_id| (net_id, partner_id)),
        );
        let loss = existing
            .map(|guidance| {
                guidance
                    .planned_crossing_loss
                    .min(NEGOTIATED_PROBE_GUIDANCE_LOSS)
            })
            .unwrap_or(NEGOTIATED_PROBE_GUIDANCE_LOSS);
        let single_discounted = existing
            .map(|guidance| guidance.single_discounted_crossing_per_pair)
            .unwrap_or(true);
        CrossingGuidance::new(&pairs, loss)
            .with_single_discounted_crossing_per_pair(single_discounted)
    }

    /// Runs `f` with `temporary_probe_guided_guidance(net_id,
    /// probe_partner_ids)` installed as `crossing_context`'s guidance,
    /// restoring whatever guidance existed before (or clearing it, if none
    /// did) once `f` returns -- on every path, since `f` returns a plain
    /// value rather than propagating `?`, so there is no early return for
    /// the restore to miss.
    pub(crate) fn with_probe_guided_guidance<T>(
        &mut self,
        net_id: u64,
        probe_partner_ids: &[u64],
        f: impl FnOnce(&mut Self) -> T,
    ) -> T {
        let saved = self.crossing_context.guidance().cloned();
        let temporary = self.temporary_probe_guided_guidance(net_id, probe_partner_ids);
        self.crossing_context.set_guidance(temporary);
        let result = f(self);
        match saved {
            Some(guidance) => self.crossing_context.set_guidance(guidance),
            None => self.crossing_context.clear_guidance(),
        }
        result
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "predates the coding standard; the arguments are not yet grouped into a struct"
    )]
    /// The discover collision-crossing search: one A* with the committed
    /// partners' centerlines as crossing partners, validated at both
    /// levels before it is handed back. A shared low-level search
    /// primitive, not an independent repair strategy in its own right;
    /// `crossing_loss_override` is `None` at every production call site.
    pub(crate) fn try_route_with_collision_crossings(
        &self,
        net_id: u64,
        source: State,
        target: State,
        opened_ref: &FxHashSet<CellKey>,
        search_cfg: &AStarConfig,
        block_radius_cells: i32,
        dynamic_clearance_exempt_keys: Option<&FxHashSet<CellKey>>,
        partner_ids: &FxHashSet<u64>,
        source_port_um: Option<(f64, f64)>,
        target_port_um: Option<(f64, f64)>,
        opened_cell_keys: &FxHashSet<CellKey>,
        crossing_loss_override: Option<f64>,
        accept_clean_zero_event: bool,
    ) -> Result<Option<(RouteResult, Vec<CrossingEvent>)>, String> {
        if !self.crossing_context.is_enabled() || partner_ids.is_empty() {
            return Ok(None);
        }
        let crossing_partners = self.collision_crossing_partners(net_id, partner_ids);
        if crossing_partners.is_empty() {
            return Ok(None);
        }
        let crossing_search = self.crossing_search_config(
            net_id,
            crossing_partners,
            self.crossing_context.config(),
            target,
            target_port_um,
            crossing_loss_override,
        );
        let search_partner_ids: FxHashSet<u64> = crossing_search
            .partners
            .iter()
            .map(|partner| partner.net_id)
            .collect();
        let mut crossing_search_cfg = search_cfg.clone();
        crossing_search_cfg.enable_simple_routes = false;
        crossing_search_cfg.routing_window_fallback_full_grid = false;
        let trace_crossing = self.traces_crossing(net_id);
        if trace_crossing {
            self.trace_collision_crossing_start(
                net_id,
                partner_ids,
                &crossing_search,
                block_radius_cells,
            );
        }
        let env = SearchEnvironment {
            obstacle_map: &self.obstacle_map,
            primitives: &self.primitives,
        };
        let request = SearchRequest {
            source,
            target,
            port_open_cells: Some(opened_ref),
            dynamic_expansion: Some(DynamicExpansion {
                radius_cells: block_radius_cells.max(0),
                clearance_exempt_cells: dynamic_clearance_exempt_keys,
            }),
            crossing: Some(CrossingSearch {
                config: &crossing_search,
                reservation_open_cells: opened_cell_keys,
            }),
            config: &crossing_search_cfg,
        };
        let outcome = self.search_engine.search(&env, &request);
        self.note_kernel_search(&outcome.stats);
        let Some(result) = outcome.route else {
            return Ok(None);
        };
        if trace_crossing {
            eprintln!(
                "collision-crossing result net={} expanded={} generated={} accepted={} candidates={} cost={} waypoints={:?}",
                net_id,
                result.stats.expanded_states,
                result.stats.generated_neighbors,
                result.stats.crossing_accepted,
                result.stats.crossing_candidate_checks,
                result.total_cost,
                result.compressed_waypoints,
            );
        }
        let crossing_events = self.realized_crossing_events_for_route(
            net_id,
            &result,
            partner_ids,
            source_port_um,
            target_port_um,
        )?;
        if trace_crossing {
            eprintln!(
                "collision-crossing events net={} events={:?}",
                net_id,
                crossing_events
                    .iter()
                    .map(|event| (
                        event.partner_net_id,
                        event.point,
                        event.route_angle,
                        event.partner_angle
                    ))
                    .collect::<Vec<_>>(),
            );
        }
        let CollisionCrossingValidation {
            satisfies,
            route_has_no_unresolved_grid_crossings,
            realized_violations,
        } = self.validate_collision_crossing_route(
            net_id,
            &result,
            &search_partner_ids,
            &crossing_events,
            (source_port_um, target_port_um),
            Some(opened_cell_keys),
            trace_crossing,
        )?;
        if satisfies && realized_violations.is_empty() {
            return Ok(Some((result, crossing_events)));
        }
        // Owner decision 2026-09-02: on the MAIN routing path (not the
        // partner-set/victim strategies, whose purpose is to engage specific
        // partners), a zero-event result that is clean at BOTH validation
        // levels is simply a valid ordinary route -- the search discovered
        // that no crossing is needed. Discarding it (the strict zero-event
        // rule) short-circuited plain A* and sent dense-ramp fan-in nets
        // (multiportmmi_32x32 o24 class, the clean detour found and thrown
        // away six times per cascade) into an unwinnable repair loop. The
        // strict rule stays the default; callers opt in explicitly.
        if accept_clean_zero_event
            && crossing_events.is_empty()
            && route_has_no_unresolved_grid_crossings
            && realized_violations.is_empty()
        {
            return Ok(Some((result, crossing_events)));
        }
        if !crossing_events.is_empty() && satisfies && !realized_violations.is_empty() {
            return Err(Self::format_realized_crossing_violation_error(
                net_id,
                &realized_violations,
            ));
        }
        Ok(None)
    }

    /// Validate a route of the collision-crossing search at both levels:
    /// its events against the partner constraints and the grid, its
    /// realized centerline against the crossing rule.
    #[expect(
        clippy::too_many_arguments,
        clippy::type_complexity,
        reason = "predates the coding standard; the arguments are not yet grouped into a struct and the tuple type is not yet named"
    )]
    fn validate_collision_crossing_route(
        &self,
        net_id: u64,
        result: &RouteResult,
        search_partner_ids: &FxHashSet<u64>,
        crossing_events: &[CrossingEvent],
        (source_port_um, target_port_um): (Option<(f64, f64)>, Option<(f64, f64)>),
        opened_cell_keys: Option<&FxHashSet<CellKey>>,
        trace_crossing: bool,
    ) -> Result<CollisionCrossingValidation, String> {
        let crossed_partner_ids = Self::crossing_partner_ids_from_events(crossing_events);
        let route_has_no_unresolved_grid_crossings = self
            .invalid_crossing_intersections_for_route(net_id, result, search_partner_ids)
            .is_empty();
        // This function's whole purpose is to find a route that achieves a
        // crossing with at least one of `partner_ids` -- a route with zero
        // crossing events never engaged with any partner at all, so it must
        // never be accepted here, regardless of what the required partners
        // evaluate to. Without this, the required partners are derived from
        // `crossing_events` itself (`crossed_partner_ids`), so zero events
        // yields an empty
        // required set, which `crossing_events_satisfy_partner_constraints`'s
        // own `partner_ids.is_empty() => true` case (itself correct: "no
        // partners required" means "trivially compliant") then vacuously
        // satisfies -- exactly the bug
        // traced to commit 9e0a927 and pinned by the regression test
        // `collision_crossing_route_without_event_is_not_accepted`.
        let satisfies = !crossing_events.is_empty()
            && route_has_no_unresolved_grid_crossings
            && self.crossing_events_satisfy_partner_constraints(
                net_id,
                &crossed_partner_ids,
                crossing_events,
                opened_cell_keys,
            );
        // Pre-commit search primitive: `result` has not been committed, so
        // it cannot have registered crossing events yet.
        let realized_violations = self.crossing_violations_for_route_with_ports(
            net_id,
            result,
            source_port_um,
            target_port_um,
            opened_cell_keys,
            false,
        )?;
        self.dump_crossing_mismatch(
            net_id,
            result,
            source_port_um,
            target_port_um,
            &realized_violations,
        );
        if trace_crossing {
            self.trace_collision_crossing_validation(
                net_id,
                result,
                search_partner_ids,
                crossing_events,
                opened_cell_keys,
                (satisfies, route_has_no_unresolved_grid_crossings),
                &realized_violations,
            );
        }
        Ok(CollisionCrossingValidation {
            satisfies,
            route_has_no_unresolved_grid_crossings,
            realized_violations,
        })
    }

    /// Whether the crossing searches of this net are traced: the net the
    /// diagnostics name, or every net when they name none.
    fn traces_crossing(&self, net_id: u64) -> bool {
        self.router_config
            .diagnostics
            .trace_crossing_net
            .map_or_else(
                || self.router_config.diagnostics.trace_crossing,
                |trace_net_id| trace_net_id == net_id,
            )
    }

    /// The committed centerlines of `partner_ids` as partners of a
    /// collision-crossing search of `net_id`.
    fn collision_crossing_partners(
        &self,
        net_id: u64,
        partner_ids: &FxHashSet<u64>,
    ) -> Vec<CrossingSearchPartner> {
        partner_ids
            .iter()
            .filter_map(|partner_id| {
                self.committed_centerlines
                    .get(partner_id)
                    .map(|partner| CrossingSearchPartner {
                        net_id: *partner_id,
                        waypoints: partner.grid_waypoints.clone(),
                        target_terminal_bump_guard: self
                            .committed_target_terminal_bump_guards
                            .get(partner_id)
                            .copied(),
                        crossing_loss_override: None,
                        single_discounted_crossing: false,
                        registered_crossing_centres: self
                            .registered_crossing_centres_on_partner(net_id, *partner_id),
                    })
            })
            .collect()
    }

    /// Trace line of a collision-crossing search before it runs, and the
    /// comparison of each partner's committed centerlines.
    fn trace_collision_crossing_start(
        &self,
        net_id: u64,
        partner_ids: &FxHashSet<u64>,
        crossing_search: &CrossingSearchConfig,
        block_radius_cells: i32,
    ) {
        let mut lookup_ids: Vec<u64> = partner_ids.iter().copied().collect();
        lookup_ids.sort_unstable();
        let mut center_route_ids: Vec<u64> = self.committed_centerlines.keys().copied().collect();
        center_route_ids.sort_unstable();
        eprintln!(
            "collision-crossing start net={} partners={:?} block_radius={} half_size={} lookup_partner_ids={:?} committed_centerlines={:?} net_route_entries={}",
            net_id,
            crossing_search
                .partners
                .iter()
                .map(|partner| partner.net_id)
                .collect::<Vec<_>>(),
            block_radius_cells,
            crossing_search.crossing_half_size_cells,
            lookup_ids,
            center_route_ids,
            self.obstacle_map.net_route_entries().count(),
        );
        for partner in &crossing_search.partners {
            self.trace_committed_partner_centerline_compare(net_id, partner.net_id);
        }
    }

    /// Trace lines of the validation of a collision-crossing route: the
    /// verdict with its parts, then the sub-conditions of
    /// `crossing_events_satisfy_partner_constraints`, so a post-search
    /// reject names its rule (harness step 5).
    #[expect(
        clippy::too_many_arguments,
        reason = "predates the coding standard; the arguments are not yet grouped into a struct"
    )]
    fn trace_collision_crossing_validation(
        &self,
        net_id: u64,
        result: &RouteResult,
        search_partner_ids: &FxHashSet<u64>,
        crossing_events: &[CrossingEvent],
        opened_cell_keys: Option<&FxHashSet<CellKey>>,
        (satisfies, route_has_no_unresolved_grid_crossings): (bool, bool),
        realized_violations: &[InvalidCrossingIntersection],
    ) {
        let crossed_partner_ids = Self::crossing_partner_ids_from_events(crossing_events);
        let unresolved =
            self.invalid_crossing_intersections_for_route(net_id, result, search_partner_ids);
        eprintln!(
            "collision-crossing validation net={} crossed={:?} satisfies={} no_unresolved_grid_crossings={} partner_constraints={} unresolved={:?} realized_violations={:?}",
            net_id,
            crossed_partner_ids,
            satisfies,
            route_has_no_unresolved_grid_crossings,
            self.crossing_events_satisfy_partner_constraints(
                net_id,
                &crossed_partner_ids,
                crossing_events,
                opened_cell_keys,
            ),
            unresolved
                .iter()
                .map(|v| (v.partner_net_id, v.point, v.reason))
                .collect::<Vec<_>>(),
            realized_violations
                .iter()
                .map(|violation| (violation.partner_net_id, violation.point, violation.reason))
                .collect::<Vec<_>>(),
        );
        let blockers =
            self.crossing_reservation_blockers(net_id, crossing_events, opened_cell_keys);
        let overlapping = Self::crossing_partners_with_overlapping_reservations(crossing_events);
        let mut static_blocker_cells: Vec<(i32, i32)> = Vec::new();
        let mut dynamic_blocker_cells: Vec<((i32, i32), u64)> = Vec::new();
        for event in crossing_events {
            for key in &event.reservation_keys {
                let (x, y) = unpack_xy(*key);
                let is_opened = opened_cell_keys.is_some_and(|opened| opened.contains(key));
                if self.obstacle_map.in_bounds(x, y)
                    && self.obstacle_map.is_static_blocked(x, y)
                    && !is_opened
                {
                    static_blocker_cells.push((x, y));
                }
                for owner in self.obstacle_map.dynamic_owners_for_cells(&[(x, y)]) {
                    if owner != net_id && owner != event.partner_net_id {
                        dynamic_blocker_cells.push(((x, y), owner));
                    }
                }
            }
        }
        static_blocker_cells.sort_unstable();
        static_blocker_cells.dedup();
        dynamic_blocker_cells.sort_unstable();
        dynamic_blocker_cells.dedup();
        eprintln!(
            "collision-crossing partner-constraints net={} events={} disjoint_reservations={} overlapping_partners={:?} static_blocker={} static_cells={:?} dynamic_blockers={:?} dynamic_cells={:?} events_by_partner={:?}",
            net_id,
            crossing_events.len(),
            Self::crossing_events_have_disjoint_reservations(crossing_events),
            overlapping,
            blockers.has_static_blocker,
            static_blocker_cells,
            blockers.dynamic_blockers,
            dynamic_blocker_cells,
            crossing_events
                .iter()
                .map(|event| (event.partner_net_id, event.point))
                .collect::<Vec<_>>(),
        );
    }

    /// Routes one net and commits the route, as `call` describes it: the
    /// one body behind every plain search of the negotiated loop, the braid
    /// passes, the Python `route_single_net_and_commit` method, and -- as a
    /// `SearchKind::Repair` call -- the braid's victim fallback and the
    /// keepout retry below. Installs the call's probe-guided guidance, if
    /// any, around the whole search.
    pub fn route_and_commit(&mut self, call: &SearchCall<'_>) -> Result<RouteResult, String> {
        match call.guidance {
            Some(partner_ids) if !partner_ids.is_empty() => {
                self.with_probe_guided_guidance(call.job.net_id, partner_ids, |router| {
                    router.search_and_commit(call)
                })
            }
            _ => self.search_and_commit(call),
        }
    }

    /// `route_and_commit` without the guidance scope. The sequence: the
    /// upfront collision-crossing attempt (`call.try_order`), the simple
    /// probe (`call.simple_probe`), the deferred discover crossing search
    /// (`PlainFirst` only), the ordinary A*, the commit, and the post-commit
    /// bookkeeping. Where a repair call takes a different turn, the branch
    /// says so (`SearchKind`'s doc comment lists them all).
    fn search_and_commit(&mut self, call: &SearchCall<'_>) -> Result<RouteResult, String> {
        let mut timings = StageTimings::new(self.astar_cfg.collect_detailed_timing);
        let setup = self.search_setup(call, &mut timings)?;
        let net_id = call.job.net_id;
        // `call.crossing_free`: the guided router's crossing-free search for a
        // net without any planned crossing -- the deferred discover
        // crossing search below is skipped, so a failed simple probe falls
        // through to the ordinary (crossing-free) search. A repair call
        // always carries `false` here.
        let discover_crossing = self.crossing_context.is_enabled() && !call.crossing_free;
        // PlainFirst (fresh/native routing): try the plain, non-crossing
        // attempt first (see the simple-route block below); a discover
        // collision-crossing search only happens later, deferred, if that
        // plain attempt fails (the second, separate
        // `discover_full_map_partner_set` call further down), which is
        // why this upfront call returns empty in discover mode.
        // CrossingFirst (repair): consult collision-crossing partners
        // immediately -- repair only runs after this net already failed to
        // route normally, so trying the collision-crossing path first is a
        // reasonable prior specifically in this context. See
        // `CollisionCrossingTryOrder`'s own doc comment.
        let collision_partner_ids =
            self.upfront_collision_crossing_partner_ids(net_id, call.try_order);
        // Deliberately no early error here: a failed local collision-crossing
        // attempt means only that this specific crossing placement is
        // unavailable, not that the net is unroutable -- normal A* can still
        // route around the blocker, and only a true dynamic blockage should
        // enter rip-up/repair.
        let mut deferred_crossing_attempt = if !collision_partner_ids.is_empty() {
            self.collision_crossing_attempt(&setup, &collision_partner_ids)?
        } else {
            None
        };
        // Set when the simple probe found a route whose commit was rejected
        // only by other nets' clearance halos, never by another net's core
        // (see the probe commit below). Such a conflict is a spacing problem,
        // not a collision that a crossing could resolve, so discover mode must
        // not stop at its collision-crossing search: the ordinary plain A*
        // further down, which honors this net's clearance exemptions, gets
        // its turn -- and the unwindowed discover collision-crossing search
        // is skipped, since there is nothing to cross. With clearance 0 the
        // halo *is* the core, so this can never be set there and the
        // crossing benchmarks are unaffected.
        let mut probe_halo_only_conflict = false;
        let mut simple_refusal: Option<String> = None;
        if call.simple_probe {
            match self.commit_simple_probe(&setup, &mut timings)? {
                ProbeOutcome::Committed(result) => return Ok(*result),
                ProbeOutcome::Open { halo_only_conflict } => {
                    probe_halo_only_conflict = halo_only_conflict;
                }
                ProbeOutcome::Refused(reason) => simple_refusal = Some(reason),
            }
        }
        // The error of a call whose simple route was refused names that
        // refusal too: it is the root cause the diagnostics read.
        let with_refusal = |error: String| match &simple_refusal {
            Some(reason) => format!("{error}; the simple route was refused before: {reason}"),
            None => error,
        };
        let mut discover_crossing_attempted = false;
        // The deferred half of PlainFirst (see `upfront_collision_crossing_partner_ids`
        // above and `CollisionCrossingTryOrder`'s own doc comment): the plain
        // attempt above has now failed, so it is time to pay for the full,
        // unwindowed discover collision-crossing search. A CrossingFirst
        // (repair) call already ran that search upfront and has no deferred
        // stage.
        if call.try_order == CollisionCrossingTryOrder::PlainFirst
            && discover_crossing
            && deferred_crossing_attempt.is_none()
            && !probe_halo_only_conflict
        {
            let owner_lookup_partner_ids = self.discover_full_map_partner_set(net_id);
            if !owner_lookup_partner_ids.is_empty() {
                discover_crossing_attempted = true;
                deferred_crossing_attempt = self
                    .collision_crossing_attempt(&setup, &owner_lookup_partner_ids)
                    .map_err(&with_refusal)?;
            }
        }
        // A crossing attempt exists only where crossings are open to this
        // call: the deferred search above asks for `discover_crossing`,
        // and the upfront one runs for a repair call, which never carries
        // `crossing_free`. So a failed validation ends the call, and a
        // rejected commit ends a plain call.
        if let Some((crossing_result, crossing_events)) = deferred_crossing_attempt {
            let committed = self
                .commit_crossing_route(&setup, &mut timings, crossing_result, crossing_events)
                .map_err(&with_refusal)?;
            if let Some(result) = committed {
                return Ok(result);
            }
        }
        if discover_crossing_attempted && !probe_halo_only_conflict {
            return Err(with_refusal(
                "No legal LiDAR crossing route found".to_string(),
            ));
        }
        if !call.is_repair() && self.router_config.diagnostics.trace_plain_route_net == Some(net_id)
        {
            eprintln!(
                "trace_plain_route net={net_id} stage=ordinary_search discover_attempted={discover_crossing_attempted} halo_only_conflict={probe_halo_only_conflict}"
            );
        }
        let result = self
            .ordinary_search(&setup, &timings)
            .map_err(&with_refusal)?;
        self.commit_ordinary_route(&setup, result)
            .map_err(&with_refusal)
    }

    /// What the stages of `search_and_commit` share for one call.
    fn search_setup<'a>(
        &self,
        call: &'a SearchCall<'a>,
        timings: &mut StageTimings,
    ) -> Result<SearchSetup<'a>, String> {
        let job = call.job;
        if self.astar_cfg.target_tolerance_cells < 0 {
            return Err("target_tolerance_cells must be >= 0".to_string());
        }
        let opened_ref: &FxHashSet<CellKey> = &job.opened_cell_keys;
        let validation_opened_cell_keys = opened_ref.clone();
        // A repair call's config never ignores dynamic obstacles and has
        // simple routes off (its probe does not run, and the probe is the
        // only reader of `enable_simple_routes`); a plain call keeps the
        // baseline for both. The history weight is the call's: 0.0 outside
        // the negotiated loop, which matches `AStarConfig`'s own baseline
        // (this codebase never constructs a router with a nonzero baseline
        // `history_weight`).
        let mut cfg = self.astar_config(
            call.ignore_dynamic,
            (!call.simple_probe).then_some(false),
            Some(call.history_weight),
            call.budget,
            call.long_straight_weight_override,
        )?;
        cfg.require_terminal_straights = true;
        let prepare_start = timings.start();
        let dynamic_clearance_exempt_keys: Option<&FxHashSet<CellKey>> =
            if call.radii.block_radius_cells > 0 && !job.clearance_exempt_cells.is_empty() {
                Some(&job.clearance_exempt_cell_keys)
            } else {
                None
            };
        timings.obstacle_map_prepare_us += native_batch_elapsed_us(prepare_start);
        let source_state = State::new(job.source.x, job.source.y, job.source.angle);
        let target_state = State::new(job.target.x, job.target.y, job.target.angle);
        let opened_search_owned = self.opened_cells_without_dynamic_overlap(
            opened_ref,
            source_state,
            target_state,
            dynamic_clearance_exempt_keys,
        );
        Ok(SearchSetup {
            call,
            cfg,
            source_state,
            target_state,
            opened_search_owned,
            validation_opened_cell_keys,
            dynamic_clearance_exempt_keys,
        })
    }

    /// The collision-crossing search of the call against `partner_ids`.
    fn collision_crossing_attempt(
        &self,
        setup: &SearchSetup<'_>,
        partner_ids: &FxHashSet<u64>,
    ) -> Result<Option<(RouteResult, Vec<CrossingEvent>)>, String> {
        let job = setup.call.job;
        self.try_route_with_collision_crossings(
            job.net_id,
            setup.source_state,
            setup.target_state,
            setup.opened_search(),
            &setup.cfg,
            setup.call.radii.block_radius_cells,
            setup.dynamic_clearance_exempt_keys,
            partner_ids,
            job.source_port_um,
            job.target_port_um,
            &setup.validation_opened_cell_keys,
            None,
            true,
        )
    }

    /// The cells a route commits and its core cells, at the call's radii.
    #[expect(
        clippy::type_complexity,
        reason = "predates the coding standard; the tuple type is not yet named"
    )]
    fn commit_cells_of(
        &self,
        setup: &SearchSetup<'_>,
        result: &RouteResult,
    ) -> (Vec<(i32, i32)>, Vec<(i32, i32)>) {
        let job = setup.call.job;
        let SearchRadii {
            block_radius_cells,
            commit_radius_cells,
            core_radius_cells,
        } = setup.call.radii;
        self.route_commit_and_core_cells(
            result,
            block_radius_cells,
            commit_radius_cells,
            Some(&job.clearance_exempt_cells),
            core_radius_cells,
            job.source_port_um,
            job.target_port_um,
        )
    }

    /// The simple probe: a route of straights and at most two bends,
    /// committed when the map takes it.
    fn commit_simple_probe(
        &mut self,
        setup: &SearchSetup<'_>,
        timings: &mut StageTimings,
    ) -> Result<ProbeOutcome, String> {
        let job = setup.call.job;
        let net_id = job.net_id;
        let block_radius_cells = setup.call.radii.block_radius_cells;
        let clearance_exempt_cells: &[(i32, i32)] = &job.clearance_exempt_cells;
        let simple_start = timings.start();
        let simple_result = if self.router_config.negotiation.disable_simple_route_probe {
            None
        } else if block_radius_cells > 0 {
            try_simple_route_with_dynamic_expansion_config(
                &self.obstacle_map,
                &self.primitives,
                setup.source_state,
                setup.target_state,
                Some(setup.opened_search()),
                &setup.cfg,
                block_radius_cells,
                setup.dynamic_clearance_exempt_keys,
            )
        } else {
            try_simple_route_with_config(
                &self.obstacle_map,
                &self.primitives,
                setup.source_state,
                setup.target_state,
                Some(setup.opened_search()),
                &setup.cfg,
            )
        };
        let trace_plain = self.router_config.diagnostics.trace_plain_route_net == Some(net_id);
        if trace_plain {
            eprintln!(
                "trace_plain_route net={net_id} stage=simple_probe found={}",
                simple_result.is_some()
            );
        }
        timings.simple_route_us += native_batch_elapsed_us(simple_start);
        let Some(mut result) = simple_result else {
            return Ok(ProbeOutcome::Open {
                halo_only_conflict: false,
            });
        };
        let commit_prepare_start = timings.start();
        let (route_cells, core_cells) = self.commit_cells_of(setup, &result);
        timings.commit_prepare_us += native_batch_elapsed_us(commit_prepare_start);
        let commit_start = timings.start();
        let allowed_partner_ids = FxHashSet::default();
        let committed = self
            .obstacle_map
            .commit_route_with_clearance_and_allowed_core_overlaps(
                net_id,
                &core_cells,
                &route_cells,
                clearance_exempt_cells,
                &allowed_partner_ids,
            );
        timings.commit_us += native_batch_elapsed_us(commit_start);
        let halo_only_conflict = !committed
            && !core_cells
                .iter()
                .any(|&(x, y)| self.obstacle_map.is_dynamic_core_blocked(x, y));
        if trace_plain {
            let offending = core_cells.iter().copied().find(|&(x, y)| {
                self.obstacle_map.is_dynamic_blocked(x, y)
                    && !clearance_exempt_cells.contains(&(x, y))
            });
            eprintln!(
                "trace_plain_route net={net_id} stage=simple_commit committed={committed} \
                 core_cells={} first_non_exempt_dynamic_core_cell={offending:?} \
                 halo_only_conflict={halo_only_conflict}",
                core_cells.len()
            );
        }
        if !committed {
            return Ok(ProbeOutcome::Open { halo_only_conflict });
        }
        self.remove_crossing_events_for_net(net_id);
        self.register_geometric_crossing_events_for_route(
            net_id,
            &result,
            job.source_port_um,
            job.target_port_um,
        );
        timings.add_all_to(&mut result.stats);
        // A simple route is judged by its cells. When the realised line
        // cannot be kept (it meets a committed net in a way no crossing
        // allows, or its centre line cannot be recorded), the route is
        // taken back and the call goes on to the searches below, as it
        // does when no simple route is found.
        if let Err(error) = self.finish_committed_route(setup, &result) {
            if trace_plain {
                eprintln!("trace_plain_route net={net_id} stage=simple_refused error={error:?}");
            }
            return Ok(ProbeOutcome::Refused(error));
        }
        Ok(ProbeOutcome::Committed(Box::new(result)))
    }

    /// Commit a route of the collision-crossing search with its events.
    /// `None` when the map rejects the commit of a repair call, which
    /// falls through to its ordinary search; a plain call ends there.
    fn commit_crossing_route(
        &mut self,
        setup: &SearchSetup<'_>,
        timings: &mut StageTimings,
        mut crossing_result: RouteResult,
        crossing_events: Vec<CrossingEvent>,
    ) -> Result<Option<RouteResult>, String> {
        let job = setup.call.job;
        let net_id = job.net_id;
        let clearance_exempt_cells: &[(i32, i32)] = &job.clearance_exempt_cells;
        let crossed_partner_ids = Self::crossing_partner_ids_from_events(&crossing_events);
        let allowed_crossing_core_keys =
            Self::crossing_reservation_keys_for_events(&crossing_events);
        let commit_prepare_start = timings.start();
        let (route_cells, core_cells) = self.commit_cells_of(setup, &crossing_result);
        timings.commit_prepare_us += native_batch_elapsed_us(commit_prepare_start);
        let commit_start = timings.start();
        let committed = self
            .obstacle_map
            .commit_route_with_clearance_and_allowed_core_overlap_cells(
                net_id,
                &core_cells,
                &route_cells,
                clearance_exempt_cells,
                &crossed_partner_ids,
                Some(&allowed_crossing_core_keys),
            );
        timings.commit_us += native_batch_elapsed_us(commit_start);
        if !committed {
            if setup.call.is_repair() {
                return Ok(None);
            }
            return Err(self.dynamic_commit_rejection_error(
                net_id,
                &core_cells,
                clearance_exempt_cells,
            ));
        }
        self.remove_crossing_events_for_net(net_id);
        self.add_crossing_events(crossing_events);
        timings.add_all_to(&mut crossing_result.stats);
        self.finish_committed_route(setup, &crossing_result)?;
        Ok(Some(crossing_result))
    }

    /// The ordinary search of the call: no crossing, the call's block
    /// radius. A route with an invalid grid crossing is an error.
    fn ordinary_search(
        &mut self,
        setup: &SearchSetup<'_>,
        timings: &StageTimings,
    ) -> Result<RouteResult, String> {
        let call = setup.call;
        let block_radius_cells = call.radii.block_radius_cells;
        // A plain call's ordinary search at a positive block radius runs
        // the baseline config with simple routes off -- so at the baseline
        // history weight, not the call's. A repair call, and a plain call
        // at block radius 0, run `cfg` itself.
        let plain_search_cfg;
        let search_cfg = if !call.is_repair() && block_radius_cells > 0 {
            let mut search_cfg = self.astar_config(
                None,
                Some(false),
                None,
                call.budget,
                call.long_straight_weight_override,
            )?;
            search_cfg.require_terminal_straights = true;
            plain_search_cfg = search_cfg;
            &plain_search_cfg
        } else {
            &setup.cfg
        };
        // `dynamic_clearance_exempt_keys` is set only at a positive block
        // radius, so at radius 0 the search reads the obstacle map as it is.
        let env = SearchEnvironment {
            obstacle_map: &self.obstacle_map,
            primitives: &self.primitives,
        };
        let request = SearchRequest {
            source: setup.source_state,
            target: setup.target_state,
            port_open_cells: Some(setup.opened_search()),
            dynamic_expansion: (block_radius_cells > 0).then_some(DynamicExpansion {
                radius_cells: block_radius_cells,
                clearance_exempt_cells: setup.dynamic_clearance_exempt_keys,
            }),
            crossing: None,
            config: search_cfg,
        };
        let outcome = self.search_engine.search(&env, &request);
        self.note_kernel_search(&outcome.stats);
        let fallback_search_stats = outcome.stats;
        let search_option = outcome.route;
        let mut result = if call.is_repair() {
            search_option.ok_or_else(|| "No route found".to_string())?
        } else {
            // Recorded before `.ok_or_else` below turns a failed search into
            // an `Err` that discards `fallback_search_stats` entirely -- see
            // `last_search_expanded_states`'s doc comment.
            self.last_search_expanded_states = fallback_search_stats.expanded_states as u64;
            search_option.ok_or_else(|| {
                format!(
                    "No route found (expanded_states={}, generated_neighbors={}, window_attempts={}, used_full_grid_fallback={}, last_window_area_cells={}, max_window_area_cells={})",
                    fallback_search_stats.expanded_states,
                    fallback_search_stats.generated_neighbors,
                    fallback_search_stats.window_attempts,
                    fallback_search_stats.used_full_grid_fallback,
                    fallback_search_stats.last_window_area_cells,
                    fallback_search_stats.max_window_area_cells,
                )
            })?
        };
        if timings.collect {
            result.stats.obstacle_map_prepare_time_us += timings.obstacle_map_prepare_us;
            result.stats.simple_route_time_us += timings.simple_route_us;
        }
        if let Some(error) = self.invalid_grid_crossing_error_for_route(call.job.net_id, &result) {
            return Err(error);
        }
        Ok(result)
    }

    /// Commit the route of the ordinary search. A plain call whose commit
    /// the map rejects is retried once as a repair call around the
    /// rejected cells.
    fn commit_ordinary_route(
        &mut self,
        setup: &SearchSetup<'_>,
        mut result: RouteResult,
    ) -> Result<RouteResult, String> {
        let call = setup.call;
        let job = call.job;
        let net_id = job.net_id;
        let clearance_exempt_cells: &[(i32, i32)] = &job.clearance_exempt_cells;
        let collect_timing = self.astar_cfg.collect_detailed_timing;
        let commit_prepare_start = native_batch_timer(collect_timing);
        let (route_cells, core_cells) = self.commit_cells_of(setup, &result);
        result.stats.commit_prepare_time_us += native_batch_elapsed_us(commit_prepare_start);
        let commit_start = native_batch_timer(collect_timing);
        let allowed_partner_ids = FxHashSet::default();
        let committed = self
            .obstacle_map
            .commit_route_with_clearance_and_allowed_core_overlaps(
                net_id,
                &core_cells,
                &route_cells,
                clearance_exempt_cells,
                &allowed_partner_ids,
            );
        result.stats.commit_time_us += native_batch_elapsed_us(commit_start);
        if !committed {
            let error =
                self.dynamic_commit_rejection_error(net_id, &core_cells, clearance_exempt_cells);
            if !call.is_repair() {
                // One retry with the rejected commit's keepout added as
                // static cells, as a repair call at history weight 0.0.
                let retry_keepout = self.dynamic_commit_error_repair_keepout_keys(&error);
                if !retry_keepout.is_empty() {
                    self.obstacle_map.add_static_keys(&retry_keepout);
                    let retry_result = self.route_and_commit(&call.as_repair_retry());
                    self.obstacle_map.remove_static_keys(&retry_keepout);
                    if retry_result.is_ok() {
                        return retry_result;
                    }
                }
            }
            return Err(error);
        }
        self.remove_crossing_events_for_net(net_id);
        self.register_geometric_crossing_events_for_route(
            net_id,
            &result,
            job.source_port_um,
            job.target_port_um,
        );
        self.finish_committed_route(setup, &result)?;
        Ok(result)
    }

    /// The router's records of a route whose cells and crossing events are
    /// committed: its centerlines, its opened cells and its guidance. A
    /// route whose centerline cannot be recorded or whose crossings are
    /// not valid is rolled back, events included.
    fn finish_committed_route(
        &mut self,
        setup: &SearchSetup<'_>,
        result: &RouteResult,
    ) -> Result<(), String> {
        let job = setup.call.job;
        let net_id = job.net_id;
        if let Err(error) = self.remember_committed_route_centerlines_with_ports(
            net_id,
            result,
            job.source_port_um,
            job.target_port_um,
        ) {
            self.rollback_committed_route(net_id);
            return Err(error);
        }
        self.remember_committed_route_opened_cells(
            net_id,
            Some(&setup.validation_opened_cell_keys),
        );
        self.invalidate_meander_base_prefix();
        if let Err(error) = self.validate_committed_crossings_for_route_with_ports(
            net_id,
            result,
            job.source_port_um,
            job.target_port_um,
            Some(&setup.validation_opened_cell_keys),
        ) {
            self.rollback_committed_route(net_id);
            return Err(error);
        }
        // Only a route that stays marks the map: the congestion marks and
        // the history are not taken back by a rollback.
        self.add_post_commit_guidance_for_route(net_id, result);
        Ok(())
    }

    /// The diagnostic probe's search: static obstacles only, unbounded
    /// (the probe never runs under a fail-fast budget),
    /// at the net's own long-straight weight override.
    pub(crate) fn route_single_net_ignore_dynamic_native(
        &self,
        source: State,
        target: State,
        opened_ref: &FxHashSet<CellKey>,
        long_straight_weight_override: Option<f64>,
    ) -> Result<RouteResult, String> {
        if self.astar_cfg.target_tolerance_cells < 0 {
            return Err("target_tolerance_cells must be >= 0".to_string());
        }
        let mut cfg = self.astar_config(
            Some(true),
            Some(false),
            Some(0.0),
            None,
            long_straight_weight_override,
        )?;
        cfg.require_terminal_straights = true;
        let mut static_only_obstacle_map = self.obstacle_map.clone();
        static_only_obstacle_map.clear_dynamic();
        let env = SearchEnvironment {
            obstacle_map: &static_only_obstacle_map,
            primitives: &self.primitives,
        };
        let source = State::new(source.x, source.y, source.angle);
        let target = State::new(target.x, target.y, target.angle);
        // The simple-route probe used to sit inside the search body for
        // every plain request; it stays here, before the kernel, so the
        // static-only probe keeps answering with the same straight/L/Z
        // routes it always did.
        if let Some(route) = try_simple_route_with_config(
            &static_only_obstacle_map,
            &self.primitives,
            source,
            target,
            Some(opened_ref),
            &cfg,
        ) {
            return Ok(route);
        }
        let request = SearchRequest {
            source,
            target,
            port_open_cells: Some(opened_ref),
            dynamic_expansion: None,
            crossing: None,
            config: &cfg,
        };
        let outcome = self.search_engine.search(&env, &request);
        self.note_kernel_search(&outcome.stats);
        outcome.route.ok_or_else(|| "No route found".to_string())
    }

    /// Records a kernel search's iteration count for the negotiated loop's
    /// first-attempt rule (`Router::attempt_max_heap_pops`). `heap_pops` is
    /// the kernel's iteration counter: a search succeeds under an iteration
    /// cap exactly when its goal pop is at or below the cap.
    pub(crate) fn note_kernel_search(&self, stats: &crate::search::state::RouteSearchStats) {
        self.attempt_max_heap_pops
            .fetch_max(stats.heap_pops as u64, std::sync::atomic::Ordering::Relaxed);
    }

    /// The baseline attempt: routes the net directly via `route_and_commit`
    /// (`call` is a plain call), with no victims, no keepouts, and no
    /// repair, and records the outcome in `batch`. Every other `try_*`
    /// method exists because this one failed.
    pub(crate) fn try_plain_normal_route(
        &mut self,
        batch: &mut RepairBatchState,
        call: &SearchCall<'_>,
        collect_native_timing: bool,
    ) -> PlainRouteOutcome {
        let job = call.job;
        let route_start = native_batch_timer(collect_native_timing);
        let route_result = self.route_and_commit(call);
        let route_elapsed_us = native_batch_elapsed_us(route_start);
        batch.timings.normal_route_wall_us += route_elapsed_us;
        match route_result {
            Ok(route) => {
                batch
                    .timings
                    .add_route_result_stats_if(collect_native_timing, &route);
                batch.attempts.push(NativeRouteAttempt {
                    bucket_name: "normal_route",
                    net_id: job.net_id,
                    route: Some(route.clone()),
                    failed: false,
                    error: None,
                    repair_round: None,
                    candidate_blockers: Vec::new(),
                    ripup_ids: Vec::new(),
                });
                batch.final_routes.insert(job.net_id, route);
                PlainRouteOutcome::Routed
            }
            Err(error) => {
                batch.timings.normal_route_failed_wall_us += route_elapsed_us;
                batch.attempts.push(NativeRouteAttempt {
                    bucket_name: "normal_route",
                    net_id: job.net_id,
                    route: None,
                    failed: true,
                    error: Some(error.clone()),
                    repair_round: None,
                    candidate_blockers: Vec::new(),
                    ripup_ids: Vec::new(),
                });
                PlainRouteOutcome::NotResolved
            }
        }
    }

    pub(crate) fn geometry_grid(&self) -> Result<GeometryGridSpec, String> {
        GeometryGridSpec::new(
            self.grid.grid_size_um,
            self.grid.origin_x_um,
            self.grid.origin_y_um,
        )
        .map_err(|err| err.to_string())
    }

    pub(crate) fn grid_waypoints_to_centerline(&self, waypoints: &[(i32, i32)]) -> Vec<(f64, f64)> {
        let grid = GeometryGridSpec {
            grid_size_um: self.grid.grid_size_um,
            origin_x_um: self.grid.origin_x_um,
            origin_y_um: self.grid.origin_y_um,
        };
        waypoints
            .iter()
            .map(|(x, y)| grid.cell_center(*x, *y))
            .collect()
    }

    /// The opened cells a search may use: the port openings minus every
    /// cell another net already occupies -- except cells in this net's
    /// clearance-exempt set that only carry another net's clearance halo
    /// (not its core). Those stay open: the exemption exists so that two
    /// nets serving ports closer together than the clearance can approach
    /// side by side, and an approach cell is usually static underneath
    /// (port-lane reservation), so dropping it from the opened set here would
    /// re-block it before the search's own exemption check ever runs.
    pub(crate) fn opened_cells_without_dynamic_overlap(
        &self,
        opened_ref: &FxHashSet<CellKey>,
        source: State,
        target: State,
        dynamic_clearance_exempt_keys: Option<&FxHashSet<CellKey>>,
    ) -> Option<FxHashSet<CellKey>> {
        let source_key = pack_xy(source.x, source.y);
        let target_key = pack_xy(target.x, target.y);
        let filtered: FxHashSet<CellKey> = opened_ref
            .iter()
            .copied()
            .filter(|&key| {
                key == source_key || key == target_key || {
                    let (x, y) = unpack_xy(key);
                    let exempt_halo_only = dynamic_clearance_exempt_keys
                        .is_some_and(|keys| keys.contains(&key))
                        && !self.obstacle_map.is_dynamic_core_blocked(x, y);
                    exempt_halo_only
                        || (!self.obstacle_map.is_dynamic_blocked(x, y)
                            && self
                                .obstacle_map
                                .dynamic_owners_for_cells(&[(x, y)])
                                .is_empty())
                }
            })
            .collect();
        (filtered.len() != opened_ref.len()).then_some(filtered)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::test_support::*;

    /// `AStarConfig::total_expansion_budget` must stay `None` on every path
    /// the plain-routing entry points use to build a search config -- only
    /// `route_many_with_negotiated_repair_and_commit` ever passes a budget
    /// (`SearchCall::budget`), and only for that one search call. A call
    /// without a budget here stands in for what every other call sees.
    #[test]
    fn astar_config_leaves_total_expansion_budget_none_by_default() {
        let grid = GridSpec::new(20, 20, 0.5, 0.0, 0.0).unwrap();
        let router = Router::new(
            grid,
            PrimitiveLibraryConfig::new(0.5, 1, 4, 2, true),
            AStarParams {
                max_iterations: 10000,
                heuristic_mode: "distance".to_string(),
                ..AStarParams::default()
            },
            RouterConfig::default(),
        );
        let cfg = router
            .astar_config(None, None, None, None, None)
            .expect("cached config must be valid");
        assert_eq!(
            cfg.total_expansion_budget, None,
            "the chain's config builder must never see a fail-fast budget"
        );
    }

    /// `try_braid_repair`'s two searches (the current net's reroute and
    /// the partner's reroute, both issued via
    /// `try_ripup_single_victim_and_reroute_with` -> `route_and_commit` ->
    /// `astar_config`) must carry a budget. Without one, a failing partner
    /// reroute runs the benchmark's full `max_iterations` (20 M) --
    /// ~13 minutes on the 64x64 mesh (trace of 2026-09-15). Each braid
    /// pass gets `Some(NEGOTIATED_BUDGET_BRAID)` (`run_braid_repair_passes`,
    /// carried by every `SearchCall` the pass builds); since both of
    /// `try_braid_repair`'s searches share the exact same `astar_config`
    /// seam as every other native search, exercising that seam directly
    /// with the budget passed is the narrowest correct test -- a full
    /// instrumented run through the negotiated loop would need a real
    /// two-net braid (two committed nets crossing each other twice)
    /// constructed end to end, which is impractical to add as a unit test
    /// here; see `astar_config_leaves_total_expansion_budget_none_by_default`
    /// above for the same seam without a budget.
    #[test]
    fn astar_config_applies_negotiated_search_budget_when_set() {
        let grid = GridSpec::new(20, 20, 0.5, 0.0, 0.0).unwrap();
        let router = Router::new(
            grid,
            PrimitiveLibraryConfig::new(0.5, 1, 4, 2, true),
            AStarParams {
                max_iterations: 10000,
                heuristic_mode: "distance".to_string(),
                ..AStarParams::default()
            },
            RouterConfig::default(),
        );
        let cfg = router
            .astar_config(None, None, None, Some(NEGOTIATED_BUDGET_BRAID), None)
            .expect("cached config must be valid");
        assert_eq!(
            cfg.total_expansion_budget,
            Some(NEGOTIATED_BUDGET_BRAID),
            "every search issued with a budget (including try_braid_repair's \
             current-net and partner reroutes) must carry that budget, not run \
             unbounded"
        );
    }

    /// Probe-guided search helper (a): with an existing guidance of
    /// `{(1, 2)}` at loss 0 and probe partners `{5, 6}` for net 4, the
    /// temporary guidance installed by `with_probe_guided_guidance` must
    /// contain `(1, 2)`, `(4, 5)` and `(4, 6)` -- the union -- and once the
    /// closure returns, `crossing_context` must hold exactly the original
    /// guidance again.
    #[test]
    fn probe_guided_guidance_unions_existing_pairs_and_restores_after() {
        let mut router = small_test_router();
        router
            .crossing_context
            .set_guidance(CrossingGuidance::new(&[(1, 2)], 0.0));

        let observed = router.with_probe_guided_guidance(4, &[5, 6], |router| {
            let guidance = router
                .crossing_context
                .guidance()
                .expect("temporary guidance must be installed");
            (
                guidance.is_planned_pair(1, 2),
                guidance.is_planned_pair(4, 5),
                guidance.is_planned_pair(4, 6),
                guidance.planned_pair_count(),
                guidance.planned_crossing_loss,
            )
        });
        assert_eq!(observed, (true, true, true, 3, 0.0));

        let restored = router
            .crossing_context
            .guidance()
            .expect("the original guidance must be restored, not cleared");
        assert!(restored.is_planned_pair(1, 2));
        assert_eq!(restored.planned_pair_count(), 1);
        assert_eq!(restored.planned_crossing_loss, 0.0);
    }

    /// Probe-guided search helper (a), no-existing-guidance case
    /// (discover): the temporary guidance contains only the probe's own
    /// pairs, and the guidance is cleared (not left as `Some`) once the
    /// closure returns.
    #[test]
    fn probe_guided_guidance_with_no_existing_guidance_builds_probe_pairs_only_and_clears_after() {
        let mut router = small_test_router();
        assert!(router.crossing_context.guidance().is_none());

        let observed = router.with_probe_guided_guidance(4, &[5, 6], |router| {
            let guidance = router
                .crossing_context
                .guidance()
                .expect("temporary guidance must be installed");
            (
                guidance.is_planned_pair(4, 5),
                guidance.is_planned_pair(4, 6),
                guidance.planned_pair_count(),
                guidance.planned_crossing_loss,
            )
        });
        assert_eq!(observed, (true, true, 2, 0.0));
        assert!(
            router.crossing_context.guidance().is_none(),
            "no guidance existed before, so none must remain after"
        );
    }

    /// Probe-guided search helper (b): under the temporary guidance,
    /// `crossing_search_config`'s per-partner override
    /// (`crossing_loss_override`) must be `Some(0.0)` for the probe's
    /// partners (5 and 6) and `None` for an unrelated partner (7) -- the
    /// same override mechanism S1's
    /// `planned_partner_crossing_uses_its_own_price_and_unplanned_pays_crossing_loss`
    /// (`search/astar/crossing_rules/tests.rs`) exercises directly on `CrossingSearchConfig`, checked
    /// here one level up where guidance is actually applied.
    #[test]
    fn crossing_search_config_prices_probe_guided_partners_at_zero_and_leaves_others_unpriced() {
        let mut router = small_test_router();
        router
            .crossing_context
            .set_guidance(CrossingGuidance::new(&[(1, 2)], 0.0));

        let partner = |net_id: u64| CrossingSearchPartner {
            net_id,
            waypoints: Vec::new(),
            target_terminal_bump_guard: None,
            crossing_loss_override: None,
            single_discounted_crossing: false,
            registered_crossing_centres: Vec::new(),
        };
        let crossing_cfg = CrossingConfig {
            enabled: true,
            crossing_loss: 200.0,
            ..CrossingConfig::default()
        };

        let observed = router.with_probe_guided_guidance(4, &[5, 6], |router| {
            let config = router.crossing_search_config(
                4,
                vec![partner(5), partner(6), partner(7)],
                &crossing_cfg,
                State::new(0, 0, 0),
                None,
                None,
            );
            config
                .partners
                .into_iter()
                .map(|partner| (partner.net_id, partner.crossing_loss_override))
                .collect::<Vec<_>>()
        });
        assert_eq!(observed, vec![(5, Some(0.0)), (6, Some(0.0)), (7, None)]);
    }

    /// Config path:
    /// `RouterConfig.search.max_dense_states` overrides `AStarConfig`'s own
    /// default only when it is `Some` and positive.
    #[test]
    fn router_config_max_dense_states_overrides_only_when_positive() {
        let default = AStarConfig::default().max_dense_states;
        assert_eq!(default, 100_000_000);
        let astar_cfg = AStarParams {
            max_iterations: 10000,
            heuristic_mode: "distance".to_string(),
            ..AStarParams::default()
        };

        let unset = RouterConfig::default();
        assert_eq!(
            AStarConfig::from_parts(&astar_cfg, &AStarOverrides::default(), &unset)
                .unwrap()
                .max_dense_states,
            default
        );

        let zero = RouterConfig {
            search: SearchOverrides {
                max_dense_states: Some(0),
                ..SearchOverrides::default()
            },
            ..RouterConfig::default()
        };
        assert_eq!(
            AStarConfig::from_parts(&astar_cfg, &AStarOverrides::default(), &zero)
                .unwrap()
                .max_dense_states,
            default
        );

        let overridden = RouterConfig {
            search: SearchOverrides {
                max_dense_states: Some(30_000_000),
                ..SearchOverrides::default()
            },
            ..RouterConfig::default()
        };
        assert_eq!(
            AStarConfig::from_parts(&astar_cfg, &AStarOverrides::default(), &overridden)
                .unwrap()
                .max_dense_states,
            30_000_000
        );
    }

    #[test]
    fn crossing_free_search_flag_skips_the_discover_crossing_search() {
        // The flag's observable effect on a fresh route: the vertical net
        // can only reach its target across net 1. Crossing-free, its search
        // is the ordinary A* (fails with the plain "No route found ..."
        // diagnostics, nothing committed, no crossing event); with the flag
        // off the same call reaches the deferred discover crossing search
        // ("No legal LiDAR crossing route found" -- this 60x60 fixture is
        // too tight for a legal crossing at the default crossing config,
        // same as `crossing_conflict_fixture`'s own NOTE; the search's
        // *dispatch* is what this test pins).
        let (mut router, mut batch, vertical) = single_horizontal_crossing_fixture();

        let radii = SearchRadii::new(
            FIXTURE_CLEARANCE_RADIUS_CELLS,
            Some(FIXTURE_CLEARANCE_RADIUS_CELLS),
            Some(FIXTURE_CLEARANCE_RADIUS_CELLS),
        );
        let crossing_free_outcome = router.try_plain_normal_route(
            &mut batch,
            &SearchCall::plain(&vertical, radii).crossing_free(true),
            false,
        );
        let crossing_free_error = batch
            .attempts
            .last()
            .and_then(|a| a.error.clone())
            .unwrap_or_default();
        assert!(
            matches!(crossing_free_outcome, PlainRouteOutcome::NotResolved),
            "with the crossing-free flag the vertical net must not route through net 1"
        );
        assert!(
            crossing_free_error.starts_with("No route found"),
            "the crossing-free search is the ordinary A*: {crossing_free_error}"
        );
        assert!(
            router.obstacle_map.get_net_cells(2).is_none(),
            "a refused crossing-free search commits nothing"
        );
        assert!(
            !router.crossing_events.iter().any(|event| event.net_id == 2),
            "a refused crossing-free search registers no crossing event"
        );

        let priced_outcome =
            router.try_plain_normal_route(&mut batch, &SearchCall::plain(&vertical, radii), false);
        let priced_error = batch
            .attempts
            .last()
            .and_then(|a| a.error.clone())
            .unwrap_or_default();
        assert!(
            matches!(priced_outcome, PlainRouteOutcome::Routed)
                || priced_error == "No legal LiDAR crossing route found",
            "without the flag the same call dispatches the discover crossing search: {priced_error}"
        );
    }

    #[test]
    fn route_port_footprint_cells_matches_directional_box_geometry() {
        let grid = StaticGridSpec {
            width: 12,
            height: 12,
            grid_size_um: 1.0,
            origin: (0.0, 0.0),
            die_bbox: (0.0, 0.0, 12.0, 12.0),
        };

        let east = route_port_footprint_cells(&grid, 2.0, 10.0, Some(0.0), 3, 1);
        let expected_east: FxHashSet<CellKey> = [
            (3, 9),
            (3, 10),
            (3, 11),
            (4, 9),
            (4, 10),
            (4, 11),
            (5, 9),
            (5, 10),
            (5, 11),
            (6, 9),
            (6, 10),
            (6, 11),
        ]
        .into_iter()
        .map(|(x, y)| pack_xy(x, y))
        .collect();
        assert_eq!(east, expected_east);

        let north = route_port_footprint_cells(&grid, 5.0, 5.0, Some(90.0), 2, 1);
        let expected_north: FxHashSet<CellKey> = [
            (4, 6),
            (4, 7),
            (4, 8),
            (5, 6),
            (5, 7),
            (5, 8),
            (6, 6),
            (6, 7),
            (6, 8),
        ]
        .into_iter()
        .map(|(x, y)| pack_xy(x, y))
        .collect();
        assert_eq!(north, expected_north);
    }

    #[test]
    fn dynamic_clearance_exempt_cells_cover_the_opened_approach_at_both_ports() {
        let grid = GridSpec::new(60, 40, 1.0, 0.0, 0.0).unwrap();
        let grid = static_grid_from_grid_spec(&grid);
        // Source approach opened 5 cells out along +x; target approach opened
        // 8 cells back (the route arrives heading +x, so its run-in lies at
        // smaller x).
        let opened: FxHashSet<CellKey> = (10..=14)
            .map(|x| pack_xy(x, 10))
            .chain((22..=30).map(|x| pack_xy(x, 10)))
            .collect();
        let source = State {
            x: 10,
            y: 10,
            angle: 0,
        };
        let target = State {
            x: 30,
            y: 10,
            angle: 0,
        };
        let cells = route_dynamic_clearance_exempt_cells(&grid, &opened, source, target, 2, 3);
        let has = |x: i32, y: i32| cells.contains(&pack_xy(x, y));
        // Source corridor: step cells x=10..14 (the opened run), keepout
        // half-width 2, the last step cell inflated by the radius too.
        for x in 10..=16 {
            for y in 8..=12 {
                assert!(has(x, y), "source corridor missing ({x},{y})");
            }
        }
        assert!(!has(17, 10));
        assert!(!has(12, 13));
        // Target corridor: step cells x=22..30 back from the port, inflated.
        for x in 20..=30 {
            for y in 8..=12 {
                assert!(has(x, y), "target corridor missing ({x},{y})");
            }
        }
        assert!(!has(19, 10));
        // The endpoint box, and nothing beyond it, on the far side of a port.
        assert!(has(32, 10));
        assert!(!has(33, 10));
        assert!(!has(7, 10));

        let bare = route_dynamic_clearance_exempt_cells(&grid, &opened, source, target, 0, 0);
        // Radius 0: the axis line itself, exactly the opened run.
        assert!(bare.contains(&pack_xy(10, 10)));
        assert!(bare.contains(&pack_xy(14, 10)));
        assert!(!bare.contains(&pack_xy(15, 10)));
        assert!(bare.contains(&pack_xy(22, 10)));
        assert!(!bare.contains(&pack_xy(21, 10)));
        assert!(!bare.contains(&pack_xy(10, 11)));
    }

    #[test]
    fn dynamic_clearance_exempt_corridor_is_never_shorter_than_the_minimum() {
        let grid = GridSpec::new(60, 40, 1.0, 0.0, 0.0).unwrap();
        let grid = static_grid_from_grid_spec(&grid);
        // Nothing opened at all: the port lane minimum still applies.
        let opened: FxHashSet<CellKey> = FxHashSet::default();
        let source = State {
            x: 10,
            y: 10,
            angle: 0,
        };
        let target = State {
            x: 50,
            y: 30,
            angle: 2,
        };
        let cells = route_dynamic_clearance_exempt_cells(&grid, &opened, source, target, 1, 4);
        let has = |x: i32, y: i32| cells.contains(&pack_xy(x, y));
        assert!(has(13, 10));
        assert!(has(14, 10)); // inflation of the last step cell (x=13)
        assert!(!has(15, 10));
        // Target reached heading +y: its run-in lies at smaller y.
        assert!(has(50, 27));
        assert!(has(50, 26));
        assert!(!has(50, 25));
    }

    #[test]
    fn dynamic_clearance_exempt_corridor_follows_the_arrival_heading() {
        let grid = GridSpec::new(60, 40, 1.0, 0.0, 0.0).unwrap();
        let grid = static_grid_from_grid_spec(&grid);
        let opened: FxHashSet<CellKey> = (20..=25)
            .map(|x| pack_xy(x, 10))
            .chain((25..=30).map(|y| pack_xy(5, y)))
            .collect();
        // Target reached heading -x: the route comes from larger x.
        let source = State {
            x: 5,
            y: 30,
            angle: 6,
        };
        let target = State {
            x: 20,
            y: 10,
            angle: 4,
        };
        let cells = route_dynamic_clearance_exempt_cells(&grid, &opened, source, target, 1, 3);
        let has = |x: i32, y: i32| cells.contains(&pack_xy(x, y));
        assert!(has(25, 10));
        assert!(has(26, 10)); // inflation of the last opened step cell
        assert!(!has(27, 10));
        assert!(!has(17, 10));
        // Source leaves heading -y: the corridor runs toward smaller y.
        assert!(has(5, 25));
        assert!(has(5, 24));
        assert!(!has(5, 23));
        assert!(!has(5, 33));
    }

    #[test]
    fn search_opened_cells_keep_exempt_cells_under_a_foreign_halo_but_not_a_core() {
        let grid = GridSpec::new(40, 40, 1.0, 0.0, 0.0).unwrap();
        let mut router = Router::new(
            grid,
            PrimitiveLibraryConfig::new(1.0, 2, 4, 2, false),
            AStarParams {
                max_iterations: 10000,
                heuristic_mode: "distance".to_string(),
                ..AStarParams::default()
            },
            RouterConfig::default(),
        );
        // Net 1 runs along y=11; with keepout radius 1 its halo covers y=10.
        let core: Vec<(i32, i32)> = (10..=30).map(|x| (x, 11)).collect();
        let mut blocked = Vec::new();
        for &(x, y) in &core {
            for dy in -1..=1 {
                blocked.push((x, y + dy));
            }
        }
        assert!(router
            .obstacle_map
            .commit_route_with_clearance_and_allowed_core_overlaps(
                1,
                &core,
                &blocked,
                &[],
                &FxHashSet::default(),
            ));
        // Net 2's opening: its approach along y=10 plus one cell on net 1's
        // core row; both are under net 1's dynamic footprint.
        let opened: FxHashSet<CellKey> = (10..=30)
            .map(|x| pack_xy(x, 10))
            .chain(std::iter::once(pack_xy(20, 11)))
            .collect();
        let exempt: FxHashSet<CellKey> = opened.clone();
        let source = State::new(5, 10, 0);
        let target = State::new(30, 10, 0);

        let without = router
            .opened_cells_without_dynamic_overlap(&opened, source, target, None)
            .expect("the halo strips every opened cell but the target");
        assert_eq!(without.len(), 1);
        assert!(without.contains(&pack_xy(30, 10)));

        let with = router
            .opened_cells_without_dynamic_overlap(&opened, source, target, Some(&exempt))
            .expect("the core cell is still stripped");
        assert_eq!(with.len(), opened.len() - 1);
        assert!(with.contains(&pack_xy(15, 10)));
        assert!(!with.contains(&pack_xy(20, 11)));
    }

    #[test]
    fn upfront_collision_crossing_partner_ids_plain_first_defers_in_discover_mode() {
        let mut router = crossing_partner_discovery_test_router();
        router.crossing_context.set_config(CrossingConfig {
            enabled: true,
            ..CrossingConfig::default()
        });

        let partners =
            router.upfront_collision_crossing_partner_ids(3, CollisionCrossingTryOrder::PlainFirst);

        assert!(
            partners.is_empty(),
            "PlainFirst must defer the discover collision-crossing lookup to a \
             second, later call after the caller's own plain attempt fails, not \
             compute it upfront"
        );
    }

    #[test]
    fn upfront_collision_crossing_partner_ids_crossing_first_returns_full_map_in_discover_mode() {
        let mut router = crossing_partner_discovery_test_router();
        router.crossing_context.set_config(CrossingConfig {
            enabled: true,
            ..CrossingConfig::default()
        });

        let partners = router
            .upfront_collision_crossing_partner_ids(3, CollisionCrossingTryOrder::CrossingFirst);

        assert!(
            partners.contains(&1) && partners.contains(&2),
            "CrossingFirst must consult the full, unwindowed discover partner \
             set immediately, including net 2 well outside the windowed lookup's \
             bounding box: {partners:?}"
        );
    }

    #[test]
    fn committed_partners_intersecting_route_names_the_crossed_net_with_crossings_disabled() {
        let (mut router, batch, vertical) = single_horizontal_crossing_fixture();
        router.crossing_context.set_config(CrossingConfig {
            enabled: false,
            ..CrossingConfig::default()
        });
        assert!(batch.final_routes.contains_key(&1));
        // A straight vertical probe route through the committed horizontal net 1.
        let probe_route = RouteResult {
            states: Vec::new(),
            primitives: Vec::new(),
            cells: (0..=59).map(|y| (30, y)).collect(),
            compressed_waypoints: vec![(30, 0), (30, 59)],
            total_length_um: 59.0,
            total_cost: 59.0,
            requested_target: State::new(30, 59, 2),
            reached_target: State::new(30, 59, 2),
            stats: RouteSearchStats::default(),
        };
        let partners =
            router.committed_partners_intersecting_route(vertical.net_id, &probe_route, None, None);
        assert_eq!(
            partners,
            vec![1],
            "the horizontal net is the one the probe must cross"
        );
        assert!(
            router
                .crossing_violations_for_route_with_ports(vertical.net_id, &probe_route, None, None, None, true)
                .expect("the probe route has a centerline")
                .is_empty(),
            "the legality helper stays silent with crossings disabled -- which is why the probe needs the geometric list"
        );
    }

    /// Design note 0013: a route the crossing judgement refuses is taken
    /// back with all it added. The straight simple route of net 2 meets
    /// the diagonal of net 1 at 45 degrees; whatever the call ends with,
    /// the map carries long-straight marks of a route that is kept only.
    #[test]
    fn a_refused_simple_route_leaves_no_long_straight_mark() {
        let grid = GridSpec::new(60, 300, 1.0, 0.0, 0.0).unwrap();
        let mut router = Router::new(
            grid,
            PrimitiveLibraryConfig::new(1.0, 1, 4, 1, true),
            AStarParams {
                max_iterations: 10000,
                heuristic_mode: "distance".to_string(),
                ..AStarParams::default()
            },
            RouterConfig::default(),
        );
        router.crossing_context.set_config(CrossingConfig {
            enabled: true,
            ..CrossingConfig::default()
        });
        commit_centerline(
            &mut router,
            1,
            vec![(10, 130), (50, 170)],
            vec![(10.0, 130.0), (50.0, 170.0)],
        );
        let vertical = NativeRouteJob::new(
            2,
            State::new(30, 0, 2),
            State::new(30, 299, 2),
            Vec::new(),
            Vec::new(),
            None,
            None,
        );
        let mut batch = fresh_repair_batch_state();
        let _ = router.try_plain_normal_route(
            &mut batch,
            &SearchCall::plain(&vertical, fixture_radii(FIXTURE_CLEARANCE_RADIUS_CELLS)),
            false,
        );
        assert!(
            router.last_search_expanded_states > 0,
            "the search runs in the call that refused the simple route"
        );
        if !batch.final_routes.contains_key(&2) {
            let error = batch.attempts.last().and_then(|a| a.error.clone());
            assert!(
                error
                    .as_deref()
                    .is_some_and(|e| e.contains("Illegal realized crossing")),
                "a call that fails after a refused simple route names the refusal: {error:?}"
            );
        }
        let kept: Vec<(i32, i32)> = batch
            .final_routes
            .get(&2)
            .map(|route| route.compressed_waypoints.clone())
            .unwrap_or_default();
        assert_ne!(
            kept,
            vec![(30, 0), (30, 299)],
            "fixture: the straight line through the diagonal must be refused"
        );
        if kept.is_empty() {
            assert_eq!(
                router.obstacle_map.congestion_entries().count(),
                0,
                "no route is kept, so no cell carries a congestion mark"
            );
        }
        for record in &router.long_straight_congestion_records {
            assert!(
                kept.windows(2)
                    .any(|pair| pair[0] == record.start && pair[1] == record.end),
                "a mark of {:?} -> {:?} belongs to no kept route {kept:?}",
                record.start,
                record.end
            );
        }
    }

    #[test]
    fn simple_route_and_describe() {
        let grid = GridSpec::new(20, 20, 0.5, 0.0, 0.0).unwrap();
        let router = Router::new(
            grid,
            PrimitiveLibraryConfig::new(0.5, 1, 4, 2, true),
            AStarParams {
                max_iterations: 10000,
                heuristic_mode: "distance".to_string(),
                ..AStarParams::default()
            },
            RouterConfig::default(),
        );
        assert!(!router.primitives.get_primitives_for_angle(0).is_empty());
    }
}

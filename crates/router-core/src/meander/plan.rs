use std::time::Instant;

use rustc_hash::FxHashSet;

use crate::geometry_realization::GeometryGridSpec;
use crate::meander::geometry::MeanderPlanningMode;
use crate::meander::room::{registered_room, RoomConfig, RoomHolder, RoomReport};
use crate::meander::search::{
    cell_count_in_grid_rect, extract_axis_aligned_straight_runs,
    plan_auto_analytic_meander_for_centerline_contested_last, AutoMeanderConfig,
    AutoMeanderPlanningProfile, AutoMeanderSidePolicy, AutoRouteAnalyticMeanderPlan,
    DenseOccupancyPrefix, MeanderPlace, SparseCellIndex,
};
use crate::obstacle_map::{pack_xy, CellKey, ObstacleMap};

/// One route centerline registered for meander planning.
#[derive(Clone)]
pub struct RegisteredMeanderGeometry {
    /// The route's centerline as (x, y) points in um.
    pub centerline: Vec<(f64, f64)>,
    /// Index into the context's `open_cells` and `open_indices`: the
    /// registered route whose own cells count as free for this geometry.
    pub registered_open_index: usize,
    /// Largest number of U-turns one meander on this geometry may have.
    pub max_bumps: usize,
}

/// What the path-length-matching planner keeps between calls: the
/// registered routes and geometries, the cells reserved by planned
/// meanders, and the two caches over the occupancy.
#[derive(Default)]
pub struct RegisteredPlmContext {
    /// Occupancy of the whole grid, the registered routes included as
    /// blocked. `None` until it is built and after it was invalidated.
    pub base_prefix: Option<DenseOccupancyPrefix>,
    /// Per registered route, the cells that count as free while a meander
    /// is planned on it: the cells only this route occupies, without the
    /// static obstacle cells.
    pub open_cells: Vec<FxHashSet<CellKey>>,
    /// The cells of `open_cells` as one sparse index per route, for
    /// counting them in a rectangle.
    pub open_indices: Vec<SparseCellIndex>,
    /// The cells more than one registered route holds (the keep-out
    /// included), each with the index of every route that holds it, in no
    /// order. No open set has these cells; the room report names their
    /// routes from here and sorts a copy per call, so a registration no
    /// room is read from does not pay for the order.
    pub shared_route_cells: Vec<(CellKey, usize)>,
    /// The registered centerlines; the planning calls name them by index.
    pub geometries: Vec<RegisteredMeanderGeometry>,
    /// Cells reserved for meanders already planned; blocked for every later
    /// plan.
    pub reserved_cells: FxHashSet<CellKey>,
    /// `reserved_cells` as a sparse index. `None` when it has to be rebuilt
    /// from the set.
    pub reserved_index: Option<SparseCellIndex>,
}

impl RegisteredPlmContext {
    /// Drop the occupancy prefix; the next
    /// `ensure_base_prefix_from_obstacle_map` rebuilds it.
    pub fn invalidate_base_prefix(&mut self) {
        self.base_prefix = None;
    }

    /// Build the occupancy prefix from the obstacle map, unless one is
    /// present.
    pub fn ensure_base_prefix_from_obstacle_map(&mut self, obstacle_map: &ObstacleMap) {
        if self.base_prefix.is_none() {
            self.base_prefix = Some(DenseOccupancyPrefix::from_obstacle_map(obstacle_map, None));
        }
    }

    /// Replace the occupancy prefix with that of a `width` x `height` grid
    /// (in cells) in which exactly `keys` are blocked.
    pub fn set_base_prefix_from_keys(
        &mut self,
        width: i32,
        height: i32,
        keys: &FxHashSet<CellKey>,
    ) {
        self.base_prefix = Some(DenseOccupancyPrefix::from_blocked_keys(width, height, keys));
    }

    /// Forget the registered routes and geometries. The reserved cells and
    /// the occupancy prefix stay.
    pub fn clear_registered_routes(&mut self) {
        self.open_cells.clear();
        self.open_indices.clear();
        self.shared_route_cells.clear();
        self.geometries.clear();
    }

    /// Forget the reserved cells and drop their index;
    /// `ensure_reserved_index` rebuilds it.
    pub fn clear_reserved_cells_and_invalidate_index(&mut self) {
        self.reserved_cells.clear();
        self.reserved_index = None;
    }

    /// Drop the index of the reserved cells; the cells stay.
    pub fn invalidate_reserved_index(&mut self) {
        self.reserved_index = None;
    }

    /// Build the index of the reserved cells for a `width` x `height` grid,
    /// unless one is present.
    pub fn ensure_reserved_index(&mut self, width: i32, height: i32) {
        if self.reserved_index.is_none() {
            self.reserved_index = Some(SparseCellIndex::from_cells(
                width,
                height,
                self.reserved_cells.iter().copied(),
            ));
        }
    }

    /// Reserve the given (x, y) cells and add them to the index when one is
    /// present (`width` is the grid width in cells). Returns the number of
    /// cells that were not reserved before.
    pub fn add_reserved_cells(&mut self, cells: &[(i32, i32)], width: i32) -> usize {
        let before = self.reserved_cells.len();
        let packed_cells: Vec<CellKey> = cells.iter().map(|(x, y)| pack_xy(*x, *y)).collect();
        self.reserved_cells.extend(packed_cells.iter().copied());
        let added = self.reserved_cells.len().saturating_sub(before);
        if let Some(index) = self.reserved_index.as_mut() {
            index.insert_cells(width, packed_cells);
        }
        added
    }
}

/// The timings and counters of `AutoMeanderPlanningProfile`, summed over
/// searches. Times are in seconds.
#[derive(Clone, Default)]
pub struct MeanderPlanningProfileTotals {
    /// Time of the whole sweeps.
    pub total_s: f64,
    /// Time extracting the straight runs from the centerlines.
    pub run_extraction_s: f64,
    /// Time computing the footprints of the combs.
    pub footprint_s: f64,
    /// Time finding the free stretches beside the runs.
    pub free_interval_s: f64,
    /// Time checking that the candidate boxes are free.
    pub box_check_s: f64,
    /// Time in the analytic planner.
    pub analytic_plan_s: f64,
    /// Time re-checking the box of a candidate that planned.
    pub replacement_check_s: f64,
    /// Number of combs (numbers of U-turns) tried.
    pub comb_count: usize,
    /// Number of strip checks: a comb beside a run on one side, searched
    /// for free stretches.
    pub run_side_checks: usize,
    /// Number of candidate boxes checked against the occupancy.
    pub box_checks: usize,
    /// Number of calls of the analytic planner.
    pub analytic_plan_calls: usize,
    /// Number of sweep profiles summed here.
    pub plan_calls: usize,
}

impl MeanderPlanningProfileTotals {
    /// Add the profile of one search and count it as one plan call.
    pub fn add(&mut self, profile: &AutoMeanderPlanningProfile) {
        self.total_s += profile.total_s;
        self.run_extraction_s += profile.run_extraction_s;
        self.footprint_s += profile.footprint_s;
        self.free_interval_s += profile.free_interval_s;
        self.box_check_s += profile.box_check_s;
        self.analytic_plan_s += profile.analytic_plan_s;
        self.replacement_check_s += profile.replacement_check_s;
        self.comb_count += profile.comb_count;
        self.run_side_checks += profile.run_side_checks;
        self.box_checks += profile.box_checks;
        self.analytic_plan_calls += profile.analytic_plan_calls;
        self.plan_calls += 1;
    }

    /// Add another sum, its plan calls included.
    pub fn add_totals(&mut self, other: &MeanderPlanningProfileTotals) {
        self.total_s += other.total_s;
        self.run_extraction_s += other.run_extraction_s;
        self.footprint_s += other.footprint_s;
        self.free_interval_s += other.free_interval_s;
        self.box_check_s += other.box_check_s;
        self.analytic_plan_s += other.analytic_plan_s;
        self.replacement_check_s += other.replacement_check_s;
        self.comb_count += other.comb_count;
        self.run_side_checks += other.run_side_checks;
        self.box_checks += other.box_checks;
        self.analytic_plan_calls += other.analytic_plan_calls;
        self.plan_calls += other.plan_calls;
    }
}

/// Timings and counters of the work around the searches: the registered
/// planner's bookkeeping and the conversion of its results for Python.
/// Times are in seconds.
#[derive(Clone, Default)]
pub struct MeanderWrapperProfileTotals {
    /// Time in the search calls, the failed ones included.
    pub planner_call_s: f64,
    /// Time counting the cells of the selected grid rectangles.
    pub selected_rect_cells_s: f64,
    /// Time adding each planned meander's rectangle to the cells blocked
    /// for the following edges of the same candidate.
    pub candidate_reserved_update_s: f64,
    /// Time converting plans to Python objects; filled by the Python
    /// binding.
    pub py_plan_conversion_s: f64,
    /// Time appending the converted plans to their list; filled by the
    /// Python binding.
    pub py_plan_append_s: f64,
    /// Time building the Python result of each candidate; filled by the
    /// Python binding.
    pub py_candidate_result_build_s: f64,
    /// Time building the Python result of the whole call; filled by the
    /// Python binding.
    pub py_result_build_s: f64,
    /// Number of search calls set up: one per edge tried.
    pub extra_blocked_prepare_calls: usize,
    /// Number of cells in the selected grid rectangles, summed.
    pub selected_rect_cell_count: usize,
    /// Number of plans converted to Python objects; filled by the Python
    /// binding.
    pub py_plan_count: usize,
    /// Number of candidate results built for Python; filled by the Python
    /// binding.
    pub candidate_result_count: usize,
}

impl MeanderWrapperProfileTotals {
    /// Add another sum, field by field.
    pub fn add(&mut self, other: &MeanderWrapperProfileTotals) {
        self.planner_call_s += other.planner_call_s;
        self.selected_rect_cells_s += other.selected_rect_cells_s;
        self.candidate_reserved_update_s += other.candidate_reserved_update_s;
        self.py_plan_conversion_s += other.py_plan_conversion_s;
        self.py_plan_append_s += other.py_plan_append_s;
        self.py_candidate_result_build_s += other.py_candidate_result_build_s;
        self.py_result_build_s += other.py_result_build_s;
        self.extra_blocked_prepare_calls += other.extra_blocked_prepare_calls;
        self.selected_rect_cell_count += other.selected_rect_cell_count;
        self.py_plan_count += other.py_plan_count;
        self.candidate_result_count += other.candidate_result_count;
    }
}

/// The meander planned for one edge of a candidate.
pub struct RegisteredRequirementEdgePlan {
    /// The meander the search placed on the edge's centerline.
    pub plan: AutoRouteAnalyticMeanderPlan,
    /// The endpoint inset in um the plan was found with.
    pub endpoint_inset_um: f64,
}

/// What became of one candidate: its edges planned one after another, each
/// planned meander's rectangle blocked for the edges after it.
pub struct RegisteredRequirementCandidateResult {
    /// The candidate's position among the ways asked at the requirement's
    /// turn.
    pub candidate_index: usize,
    /// One plan per edge, in edge order, up to the edge that failed.
    pub plans: Vec<RegisteredRequirementEdgePlan>,
    /// Straight runs considered, summed over the planned edges.
    pub candidate_runs: usize,
    /// Free stretches of run considered, summed over the planned edges.
    pub candidate_intervals: usize,
    /// Attempts rejected because the strip or the box was occupied, summed
    /// over the planned edges.
    pub rejected_box_blocked: usize,
    /// Attempts rejected because the footprint, the strip or the analytic
    /// plan failed, summed over the planned edges.
    pub rejected_planning_failed: usize,
    /// Plans rejected because their length missed the request by more than
    /// 1e-6 um, summed over the planned edges.
    pub rejected_exact_length_mismatch: usize,
    /// Free stretches rejected as shorter than the meander is wide, summed
    /// over the planned edges.
    pub rejected_too_short: usize,
    /// The search profiles of the planned edges, summed.
    pub planner_profile_total: MeanderPlanningProfileTotals,
    /// The bookkeeping profile of this candidate.
    pub wrapper_profile_total: MeanderWrapperProfileTotals,
    /// The error text for the edge that did not plan; `None` when every
    /// edge planned.
    pub failed_reason: Option<String>,
    /// Index of the edge that did not plan; `None` when every edge planned.
    pub failed_edge_index: Option<usize>,
}

impl RegisteredRequirementCandidateResult {
    /// `"planned"` when every edge planned, else `"no_candidate"`.
    pub fn status(&self) -> &'static str {
        if self.failed_reason.is_some() {
            "no_candidate"
        } else {
            "planned"
        }
    }
}

/// The outcome of planning one requirement: the candidates tried and which
/// of them planned.
pub struct RegisteredRequirementResult {
    /// The `candidate_index` of the candidate that planned; `None` when
    /// none did.
    pub selected_candidate_index: Option<usize>,
    /// The candidates tried at the reported endpoint inset, in order;
    /// trying stops at the first one that plans.
    pub candidate_results: Vec<RegisteredRequirementCandidateResult>,
    /// The search profiles of those candidates, summed.
    pub planner_profile_total: MeanderPlanningProfileTotals,
    /// The bookkeeping profiles of those candidates, summed.
    pub wrapper_profile_total: MeanderWrapperProfileTotals,
    /// The endpoint inset in um the reported candidates were tried at: the
    /// one that planned, else the last one tried.
    pub endpoint_inset_um: f64,
    /// The endpoint insets in um tried, in order.
    pub attempted_endpoint_insets_um: Vec<f64>,
    /// The endpoint insets in um the call was given, in the order to try.
    pub endpoint_insets_um: Vec<f64>,
    /// Whether the caller fixed the endpoint inset instead of leaving the
    /// choice to the default list. Passed through for the report; planning
    /// does not read it.
    pub fixed_endpoint_inset: bool,
}

impl RegisteredRequirementResult {
    /// `"planned"` when a candidate was selected, else `"no_candidate"`.
    pub fn status(&self) -> &'static str {
        if self.selected_candidate_index.is_some() {
            "planned"
        } else {
            "no_candidate"
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
fn plan_registered_geometry_sequence_at_endpoint(
    candidate_index: usize,
    geometry_indices: &[usize],
    requested_extra_lengths_um: &[f64],
    registered_geometries: &[RegisteredMeanderGeometry],
    registered_open_cells: &[FxHashSet<CellKey>],
    registered_open_indices: &[SparseCellIndex],
    base_prefix: &DenseOccupancyPrefix,
    reserved_index: Option<&SparseCellIndex>,
    grid: &GeometryGridSpec,
    grid_width: i32,
    grid_height: i32,
    endpoint_inset_um: f64,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
    contested_places: &[Vec<MeanderPlace>],
    call_profile_totals: &mut MeanderPlanningProfileTotals,
) -> Result<RegisteredRequirementCandidateResult, String> {
    if geometry_indices.len() != requested_extra_lengths_um.len() {
        return Err("geometry and requested length inputs must have matching lengths".into());
    }
    let mut candidate_reserved_index = SparseCellIndex::empty(grid_height);
    let mut candidate_reserved_has_cells = false;
    let mut candidate_result = RegisteredRequirementCandidateResult {
        candidate_index,
        plans: Vec::with_capacity(geometry_indices.len()),
        candidate_runs: 0,
        candidate_intervals: 0,
        rejected_box_blocked: 0,
        rejected_planning_failed: 0,
        rejected_exact_length_mismatch: 0,
        rejected_too_short: 0,
        planner_profile_total: MeanderPlanningProfileTotals::default(),
        wrapper_profile_total: MeanderWrapperProfileTotals::default(),
        failed_reason: None,
        failed_edge_index: None,
    };

    for (edge_index, (geometry_index, requested_extra_length_um)) in geometry_indices
        .iter()
        .zip(requested_extra_lengths_um.iter())
        .enumerate()
    {
        let geometry = registered_geometries
            .get(*geometry_index)
            .ok_or_else(|| "registered meander geometry index is out of range".to_string())?;
        let opened_ref = registered_open_cells
            .get(geometry.registered_open_index)
            .ok_or_else(|| "registered meander route index is out of range".to_string())?;
        let opened_index_ref = registered_open_indices
            .get(geometry.registered_open_index)
            .ok_or_else(|| "registered meander route index is out of range".to_string())?;
        candidate_result
            .wrapper_profile_total
            .extra_blocked_prepare_calls += 1;
        let candidate_reserved_index_ref =
            candidate_reserved_has_cells.then_some(&candidate_reserved_index);
        let cfg = AutoMeanderConfig {
            requested_extra_length_um: *requested_extra_length_um,
            min_bend_radius_um: effective_radius_um,
            min_straight_um,
            max_bumps: geometry.max_bumps,
            max_meander_height_um,
            box_depth_um: max_meander_height_um,
            min_segment_length_um,
            endpoint_inset_um,
            clearance_radius_cells,
            side_policy,
            mode,
        };
        let planner_call_start = Instant::now();
        let plan = match plan_auto_analytic_meander_for_centerline_contested_last(
            &geometry.centerline,
            grid,
            base_prefix,
            Some(opened_ref),
            Some(opened_index_ref),
            None,
            reserved_index,
            candidate_reserved_index_ref,
            &cfg,
            contested_places.get(edge_index).map_or(&[], Vec::as_slice),
        ) {
            Ok(plan) => {
                candidate_result.wrapper_profile_total.planner_call_s +=
                    planner_call_start.elapsed().as_secs_f64();
                plan
            }
            Err(err) => {
                candidate_result.wrapper_profile_total.planner_call_s +=
                    planner_call_start.elapsed().as_secs_f64();
                candidate_result.failed_reason = Some(err.to_string());
                candidate_result.failed_edge_index = Some(edge_index);
                break;
            }
        };
        candidate_result.planner_profile_total.add(&plan.profile);
        call_profile_totals.add(&plan.profile);
        candidate_result.candidate_runs += plan.candidate_runs;
        candidate_result.candidate_intervals += plan.candidate_intervals;
        candidate_result.rejected_box_blocked += plan.rejected_box_blocked;
        candidate_result.rejected_planning_failed += plan.rejected_planning_failed;
        candidate_result.rejected_exact_length_mismatch += plan.rejected_exact_length_mismatch;
        candidate_result.rejected_too_short += plan.rejected_too_short;
        let selected_rect_start = Instant::now();
        let selected_rect_cell_count = cell_count_in_grid_rect(plan.selected_grid_rect);
        candidate_result.wrapper_profile_total.selected_rect_cells_s +=
            selected_rect_start.elapsed().as_secs_f64();
        candidate_result
            .wrapper_profile_total
            .selected_rect_cell_count += selected_rect_cell_count;
        let candidate_reserved_update_start = Instant::now();
        candidate_reserved_index.insert_rect(
            plan.selected_grid_rect.min_x,
            plan.selected_grid_rect.max_x,
            plan.selected_grid_rect.min_y,
            plan.selected_grid_rect.max_y,
            grid_width,
        );
        candidate_reserved_has_cells = true;
        candidate_result
            .wrapper_profile_total
            .candidate_reserved_update_s += candidate_reserved_update_start.elapsed().as_secs_f64();
        candidate_result.plans.push(RegisteredRequirementEdgePlan {
            plan,
            endpoint_inset_um,
        });
    }

    Ok(candidate_result)
}

/// A requested length below this, in um, is none: the requirement is met.
pub const EXACT_MEANDER_EPS_UM: f64 = 1.0e-6;

/// One way to meet a requirement: the nets that take the length (the
/// requirement's own net, or nets upstream of it), how much the way may
/// add, and which requirements a comb on these nets serves.
#[derive(Clone, Debug, PartialEq)]
pub struct OrderedWay {
    /// The registered geometries of the way's nets.
    pub geometry_indices: Vec<usize>,
    /// The most the way adds to each of its nets for one requirement, in um.
    pub extra_length_um: f64,
    /// The credit slots of the requirements the way serves.
    pub credit_slots: Vec<usize>,
}

/// One path-length requirement of the ordered pass.
#[derive(Clone, Debug, PartialEq)]
pub struct OrderedRequirement {
    /// What names the requirement's net apart from every other: the last
    /// key of the order, so that no position in a list decides it.
    pub identity: Vec<String>,
    /// The length the requirement misses, in um.
    pub missing_length_um: f64,
    /// The slot the requirement's credit is kept in.
    pub credit_slot: usize,
    /// The registered geometry of the requirement's own net, when it has
    /// one; the room report reads it.
    pub own_geometry_index: Option<usize>,
    /// The ways to meet it, in the order to try.
    pub ways: Vec<OrderedWay>,
}

/// The rules of the ordered pass: those of the search, the endpoint
/// insets to try and the smallest length a comb adds.
#[derive(Clone, Copy, Debug)]
pub struct OrderedPassConfig<'a> {
    /// The grid the centerlines lie on.
    pub grid: &'a GeometryGridSpec,
    /// Width of the grid in cells.
    pub grid_width: i32,
    /// Height of the grid in cells.
    pub grid_height: i32,
    /// The endpoint insets in um, in the order to try.
    pub endpoint_insets_um: &'a [f64],
    /// Whether the caller fixed the endpoint inset; passed through.
    pub fixed_endpoint_inset: bool,
    /// The bend radius of the combs in um.
    pub effective_radius_um: f64,
    /// The shortest straight of a comb in um.
    pub min_straight_um: f64,
    /// The limit on the amplitude in um.
    pub max_meander_height_um: f64,
    /// The shortest run the search considers, in um.
    pub min_segment_length_um: f64,
    /// The clearance around a comb's box in cells.
    pub clearance_radius_cells: i32,
    /// The sides the search may use.
    pub side_policy: AutoMeanderSidePolicy,
    /// The comb model.
    pub mode: MeanderPlanningMode,
    /// The smallest length a comb adds, in um; a request below it is not
    /// planned.
    pub min_insertable_extra_um: f64,
}

/// What became of one requirement in the ordered pass.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OrderedStatus {
    /// Nothing was left to ask: it misses nothing, or an earlier
    /// requirement's comb served it.
    NothingAsked,
    /// The request is below the smallest comb.
    BelowMinimum,
    /// A way planned.
    Planned,
    /// No way planned.
    NoCandidate,
}

/// What the pass asked of one way of a requirement when its turn came.
#[derive(Clone, Debug, PartialEq)]
pub struct OrderedWayRequest {
    /// The total asked of each net of the way, in um: the request plus
    /// what the net carried already.
    pub asked_totals_um: Vec<f64>,
    /// What the requirement is credited when the way plans, in um.
    pub credit_um: f64,
    /// The most a net of the way carried already, in um.
    pub existing_physical_extra_um: f64,
    /// Nothing was left to ask of the way; it was not in the planning.
    pub already_satisfied: bool,
}

/// The outcome of one requirement of the ordered pass.
pub struct OrderedOutcome {
    /// What became of it.
    pub status: OrderedStatus,
    /// The length asked when its turn came, in um.
    pub requested_extra_length_um: f64,
    /// Its slack in um, read before the first comb: the largest, over its
    /// ways, of the smallest margin of one comb on a net over what the way
    /// asks of it.
    pub slack_um: f64,
    /// One entry per way, in the order of the ways; empty unless the
    /// requirement was planned or had no candidate.
    pub way_requests: Vec<OrderedWayRequest>,
    /// The ways that were in the planning, by their index.
    pub asked_way_indices: Vec<usize>,
    /// The way that planned.
    pub selected_way_index: Option<usize>,
    /// The search's account of the ways tried at the last endpoint inset;
    /// a candidate's index counts within `asked_way_indices`. `None` when
    /// nothing was tried.
    pub result: Option<RegisteredRequirementResult>,
}

/// The result of `plan_registered_requirements_in_order`.
pub struct OrderedPassResult {
    /// The requirements by index, in the order the pass took them.
    pub order: Vec<usize>,
    /// One outcome per requirement, in the order they were given.
    pub outcomes: Vec<OrderedOutcome>,
    /// The comb each net carries when the pass ends, by geometry index, in
    /// the order the nets first got one.
    pub plans: Vec<(usize, RegisteredRequirementEdgePlan)>,
    /// The room the slack was read from; `None` when no net was asked.
    pub room: Option<RoomReport>,
}

/// A request that misses the smallest comb by rounding is the smallest
/// comb.
fn normalized_request_um(requested_um: f64, min_insertable_extra_um: f64) -> f64 {
    let minimum = min_insertable_extra_um.max(0.0);
    if requested_um > 0.0
        && requested_um < minimum
        && minimum - requested_um <= EXACT_MEANDER_EPS_UM
    {
        return minimum;
    }
    requested_um
}

/// The state of the ordered pass: what each requirement is credited, what
/// each net carries and the box of its comb.
struct OrderedPass<'a> {
    context: &'a RegisteredPlmContext,
    config: &'a OrderedPassConfig<'a>,
    credit_slot_missing_um: &'a [Option<f64>],
    geometry_identities: &'a [Vec<String>],
    base_prefix: &'a DenseOccupancyPrefix,
    /// One comb's length per geometry, from the room report; 0 for a net
    /// the report does not hold.
    one_comb_um: Vec<f64>,
    credited_um: Vec<f64>,
    carried_um: Vec<f64>,
    /// The comb a net carries, with the position at which it first got one.
    plans: Vec<Option<(usize, RegisteredRequirementEdgePlan)>>,
    planned_nets: usize,
    /// The cells reserved before the pass and the boxes of `plans`.
    reserved: SparseCellIndex,
    /// Per geometry the places of its room report that another net holds,
    /// each with the geometries of the routes that hold it.
    held_places: Vec<Vec<(MeanderPlace, Vec<usize>)>>,
    /// Per geometry the number of requirements not yet taken that have it
    /// in a way.
    waiting: Vec<usize>,
}

impl OrderedPass<'_> {
    fn empty_reserved(&self) -> SparseCellIndex {
        self.context
            .reserved_index
            .clone()
            .unwrap_or_else(|| SparseCellIndex::empty(self.config.grid_height))
    }

    /// The reserved cells without the boxes of the nets `left_out`.
    fn reserved_without(&self, left_out: &[usize]) -> SparseCellIndex {
        let mut index = self.empty_reserved();
        for (geometry_index, plan) in self.plans.iter().enumerate() {
            let Some((_, plan)) = plan else { continue };
            if left_out.contains(&geometry_index) {
                continue;
            }
            let rect = &plan.plan.selected_grid_rect;
            index.insert_rect(
                rect.min_x,
                rect.max_x,
                rect.min_y,
                rect.max_y,
                self.config.grid_width,
            );
        }
        index
    }

    /// What is asked of a requirement when nothing is credited or carried
    /// yet, and of one of its ways.
    fn first_request_um(&self, requirement: &OrderedRequirement) -> f64 {
        normalized_request_um(
            requirement.missing_length_um.max(0.0),
            self.config.min_insertable_extra_um,
        )
    }

    fn way_request_um(&self, way: &OrderedWay, requested_um: f64) -> f64 {
        let remaining = way
            .credit_slots
            .iter()
            .map(|&slot| {
                (self.credit_slot_missing_um[slot].unwrap_or(requested_um) - self.credited_um[slot])
                    .max(0.0)
            })
            .fold(f64::INFINITY, f64::min);
        normalized_request_um(
            way.extra_length_um.min(remaining),
            self.config.min_insertable_extra_um,
        )
    }

    /// The slack of a requirement before the first comb (see
    /// `OrderedOutcome::slack_um`). Without a way it is the need, negated.
    fn slack_um(&self, requirement: &OrderedRequirement) -> f64 {
        let requested_um = self.first_request_um(requirement);
        requirement
            .ways
            .iter()
            .map(|way| {
                let asked_um = self.way_request_um(way, requested_um);
                way.geometry_indices
                    .iter()
                    .map(|&geometry_index| self.one_comb_um[geometry_index] - asked_um)
                    .fold(f64::INFINITY, f64::min)
            })
            .fold(None, |best: Option<f64>, slack| {
                Some(best.map_or(slack, |best| best.max(slack)))
            })
            .unwrap_or(-requested_um)
    }

    /// The nets of a way in the order they are planned: the net with the
    /// least margin of one comb over what is asked of it first, then by
    /// identity, then as the way lists them.
    fn net_order(&self, way: &OrderedWay, asked_totals_um: &[f64]) -> Vec<usize> {
        let mut order: Vec<usize> = (0..way.geometry_indices.len()).collect();
        order.sort_by(|&a, &b| {
            let (ga, gb) = (way.geometry_indices[a], way.geometry_indices[b]);
            let margin = |position: usize, geometry: usize| {
                self.one_comb_um[geometry] - asked_totals_um[position]
            };
            margin(a, ga)
                .total_cmp(&margin(b, gb))
                .then_with(|| self.geometry_identities[ga].cmp(&self.geometry_identities[gb]))
                .then(a.cmp(&b))
        });
        order
    }

    /// The places of the net at `position` of `geometry_indices` that are
    /// contested: held by a net that still waits for a comb, which is a
    /// net in a way of a requirement not yet taken or a later net of the
    /// same way.
    fn contested_places(&self, geometry_indices: &[usize], position: usize) -> Vec<MeanderPlace> {
        let later = &geometry_indices[position + 1..];
        self.held_places[geometry_indices[position]]
            .iter()
            .filter(|(_, holders)| {
                holders
                    .iter()
                    .any(|holder| self.waiting[*holder] > 0 || later.contains(holder))
            })
            .map(|(place, _)| *place)
            .collect()
    }

    /// The requirement is taken now: its nets wait for it no longer.
    fn leave_waiting(&mut self, requirement: &OrderedRequirement) {
        for geometry_index in way_geometries(requirement) {
            self.waiting[geometry_index] -= 1;
        }
    }

    /// Plan the nets of one way at one endpoint inset; the candidate's
    /// plans are in the order of the way's nets when all planned.
    fn plan_way(
        &self,
        candidate_index: usize,
        way: &OrderedWay,
        request: &OrderedWayRequest,
        endpoint_inset_um: f64,
        call_profile_totals: &mut MeanderPlanningProfileTotals,
    ) -> Result<RegisteredRequirementCandidateResult, String> {
        let order = self.net_order(way, &request.asked_totals_um);
        let geometry_indices: Vec<usize> = order
            .iter()
            .map(|&position| way.geometry_indices[position])
            .collect();
        let asked_um: Vec<f64> = order
            .iter()
            .map(|&position| request.asked_totals_um[position])
            .collect();
        // A net that carries a comb is planned for its new total as if
        // that comb were not there: its box is left out.
        let carries = |geometry_index: &usize| self.plans[*geometry_index].is_some();
        let without_own;
        let reserved = if way.geometry_indices.iter().any(carries) {
            without_own = self.reserved_without(&way.geometry_indices);
            &without_own
        } else {
            &self.reserved
        };
        let contested: Vec<Vec<MeanderPlace>> = (0..geometry_indices.len())
            .map(|position| self.contested_places(&geometry_indices, position))
            .collect();
        let config = self.config;
        let mut candidate = plan_registered_geometry_sequence_at_endpoint(
            candidate_index,
            &geometry_indices,
            &asked_um,
            &self.context.geometries,
            &self.context.open_cells,
            &self.context.open_indices,
            self.base_prefix,
            Some(reserved),
            config.grid,
            config.grid_width,
            config.grid_height,
            endpoint_inset_um,
            config.effective_radius_um,
            config.min_straight_um,
            config.max_meander_height_um,
            config.min_segment_length_um,
            config.clearance_radius_cells,
            config.side_policy,
            config.mode,
            &contested,
            call_profile_totals,
        )?;
        if let Some(failed) = candidate.failed_edge_index {
            candidate.failed_edge_index = Some(order[failed]);
        } else {
            let mut by_position: Vec<Option<RegisteredRequirementEdgePlan>> =
                (0..order.len()).map(|_| None).collect();
            for (plan, &position) in candidate.plans.drain(..).zip(order.iter()) {
                by_position[position] = Some(plan);
            }
            candidate.plans = by_position.into_iter().flatten().collect();
        }
        Ok(candidate)
    }

    /// What is asked of each way of a requirement now.
    fn way_requests(
        &self,
        requirement: &OrderedRequirement,
        requested_um: f64,
    ) -> Vec<OrderedWayRequest> {
        requirement
            .ways
            .iter()
            .map(|way| {
                let way_requested_um = self.way_request_um(way, requested_um);
                let already_satisfied = way_requested_um <= EXACT_MEANDER_EPS_UM;
                let carried = |&geometry_index: &usize| self.carried_um[geometry_index];
                OrderedWayRequest {
                    asked_totals_um: way
                        .geometry_indices
                        .iter()
                        .map(|geometry_index| way_requested_um + carried(geometry_index))
                        .collect(),
                    credit_um: if already_satisfied {
                        0.0
                    } else {
                        way_requested_um
                    },
                    existing_physical_extra_um: way
                        .geometry_indices
                        .iter()
                        .map(carried)
                        .fold(0.0, f64::max),
                    already_satisfied,
                }
            })
            .collect()
    }

    /// The ways in order at each endpoint inset; the account of the first
    /// inset at which a way plans, else of the last.
    fn first_planning_way(
        &self,
        requirement: &OrderedRequirement,
        way_requests: &[OrderedWayRequest],
        asked_way_indices: &[usize],
    ) -> Result<Option<RegisteredRequirementResult>, String> {
        let config = self.config;
        let mut attempted_endpoint_insets_um = Vec::with_capacity(config.endpoint_insets_um.len());
        let mut last_result = None;
        if asked_way_indices.is_empty() {
            return Ok(None);
        }
        for &endpoint_inset_um in config.endpoint_insets_um {
            attempted_endpoint_insets_um.push(endpoint_inset_um);
            let mut call_wrapper_profile = MeanderWrapperProfileTotals::default();
            let mut call_profile_totals = MeanderPlanningProfileTotals::default();
            let mut candidate_results = Vec::with_capacity(asked_way_indices.len());
            let mut selected_candidate_index = None;
            for (candidate_index, &way_index) in asked_way_indices.iter().enumerate() {
                let candidate = self.plan_way(
                    candidate_index,
                    &requirement.ways[way_index],
                    &way_requests[way_index],
                    endpoint_inset_um,
                    &mut call_profile_totals,
                )?;
                let planned = candidate.failed_reason.is_none();
                call_wrapper_profile.add(&candidate.wrapper_profile_total);
                candidate_results.push(candidate);
                if planned {
                    selected_candidate_index = Some(candidate_index);
                    break;
                }
            }
            let result = RegisteredRequirementResult {
                selected_candidate_index,
                candidate_results,
                planner_profile_total: call_profile_totals,
                wrapper_profile_total: call_wrapper_profile,
                endpoint_inset_um,
                attempted_endpoint_insets_um: attempted_endpoint_insets_um.clone(),
                endpoint_insets_um: config.endpoint_insets_um.to_vec(),
                fixed_endpoint_inset: config.fixed_endpoint_inset,
            };
            if result.selected_candidate_index.is_some() {
                return Ok(Some(result));
            }
            last_result = Some(result);
        }
        Ok(last_result)
    }

    /// Take the plans of the way that planned: each net carries its new
    /// comb, the box of a comb it carried before is free again, and the
    /// requirements the way serves are credited.
    fn commit(
        &mut self,
        way: &OrderedWay,
        request: &OrderedWayRequest,
        candidate: &RegisteredRequirementCandidateResult,
    ) {
        for (&geometry_index, plan) in way.geometry_indices.iter().zip(candidate.plans.iter()) {
            self.carried_um[geometry_index] = plan.plan.plan.inserted_extra_length_um;
            let position = match self.plans[geometry_index].take() {
                Some((position, _)) => position,
                None => {
                    self.planned_nets += 1;
                    self.planned_nets - 1
                }
            };
            self.plans[geometry_index] = Some((
                position,
                RegisteredRequirementEdgePlan {
                    plan: plan.plan.clone(),
                    endpoint_inset_um: plan.endpoint_inset_um,
                },
            ));
        }
        // The reserved cells are those of the combs the nets carry now: a
        // comb that was replaced leaves no box behind.
        self.reserved = self.reserved_without(&[]);
        for &slot in &way.credit_slots {
            self.credited_um[slot] += request.credit_um;
        }
    }

    /// One requirement, at its turn.
    fn take(
        &mut self,
        requirement: &OrderedRequirement,
        slack_um: f64,
    ) -> Result<OrderedOutcome, String> {
        let min_insertable_um = self.config.min_insertable_extra_um;
        let requested_um = normalized_request_um(
            (requirement.missing_length_um - self.credited_um[requirement.credit_slot]).max(0.0),
            min_insertable_um,
        );
        let mut outcome = OrderedOutcome {
            status: OrderedStatus::NothingAsked,
            requested_extra_length_um: requested_um,
            slack_um,
            way_requests: Vec::new(),
            asked_way_indices: Vec::new(),
            selected_way_index: None,
            result: None,
        };
        if requested_um <= EXACT_MEANDER_EPS_UM {
            return Ok(outcome);
        }
        if requested_um < min_insertable_um {
            outcome.status = OrderedStatus::BelowMinimum;
            return Ok(outcome);
        }
        outcome.status = OrderedStatus::NoCandidate;
        outcome.way_requests = self.way_requests(requirement, requested_um);
        outcome.asked_way_indices = (0..requirement.ways.len())
            .filter(|&way_index| !outcome.way_requests[way_index].already_satisfied)
            .collect();
        outcome.result = self.first_planning_way(
            requirement,
            &outcome.way_requests,
            &outcome.asked_way_indices,
        )?;
        let selected = outcome
            .result
            .as_ref()
            .and_then(|result| result.selected_candidate_index);
        if let (Some(candidate_index), Some(result)) = (selected, outcome.result.as_ref()) {
            let way_index = outcome.asked_way_indices[candidate_index];
            self.commit(
                &requirement.ways[way_index],
                &outcome.way_requests[way_index],
                &result.candidate_results[candidate_index],
            );
            outcome.status = OrderedStatus::Planned;
            outcome.selected_way_index = Some(way_index);
        }
        Ok(outcome)
    }
}

/// The geometries in the ways of a requirement, each once.
fn way_geometries(requirement: &OrderedRequirement) -> Vec<usize> {
    let mut geometries: Vec<usize> = requirement
        .ways
        .iter()
        .flat_map(|way| way.geometry_indices.iter().copied())
        .collect();
    geometries.sort_unstable();
    geometries.dedup();
    geometries
}

/// Per geometry the places of the room report that a route of another
/// registered geometry holds (it ends the free depth or keeps the comb
/// from being deeper), each with those geometries.
fn held_places(
    context: &RegisteredPlmContext,
    room: Option<&RoomReport>,
    min_segment_length_um: f64,
) -> Vec<Vec<(MeanderPlace, Vec<usize>)>> {
    let mut held = vec![Vec::new(); context.geometries.len()];
    for net in room.iter().flat_map(|room| room.nets.iter()) {
        let runs = extract_axis_aligned_straight_runs(
            &context.geometries[net.geometry_index].centerline,
            min_segment_length_um,
        );
        for strip in &net.strips {
            let Some(run) = runs.iter().find(|run| run.start == strip.run_start_um) else {
                continue;
            };
            let mut holders: Vec<usize> = strip
                .free_depth_holders
                .iter()
                .chain(strip.comb_holders.iter())
                .filter_map(|holder| match holder {
                    RoomHolder::Route(route) => Some(*route),
                    _ => None,
                })
                .flat_map(|route| {
                    context
                        .geometries
                        .iter()
                        .enumerate()
                        .filter(move |(_, geometry)| geometry.registered_open_index == route)
                        .map(|(geometry_index, _)| geometry_index)
                })
                .filter(|&geometry_index| geometry_index != net.geometry_index)
                .collect();
            holders.sort_unstable();
            holders.dedup();
            if !holders.is_empty() {
                held[net.geometry_index].push(((run.start_index, strip.side), holders));
            }
        }
    }
    held
}

/// The checks of the ordered pass's inputs.
fn check_ordered_inputs(
    context: &RegisteredPlmContext,
    requirements: &[OrderedRequirement],
    credit_slot_missing_um: &[Option<f64>],
    geometry_identities: &[Vec<String>],
    config: &OrderedPassConfig<'_>,
) -> Result<(), String> {
    if config.endpoint_insets_um.is_empty() {
        return Err("endpoint_insets_um must not be empty".into());
    }
    if config
        .endpoint_insets_um
        .iter()
        .any(|value| !value.is_finite() || *value < 0.0)
    {
        return Err("endpoint_insets_um values must be finite and >= 0".into());
    }
    if config.min_straight_um < 0.0 {
        return Err("min_straight_um must be >= 0".into());
    }
    if config.max_meander_height_um <= 0.0 {
        return Err("max_meander_height_um must be > 0".into());
    }
    if config.min_segment_length_um <= 0.0 {
        return Err("min_segment_length_um must be > 0".into());
    }
    if config.clearance_radius_cells < 0 {
        return Err("clearance_radius_cells must be >= 0".into());
    }
    if !config.min_insertable_extra_um.is_finite() || config.min_insertable_extra_um < 0.0 {
        return Err("min_insertable_extra_um must be finite and >= 0".into());
    }
    if geometry_identities.len() != context.geometries.len() {
        return Err("one identity per registered geometry is needed".into());
    }
    let geometry_count = context.geometries.len();
    let slot_count = credit_slot_missing_um.len();
    for requirement in requirements {
        if !requirement.missing_length_um.is_finite() {
            return Err("a requirement's missing length must be finite".into());
        }
        if requirement.credit_slot >= slot_count {
            return Err("a requirement's credit slot is out of range".into());
        }
        if requirement
            .own_geometry_index
            .is_some_and(|index| index >= geometry_count)
        {
            return Err("registered meander geometry index is out of range".into());
        }
        for way in &requirement.ways {
            if way.geometry_indices.is_empty() {
                return Err("a way must name at least one net".into());
            }
            if way.credit_slots.is_empty() {
                return Err("a way must serve at least one requirement".into());
            }
            if !way.extra_length_um.is_finite() {
                return Err("a way's extra length must be finite".into());
            }
            if way
                .geometry_indices
                .iter()
                .any(|&index| index >= geometry_count)
            {
                return Err("registered meander geometry index is out of range".into());
            }
            if way.credit_slots.iter().any(|&slot| slot >= slot_count) {
                return Err("a way's credit slot is out of range".into());
            }
            let mut nets = way.geometry_indices.clone();
            nets.sort_unstable();
            nets.dedup();
            if nets.len() != way.geometry_indices.len() {
                return Err("a way must name each net once".into());
            }
        }
    }
    Ok(())
}

/// The nets the room is read for: per requirement that misses length, in
/// the order given, its own net and the nets of its ways; each once.
fn room_geometry_indices(requirements: &[OrderedRequirement]) -> Vec<usize> {
    let mut indices: Vec<usize> = Vec::new();
    let mut note = |index: usize| {
        if !indices.contains(&index) {
            indices.push(index);
        }
    };
    for requirement in requirements {
        if requirement.missing_length_um <= EXACT_MEANDER_EPS_UM {
            continue;
        }
        if let Some(own) = requirement.own_geometry_index {
            note(own);
        }
        for way in &requirement.ways {
            way.geometry_indices.iter().copied().for_each(&mut note);
        }
    }
    indices
}

/// Plan every requirement in one pass, the tightest first.
///
/// The room of every net that may take length is read once, before any
/// comb (`registered_room`). The slack of a requirement is what one comb
/// adds to a net less what is asked of it, the smallest over the nets of a
/// way and the largest over the requirement's ways. The requirements are
/// taken by slack, the smallest first (a negative one included); equal
/// slack by the larger length missed, then by `identity`, then by their
/// place in `requirements`, which decides only between two requirements
/// that agree in all three. The order of the list has no other part.
///
/// At its turn a requirement asks what it still misses (an earlier comb on
/// a way it shares is credited to it, `credit_slot_missing_um` holding
/// what each slot misses in all, `None` for a slot that is no
/// requirement's). Its ways are tried in their order at each endpoint
/// inset, and the first way whose nets all plan is taken; each requirement
/// ends at its own inset. The box of a planned comb is reserved at once
/// for everything after it. A net that carries a comb and is asked for
/// more is planned for the total with its own box left out; when the way
/// plans, the old box is free again, and when it does not, nothing has
/// changed. A net carries one comb throughout.
///
/// A place of a net (a straight and a side) whose strip the room report
/// shows as held by another net that still waits for a comb is contested:
/// the search tries it after the net's other places of the same number of
/// U-turns. A net waits while it stands in a way of a requirement not yet
/// taken, or later in the way that is being planned.
///
/// Nothing of `context` is changed: the reservations of the pass are its
/// own, on top of the cells reserved before it.
pub fn plan_registered_requirements_in_order(
    context: &RegisteredPlmContext,
    requirements: &[OrderedRequirement],
    credit_slot_missing_um: &[Option<f64>],
    geometry_identities: &[Vec<String>],
    config: &OrderedPassConfig<'_>,
) -> Result<OrderedPassResult, String> {
    check_ordered_inputs(
        context,
        requirements,
        credit_slot_missing_um,
        geometry_identities,
        config,
    )?;
    let base_prefix = context
        .base_prefix
        .as_ref()
        .ok_or_else(|| "the meander occupancy is not built".to_string())?;
    let room_indices = room_geometry_indices(requirements);
    let room = if room_indices.is_empty() {
        None
    } else {
        let room_config = RoomConfig {
            bend_radius_um: config.effective_radius_um,
            min_straight_um: config.min_straight_um,
            max_meander_height_um: config.max_meander_height_um,
            min_segment_length_um: config.min_segment_length_um,
            endpoint_inset_um: config
                .endpoint_insets_um
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min),
            clearance_radius_cells: config.clearance_radius_cells,
            side_policy: config.side_policy,
            mode: config.mode,
        };
        Some(registered_room(
            context,
            &room_indices,
            config.grid,
            &room_config,
        )?)
    };
    let geometry_count = context.geometries.len();
    let mut one_comb_um = vec![0.0; geometry_count];
    for net in room.iter().flat_map(|room| room.nets.iter()) {
        one_comb_um[net.geometry_index] =
            net.largest_within_limit().map_or(0.0, |comb| comb.extra_um);
    }
    let mut pass = OrderedPass {
        context,
        config,
        credit_slot_missing_um,
        geometry_identities,
        base_prefix,
        one_comb_um,
        credited_um: vec![0.0; credit_slot_missing_um.len()],
        carried_um: vec![0.0; geometry_count],
        plans: (0..geometry_count).map(|_| None).collect(),
        planned_nets: 0,
        reserved: SparseCellIndex::empty(config.grid_height),
        held_places: held_places(context, room.as_ref(), config.min_segment_length_um),
        waiting: vec![0; geometry_count],
    };
    pass.reserved = pass.empty_reserved();
    for requirement in requirements {
        for geometry_index in way_geometries(requirement) {
            pass.waiting[geometry_index] += 1;
        }
    }

    let slack_um: Vec<f64> = requirements
        .iter()
        .map(|requirement| pass.slack_um(requirement))
        .collect();
    let mut order: Vec<usize> = (0..requirements.len()).collect();
    order.sort_by(|&a, &b| {
        slack_um[a]
            .total_cmp(&slack_um[b])
            .then_with(|| {
                requirements[b]
                    .missing_length_um
                    .total_cmp(&requirements[a].missing_length_um)
            })
            .then_with(|| requirements[a].identity.cmp(&requirements[b].identity))
            .then(a.cmp(&b))
    });

    let mut outcomes: Vec<Option<OrderedOutcome>> = (0..requirements.len()).map(|_| None).collect();
    for &index in &order {
        pass.leave_waiting(&requirements[index]);
        outcomes[index] = Some(pass.take(&requirements[index], slack_um[index])?);
    }
    let mut plans: Vec<(usize, usize, RegisteredRequirementEdgePlan)> = pass
        .plans
        .into_iter()
        .enumerate()
        .filter_map(|(geometry_index, plan)| {
            plan.map(|(position, plan)| (position, geometry_index, plan))
        })
        .collect();
    plans.sort_by_key(|(position, ..)| *position);
    Ok(OrderedPassResult {
        order,
        outcomes: outcomes.into_iter().flatten().collect(),
        plans: plans
            .into_iter()
            .map(|(_, geometry_index, plan)| (geometry_index, plan))
            .collect(),
        room,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::{
        build_registered_open_indices, build_registered_open_sets, collect_meander_route_cell_sets,
        MeanderRegistrationProfile, RegisteredOpenSets,
    };
    use crate::meander::geometry::MeanderSide;
    use crate::obstacle_map::unpack_xy;

    const SIZE: i32 = 200;
    const RADIUS_UM: f64 = 1.0;
    const MAX_BUMPS: usize = 29;

    fn grid() -> GeometryGridSpec {
        GeometryGridSpec::new(1.0, 0.0, 0.0).expect("a valid grid")
    }

    /// A context registered the way the binding registers one: each route
    /// runs in +x along a row of cells, from column `first` to column
    /// `last`, with a keep-out of one cell; `obstacle_rows` are blocked
    /// over the whole width.
    fn registered(routes: &[(i32, i32, i32)], obstacle_rows: &[i32]) -> RegisteredPlmContext {
        let mut map = ObstacleMap::new(SIZE, SIZE);
        let mut base_static: FxHashSet<CellKey> = FxHashSet::default();
        for &y in obstacle_rows {
            for x in 0..SIZE {
                map.add_static_cell(x, y);
                base_static.insert(pack_xy(x, y));
            }
        }
        let cells: Vec<Vec<(i32, i32)>> = routes
            .iter()
            .map(|&(row, first, last)| (first..=last).map(|x| (x, row)).collect())
            .collect();
        let mut profile = MeanderRegistrationProfile::default();
        let (sets, refcounts, union) = collect_meander_route_cell_sets(
            cells.iter().map(Vec::as_slice),
            1,
            SIZE,
            SIZE,
            &mut profile,
        );
        let RegisteredOpenSets {
            open_cells,
            shared_route_cells,
            ..
        } = build_registered_open_sets(sets, &refcounts, &base_static, &mut profile);
        for key in union {
            let (x, y) = unpack_xy(key);
            map.add_static_cell(x, y);
        }
        let base_prefix = DenseOccupancyPrefix::from_obstacle_map(&map, None);
        let open_indices = build_registered_open_indices(&base_prefix, &open_cells);
        let geometries = routes
            .iter()
            .enumerate()
            .map(|(index, &(row, first, last))| RegisteredMeanderGeometry {
                centerline: vec![
                    (f64::from(first) + 0.5, f64::from(row) + 0.5),
                    (f64::from(last) + 0.5, f64::from(row) + 0.5),
                ],
                registered_open_index: index,
                max_bumps: MAX_BUMPS,
            })
            .collect();
        let mut context = RegisteredPlmContext {
            base_prefix: Some(base_prefix),
            open_cells,
            open_indices,
            shared_route_cells,
            geometries,
            ..RegisteredPlmContext::default()
        };
        context.ensure_reserved_index(SIZE, SIZE);
        context
    }

    fn config<'a>(
        grid: &'a GeometryGridSpec,
        endpoint_insets_um: &'a [f64],
    ) -> OrderedPassConfig<'a> {
        OrderedPassConfig {
            grid,
            grid_width: SIZE,
            grid_height: SIZE,
            endpoint_insets_um,
            fixed_endpoint_inset: false,
            effective_radius_um: RADIUS_UM,
            min_straight_um: 0.5,
            max_meander_height_um: 20.0,
            min_segment_length_um: 1.0,
            clearance_radius_cells: 0,
            side_policy: AutoMeanderSidePolicy::Both,
            mode: MeanderPlanningMode::FillBoxMultiBump,
            min_insertable_extra_um: 1.0,
        }
    }

    /// A requirement of `missing_um` on its own net `geometry_index`, named
    /// `name`, with the one way of a comb on that net.
    fn on_its_own_net(name: &str, geometry_index: usize, missing_um: f64) -> OrderedRequirement {
        OrderedRequirement {
            identity: vec![name.to_string()],
            missing_length_um: missing_um,
            credit_slot: geometry_index,
            own_geometry_index: Some(geometry_index),
            ways: vec![OrderedWay {
                geometry_indices: vec![geometry_index],
                extra_length_um: missing_um,
                credit_slots: vec![geometry_index],
            }],
        }
    }

    fn identities(count: usize) -> Vec<Vec<String>> {
        (0..count)
            .map(|index| vec![format!("net_{index}")])
            .collect()
    }

    fn slots(requirements: &[OrderedRequirement]) -> Vec<Option<f64>> {
        let count = requirements
            .iter()
            .map(|requirement| requirement.credit_slot + 1)
            .max()
            .unwrap_or(0);
        let mut missing = vec![None; count];
        for requirement in requirements {
            missing[requirement.credit_slot] = Some(requirement.missing_length_um);
        }
        missing
    }

    fn run(
        context: &RegisteredPlmContext,
        requirements: &[OrderedRequirement],
        endpoint_insets_um: &[f64],
    ) -> OrderedPassResult {
        let grid = grid();
        plan_registered_requirements_in_order(
            context,
            requirements,
            &slots(requirements),
            &identities(context.geometries.len()),
            &config(&grid, endpoint_insets_um),
        )
        .expect("a request the pass can read")
    }

    fn plan_of(
        result: &OrderedPassResult,
        geometry_index: usize,
    ) -> &RegisteredRequirementEdgePlan {
        result
            .plans
            .iter()
            .find(|(index, _)| *index == geometry_index)
            .map(|(_, plan)| plan)
            .expect("the net carries a comb")
    }

    /// Two nets, one gap (the pattern of the eighth yardstick case). The
    /// lower net has the gap on its left and a shallower strip on its
    /// right; the upper net has the gap alone, a wall stands on its other
    /// side. Each needs more than half of what the gap takes. The lower
    /// net is given first and would take the gap with its fewest U-turns;
    /// the upper one then has no place. The pass takes the upper net
    /// first, because one comb leaves it less over what it needs, and the
    /// lower net goes to its other side.
    #[test]
    fn of_two_nets_that_want_one_gap_the_tighter_is_planned_first() {
        let context = registered(&[(100, 20, 80), (108, 20, 80)], &[94, 111]);
        let probe = run(&context, &[], &[0.0]);
        assert!(probe.room.is_none());
        let gap_um = {
            let ask = [on_its_own_net("upper", 1, 1.0)];
            let room = run(&context, &ask, &[0.0]).room.expect("the room was read");
            room.nets[0]
                .largest_within_limit()
                .expect("the gap takes a comb")
                .extra_um
        };
        let requirements = [
            on_its_own_net("lower", 0, 0.55 * gap_um),
            on_its_own_net("upper", 1, 0.8 * gap_um),
        ];
        let result = run(&context, &requirements, &[0.0]);

        assert_eq!(result.order, vec![1, 0]);
        assert!(result.outcomes[1].slack_um < result.outcomes[0].slack_um);
        assert_eq!(result.outcomes[0].status, OrderedStatus::Planned);
        assert_eq!(result.outcomes[1].status, OrderedStatus::Planned);
        assert_eq!(plan_of(&result, 1).plan.plan.side, MeanderSide::Right);
        assert_eq!(plan_of(&result, 0).plan.plan.side, MeanderSide::Right);
        // the lower net alone takes the gap: that is the place the pass kept free
        let alone = run(&context, &requirements[..1], &[0.0]);
        assert_eq!(plan_of(&alone, 0).plan.plan.side, MeanderSide::Left);
    }

    /// The same gap, and the lower net now has as much room on its other
    /// side and needs more than the upper one: one comb leaves it less
    /// over, so it is taken first. Its fewest U-turns fit on both sides,
    /// and the left, the gap, comes first in the search's order. The gap
    /// is held by the upper net, which still waits for a comb: the place
    /// is tried last, the lower net goes to its other side and the upper
    /// one has the gap.
    #[test]
    fn a_place_held_by_a_net_that_still_waits_is_tried_last() {
        let context = registered(&[(100, 20, 80), (108, 20, 80)], &[93, 111]);
        let room = run(&context, &[on_its_own_net("upper", 1, 1.0)], &[0.0])
            .room
            .expect("the room was read");
        let gap_um = room.nets[0]
            .largest_within_limit()
            .expect("the gap takes a comb")
            .extra_um;
        let requirements = [
            on_its_own_net("lower", 0, 0.8 * gap_um),
            on_its_own_net("upper", 1, 0.55 * gap_um),
        ];
        let result = run(&context, &requirements, &[0.0]);

        assert_eq!(result.order, vec![0, 1]);
        assert_eq!(result.outcomes[0].status, OrderedStatus::Planned);
        assert_eq!(result.outcomes[1].status, OrderedStatus::Planned);
        assert_eq!(plan_of(&result, 0).plan.plan.side, MeanderSide::Right);
        assert_eq!(plan_of(&result, 1).plan.plan.side, MeanderSide::Right);
        // no net waits when the lower one is asked alone: it takes the gap
        let alone = run(&context, &requirements[..1], &[0.0]);
        assert_eq!(plan_of(&alone, 0).plan.plan.side, MeanderSide::Left);
    }

    /// Equal slack and equal need: the identity decides, wherever the
    /// requirement stands in the list.
    #[test]
    fn requirements_of_equal_slack_are_taken_by_their_identity() {
        let context = registered(&[(40, 20, 80), (120, 20, 80)], &[]);
        let b = on_its_own_net("b", 0, 12.0);
        let a = on_its_own_net("a", 1, 12.0);
        let listed = run(&context, &[b.clone(), a.clone()], &[0.0]);
        let turned = run(&context, &[a, b], &[0.0]);

        assert_eq!(listed.outcomes[0].slack_um, listed.outcomes[1].slack_um);
        assert_eq!(listed.order, vec![1, 0]);
        assert_eq!(turned.order, vec![0, 1]);
    }

    /// A net two requirements draw on carries one comb of the total. The
    /// second is planned with the first comb's box left out: the two fit
    /// the run only one at a time.
    #[test]
    fn a_net_asked_twice_carries_one_comb_of_the_total() {
        let context = registered(&[(100, 20, 80), (150, 20, 80)], &[]);
        let way = |extra_um: f64, slot: usize| OrderedWay {
            geometry_indices: vec![0],
            extra_length_um: extra_um,
            credit_slots: vec![slot],
        };
        let requirement = |name: &str, missing_um: f64, slot: usize| OrderedRequirement {
            identity: vec![name.to_string()],
            missing_length_um: missing_um,
            credit_slot: slot,
            own_geometry_index: Some(0),
            ways: vec![way(missing_um, slot)],
        };
        let room = run(&context, &[requirement("probe", 1.0, 0)], &[0.0])
            .room
            .expect("the room was read");
        let one_comb_um = room.nets[0]
            .largest_within_limit()
            .expect("the net takes a comb")
            .extra_um;
        let (first_um, second_um) = (0.5 * one_comb_um, 0.4 * one_comb_um);
        let requirements = [
            requirement("first", first_um, 0),
            requirement("second", second_um, 1),
        ];
        let result = run(&context, &requirements, &[0.0]);

        assert_eq!(result.order, vec![0, 1]);
        assert_eq!(result.outcomes[1].status, OrderedStatus::Planned);
        let request = &result.outcomes[1].way_requests[0];
        assert!((request.existing_physical_extra_um - first_um).abs() <= 1.0e-6);
        assert!((request.asked_totals_um[0] - (first_um + second_um)).abs() <= 1.0e-6);
        assert_eq!(result.plans.len(), 1);
        let total_um = plan_of(&result, 0).plan.plan.inserted_extra_length_um;
        assert!((total_um - (first_um + second_um)).abs() <= 1.0e-6);
        // its box is that of the net asked for the total at once: nothing
        // of the first comb's box is left in its way
        let at_once = run(
            &context,
            &[requirement("all", first_um + second_um, 0)],
            &[0.0],
        );
        let first_alone = run(&context, &requirements[..1], &[0.0]);
        let box_of = |result: &OrderedPassResult| plan_of(result, 0).plan.selected_grid_rect;
        assert_eq!(box_of(&result), box_of(&at_once));
        assert_ne!(box_of(&result), box_of(&first_alone));

        // a total the net does not take leaves the first comb as it was
        let too_much = [
            requirement("first", first_um, 0),
            requirement("second", 0.45 * one_comb_um, 1),
            requirement("third", 0.4 * one_comb_um, 2),
        ];
        let kept = run(&context, &too_much, &[0.0]);
        assert_eq!(kept.outcomes[2].status, OrderedStatus::NoCandidate);
        let kept_um = plan_of(&kept, 0).plan.plan.inserted_extra_length_um;
        assert!((kept_um - 0.95 * one_comb_um).abs() <= 1.0e-6);
    }

    /// The ways of a requirement are asked in their order: the first net
    /// stands between two walls and takes no comb, the second takes it.
    #[test]
    fn a_second_way_is_tried_when_the_first_does_not_plan() {
        let context = registered(&[(100, 20, 80), (150, 20, 80)], &[98, 102]);
        let on = |geometry_index: usize| OrderedWay {
            geometry_indices: vec![geometry_index],
            extra_length_um: 12.0,
            credit_slots: vec![0],
        };
        let requirement = OrderedRequirement {
            ways: vec![on(0), on(1)],
            ..on_its_own_net("walled", 0, 12.0)
        };
        let result = run(&context, &[requirement], &[0.0]);

        assert_eq!(result.outcomes[0].status, OrderedStatus::Planned);
        assert_eq!(result.outcomes[0].asked_way_indices, vec![0, 1]);
        assert_eq!(result.outcomes[0].selected_way_index, Some(1));
        let tried = &result.outcomes[0].result.as_ref().expect("ways were tried");
        assert_eq!(tried.candidate_results.len(), 2);
        assert!(tried.candidate_results[0].failed_reason.is_some());
        assert_eq!(result.plans.len(), 1);
        assert_eq!(result.plans[0].0, 1);
    }

    /// The nets of one way are kept clear of each other: two nets with the
    /// one gap between them, each asked for most of what the gap takes.
    /// Either takes it alone; as one bundle the second finds the first
    /// one's box there, and the way does not plan.
    #[test]
    fn the_nets_of_one_way_do_not_share_a_box() {
        let context = registered(&[(100, 20, 80), (108, 20, 80)], &[97, 111]);
        let room = run(&context, &[on_its_own_net("upper", 1, 1.0)], &[0.0])
            .room
            .expect("the room was read");
        let ask_um = 0.8
            * room.nets[0]
                .largest_within_limit()
                .expect("the gap takes a comb")
                .extra_um;
        for net in [0, 1] {
            let alone = run(&context, &[on_its_own_net("alone", net, ask_um)], &[0.0]);
            assert_eq!(alone.outcomes[0].status, OrderedStatus::Planned);
        }
        let bundle = OrderedRequirement {
            identity: vec!["behind".to_string()],
            missing_length_um: ask_um,
            credit_slot: 0,
            own_geometry_index: None,
            ways: vec![OrderedWay {
                geometry_indices: vec![0, 1],
                extra_length_um: ask_um,
                credit_slots: vec![0],
            }],
        };
        let result = run(&context, &[bundle], &[0.0]);

        assert_eq!(result.outcomes[0].status, OrderedStatus::NoCandidate);
        let tried = &result.outcomes[0]
            .result
            .as_ref()
            .expect("the way was tried");
        assert_eq!(tried.candidate_results[0].plans.len(), 1);
        assert!(tried.candidate_results[0].failed_edge_index.is_some());
        assert!(result.plans.is_empty());
    }

    /// A way that serves two requirements is planned once; the second
    /// requirement has nothing left to ask.
    #[test]
    fn a_way_that_serves_two_requirements_is_credited_to_both() {
        let context = registered(&[(40, 20, 80), (100, 20, 80), (160, 20, 80)], &[]);
        let shared = OrderedWay {
            geometry_indices: vec![2],
            extra_length_um: 12.0,
            credit_slots: vec![0, 1],
        };
        let requirement = |name: &str, net: usize| OrderedRequirement {
            ways: vec![
                shared.clone(),
                on_its_own_net(name, net, 12.0).ways.remove(0),
            ],
            ..on_its_own_net(name, net, 12.0)
        };
        let result = run(
            &context,
            &[requirement("a", 0), requirement("b", 1)],
            &[0.0],
        );

        assert_eq!(result.outcomes[0].status, OrderedStatus::Planned);
        assert_eq!(result.outcomes[0].selected_way_index, Some(0));
        assert_eq!(result.outcomes[1].status, OrderedStatus::NothingAsked);
        assert_eq!(result.plans.len(), 1);
        assert_eq!(result.plans[0].0, 2);
    }

    /// Each requirement ends at its own endpoint inset: the long run at
    /// the first, the short run at the one it needs. (The final sequence
    /// this pass replaces planned all nets at one inset and tried them one
    /// by one when that failed.)
    #[test]
    fn each_requirement_takes_its_own_endpoint_inset() {
        let context = registered(&[(40, 20, 80), (120, 20, 32)], &[]);
        let requirements = [
            on_its_own_net("long", 0, 12.0),
            on_its_own_net("short", 1, 12.0),
        ];
        let result = run(&context, &requirements, &[10.0, 0.0]);

        assert_eq!(result.outcomes[0].status, OrderedStatus::Planned);
        assert_eq!(result.outcomes[1].status, OrderedStatus::Planned);
        assert_eq!(plan_of(&result, 0).endpoint_inset_um, 10.0);
        assert_eq!(plan_of(&result, 1).endpoint_inset_um, 0.0);
    }

    #[test]
    fn a_request_below_the_smallest_comb_and_one_without_a_way_are_not_planned() {
        let context = registered(&[(40, 20, 80)], &[]);
        let no_way = OrderedRequirement {
            ways: Vec::new(),
            ..on_its_own_net("no_way", 0, 12.0)
        };
        let no_way = OrderedRequirement {
            credit_slot: 1,
            ..no_way
        };
        let requirements = [on_its_own_net("small", 0, 0.5), no_way];
        let result = plan_registered_requirements_in_order(
            &context,
            &requirements,
            &[Some(0.5), Some(12.0)],
            &identities(1),
            &config(&grid(), &[0.0]),
        )
        .expect("a request the pass can read");

        assert_eq!(result.outcomes[0].status, OrderedStatus::BelowMinimum);
        assert_eq!(result.outcomes[1].status, OrderedStatus::NoCandidate);
        assert!(result.outcomes[1].result.is_none());
        assert_eq!(result.outcomes[1].slack_um, -12.0);
        assert!(result.plans.is_empty());
    }

    #[test]
    fn the_pass_refuses_a_request_it_cannot_read() {
        let context = registered(&[(40, 20, 80)], &[]);
        let grid = grid();
        let call = |requirements: &[OrderedRequirement], insets: &[f64]| {
            plan_registered_requirements_in_order(
                &context,
                requirements,
                &[Some(12.0)],
                &identities(1),
                &config(&grid, insets),
            )
            .map(|_| ())
        };
        let good = on_its_own_net("a", 0, 12.0);
        let with_way = |way: OrderedWay| OrderedRequirement {
            ways: vec![way],
            ..good.clone()
        };
        let way = good.ways[0].clone();
        assert_eq!(
            call(std::slice::from_ref(&good), &[]),
            Err("endpoint_insets_um must not be empty".to_string())
        );
        assert_eq!(
            call(
                &[with_way(OrderedWay {
                    geometry_indices: vec![1],
                    ..way.clone()
                })],
                &[0.0]
            ),
            Err("registered meander geometry index is out of range".to_string())
        );
        assert_eq!(
            call(
                &[with_way(OrderedWay {
                    geometry_indices: vec![0, 0],
                    ..way.clone()
                })],
                &[0.0]
            ),
            Err("a way must name each net once".to_string())
        );
        assert_eq!(
            call(
                &[with_way(OrderedWay {
                    credit_slots: vec![3],
                    ..way
                })],
                &[0.0]
            ),
            Err("a way's credit slot is out of range".to_string())
        );
    }
}

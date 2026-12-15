use std::time::Instant;

use rustc_hash::FxHashSet;

use crate::geometry_realization::GeometryGridSpec;
use crate::meander::geometry::MeanderPlanningMode;
use crate::meander::search::{
    cell_count_in_grid_rect, plan_auto_analytic_meander_for_centerline_depth_sweep_with_prefix,
    AutoMeanderConfig, AutoMeanderPlanningProfile, AutoMeanderSidePolicy,
    AutoRouteAnalyticMeanderPlan, DenseOccupancyPrefix, SparseCellIndex,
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

    /// Forget the reserved cells and leave an empty index for a grid of
    /// `grid_height` rows.
    pub fn clear_reserved_cells(&mut self, grid_height: i32) {
        self.reserved_cells.clear();
        self.reserved_index = Some(SparseCellIndex::empty(grid_height));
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

    /// Reserve every cell of the inclusive rectangle and add it to the
    /// index when one is present (`width` is the grid width in cells).
    /// Returns the number of cells that were not reserved before.
    pub fn add_reserved_grid_rect(
        &mut self,
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
        width: i32,
    ) -> usize {
        let before = self.reserved_cells.len();
        for x in min_x..=max_x {
            for y in min_y..=max_y {
                self.reserved_cells.insert(pack_xy(x, y));
            }
        }
        let added = self.reserved_cells.len().saturating_sub(before);
        if let Some(index) = self.reserved_index.as_mut() {
            index.insert_rect(min_x, max_x, min_y, max_y, width);
        }
        added
    }
}

/// The timings and counters of `AutoMeanderPlanningProfile`, summed over
/// depth sweeps. Times are in seconds.
#[derive(Clone, Default)]
pub struct MeanderPlanningProfileTotals {
    /// Time of the whole sweeps.
    pub total_s: f64,
    /// Time extracting the straight runs from the centerlines.
    pub run_extraction_s: f64,
    /// Time computing the meander footprint for each box depth.
    pub footprint_s: f64,
    /// Time finding the free stretches beside the runs.
    pub free_interval_s: f64,
    /// Time checking that the candidate boxes are free.
    pub box_check_s: f64,
    /// Time in the analytic planner.
    pub analytic_plan_s: f64,
    /// Time re-checking the box of a candidate that planned.
    pub replacement_check_s: f64,
    /// Number of box depths tried.
    pub depth_count: usize,
    /// Number of (run, side) pairs searched for free stretches.
    pub run_side_checks: usize,
    /// Number of candidate boxes checked against the occupancy.
    pub box_checks: usize,
    /// Number of calls of the analytic planner.
    pub analytic_plan_calls: usize,
    /// Number of sweep profiles summed here.
    pub plan_calls: usize,
}

impl MeanderPlanningProfileTotals {
    /// Add the profile of one depth sweep and count it as one plan call.
    pub fn add(&mut self, profile: &AutoMeanderPlanningProfile) {
        self.total_s += profile.total_s;
        self.run_extraction_s += profile.run_extraction_s;
        self.footprint_s += profile.footprint_s;
        self.free_interval_s += profile.free_interval_s;
        self.box_check_s += profile.box_check_s;
        self.analytic_plan_s += profile.analytic_plan_s;
        self.replacement_check_s += profile.replacement_check_s;
        self.depth_count += profile.depth_count;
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
        self.depth_count += other.depth_count;
        self.run_side_checks += other.run_side_checks;
        self.box_checks += other.box_checks;
        self.analytic_plan_calls += other.analytic_plan_calls;
        self.plan_calls += other.plan_calls;
    }
}

/// Timings and counters of the work around the depth sweeps: the registered
/// planner's bookkeeping and the conversion of its results for Python.
/// Times are in seconds.
#[derive(Clone, Default)]
pub struct MeanderWrapperProfileTotals {
    /// Time between the start of an endpoint-inset attempt and its first
    /// planning step. No work is done there, so it stays near 0.
    pub reserved_snapshot_s: f64,
    /// Time in the depth sweep calls, the failed ones included.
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
    /// Number of depth sweep calls set up: one per edge tried.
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
        self.reserved_snapshot_s += other.reserved_snapshot_s;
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
    /// The meander the depth sweep placed on the edge's centerline.
    pub plan: AutoRouteAnalyticMeanderPlan,
    /// The endpoint inset in um the plan was found with.
    pub endpoint_inset_um: f64,
}

/// What became of one candidate: its edges planned one after another, each
/// planned meander's rectangle blocked for the edges after it.
pub struct RegisteredRequirementCandidateResult {
    /// The candidate's position among the candidates of the call. An
    /// attempt of a same-edge split carries its number of parts (2 and up)
    /// here until it is re-indexed behind the candidates.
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
    /// The depth sweep profiles of the planned edges, summed.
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
    /// The depth sweep profiles of those candidates, summed.
    pub planner_profile_total: MeanderPlanningProfileTotals,
    /// The bookkeeping profiles of those candidates, summed.
    pub wrapper_profile_total: MeanderWrapperProfileTotals,
    /// The endpoint inset in um the reported candidates were tried at: the
    /// one that planned, else the last one tried. A result put together
    /// from several calls carries the first inset of `endpoint_insets_um`.
    pub endpoint_inset_um: f64,
    /// The endpoint insets in um tried, in order.
    pub attempted_endpoint_insets_um: Vec<f64>,
    /// The box depths in um every depth sweep was given, in the order
    /// tried.
    pub box_depths_um: Vec<f64>,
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

/// The result of `plan_registered_geometry_final_requests`.
pub struct RegisteredFinalPlanningResult {
    /// The requirement result with a single candidate (index 0) that holds
    /// the plans of all edges.
    pub result: RegisteredRequirementResult,
    /// `"rust_registered_sequence"` when all edges planned as one sequence,
    /// `"rust_registered_split_route_runs"` when the sequence did not plan
    /// and an edge, tried alone, needed a same-edge split, `"none"` for an
    /// empty input and when the sequence did not plan and no edge was split
    /// (which is never a selection).
    pub planning_mode: &'static str,
    /// For each plan of the candidate, the index of the input edge it
    /// belongs to; a split edge appears once per chunk.
    pub plan_input_indices: Vec<usize>,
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
    box_depths_um: &[f64],
    endpoint_inset_um: f64,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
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
            box_depth_um: box_depths_um[0],
            min_segment_length_um,
            endpoint_inset_um,
            clearance_radius_cells,
            side_policy,
            mode,
        };
        let planner_call_start = Instant::now();
        let plan = match plan_auto_analytic_meander_for_centerline_depth_sweep_with_prefix(
            &geometry.centerline,
            grid,
            base_prefix,
            Some(opened_ref),
            Some(opened_index_ref),
            None,
            reserved_index,
            candidate_reserved_index_ref,
            &cfg,
            box_depths_um,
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

/// The same-edge split a requirement falls back to when none of its
/// candidates plans (the requiring edge's geometry, its whole
/// request, the smallest legal chunk and the most parts to try). It is the
/// selection-pass twin of the final pass's direct -> split cascade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SplitFallbackRequest {
    /// The registered geometry of the requiring edge.
    pub geometry_index: usize,
    /// The whole extra length in um to split into equal chunks.
    pub requested_extra_length_um: f64,
    /// The smallest extra length in um a single chunk may have.
    pub min_insertable_extra_um: f64,
    /// The largest number of chunks to try; below 2 the split is not tried.
    pub max_parts: usize,
}

/// The result of `plan_registered_geometry_requirement_requests`: the
/// candidate results (the split's part-count attempts appended after the
/// candidates, re-indexed from `candidate_count`) and which branch planned.
pub struct RegisteredRequirementRequestsResult {
    /// The candidates' result, with the attempts of the split appended when
    /// the split was tried.
    pub result: RegisteredRequirementResult,
    /// `"rust_registered_candidate"` when a candidate planned,
    /// `"rust_registered_split_route_runs"` when the same-edge split did,
    /// `"none"` when nothing did.
    pub planning_mode: &'static str,
    /// The number of chunks of the planned split, when the split planned.
    pub split_part_count: Option<usize>,
}

fn empty_requirement_result(
    box_depths_um: &[f64],
    endpoint_insets_um: &[f64],
    fixed_endpoint_inset: bool,
) -> RegisteredRequirementResult {
    RegisteredRequirementResult {
        selected_candidate_index: None,
        candidate_results: Vec::new(),
        planner_profile_total: MeanderPlanningProfileTotals::default(),
        wrapper_profile_total: MeanderWrapperProfileTotals::default(),
        endpoint_inset_um: endpoint_insets_um.first().copied().unwrap_or(0.0),
        attempted_endpoint_insets_um: Vec::new(),
        box_depths_um: box_depths_um.to_vec(),
        endpoint_insets_um: endpoint_insets_um.to_vec(),
        fixed_endpoint_inset,
    }
}

impl SplitFallbackRequest {
    /// Whether the request allows at least two legal chunks.
    fn is_splittable(&self) -> bool {
        self.requested_extra_length_um.is_finite()
            && self.requested_extra_length_um > 0.0
            && self.min_insertable_extra_um.is_finite()
            && self.min_insertable_extra_um > 0.0
            && self.max_parts >= 2
            && self
                .max_parts
                .min((self.requested_extra_length_um / self.min_insertable_extra_um) as usize)
                >= 2
    }
}

impl RegisteredRequirementCandidateResult {
    /// A candidate that planned nothing and failed nothing.
    fn empty() -> Self {
        Self {
            candidate_index: 0,
            plans: Vec::new(),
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
        }
    }
}

/// Reserves the box of every plan in `index`; whether there was one.
fn reserve_planned_boxes(
    index: &mut SparseCellIndex,
    plans: &[RegisteredRequirementEdgePlan],
    grid_width: i32,
) -> bool {
    for plan in plans {
        let rect = &plan.plan.selected_grid_rect;
        index.insert_rect(rect.min_x, rect.max_x, rect.min_y, rect.max_y, grid_width);
    }
    !plans.is_empty()
}

/// What every planning call of one requirement shares: the registered
/// geometries with their open cells, the occupancy, the grid and the
/// meander rules.
#[derive(Clone, Copy)]
struct RegisteredPlanning<'a> {
    registered_geometries: &'a [RegisteredMeanderGeometry],
    registered_open_cells: &'a [FxHashSet<CellKey>],
    registered_open_indices: &'a [SparseCellIndex],
    base_prefix: &'a DenseOccupancyPrefix,
    reserved_index: Option<&'a SparseCellIndex>,
    grid: &'a GeometryGridSpec,
    grid_width: i32,
    grid_height: i32,
    box_depths_um: &'a [f64],
    endpoint_insets_um: &'a [f64],
    fixed_endpoint_inset: bool,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
}

impl RegisteredPlanning<'_> {
    fn empty_result(&self) -> RegisteredRequirementResult {
        empty_requirement_result(
            self.box_depths_um,
            self.endpoint_insets_um,
            self.fixed_endpoint_inset,
        )
    }

    /// `plan_registered_geometry_sequence_at_endpoint` with the shared inputs.
    fn sequence_at_endpoint(
        &self,
        candidate_index: usize,
        geometry_indices: &[usize],
        requested_extra_lengths_um: &[f64],
        endpoint_inset_um: f64,
        call_profile_totals: &mut MeanderPlanningProfileTotals,
    ) -> Result<RegisteredRequirementCandidateResult, String> {
        plan_registered_geometry_sequence_at_endpoint(
            candidate_index,
            geometry_indices,
            requested_extra_lengths_um,
            self.registered_geometries,
            self.registered_open_cells,
            self.registered_open_indices,
            self.base_prefix,
            self.reserved_index,
            self.grid,
            self.grid_width,
            self.grid_height,
            self.box_depths_um,
            endpoint_inset_um,
            self.effective_radius_um,
            self.min_straight_um,
            self.max_meander_height_um,
            self.min_segment_length_um,
            self.clearance_radius_cells,
            self.side_policy,
            self.mode,
            call_profile_totals,
        )
    }

    /// `plan_registered_geometry_request_sequence` with the shared inputs.
    fn request_sequence(
        &self,
        geometry_indices: &[usize],
        requested_extra_lengths_um: &[f64],
    ) -> Result<RegisteredRequirementResult, String> {
        plan_registered_geometry_request_sequence(
            geometry_indices,
            requested_extra_lengths_um,
            self.registered_geometries,
            self.registered_open_cells,
            self.registered_open_indices,
            self.base_prefix,
            self.reserved_index,
            self.grid,
            self.grid_width,
            self.grid_height,
            self.box_depths_um,
            self.endpoint_insets_um,
            self.fixed_endpoint_inset,
            self.effective_radius_um,
            self.min_straight_um,
            self.max_meander_height_um,
            self.min_segment_length_um,
            self.clearance_radius_cells,
            self.side_policy,
            self.mode,
        )
    }

    /// `plan_registered_geometry_split_request` with the shared inputs.
    fn split_request(
        &self,
        geometry_index: usize,
        requested_extra_length_um: f64,
        min_insertable_extra_um: f64,
        max_parts: usize,
    ) -> Result<RegisteredRequirementResult, String> {
        plan_registered_geometry_split_request(
            geometry_index,
            requested_extra_length_um,
            min_insertable_extra_um,
            max_parts,
            self.registered_geometries,
            self.registered_open_cells,
            self.registered_open_indices,
            self.base_prefix,
            self.reserved_index,
            self.grid,
            self.grid_width,
            self.grid_height,
            self.box_depths_um,
            self.endpoint_insets_um,
            self.fixed_endpoint_inset,
            self.effective_radius_um,
            self.min_straight_um,
            self.max_meander_height_um,
            self.min_segment_length_um,
            self.clearance_radius_cells,
            self.side_policy,
            self.mode,
        )
    }

    /// The checks of `plan_registered_geometry_requirement_requests`'s inputs.
    fn validate_requests(
        &self,
        candidate_geometry_indices: &[Vec<usize>],
        candidate_requested_extra_lengths_um: &[Vec<f64>],
        has_split_fallback: bool,
    ) -> Result<(), String> {
        let candidate_count = candidate_geometry_indices.len();
        if candidate_count != candidate_requested_extra_lengths_um.len() {
            return Err(
                "candidate geometry and requested length inputs must have matching lengths".into(),
            );
        }
        if candidate_count == 0 && !has_split_fallback {
            return Err("candidate list must not be empty".into());
        }
        if self.box_depths_um.is_empty() {
            return Err("box_depths_um must not be empty".into());
        }
        if self
            .box_depths_um
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.0)
        {
            return Err("box_depths_um values must be finite and > 0".into());
        }
        if self.endpoint_insets_um.is_empty() {
            return Err("endpoint_insets_um must not be empty".into());
        }
        if self
            .endpoint_insets_um
            .iter()
            .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err("endpoint_insets_um values must be finite and >= 0".into());
        }
        if candidate_requested_extra_lengths_um
            .iter()
            .flatten()
            .any(|value| *value <= 0.0)
        {
            return Err("candidate requested lengths must be > 0".into());
        }
        if self.min_straight_um < 0.0 {
            return Err("min_straight_um must be >= 0".into());
        }
        if self.max_meander_height_um <= 0.0 {
            return Err("max_meander_height_um must be > 0".into());
        }
        if self.min_segment_length_um <= 0.0 {
            return Err("min_segment_length_um must be > 0".into());
        }
        if self.clearance_radius_cells < 0 {
            return Err("clearance_radius_cells must be >= 0".into());
        }
        if candidate_geometry_indices
            .iter()
            .any(|candidate| candidate.is_empty())
        {
            return Err("candidate bundles must not be empty".into());
        }
        if candidate_geometry_indices
            .iter()
            .zip(candidate_requested_extra_lengths_um.iter())
            .any(|(indices, lengths)| indices.len() != lengths.len())
        {
            return Err(
                "candidate geometry and requested length inputs must have matching lengths".into(),
            );
        }
        Ok(())
    }

    /// Try the candidates in order at each endpoint inset. The result of
    /// the first inset at which a candidate plans, else the result of the
    /// last inset; `None` without candidates.
    fn first_planning_candidate(
        &self,
        candidate_geometry_indices: &[Vec<usize>],
        candidate_requested_extra_lengths_um: &[Vec<f64>],
    ) -> Result<Option<RegisteredRequirementResult>, String> {
        let candidate_count = candidate_geometry_indices.len();
        let mut attempted_endpoint_insets_um: Vec<f64> =
            Vec::with_capacity(self.endpoint_insets_um.len());
        let mut last_result: Option<RegisteredRequirementResult> = None;
        if candidate_count == 0 {
            return Ok(None);
        }
        for endpoint_inset_um in self.endpoint_insets_um {
            attempted_endpoint_insets_um.push(*endpoint_inset_um);
            let reserved_snapshot_start = Instant::now();
            let mut call_wrapper_profile = MeanderWrapperProfileTotals::default();
            call_wrapper_profile.reserved_snapshot_s +=
                reserved_snapshot_start.elapsed().as_secs_f64();
            let mut call_profile_totals = MeanderPlanningProfileTotals::default();
            let mut candidate_results = Vec::with_capacity(candidate_count);
            let mut selected_candidate_index: Option<usize> = None;

            for candidate_index in 0..candidate_count {
                let candidate_result = self.sequence_at_endpoint(
                    candidate_index,
                    &candidate_geometry_indices[candidate_index],
                    &candidate_requested_extra_lengths_um[candidate_index],
                    *endpoint_inset_um,
                    &mut call_profile_totals,
                )?;

                let planned = candidate_result.failed_reason.is_none();
                call_wrapper_profile.add(&candidate_result.wrapper_profile_total);
                candidate_results.push(candidate_result);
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
                endpoint_inset_um: *endpoint_inset_um,
                attempted_endpoint_insets_um: attempted_endpoint_insets_um.clone(),
                box_depths_um: self.box_depths_um.to_vec(),
                endpoint_insets_um: self.endpoint_insets_um.to_vec(),
                fixed_endpoint_inset: self.fixed_endpoint_inset,
            };
            if result.selected_candidate_index.is_some() {
                return Ok(Some(result));
            }
            last_result = Some(result);
        }
        Ok(last_result)
    }
}

/// The candidates' result with the same-edge split's result added: the
/// split's candidate indices are its part counts (2..); they follow the
/// candidates, re-indexed from `candidate_count`.
fn with_split_result(
    mut result: RegisteredRequirementResult,
    split_result: RegisteredRequirementResult,
    candidate_count: usize,
) -> RegisteredRequirementRequestsResult {
    let split_part_count = split_result.selected_candidate_index;
    result
        .planner_profile_total
        .add_totals(&split_result.planner_profile_total);
    result
        .wrapper_profile_total
        .add(&split_result.wrapper_profile_total);
    result
        .attempted_endpoint_insets_um
        .extend(split_result.attempted_endpoint_insets_um.iter().copied());
    for mut candidate in split_result.candidate_results {
        candidate.candidate_index = candidate_count + candidate.candidate_index - 2;
        result.candidate_results.push(candidate);
    }
    match split_part_count {
        Some(part_count) => {
            result.selected_candidate_index = Some(candidate_count + part_count - 2);
            result.endpoint_inset_um = split_result.endpoint_inset_um;
            RegisteredRequirementRequestsResult {
                result,
                planning_mode: "rust_registered_split_route_runs",
                split_part_count: Some(part_count),
            }
        }
        None => RegisteredRequirementRequestsResult {
            result,
            planning_mode: "none",
            split_part_count: None,
        },
    }
}

/// What `plan_registered_geometry_final_requests` collects over the edges
/// it tries one by one: one candidate with every edge's plans.
struct PerEdgeAggregate {
    candidate: RegisteredRequirementCandidateResult,
    planner_profile: MeanderPlanningProfileTotals,
    wrapper_profile: MeanderWrapperProfileTotals,
    /// The index of the input each plan of the candidate belongs to.
    plan_input_indices: Vec<usize>,
    attempted_endpoint_insets_um: Vec<f64>,
}

impl PerEdgeAggregate {
    fn new() -> Self {
        Self {
            candidate: RegisteredRequirementCandidateResult::empty(),
            planner_profile: MeanderPlanningProfileTotals::default(),
            wrapper_profile: MeanderWrapperProfileTotals::default(),
            plan_input_indices: Vec::new(),
            attempted_endpoint_insets_um: Vec::new(),
        }
    }

    /// Ends the edge-by-edge pass and returns its planning mode. When
    /// every edge planned alone as a single meander, although the sequence
    /// did not plan, the candidate is marked as failed: no known request
    /// reaches this, and it is reported and not taken as a plan.
    fn close(&mut self, an_edge_was_split: bool) -> &'static str {
        if an_edge_was_split {
            return "rust_registered_split_route_runs";
        }
        if self.candidate.failed_reason.is_none() {
            self.candidate.failed_reason =
                Some("the meander sequence did not plan and no edge needed a split".to_string());
        }
        "none"
    }

    /// Add one edge's result: its profiles and attempted insets always,
    /// and, when a candidate of it was selected, that candidate's counts
    /// and plans. Returns whether one was selected.
    fn take_selected(&mut self, result: &RegisteredRequirementResult, input_index: usize) -> bool {
        self.planner_profile
            .add_totals(&result.planner_profile_total);
        self.wrapper_profile.add(&result.wrapper_profile_total);
        self.attempted_endpoint_insets_um
            .extend(result.attempted_endpoint_insets_um.iter().copied());
        let Some(candidate) = result.selected_candidate_index.and_then(|selected| {
            result
                .candidate_results
                .iter()
                .find(|c| c.candidate_index == selected)
        }) else {
            return false;
        };
        let aggregate = &mut self.candidate;
        aggregate.candidate_runs += candidate.candidate_runs;
        aggregate.candidate_intervals += candidate.candidate_intervals;
        aggregate.rejected_box_blocked += candidate.rejected_box_blocked;
        aggregate.rejected_planning_failed += candidate.rejected_planning_failed;
        aggregate.rejected_exact_length_mismatch += candidate.rejected_exact_length_mismatch;
        aggregate.rejected_too_short += candidate.rejected_too_short;
        aggregate
            .planner_profile_total
            .add_totals(&candidate.planner_profile_total);
        aggregate
            .wrapper_profile_total
            .add(&candidate.wrapper_profile_total);
        for plan in &candidate.plans {
            aggregate.plans.push(RegisteredRequirementEdgePlan {
                plan: plan.plan.clone(),
                endpoint_inset_um: plan.endpoint_inset_um,
            });
            self.plan_input_indices.push(input_index);
        }
        true
    }
}

/// Plan one requirement from its request vector: every candidate is a bundle
/// of registered geometries with one requested extra length per edge (the
/// edge's new total where it already carries a planned meander), tried in
/// order at each endpoint inset; the first bundle whose edges all plan as one
/// sequence wins. When no candidate plans and a split fallback is given, the
/// requiring edge is tried as two or more same-edge chunks
/// (`plan_registered_geometry_split_request`). This is the one place that
/// decides a requirement's candidate, direct or split plan; the Python side
/// only builds the vector.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub fn plan_registered_geometry_requirement_requests(
    candidate_geometry_indices: &[Vec<usize>],
    candidate_requested_extra_lengths_um: &[Vec<f64>],
    split_fallback: Option<SplitFallbackRequest>,
    registered_geometries: &[RegisteredMeanderGeometry],
    registered_open_cells: &[FxHashSet<CellKey>],
    registered_open_indices: &[SparseCellIndex],
    base_prefix: &DenseOccupancyPrefix,
    reserved_index: Option<&SparseCellIndex>,
    grid: &GeometryGridSpec,
    grid_width: i32,
    grid_height: i32,
    box_depths_um: &[f64],
    endpoint_insets_um: &[f64],
    fixed_endpoint_inset: bool,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
) -> Result<RegisteredRequirementRequestsResult, String> {
    let planning = RegisteredPlanning {
        registered_geometries,
        registered_open_cells,
        registered_open_indices,
        base_prefix,
        reserved_index,
        grid,
        grid_width,
        grid_height,
        box_depths_um,
        endpoint_insets_um,
        fixed_endpoint_inset,
        effective_radius_um,
        min_straight_um,
        max_meander_height_um,
        min_segment_length_um,
        clearance_radius_cells,
        side_policy,
        mode,
    };
    let candidate_count = candidate_geometry_indices.len();
    planning.validate_requests(
        candidate_geometry_indices,
        candidate_requested_extra_lengths_um,
        split_fallback.is_some(),
    )?;
    let unplanned = |result| RegisteredRequirementRequestsResult {
        result,
        planning_mode: "none",
        split_part_count: None,
    };
    let result = match planning.first_planning_candidate(
        candidate_geometry_indices,
        candidate_requested_extra_lengths_um,
    )? {
        Some(result) if result.selected_candidate_index.is_some() => {
            return Ok(RegisteredRequirementRequestsResult {
                result,
                planning_mode: "rust_registered_candidate",
                split_part_count: None,
            });
        }
        Some(result) => result,
        None => planning.empty_result(),
    };
    // The split needs at least two legal chunks; otherwise there is nothing to try
    // (the candidates' failure stands).
    let Some(split) = split_fallback.filter(SplitFallbackRequest::is_splittable) else {
        return Ok(unplanned(result));
    };
    let split_result = planning.split_request(
        split.geometry_index,
        split.requested_extra_length_um,
        split.min_insertable_extra_um,
        split.max_parts,
    )?;
    Ok(with_split_result(result, split_result, candidate_count))
}

/// The per-candidate form: one requested extra length for every edge of a
/// candidate and no split fallback (`plan_registered_geometry_requirement_requests`
/// is the general form).
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub fn plan_registered_geometry_requirement_candidates(
    candidate_geometry_indices: &[Vec<usize>],
    candidate_requested_extra_lengths_um: &[f64],
    registered_geometries: &[RegisteredMeanderGeometry],
    registered_open_cells: &[FxHashSet<CellKey>],
    registered_open_indices: &[SparseCellIndex],
    base_prefix: &DenseOccupancyPrefix,
    reserved_index: Option<&SparseCellIndex>,
    grid: &GeometryGridSpec,
    grid_width: i32,
    grid_height: i32,
    box_depths_um: &[f64],
    endpoint_insets_um: &[f64],
    fixed_endpoint_inset: bool,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
) -> Result<RegisteredRequirementResult, String> {
    if candidate_geometry_indices.len() != candidate_requested_extra_lengths_um.len() {
        return Err(
            "candidate geometry and requested length inputs must have matching lengths".into(),
        );
    }
    let per_edge_requests: Vec<Vec<f64>> = candidate_geometry_indices
        .iter()
        .zip(candidate_requested_extra_lengths_um.iter())
        .map(|(indices, requested)| vec![*requested; indices.len()])
        .collect();
    plan_registered_geometry_requirement_requests(
        candidate_geometry_indices,
        &per_edge_requests,
        None,
        registered_geometries,
        registered_open_cells,
        registered_open_indices,
        base_prefix,
        reserved_index,
        grid,
        grid_width,
        grid_height,
        box_depths_um,
        endpoint_insets_um,
        fixed_endpoint_inset,
        effective_radius_um,
        min_straight_um,
        max_meander_height_um,
        min_segment_length_um,
        clearance_radius_cells,
        side_policy,
        mode,
    )
    .map(|requests_result| requests_result.result)
}

/// Plan one meander per entry as a single sequence: the entries in order,
/// each planned meander's rectangle blocked for the entries after it. The
/// endpoint insets are tried in order; the first at which every entry plans
/// is selected (candidate index 0), else the last attempt is returned
/// without a selection.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub fn plan_registered_geometry_request_sequence(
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
    box_depths_um: &[f64],
    endpoint_insets_um: &[f64],
    fixed_endpoint_inset: bool,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
) -> Result<RegisteredRequirementResult, String> {
    if geometry_indices.len() != requested_extra_lengths_um.len() {
        return Err("geometry and requested length inputs must have matching lengths".into());
    }
    if geometry_indices.is_empty() {
        return Err("geometry sequence must not be empty".into());
    }
    if box_depths_um.is_empty() {
        return Err("box_depths_um must not be empty".into());
    }
    if box_depths_um.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err("box_depths_um values must be finite and > 0".into());
    }
    if endpoint_insets_um.is_empty() {
        return Err("endpoint_insets_um must not be empty".into());
    }
    if endpoint_insets_um
        .iter()
        .any(|value| !value.is_finite() || *value < 0.0)
    {
        return Err("endpoint_insets_um values must be finite and >= 0".into());
    }
    if requested_extra_lengths_um.iter().any(|value| *value <= 0.0) {
        return Err("requested lengths must be > 0".into());
    }
    if min_straight_um < 0.0 {
        return Err("min_straight_um must be >= 0".into());
    }
    if max_meander_height_um <= 0.0 {
        return Err("max_meander_height_um must be > 0".into());
    }
    if min_segment_length_um <= 0.0 {
        return Err("min_segment_length_um must be > 0".into());
    }
    if clearance_radius_cells < 0 {
        return Err("clearance_radius_cells must be >= 0".into());
    }

    let mut attempted_endpoint_insets_um: Vec<f64> = Vec::with_capacity(endpoint_insets_um.len());
    let mut last_result: Option<RegisteredRequirementResult> = None;

    for endpoint_inset_um in endpoint_insets_um {
        attempted_endpoint_insets_um.push(*endpoint_inset_um);
        let reserved_snapshot_start = Instant::now();
        let mut call_wrapper_profile = MeanderWrapperProfileTotals::default();
        call_wrapper_profile.reserved_snapshot_s += reserved_snapshot_start.elapsed().as_secs_f64();
        let mut call_profile_totals = MeanderPlanningProfileTotals::default();
        let candidate_result = plan_registered_geometry_sequence_at_endpoint(
            0,
            geometry_indices,
            requested_extra_lengths_um,
            registered_geometries,
            registered_open_cells,
            registered_open_indices,
            base_prefix,
            reserved_index,
            grid,
            grid_width,
            grid_height,
            box_depths_um,
            *endpoint_inset_um,
            effective_radius_um,
            min_straight_um,
            max_meander_height_um,
            min_segment_length_um,
            clearance_radius_cells,
            side_policy,
            mode,
            &mut call_profile_totals,
        )?;

        let selected_candidate_index = candidate_result.failed_reason.is_none().then_some(0);
        call_wrapper_profile.add(&candidate_result.wrapper_profile_total);
        let result = RegisteredRequirementResult {
            selected_candidate_index,
            candidate_results: vec![candidate_result],
            planner_profile_total: call_profile_totals,
            wrapper_profile_total: call_wrapper_profile,
            endpoint_inset_um: *endpoint_inset_um,
            attempted_endpoint_insets_um: attempted_endpoint_insets_um.clone(),
            box_depths_um: box_depths_um.to_vec(),
            endpoint_insets_um: endpoint_insets_um.to_vec(),
            fixed_endpoint_inset,
        };
        if result.selected_candidate_index.is_some() {
            return Ok(result);
        }
        last_result = Some(result);
    }

    last_result.ok_or_else(|| "endpoint inset sweep produced no result".to_string())
}

/// Plan `requested_extra_length_um` on one geometry as equal chunks, each
/// at least `min_insertable_extra_um`: 2 up to `max_parts` parts, fewest
/// first, at each endpoint inset in order. The candidate index of an
/// attempt is its number of parts. An error when not even two legal chunks
/// are possible.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub fn plan_registered_geometry_split_request(
    geometry_index: usize,
    requested_extra_length_um: f64,
    min_insertable_extra_um: f64,
    max_parts: usize,
    registered_geometries: &[RegisteredMeanderGeometry],
    registered_open_cells: &[FxHashSet<CellKey>],
    registered_open_indices: &[SparseCellIndex],
    base_prefix: &DenseOccupancyPrefix,
    reserved_index: Option<&SparseCellIndex>,
    grid: &GeometryGridSpec,
    grid_width: i32,
    grid_height: i32,
    box_depths_um: &[f64],
    endpoint_insets_um: &[f64],
    fixed_endpoint_inset: bool,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
) -> Result<RegisteredRequirementResult, String> {
    if requested_extra_length_um <= 0.0 || !requested_extra_length_um.is_finite() {
        return Err("requested extra length must be finite and > 0".into());
    }
    if min_insertable_extra_um <= 0.0 || !min_insertable_extra_um.is_finite() {
        return Err("minimum insertable extra length must be finite and > 0".into());
    }
    if max_parts < 2 {
        return Err("max_parts must be >= 2".into());
    }
    if box_depths_um.is_empty() {
        return Err("box_depths_um must not be empty".into());
    }
    if box_depths_um.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err("box_depths_um values must be finite and > 0".into());
    }
    if endpoint_insets_um.is_empty() {
        return Err("endpoint_insets_um must not be empty".into());
    }
    if endpoint_insets_um
        .iter()
        .any(|value| !value.is_finite() || *value < 0.0)
    {
        return Err("endpoint_insets_um values must be finite and >= 0".into());
    }
    if min_straight_um < 0.0 {
        return Err("min_straight_um must be >= 0".into());
    }
    if max_meander_height_um <= 0.0 {
        return Err("max_meander_height_um must be > 0".into());
    }
    if min_segment_length_um <= 0.0 {
        return Err("min_segment_length_um must be > 0".into());
    }
    if clearance_radius_cells < 0 {
        return Err("clearance_radius_cells must be >= 0".into());
    }

    let largest_part_count =
        max_parts.min((requested_extra_length_um / min_insertable_extra_um) as usize);
    if largest_part_count < 2 {
        return Err("requested extra length cannot be split into legal chunks".into());
    }

    let mut attempted_endpoint_insets_um: Vec<f64> = Vec::with_capacity(endpoint_insets_um.len());
    let mut last_result: Option<RegisteredRequirementResult> = None;

    for endpoint_inset_um in endpoint_insets_um {
        attempted_endpoint_insets_um.push(*endpoint_inset_um);
        let reserved_snapshot_start = Instant::now();
        let mut call_wrapper_profile = MeanderWrapperProfileTotals::default();
        call_wrapper_profile.reserved_snapshot_s += reserved_snapshot_start.elapsed().as_secs_f64();
        let mut call_profile_totals = MeanderPlanningProfileTotals::default();
        let mut candidate_results = Vec::with_capacity(largest_part_count - 1);
        let mut selected_candidate_index: Option<usize> = None;

        for part_count in 2..=largest_part_count {
            let chunk_request = requested_extra_length_um / part_count as f64;
            if chunk_request < min_insertable_extra_um {
                continue;
            }
            let geometry_indices = vec![geometry_index; part_count];
            let requested_lengths = vec![chunk_request; part_count];
            let candidate_result = plan_registered_geometry_sequence_at_endpoint(
                part_count,
                &geometry_indices,
                &requested_lengths,
                registered_geometries,
                registered_open_cells,
                registered_open_indices,
                base_prefix,
                reserved_index,
                grid,
                grid_width,
                grid_height,
                box_depths_um,
                *endpoint_inset_um,
                effective_radius_um,
                min_straight_um,
                max_meander_height_um,
                min_segment_length_um,
                clearance_radius_cells,
                side_policy,
                mode,
                &mut call_profile_totals,
            )?;

            let planned = candidate_result.failed_reason.is_none();
            call_wrapper_profile.add(&candidate_result.wrapper_profile_total);
            candidate_results.push(candidate_result);
            if planned {
                selected_candidate_index = Some(part_count);
                break;
            }
        }

        if candidate_results.is_empty() {
            continue;
        }
        let result = RegisteredRequirementResult {
            selected_candidate_index,
            candidate_results,
            planner_profile_total: call_profile_totals,
            wrapper_profile_total: call_wrapper_profile,
            endpoint_inset_um: *endpoint_inset_um,
            attempted_endpoint_insets_um: attempted_endpoint_insets_um.clone(),
            box_depths_um: box_depths_um.to_vec(),
            endpoint_insets_um: endpoint_insets_um.to_vec(),
            fixed_endpoint_inset,
        };
        if result.selected_candidate_index.is_some() {
            return Ok(result);
        }
        last_result = Some(result);
    }

    last_result.ok_or_else(|| "split request produced no candidate result".to_string())
}

/// Plan the final meanders of all edges: first all of them as one sequence;
/// when that fails, edge by edge, each directly and, failing that, as a
/// same-edge split of at most `max_split_parts` chunks. Planning stops at
/// the first edge that plans neither way; that edge is reported as the
/// failure. The edge-by-edge result is a selection only when an edge
/// needed the split; when every edge planned directly it is reported as
/// a failure (no known request reaches that case).
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub fn plan_registered_geometry_final_requests(
    geometry_indices: &[usize],
    requested_extra_lengths_um: &[f64],
    min_insertable_extra_um: f64,
    max_split_parts: usize,
    registered_geometries: &[RegisteredMeanderGeometry],
    registered_open_cells: &[FxHashSet<CellKey>],
    registered_open_indices: &[SparseCellIndex],
    base_prefix: &DenseOccupancyPrefix,
    reserved_index: Option<&SparseCellIndex>,
    grid: &GeometryGridSpec,
    grid_width: i32,
    grid_height: i32,
    box_depths_um: &[f64],
    endpoint_insets_um: &[f64],
    fixed_endpoint_inset: bool,
    effective_radius_um: f64,
    min_straight_um: f64,
    max_meander_height_um: f64,
    min_segment_length_um: f64,
    clearance_radius_cells: i32,
    side_policy: AutoMeanderSidePolicy,
    mode: MeanderPlanningMode,
) -> Result<RegisteredFinalPlanningResult, String> {
    let planning = RegisteredPlanning {
        registered_geometries,
        registered_open_cells,
        registered_open_indices,
        base_prefix,
        reserved_index,
        grid,
        grid_width,
        grid_height,
        box_depths_um,
        endpoint_insets_um,
        fixed_endpoint_inset,
        effective_radius_um,
        min_straight_um,
        max_meander_height_um,
        min_segment_length_um,
        clearance_radius_cells,
        side_policy,
        mode,
    };
    if geometry_indices.len() != requested_extra_lengths_um.len() {
        return Err("geometry and requested length inputs must have matching lengths".into());
    }
    if geometry_indices.is_empty() {
        return Ok(RegisteredFinalPlanningResult {
            result: RegisteredRequirementResult {
                selected_candidate_index: Some(0),
                candidate_results: vec![RegisteredRequirementCandidateResult::empty()],
                ..planning.empty_result()
            },
            planning_mode: "none",
            plan_input_indices: Vec::new(),
        });
    }

    let sequence_result =
        planning.request_sequence(geometry_indices, requested_extra_lengths_um)?;
    if sequence_result.selected_candidate_index.is_some() {
        return Ok(RegisteredFinalPlanningResult {
            result: sequence_result,
            planning_mode: "rust_registered_sequence",
            plan_input_indices: (0..geometry_indices.len()).collect(),
        });
    }

    // The sequence did not plan. The edges are tried one by one, each as a
    // single meander and then as a same-edge split; the result is a
    // selection only when at least one edge needed the split.
    let mut aggregate = PerEdgeAggregate::new();
    let mut an_edge_was_split = false;
    // An edge planned alone still has to keep clear of the meanders of the
    // edges before it, as it does inside a sequence: their boxes are
    // carried along as reserved cells.
    let mut carried_reserved = reserved_index
        .cloned()
        .unwrap_or_else(|| SparseCellIndex::empty(grid_height));
    let mut carried_has_cells = reserved_index.is_some();
    for (input_index, (geometry_index, requested_extra_length_um)) in geometry_indices
        .iter()
        .zip(requested_extra_lengths_um.iter())
        .enumerate()
    {
        let planned_before = aggregate.candidate.plans.len();
        let edge_planning = RegisteredPlanning {
            reserved_index: carried_has_cells.then_some(&carried_reserved),
            ..planning
        };
        let direct_result =
            edge_planning.request_sequence(&[*geometry_index], &[*requested_extra_length_um])?;
        if aggregate.take_selected(&direct_result, input_index) {
            carried_has_cells |= reserve_planned_boxes(
                &mut carried_reserved,
                &aggregate.candidate.plans[planned_before..],
                grid_width,
            );
            continue;
        }
        let split_result = edge_planning.split_request(
            *geometry_index,
            *requested_extra_length_um,
            min_insertable_extra_um,
            max_split_parts,
        )?;
        if aggregate.take_selected(&split_result, input_index) {
            an_edge_was_split = true;
            carried_has_cells |= reserve_planned_boxes(
                &mut carried_reserved,
                &aggregate.candidate.plans[planned_before..],
                grid_width,
            );
            continue;
        }

        let failed_reason = split_result
            .candidate_results
            .last()
            .and_then(|candidate| candidate.failed_reason.clone())
            .or_else(|| {
                direct_result
                    .candidate_results
                    .last()
                    .and_then(|candidate| candidate.failed_reason.clone())
            })
            .unwrap_or_else(|| "no exact final aggregate meander candidate found".to_string());
        aggregate.candidate.failed_reason = Some(failed_reason);
        aggregate.candidate.failed_edge_index = Some(input_index);
        break;
    }

    let planning_mode = aggregate.close(an_edge_was_split);
    let selected_candidate_index = aggregate.candidate.failed_reason.is_none().then_some(0);
    Ok(RegisteredFinalPlanningResult {
        result: RegisteredRequirementResult {
            selected_candidate_index,
            candidate_results: vec![aggregate.candidate],
            planner_profile_total: aggregate.planner_profile,
            wrapper_profile_total: aggregate.wrapper_profile,
            attempted_endpoint_insets_um: aggregate.attempted_endpoint_insets_um,
            ..planning.empty_result()
        },
        planning_mode,
        plan_input_indices: aggregate.plan_input_indices,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const GRID_WIDTH: i32 = 30;
    const GRID_HEIGHT: i32 = 30;
    const DEFAULT_BOX_DEPTHS_UM: &[f64] = &[1.6];
    const DEFAULT_ENDPOINT_INSETS_UM: &[f64] = &[0.0];
    const DEFAULT_EFFECTIVE_RADIUS_UM: f64 = 0.2;
    const DEFAULT_MIN_STRAIGHT_UM: f64 = 0.1;
    const DEFAULT_MAX_MEANDER_HEIGHT_UM: f64 = 20.0;
    const DEFAULT_MIN_SEGMENT_LENGTH_UM: f64 = 1.0;
    const DEFAULT_CLEARANCE_RADIUS_CELLS: i32 = 0;

    struct PlanningFixture {
        registered_geometries: Vec<RegisteredMeanderGeometry>,
        registered_open_cells: Vec<FxHashSet<CellKey>>,
        registered_open_indices: Vec<SparseCellIndex>,
        base_prefix: DenseOccupancyPrefix,
        grid: GeometryGridSpec,
        grid_width: i32,
        grid_height: i32,
    }

    fn grid() -> GeometryGridSpec {
        GeometryGridSpec::new(1.0, 0.0, 0.0).unwrap()
    }

    fn straight_centerline_at(y_um: f64) -> Vec<(f64, f64)> {
        vec![(1.5, y_um), (5.5, y_um)]
    }

    fn registered_geometry(
        centerline: Vec<(f64, f64)>,
        registered_open_index: usize,
    ) -> RegisteredMeanderGeometry {
        RegisteredMeanderGeometry {
            centerline,
            registered_open_index,
            max_bumps: 2,
        }
    }

    fn empty_open_index() -> SparseCellIndex {
        SparseCellIndex::empty(GRID_HEIGHT)
    }

    impl PlanningFixture {
        fn from_map_and_geometries(
            map: &ObstacleMap,
            registered_geometries: Vec<RegisteredMeanderGeometry>,
        ) -> Self {
            let route_count = registered_geometries
                .iter()
                .map(|geometry| geometry.registered_open_index)
                .max()
                .map(|index| index + 1)
                .unwrap_or(0);
            Self {
                registered_geometries,
                registered_open_cells: vec![FxHashSet::default(); route_count],
                registered_open_indices: (0..route_count).map(|_| empty_open_index()).collect(),
                base_prefix: DenseOccupancyPrefix::from_obstacle_map(map, None),
                grid: grid(),
                grid_width: map.width(),
                grid_height: map.height(),
            }
        }

        fn empty_one() -> Self {
            let map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
            Self::from_map_and_geometries(
                &map,
                vec![registered_geometry(straight_centerline_at(2.5), 0)],
            )
        }
    }

    fn assert_string_error<T>(result: Result<T, String>, expected: &str) {
        match result {
            Ok(_) => panic!("expected error: {expected}"),
            Err(err) => assert_eq!(err, expected),
        }
    }

    /// The planning arguments every registered call takes, at the test
    /// defaults; a rejection row below tweaks one of them.
    #[derive(Clone, Copy)]
    struct PlanningArgs {
        box_depths_um: &'static [f64],
        endpoint_insets_um: &'static [f64],
        min_straight_um: f64,
        max_meander_height_um: f64,
        min_segment_length_um: f64,
        clearance_radius_cells: i32,
    }

    const DEFAULT_ARGS: PlanningArgs = PlanningArgs {
        box_depths_um: DEFAULT_BOX_DEPTHS_UM,
        endpoint_insets_um: DEFAULT_ENDPOINT_INSETS_UM,
        min_straight_um: DEFAULT_MIN_STRAIGHT_UM,
        max_meander_height_um: DEFAULT_MAX_MEANDER_HEIGHT_UM,
        min_segment_length_um: DEFAULT_MIN_SEGMENT_LENGTH_UM,
        clearance_radius_cells: DEFAULT_CLEARANCE_RADIUS_CELLS,
    };

    fn call_requirement_candidates(
        fixture: &PlanningFixture,
        candidate_geometry_indices: &[Vec<usize>],
        candidate_requested_extra_lengths_um: &[f64],
        args: PlanningArgs,
    ) -> Result<RegisteredRequirementResult, String> {
        plan_registered_geometry_requirement_candidates(
            candidate_geometry_indices,
            candidate_requested_extra_lengths_um,
            &fixture.registered_geometries,
            &fixture.registered_open_cells,
            &fixture.registered_open_indices,
            &fixture.base_prefix,
            None,
            &fixture.grid,
            fixture.grid_width,
            fixture.grid_height,
            args.box_depths_um,
            args.endpoint_insets_um,
            false,
            DEFAULT_EFFECTIVE_RADIUS_UM,
            args.min_straight_um,
            args.max_meander_height_um,
            args.min_segment_length_um,
            args.clearance_radius_cells,
            AutoMeanderSidePolicy::Both,
            MeanderPlanningMode::FillBoxMultiBump,
        )
    }

    fn call_request_sequence(
        fixture: &PlanningFixture,
        geometry_indices: &[usize],
        requested_extra_lengths_um: &[f64],
        args: PlanningArgs,
    ) -> Result<RegisteredRequirementResult, String> {
        plan_registered_geometry_request_sequence(
            geometry_indices,
            requested_extra_lengths_um,
            &fixture.registered_geometries,
            &fixture.registered_open_cells,
            &fixture.registered_open_indices,
            &fixture.base_prefix,
            None,
            &fixture.grid,
            fixture.grid_width,
            fixture.grid_height,
            args.box_depths_um,
            args.endpoint_insets_um,
            false,
            DEFAULT_EFFECTIVE_RADIUS_UM,
            args.min_straight_um,
            args.max_meander_height_um,
            args.min_segment_length_um,
            args.clearance_radius_cells,
            AutoMeanderSidePolicy::Both,
            MeanderPlanningMode::FillBoxMultiBump,
        )
    }

    fn call_split_request(
        fixture: &PlanningFixture,
        requested_extra_length_um: f64,
        min_insertable_extra_um: f64,
        max_parts: usize,
        args: PlanningArgs,
    ) -> Result<RegisteredRequirementResult, String> {
        plan_registered_geometry_split_request(
            0,
            requested_extra_length_um,
            min_insertable_extra_um,
            max_parts,
            &fixture.registered_geometries,
            &fixture.registered_open_cells,
            &fixture.registered_open_indices,
            &fixture.base_prefix,
            None,
            &fixture.grid,
            fixture.grid_width,
            fixture.grid_height,
            args.box_depths_um,
            args.endpoint_insets_um,
            false,
            DEFAULT_EFFECTIVE_RADIUS_UM,
            args.min_straight_um,
            args.max_meander_height_um,
            args.min_segment_length_um,
            args.clearance_radius_cells,
            AutoMeanderSidePolicy::Both,
            MeanderPlanningMode::FillBoxMultiBump,
        )
    }

    fn call_final_requests(
        fixture: &PlanningFixture,
        geometry_indices: &[usize],
        requested_extra_lengths_um: &[f64],
    ) -> Result<RegisteredFinalPlanningResult, String> {
        call_final_requests_with_split_config(
            fixture,
            geometry_indices,
            requested_extra_lengths_um,
            1.0,
            4,
        )
    }

    fn call_final_requests_with_split_config(
        fixture: &PlanningFixture,
        geometry_indices: &[usize],
        requested_extra_lengths_um: &[f64],
        min_insertable_extra_um: f64,
        max_split_parts: usize,
    ) -> Result<RegisteredFinalPlanningResult, String> {
        plan_registered_geometry_final_requests(
            geometry_indices,
            requested_extra_lengths_um,
            min_insertable_extra_um,
            max_split_parts,
            &fixture.registered_geometries,
            &fixture.registered_open_cells,
            &fixture.registered_open_indices,
            &fixture.base_prefix,
            None,
            &fixture.grid,
            fixture.grid_width,
            fixture.grid_height,
            DEFAULT_BOX_DEPTHS_UM,
            DEFAULT_ENDPOINT_INSETS_UM,
            false,
            DEFAULT_EFFECTIVE_RADIUS_UM,
            DEFAULT_MIN_STRAIGHT_UM,
            DEFAULT_MAX_MEANDER_HEIGHT_UM,
            DEFAULT_MIN_SEGMENT_LENGTH_UM,
            DEFAULT_CLEARANCE_RADIUS_CELLS,
            AutoMeanderSidePolicy::Both,
            MeanderPlanningMode::FillBoxMultiBump,
        )
    }

    type RejectionCall = fn(&PlanningFixture) -> Result<(), String>;

    /// Every input the four registered calls reject, one row each: the row
    /// is named after the test it replaces, tweaks one input against the
    /// defaults on the one-geometry empty-map fixture and expects the
    /// rejection reason verbatim.
    #[test]
    fn registered_planning_rejects_invalid_inputs() {
        let cases: &[(&str, RejectionCall, &str)] = &[
            (
                "requirement_candidates_rejects_mismatched_candidate_and_length_inputs",
                |f| {
                    call_requirement_candidates(f, &[vec![0], vec![0]], &[1.0], DEFAULT_ARGS)
                        .map(drop)
                },
                "candidate geometry and requested length inputs must have matching lengths",
            ),
            (
                "requirement_candidates_rejects_empty_candidate_list",
                |f| call_requirement_candidates(f, &[], &[], DEFAULT_ARGS).map(drop),
                "candidate list must not be empty",
            ),
            (
                "requirement_candidates_rejects_empty_box_depths",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            box_depths_um: &[],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "box_depths_um must not be empty",
            ),
            (
                "requirement_candidates_rejects_nonpositive_box_depth",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            box_depths_um: &[0.0],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "box_depths_um values must be finite and > 0",
            ),
            (
                "requirement_candidates_rejects_empty_endpoint_insets",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            endpoint_insets_um: &[],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "endpoint_insets_um must not be empty",
            ),
            (
                "requirement_candidates_rejects_negative_endpoint_inset",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            endpoint_insets_um: &[-1.0],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "endpoint_insets_um values must be finite and >= 0",
            ),
            (
                "requirement_candidates_rejects_nonpositive_requested_length",
                |f| call_requirement_candidates(f, &[vec![0]], &[0.0], DEFAULT_ARGS).map(drop),
                "candidate requested lengths must be > 0",
            ),
            (
                "requirement_candidates_rejects_negative_min_straight",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            min_straight_um: -1.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "min_straight_um must be >= 0",
            ),
            (
                "requirement_candidates_rejects_nonpositive_max_meander_height",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            max_meander_height_um: 0.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "max_meander_height_um must be > 0",
            ),
            (
                "requirement_candidates_rejects_nonpositive_min_segment_length",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            min_segment_length_um: 0.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "min_segment_length_um must be > 0",
            ),
            (
                "requirement_candidates_rejects_negative_clearance_radius",
                |f| {
                    call_requirement_candidates(
                        f,
                        &[vec![0]],
                        &[1.0],
                        PlanningArgs {
                            clearance_radius_cells: -1,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "clearance_radius_cells must be >= 0",
            ),
            (
                "requirement_candidates_rejects_empty_candidate_bundle",
                |f| call_requirement_candidates(f, &[vec![]], &[1.0], DEFAULT_ARGS).map(drop),
                "candidate bundles must not be empty",
            ),
            (
                "request_sequence_rejects_mismatched_geometry_and_length_inputs",
                |f| call_request_sequence(f, &[0, 0], &[1.0], DEFAULT_ARGS).map(drop),
                "geometry and requested length inputs must have matching lengths",
            ),
            (
                "request_sequence_rejects_empty_geometry_sequence",
                |f| call_request_sequence(f, &[], &[], DEFAULT_ARGS).map(drop),
                "geometry sequence must not be empty",
            ),
            (
                "request_sequence_rejects_empty_box_depths",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            box_depths_um: &[],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "box_depths_um must not be empty",
            ),
            (
                "request_sequence_rejects_nonpositive_box_depth",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            box_depths_um: &[0.0],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "box_depths_um values must be finite and > 0",
            ),
            (
                "request_sequence_rejects_empty_endpoint_insets",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            endpoint_insets_um: &[],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "endpoint_insets_um must not be empty",
            ),
            (
                "request_sequence_rejects_negative_endpoint_inset",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            endpoint_insets_um: &[-1.0],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "endpoint_insets_um values must be finite and >= 0",
            ),
            (
                "request_sequence_rejects_nonpositive_requested_length",
                |f| call_request_sequence(f, &[0], &[0.0], DEFAULT_ARGS).map(drop),
                "requested lengths must be > 0",
            ),
            (
                "request_sequence_rejects_negative_min_straight",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            min_straight_um: -1.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "min_straight_um must be >= 0",
            ),
            (
                "request_sequence_rejects_nonpositive_max_meander_height",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            max_meander_height_um: 0.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "max_meander_height_um must be > 0",
            ),
            (
                "request_sequence_rejects_nonpositive_min_segment_length",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            min_segment_length_um: 0.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "min_segment_length_um must be > 0",
            ),
            (
                "request_sequence_rejects_negative_clearance_radius",
                |f| {
                    call_request_sequence(
                        f,
                        &[0],
                        &[1.0],
                        PlanningArgs {
                            clearance_radius_cells: -1,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "clearance_radius_cells must be >= 0",
            ),
            (
                "split_request_rejects_nonpositive_requested_extra_length",
                |f| call_split_request(f, 0.0, 1.0, 4, DEFAULT_ARGS).map(drop),
                "requested extra length must be finite and > 0",
            ),
            (
                "split_request_rejects_nonpositive_min_insertable_extra",
                |f| call_split_request(f, 4.0, 0.0, 4, DEFAULT_ARGS).map(drop),
                "minimum insertable extra length must be finite and > 0",
            ),
            (
                "split_request_rejects_max_parts_less_than_two",
                |f| call_split_request(f, 4.0, 1.0, 1, DEFAULT_ARGS).map(drop),
                "max_parts must be >= 2",
            ),
            (
                "split_request_rejects_empty_box_depths",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            box_depths_um: &[],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "box_depths_um must not be empty",
            ),
            (
                "split_request_rejects_nonpositive_box_depth",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            box_depths_um: &[0.0],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "box_depths_um values must be finite and > 0",
            ),
            (
                "split_request_rejects_empty_endpoint_insets",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            endpoint_insets_um: &[],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "endpoint_insets_um must not be empty",
            ),
            (
                "split_request_rejects_negative_endpoint_inset",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            endpoint_insets_um: &[-1.0],
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "endpoint_insets_um values must be finite and >= 0",
            ),
            (
                "split_request_rejects_negative_min_straight",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            min_straight_um: -1.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "min_straight_um must be >= 0",
            ),
            (
                "split_request_rejects_nonpositive_max_meander_height",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            max_meander_height_um: 0.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "max_meander_height_um must be > 0",
            ),
            (
                "split_request_rejects_nonpositive_min_segment_length",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            min_segment_length_um: 0.0,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "min_segment_length_um must be > 0",
            ),
            (
                "split_request_rejects_negative_clearance_radius",
                |f| {
                    call_split_request(
                        f,
                        4.0,
                        1.0,
                        4,
                        PlanningArgs {
                            clearance_radius_cells: -1,
                            ..DEFAULT_ARGS
                        },
                    )
                    .map(drop)
                },
                "clearance_radius_cells must be >= 0",
            ),
            (
                "split_request_rejects_unsplittable_legal_chunks",
                |f| call_split_request(f, 1.0, 10.0, 4, DEFAULT_ARGS).map(drop),
                "requested extra length cannot be split into legal chunks",
            ),
            (
                "final_requests_rejects_mismatched_geometry_and_length_inputs",
                |f| call_final_requests(f, &[0, 0], &[1.0]).map(drop),
                "geometry and requested length inputs must have matching lengths",
            ),
        ];
        for (name, call, expected) in cases {
            let fixture = PlanningFixture::empty_one();
            match call(&fixture) {
                Ok(()) => panic!("{name}: expected the rejection {expected:?}"),
                Err(err) => assert_eq!(err, *expected, "{name}"),
            }
        }
    }

    #[test]
    fn request_sequence_plans_single_geometry_on_empty_map() {
        let fixture = PlanningFixture::empty_one();
        let result = call_request_sequence(&fixture, &[0], &[1.0], DEFAULT_ARGS)
            .expect("empty map should support registered sequence planning");

        assert_eq!(result.selected_candidate_index, Some(0));
        assert_eq!(result.status(), "planned");
        assert_eq!(result.candidate_results.len(), 1);
        assert!(!result.candidate_results[0].plans.is_empty());
    }

    #[test]
    fn requirement_candidates_falls_back_to_later_feasible_candidate() {
        let mut map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
        for x in 1..=5 {
            assert!(map.add_static_cell(x, 3));
            assert!(map.add_static_cell(x, 1));
        }
        let fixture = PlanningFixture::from_map_and_geometries(
            &map,
            vec![
                registered_geometry(straight_centerline_at(2.5), 0),
                registered_geometry(straight_centerline_at(10.5), 1),
            ],
        );

        let result =
            call_requirement_candidates(&fixture, &[vec![0], vec![1]], &[1.0, 1.0], DEFAULT_ARGS)
                .expect("second registered geometry should remain feasible");

        assert_eq!(result.selected_candidate_index, Some(1));
        assert_eq!(result.candidate_results.len(), 2);
        assert_eq!(result.candidate_results[0].status(), "no_candidate");
        assert_eq!(result.candidate_results[1].status(), "planned");
    }

    #[test]
    fn split_request_success_reports_part_count_as_selected_candidate_index() {
        let map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
        let fixture = PlanningFixture::from_map_and_geometries(
            &map,
            vec![registered_geometry(vec![(1.5, 10.5), (15.5, 10.5)], 0)],
        );
        let result = call_split_request(&fixture, 2.0, 0.5, 4, DEFAULT_ARGS)
            .expect("empty map should support the first legal split");

        assert_eq!(result.selected_candidate_index, Some(2));
        assert_eq!(result.candidate_results.len(), 1);
        assert_eq!(result.candidate_results[0].candidate_index, 2);
        assert_eq!(result.candidate_results[0].plans.len(), 2);
    }

    #[test]
    fn final_requests_empty_input_uses_none_fast_path() {
        let fixture = PlanningFixture::empty_one();
        let result = call_final_requests(&fixture, &[], &[])
            .expect("empty final request input should use the none fast path");

        assert_eq!(result.planning_mode, "none");
        assert!(result.plan_input_indices.is_empty());
        assert_eq!(result.result.selected_candidate_index, Some(0));
        assert_eq!(result.result.candidate_results.len(), 1);
        assert!(result.result.candidate_results[0].plans.is_empty());
    }

    #[test]
    fn final_requests_direct_sequence_success_reports_sequence_mode() {
        let fixture = PlanningFixture::empty_one();
        let geometry_indices = [0];
        let result = call_final_requests(&fixture, &geometry_indices, &[1.0])
            .expect("empty map should support final request sequence planning");

        assert_eq!(result.planning_mode, "rust_registered_sequence");
        assert_eq!(
            result.plan_input_indices,
            (0..geometry_indices.len()).collect::<Vec<_>>()
        );
    }

    /// Two short edges one cell apart, walled in above and below: each has
    /// room for its meander alone, and only in the row between them. As a
    /// sequence they do not plan, and edge by edge the second one must not
    /// take the box of the first: it has no room left, and no split of it
    /// has either.
    #[test]
    fn final_requests_per_edge_keeps_clear_of_the_edges_planned_before() {
        let mut map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
        for x in 0..GRID_WIDTH {
            for y in (0..10).chain(12..GRID_HEIGHT) {
                map.add_static_cell(x, y);
            }
        }
        let fixture = PlanningFixture::from_map_and_geometries(
            &map,
            vec![
                registered_geometry(vec![(1.5, 10.5), (3.5, 10.5)], 0),
                registered_geometry(vec![(1.5, 11.5), (3.5, 11.5)], 1),
            ],
        );
        for alone in [0usize, 1] {
            let result =
                call_final_requests(&fixture, &[alone], &[1.0]).expect("one edge alone plans");
            assert_eq!(result.result.selected_candidate_index, Some(0));
        }

        // Before the boxes were carried along, this planned both edges
        // into the same box.
        assert_string_error(
            call_final_requests(&fixture, &[0, 1], &[1.0, 1.0]).map(|_| ()),
            "requested extra length cannot be split into legal chunks",
        );
    }

    #[test]
    fn final_requests_falls_back_to_split_route_runs_when_direct_sequence_fails() {
        let map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
        let fixture = PlanningFixture::from_map_and_geometries(
            &map,
            vec![registered_geometry(vec![(1.5, 10.5), (15.5, 10.5)], 0)],
        );

        // 4 um in one meander needs A = 4/2 + r(4 - pi) = 2.17 um of depth,
        // more than the 1.6 um box; two 2 um chunks need 1.17 um each.
        let result = call_final_requests_with_split_config(&fixture, &[0], &[4.0], 0.5, 4)
            .expect("split fallback should plan two insertable chunks");

        assert_eq!(result.planning_mode, "rust_registered_split_route_runs");
        assert_eq!(result.plan_input_indices, vec![0, 0]);
        assert_eq!(result.result.selected_candidate_index, Some(0));
        assert_eq!(result.result.candidate_results.len(), 1);
        assert_eq!(result.result.candidate_results[0].plans.len(), 2);
    }

    fn call_requirement_requests(
        fixture: &PlanningFixture,
        candidate_geometry_indices: &[Vec<usize>],
        candidate_requested_extra_lengths_um: &[Vec<f64>],
        split_fallback: Option<SplitFallbackRequest>,
    ) -> Result<RegisteredRequirementRequestsResult, String> {
        plan_registered_geometry_requirement_requests(
            candidate_geometry_indices,
            candidate_requested_extra_lengths_um,
            split_fallback,
            &fixture.registered_geometries,
            &fixture.registered_open_cells,
            &fixture.registered_open_indices,
            &fixture.base_prefix,
            None,
            &fixture.grid,
            fixture.grid_width,
            fixture.grid_height,
            DEFAULT_BOX_DEPTHS_UM,
            DEFAULT_ENDPOINT_INSETS_UM,
            false,
            DEFAULT_EFFECTIVE_RADIUS_UM,
            DEFAULT_MIN_STRAIGHT_UM,
            DEFAULT_MAX_MEANDER_HEIGHT_UM,
            DEFAULT_MIN_SEGMENT_LENGTH_UM,
            DEFAULT_CLEARANCE_RADIUS_CELLS,
            AutoMeanderSidePolicy::Both,
            MeanderPlanningMode::FillBoxMultiBump,
        )
    }

    #[test]
    fn requirement_requests_reject_a_per_edge_length_vector_of_the_wrong_size() {
        let fixture = PlanningFixture::empty_one();
        assert_string_error(
            call_requirement_requests(&fixture, &[vec![0]], &[vec![1.0, 1.0]], None),
            "candidate geometry and requested length inputs must have matching lengths",
        );
        assert_string_error(
            call_requirement_requests(&fixture, &[], &[], None),
            "candidate list must not be empty",
        );
    }

    #[test]
    fn requirement_requests_plan_one_bundle_with_per_edge_totals() {
        let map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
        let fixture = PlanningFixture::from_map_and_geometries(
            &map,
            vec![
                registered_geometry(vec![(1.5, 2.5), (15.5, 2.5)], 0),
                registered_geometry(vec![(1.5, 10.5), (15.5, 10.5)], 1),
            ],
        );
        let result = call_requirement_requests(&fixture, &[vec![0, 1]], &[vec![1.0, 2.0]], None)
            .expect("two straight geometries on an empty map plan as one bundle");

        assert_eq!(result.planning_mode, "rust_registered_candidate");
        assert_eq!(result.split_part_count, None);
        assert_eq!(result.result.selected_candidate_index, Some(0));
        let plans = &result.result.candidate_results[0].plans;
        assert_eq!(plans.len(), 2);
        assert!((plans[0].plan.plan.inserted_extra_length_um - 1.0).abs() <= 1.0e-6);
        assert!((plans[1].plan.plan.inserted_extra_length_um - 2.0).abs() <= 1.0e-6);
    }

    #[test]
    fn requirement_requests_fall_back_to_the_same_edge_split() {
        let map = ObstacleMap::new(GRID_WIDTH, GRID_HEIGHT);
        let fixture = PlanningFixture::from_map_and_geometries(
            &map,
            vec![registered_geometry(vec![(1.5, 10.5), (15.5, 10.5)], 0)],
        );
        // 4 um in one meander needs A = 4/2 + r(4 - pi) = 2.17 um of depth,
        // more than the 1.6 um box; two 2 um chunks need 1.17 um each.
        let split = SplitFallbackRequest {
            geometry_index: 0,
            requested_extra_length_um: 4.0,
            min_insertable_extra_um: 0.5,
            max_parts: 4,
        };
        let result = call_requirement_requests(&fixture, &[vec![0]], &[vec![4.0]], Some(split))
            .expect("the split fallback should plan two chunks");

        assert_eq!(result.planning_mode, "rust_registered_split_route_runs");
        assert_eq!(result.split_part_count, Some(2));
        // the one candidate failed, the split's first part count follows it
        assert_eq!(result.result.selected_candidate_index, Some(1));
        assert_eq!(result.result.candidate_results.len(), 2);
        assert_eq!(result.result.candidate_results[0].status(), "no_candidate");
        assert_eq!(result.result.candidate_results[1].candidate_index, 1);
        assert_eq!(result.result.candidate_results[1].plans.len(), 2);

        // without candidates the split is the only attempt
        let only_split = call_requirement_requests(&fixture, &[], &[], Some(split))
            .expect("a split-only request plans");
        assert_eq!(only_split.planning_mode, "rust_registered_split_route_runs");
        assert_eq!(only_split.result.selected_candidate_index, Some(0));

        // a request that cannot be cut into two legal chunks keeps the failure
        let unsplittable = SplitFallbackRequest {
            min_insertable_extra_um: 3.0,
            ..split
        };
        let kept =
            call_requirement_requests(&fixture, &[vec![0]], &[vec![4.0]], Some(unsplittable))
                .expect("an unsplittable fallback is no error");
        assert_eq!(kept.planning_mode, "none");
        assert_eq!(kept.result.selected_candidate_index, None);
        assert_eq!(kept.result.candidate_results.len(), 1);
    }
}

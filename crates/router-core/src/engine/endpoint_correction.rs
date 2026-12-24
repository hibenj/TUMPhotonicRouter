use rustc_hash::FxHashSet;

use crate::config::NetNameTrace;
use crate::geometry_realization::{
    anchored_tilt_scale_candidate as anchored_tilt_scale_candidate_rs,
    centerline_to_port_corrected_centerline_with_options as centerline_to_port_corrected_centerline_with_options_rs,
    distance as distance_rs,
    full_straight_offset_bump_candidates as full_straight_offset_bump_candidates_rs,
    full_straight_offset_bump_candidates_for_centerline as full_straight_offset_bump_candidates_for_centerline_rs,
    generate_waveguide_polygon as generate_waveguide_polygon_rs,
    route_to_port_corrected_centerline_second_try,
    route_to_port_corrected_centerline_with_options_and_collision_check,
    route_to_primitive_centerline as route_to_primitive_centerline_rs, GeometryError,
    GeometryGridSpec, OffsetBumpCandidate, SecondTryLimits, SecondTryRefusal,
};
use crate::obstacle_map::{pack_xy, unpack_xy, CellKey};
use crate::search::astar::crossing_rules::{TerminalBumpAxis, TerminalBumpGuard};
use crate::search::state::{RouteResult, State};
use crate::static_obstacle_builder::{rasterize_polygon, sample_polyline_cells, StaticGridSpec};

use crate::engine::*;

/// Cells a realized centerline occupies: the waveguide polygon's cell-center
/// rasterization unioned with every cell the centerline itself passes through.
///
/// The center-only rasterization alone misses a thin guide realized between
/// cell centers (an endpoint correction that slides a 290 um vertical 2.5 um
/// sideways produced exactly that in `benes_16x16` grid mode, 2026-08-27: the
/// candidate rasterized to zero cells, the collision check saw nothing, and
/// two nets were committed on top of each other).
/// Grid footprint of a realized centerline at two granularities.
///
/// `center` is the waveguide polygon's cell-center rasterization -- the
/// granularity every other static-obstacle decision (openings, primitive
/// footprints) is made at, so it is what static checks compare against.
/// `occupied` additionally contains every cell the centerline itself passes
/// through, so a thin guide realized between cell centers is still visible to
/// dynamic (other-net) checks and gets registered when it is committed.
pub(crate) struct CenterlineCells {
    pub(crate) center: Vec<(i32, i32)>,
    pub(crate) occupied: Vec<(i32, i32)>,
}

impl CenterlineCells {
    pub(crate) fn is_center_cell(&self, cell: (i32, i32)) -> bool {
        self.center.binary_search(&cell).is_ok()
    }
}

pub(crate) fn centerline_core_cells(
    centerline: &[(f64, f64)],
    width_um: f64,
    static_grid: &StaticGridSpec,
) -> Result<CenterlineCells, GeometryError> {
    let polygon = generate_waveguide_polygon_rs(centerline, width_um)?;
    let center_keys = rasterize_polygon(&polygon, static_grid);
    let mut occupied_keys = center_keys.clone();
    occupied_keys.extend(sample_polyline_cells(centerline, static_grid));
    let mut center: Vec<(i32, i32)> = center_keys.into_iter().map(unpack_xy).collect();
    center.sort_unstable();
    let mut occupied: Vec<(i32, i32)> = occupied_keys.into_iter().map(unpack_xy).collect();
    occupied.sort_unstable();
    Ok(CenterlineCells { center, occupied })
}

pub(crate) fn compact_bump_portion(
    centerline: &[(f64, f64)],
    placement_is_start: bool,
) -> &[(f64, f64)] {
    if centerline.len() <= 2 {
        return centerline;
    }
    if placement_is_start {
        &centerline[..centerline.len() - 1]
    } else {
        &centerline[1..]
    }
}

/// Added to the half cell a line of the second try may lie beyond the
/// routable box, as the photonic verification adds it
/// (`_verify_routes_inside_routable_bbox`): a line on the centre of the
/// cell that holds the bound is inside whatever the rounding says.
const CHIP_TOLERANCE_ROUNDING_UM: f64 = 1.0e-6;

/// What the checks of one correction candidate read.
struct CandidateChecks<'a> {
    net_id: u64,
    width_um: f64,
    static_grid: &'a StaticGridSpec,
    opened_keys: &'a FxHashSet<CellKey>,
    clearance_exempt_keys: &'a FxHashSet<CellKey>,
    /// Static cells the candidate may lie on besides the opened ones.
    static_exempt_keys: Option<&'a FxHashSet<CellKey>>,
}

/// One checked correction of a centerline segment: the segment and what
/// the checks read.
struct SegmentCorrection<'a> {
    net_id: u64,
    centerline: &'a [(f64, f64)],
    width_um: f64,
    core_radius_cells: i32,
    clearance_exempt_cells: &'a [(i32, i32)],
    source_port_um: Option<(f64, f64)>,
    target_port_um: Option<(f64, f64)>,
    static_grid: StaticGridSpec,
    opened_keys: FxHashSet<CellKey>,
    clearance_exempt_keys: FxHashSet<CellKey>,
    trace_endpoint_bumps: bool,
}

/// One checked endpoint correction: the route to correct and what the
/// checks and the commit read.
struct EndpointCorrection<'a> {
    net_id: u64,
    route: &'a RouteResult,
    width_um: f64,
    core_radius_cells: i32,
    clearance_exempt_cells: &'a [(i32, i32)],
    source_port_um: Option<(f64, f64)>,
    target_port_um: Option<(f64, f64)>,
    /// Commit the corrected cells and record the route; only test otherwise.
    commit_to_router: bool,
    grid: GeometryGridSpec,
    static_grid: StaticGridSpec,
    opened_keys: FxHashSet<CellKey>,
    clearance_exempt_keys: FxHashSet<CellKey>,
}

impl EndpointCorrection<'_> {
    fn candidate_checks(&self) -> CandidateChecks<'_> {
        CandidateChecks {
            net_id: self.net_id,
            width_um: self.width_um,
            static_grid: &self.static_grid,
            opened_keys: &self.opened_keys,
            clearance_exempt_keys: &self.clearance_exempt_keys,
            static_exempt_keys: None,
        }
    }
}

impl Router {
    pub(crate) fn terminal_bump_guard_for_target(
        &self,
        target: State,
        target_port_um: Option<(f64, f64)>,
    ) -> Option<TerminalBumpGuard> {
        let target_port_um = target_port_um?;
        let grid_size = self.grid.grid_size_um;
        if !grid_size.is_finite() || grid_size <= 0.0 {
            return None;
        }
        let port_grid_x = (target_port_um.0 - self.grid.origin_x_um) / grid_size;
        let port_grid_y = (target_port_um.1 - self.grid.origin_y_um) / grid_size;
        if !port_grid_x.is_finite() || !port_grid_y.is_finite() {
            return None;
        }

        let target_center_x = f64::from(target.x) + 0.5;
        let target_center_y = f64::from(target.y) + 0.5;
        let required_bump_cells = 4 * self.primitive_cfg.bend_radius_cells.max(0);
        if required_bump_cells <= 0 {
            return None;
        }

        let eps = 1.0e-6;
        match target.angle % 8 {
            // Horizontal approach: only vertical grid snap offset requires a terminal bump.
            0 | 4 if (port_grid_y - target_center_y).abs() > eps => Some(TerminalBumpGuard {
                axis: TerminalBumpAxis::Horizontal,
                target_axis_coord: f64::from(target.y),
                target_along_coord: f64::from(target.x),
                required_bump_cells,
            }),
            // Vertical approach: only horizontal grid snap offset requires a terminal bump.
            2 | 6 if (port_grid_x - target_center_x).abs() > eps => Some(TerminalBumpGuard {
                axis: TerminalBumpAxis::Vertical,
                target_axis_coord: f64::from(target.x),
                target_along_coord: f64::from(target.y),
                required_bump_cells,
            }),
            _ => None,
        }
    }

    pub(crate) fn route_port_corrected_centerline_checked_and_commit_native(
        &mut self,
        request: &EndpointCorrectionRequest<'_>,
        route: &RouteResult,
        allow_unchecked_fallback: bool,
        commit_to_router: bool,
    ) -> Result<NativeEndpointCorrection, String> {
        let EndpointCorrectionRequest {
            net_id,
            width_um,
            core_radius_cells,
            opened_cells,
            clearance_exempt_cells,
            source_port_um,
            target_port_um,
        } = *request;
        let correction = EndpointCorrection {
            net_id,
            route,
            width_um,
            core_radius_cells,
            clearance_exempt_cells,
            source_port_um,
            target_port_um,
            commit_to_router,
            grid: GeometryGridSpec::new(
                self.grid.grid_size_um,
                self.grid.origin_x_um,
                self.grid.origin_y_um,
            )
            .map_err(|err| err.to_string())?,
            static_grid: static_grid_from_grid_spec(&self.grid),
            opened_keys: pack_cells(opened_cells),
            clearance_exempt_keys: pack_cells(clearance_exempt_cells),
        };
        let candidates = full_straight_offset_bump_candidates_rs(
            route,
            &self.primitives,
            &correction.grid,
            source_port_um,
            target_port_um,
        )
        .map_err(|err| err.to_string())?;
        if candidates.is_empty() {
            return self.correct_endpoint_without_bump(&correction, allow_unchecked_fallback);
        }
        self.correct_endpoint_with_bump(&correction, candidates)
    }

    /// The correction of a route that has no full-straight offset bump (a
    /// diagonal or already-bent baseline): the corrected centerline, checked
    /// against the static cells and the other nets and, when asked,
    /// committed in place of the route. When the chain of the correction
    /// gives no centerline because no straight piece of the route takes up
    /// an offset (`GeometryError::NoStraightPieceForPortOffset`), and only
    /// then, the second try is taken (`second_try_corrected_centerline`);
    /// when that gives none either, the error is the chain's with the
    /// second try's reason behind it. Any other error of the chain is
    /// returned as it is.
    fn correct_endpoint_without_bump(
        &mut self,
        correction: &EndpointCorrection<'_>,
        allow_unchecked_fallback: bool,
    ) -> Result<NativeEndpointCorrection, String> {
        let (centerline, second_try) = match self
            .collision_checked_corrected_centerline(correction, allow_unchecked_fallback)
        {
            Ok(centerline) => (centerline, false),
            Err(first @ GeometryError::NoStraightPieceForPortOffset) => {
                match self.second_try_corrected_centerline(correction) {
                    Ok(centerline) => (centerline, true),
                    Err(refusal) => return Err(format!("{first} (second try: {refusal})")),
                }
            }
            Err(other) => return Err(other.to_string()),
        };
        let corrected_cells =
            centerline_core_cells(&centerline, correction.width_um, &correction.static_grid)
                .map_err(|err| err.to_string())?;
        let unbumped = |centerline| NativeEndpointCorrection {
            centerline,
            committed_bump: false,
            candidate_index: None,
            candidate_label: None,
            second_try,
        };
        if corrected_cells.occupied.is_empty() {
            return Ok(unbumped(centerline));
        }
        self.check_corrected_cells_static(correction, &corrected_cells)?;
        self.commit_corrected_cells(correction, &centerline, &corrected_cells)?;
        if correction.commit_to_router {
            self.record_corrected_route(
                correction,
                &centerline,
                "Failed to record endpoint-corrected route centerline",
            )?;
        }
        Ok(unbumped(centerline))
    }

    /// The port-corrected centerline of the route, each candidate of the
    /// correction tested against the other nets' committed geometry.
    fn collision_checked_corrected_centerline(
        &self,
        correction: &EndpointCorrection<'_>,
        allow_unchecked_fallback: bool,
    ) -> Result<Vec<(f64, f64)>, GeometryError> {
        let net_id = correction.net_id;
        // Give any candidate-trying strategy inside this call
        // (currently only try_apply_45_degree_endpoint_delta_correction)
        // the ability to skip a candidate that dynamically collides with
        // another net's already-committed geometry and try its next
        // candidate instead, rather than only being caught by this
        // function's own post-construction check below (which can only
        // reject, not retry). Without this, that strategy can produce a
        // colliding candidate with no alternative to fall back to (traced
        // on multiportmmi_16x16's n_196/n_203). The post-construction
        // check below still runs as a defense-in-depth backstop.
        let trace_net =
            self.router_config.diagnostics.trace_endpoint_correction_net == Some(net_id);
        let candidate_collision_check = |candidate: &[(f64, f64)]| -> bool {
            let Ok(candidate_cells) =
                centerline_core_cells(candidate, correction.width_um, &correction.static_grid)
            else {
                return false;
            };
            let blockers = self
                .realized_dynamic_blockers(
                    net_id,
                    candidate,
                    &candidate_cells,
                    &correction.clearance_exempt_keys,
                    correction.width_um,
                    &correction.static_grid,
                )
                .blockers;
            if trace_net {
                let owners = sorted_other_owners_for_cells(&self.obstacle_map, &blockers, net_id);
                eprintln!(
                    "endpoint_correction_trace net={net_id} candidate_points={} core_cells={} dynamic_blockers={} owners={owners:?} blocker_bbox={} candidate_bbox=({:.3},{:.3})-({:.3},{:.3})",
                    candidate.len(),
                    candidate_cells.occupied.len(),
                    blockers.len(),
                    format_bbox(&blockers),
                    candidate.iter().map(|p| p.0).fold(f64::INFINITY, f64::min),
                    candidate.iter().map(|p| p.1).fold(f64::INFINITY, f64::min),
                    candidate.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max),
                    candidate.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max),
                );
            }
            blockers.is_empty()
        };
        route_to_port_corrected_centerline_with_options_and_collision_check(
            correction.route,
            &self.primitives,
            &correction.grid,
            correction.source_port_um,
            correction.target_port_um,
            allow_unchecked_fallback,
            Some(&candidate_collision_check),
        )
    }

    /// The second try of the correction of a route: a centerline that only
    /// changes the lengths of the route's straight pieces, the pieces
    /// inside its turns and between two turns among them, and that stays
    /// in the chip, off the static cells and off the other nets. A router
    /// that was not told its chip (`set_routable_bbox_um`) takes no second
    /// try. A point may lie half a cell beyond the box, as the photonic
    /// verification allows: the keep-out band at the chip boundary starts
    /// at the cell that holds the bound.
    fn second_try_corrected_centerline(
        &self,
        correction: &EndpointCorrection<'_>,
    ) -> Result<Vec<(f64, f64)>, SecondTryRefusal> {
        let chip_box_um = self
            .routable_bbox_um
            .ok_or(SecondTryRefusal::ChipNotKnown)?;
        let is_free = |line: &[(f64, f64)]| -> bool {
            let Ok(cells) =
                centerline_core_cells(line, correction.width_um, &correction.static_grid)
            else {
                return false;
            };
            self.check_corrected_cells_static(correction, &cells)
                .is_ok()
                && self
                    .realized_dynamic_blockers(
                        correction.net_id,
                        line,
                        &cells,
                        &correction.clearance_exempt_keys,
                        correction.width_um,
                        &correction.static_grid,
                    )
                    .blockers
                    .is_empty()
        };
        route_to_port_corrected_centerline_second_try(
            correction.route,
            &self.primitives,
            &correction.grid,
            correction.source_port_um,
            correction.target_port_um,
            &SecondTryLimits {
                chip_box_um,
                chip_tolerance_um: 0.5 * self.grid.grid_size_um + CHIP_TOLERANCE_ROUNDING_UM,
                is_free: &is_free,
            },
        )
    }

    /// A corrected centerline stays on the map and off the static cells,
    /// the opened cells and the cells of the route it replaces aside.
    fn check_corrected_cells_static(
        &self,
        correction: &EndpointCorrection<'_>,
        corrected_cells: &CenterlineCells,
    ) -> Result<(), String> {
        let route = correction.route;
        let (width, height) = (self.grid.width as i32, self.grid.height as i32);
        let fallback_core_cells =
            || route_core_cells(&route.cells, correction.core_radius_cells, width, height);
        let old_core_cells =
            match route_to_primitive_centerline_rs(route, &self.primitives, &correction.grid) {
                Ok(old_centerline) => centerline_core_cells(
                    &old_centerline,
                    correction.width_um,
                    &correction.static_grid,
                )
                .map(|cells| cells.occupied)
                .unwrap_or_else(|_| fallback_core_cells()),
                Err(_) => fallback_core_cells(),
            };
        let old_core_keys = pack_cells(&old_core_cells);
        let out_of_bounds: Vec<(i32, i32)> = corrected_cells
            .occupied
            .iter()
            .copied()
            .filter(|&(x, y)| !self.obstacle_map.in_bounds(x, y))
            .collect();
        let static_blockers: Vec<(i32, i32)> = corrected_cells
            .center
            .iter()
            .copied()
            .filter(|&(x, y)| {
                let key = pack_xy(x, y);
                self.obstacle_map.in_bounds(x, y)
                    && self.obstacle_map.is_static_blocked(x, y)
                    && !correction.opened_keys.contains(&key)
                    && !old_core_keys.contains(&key)
            })
            .collect();
        if !out_of_bounds.is_empty() || !static_blockers.is_empty() {
            return Err(format!(
                "Endpoint correction commit rejected: out_of_bounds={} out_of_bounds_bbox={} static_overlap={} static_bbox={} core_cells={} core_bbox={}",
                out_of_bounds.len(),
                format_bbox(&out_of_bounds),
                static_blockers.len(),
                format_bbox(&static_blockers),
                corrected_cells.occupied.len(),
                format_bbox(&corrected_cells.occupied),
            ));
        }
        Ok(())
    }

    /// Commit the corrected cells (or, without `commit_to_router`, test
    /// that they could be committed) with no other net under them.
    fn commit_corrected_cells(
        &mut self,
        correction: &EndpointCorrection<'_>,
        centerline: &[(f64, f64)],
        corrected_cells: &CenterlineCells,
    ) -> Result<(), String> {
        let net_id = correction.net_id;
        let corrected_core_cells = &corrected_cells.occupied;
        // This branch (no full-straight-offset-bump candidates, i.e. a
        // diagonal or already-bent baseline) is only ever reached for a
        // net the caller has already excluded from crossing handling
        // (`_apply_checked_endpoint_corrections_for_net_ids`/
        // `_apply_checked_fanout_stub_endpoint_corrections_for_net_ids`
        // both skip any net_id in `crossing_net_ids` before calling
        // here), so there is no expected-partner concept to allow for:
        // any other net occupying this candidate's own corrected core
        // cells is a genuine, un-anticipated collision, not a legitimate
        // crossing partner. `commit_route_with_clearance_and_allowed_core_overlap_cells`
        // exists precisely to allow overlap with an independently-known
        // partner set (see its own doc comment). An allow-list built by
        // scanning the candidate's own cells for whoever already occupies
        // them would self-authorize exactly the collision the check
        // exists to catch (seen as multiportmmi_16x16's n_196/n_197
        // cross_net_waveguide_overlap). Use the strict variant instead,
        // matching the case-4 bump candidate loop below, which never
        // allows overlap.
        let corrected_blocked_cells = inflate_route_cells(
            corrected_core_cells,
            correction.core_radius_cells,
            self.grid.width as i32,
            self.grid.height as i32,
        );
        let realized_blockers = self.realized_dynamic_blockers(
            net_id,
            centerline,
            corrected_cells,
            &correction.clearance_exempt_keys,
            correction.width_um,
            &correction.static_grid,
        );
        let commit_ok = realized_blockers.blockers.is_empty()
            && self.commit_or_test_cells(
                correction,
                corrected_core_cells,
                &corrected_blocked_cells,
                correction.clearance_exempt_cells,
                &realized_blockers,
            );
        if !commit_ok {
            let commit_dynamic_blockers = &realized_blockers.blockers;
            let owners =
                sorted_other_owners_for_cells(&self.obstacle_map, commit_dynamic_blockers, net_id);
            return Err(format!(
                "Endpoint correction commit rejected after validation: dynamic_overlap={} owners={owners:?} dynamic_bbox={} core_cells={} core_bbox={}",
                commit_dynamic_blockers.len(),
                format_bbox(commit_dynamic_blockers),
                corrected_core_cells.len(),
                format_bbox(corrected_core_cells),
            ));
        }
        Ok(())
    }

    /// Commit the cells for the net, or only test the commit when the
    /// correction is not to be committed.
    fn commit_or_test_cells(
        &mut self,
        correction: &EndpointCorrection<'_>,
        core_cells: &[(i32, i32)],
        blocked_cells: &[(i32, i32)],
        clearance_exempt_cells: &[(i32, i32)],
        realized_blockers: &RealizedDynamicBlockers,
    ) -> bool {
        if correction.commit_to_router {
            self.obstacle_map
                .commit_route_with_clearance_and_allowed_core_overlap_cells(
                    correction.net_id,
                    core_cells,
                    blocked_cells,
                    clearance_exempt_cells,
                    &realized_blockers.shared_clear_nets,
                    realized_blockers.allowed_overlap_cells(),
                )
        } else {
            self.obstacle_map
                .can_commit_route_with_clearance_and_allowed_core_overlap_cells(
                    correction.net_id,
                    core_cells,
                    blocked_cells,
                    clearance_exempt_cells,
                    &realized_blockers.shared_clear_nets,
                    realized_blockers.allowed_overlap_cells(),
                )
        }
    }

    /// The router's records of a net after its corrected cells are
    /// committed: crossing events, centerlines, opened cells, guidance.
    /// A route whose centerline cannot be recorded or whose crossings are
    /// not valid is rolled back.
    fn record_corrected_route(
        &mut self,
        correction: &EndpointCorrection<'_>,
        centerline: &[(f64, f64)],
        record_error: &str,
    ) -> Result<(), String> {
        let EndpointCorrection {
            net_id,
            route,
            source_port_um,
            target_port_um,
            ..
        } = *correction;
        self.remove_crossing_events_for_net(net_id);
        self.register_geometric_crossing_events_for_route(
            net_id,
            route,
            source_port_um,
            target_port_um,
        );
        if self
            .remember_committed_route_centerlines_with_ports(
                net_id,
                route,
                source_port_um,
                target_port_um,
            )
            .is_err()
        {
            self.rollback_committed_route(net_id);
            return Err(record_error.to_string());
        }
        self.remember_corrected_realized_centerline(net_id, centerline)?;
        self.remember_committed_route_opened_cells(net_id, Some(&correction.opened_keys));
        if let Err(error) = self.validate_committed_crossings_for_route_with_ports(
            net_id,
            route,
            source_port_um,
            target_port_um,
            Some(&correction.opened_keys),
        ) {
            self.rollback_committed_route(net_id);
            return Err(error);
        }
        // As in `finish_committed_route`: only a route that stays marks
        // the map.
        self.add_post_commit_guidance_for_route(net_id, route);
        self.invalidate_meander_base_prefix();
        Ok(())
    }

    /// The correction of a route with full-straight offset bumps: the first
    /// candidate whose bump is free and commits beside the route's cells.
    fn correct_endpoint_with_bump(
        &mut self,
        correction: &EndpointCorrection<'_>,
        candidates: Vec<OffsetBumpCandidate>,
    ) -> Result<NativeEndpointCorrection, String> {
        let net_id = correction.net_id;
        let (width, height) = (self.grid.width as i32, self.grid.height as i32);
        let old_blocked_cells: Vec<(i32, i32)> = self
            .obstacle_map
            .get_net_cells(net_id)
            .map(|cells| cells.iter().copied().map(unpack_xy).collect())
            .unwrap_or_default();
        let old_core_cells = route_core_cells(
            &correction.route.cells,
            correction.core_radius_cells,
            width,
            height,
        );
        let commit_clearance_exempt_cell_vec = unique_cells(
            correction
                .clearance_exempt_cells
                .iter()
                .copied()
                .chain(old_core_cells.iter().copied()),
        );
        let commit_clearance_exempt_keys = pack_cells(&commit_clearance_exempt_cell_vec);
        let mut rejection_details = Vec::new();
        let trace_endpoint_bumps = self.traces_endpoint_bumps(net_id);

        for (candidate_index, candidate) in candidates.into_iter().enumerate() {
            let candidate_label = candidate.label;
            let centerline = candidate.centerline;
            let bump_centerline = compact_bump_portion(&centerline, candidate.placement_is_start);
            let candidate_cells = centerline_core_cells(
                bump_centerline,
                correction.width_um,
                &correction.static_grid,
            )
            .map_err(|err| err.to_string())?;
            let mut reject = |reason: String| {
                let detail = format!("#{candidate_index} {candidate_label}: {reason}");
                if trace_endpoint_bumps {
                    println!(
                        "endpoint_bump_trace net_id={net_id} candidate={candidate_index} label={candidate_label} status=reject {detail}"
                    );
                }
                rejection_details.push(detail);
            };
            let candidate_core_cells = &candidate_cells.occupied;
            if candidate_core_cells.is_empty() {
                reject("empty core footprint".to_string());
                continue;
            }
            let candidate_blocked_cells = inflate_route_cells(
                candidate_core_cells,
                correction.core_radius_cells,
                width,
                height,
            );
            let realized_blockers = match self.free_bump_blockers(
                &correction.candidate_checks(),
                bump_centerline,
                &candidate_cells,
                &candidate_blocked_cells,
            ) {
                Ok(realized_blockers) => realized_blockers,
                Err(reason) => {
                    reject(reason);
                    continue;
                }
            };

            let merged_core_cells = unique_cells(
                old_core_cells
                    .iter()
                    .copied()
                    .chain(candidate_core_cells.iter().copied()),
            );
            let merged_blocked_cells = unique_cells(
                old_blocked_cells
                    .iter()
                    .copied()
                    .chain(candidate_blocked_cells.iter().copied()),
            );
            let commit_ok = self.commit_or_test_cells(
                correction,
                &merged_core_cells,
                &merged_blocked_cells,
                &commit_clearance_exempt_cell_vec,
                &realized_blockers,
            );
            if commit_ok {
                if trace_endpoint_bumps {
                    println!(
                        "endpoint_bump_trace net_id={net_id} candidate={candidate_index} label={candidate_label} status=accept core_cells={} core_bbox={} blocked_cells={} blocked_bbox={}",
                        candidate_core_cells.len(),
                        format_bbox(candidate_core_cells),
                        candidate_blocked_cells.len(),
                        format_bbox(&candidate_blocked_cells)
                    );
                }
                if correction.commit_to_router {
                    self.record_corrected_route(
                        correction,
                        &centerline,
                        "Failed to record endpoint-corrected bump route centerline",
                    )?;
                }
                return Ok(NativeEndpointCorrection {
                    centerline,
                    committed_bump: correction.commit_to_router,
                    candidate_index: Some(candidate_index),
                    candidate_label: Some(candidate_label),
                    second_try: false,
                });
            }
            reject(self.commit_rejection_reason(
                net_id,
                (&merged_core_cells, &merged_blocked_cells),
                &commit_clearance_exempt_keys,
                candidate_core_cells,
            ));
        }

        Err(format!(
            "No collision-free port endpoint case-4 bump placement found; candidates: {}",
            rejection_details.join("; ")
        ))
    }

    /// The other nets' cells a bump may share, when the bump is free; else
    /// what blocks it.
    ///
    /// A case-4 bump candidate is accepted or rejected by its actual
    /// waveguide core footprint. The inflated cells are only the
    /// reservation committed after the core is known to be legal; using
    /// them as hard blockers rejects visually legal local bumps.
    fn free_bump_blockers(
        &self,
        checks: &CandidateChecks<'_>,
        bump_centerline: &[(f64, f64)],
        candidate_cells: &CenterlineCells,
        candidate_blocked_cells: &[(i32, i32)],
    ) -> Result<RealizedDynamicBlockers, String> {
        let net_id = checks.net_id;
        let candidate_core_cells = &candidate_cells.occupied;
        let out_of_bounds: Vec<(i32, i32)> = candidate_core_cells
            .iter()
            .copied()
            .filter(|&(x, y)| !self.obstacle_map.in_bounds(x, y))
            .collect();
        let static_blockers: Vec<(i32, i32)> = candidate_cells
            .center
            .iter()
            .copied()
            .filter(|&(x, y)| {
                let key = pack_xy(x, y);
                self.obstacle_map.in_bounds(x, y)
                    && self.obstacle_map.is_static_blocked(x, y)
                    && !checks.opened_keys.contains(&key)
                    && !checks
                        .static_exempt_keys
                        .is_some_and(|exempt| exempt.contains(&key))
            })
            .collect();
        let realized_blockers = self.realized_dynamic_blockers(
            net_id,
            bump_centerline,
            candidate_cells,
            checks.clearance_exempt_keys,
            checks.width_um,
            checks.static_grid,
        );
        let dynamic_blockers = &realized_blockers.blockers;
        if out_of_bounds.is_empty() && static_blockers.is_empty() && dynamic_blockers.is_empty() {
            return Ok(realized_blockers);
        }
        let mut reasons = Vec::new();
        if !out_of_bounds.is_empty() {
            reasons.push(format!(
                "out_of_bounds={} bbox={} sample={}",
                out_of_bounds.len(),
                format_bbox(&out_of_bounds),
                format_cell_sample(&out_of_bounds, 8)
            ));
        }
        if !static_blockers.is_empty() {
            reasons.push(format!(
                "static_overlap={} bbox={} sample={}",
                static_blockers.len(),
                format_bbox(&static_blockers),
                format_cell_sample(&static_blockers, 8)
            ));
        }
        if !dynamic_blockers.is_empty() {
            let owners =
                sorted_other_owners_for_cells(&self.obstacle_map, dynamic_blockers, net_id);
            reasons.push(format!(
                "dynamic_overlap={} owners={owners:?} bbox={} sample={}",
                dynamic_blockers.len(),
                format_bbox(dynamic_blockers),
                format_cell_sample(dynamic_blockers, 8)
            ));
        }
        Err(format!(
            "{} core_cells={} core_bbox={} blocked_cells={} blocked_bbox={}",
            reasons.join(", "),
            candidate_core_cells.len(),
            format_bbox(candidate_core_cells),
            candidate_blocked_cells.len(),
            format_bbox(candidate_blocked_cells)
        ))
    }

    /// The endpoint correction of a route, tested but not committed: its
    /// centerline moved onto the port positions (um) and checked against
    /// the static cells and the other nets; the obstacle map stays as it
    /// is. `allow_unchecked_fallback` reaches the geometry as
    /// `allow_unchecked_bumps` for a route without offset-bump candidates.
    pub fn route_port_corrected_centerline_checked_native(
        &mut self,
        request: &EndpointCorrectionRequest<'_>,
        route: &RouteResult,
        allow_unchecked_fallback: bool,
    ) -> Result<NativeEndpointCorrection, String> {
        self.route_port_corrected_centerline_checked_and_commit_native(
            request,
            route,
            allow_unchecked_fallback,
            false,
        )
    }

    /// The endpoint correction of a centerline segment (um) instead of a
    /// whole route, tested but not committed: the plain correction when it
    /// is free, otherwise the first free offset-bump or tilt-and-scale
    /// candidate. Errors when none is free.
    pub fn centerline_port_corrected_checked_native(
        &mut self,
        request: &EndpointCorrectionRequest<'_>,
        centerline: &[(f64, f64)],
    ) -> Result<NativeEndpointCorrection, String> {
        let EndpointCorrectionRequest {
            net_id,
            width_um,
            core_radius_cells,
            opened_cells,
            clearance_exempt_cells,
            source_port_um,
            target_port_um,
        } = *request;
        let segment = SegmentCorrection {
            net_id,
            centerline,
            width_um,
            core_radius_cells,
            clearance_exempt_cells,
            source_port_um,
            target_port_um,
            static_grid: static_grid_from_grid_spec(&self.grid),
            opened_keys: pack_cells(opened_cells),
            clearance_exempt_keys: pack_cells(clearance_exempt_cells),
            trace_endpoint_bumps: self.traces_endpoint_bumps(net_id),
        };
        if let Some(correction) = self.normal_segment_correction(&segment)? {
            return Ok(correction);
        }
        let candidates = self.segment_correction_candidates(&segment)?;
        self.first_free_segment_candidate(&segment, candidates)
    }

    /// Whether the endpoint bumps of this net are traced.
    fn traces_endpoint_bumps(&self, net_id: u64) -> bool {
        let endpoint_bump_trace_net_id = net_id.to_string();
        match &self.router_config.diagnostics.trace_endpoint_bump_nets {
            NetNameTrace::All => true,
            NetNameTrace::Names(names) => names.contains(&endpoint_bump_trace_net_id),
            NetNameTrace::None => false,
        }
    }

    /// Why cells that tested free could not be committed: the other nets
    /// under the core cells and the blocked cells that leave the map.
    #[expect(
        clippy::type_complexity,
        reason = "predates the coding standard; the tuple type is not yet named"
    )]
    fn commit_rejection_reason(
        &self,
        net_id: u64,
        (core_cells, blocked_cells): (&[(i32, i32)], &[(i32, i32)]),
        clearance_exempt_keys: &FxHashSet<CellKey>,
        candidate_core_cells: &[(i32, i32)],
    ) -> String {
        let commit_dynamic_blockers = cells_with_other_dynamic_owner(
            &self.obstacle_map,
            core_cells,
            clearance_exempt_keys,
            net_id,
        );
        let commit_out_of_bounds: Vec<(i32, i32)> = blocked_cells
            .iter()
            .copied()
            .filter(|&(x, y)| !self.obstacle_map.in_bounds(x, y))
            .collect();
        let commit_owners =
            sorted_other_owners_for_cells(&self.obstacle_map, &commit_dynamic_blockers, net_id);
        format!(
            "commit_rejected dynamic_overlap={} owners={commit_owners:?} dynamic_bbox={} dynamic_sample={} out_of_bounds={} out_of_bounds_bbox={} core_cells={} core_bbox={}",
            commit_dynamic_blockers.len(),
            format_bbox(&commit_dynamic_blockers),
            format_cell_sample(&commit_dynamic_blockers, 8),
            commit_out_of_bounds.len(),
            format_bbox(&commit_out_of_bounds),
            candidate_core_cells.len(),
            format_bbox(candidate_core_cells)
        )
    }

    /// The plain port correction of a centerline segment, when it is free
    /// and could be committed; `None` when it does not exist or is blocked.
    fn normal_segment_correction(
        &self,
        segment: &SegmentCorrection<'_>,
    ) -> Result<Option<NativeEndpointCorrection>, String> {
        let SegmentCorrection {
            net_id,
            centerline,
            width_um,
            ..
        } = *segment;
        let Ok(corrected_centerline) = centerline_to_port_corrected_centerline_with_options_rs(
            centerline,
            &self.primitives,
            segment.source_port_um,
            segment.target_port_um,
            true,
        ) else {
            return Ok(None);
        };
        let static_grid = &segment.static_grid;
        let corrected_cells = centerline_core_cells(&corrected_centerline, width_um, static_grid)
            .map_err(|err| err.to_string())?;
        let corrected_core_cells = &corrected_cells.occupied;
        let corrected_blocked_cells = inflate_route_cells(
            corrected_core_cells,
            segment.core_radius_cells,
            self.grid.width as i32,
            self.grid.height as i32,
        );
        let old_core_cells = centerline_core_cells(centerline, width_um, static_grid)
            .map(|cells| cells.occupied)
            .unwrap_or_default();
        let old_core_keys = pack_cells(&old_core_cells);
        let correction_clearance_exempt_cells = unique_cells(
            segment
                .clearance_exempt_cells
                .iter()
                .copied()
                .chain(old_core_cells.iter().copied()),
        );
        let correction_clearance_exempt_keys = pack_cells(&correction_clearance_exempt_cells);
        let out_of_bounds: Vec<(i32, i32)> = corrected_core_cells
            .iter()
            .copied()
            .filter(|&(x, y)| !self.obstacle_map.in_bounds(x, y))
            .collect();
        let static_blockers: Vec<(i32, i32)> = corrected_cells
            .center
            .iter()
            .copied()
            .filter(|&(x, y)| {
                let key = pack_xy(x, y);
                self.obstacle_map.in_bounds(x, y)
                    && self.obstacle_map.is_static_blocked(x, y)
                    && !segment.opened_keys.contains(&key)
                    && !old_core_keys.contains(&key)
            })
            .collect();
        let realized_blockers = self.realized_dynamic_blockers(
            net_id,
            &corrected_centerline,
            &corrected_cells,
            &correction_clearance_exempt_keys,
            width_um,
            static_grid,
        );
        let dynamic_blockers = &realized_blockers.blockers;
        if !(out_of_bounds.is_empty() && static_blockers.is_empty() && dynamic_blockers.is_empty())
        {
            if segment.trace_endpoint_bumps {
                println!(
                    "endpoint_bump_trace net_id={net_id} candidate=normal_segment label=normal_segment status=reject out_of_bounds={} static_overlap={} dynamic_overlap={} core_cells={} core_bbox={}",
                    out_of_bounds.len(),
                    static_blockers.len(),
                    dynamic_blockers.len(),
                    corrected_core_cells.len(),
                    format_bbox(corrected_core_cells)
                );
            }
            return Ok(None);
        }
        if !self
            .obstacle_map
            .can_commit_route_with_clearance_and_allowed_core_overlap_cells(
                net_id,
                corrected_core_cells,
                &corrected_blocked_cells,
                &correction_clearance_exempt_cells,
                &realized_blockers.shared_clear_nets,
                realized_blockers.allowed_overlap_cells(),
            )
        {
            return Ok(None);
        }
        if segment.trace_endpoint_bumps {
            println!(
                "endpoint_bump_trace net_id={net_id} candidate=normal_segment label=normal_segment status=accept core_cells={} core_bbox={} blocked_cells={} blocked_bbox={}",
                corrected_core_cells.len(),
                format_bbox(corrected_core_cells),
                corrected_blocked_cells.len(),
                format_bbox(&corrected_blocked_cells)
            );
        }
        Ok(Some(NativeEndpointCorrection {
            centerline: corrected_centerline,
            committed_bump: false,
            candidate_index: None,
            candidate_label: Some("normal_segment".to_string()),
            second_try: false,
        }))
    }

    /// The offset bumps of a centerline segment, or, when none fits, the
    /// segment tilted and scaled about its fixed end.
    fn segment_correction_candidates(
        &self,
        segment: &SegmentCorrection<'_>,
    ) -> Result<Vec<OffsetBumpCandidate>, String> {
        let centerline = segment.centerline;
        let mut candidates = full_straight_offset_bump_candidates_for_centerline_rs(
            centerline,
            &self.primitives,
            segment.source_port_um,
            segment.target_port_um,
        )
        .map_err(|err| err.to_string())?;
        if !candidates.is_empty() {
            return Ok(candidates);
        }
        // No offset bump fits (for example a terminal axis-aligned run
        // far shorter than 4*bend_radius). Last resort: a small rigid
        // rotate+scale of the whole segment about whichever end is the
        // fixed anchor, landing the moving end exactly on the true port.
        // It still runs through the same collision/commit checks below.
        let anchor_side = match (segment.source_port_um, segment.target_port_um) {
            (Some(source), Some(target)) if centerline.len() >= 2 => {
                if distance_rs(source, centerline[0]) <= 1.0e-6 {
                    Some((true, target))
                } else if distance_rs(target, centerline[centerline.len() - 1]) <= 1.0e-6 {
                    Some((false, source))
                } else {
                    None
                }
            }
            _ => None,
        };
        let extra = anchor_side.map(|(anchor_at_start, moving_target)| {
            (
                anchor_at_start,
                anchored_tilt_scale_candidate_rs(centerline, anchor_at_start, moving_target),
            )
        });
        let Some((anchor_at_start, Some(mapped_centerline))) = extra else {
            return Err(
                "No port endpoint correction candidates found for centerline segment".to_string(),
            );
        };
        candidates.push(OffsetBumpCandidate {
            label: "anchored_tilt_scale".to_string(),
            centerline: mapped_centerline,
            // `compact_bump_portion` drops the port-side endpoint
            // from the collision footprint: the moving (port) end
            // is the last point when the anchor is at the start,
            // the first point otherwise.
            placement_is_start: anchor_at_start,
        });
        Ok(candidates)
    }

    /// The first candidate of a centerline segment that is free and could
    /// be committed; every candidate is tested and traced.
    fn first_free_segment_candidate(
        &self,
        segment: &SegmentCorrection<'_>,
        candidates: Vec<OffsetBumpCandidate>,
    ) -> Result<NativeEndpointCorrection, String> {
        let SegmentCorrection {
            net_id,
            width_um,
            trace_endpoint_bumps,
            ..
        } = *segment;
        // Mirror the full-route corrector's old-core exemption: cells the
        // original (uncorrected) segment already occupies are not new static
        // conflicts a candidate introduces. Without this, an
        // anchored_tilt_scale candidate is rejected for the anchor cell the
        // route itself sits on (benes_16x16 n_s0_6_o0_to_s1_3_i0).
        let old_segment_core_keys: FxHashSet<CellKey> =
            centerline_core_cells(segment.centerline, width_um, &segment.static_grid)
                .map(|cells| pack_cells(&cells.occupied))
                .unwrap_or_default();
        let checks = CandidateChecks {
            net_id,
            width_um,
            static_grid: &segment.static_grid,
            opened_keys: &segment.opened_keys,
            clearance_exempt_keys: &segment.clearance_exempt_keys,
            static_exempt_keys: Some(&old_segment_core_keys),
        };

        let mut rejection_details = Vec::new();
        let mut first_accepted: Option<NativeEndpointCorrection> = None;
        for (candidate_index, candidate) in candidates.into_iter().enumerate() {
            let candidate_label = candidate.label;
            let candidate_centerline = candidate.centerline;
            let bump_centerline =
                compact_bump_portion(&candidate_centerline, candidate.placement_is_start);
            let candidate_cells =
                centerline_core_cells(bump_centerline, width_um, &segment.static_grid)
                    .map_err(|err| err.to_string())?;
            let mut reject = |reason: String| {
                let detail = format!("#{candidate_index} {candidate_label}: {reason}");
                if trace_endpoint_bumps {
                    println!(
                        "endpoint_bump_trace net_id={net_id} candidate={candidate_index} label={candidate_label} status=reject {detail}"
                    );
                }
                rejection_details.push(detail);
            };
            let candidate_core_cells = &candidate_cells.occupied;
            if candidate_core_cells.is_empty() {
                reject("empty core footprint".to_string());
                continue;
            }
            let candidate_blocked_cells = inflate_route_cells(
                candidate_core_cells,
                segment.core_radius_cells,
                self.grid.width as i32,
                self.grid.height as i32,
            );
            let realized_blockers = match self.free_bump_blockers(
                &checks,
                bump_centerline,
                &candidate_cells,
                &candidate_blocked_cells,
            ) {
                Ok(realized_blockers) => realized_blockers,
                Err(reason) => {
                    reject(reason);
                    continue;
                }
            };
            let commit_ok = self
                .obstacle_map
                .can_commit_route_with_clearance_and_allowed_core_overlap_cells(
                    net_id,
                    candidate_core_cells,
                    &candidate_blocked_cells,
                    segment.clearance_exempt_cells,
                    &realized_blockers.shared_clear_nets,
                    realized_blockers.allowed_overlap_cells(),
                );
            if !commit_ok {
                reject(self.commit_rejection_reason(
                    net_id,
                    (candidate_core_cells, &candidate_blocked_cells),
                    &segment.clearance_exempt_keys,
                    candidate_core_cells,
                ));
                continue;
            }
            if trace_endpoint_bumps {
                println!(
                    "endpoint_bump_trace net_id={net_id} candidate={candidate_index} label={candidate_label} status=accept core_cells={} core_bbox={} blocked_cells={} blocked_bbox={}",
                    candidate_core_cells.len(),
                    format_bbox(candidate_core_cells),
                    candidate_blocked_cells.len(),
                    format_bbox(&candidate_blocked_cells)
                );
            }
            if first_accepted.is_none() {
                first_accepted = Some(NativeEndpointCorrection {
                    centerline: candidate_centerline,
                    committed_bump: false,
                    candidate_index: Some(candidate_index),
                    candidate_label: Some(candidate_label),
                    second_try: false,
                });
            }
        }

        if let Some(correction) = first_accepted {
            return Ok(correction);
        }

        Err(format!(
            "No collision-free port endpoint case-4 bump placement found for centerline segment; candidates: {}",
            rejection_details.join("; ")
        ))
    }

    /// As `route_port_corrected_centerline_checked_native`, but the
    /// corrected cells are committed and the router's records of the net
    /// (centerline, crossing events, opened cells) are updated.
    pub fn route_port_corrected_centerline_checked_and_commit_compat_native(
        &mut self,
        request: &EndpointCorrectionRequest<'_>,
        route: &RouteResult,
        allow_unchecked_fallback: bool,
    ) -> Result<NativeEndpointCorrection, String> {
        self.route_port_corrected_centerline_checked_and_commit_native(
            request,
            route,
            allow_unchecked_fallback,
            true,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::test_support::{commit_centerline, empty_test_route};
    use crate::primitives::{Primitive, PrimitiveGeometry};

    #[test]
    fn effective_bend_radius_defaults_to_primitive_radius() {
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
        let eff = router.effective_bend_radius_um(None).unwrap();
        assert!((eff - 1.0).abs() < 1.0e-9);
    }

    #[test]
    fn effective_bend_radius_rounds_up_explicit_request() {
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
        let eff = router.effective_bend_radius_um(Some(1.1)).unwrap();
        assert!((eff - 1.5).abs() < 1.0e-9);
    }

    const NO_STRAIGHT_PIECE: &str =
        "no straight piece of the route can take up the offset between the grid and the port";

    /// A router on a grid of 0.5 um with turns of 1 um, and a route on it
    /// that runs one cell east, turns north, turns east again at once and
    /// runs one more cell: from (2.25, 2.25) to (5.25, 4.25) um.
    fn two_turns_back_to_back() -> (Router, RouteResult) {
        let grid = GridSpec::new(30, 30, 0.5, 0.0, 0.0).unwrap();
        let router = Router::new(
            grid,
            PrimitiveLibraryConfig::new(0.5, 1, 4, 2, true),
            AStarParams::default(),
            RouterConfig::default(),
        );
        let is_straight = |p: &&Primitive| {
            matches!(p.geometry, PrimitiveGeometry::Straight { .. }) && p.dx.abs() == 1
        };
        let turns_by = |by: i8| move |p: &&Primitive| matches!(p.geometry, PrimitiveGeometry::Bend { angle_delta, .. } if angle_delta == by);
        let mut state = State::new(4, 4, 0);
        let mut states = vec![state];
        let mut primitives = Vec::new();
        for turn in [None, Some(2), Some(-2), None] {
            let moves = router.primitives.get_primitives_for_angle(state.angle);
            let primitive = match turn {
                None => moves.iter().find(is_straight),
                Some(by) => moves.iter().find(turns_by(by)),
            }
            .expect("the library has the move");
            state = State::new(
                state.x + primitive.dx,
                state.y + primitive.dy,
                primitive.end_angle,
            );
            states.push(state);
            primitives.push(primitive.id);
        }
        let route = RouteResult {
            states,
            primitives,
            requested_target: state,
            reached_target: state,
            ..empty_test_route()
        };
        (router, route)
    }

    fn corrected_to(
        router: &mut Router,
        route: &RouteResult,
        source_port_um: (f64, f64),
        target_port_um: (f64, f64),
    ) -> Result<NativeEndpointCorrection, String> {
        router.route_port_corrected_centerline_checked_native(
            &EndpointCorrectionRequest {
                net_id: 1,
                width_um: 0.2,
                core_radius_cells: 0,
                opened_cells: &[],
                clearance_exempt_cells: &[],
                source_port_um: Some(source_port_um),
                target_port_um: Some(target_port_um),
            },
            route,
            true,
        )
    }

    #[test]
    fn a_route_the_chain_corrects_does_not_reach_the_second_try() {
        let (mut router, route) = two_turns_back_to_back();
        router.set_routable_bbox_um((0.0, 0.0, 15.0, 15.0)).unwrap();

        // On the ports; then one port beside its line, which the chain
        // takes up with a dogleg between the turns.
        for target in [(5.25, 4.25), (5.25, 4.55)] {
            let correction = corrected_to(&mut router, &route, (2.25, 2.25), target).unwrap();
            assert!(!correction.second_try);
            assert_eq!(correction.centerline.last().copied(), Some(target));
        }
    }

    #[test]
    fn the_second_try_corrects_what_the_chain_cannot() {
        let (mut router, route) = two_turns_back_to_back();
        router.set_routable_bbox_um((0.0, 0.0, 15.0, 15.0)).unwrap();

        // Both ports beside their lines: the chain has one dogleg.
        let correction = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.55)).unwrap();

        assert!(correction.second_try);
        assert!(!correction.committed_bump);
        assert_eq!(correction.centerline.first().copied(), Some((2.25, 2.15)));
        assert_eq!(correction.centerline.last().copied(), Some((5.25, 4.55)));
    }

    #[test]
    fn a_router_that_does_not_know_its_chip_takes_no_second_try() {
        let (mut router, route) = two_turns_back_to_back();

        let error = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.55))
            .err()
            .unwrap();

        assert_eq!(
            error,
            format!("{NO_STRAIGHT_PIECE} (second try: the chip is not known to the kernel)")
        );
    }

    #[test]
    fn a_second_try_that_leaves_the_chip_fails_with_the_error_of_the_chain() {
        let (mut router, route) = two_turns_back_to_back();
        // The target port lies 0.3 um above the box; a point may lie
        // half a cell, 0.25 um, beyond it.
        router.set_routable_bbox_um((0.0, 0.0, 15.0, 4.25)).unwrap();

        let error = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.55))
            .err()
            .unwrap();

        assert_eq!(
            error,
            format!("{NO_STRAIGHT_PIECE} (second try: its line would leave the chip)")
        );
    }

    #[test]
    fn a_second_try_over_a_static_cell_fails_with_the_error_of_the_chain() {
        let (mut router, route) = two_turns_back_to_back();
        router.set_routable_bbox_um((0.0, 0.0, 15.0, 15.0)).unwrap();
        // The target port lies one cell above the route's end. The static
        // check reads the cells whose centre the guide covers: the route
        // does not cover the centre of the cell above the end of its
        // second turn, the corrected line does.
        router.add_static_cells(vec![(9, 9)]);

        let error = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.75))
            .err()
            .unwrap();

        assert_eq!(
            error,
            format!("{NO_STRAIGHT_PIECE} (second try: its line would not be free)")
        );
        router.set_static_cells(vec![]);
        let free = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.75)).unwrap();
        assert!(free.second_try);
    }

    #[test]
    fn a_second_try_into_the_line_of_another_net_fails_with_the_error_of_the_chain() {
        let (mut router, route) = two_turns_back_to_back();
        router.set_routable_bbox_um((0.0, 0.0, 15.0, 15.0)).unwrap();
        // The target port lies one cell above the route's end. Another
        // net runs east 0.1 um above the height of the port: 0.6 um above
        // the route and so clear of it, and along the last piece of the
        // line of the second try, closer than the width of 0.2 um.
        commit_centerline(
            &mut router,
            2,
            vec![(9, 9), (16, 9)],
            vec![(4.75, 4.85), (8.25, 4.85)],
        );

        let error = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.75))
            .err()
            .unwrap();

        assert_eq!(
            error,
            format!("{NO_STRAIGHT_PIECE} (second try: its line would not be free)")
        );
        router.committed_centerlines.remove(&2);
        let free = corrected_to(&mut router, &route, (2.25, 2.15), (5.25, 4.75)).unwrap();
        assert!(free.second_try);
    }

    #[test]
    fn the_routable_box_must_be_a_box() {
        let (mut router, _route) = two_turns_back_to_back();

        assert!(router.set_routable_bbox_um((0.0, 0.0, 0.0, 5.0)).is_err());
        assert!(router
            .set_routable_bbox_um((0.0, f64::NAN, 5.0, 5.0))
            .is_err());
        assert_eq!(router.routable_bbox_um, None);
    }
}

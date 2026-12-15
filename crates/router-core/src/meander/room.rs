//! The room beside a registered route: what one comb can add to it.
//!
//! For every straight run of a registered centerline that is long enough
//! for the narrowest comb, and for each side of it, the report reads
//!
//! * the free depth: how deep the strip beside the run may be so that the
//!   strip check (`projected_free_interval_segments`, the planner's own)
//!   still leaves a stretch for the narrowest comb;
//! * one comb the planner's acceptance step takes there, the longest of
//!   those the report asks it for, within the limit on the amplitude and
//!   without it;
//! * who holds the cells that end the free depth, and what keeps the comb
//!   within the limit from being deeper.
//!
//! No second model of the occupancy is involved. The free stretches come
//! from the strip check the planner's search calls, and every comb the
//! report names is the one `search_accepts_on_run` selected, which is the
//! search's own step (strip check, box check, analytic plan with the exact
//! length): its length, its amplitude and its U-turns are the planner's.
//! The search in turn reads the free depth from here (`free_depth_um`),
//! to leave out the combs a side is too shallow for.
//!
//! What a reported length says, and what it does not:
//!
//! * It is the length of one comb. What several combs on one net add
//!   together is not read.
//! * It is read from the occupancy as it is when the report is asked: the
//!   routes, the fixed obstacles and the cells reserved so far. A comb
//!   planned afterwards takes room the report still shows.
//! * It is a length the acceptance step takes at that depth, so one comb
//!   adds at least this. Per row of cells the report asks for the deepest
//!   amplitude with the most U-turns the longest free stretch takes, the
//!   longest comb first, and reports the first that is accepted. When the
//!   step refuses a comb the strip check left room for, a comb with fewer
//!   U-turns in the same row is not asked for; the strip may then take a
//!   longer comb than the reported one.
//! * Asked for exactly a reported length on the same occupancy, the
//!   planner's search places a comb: the reported one, unless a comb with
//!   fewer U-turns or a place that comes earlier in its order takes the
//!   length. For a shorter length the report does not say so.
//!
//! The report plans nothing and reserves nothing.

use crate::geometry_realization::{GeometryGridSpec, EPS};
use crate::meander::geometry::{
    max_feasible_u_turns, min_comb_amplitude_um, MeanderPlanningMode, MeanderSide,
    MeanderTurnModel, StraightSegment,
};
use crate::meander::plan::RegisteredPlmContext;
use crate::meander::search::{
    build_meander_box_for_segment, extract_axis_aligned_straight_runs, meander_box_to_grid_rect,
    point_on_run_at_distance, projected_free_interval_segments, search_accepts_on_run,
    segment_length_um, AutoMeanderConfig, AutoMeanderSidePolicy, CenterlineStraightRun,
    MeanderGridRect, OverlayOccupancyQuery, RectOccupancyQuery, GRID_CLOSING_ROOM_UM,
};
use crate::obstacle_map::{pack_xy, CellKey};

/// How far below a cell boundary the report tests a strip, in um. The
/// cells a strip covers change at the boundaries; the deepest strip of one
/// set of cells ends this far before the next boundary, so that rounding
/// cannot move it across. A comb the report asks for is shorter than the
/// longest one of its row of cells by at most this times its number of
/// legs.
pub const ROOM_LEVEL_MARGIN_UM: f64 = 1.0e-7;

/// The rules the room is read under; they are those of the planner's
/// search (`AutoMeanderConfig`), without a requested length.
#[derive(Clone, Debug, PartialEq)]
pub struct RoomConfig {
    /// Radius in um every arc of a comb is drawn with; must be > 0.
    pub bend_radius_um: f64,
    /// Shortest straight part in um a leg keeps between its arcs.
    pub min_straight_um: f64,
    /// The limit on the amplitude in um the planner works under.
    pub max_meander_height_um: f64,
    /// Shortest straight run in um the search considers; must be > 0.
    pub min_segment_length_um: f64,
    /// Distance in um kept free of combs at both ends of a run: the
    /// smallest inset the planner tries.
    pub endpoint_inset_um: f64,
    /// Number of cells a strip and a box are grown by on every side.
    pub clearance_radius_cells: i32,
    /// The sides of a run the planner may use.
    pub side_policy: AutoMeanderSidePolicy,
    /// The shape of meander the planner draws.
    pub mode: MeanderPlanningMode,
}

impl RoomConfig {
    /// The rules a search of `config` works under.
    pub(crate) fn of_search(config: &AutoMeanderConfig) -> Self {
        Self {
            bend_radius_um: config.min_bend_radius_um,
            min_straight_um: config.min_straight_um,
            max_meander_height_um: config.max_meander_height_um.min(config.box_depth_um),
            min_segment_length_um: config.min_segment_length_um,
            endpoint_inset_um: config.endpoint_inset_um,
            clearance_radius_cells: config.clearance_radius_cells,
            side_policy: config.side_policy,
            mode: config.mode,
        }
    }
}

/// One comb the planner's acceptance step took, with the step's own
/// numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoomComb {
    /// Length in um the comb adds: that of the analytic plan.
    pub extra_um: f64,
    /// Its amplitude in um: that of the footprint the plan was made for.
    pub amplitude_um: f64,
    /// Its number of U-turns: that of the analytic plan.
    pub u_turns: usize,
}

/// Who holds cells that bound a strip, or what else bounds a comb.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RoomHolder {
    /// The registered route of this index (its keep-out included).
    Route(usize),
    /// A fixed obstacle: a blocked cell that is neither reserved nor a
    /// cell of another route.
    FixedObstacle,
    /// The box of a meander planned before.
    ReservedComb,
    /// The edge of the routing grid.
    GridEdge,
    /// The configured limit on the amplitude: no cell bounds the comb.
    HeightLimit,
}

/// The room on one side of one straight run.
#[derive(Clone, Debug, PartialEq)]
pub struct StripRoom {
    /// The point (x, y) in um at which the run starts.
    pub run_start_um: (f64, f64),
    /// The point (x, y) in um at which the run ends.
    pub run_end_um: (f64, f64),
    /// Length of the run in um.
    pub run_length_um: f64,
    /// The side of the run.
    pub side: MeanderSide,
    /// Depth in um below which the strip check leaves a stretch for the
    /// narrowest comb; 0 when the shallowest strip leaves none.
    pub free_depth_um: f64,
    /// Who holds the cells that end the free depth: the blocked cells of
    /// the next row beside the longest free stretch; sorted, each once.
    pub free_depth_holders: Vec<RoomHolder>,
    /// One comb with an amplitude within the limit that the acceptance
    /// step took: the longest of those asked for (the module's text says
    /// which), so one comb adds at least its length. `None` when none was
    /// accepted.
    pub comb_within_limit: Option<RoomComb>,
    /// What keeps `comb_within_limit` from being deeper: the limit alone
    /// when its amplitude is the limit, else who holds the blocked cells
    /// of the next row beside the stretch it was read from; sorted, each
    /// once. Empty without a comb, and when that row has no blocked cell.
    pub comb_holders: Vec<RoomHolder>,
    /// The same as `comb_within_limit` without the limit on the amplitude.
    pub comb_without_limit: Option<RoomComb>,
}

/// The room of one registered geometry.
#[derive(Clone, Debug, PartialEq)]
pub struct NetRoom {
    /// The index the geometry was registered under.
    pub geometry_index: usize,
    /// Length in um of the longest straight run of the centerline; 0 when
    /// it has none.
    pub longest_run_um: f64,
    /// One entry per side of every run long enough for the narrowest comb.
    pub strips: Vec<StripRoom>,
}

impl NetRoom {
    /// The longest of the combs within the limit of all strips: one comb
    /// adds at least its length to the net.
    pub fn largest_within_limit(&self) -> Option<RoomComb> {
        largest(
            self.strips
                .iter()
                .filter_map(|strip| strip.comb_within_limit),
        )
    }

    /// The longest of the combs without the limit of all strips.
    pub fn largest_without_limit(&self) -> Option<RoomComb> {
        largest(
            self.strips
                .iter()
                .filter_map(|strip| strip.comb_without_limit),
        )
    }
}

/// The room of a set of registered geometries.
#[derive(Clone, Debug, PartialEq)]
pub struct RoomReport {
    /// Length in um of run the narrowest comb replaces (or the shortest
    /// segment the search considers, when that is longer).
    pub narrowest_comb_um: f64,
    /// Depth in um of the strip the shallowest comb needs.
    pub shallowest_comb_depth_um: f64,
    /// Length in um the smallest comb adds.
    pub smallest_comb_extra_um: f64,
    /// The room per requested geometry, in the order asked.
    pub nets: Vec<NetRoom>,
}

fn largest(combs: impl Iterator<Item = RoomComb>) -> Option<RoomComb> {
    combs.max_by(|a, b| a.extra_um.total_cmp(&b.extra_um))
}

/// A comb the levels of a strip allow, before the planner was asked: the
/// length to ask for and the amplitude to ask it at.
#[derive(Clone, Copy)]
struct Candidate {
    extra_um: f64,
    amplitude_um: f64,
    level: usize,
}

/// A comb the planner's acceptance step took, and the level it was asked
/// at.
#[derive(Clone, Copy)]
struct Accepted {
    comb: RoomComb,
    level: usize,
}

/// One side of one run, with what the checks need.
struct StripProbe<'a> {
    run: CenterlineStraightRun,
    side: MeanderSide,
    /// Depth in um at which the strip reaches the first cell boundary.
    first_boundary_um: f64,
    /// One past the last level a strip inside the grid can have.
    level_count: usize,
    max_bumps: usize,
    grid: &'a GeometryGridSpec,
    occupancy: &'a OverlayOccupancyQuery<'a>,
    config: &'a RoomConfig,
}

impl StripProbe<'_> {
    fn narrowest_um(&self) -> f64 {
        narrowest_comb_um(self.config)
    }

    /// The deepest strip that covers the cells of `level` and no more.
    fn level_depth_um(&self, level: usize) -> f64 {
        self.first_boundary_um + level as f64 * self.grid.grid_size_um - ROOM_LEVEL_MARGIN_UM
    }

    /// The largest amplitude whose strip stays in `level`, capped by
    /// `limit_um`.
    fn amplitude_um(&self, level: usize, limit_um: f64) -> f64 {
        (self.level_depth_um(level) - GRID_CLOSING_ROOM_UM).min(limit_um)
    }

    /// The longest free stretch beside the run for a strip of `depth_um`,
    /// by the planner's strip check; `None` when none can take the
    /// narrowest comb.
    fn longest_stretch(&self, depth_um: f64) -> Option<StraightSegment> {
        projected_free_interval_segments(
            self.run,
            self.side,
            depth_um,
            self.config.endpoint_inset_um,
            self.narrowest_um(),
            self.grid,
            self.occupancy,
            self.config.clearance_radius_cells,
        )
        .ok()?
        .into_iter()
        .max_by(|a, b| segment_length_um(*a).total_cmp(&segment_length_um(*b)))
    }

    /// The most U-turns a comb of `amplitude_um` can have beside the run,
    /// by the rule the analytic plan counts them with; 0 when no stretch
    /// takes a comb.
    fn u_turns_at(&self, amplitude_um: f64) -> usize {
        self.longest_stretch(amplitude_um + GRID_CLOSING_ROOM_UM)
            .map_or(0, |stretch| {
                max_feasible_u_turns(
                    self.max_bumps,
                    self.config.bend_radius_um,
                    segment_length_um(stretch),
                )
            })
    }

    /// The deepest level whose strip leaves a stretch for the narrowest
    /// comb. A deeper strip covers more cells, so the levels with a
    /// stretch are the first ones: the last is found by doubling and
    /// halving. The search has no cap on the depth: beside a strip that is
    /// free up to the edge of the grid it goes to the edge.
    fn deepest_free_level(&self) -> Option<usize> {
        let free = |level: usize| self.longest_stretch(self.level_depth_um(level)).is_some();
        if self.level_count == 0 || !free(0) {
            return None;
        }
        let (mut low, mut step) = (0usize, 1usize);
        let mut high = loop {
            let probe = (low + step).min(self.level_count);
            if probe == self.level_count || !free(probe) {
                break probe;
            }
            low = probe;
            step *= 2;
        };
        while high - low > 1 {
            let middle = low + (high - low) / 2;
            if free(middle) {
                low = middle;
            } else {
                high = middle;
            }
        }
        Some(low)
    }

    /// The depth in um the report gives as free: the boundary that ends
    /// the deepest free level; 0 when no level is free.
    fn free_depth_um(&self, deepest_free: Option<usize>) -> f64 {
        deepest_free.map_or(0.0, |level| {
            self.level_depth_um(level) + ROOM_LEVEL_MARGIN_UM
        })
    }

    fn candidate(&self, level: usize, limit_um: f64, u_turns: usize) -> Option<Candidate> {
        let model = MeanderTurnModel::from_u_turns(u_turns)?;
        let amplitude_um = self.amplitude_um(level, limit_um);
        Some(Candidate {
            extra_um: model.inserted_extra_length_um(self.config.bend_radius_um, amplitude_um),
            amplitude_um,
            level,
        })
    }

    /// The combs worth asking the planner for, the longest first. Within
    /// one level a comb grows with its amplitude, so each level offers its
    /// deepest amplitude with the most U-turns its longest stretch takes.
    /// The stretch only shrinks with the depth; the walk goes from the
    /// deepest level to the shallower ones and stops at each level where
    /// more U-turns fit.
    fn candidates(&self, deepest_free: usize, limit_um: f64) -> Vec<Candidate> {
        let radius = self.config.bend_radius_um;
        let min_height = min_comb_amplitude_um(radius, self.config.min_straight_um);
        let top = (0..=deepest_free)
            .find(|&level| self.level_depth_um(level) - GRID_CLOSING_ROOM_UM >= limit_um)
            .unwrap_or(deepest_free);
        let Some(bottom) =
            (0..=top).find(|&level| self.amplitude_um(level, limit_um) >= min_height)
        else {
            return Vec::new();
        };
        let turns_at = |level: usize| self.u_turns_at(self.amplitude_um(level, limit_um));
        let most_turns = max_feasible_u_turns(self.max_bumps, radius, f64::INFINITY);
        let mut found: Vec<Candidate> = Vec::new();
        let mut best_um = 0.0_f64;
        let mut level = top;
        loop {
            let turns = turns_at(level);
            let Some(candidate) = self.candidate(level, limit_um, turns) else {
                break;
            };
            best_um = best_um.max(candidate.extra_um);
            found.push(candidate);
            if turns >= most_turns || level == bottom || turns_at(bottom) <= turns {
                break;
            }
            let (mut more, mut same) = (bottom, level);
            while same - more > 1 {
                let middle = more + (same - more) / 2;
                if turns_at(middle) > turns {
                    more = middle;
                } else {
                    same = middle;
                }
            }
            level = more;
            let ceiling = self
                .candidate(level, limit_um, most_turns)
                .map_or(0.0, |c| c.extra_um);
            if ceiling <= best_um {
                break;
            }
        }
        found.sort_by(|a, b| b.extra_um.total_cmp(&a.extra_um));
        found
    }

    /// The comb the planner's acceptance step takes for the candidate: the
    /// search's one comb of the candidate's length under the candidate's
    /// amplitude as the limit, on this run and side. The numbers of the
    /// answer are those of the step's footprint and plan.
    fn selected(&self, candidate: Candidate) -> Option<RoomComb> {
        let config = AutoMeanderConfig {
            requested_extra_length_um: candidate.extra_um,
            min_bend_radius_um: self.config.bend_radius_um,
            min_straight_um: self.config.min_straight_um,
            max_bumps: self.max_bumps,
            max_meander_height_um: candidate.amplitude_um,
            box_depth_um: candidate.amplitude_um,
            min_segment_length_um: self.config.min_segment_length_um,
            endpoint_inset_um: self.config.endpoint_inset_um,
            clearance_radius_cells: self.config.clearance_radius_cells,
            side_policy: match self.side {
                MeanderSide::Left => AutoMeanderSidePolicy::Left,
                MeanderSide::Right => AutoMeanderSidePolicy::Right,
            },
            mode: self.config.mode,
        };
        let selected = search_accepts_on_run(&config, self.grid, self.occupancy.clone(), self.run)?;
        Some(RoomComb {
            extra_um: selected.plan.inserted_extra_length_um,
            amplitude_um: selected.amplitude_um,
            u_turns: selected.plan.u_turns,
        })
    }

    /// The longest candidate the planner accepts. A candidate it refuses
    /// is followed by the next shorter one of the walk, not by a comb with
    /// fewer U-turns at the same level.
    fn longest_accepted(&self, deepest_free: usize, limit_um: f64) -> Option<Accepted> {
        self.candidates(deepest_free, limit_um)
            .into_iter()
            .find_map(|candidate| {
                self.selected(candidate).map(|comb| Accepted {
                    comb,
                    level: candidate.level,
                })
            })
    }

    /// The part of the run a comb may replace.
    fn allowed_segment(&self) -> StraightSegment {
        let inset = self.config.endpoint_inset_um.min(self.run.length_um);
        StraightSegment {
            start: point_on_run_at_distance(self.run, inset),
            end: point_on_run_at_distance(self.run, (self.run.length_um - inset).max(inset)),
        }
    }

    /// The cells the strip of `depth_um` beside `segment` covers, grown by
    /// the clearance; `None` for a strip that cannot be built.
    fn strip_rect(&self, segment: StraightSegment, depth_um: f64) -> Option<MeanderGridRect> {
        let box_um = build_meander_box_for_segment(segment, self.side, depth_um).ok()?;
        meander_box_to_grid_rect(box_um, self.grid, self.config.clearance_radius_cells).ok()
    }

    /// The cells the strip gains beside `segment` when it grows from
    /// `free_depth_um` (nothing, when `None`) to `depth_um`.
    fn gained_cells(
        &self,
        segment: StraightSegment,
        free_depth_um: Option<f64>,
        depth_um: f64,
    ) -> Option<MeanderGridRect> {
        let mut band = self.strip_rect(segment, depth_um)?;
        if let Some(free) = free_depth_um.and_then(|depth| self.strip_rect(segment, depth)) {
            if band.max_y > free.max_y {
                band.min_y = free.max_y + 1;
            } else if band.min_y < free.min_y {
                band.max_y = free.min_y - 1;
            } else if band.max_x > free.max_x {
                band.min_x = free.max_x + 1;
            } else if band.min_x < free.min_x {
                band.max_x = free.min_x - 1;
            } else {
                return None;
            }
        }
        Some(band)
    }
}

/// Length in um of run the smallest comb needs: its width, or the shortest
/// stretch the search considers when that is longer.
fn narrowest_comb_um(config: &RoomConfig) -> f64 {
    MeanderTurnModel::smallest()
        .insertion_width_um(config.bend_radius_um)
        .max(config.min_segment_length_um)
}

/// The depth in um at which a strip on `side` of `run` reaches the first
/// cell boundary, in (0, cell pitch]; a boundary nearer than a thousandth
/// of a pitch counts as the line itself.
fn first_boundary_um(
    run: CenterlineStraightRun,
    side: MeanderSide,
    grid: &GeometryGridSpec,
) -> f64 {
    let horizontal = (run.start.1 - run.end.1).abs() <= EPS;
    let toward_left = if horizontal {
        (run.end.0 - run.start.0).signum()
    } else {
        -(run.end.1 - run.start.1).signum()
    };
    let outward = match side {
        MeanderSide::Left => toward_left,
        MeanderSide::Right => -toward_left,
    };
    let (line, origin) = if horizontal {
        (run.start.1, grid.origin_y_um)
    } else {
        (run.start.0, grid.origin_x_um)
    };
    let cells = (line - origin) / grid.grid_size_um;
    let to_boundary = if outward > 0.0 {
        cells.floor() + 1.0 - cells
    } else {
        cells - (cells.ceil() - 1.0)
    };
    let to_boundary = if to_boundary < 1.0e-3 {
        to_boundary + 1.0
    } else {
        to_boundary
    };
    to_boundary * grid.grid_size_um
}

/// Add `holder` unless it is there.
fn note(holders: &mut Vec<RoomHolder>, holder: RoomHolder) {
    if !holders.contains(&holder) {
        holders.push(holder);
    }
}

/// What the holders of a strip are read from.
struct HolderLookup<'a> {
    context: &'a RegisteredPlmContext,
    /// The context's `shared_route_cells`, sorted.
    shared_route_cells: &'a [(CellKey, usize)],
    own_route: usize,
    occupancy: &'a OverlayOccupancyQuery<'a>,
}

impl HolderLookup<'_> {
    /// Add who holds the blocked cells of `band` to `holders`, decided
    /// cell by cell: a reserved cell names the planned meander, a cell
    /// another route holds (alone or shared) names that route, and a
    /// blocked cell that is neither is a fixed obstacle. A band that
    /// leaves the grid names the grid's edge and is read as far as it lies
    /// inside.
    ///
    /// Cost: the open index of every registered route is asked once per
    /// band, so the lookup grows with strips times routes.
    fn add_holders(&self, band: MeanderGridRect, holders: &mut Vec<RoomHolder>) {
        let (width, height) = (self.occupancy.grid_width(), self.occupancy.grid_height());
        if band.min_x < 0 || band.min_y < 0 || band.max_x >= width || band.max_y >= height {
            note(holders, RoomHolder::GridEdge);
        }
        let band = MeanderGridRect {
            min_x: band.min_x.max(0),
            max_x: band.max_x.min(width - 1),
            min_y: band.min_y.max(0),
            max_y: band.max_y.min(height - 1),
        };
        if band.min_x > band.max_x || band.min_y > band.max_y {
            return;
        }
        let mut routes_in_band: Vec<usize> = Vec::new();
        for (route, index) in self.context.open_indices.iter().enumerate() {
            if route != self.own_route
                && index.count_in_rect(band.min_x, band.max_x, band.min_y, band.max_y) > 0
            {
                routes_in_band.push(route);
                note(holders, RoomHolder::Route(route));
            }
        }
        for y in band.min_y..=band.max_y {
            for x in band.min_x..=band.max_x {
                if self.occupancy.blocked_count_in_rect(x, x, y, y) == Some(0) {
                    continue;
                }
                let key = pack_xy(x, y);
                let reserved = self.context.reserved_cells.contains(&key);
                if reserved {
                    note(holders, RoomHolder::ReservedComb);
                }
                let shared = self.add_sharing_routes(key, holders);
                let of_a_route = shared
                    || routes_in_band.iter().any(|&route| {
                        self.context
                            .open_cells
                            .get(route)
                            .is_some_and(|cells| cells.contains(&key))
                    });
                if !reserved && !of_a_route {
                    note(holders, RoomHolder::FixedObstacle);
                }
            }
        }
    }

    /// Add the other routes that share the cell `key`; `false` when no
    /// route shares it.
    fn add_sharing_routes(&self, key: CellKey, holders: &mut Vec<RoomHolder>) -> bool {
        let shared = self.shared_route_cells;
        let first = shared.partition_point(|entry| entry.0 < key);
        let sharing = shared[first..].iter().take_while(|entry| entry.0 == key);
        let mut any = false;
        for &(_, route) in sharing {
            any = true;
            if route != self.own_route {
                note(holders, RoomHolder::Route(route));
            }
        }
        any
    }
}

/// The room of one strip.
fn strip_room(probe: &StripProbe<'_>, lookup: &HolderLookup<'_>) -> StripRoom {
    let limit_um = probe.config.max_meander_height_um;
    let deepest_free = probe.deepest_free_level();
    let within = deepest_free.and_then(|level| probe.longest_accepted(level, limit_um));
    let without = deepest_free.and_then(|level| probe.longest_accepted(level, f64::INFINITY));
    let (stretch, free_depth_um) = match deepest_free {
        Some(level) => (
            probe.longest_stretch(probe.level_depth_um(level)),
            Some(probe.level_depth_um(level)),
        ),
        None => (Some(probe.allowed_segment()), None),
    };
    let next_level = deepest_free.map_or(0, |level| level + 1);
    let ending = stretch.and_then(|segment| {
        probe.gained_cells(segment, free_depth_um, probe.level_depth_um(next_level))
    });
    let mut free_depth_holders = Vec::new();
    if let Some(band) = ending {
        lookup.add_holders(band, &mut free_depth_holders);
    }
    free_depth_holders.sort_unstable();
    let mut comb_holders = Vec::new();
    match within {
        Some(accepted) if accepted.comb.amplitude_um + EPS >= limit_um => {
            comb_holders.push(RoomHolder::HeightLimit);
        }
        Some(accepted) => {
            let depth_um = probe.level_depth_um(accepted.level);
            let beyond = probe.longest_stretch(depth_um).and_then(|segment| {
                probe.gained_cells(
                    segment,
                    Some(depth_um),
                    probe.level_depth_um(accepted.level + 1),
                )
            });
            if let Some(band) = beyond {
                lookup.add_holders(band, &mut comb_holders);
            }
            comb_holders.sort_unstable();
        }
        None => {}
    }
    StripRoom {
        run_start_um: probe.run.start,
        run_end_um: probe.run.end,
        run_length_um: probe.run.length_um,
        side: probe.side,
        free_depth_um: probe.free_depth_um(deepest_free),
        free_depth_holders,
        comb_within_limit: within.map(|accepted| accepted.comb),
        comb_holders,
        comb_without_limit: without.map(|accepted| accepted.comb),
    }
}

/// One past the deepest level a strip inside the grid of `occupancy` can
/// have.
fn grid_level_count(occupancy: &OverlayOccupancyQuery<'_>) -> usize {
    usize::try_from(occupancy.grid_width().max(occupancy.grid_height())).unwrap_or(0) + 2
}

/// The free depth in um beside `run` on `side` as the report reads it
/// (`StripRoom::free_depth_um`: below it the strip check leaves a stretch
/// for the narrowest comb; 0 when the shallowest strip leaves none), under
/// the rules of `config`. It is looked for no deeper than the row of cells
/// a strip of `cap_um` reaches: a side that is free that far answers with
/// the depth at which that row ends, which is at least `cap_um`.
pub(crate) fn free_depth_um(
    run: CenterlineStraightRun,
    side: MeanderSide,
    cap_um: f64,
    grid: &GeometryGridSpec,
    occupancy: &OverlayOccupancyQuery<'_>,
    config: &RoomConfig,
) -> f64 {
    let first_boundary_um = first_boundary_um(run, side, grid);
    let cap_level = ((cap_um - first_boundary_um) / grid.grid_size_um)
        .ceil()
        .max(0.0) as usize;
    let probe = StripProbe {
        run,
        side,
        first_boundary_um,
        level_count: grid_level_count(occupancy).min(cap_level + 1),
        max_bumps: 0, // the free depth is that of the narrowest comb; no count is read
        grid,
        occupancy,
        config,
    };
    probe.free_depth_um(probe.deepest_free_level())
}

fn check_room_config(config: &RoomConfig) -> Result<(), String> {
    let positive = |value: f64| value.is_finite() && value > 0.0;
    if !positive(config.bend_radius_um) {
        return Err("bend_radius_um must be finite and > 0".into());
    }
    if !positive(config.max_meander_height_um) {
        return Err("max_meander_height_um must be finite and > 0".into());
    }
    if !positive(config.min_segment_length_um) {
        return Err("min_segment_length_um must be finite and > 0".into());
    }
    if !config.min_straight_um.is_finite() || !config.endpoint_inset_um.is_finite() {
        return Err("min_straight_um and endpoint_inset_um must be finite".into());
    }
    if config.endpoint_inset_um < 0.0 || config.clearance_radius_cells < 0 {
        return Err("endpoint_inset_um and clearance_radius_cells must be >= 0".into());
    }
    Ok(())
}

/// The room of the registered geometries `geometry_indices`, read from the
/// context as it stands: the registered routes, the fixed obstacles and
/// the cells reserved so far (from the index of the reserved cells, or
/// from the cells themselves when the context has no index). Nothing is
/// planned and nothing is reserved. An error for a context without
/// occupancy, a geometry index out of range and a config the planner
/// would refuse.
pub fn registered_room(
    context: &RegisteredPlmContext,
    geometry_indices: &[usize],
    grid: &GeometryGridSpec,
    config: &RoomConfig,
) -> Result<RoomReport, String> {
    check_room_config(config)?;
    let base_prefix = context
        .base_prefix
        .as_ref()
        .ok_or_else(|| "the meander occupancy is not built".to_string())?;
    let sides: &[MeanderSide] = match config.side_policy {
        AutoMeanderSidePolicy::Left => &[MeanderSide::Left],
        AutoMeanderSidePolicy::Right => &[MeanderSide::Right],
        AutoMeanderSidePolicy::Both => &[MeanderSide::Left, MeanderSide::Right],
    };
    let mut shared_route_cells = context.shared_route_cells.clone();
    shared_route_cells.sort_unstable();
    let mut nets = Vec::with_capacity(geometry_indices.len());
    for &geometry_index in geometry_indices {
        let geometry = context
            .geometries
            .get(geometry_index)
            .ok_or_else(|| "registered meander geometry index is out of range".to_string())?;
        let own_route = geometry.registered_open_index;
        let (Some(open_cells), Some(open_index)) = (
            context.open_cells.get(own_route),
            context.open_indices.get(own_route),
        ) else {
            return Err("registered meander route index is out of range".into());
        };
        let occupancy = OverlayOccupancyQuery::new(
            base_prefix,
            Some(open_cells),
            Some(open_index),
            Some(&context.reserved_cells),
            context.reserved_index.as_ref(),
            None,
        );
        let lookup = HolderLookup {
            context,
            shared_route_cells: &shared_route_cells,
            own_route,
            occupancy: &occupancy,
        };
        let runs =
            extract_axis_aligned_straight_runs(&geometry.centerline, config.min_segment_length_um);
        let longest_run_um = runs.iter().map(|run| run.length_um).fold(0.0, f64::max);
        let level_count = grid_level_count(&occupancy);
        let mut strips = Vec::new();
        for run in runs {
            let usable = run.length_um - 2.0 * config.endpoint_inset_um + EPS;
            if usable < narrowest_comb_um(config) {
                continue;
            }
            for &side in sides {
                let probe = StripProbe {
                    run,
                    side,
                    first_boundary_um: first_boundary_um(run, side, grid),
                    level_count,
                    max_bumps: geometry.max_bumps,
                    grid,
                    occupancy: &occupancy,
                    config,
                };
                strips.push(strip_room(&probe, &lookup));
            }
        }
        nets.push(NetRoom {
            geometry_index,
            longest_run_um,
            strips,
        });
    }
    let shallowest_um = min_comb_amplitude_um(config.bend_radius_um, config.min_straight_um);
    Ok(RoomReport {
        narrowest_comb_um: narrowest_comb_um(config),
        shallowest_comb_depth_um: shallowest_um + GRID_CLOSING_ROOM_UM,
        smallest_comb_extra_um: MeanderTurnModel::smallest()
            .inserted_extra_length_um(config.bend_radius_um, shallowest_um),
        nets,
    })
}

#[cfg(test)]
mod tests {
    use rustc_hash::FxHashSet;

    use super::*;
    use crate::engine::{
        build_registered_open_indices, build_registered_open_sets, collect_meander_route_cell_sets,
        MeanderRegistrationProfile, RegisteredOpenSets,
    };
    use crate::meander::plan::RegisteredMeanderGeometry;
    use crate::meander::search::{
        plan_auto_analytic_meander_for_centerline_with_prefix, DenseOccupancyPrefix,
    };
    use crate::obstacle_map::ObstacleMap;

    const SIZE: i32 = 200;
    /// The row of the net under test: its line runs at y = 100.5.
    const OWN_ROW: i32 = 100;
    const RADIUS_UM: f64 = 1.0;
    const MAX_BUMPS: usize = 29;

    fn grid() -> GeometryGridSpec {
        GeometryGridSpec::new(1.0, 0.0, 0.0).expect("a valid grid")
    }

    fn config(limit_um: f64) -> RoomConfig {
        RoomConfig {
            bend_radius_um: RADIUS_UM,
            min_straight_um: 0.5,
            max_meander_height_um: limit_um,
            min_segment_length_um: 1.0,
            endpoint_inset_um: 0.0,
            clearance_radius_cells: 0,
            side_policy: AutoMeanderSidePolicy::Both,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        }
    }

    /// A straight route along a row or a column of cells, from the cell
    /// `from` to the cell `to`; its line runs through the cells' centres.
    #[derive(Clone, Copy)]
    struct Line {
        from: (i32, i32),
        to: (i32, i32),
    }

    impl Line {
        fn cells(self) -> Vec<(i32, i32)> {
            let (x0, x1) = (self.from.0.min(self.to.0), self.from.0.max(self.to.0));
            let (y0, y1) = (self.from.1.min(self.to.1), self.from.1.max(self.to.1));
            (x0..=x1)
                .flat_map(|x| (y0..=y1).map(move |y| (x, y)))
                .collect()
        }

        fn centerline(self, grid: &GeometryGridSpec) -> Vec<(f64, f64)> {
            let centre = |(x, y): (i32, i32)| {
                (
                    grid.origin_x_um + (f64::from(x) + 0.5) * grid.grid_size_um,
                    grid.origin_y_um + (f64::from(y) + 0.5) * grid.grid_size_um,
                )
            };
            vec![centre(self.from), centre(self.to)]
        }
    }

    /// The route in +x along the cell row `row`, from column `first` to
    /// column `last`.
    fn row(row: i32, first: i32, last: i32) -> Line {
        Line {
            from: (first, row),
            to: (last, row),
        }
    }

    const OWN: Line = Line {
        from: (20, OWN_ROW),
        to: (80, OWN_ROW),
    };

    fn across(at_row: i32) -> Line {
        row(at_row, 0, SIZE - 1)
    }

    /// A context registered the way the binding registers one: the routes'
    /// cells grown by a keep-out of one cell, the open sets, the shared
    /// cells, and the occupancy with the routes blocked.
    fn registered_on(
        grid: &GeometryGridSpec,
        routes: &[Line],
        obstacle_cells: &[(i32, i32)],
    ) -> RegisteredPlmContext {
        let mut map = ObstacleMap::new(SIZE, SIZE);
        let mut base_static: FxHashSet<CellKey> = FxHashSet::default();
        for &(x, y) in obstacle_cells {
            map.add_static_cell(x, y);
            base_static.insert(pack_xy(x, y));
        }
        let cells: Vec<Vec<(i32, i32)>> = routes.iter().map(|route| route.cells()).collect();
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
            let (x, y) = crate::obstacle_map::unpack_xy(key);
            map.add_static_cell(x, y);
        }
        let base_prefix = DenseOccupancyPrefix::from_obstacle_map(&map, None);
        let open_indices = build_registered_open_indices(&base_prefix, &open_cells);
        let geometries = routes
            .iter()
            .enumerate()
            .map(|(index, route)| RegisteredMeanderGeometry {
                centerline: route.centerline(grid),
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

    fn registered(routes: &[Line], obstacle_cells: &[(i32, i32)]) -> RegisteredPlmContext {
        registered_on(&grid(), routes, obstacle_cells)
    }

    fn room_of_own_on(
        context: &RegisteredPlmContext,
        grid: &GeometryGridSpec,
        config: &RoomConfig,
    ) -> NetRoom {
        let report = registered_room(context, &[0], grid, config)
            .expect("the room of a registered geometry");
        assert_eq!(report.narrowest_comb_um, 5.0);
        assert!((report.shallowest_comb_depth_um - 2.532).abs() < 1.0e-12);
        assert_eq!(report.smallest_comb_extra_um, extra_um(1, 2.5));
        report.nets.into_iter().next().expect("one net was asked")
    }

    fn room_of_own(context: &RegisteredPlmContext, limit_um: f64) -> NetRoom {
        room_of_own_on(context, &grid(), &config(limit_um))
    }

    fn strip(room: &NetRoom, side: MeanderSide) -> &StripRoom {
        room.strips
            .iter()
            .find(|strip| strip.side == side)
            .expect("the net has one run with two sides")
    }

    /// The planner's search itself, asked for `extra_um` on the own net on
    /// `side` under the rules of `room`.
    fn planner_places_on(
        context: &RegisteredPlmContext,
        grid: &GeometryGridSpec,
        room: &RoomConfig,
        side: MeanderSide,
        extra_um: f64,
    ) -> bool {
        let limit_um = room.max_meander_height_um;
        let request = AutoMeanderConfig {
            requested_extra_length_um: extra_um,
            min_bend_radius_um: room.bend_radius_um,
            min_straight_um: room.min_straight_um,
            max_bumps: MAX_BUMPS,
            max_meander_height_um: limit_um,
            box_depth_um: limit_um,
            min_segment_length_um: room.min_segment_length_um,
            endpoint_inset_um: room.endpoint_inset_um,
            clearance_radius_cells: room.clearance_radius_cells,
            side_policy: match side {
                MeanderSide::Left => AutoMeanderSidePolicy::Left,
                MeanderSide::Right => AutoMeanderSidePolicy::Right,
            },
            mode: room.mode,
        };
        plan_auto_analytic_meander_for_centerline_with_prefix(
            &context.geometries[0].centerline,
            grid,
            context.base_prefix.as_ref().expect("the occupancy"),
            Some(&context.open_cells[0]),
            Some(&context.open_indices[0]),
            None,
            context.reserved_index.as_ref(),
            None,
            &request,
        )
        .is_ok()
    }

    fn planner_places(
        context: &RegisteredPlmContext,
        side: MeanderSide,
        extra_um: f64,
        limit_um: f64,
    ) -> bool {
        planner_places_on(context, &grid(), &config(limit_um), side, extra_um)
    }

    fn extra_um(u_turns: usize, amplitude_um: f64) -> f64 {
        MeanderTurnModel::from_u_turns(u_turns)
            .expect("an odd number of U-turns")
            .inserted_extra_length_um(RADIUS_UM, amplitude_um)
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1.0e-9
    }

    #[test]
    fn a_strip_free_on_both_sides_takes_the_widest_comb_at_the_limit() {
        let context = registered(&[OWN], &[]);
        let room = room_of_own(&context, 8.0);
        assert_eq!(room.longest_run_um, 60.0);
        assert_eq!(room.strips.len(), 2);
        // 14 excursions are 57 um wide and fit the 60 um; 15 would need 61
        for (side, free_depth_um) in [(MeanderSide::Left, 99.5), (MeanderSide::Right, 100.5)] {
            let strip = strip(&room, side);
            assert_eq!(strip.run_start_um, (20.5, 100.5));
            assert_eq!(strip.run_end_um, (80.5, 100.5));
            assert_eq!(strip.run_length_um, 60.0);
            let comb = strip.comb_within_limit.expect("a comb fits");
            assert_eq!(comb.u_turns, 27);
            assert!(close(comb.amplitude_um, 8.0));
            assert!(close(comb.extra_um, extra_um(27, 8.0)));
            assert!(close(strip.free_depth_um, free_depth_um));
            assert_eq!(strip.free_depth_holders, vec![RoomHolder::GridEdge]);
            // the limit bounds the comb, no cell does
            assert_eq!(strip.comb_holders, vec![RoomHolder::HeightLimit]);
            let deep = strip.comb_without_limit.expect("a comb fits");
            assert_eq!(deep.u_turns, 27);
            let deepest = free_depth_um - GRID_CLOSING_ROOM_UM - ROOM_LEVEL_MARGIN_UM;
            assert!(close(deep.amplitude_um, deepest));
            assert!(planner_places(&context, side, comb.extra_um, 8.0));
            assert!(!planner_places(&context, side, comb.extra_um + 0.01, 8.0));
        }
        assert_eq!(
            room.largest_within_limit().map(|comb| comb.u_turns),
            Some(27)
        );
        assert!(room.largest_without_limit().expect("a comb fits").extra_um > extra_um(27, 99.0));
    }

    #[test]
    fn a_route_beside_the_strip_bounds_the_comb_and_is_named() {
        // the other route's keep-out starts at row 109: rows 101 to 108 are free
        let context = registered(&[OWN, across(OWN_ROW + 10)], &[]);
        let room = room_of_own(&context, 20.0);
        let left = strip(&room, MeanderSide::Left);
        assert!(close(left.free_depth_um, 8.5));
        assert_eq!(left.free_depth_holders, vec![RoomHolder::Route(1)]);
        assert_eq!(left.comb_holders, vec![RoomHolder::Route(1)]);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert_eq!(comb.u_turns, 27);
        assert!(comb.amplitude_um < 8.5 - GRID_CLOSING_ROOM_UM);
        assert!(comb.amplitude_um > 8.5 - GRID_CLOSING_ROOM_UM - 1.0e-6);
        assert_eq!(left.comb_without_limit, left.comb_within_limit);
        assert!(planner_places(
            &context,
            MeanderSide::Left,
            comb.extra_um,
            20.0
        ));
        assert!(!planner_places(
            &context,
            MeanderSide::Left,
            comb.extra_um + 0.01,
            20.0
        ));
        let right = strip(&room, MeanderSide::Right);
        assert_eq!(right.free_depth_holders, vec![RoomHolder::GridEdge]);
        assert_eq!(right.comb_holders, vec![RoomHolder::HeightLimit]);
        let at_the_limit = right.comb_within_limit.expect("a comb fits");
        assert!(close(at_the_limit.amplitude_um, 20.0));
    }

    /// The net of 61 cells through the middle of the grid in `direction`,
    /// and a route across the grid ten cells to its left.
    fn net_with_a_route_on_its_left(direction: (i32, i32)) -> [Line; 2] {
        let (dx, dy) = direction;
        let own = Line {
            from: (100 - 30 * dx, 100 - 30 * dy),
            to: (100 + 30 * dx, 100 + 30 * dy),
        };
        // the left of (dx, dy) is (-dy, dx)
        let beside = if dx == 0 {
            Line {
                from: (100 - 10 * dy, 0),
                to: (100 - 10 * dy, SIZE - 1),
            }
        } else {
            across(100 + 10 * dx)
        };
        [own, beside]
    }

    #[test]
    fn the_room_is_the_same_in_all_four_directions() {
        for direction in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let routes = net_with_a_route_on_its_left(direction);
            let context = registered(&routes, &[]);
            let room = room_of_own(&context, 20.0);
            assert_eq!(room.strips.len(), 2, "{direction:?}");
            let left = strip(&room, MeanderSide::Left);
            let ends = routes[0].centerline(&grid());
            assert_eq!((left.run_start_um, left.run_end_um), (ends[0], ends[1]));
            assert!(close(left.free_depth_um, 8.5), "{direction:?}");
            assert_eq!(left.free_depth_holders, vec![RoomHolder::Route(1)]);
            assert_eq!(left.comb_holders, vec![RoomHolder::Route(1)]);
            let comb = left.comb_within_limit.expect("a comb fits");
            assert_eq!(comb.u_turns, 27, "{direction:?}");
            assert!(
                (comb.amplitude_um - (8.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6,
                "{direction:?}"
            );
            assert!(
                planner_places(&context, MeanderSide::Left, comb.extra_um, 20.0),
                "{direction:?}"
            );
            assert!(
                !planner_places(&context, MeanderSide::Left, comb.extra_um + 0.01, 20.0),
                "{direction:?}"
            );
            let right = strip(&room, MeanderSide::Right);
            assert_eq!(right.free_depth_holders, vec![RoomHolder::GridEdge]);
            assert_eq!(right.comb_holders, vec![RoomHolder::HeightLimit]);
            let at_the_limit = right.comb_within_limit.expect("a comb fits");
            assert_eq!(at_the_limit.u_turns, 27, "{direction:?}");
            assert!(close(at_the_limit.amplitude_um, 20.0), "{direction:?}");
        }
    }

    #[test]
    fn a_clearance_takes_its_cells_from_the_free_depth() {
        // the strip is grown by two cells: of the rows 101 to 108 that are
        // free, a comb may use up to row 106
        let context = registered(&[OWN, across(OWN_ROW + 10)], &[]);
        let with_clearance = RoomConfig {
            clearance_radius_cells: 2,
            ..config(20.0)
        };
        let room = room_of_own_on(&context, &grid(), &with_clearance);
        let left = strip(&room, MeanderSide::Left);
        assert!(close(left.free_depth_um, 6.5));
        assert_eq!(left.free_depth_holders, vec![RoomHolder::Route(1)]);
        assert_eq!(left.comb_holders, vec![RoomHolder::Route(1)]);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert!((comb.amplitude_um - (6.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6);
        let places = |extra_um: f64| {
            planner_places_on(
                &context,
                &grid(),
                &with_clearance,
                MeanderSide::Left,
                extra_um,
            )
        };
        assert!(places(comb.extra_um));
        assert!(!places(comb.extra_um + 0.01));
        // without the clearance the same strip is two rows deeper
        let plain = room_of_own(&context, 20.0);
        assert!(close(strip(&plain, MeanderSide::Left).free_depth_um, 8.5));
    }

    #[test]
    fn the_room_does_not_depend_on_where_the_grid_begins() {
        let obstacle: Vec<(i32, i32)> = (40..=60)
            .flat_map(|x| (90..=95).map(move |y| (x, y)))
            .collect();
        let routes = [OWN, across(OWN_ROW + 10)];
        let plain = room_of_own(&registered(&routes, &obstacle), 8.0);
        let shifted_grid = GeometryGridSpec::new(1.0, -37.25, 1000.125).expect("a valid grid");
        let context = registered_on(&shifted_grid, &routes, &obstacle);
        let shifted = room_of_own_on(&context, &shifted_grid, &config(8.0));
        assert_eq!(plain.strips.len(), shifted.strips.len());
        for (a, b) in plain.strips.iter().zip(&shifted.strips) {
            assert_eq!(
                b.run_start_um,
                (a.run_start_um.0 - 37.25, a.run_start_um.1 + 1000.125)
            );
            assert_eq!(
                b.run_end_um,
                (a.run_end_um.0 - 37.25, a.run_end_um.1 + 1000.125)
            );
            assert_eq!(a.side, b.side);
            assert!(close(a.free_depth_um, b.free_depth_um));
            assert_eq!(a.free_depth_holders, b.free_depth_holders);
            assert_eq!(a.comb_holders, b.comb_holders);
            for (in_plain, in_shifted) in [
                (a.comb_within_limit, b.comb_within_limit),
                (a.comb_without_limit, b.comb_without_limit),
            ] {
                let (in_plain, in_shifted) = (
                    in_plain.expect("a comb fits"),
                    in_shifted.expect("a comb fits"),
                );
                assert_eq!(in_plain.u_turns, in_shifted.u_turns);
                assert!(close(in_plain.amplitude_um, in_shifted.amplitude_um));
                assert!(close(in_plain.extra_um, in_shifted.extra_um));
            }
        }
        let comb = strip(&shifted, MeanderSide::Right)
            .comb_within_limit
            .expect("a comb fits");
        let places = |extra_um: f64| {
            planner_places_on(
                &context,
                &shifted_grid,
                &config(8.0),
                MeanderSide::Right,
                extra_um,
            )
        };
        assert!(places(comb.extra_um));
        assert!(!places(comb.extra_um + 0.01));
    }

    #[test]
    fn an_obstacle_beside_a_part_of_the_strip_is_named_where_it_bounds_the_comb() {
        // rows 90 to 95 over the columns 40 to 60: deeper than 4.5 um the
        // strip on the right keeps two stretches of 19.5 um
        let obstacle: Vec<(i32, i32)> = (40..=60)
            .flat_map(|x| (90..=95).map(move |y| (x, y)))
            .collect();
        let context = registered(&[OWN], &obstacle);
        let room = room_of_own(&context, 8.0);
        let right = strip(&room, MeanderSide::Right);
        // 27 U-turns in the 4.5 um above the obstacle add more than the 7
        // U-turns that fit beside it at the full 8 um
        let comb = right.comb_within_limit.expect("a comb fits");
        assert_eq!(comb.u_turns, 27);
        assert!((comb.amplitude_um - (4.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6);
        assert!(comb.extra_um > extra_um(7, 8.0));
        // the obstacle keeps the comb shallow; the grid ends the free depth
        assert_eq!(right.comb_holders, vec![RoomHolder::FixedObstacle]);
        assert_eq!(right.free_depth_holders, vec![RoomHolder::GridEdge]);
        assert!(close(right.free_depth_um, 100.5));
        // without the limit one stretch beside the obstacle is the longest
        let deep = right.comb_without_limit.expect("a comb fits");
        assert_eq!(deep.u_turns, 7);
        assert!(planner_places(
            &context,
            MeanderSide::Right,
            comb.extra_um,
            8.0
        ));
        assert!(!planner_places(
            &context,
            MeanderSide::Right,
            comb.extra_um + 0.01,
            8.0
        ));
        let left = strip(&room, MeanderSide::Left);
        assert_eq!(left.free_depth_holders, vec![RoomHolder::GridEdge]);
        assert_eq!(left.comb_holders, vec![RoomHolder::HeightLimit]);
    }

    #[test]
    fn the_comb_reaches_the_limit_when_the_strip_is_just_deep_enough() {
        // a comb of 8 um needs a strip of 8.032 um: the rows 101 to 108
        let just_enough = registered(&[OWN, across(OWN_ROW + 10)], &[]);
        let room = room_of_own(&just_enough, 8.0);
        let left = strip(&room, MeanderSide::Left);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert!(close(comb.amplitude_um, 8.0));
        // the route ends the free depth, but it is the limit that bounds
        // the comb: no net is named for the comb
        assert_eq!(left.free_depth_holders, vec![RoomHolder::Route(1)]);
        assert_eq!(left.comb_holders, vec![RoomHolder::HeightLimit]);
        // one row less and the comb is the strip's, not the limit's
        let one_row_less = registered(&[OWN, across(OWN_ROW + 9)], &[]);
        let room = room_of_own(&one_row_less, 8.0);
        let left = strip(&room, MeanderSide::Left);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert!((comb.amplitude_um - (7.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6);
        assert_eq!(left.comb_holders, vec![RoomHolder::Route(1)]);
        assert!(!planner_places(
            &one_row_less,
            MeanderSide::Left,
            extra_um(27, 8.0),
            8.0
        ));
    }

    #[test]
    fn a_net_between_two_close_nets_has_no_room_and_both_are_named() {
        // the keep-outs of the neighbours start two rows from the line on
        // the left and three on the right; the smallest comb needs 2.532 um
        let context = registered(&[OWN, across(OWN_ROW + 3), across(OWN_ROW - 4)], &[]);
        let room = room_of_own(&context, 8.0);
        assert_eq!(room.largest_within_limit(), None);
        assert_eq!(room.largest_without_limit(), None);
        let left = strip(&room, MeanderSide::Left);
        assert!(close(left.free_depth_um, 1.5));
        assert_eq!(left.free_depth_holders, vec![RoomHolder::Route(1)]);
        assert!(left.comb_holders.is_empty());
        let right = strip(&room, MeanderSide::Right);
        assert!(close(right.free_depth_um, 2.5));
        assert_eq!(right.free_depth_holders, vec![RoomHolder::Route(2)]);
        assert!(!planner_places(&context, MeanderSide::Left, 5.0, 8.0));
        assert!(!planner_places(&context, MeanderSide::Right, 5.0, 8.0));
    }

    #[test]
    fn a_route_whose_keep_out_overlaps_the_nets_own_is_named() {
        // row 101 is held by both routes: no open set has it
        let context = registered(&[OWN, across(OWN_ROW + 2)], &[]);
        assert!(!context.shared_route_cells.is_empty());
        let room = room_of_own(&context, 8.0);
        let left = strip(&room, MeanderSide::Left);
        assert!(close(left.free_depth_um, 0.5));
        assert_eq!(left.comb_within_limit, None);
        assert_eq!(left.free_depth_holders, vec![RoomHolder::Route(1)]);
    }

    #[test]
    fn the_box_of_a_meander_planned_before_is_named() {
        let mut context = registered(&[OWN], &[]);
        let cells: Vec<(i32, i32)> = (0..SIZE).map(|x| (x, OWN_ROW + 6)).collect();
        context.add_reserved_cells(&cells, SIZE);
        let room = room_of_own(&context, 8.0);
        let left = strip(&room, MeanderSide::Left);
        assert!(close(left.free_depth_um, 5.5));
        assert_eq!(left.free_depth_holders, vec![RoomHolder::ReservedComb]);
        assert_eq!(left.comb_holders, vec![RoomHolder::ReservedComb]);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert!((comb.amplitude_um - (5.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6);
        // a context without the index of the reserved cells reads the cells
        context.invalidate_reserved_index();
        assert_eq!(room_of_own(&context, 8.0), room);
    }

    #[test]
    fn a_reserved_box_a_route_and_an_obstacle_in_one_row_are_each_named() {
        // row 106 ends the free depth. It is the first row of the other
        // route's keep-out; the columns 20 to 40 of it are reserved as
        // well, and one cell of it is a fixed obstacle
        let mut context = registered(&[OWN, across(OWN_ROW + 7)], &[(50, OWN_ROW + 6)]);
        let reserved: Vec<(i32, i32)> = (20..=40).map(|x| (x, OWN_ROW + 6)).collect();
        context.add_reserved_cells(&reserved, SIZE);
        let room = room_of_own(&context, 8.0);
        let left = strip(&room, MeanderSide::Left);
        assert!(close(left.free_depth_um, 5.5));
        let all_three = vec![
            RoomHolder::Route(1),
            RoomHolder::FixedObstacle,
            RoomHolder::ReservedComb,
        ];
        assert_eq!(left.free_depth_holders, all_three);
        assert_eq!(left.comb_holders, all_three);
        // without the obstacle none is named
        let mut context = registered(&[OWN, across(OWN_ROW + 7)], &[]);
        context.add_reserved_cells(&reserved, SIZE);
        let room = room_of_own(&context, 8.0);
        assert_eq!(
            strip(&room, MeanderSide::Left).free_depth_holders,
            vec![RoomHolder::Route(1), RoomHolder::ReservedComb]
        );
    }

    #[test]
    fn a_run_too_short_for_the_narrowest_comb_has_no_strip() {
        let context = registered(&[row(OWN_ROW, 20, 24)], &[]);
        let room = room_of_own(&context, 8.0);
        assert_eq!(room.longest_run_um, 4.0);
        assert!(room.strips.is_empty());
        assert_eq!(room.largest_within_limit(), None);
    }

    #[test]
    fn the_room_refuses_what_it_cannot_read() {
        let context = registered(&[OWN], &[]);
        let asked = |indices: &[usize], config: &RoomConfig| {
            registered_room(&context, indices, &grid(), config).map(|report| report.nets.len())
        };
        assert_eq!(asked(&[0], &config(8.0)), Ok(1));
        assert_eq!(
            asked(&[3], &config(8.0)),
            Err("registered meander geometry index is out of range".to_string())
        );
        let no_radius = RoomConfig {
            bend_radius_um: 0.0,
            ..config(8.0)
        };
        assert!(asked(&[0], &no_radius).is_err());
        let empty = RegisteredPlmContext::default();
        assert_eq!(
            registered_room(&empty, &[], &grid(), &config(8.0)),
            Err("the meander occupancy is not built".to_string())
        );
    }
}

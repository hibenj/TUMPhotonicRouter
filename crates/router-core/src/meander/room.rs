//! The room beside a registered route: what one comb can add to it.
//!
//! For every straight run of a registered centerline that is long enough
//! for the narrowest comb, and for each side of it, the report reads
//!
//! * the free depth: how deep the strip beside the run may be so that the
//!   strip check (`projected_free_interval_segments`, the planner's own)
//!   still leaves a stretch for the narrowest comb;
//! * the longest comb the planner's acceptance step takes there, within
//!   the limit on the amplitude and without it;
//! * who holds the cells that bound them.
//!
//! No second model of the occupancy is involved. The free stretches come
//! from the strip check the depth sweep calls, and every comb the report
//! names was handed to `depth_sweep_takes_on_run`, which is the sweep's own
//! step (strip check, box check, analytic plan with the exact length). A
//! length the report gives is therefore one the planner places when it is
//! asked for that length at that depth.
//!
//! The report reads the occupancy as it is when it is asked: the routes,
//! the fixed obstacles and the cells reserved so far. It plans nothing and
//! reserves nothing.

use crate::geometry_realization::{GeometryGridSpec, EPS};
use crate::meander::geometry::{
    MeanderPlanningMode, MeanderSide, MeanderTurnModel, StraightSegment,
};
use crate::meander::plan::RegisteredPlmContext;
use crate::meander::search::{
    build_meander_box_for_segment, depth_sweep_takes_on_run, extract_axis_aligned_straight_runs,
    meander_box_to_grid_rect, point_on_run_at_distance, projected_free_interval_segments,
    segment_length_um, AutoMeanderConfig, AutoMeanderSidePolicy, CenterlineStraightRun,
    MeanderGridRect, OverlayOccupancyQuery, RectOccupancyQuery, GRID_CLOSING_ROOM_UM,
};
use crate::obstacle_map::pack_xy;

/// How far below a cell boundary the report tests a strip, in um. The
/// cells a strip covers change at the boundaries; the deepest strip of one
/// set of cells ends this far before the next boundary, so that rounding
/// cannot move it across. A reported comb is shorter than the longest one
/// of its strip by at most this times its number of legs.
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

/// One comb the planner's acceptance step took.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoomComb {
    /// Length in um the comb adds.
    pub placeable_extra_um: f64,
    /// Its amplitude in um.
    pub amplitude_um: f64,
    /// Its number of U-turns.
    pub u_turns: usize,
}

/// Who holds cells that bound a strip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RoomHolder {
    /// The registered route of this index (its keep-out included).
    Route(usize),
    /// A fixed obstacle: a blocked cell no other route alone accounts for.
    FixedObstacle,
    /// The box of a meander planned before.
    ReservedComb,
    /// The edge of the routing grid.
    GridEdge,
}

/// The room on one side of one straight run.
#[derive(Clone, Debug, PartialEq)]
pub struct StripRoom {
    /// Index of the centerline point at which the run starts.
    pub run_start_index: usize,
    /// Length of the run in um.
    pub run_length_um: f64,
    /// The side of the run.
    pub side: MeanderSide,
    /// Depth in um below which the strip check leaves a stretch for the
    /// narrowest comb; 0 when the shallowest strip leaves none.
    pub free_depth_um: f64,
    /// The longest comb with an amplitude within the limit that was
    /// accepted; `None` when none was.
    pub comb_within_limit: Option<RoomComb>,
    /// The same without the limit on the amplitude.
    pub comb_without_limit: Option<RoomComb>,
    /// Who holds the cells that end the free depth and, when the comb
    /// within the limit is shallower than the limit, those just beyond it;
    /// sorted, each once.
    pub holders: Vec<RoomHolder>,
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
    /// The longest comb within the limit over all strips.
    pub fn largest_within_limit(&self) -> Option<RoomComb> {
        largest(
            self.strips
                .iter()
                .filter_map(|strip| strip.comb_within_limit),
        )
    }

    /// The longest comb without the limit over all strips.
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
    combs.max_by(|a, b| a.placeable_extra_um.total_cmp(&b.placeable_extra_um))
}

/// A comb the levels of a strip allow, before the planner was asked.
#[derive(Clone, Copy)]
struct Candidate {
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

    /// The most excursions a comb of `amplitude_um` can have beside the
    /// run; 0 when no stretch takes a comb.
    fn visual_bumps_at(&self, amplitude_um: f64) -> usize {
        let Some(stretch) = self.longest_stretch(amplitude_um + GRID_CLOSING_ROOM_UM) else {
            return 0;
        };
        let length = segment_length_um(stretch) + EPS;
        let radius = self.config.bend_radius_um;
        let mut bumps = (((length / radius - 1.0) / 4.0).floor().max(0.0) as usize)
            .min(self.max_bumps.div_ceil(2));
        while bumps > 0
            && MeanderTurnModel::from_visual_bumps(bumps)
                .is_none_or(|model| model.insertion_width_um(radius) > length)
        {
            bumps -= 1;
        }
        bumps
    }

    /// The deepest level whose strip leaves a stretch for the narrowest
    /// comb. A deeper strip covers more cells, so the levels with a
    /// stretch are the first ones: the last is found by doubling and
    /// halving.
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

    fn candidate(&self, level: usize, limit_um: f64, visual_bumps: usize) -> Option<Candidate> {
        let model = MeanderTurnModel::from_visual_bumps(visual_bumps)?;
        let amplitude_um = self.amplitude_um(level, limit_um);
        Some(Candidate {
            comb: RoomComb {
                placeable_extra_um: model
                    .inserted_extra_length_um(self.config.bend_radius_um, amplitude_um),
                amplitude_um,
                u_turns: model.u_turns,
            },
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
        let min_height = shallowest_amplitude_um(self.config);
        let top = (0..=deepest_free)
            .find(|&level| self.level_depth_um(level) - GRID_CLOSING_ROOM_UM >= limit_um)
            .unwrap_or(deepest_free);
        let Some(bottom) =
            (0..=top).find(|&level| self.amplitude_um(level, limit_um) >= min_height)
        else {
            return Vec::new();
        };
        let bumps_at = |level: usize| self.visual_bumps_at(self.amplitude_um(level, limit_um));
        let most_bumps = self.max_bumps.div_ceil(2);
        let mut found: Vec<Candidate> = Vec::new();
        let mut best_um = 0.0_f64;
        let mut level = top;
        loop {
            let bumps = bumps_at(level);
            let Some(candidate) = self.candidate(level, limit_um, bumps) else {
                break;
            };
            best_um = best_um.max(candidate.comb.placeable_extra_um);
            found.push(candidate);
            if bumps >= most_bumps || level == bottom || bumps_at(bottom) <= bumps {
                break;
            }
            let (mut more, mut same) = (bottom, level);
            while same - more > 1 {
                let middle = more + (same - more) / 2;
                if bumps_at(middle) > bumps {
                    more = middle;
                } else {
                    same = middle;
                }
            }
            level = more;
            let ceiling = self
                .candidate(level, limit_um, most_bumps)
                .map_or(0.0, |c| c.comb.placeable_extra_um);
            if ceiling <= best_um {
                break;
            }
        }
        found.sort_by(|a, b| {
            b.comb
                .placeable_extra_um
                .total_cmp(&a.comb.placeable_extra_um)
        });
        found
    }

    /// Whether the planner's acceptance step takes the comb: the depth
    /// sweep at the one depth of the comb's amplitude, on this run and
    /// side, asked for the comb's length.
    fn accepted(&self, comb: RoomComb) -> bool {
        let config = AutoMeanderConfig {
            requested_extra_length_um: comb.placeable_extra_um,
            min_bend_radius_um: self.config.bend_radius_um,
            min_straight_um: self.config.min_straight_um,
            max_bumps: self.max_bumps,
            max_meander_height_um: comb.amplitude_um,
            box_depth_um: comb.amplitude_um,
            min_segment_length_um: self.config.min_segment_length_um,
            endpoint_inset_um: self.config.endpoint_inset_um,
            clearance_radius_cells: self.config.clearance_radius_cells,
            side_policy: match self.side {
                MeanderSide::Left => AutoMeanderSidePolicy::Left,
                MeanderSide::Right => AutoMeanderSidePolicy::Right,
            },
            mode: self.config.mode,
        };
        depth_sweep_takes_on_run(&config, self.grid, self.occupancy.clone(), self.run)
    }

    /// The longest candidate the planner accepts.
    fn longest_accepted(&self, deepest_free: usize, limit_um: f64) -> Option<Candidate> {
        self.candidates(deepest_free, limit_um)
            .into_iter()
            .find(|candidate| self.accepted(candidate.comb))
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

fn narrowest_comb_um(config: &RoomConfig) -> f64 {
    (5.0 * config.bend_radius_um).max(config.min_segment_length_um)
}

fn shallowest_amplitude_um(config: &RoomConfig) -> f64 {
    2.0 * config.bend_radius_um + config.min_straight_um.max(0.0)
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

/// What the holders of a strip are read from.
struct HolderLookup<'a> {
    context: &'a RegisteredPlmContext,
    own_route: usize,
    occupancy: &'a OverlayOccupancyQuery<'a>,
}

impl HolderLookup<'_> {
    /// Add who holds the blocked cells of `band` to `holders`. A route is
    /// named when one of its own cells lies in the band, or a cell it
    /// shares with another route. A blocked cell that neither a reserved
    /// box nor a shared cell nor another route's own cells account for is
    /// a fixed obstacle. A band that leaves the grid names the grid's edge
    /// and is read as far as it lies inside.
    fn add_holders(&self, band: MeanderGridRect, holders: &mut Vec<RoomHolder>) {
        let (width, height) = (self.occupancy.grid_width(), self.occupancy.grid_height());
        if band.min_x < 0 || band.min_y < 0 || band.max_x >= width || band.max_y >= height {
            holders.push(RoomHolder::GridEdge);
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
        let mut own_cells_of_others = 0u32;
        for (route, index) in self.context.open_indices.iter().enumerate() {
            if route == self.own_route {
                continue;
            }
            let count = index.count_in_rect(band.min_x, band.max_x, band.min_y, band.max_y);
            if count > 0 {
                holders.push(RoomHolder::Route(route));
                own_cells_of_others = own_cells_of_others.saturating_add(count);
            }
        }
        let mut unexplained = 0u32;
        for y in band.min_y..=band.max_y {
            for x in band.min_x..=band.max_x {
                if self.occupancy.blocked_count_in_rect(x, x, y, y) == Some(0) {
                    continue;
                }
                if self.context.reserved_cells.contains(&pack_xy(x, y)) {
                    holders.push(RoomHolder::ReservedComb);
                } else if !self.add_sharing_routes(x, y, holders) {
                    unexplained += 1;
                }
            }
        }
        if unexplained > own_cells_of_others {
            holders.push(RoomHolder::FixedObstacle);
        }
    }

    /// Add the other routes that share the cell; `false` when no route
    /// shares it.
    fn add_sharing_routes(&self, x: i32, y: i32, holders: &mut Vec<RoomHolder>) -> bool {
        let key = pack_xy(x, y);
        let shared = &self.context.shared_route_cells;
        let first = shared.partition_point(|entry| entry.0 < key);
        let sharing = shared[first..].iter().take_while(|entry| entry.0 == key);
        let mut any = false;
        for &(_, route) in sharing {
            any = true;
            if route != self.own_route {
                holders.push(RoomHolder::Route(route));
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
    let mut holders = Vec::new();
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
    if let Some(band) = ending {
        lookup.add_holders(band, &mut holders);
    }
    if let Some(candidate) = within.filter(|c| c.comb.amplitude_um < limit_um) {
        let depth_um = candidate.comb.amplitude_um + GRID_CLOSING_ROOM_UM;
        let beyond = probe.longest_stretch(depth_um).and_then(|segment| {
            probe.gained_cells(
                segment,
                Some(depth_um),
                probe.level_depth_um(candidate.level + 1),
            )
        });
        if let Some(band) = beyond {
            lookup.add_holders(band, &mut holders);
        }
    }
    holders.sort_unstable();
    holders.dedup();
    StripRoom {
        run_start_index: probe.run.start_index,
        run_length_um: probe.run.length_um,
        side: probe.side,
        free_depth_um: deepest_free.map_or(0.0, |level| {
            probe.level_depth_um(level) + ROOM_LEVEL_MARGIN_UM
        }),
        comb_within_limit: within.map(|candidate| candidate.comb),
        comb_without_limit: without.map(|candidate| candidate.comb),
        holders,
    }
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
/// the cells reserved so far. Nothing is planned and nothing is reserved.
/// An error for a context without occupancy, a geometry index out of
/// range and a config the planner would refuse.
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
            None,
            context.reserved_index.as_ref(),
            None,
        );
        let lookup = HolderLookup {
            context,
            own_route,
            occupancy: &occupancy,
        };
        let runs =
            extract_axis_aligned_straight_runs(&geometry.centerline, config.min_segment_length_um);
        let longest_run_um = runs.iter().map(|run| run.length_um).fold(0.0, f64::max);
        let level_count =
            usize::try_from(occupancy.grid_width().max(occupancy.grid_height())).unwrap_or(0) + 2;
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
    let smallest = MeanderTurnModel::from_visual_bumps(1).map_or(0.0, |model| {
        model.inserted_extra_length_um(config.bend_radius_um, shallowest_amplitude_um(config))
    });
    Ok(RoomReport {
        narrowest_comb_um: narrowest_comb_um(config),
        shallowest_comb_depth_um: shallowest_amplitude_um(config) + GRID_CLOSING_ROOM_UM,
        smallest_comb_extra_um: smallest,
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
        plan_auto_analytic_meander_for_centerline_depth_sweep_with_prefix, DenseOccupancyPrefix,
    };
    use crate::obstacle_map::{CellKey, ObstacleMap};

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

    /// A horizontal route in +x along the cell row `row`, from column
    /// `first` to column `last`.
    #[derive(Clone, Copy)]
    struct Row {
        row: i32,
        first: i32,
        last: i32,
    }

    const OWN: Row = Row {
        row: OWN_ROW,
        first: 20,
        last: 80,
    };

    fn across(row: i32) -> Row {
        Row {
            row,
            first: 0,
            last: SIZE - 1,
        }
    }

    /// A context registered the way the binding registers one: the routes'
    /// cells grown by a keep-out of one cell, the open sets, the shared
    /// cells, and the occupancy with the routes blocked.
    fn registered(routes: &[Row], obstacle_cells: &[(i32, i32)]) -> RegisteredPlmContext {
        let mut map = ObstacleMap::new(SIZE, SIZE);
        let mut base_static: FxHashSet<CellKey> = FxHashSet::default();
        for &(x, y) in obstacle_cells {
            map.add_static_cell(x, y);
            base_static.insert(pack_xy(x, y));
        }
        let cells: Vec<Vec<(i32, i32)>> = routes
            .iter()
            .map(|route| (route.first..=route.last).map(|x| (x, route.row)).collect())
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
            let (x, y) = crate::obstacle_map::unpack_xy(key);
            map.add_static_cell(x, y);
        }
        let base_prefix = DenseOccupancyPrefix::from_obstacle_map(&map, None);
        let open_indices = build_registered_open_indices(&base_prefix, &open_cells);
        let geometries = routes
            .iter()
            .enumerate()
            .map(|(index, route)| RegisteredMeanderGeometry {
                centerline: vec![
                    (f64::from(route.first) + 0.5, f64::from(route.row) + 0.5),
                    (f64::from(route.last) + 0.5, f64::from(route.row) + 0.5),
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

    fn room_of_own(context: &RegisteredPlmContext, limit_um: f64) -> NetRoom {
        let report = registered_room(context, &[0], &grid(), &config(limit_um))
            .expect("the room of a registered geometry");
        assert_eq!(report.narrowest_comb_um, 5.0);
        assert!((report.shallowest_comb_depth_um - 2.532).abs() < 1.0e-12);
        report.nets.into_iter().next().expect("one net was asked")
    }

    fn strip(room: &NetRoom, side: MeanderSide) -> &StripRoom {
        room.strips
            .iter()
            .find(|strip| strip.side == side)
            .expect("the net has one run with two sides")
    }

    /// The planner itself, asked for `extra_um` on the own net on `side`
    /// under the limit `limit_um`, at every depth a comb could have.
    fn planner_places(
        context: &RegisteredPlmContext,
        side: MeanderSide,
        extra_um: f64,
        limit_um: f64,
    ) -> bool {
        let room = config(limit_um);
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
        let depths: Vec<f64> = (0..4000)
            .map(|step| limit_um - 0.005 * f64::from(step))
            .take_while(|depth| *depth > 2.0)
            .collect();
        plan_auto_analytic_meander_for_centerline_depth_sweep_with_prefix(
            &context.geometries[0].centerline,
            &grid(),
            context.base_prefix.as_ref().expect("the occupancy"),
            Some(&context.open_cells[0]),
            Some(&context.open_indices[0]),
            None,
            context.reserved_index.as_ref(),
            None,
            &request,
            &depths,
        )
        .is_ok()
    }

    fn extra_um(u_turns: usize, amplitude_um: f64) -> f64 {
        MeanderTurnModel::from_u_turns(u_turns)
            .expect("an odd number of U-turns")
            .inserted_extra_length_um(RADIUS_UM, amplitude_um)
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
            let comb = strip.comb_within_limit.expect("a comb fits");
            assert_eq!((comb.u_turns, comb.amplitude_um), (27, 8.0));
            assert_eq!(comb.placeable_extra_um, extra_um(27, 8.0));
            assert!((strip.free_depth_um - free_depth_um).abs() < 1.0e-9);
            assert_eq!(strip.holders, vec![RoomHolder::GridEdge]);
            let deep = strip.comb_without_limit.expect("a comb fits");
            assert_eq!(deep.u_turns, 27);
            let deepest = free_depth_um - GRID_CLOSING_ROOM_UM - ROOM_LEVEL_MARGIN_UM;
            assert!((deep.amplitude_um - deepest).abs() < 1.0e-9);
            assert!(planner_places(&context, side, comb.placeable_extra_um, 8.0));
            assert!(!planner_places(
                &context,
                side,
                comb.placeable_extra_um + 0.01,
                8.0
            ));
        }
        assert_eq!(
            room.largest_within_limit().map(|comb| comb.u_turns),
            Some(27)
        );
        assert!(
            room.largest_without_limit()
                .expect("a comb fits")
                .placeable_extra_um
                > extra_um(27, 99.0)
        );
    }

    #[test]
    fn a_route_beside_the_strip_bounds_the_comb_and_is_named() {
        // the other route's keep-out starts at row 109: rows 101 to 108 are free
        let context = registered(&[OWN, across(OWN_ROW + 10)], &[]);
        let room = room_of_own(&context, 20.0);
        let left = strip(&room, MeanderSide::Left);
        assert!((left.free_depth_um - 8.5).abs() < 1.0e-9);
        assert_eq!(left.holders, vec![RoomHolder::Route(1)]);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert_eq!(comb.u_turns, 27);
        assert!(comb.amplitude_um < 8.5 - GRID_CLOSING_ROOM_UM);
        assert!(comb.amplitude_um > 8.5 - GRID_CLOSING_ROOM_UM - 1.0e-6);
        assert_eq!(left.comb_without_limit, left.comb_within_limit);
        assert!(planner_places(
            &context,
            MeanderSide::Left,
            comb.placeable_extra_um,
            20.0
        ));
        assert!(!planner_places(
            &context,
            MeanderSide::Left,
            comb.placeable_extra_um + 0.01,
            20.0
        ));
        let right = strip(&room, MeanderSide::Right);
        assert_eq!(right.holders, vec![RoomHolder::GridEdge]);
        assert_eq!(
            right.comb_within_limit.map(|comb| comb.amplitude_um),
            Some(20.0)
        );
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
        assert!(comb.placeable_extra_um > extra_um(7, 8.0));
        assert_eq!(
            right.holders,
            vec![RoomHolder::FixedObstacle, RoomHolder::GridEdge]
        );
        assert!((right.free_depth_um - 100.5).abs() < 1.0e-9);
        // without the limit one stretch beside the obstacle is the longest
        let deep = right.comb_without_limit.expect("a comb fits");
        assert_eq!(deep.u_turns, 7);
        assert!(planner_places(
            &context,
            MeanderSide::Right,
            comb.placeable_extra_um,
            8.0
        ));
        assert!(!planner_places(
            &context,
            MeanderSide::Right,
            comb.placeable_extra_um + 0.01,
            8.0
        ));
        let left = strip(&room, MeanderSide::Left);
        assert_eq!(left.holders, vec![RoomHolder::GridEdge]);
    }

    #[test]
    fn the_comb_reaches_the_limit_when_the_strip_is_just_deep_enough() {
        // a comb of 8 um needs a strip of 8.032 um: the rows 101 to 108
        let just_enough = registered(&[OWN, across(OWN_ROW + 10)], &[]);
        let left = room_of_own(&just_enough, 8.0);
        let comb = strip(&left, MeanderSide::Left)
            .comb_within_limit
            .expect("a comb fits");
        assert_eq!(comb.amplitude_um, 8.0);
        assert_eq!(
            strip(&left, MeanderSide::Left).holders,
            vec![RoomHolder::Route(1)]
        );
        // one row less and the comb is the strip's, not the limit's
        let one_row_less = registered(&[OWN, across(OWN_ROW + 9)], &[]);
        let left = room_of_own(&one_row_less, 8.0);
        let comb = strip(&left, MeanderSide::Left)
            .comb_within_limit
            .expect("a comb fits");
        assert!((comb.amplitude_um - (7.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6);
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
        assert!((left.free_depth_um - 1.5).abs() < 1.0e-9);
        assert_eq!(left.holders, vec![RoomHolder::Route(1)]);
        let right = strip(&room, MeanderSide::Right);
        assert!((right.free_depth_um - 2.5).abs() < 1.0e-9);
        assert_eq!(right.holders, vec![RoomHolder::Route(2)]);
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
        assert!((left.free_depth_um - 0.5).abs() < 1.0e-9);
        assert_eq!(left.comb_within_limit, None);
        assert_eq!(left.holders, vec![RoomHolder::Route(1)]);
    }

    #[test]
    fn the_box_of_a_meander_planned_before_is_named() {
        let mut context = registered(&[OWN], &[]);
        let cells: Vec<(i32, i32)> = (0..SIZE).map(|x| (x, OWN_ROW + 6)).collect();
        context.add_reserved_cells(&cells, SIZE);
        let room = room_of_own(&context, 8.0);
        let left = strip(&room, MeanderSide::Left);
        assert!((left.free_depth_um - 5.5).abs() < 1.0e-9);
        assert_eq!(left.holders, vec![RoomHolder::ReservedComb]);
        let comb = left.comb_within_limit.expect("a comb fits");
        assert!((comb.amplitude_um - (5.5 - GRID_CLOSING_ROOM_UM)).abs() < 1.0e-6);
    }

    #[test]
    fn a_run_too_short_for_the_narrowest_comb_has_no_strip() {
        let short = Row {
            row: OWN_ROW,
            first: 20,
            last: 24,
        };
        let context = registered(&[short], &[]);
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

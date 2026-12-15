//! Obstacle-aware analytic meander search.
//!
//! This module layers grid occupancy checks and search over the lower-level
//! analytic meander planner in `geometry.rs`.

use std::borrow::Cow;
use std::time::Instant;

use rustc_hash::FxHashSet;

#[cfg(test)]
use crate::geometry_realization::generate_waveguide_polygon;
use crate::geometry_realization::{
    centerline_length_um, distance, push_physical_if_different, GeometryError, GeometryGridSpec,
    EPS,
};
use crate::meander::geometry::{
    fill_box_multi_bump_footprints, plan_analytic_meander, AnalyticMeanderConfig,
    AnalyticMeanderFootprint, AnalyticMeanderPlan, MeanderBox, MeanderPlanningError,
    MeanderPlanningMode, MeanderSide, PhysicalPoint, StraightSegment,
};
use crate::obstacle_map::{unpack_xy, CellKey, ObstacleMap};
use crate::static_obstacle_builder::floor_snap_to_grid;
#[cfg(test)]
use crate::static_obstacle_builder::{rasterize_polygon, StaticGridSpec};

/// An inclusive rectangle of grid cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeanderGridRect {
    /// Lowest cell column, inclusive.
    pub min_x: i32,
    /// Highest cell column, inclusive.
    pub max_x: i32,
    /// Lowest cell row, inclusive.
    pub min_y: i32,
    /// Highest cell row, inclusive.
    pub max_y: i32,
}

/// A two-dimensional prefix sum over the blocked cells of the grid: it
/// gives the number of blocked cells in any rectangle in constant time.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseOccupancyPrefix {
    width: i32,
    height: i32,
    prefix: Vec<u32>,
}

impl DenseOccupancyPrefix {
    /// The prefix of a `width` x `height` grid (in cells) in which exactly
    /// the given cells are blocked. Cells outside the grid are ignored.
    pub fn from_blocked_keys(width: i32, height: i32, blocked_keys: &FxHashSet<CellKey>) -> Self {
        let w = usize::try_from(width).unwrap_or(0);
        let h = usize::try_from(height).unwrap_or(0);
        let mut occupancy = vec![0u8; w.saturating_mul(h)];

        for &key in blocked_keys {
            let (x, y) = unpack_xy(key);
            if x >= 0 && y >= 0 && x < width && y < height {
                let xu = usize::try_from(x).expect("non-negative x fits usize");
                let yu = usize::try_from(y).expect("non-negative y fits usize");
                occupancy[yu * w + xu] = 1;
            }
        }

        Self::from_occupancy(width, height, &occupancy)
    }

    /// The prefix of the obstacle map's blocked cells, with `opened_cells`
    /// counted as free.
    pub fn from_obstacle_map(
        obstacle_map: &ObstacleMap,
        opened_cells: Option<&FxHashSet<CellKey>>,
    ) -> Self {
        Self::from_obstacle_map_with_overrides(obstacle_map, opened_cells, None)
    }

    /// The prefix of the obstacle map's blocked cells, with `opened_cells`
    /// counted as free and `extra_blocked_cells` as blocked; a cell in both
    /// is blocked.
    pub fn from_obstacle_map_with_overrides(
        obstacle_map: &ObstacleMap,
        opened_cells: Option<&FxHashSet<CellKey>>,
        extra_blocked_cells: Option<&FxHashSet<CellKey>>,
    ) -> Self {
        let width = obstacle_map.width();
        let height = obstacle_map.height();
        let w = usize::try_from(width).unwrap_or(0);
        let h = usize::try_from(height).unwrap_or(0);
        let mut occupancy = vec![0u8; w.saturating_mul(h)];

        for y in 0..h {
            for x in 0..w {
                let xi = i32::try_from(x).expect("x fits i32");
                let yi = i32::try_from(y).expect("y fits i32");
                if obstacle_map.is_blocked(xi, yi) {
                    occupancy[y * w + x] = 1;
                }
            }
        }

        if let Some(opened) = opened_cells {
            for key in opened {
                let (x, y) = unpack_xy(*key);
                if x >= 0 && y >= 0 && x < width && y < height {
                    let xu = usize::try_from(x).expect("non-negative x fits usize");
                    let yu = usize::try_from(y).expect("non-negative y fits usize");
                    occupancy[yu * w + xu] = 0;
                }
            }
        }

        if let Some(extra_blocked) = extra_blocked_cells {
            for key in extra_blocked {
                let (x, y) = unpack_xy(*key);
                if x >= 0 && y >= 0 && x < width && y < height {
                    let xu = usize::try_from(x).expect("non-negative x fits usize");
                    let yu = usize::try_from(y).expect("non-negative y fits usize");
                    occupancy[yu * w + xu] = 1;
                }
            }
        }

        Self::from_occupancy(width, height, &occupancy)
    }

    fn from_occupancy(width: i32, height: i32, occupancy: &[u8]) -> Self {
        let w = usize::try_from(width).unwrap_or(0);
        let h = usize::try_from(height).unwrap_or(0);
        let stride = w + 1;
        let mut prefix = vec![0u32; (w + 1) * (h + 1)];

        for y in 0..h {
            let mut row_sum = 0u32;
            for x in 0..w {
                row_sum = row_sum.saturating_add(u32::from(occupancy[y * w + x]));
                let idx = (y + 1) * stride + (x + 1);
                let above = prefix[y * stride + (x + 1)];
                prefix[idx] = above.saturating_add(row_sum);
            }
        }

        Self {
            width,
            height,
            prefix,
        }
    }

    /// Number of blocked cells in the inclusive rectangle; `None` when it
    /// is empty or reaches outside the grid.
    pub fn blocked_count_in_rect(
        &self,
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
    ) -> Option<u32> {
        if min_x > max_x || min_y > max_y {
            return None;
        }
        if min_x < 0 || min_y < 0 || max_x >= self.width || max_y >= self.height {
            return None;
        }
        let w = usize::try_from(self.width).ok()?;
        let stride = w + 1;
        let x1 = usize::try_from(min_x).ok()?;
        let y1 = usize::try_from(min_y).ok()?;
        let x2 = usize::try_from(max_x).ok()?;
        let y2 = usize::try_from(max_y).ok()?;
        let a = i64::from(self.prefix[(y2 + 1) * stride + (x2 + 1)]);
        let b = i64::from(self.prefix[y1 * stride + (x2 + 1)]);
        let c = i64::from(self.prefix[(y2 + 1) * stride + x1]);
        let d = i64::from(self.prefix[y1 * stride + x1]);
        let total = a + d - b - c;
        if total < 0 {
            return Some(0);
        }
        Some(total as u32)
    }
}

/// What the checks of a strip and of a box ask of an occupancy: the size of
/// the grid in cells and the number of blocked cells in an inclusive
/// rectangle (`None` when it is empty or reaches outside the grid).
pub(crate) trait RectOccupancyQuery {
    fn grid_width(&self) -> i32;
    fn grid_height(&self) -> i32;
    fn blocked_count_in_rect(&self, min_x: i32, max_x: i32, min_y: i32, max_y: i32) -> Option<u32>;
}

impl RectOccupancyQuery for DenseOccupancyPrefix {
    fn grid_width(&self) -> i32 {
        self.width
    }

    fn grid_height(&self) -> i32 {
        self.height
    }

    fn blocked_count_in_rect(&self, min_x: i32, max_x: i32, min_y: i32, max_y: i32) -> Option<u32> {
        DenseOccupancyPrefix::blocked_count_in_rect(self, min_x, max_x, min_y, max_y)
    }
}

/// A set of cells kept per row as sorted columns, to count the cells in a
/// rectangle. It holds the small overlays (opened and reserved cells) on
/// top of the dense prefix.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SparseCellIndex {
    rows: Vec<Vec<i32>>,
    is_empty: bool,
}

impl SparseCellIndex {
    pub(crate) fn empty(height: i32) -> Self {
        let row_count = usize::try_from(height.max(0)).unwrap_or(0);
        Self {
            rows: vec![Vec::new(); row_count],
            is_empty: true,
        }
    }

    pub(crate) fn from_cells<I>(width: i32, height: i32, cells: I) -> Self
    where
        I: IntoIterator<Item = CellKey>,
    {
        let row_count = usize::try_from(height.max(0)).unwrap_or(0);
        let mut rows = vec![Vec::new(); row_count];
        for key in cells {
            let (x, y) = unpack_xy(key);
            if x < 0 || y < 0 || x >= width || y >= height {
                continue;
            }
            let yu = usize::try_from(y).expect("non-negative y fits usize");
            rows[yu].push(x);
        }
        for row in &mut rows {
            row.sort_unstable();
            row.dedup();
        }
        let is_empty = rows.iter().all(Vec::is_empty);
        Self { rows, is_empty }
    }

    pub(crate) fn insert_cells<I>(&mut self, width: i32, cells: I)
    where
        I: IntoIterator<Item = CellKey>,
    {
        let mut touched_rows = FxHashSet::default();
        let height = i32::try_from(self.rows.len()).unwrap_or(0);
        for key in cells {
            let (x, y) = unpack_xy(key);
            if x < 0 || y < 0 || x >= width || y >= height {
                continue;
            }
            let yu = usize::try_from(y).expect("non-negative y fits usize");
            self.rows[yu].push(x);
            touched_rows.insert(yu);
        }
        for row_index in touched_rows {
            let row = &mut self.rows[row_index];
            row.sort_unstable();
            row.dedup();
        }
        self.is_empty = self.rows.iter().all(Vec::is_empty);
    }

    pub(crate) fn insert_rect(
        &mut self,
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
        width: i32,
    ) {
        if max_x < min_x || max_y < min_y {
            return;
        }
        let height = i32::try_from(self.rows.len()).unwrap_or(0);
        let x0 = min_x.max(0);
        let x1 = max_x.min(width.saturating_sub(1));
        let y0 = min_y.max(0);
        let y1 = max_y.min(height.saturating_sub(1));
        if x1 < x0 || y1 < y0 {
            return;
        }
        for y in y0..=y1 {
            let yu = usize::try_from(y).expect("non-negative y fits usize");
            let row = &mut self.rows[yu];
            row.extend(x0..=x1);
            row.sort_unstable();
            row.dedup();
        }
        self.is_empty = false;
    }

    fn is_empty(&self) -> bool {
        self.is_empty
    }

    pub(crate) fn from_opened_cells(
        base: &DenseOccupancyPrefix,
        opened_cells: &FxHashSet<CellKey>,
    ) -> Self {
        Self::from_cells(
            base.width,
            base.height,
            opened_cells.iter().copied().filter(|&key| {
                let (x, y) = unpack_xy(key);
                base.blocked_count_in_rect(x, x, y, y)
                    .is_some_and(|count| count > 0)
            }),
        )
    }

    pub(crate) fn count_in_rect(&self, min_x: i32, max_x: i32, min_y: i32, max_y: i32) -> u32 {
        if min_x > max_x || min_y > max_y || self.is_empty() {
            return 0;
        }
        let first_y = usize::try_from(min_y.max(0)).unwrap_or(0);
        let last_y = usize::try_from(max_y.max(0)).unwrap_or(0);
        if first_y >= self.rows.len() {
            return 0;
        }
        let last_y = last_y.min(self.rows.len().saturating_sub(1));
        let mut total = 0usize;
        for row in &self.rows[first_y..=last_y] {
            let start = row.partition_point(|x| *x < min_x);
            let end = row.partition_point(|x| *x <= max_x);
            total = total.saturating_add(end.saturating_sub(start));
        }
        total.try_into().unwrap_or(u32::MAX)
    }
}

/// The occupancy a meander is checked against: the dense prefix, less the
/// opened cells, plus the extra blocked cells and their overlay.
#[derive(Clone)]
pub(crate) struct OverlayOccupancyQuery<'a> {
    base: &'a DenseOccupancyPrefix,
    opened_index: Cow<'a, SparseCellIndex>,
    extra_blocked_index: Cow<'a, SparseCellIndex>,
    extra_blocked_overlay_index: Option<&'a SparseCellIndex>,
}

impl<'a> OverlayOccupancyQuery<'a> {
    pub(crate) fn new(
        base: &'a DenseOccupancyPrefix,
        opened_cells: Option<&'a FxHashSet<CellKey>>,
        opened_index: Option<&'a SparseCellIndex>,
        extra_blocked_cells: Option<&'a FxHashSet<CellKey>>,
        extra_blocked_index: Option<&'a SparseCellIndex>,
        extra_blocked_overlay_index: Option<&'a SparseCellIndex>,
    ) -> Self {
        let opened_index = opened_index.map_or_else(
            || {
                Cow::Owned(SparseCellIndex::from_cells(
                    base.width,
                    base.height,
                    opened_cells
                        .into_iter()
                        .flat_map(|cells| cells.iter().copied())
                        .filter(|&key| {
                            let (x, y) = unpack_xy(key);
                            base.blocked_count_in_rect(x, x, y, y)
                                .is_some_and(|count| count > 0)
                        }),
                ))
            },
            Cow::Borrowed,
        );
        let extra_blocked_index = extra_blocked_index.map_or_else(
            || {
                Cow::Owned(SparseCellIndex::from_cells(
                    base.width,
                    base.height,
                    extra_blocked_cells
                        .into_iter()
                        .flat_map(|cells| cells.iter().copied())
                        .filter(|&key| {
                            let (x, y) = unpack_xy(key);
                            let opened = opened_index.count_in_rect(x, x, y, y) > 0;
                            let base_blocked = base
                                .blocked_count_in_rect(x, x, y, y)
                                .is_some_and(|count| count > 0);
                            !base_blocked || opened
                        }),
                ))
            },
            Cow::Borrowed,
        );
        Self {
            base,
            opened_index,
            extra_blocked_index,
            extra_blocked_overlay_index,
        }
    }

    fn opened_count_in_rect(&self, min_x: i32, max_x: i32, min_y: i32, max_y: i32) -> u32 {
        self.opened_index.count_in_rect(min_x, max_x, min_y, max_y)
    }

    fn extra_blocked_count_in_rect(&self, min_x: i32, max_x: i32, min_y: i32, max_y: i32) -> u32 {
        let base_extra = self
            .extra_blocked_index
            .count_in_rect(min_x, max_x, min_y, max_y);
        let overlay_extra = self
            .extra_blocked_overlay_index
            .map_or(0, |index| index.count_in_rect(min_x, max_x, min_y, max_y));
        base_extra.saturating_add(overlay_extra)
    }
}

impl RectOccupancyQuery for OverlayOccupancyQuery<'_> {
    fn grid_width(&self) -> i32 {
        self.base.width
    }

    fn grid_height(&self) -> i32 {
        self.base.height
    }

    fn blocked_count_in_rect(&self, min_x: i32, max_x: i32, min_y: i32, max_y: i32) -> Option<u32> {
        let base = self
            .base
            .blocked_count_in_rect(min_x, max_x, min_y, max_y)?;
        let opened = self.opened_count_in_rect(min_x, max_x, min_y, max_y);
        let extra = self.extra_blocked_count_in_rect(min_x, max_x, min_y, max_y);
        Some(base.saturating_sub(opened).saturating_add(extra))
    }
}
/// The grid cells a box in um touches, grown by `clearance_radius_cells` on
/// every side; it may reach outside the grid. An error for a non-finite or
/// inverted box and for a negative clearance.
pub fn meander_box_to_grid_rect(
    box_um: MeanderBox,
    grid: &GeometryGridSpec,
    clearance_radius_cells: i32,
) -> Result<MeanderGridRect, GeometryError> {
    if !box_um.min_x_um.is_finite()
        || !box_um.max_x_um.is_finite()
        || !box_um.min_y_um.is_finite()
        || !box_um.max_y_um.is_finite()
    {
        return Err(GeometryError::InvalidMeanderBox);
    }
    if box_um.min_x_um > box_um.max_x_um || box_um.min_y_um > box_um.max_y_um {
        return Err(GeometryError::InvalidMeanderBox);
    }
    if clearance_radius_cells < 0 {
        return Err(GeometryError::InvalidMeanderBox);
    }

    let gx0 = floor_snap_to_grid(box_um.min_x_um, grid.origin_x_um, grid.grid_size_um);
    let gy0 = floor_snap_to_grid(box_um.min_y_um, grid.origin_y_um, grid.grid_size_um);
    let gx1 = ((box_um.max_x_um - grid.origin_x_um) / grid.grid_size_um).ceil() as i32 - 1;
    let gy1 = ((box_um.max_y_um - grid.origin_y_um) / grid.grid_size_um).ceil() as i32 - 1;

    let rect = MeanderGridRect {
        min_x: gx0 - clearance_radius_cells,
        max_x: gx1 + clearance_radius_cells,
        min_y: gy0 - clearance_radius_cells,
        max_y: gy1 + clearance_radius_cells,
    };
    if rect.min_x > rect.max_x || rect.min_y > rect.max_y {
        return Err(GeometryError::InvalidMeanderBox);
    }
    Ok(rect)
}

/// The box's grid rectangle, grown by the clearance, when none of its cells
/// is blocked. An error when a cell is blocked or the rectangle reaches
/// outside the grid.
pub fn check_meander_box_free_with_prefix(
    box_um: MeanderBox,
    grid: &GeometryGridSpec,
    prefix: &DenseOccupancyPrefix,
    clearance_radius_cells: i32,
) -> Result<MeanderGridRect, GeometryError> {
    check_meander_box_free_with_occupancy(box_um, grid, prefix, clearance_radius_cells)
}

fn check_meander_box_free_with_occupancy<Q: RectOccupancyQuery>(
    box_um: MeanderBox,
    grid: &GeometryGridSpec,
    occupancy: &Q,
    clearance_radius_cells: i32,
) -> Result<MeanderGridRect, GeometryError> {
    let rect = meander_box_to_grid_rect(box_um, grid, clearance_radius_cells)?;
    let blocked = occupancy
        .blocked_count_in_rect(rect.min_x, rect.max_x, rect.min_y, rect.max_y)
        .ok_or(GeometryError::MeanderBoxOutOfBounds(rect))?;
    if blocked > 0 {
        return Err(GeometryError::MeanderBoxBlocked {
            rect,
            blocked_count: blocked,
        });
    }
    Ok(rect)
}

#[cfg(test)]
fn check_meander_replacement_polygon_free<Q: RectOccupancyQuery>(
    replacement_centerline: &[PhysicalPoint],
    grid: &GeometryGridSpec,
    occupancy: &Q,
) -> Result<(), GeometryError> {
    if replacement_centerline.len() < 2 {
        return Err(GeometryError::DegenerateRoute);
    }
    let centerline: Vec<(f64, f64)> = replacement_centerline
        .iter()
        .map(|p| (p.x_um, p.y_um))
        .collect();
    let footprint_width_um = grid.grid_size_um.min(0.5);
    let polygon = generate_waveguide_polygon(&centerline, footprint_width_um)?;
    let static_grid = StaticGridSpec {
        width: occupancy.grid_width(),
        height: occupancy.grid_height(),
        grid_size_um: grid.grid_size_um,
        origin: (grid.origin_x_um, grid.origin_y_um),
        die_bbox: (
            grid.origin_x_um,
            grid.origin_y_um,
            grid.origin_x_um + f64::from(occupancy.grid_width()) * grid.grid_size_um,
            grid.origin_y_um + f64::from(occupancy.grid_height()) * grid.grid_size_um,
        ),
    };
    let polygon_cells = rasterize_polygon(&polygon, &static_grid);
    for key in polygon_cells {
        let (x, y) = unpack_xy(key);
        if occupancy
            .blocked_count_in_rect(x, x, y, y)
            .is_some_and(|count| count > 0)
        {
            return Err(GeometryError::MeanderBoxBlocked {
                rect: MeanderGridRect {
                    min_x: x,
                    max_x: x,
                    min_y: y,
                    max_y: y,
                },
                blocked_count: 1,
            });
        }
    }
    Ok(())
}

fn replacement_box_clearance_radius_cells(
    _grid: &GeometryGridSpec,
    configured_clearance_radius_cells: i32,
) -> i32 {
    configured_clearance_radius_cells
}

/// All cells of the rectangle as (x, y), row by row; empty for an inverted
/// rectangle.
pub fn cells_in_grid_rect(rect: MeanderGridRect) -> Vec<(i32, i32)> {
    if rect.min_x > rect.max_x || rect.min_y > rect.max_y {
        return Vec::new();
    }
    let mut out = Vec::new();
    for y in rect.min_y..=rect.max_y {
        for x in rect.min_x..=rect.max_x {
            out.push((x, y));
        }
    }
    out
}

/// Number of cells in the rectangle; 0 for an inverted one.
pub fn cell_count_in_grid_rect(rect: MeanderGridRect) -> usize {
    if rect.min_x > rect.max_x || rect.min_y > rect.max_y {
        return 0;
    }
    let width = i64::from(rect.max_x) - i64::from(rect.min_x) + 1;
    let height = i64::from(rect.max_y) - i64::from(rect.min_y) + 1;
    usize::try_from(width.saturating_mul(height)).unwrap_or(usize::MAX)
}
/// How much deeper than the comb the box is that the search checks free
/// and reports as `selected_box`, in um. The tip of a U-turn can be moved
/// away from the run by up to this much and stays inside what was checked
/// and reserved.
pub const GRID_CLOSING_ROOM_UM: f64 = 0.032;

/// Which sides of a straight run the search may put a meander on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AutoMeanderSidePolicy {
    /// Only the left side of the run's direction.
    Left,
    /// Only the right side of the run's direction.
    Right,
    /// Either side; left is tried first.
    Both,
}

/// What the obstacle-aware search has to place on a centerline and the
/// rules for it.
#[derive(Clone, Debug, PartialEq)]
pub struct AutoMeanderConfig {
    /// Length in um the meander has to add; must be > 0.
    pub requested_extra_length_um: f64,
    /// Radius in um every arc of the meander is drawn with; must be > 0.
    pub min_bend_radius_um: f64,
    /// Shortest straight part in um a leg of the comb keeps between its two
    /// arcs; must be >= 0.
    pub min_straight_um: f64,
    /// Upper bound on the number of U-turns; must be > 0.
    pub max_bumps: usize,
    /// Largest amplitude in um; must be > 0.
    pub max_meander_height_um: f64,
    /// Depth in um of the box the comb may fill; must be > 0. The comb's
    /// amplitude is at most the smaller of this and
    /// `max_meander_height_um`.
    pub box_depth_um: f64,
    /// Shortest straight run in um, and shortest free stretch of one, the
    /// search considers; must be > 0.
    pub min_segment_length_um: f64,
    /// Distance in um kept free of meanders at both ends of a run; must be
    /// >= 0.
    pub endpoint_inset_um: f64,
    /// Number of cells the meander's box is grown by on every side for the
    /// occupancy check; must be >= 0.
    pub clearance_radius_cells: i32,
    /// The sides of a run the search may use.
    pub side_policy: AutoMeanderSidePolicy,
    /// The shape of meander to plan.
    pub mode: MeanderPlanningMode,
}

/// A meander the search placed on a route centerline, with what the search
/// counted on the way.
#[derive(Clone, Debug, PartialEq)]
pub struct AutoRouteAnalyticMeanderPlan {
    /// The same value as `selected_run_start_index`.
    pub selected_segment_index: usize,
    /// Index of the centerline point at which the selected run starts.
    pub selected_run_start_index: usize,
    /// Index of the centerline point at which the selected run ends.
    pub selected_run_end_index: usize,
    /// The piece of the run the comb replaces, directed like the run: as
    /// long as the comb is wide and centred in a free stretch.
    pub selected_segment: StraightSegment,
    /// The points in um that replace the run: the run's start, the
    /// meander's centerline, the run's end.
    pub replacement_centerline: Vec<PhysicalPoint>,
    /// The comb's legs in drawing order: for each the indices into
    /// `replacement_centerline` of its two end points
    /// (`AnalyticMeanderPlan::leg_point_indices`, which indexes
    /// `plan.centerline`, moved to this list).
    pub replacement_leg_point_indices: Vec<(usize, usize)>,
    /// Length in um of the selected run.
    pub selected_run_length_um: f64,
    /// The meander's amplitude in um: how far the comb reaches from the
    /// run. `selected_box` is deeper by `GRID_CLOSING_ROOM_UM`.
    pub selected_box_depth_um: f64,
    /// Length in um of `selected_segment`.
    pub selected_interval_length_um: f64,
    /// Number of straight runs of the centerline that are long enough to be
    /// considered.
    pub candidate_runs: usize,
    /// Number of free stretches found, summed over the combs, runs and
    /// sides tried.
    pub candidate_intervals: usize,
    /// Attempts rejected because the strip beside the run had no free
    /// stretch that was long enough, or the candidate's box was occupied.
    pub rejected_box_blocked: usize,
    /// Attempts rejected because the footprint, the strip, the box or the
    /// analytic plan could not be built.
    pub rejected_planning_failed: usize,
    /// Plans rejected because their length missed the request by more than
    /// 1e-6 um.
    pub rejected_exact_length_mismatch: usize,
    /// Free stretches rejected as shorter than the meander is wide.
    pub rejected_too_short: usize,
    /// The box in um that was checked free for the meander: along the run
    /// as long as the comb is wide, from the run to `GRID_CLOSING_ROOM_UM`
    /// beyond the comb's far side.
    pub selected_box: MeanderBox,
    /// The grid cells of that box, grown by the clearance.
    pub selected_grid_rect: MeanderGridRect,
    /// The analytic plan of the meander on `selected_segment`.
    pub plan: AnalyticMeanderPlan,
    /// Timings and counters of this search.
    pub profile: AutoMeanderPlanningProfile,
}

/// The first candidate a search rejected, kept for the error message of a
/// search that finds nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct AutoMeanderRejectionDetail {
    /// `"projected_strip_blocked_or_too_short"`, `"candidate_box_blocked"`,
    /// `"analytic_planning_failed"` or `"replacement_box_blocked"`.
    pub reason: &'static str,
    /// The side of the run that was tried.
    pub side: MeanderSide,
    /// Depth in um of the strip that was tried: the footprint's amplitude
    /// and `GRID_CLOSING_ROOM_UM`.
    pub depth_um: f64,
    /// Index of the centerline point at which the run starts.
    pub run_start_index: usize,
    /// Index of the centerline point at which the run ends.
    pub run_end_index: usize,
    /// The run's first point, (x, y) in um.
    pub run_start: (f64, f64),
    /// The run's last point, (x, y) in um.
    pub run_end: (f64, f64),
    /// Length in um of the run.
    pub run_length_um: f64,
    /// Length in um of the run that is left when the endpoint inset is
    /// taken off both ends.
    pub allowed_interval_length_um: f64,
    /// Length in um a free stretch had to have: the larger of the comb's
    /// width and the minimum segment length.
    pub required_interval_length_um: f64,
    /// The grid cells of the strip beside the allowed part of the run;
    /// `None` when that part is too short or the rectangle could not be
    /// built.
    pub strip_grid_rect: Option<MeanderGridRect>,
    /// Number of blocked cells in that strip; `None` without a rectangle
    /// and when the rectangle reaches outside the grid.
    pub strip_blocked_count: Option<u32>,
    /// The error text when the strip's grid rectangle could not be built,
    /// else `None`.
    pub strip_grid_error: Option<String>,
    /// The analytic planner's error in debug form; set for
    /// `"analytic_planning_failed"` only.
    pub planning_error: Option<String>,
}

/// Timings and counters of one search. Times are in seconds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AutoMeanderPlanningProfile {
    /// Time of the whole search.
    pub total_s: f64,
    /// Time extracting the straight runs from the centerline.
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
}

/// A straight, axis-aligned stretch of a centerline: consecutive segments
/// on one line in one direction, taken as long as they continue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CenterlineStraightRun {
    /// Index of the centerline point at which the run starts.
    pub start_index: usize,
    /// Index of the centerline point at which the run ends.
    pub end_index: usize,
    /// The run's first point, (x, y) in um.
    pub start: (f64, f64),
    /// The run's last point, (x, y) in um.
    pub end: (f64, f64),
    /// Length in um of the run.
    pub length_um: f64,
}

/// The box in um between a horizontal or vertical segment and its copy
/// shifted by `box_depth_um` to the given side. An error for a depth that
/// is not finite and positive and for a segment that is not axis-aligned.
pub fn build_meander_box_for_segment(
    segment: StraightSegment,
    side: MeanderSide,
    box_depth_um: f64,
) -> Result<MeanderBox, GeometryError> {
    if !box_depth_um.is_finite() || box_depth_um <= 0.0 {
        return Err(GeometryError::InvalidMeanderBox);
    }
    let dx = segment.end.x_um - segment.start.x_um;
    let dy = segment.end.y_um - segment.start.y_um;
    let (tx, ty) = if dx.abs() <= EPS && dy.abs() > EPS {
        (0.0, dy.signum())
    } else if dy.abs() <= EPS && dx.abs() > EPS {
        (dx.signum(), 0.0)
    } else {
        return Err(GeometryError::NoMeanderCandidateSegment);
    };
    let (mut nx, mut ny) = (-ty, tx);
    if side == MeanderSide::Right {
        nx = -nx;
        ny = -ny;
    }
    let s0 = segment.start;
    let s1 = segment.end;
    let q0 = PhysicalPoint {
        x_um: s0.x_um + nx * box_depth_um,
        y_um: s0.y_um + ny * box_depth_um,
    };
    let q1 = PhysicalPoint {
        x_um: s1.x_um + nx * box_depth_um,
        y_um: s1.y_um + ny * box_depth_um,
    };
    Ok(MeanderBox {
        min_x_um: s0.x_um.min(s1.x_um).min(q0.x_um).min(q1.x_um),
        max_x_um: s0.x_um.max(s1.x_um).max(q0.x_um).max(q1.x_um),
        min_y_um: s0.y_um.min(s1.y_um).min(q0.y_um).min(q1.y_um),
        max_y_um: s0.y_um.max(s1.y_um).max(q0.y_um).max(q1.y_um),
    })
}

pub(crate) fn point_on_run_at_distance(
    run: CenterlineStraightRun,
    distance_um: f64,
) -> PhysicalPoint {
    let t = if run.length_um <= EPS {
        0.0
    } else {
        (distance_um / run.length_um).clamp(0.0, 1.0)
    };
    PhysicalPoint {
        x_um: run.start.0 + (run.end.0 - run.start.0) * t,
        y_um: run.start.1 + (run.end.1 - run.start.1) * t,
    }
}

fn segment_from_axis_interval(
    run: CenterlineStraightRun,
    min_coord_um: f64,
    max_coord_um: f64,
) -> Result<StraightSegment, GeometryError> {
    if max_coord_um - min_coord_um <= EPS {
        return Err(GeometryError::NoMeanderCandidateSegment);
    }
    let horizontal = (run.start.1 - run.end.1).abs() <= EPS;
    let vertical = (run.start.0 - run.end.0).abs() <= EPS;
    if horizontal {
        let y = run.start.1;
        if run.end.0 >= run.start.0 {
            Ok(StraightSegment {
                start: PhysicalPoint {
                    x_um: min_coord_um,
                    y_um: y,
                },
                end: PhysicalPoint {
                    x_um: max_coord_um,
                    y_um: y,
                },
            })
        } else {
            Ok(StraightSegment {
                start: PhysicalPoint {
                    x_um: max_coord_um,
                    y_um: y,
                },
                end: PhysicalPoint {
                    x_um: min_coord_um,
                    y_um: y,
                },
            })
        }
    } else if vertical {
        let x = run.start.0;
        if run.end.1 >= run.start.1 {
            Ok(StraightSegment {
                start: PhysicalPoint {
                    x_um: x,
                    y_um: min_coord_um,
                },
                end: PhysicalPoint {
                    x_um: x,
                    y_um: max_coord_um,
                },
            })
        } else {
            Ok(StraightSegment {
                start: PhysicalPoint {
                    x_um: x,
                    y_um: max_coord_um,
                },
                end: PhysicalPoint {
                    x_um: x,
                    y_um: min_coord_um,
                },
            })
        }
    } else {
        Err(GeometryError::NoMeanderCandidateSegment)
    }
}

pub(crate) fn segment_length_um(segment: StraightSegment) -> f64 {
    distance(
        (segment.start.x_um, segment.start.y_um),
        (segment.end.x_um, segment.end.y_um),
    )
}

fn centered_subsegment(
    segment: StraightSegment,
    required_length_um: f64,
) -> Result<StraightSegment, GeometryError> {
    if !required_length_um.is_finite() || required_length_um <= 0.0 {
        return Err(GeometryError::InvalidMeanderBox);
    }
    let length = segment_length_um(segment);
    if length + EPS < required_length_um {
        return Err(GeometryError::NoMeanderCandidateSegment);
    }
    if (length - required_length_um).abs() <= EPS {
        return Ok(segment);
    }
    let inset = 0.5 * (length - required_length_um);
    let dx = segment.end.x_um - segment.start.x_um;
    let dy = segment.end.y_um - segment.start.y_um;
    if dy.abs() <= EPS && dx.abs() > EPS {
        let sign = dx.signum();
        Ok(StraightSegment {
            start: PhysicalPoint {
                x_um: segment.start.x_um + sign * inset,
                y_um: segment.start.y_um,
            },
            end: PhysicalPoint {
                x_um: segment.start.x_um + sign * (inset + required_length_um),
                y_um: segment.start.y_um,
            },
        })
    } else if dx.abs() <= EPS && dy.abs() > EPS {
        let sign = dy.signum();
        Ok(StraightSegment {
            start: PhysicalPoint {
                x_um: segment.start.x_um,
                y_um: segment.start.y_um + sign * inset,
            },
            end: PhysicalPoint {
                x_um: segment.start.x_um,
                y_um: segment.start.y_um + sign * (inset + required_length_um),
            },
        })
    } else {
        Err(GeometryError::NoMeanderCandidateSegment)
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
fn meander_projection_rejection_detail(
    run: CenterlineStraightRun,
    side: MeanderSide,
    box_depth_um: f64,
    endpoint_inset_um: f64,
    min_segment_length_um: f64,
    grid: &GeometryGridSpec,
    occupancy: &impl RectOccupancyQuery,
    clearance_radius_cells: i32,
    reason: &'static str,
    planning_error: Option<String>,
) -> AutoMeanderRejectionDetail {
    let mut strip_grid_rect = None;
    let mut strip_blocked_count = None;
    let mut strip_grid_error = None;
    let allowed_start_dist = if endpoint_inset_um >= 0.0 && endpoint_inset_um.is_finite() {
        endpoint_inset_um.min(run.length_um)
    } else {
        0.0
    };
    let allowed_end_dist = if endpoint_inset_um >= 0.0 && endpoint_inset_um.is_finite() {
        (run.length_um - endpoint_inset_um).max(0.0)
    } else {
        0.0
    };
    let allowed_interval_length_um = (allowed_end_dist - allowed_start_dist).max(0.0);
    if endpoint_inset_um >= 0.0
        && endpoint_inset_um.is_finite()
        && allowed_interval_length_um + EPS >= min_segment_length_um
    {
        let start_point = point_on_run_at_distance(run, allowed_start_dist);
        let end_point = point_on_run_at_distance(run, allowed_end_dist);
        let horizontal = (run.start.1 - run.end.1).abs() <= EPS;
        let vertical = (run.start.0 - run.end.0).abs() <= EPS;
        let allowed_min_coord = if horizontal {
            start_point.x_um.min(end_point.x_um)
        } else {
            start_point.y_um.min(end_point.y_um)
        };
        let allowed_max_coord = if horizontal {
            start_point.x_um.max(end_point.x_um)
        } else {
            start_point.y_um.max(end_point.y_um)
        };
        if (horizontal || vertical)
            && allowed_max_coord - allowed_min_coord + EPS >= min_segment_length_um
        {
            if let Ok(allowed_segment) =
                segment_from_axis_interval(run, allowed_min_coord, allowed_max_coord)
            {
                if let Ok(strip_box) =
                    build_meander_box_for_segment(allowed_segment, side, box_depth_um)
                {
                    match meander_box_to_grid_rect(strip_box, grid, clearance_radius_cells) {
                        Ok(rect) => {
                            strip_blocked_count = occupancy.blocked_count_in_rect(
                                rect.min_x, rect.max_x, rect.min_y, rect.max_y,
                            );
                            strip_grid_rect = Some(rect);
                        }
                        Err(err) => {
                            strip_grid_error = Some(err.to_string());
                        }
                    }
                }
            }
        }
    }
    AutoMeanderRejectionDetail {
        reason,
        side,
        depth_um: box_depth_um,
        run_start_index: run.start_index,
        run_end_index: run.end_index,
        run_start: run.start,
        run_end: run.end,
        run_length_um: run.length_um,
        allowed_interval_length_um,
        required_interval_length_um: min_segment_length_um,
        strip_grid_rect,
        strip_blocked_count,
        strip_grid_error,
        planning_error,
    }
}

/// The strip check and the free-segment search: the stretches of `run`,
/// without `endpoint_inset_um` at both ends, beside which the strip of
/// `box_depth_um` on `side` (grown by the clearance) holds no blocked
/// cell, each at least `min_segment_length_um` long.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub(crate) fn projected_free_interval_segments(
    run: CenterlineStraightRun,
    side: MeanderSide,
    box_depth_um: f64,
    endpoint_inset_um: f64,
    min_segment_length_um: f64,
    grid: &GeometryGridSpec,
    occupancy: &impl RectOccupancyQuery,
    clearance_radius_cells: i32,
) -> Result<Vec<StraightSegment>, GeometryError> {
    if endpoint_inset_um < 0.0 || !endpoint_inset_um.is_finite() {
        return Err(GeometryError::InvalidMeanderBox);
    }
    let allowed_start_dist = endpoint_inset_um.min(run.length_um);
    let allowed_end_dist = (run.length_um - endpoint_inset_um).max(0.0);
    if allowed_end_dist - allowed_start_dist + EPS < min_segment_length_um {
        return Ok(Vec::new());
    }

    let start_point = point_on_run_at_distance(run, allowed_start_dist);
    let end_point = point_on_run_at_distance(run, allowed_end_dist);
    let horizontal = (run.start.1 - run.end.1).abs() <= EPS;
    let vertical = (run.start.0 - run.end.0).abs() <= EPS;
    if !(horizontal || vertical) {
        return Err(GeometryError::NoMeanderCandidateSegment);
    }

    let allowed_min_coord = if horizontal {
        start_point.x_um.min(end_point.x_um)
    } else {
        start_point.y_um.min(end_point.y_um)
    };
    let allowed_max_coord = if horizontal {
        start_point.x_um.max(end_point.x_um)
    } else {
        start_point.y_um.max(end_point.y_um)
    };
    if allowed_max_coord - allowed_min_coord + EPS < min_segment_length_um {
        return Ok(Vec::new());
    }

    let allowed_segment = segment_from_axis_interval(run, allowed_min_coord, allowed_max_coord)?;
    let strip_box = build_meander_box_for_segment(allowed_segment, side, box_depth_um)?;
    let strip_rect = meander_box_to_grid_rect(strip_box, grid, clearance_radius_cells)?;
    let axis_origin = if horizontal {
        grid.origin_x_um
    } else {
        grid.origin_y_um
    };
    let first_idx = floor_snap_to_grid(allowed_min_coord, axis_origin, grid.grid_size_um);
    let last_idx = ((allowed_max_coord - axis_origin) / grid.grid_size_um).ceil() as i32 - 1;
    if first_idx > last_idx {
        return Ok(Vec::new());
    }

    let range_free = |start_idx: i32, end_idx: i32| -> bool {
        if start_idx > end_idx {
            return false;
        }
        let query = if horizontal {
            (
                start_idx - clearance_radius_cells,
                end_idx + clearance_radius_cells,
                strip_rect.min_y,
                strip_rect.max_y,
            )
        } else {
            (
                strip_rect.min_x,
                strip_rect.max_x,
                start_idx - clearance_radius_cells,
                end_idx + clearance_radius_cells,
            )
        };
        occupancy
            .blocked_count_in_rect(query.0, query.1, query.2, query.3)
            .map(|blocked| blocked == 0)
            .unwrap_or(false)
    };

    let mut intervals: Vec<(i32, i32)> = Vec::new();
    let mut idx = first_idx;
    while idx <= last_idx {
        if !range_free(idx, idx) {
            idx += 1;
            continue;
        }
        if range_free(idx, last_idx) {
            intervals.push((idx, last_idx));
            break;
        }

        let mut lo = idx;
        let mut hi = last_idx;
        while lo < hi {
            let mid = lo + (hi - lo) / 2;
            if range_free(idx, mid) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        let first_blocked = lo;
        if first_blocked > idx {
            intervals.push((idx, first_blocked - 1));
        }
        idx = first_blocked + 1;
    }

    let mut segments = Vec::new();
    for (start_idx, end_idx) in intervals {
        let interval_min_coord =
            allowed_min_coord.max(axis_origin + (start_idx as f64) * grid.grid_size_um);
        let interval_max_coord =
            allowed_max_coord.min(axis_origin + ((end_idx + 1) as f64) * grid.grid_size_um);
        if interval_max_coord - interval_min_coord + EPS < min_segment_length_um {
            continue;
        }
        segments.push(segment_from_axis_interval(
            run,
            interval_min_coord,
            interval_max_coord,
        )?);
    }
    Ok(segments)
}

/// The points that replace a run (its start, the meander's centerline, its
/// end; a point on the one before it is left out) and the meander's legs
/// as indices into them: each index of `leg_point_indices` names a point of
/// `meander_centerline` and is moved to the replacement point that point
/// became or was left out for.
fn build_run_replacement_centerline(
    run: CenterlineStraightRun,
    meander_centerline: &[PhysicalPoint],
    leg_point_indices: &[(usize, usize)],
) -> (Vec<PhysicalPoint>, Vec<(usize, usize)>) {
    let mut replacement = Vec::with_capacity(meander_centerline.len() + 2);
    let mut replacement_index = Vec::with_capacity(meander_centerline.len());
    push_physical_if_different(&mut replacement, (run.start.0, run.start.1));
    for point in meander_centerline {
        push_physical_if_different(&mut replacement, (point.x_um, point.y_um));
        replacement_index.push(replacement.len() - 1);
    }
    push_physical_if_different(&mut replacement, (run.end.0, run.end.1));
    let legs = leg_point_indices
        .iter()
        .map(|&(first, second)| (replacement_index[first], replacement_index[second]))
        .collect();
    let replacement = replacement
        .into_iter()
        .map(|(x_um, y_um)| PhysicalPoint { x_um, y_um })
        .collect();
    (replacement, legs)
}
/// Place one meander on a centerline (points in um): the comb that adds
/// exactly the requested length with the fewest U-turns for which a place
/// is found. Every number of U-turns the request allows has one amplitude
/// (`fill_box_multi_bump_footprints`, within the smaller of
/// `max_meander_height_um` and `box_depth_um`); the combs are tried from
/// the fewest U-turns, which is the deepest, to the most, each on the
/// straight runs longest first and on the sides the policy allows, left
/// first, and the first free stretch in which the comb plans is taken. So
/// of two places for the same number of U-turns the one on the longer run
/// wins, then the left side. A cell is blocked when `base_prefix` blocks
/// it and it is not opened, or when the extra blocked cells or the overlay
/// index hold it; where an index is given it is used in place of its cell
/// set.
#[expect(
    clippy::too_many_arguments,
    reason = "predates the coding standard; the arguments are not yet grouped into a struct"
)]
pub fn plan_auto_analytic_meander_for_centerline_with_prefix(
    centerline: &[(f64, f64)],
    grid: &GeometryGridSpec,
    base_prefix: &DenseOccupancyPrefix,
    opened_cells: Option<&FxHashSet<CellKey>>,
    opened_index: Option<&SparseCellIndex>,
    extra_blocked_cells: Option<&FxHashSet<CellKey>>,
    extra_blocked_index: Option<&SparseCellIndex>,
    extra_blocked_overlay_index: Option<&SparseCellIndex>,
    config: &AutoMeanderConfig,
) -> Result<AutoRouteAnalyticMeanderPlan, GeometryError> {
    plan_auto_analytic_meander_for_centerline_contested_last(
        centerline,
        grid,
        base_prefix,
        opened_cells,
        opened_index,
        extra_blocked_cells,
        extra_blocked_index,
        extra_blocked_overlay_index,
        config,
        &[],
    )
}

/// A place the search tries: a straight run, named by the index of the
/// centerline point at which it starts, and a side of it.
pub type MeanderPlace = (usize, MeanderSide);

/// `plan_auto_analytic_meander_for_centerline_with_prefix` with the places
/// `contested` tried last: for each number of U-turns the search first
/// tries every other place in its order, then these in its order. A
/// contested place is still taken before any place with more U-turns.
#[expect(
    clippy::too_many_arguments,
    reason = "the arguments of the search it extends, and the contested places"
)]
pub fn plan_auto_analytic_meander_for_centerline_contested_last(
    centerline: &[(f64, f64)],
    grid: &GeometryGridSpec,
    base_prefix: &DenseOccupancyPrefix,
    opened_cells: Option<&FxHashSet<CellKey>>,
    opened_index: Option<&SparseCellIndex>,
    extra_blocked_cells: Option<&FxHashSet<CellKey>>,
    extra_blocked_index: Option<&SparseCellIndex>,
    extra_blocked_overlay_index: Option<&SparseCellIndex>,
    config: &AutoMeanderConfig,
    contested: &[MeanderPlace],
) -> Result<AutoRouteAnalyticMeanderPlan, GeometryError> {
    let total_start = Instant::now();
    validate_search_inputs(centerline, config)?;
    let mut search = CombSearch::new(
        config,
        grid,
        OverlayOccupancyQuery::new(
            base_prefix,
            opened_cells,
            opened_index,
            extra_blocked_cells,
            extra_blocked_index,
            extra_blocked_overlay_index,
        ),
    );
    search.contested = contested;

    let run_extraction_start = Instant::now();
    let runs = extract_axis_aligned_straight_runs(centerline, config.min_segment_length_um);
    search.profile.run_extraction_s += run_extraction_start.elapsed().as_secs_f64();
    if runs.is_empty() {
        return Err(GeometryError::NoMeanderCandidateSegment);
    }
    let mut run_order: Vec<CenterlineStraightRun> = runs.clone();
    run_order.sort_by(|a, b| {
        let len_cmp = b.length_um.total_cmp(&a.length_um);
        if len_cmp.is_eq() {
            a.start_index.cmp(&b.start_index)
        } else {
            len_cmp
        }
    });

    let selected = search.fewest_u_turns(&run_order, usize::MAX);
    let CombSearch {
        mut profile,
        rejected_box_blocked,
        rejected_planning_failed,
        rejected_exact_length_mismatch,
        rejected_too_short,
        candidate_intervals,
        first_rejection,
        ..
    } = search;
    let Some(SelectedMeander {
        run,
        segment,
        box_um: selected_box,
        grid_rect: selected_grid_rect,
        plan,
        amplitude_um: selected_box_depth_um,
    }) = selected
    else {
        return Err(GeometryError::NoAutoMeanderCandidate {
            candidate_runs: runs.len(),
            candidate_intervals,
            rejected_box_blocked,
            rejected_planning_failed,
            rejected_exact_length_mismatch,
            rejected_too_short,
            first_rejection: first_rejection.map(Box::new),
        });
    };
    let (replacement_centerline, replacement_leg_point_indices) =
        build_run_replacement_centerline(run, &plan.centerline, &plan.leg_point_indices);
    profile.total_s = total_start.elapsed().as_secs_f64();
    Ok(AutoRouteAnalyticMeanderPlan {
        selected_segment_index: run.start_index,
        selected_run_start_index: run.start_index,
        selected_run_end_index: run.end_index,
        selected_segment: segment,
        replacement_centerline,
        replacement_leg_point_indices,
        selected_run_length_um: run.length_um,
        selected_box_depth_um,
        selected_interval_length_um: distance(
            (segment.start.x_um, segment.start.y_um),
            (segment.end.x_um, segment.end.y_um),
        ),
        candidate_runs: runs.len(),
        candidate_intervals,
        rejected_box_blocked,
        rejected_planning_failed,
        rejected_exact_length_mismatch,
        rejected_too_short,
        selected_box,
        selected_grid_rect,
        plan,
        profile,
    })
}

/// The meander the search takes for `config.requested_extra_length_um`
/// beside the one `run` when it may try one number of U-turns only: the
/// fewest whose amplitude is within the smaller of
/// `config.max_meander_height_um` and `config.box_depth_um`, on the sides
/// of `config.side_policy`. `None` when that comb is not taken, and also
/// when that number misses the length at the limit and so has no comb:
/// the step does not go on to more U-turns in either case. This is
/// the step of `CombSearch` that accepts a comb for the planner (strip
/// check, box check, analytic plan), asked for one run and one comb; the
/// room report asks it for every comb it reports and reports what it
/// selected.
pub(crate) fn search_accepts_on_run(
    config: &AutoMeanderConfig,
    grid: &GeometryGridSpec,
    occupancy: OverlayOccupancyQuery<'_>,
    run: CenterlineStraightRun,
) -> Option<SelectedMeander> {
    CombSearch::new(config, grid, occupancy).fewest_u_turns(&[run], 1)
}

/// The checks of the search's inputs.
fn validate_search_inputs(
    centerline: &[(f64, f64)],
    config: &AutoMeanderConfig,
) -> Result<(), GeometryError> {
    if !config.requested_extra_length_um.is_finite()
        || config.requested_extra_length_um <= 0.0
        || !config.min_bend_radius_um.is_finite()
        || config.min_bend_radius_um <= 0.0
        || !config.min_straight_um.is_finite()
        || config.min_straight_um < 0.0
        || config.max_bumps == 0
        || !config.max_meander_height_um.is_finite()
        || config.max_meander_height_um <= 0.0
        || !config.box_depth_um.is_finite()
        || config.box_depth_um <= 0.0
        || !config.min_segment_length_um.is_finite()
        || config.min_segment_length_um <= 0.0
        || !config.endpoint_inset_um.is_finite()
        || config.endpoint_inset_um < 0.0
        || config.clearance_radius_cells < 0
    {
        return Err(GeometryError::InvalidMeanderBox);
    }
    let _ = centerline_length_um(centerline)?;
    Ok(())
}

/// The meander the search takes: the first one that plans.
pub(crate) struct SelectedMeander {
    run: CenterlineStraightRun,
    segment: StraightSegment,
    box_um: MeanderBox,
    grid_rect: MeanderGridRect,
    /// The analytic plan: its centerline, its length and its turn counts.
    pub(crate) plan: AnalyticMeanderPlan,
    /// The amplitude in um of the footprint the plan was made for.
    pub(crate) amplitude_um: f64,
}

/// Where the search tries a meander: beside a run, on one side, at the
/// depth the footprint needs and `GRID_CLOSING_ROOM_UM`, over at least the
/// given length of run.
#[derive(Clone, Copy)]
struct MeanderStrip {
    run: CenterlineStraightRun,
    side: MeanderSide,
    depth_um: f64,
    required_interval_length_um: f64,
}

/// One search over combs, runs and sides: what it reads and what it
/// counts on the way.
struct CombSearch<'a> {
    config: &'a AutoMeanderConfig,
    grid: &'a GeometryGridSpec,
    occupancy: OverlayOccupancyQuery<'a>,
    profile: AutoMeanderPlanningProfile,
    rejected_box_blocked: usize,
    rejected_planning_failed: usize,
    rejected_exact_length_mismatch: usize,
    rejected_too_short: usize,
    candidate_intervals: usize,
    first_rejection: Option<AutoMeanderRejectionDetail>,
    /// The places tried after all others of the same number of U-turns.
    contested: &'a [MeanderPlace],
}

impl<'a> CombSearch<'a> {
    /// A search that has counted nothing yet.
    fn new(
        config: &'a AutoMeanderConfig,
        grid: &'a GeometryGridSpec,
        occupancy: OverlayOccupancyQuery<'a>,
    ) -> Self {
        Self {
            config,
            grid,
            occupancy,
            profile: AutoMeanderPlanningProfile::default(),
            rejected_box_blocked: 0,
            rejected_planning_failed: 0,
            rejected_exact_length_mismatch: 0,
            rejected_too_short: 0,
            candidate_intervals: 0,
            first_rejection: None,
            contested: &[],
        }
    }

    /// Keep the detail of the first candidate the search rejects.
    fn note_rejection(
        &mut self,
        strip: MeanderStrip,
        reason: &'static str,
        planning_error: Option<String>,
    ) {
        if self.first_rejection.is_some() {
            return;
        }
        self.first_rejection = Some(meander_projection_rejection_detail(
            strip.run,
            strip.side,
            strip.depth_um,
            self.config.endpoint_inset_um,
            strip.required_interval_length_um,
            self.grid,
            &self.occupancy,
            self.config.clearance_radius_cells,
            reason,
            planning_error,
        ));
    }

    /// The first meander that plans, trying at most `most_combs` numbers
    /// of U-turns for the requested length from the fewest on, each on the
    /// runs in the given order and on each side of a run, the places of
    /// `contested` after the others. The numbers are
    /// the entries of `fill_box_multi_bump_footprints`: those whose
    /// amplitude is within the limits. An entry that misses the length at
    /// a limit (`RequestedExtraLengthDoesNotFit`) is one of the numbers
    /// tried: it has no comb, counts as one failed planning, and the
    /// search goes on to the next. Any other error of an entry ends the
    /// search without a meander, as one failed planning. A request no
    /// number of U-turns meets within the limits, or one the footprints
    /// refuse as a whole, counts as one failed planning too.
    fn fewest_u_turns(
        &mut self,
        run_order: &[CenterlineStraightRun],
        most_combs: usize,
    ) -> Option<SelectedMeander> {
        let config = self.config;
        let footprint_start = Instant::now();
        let footprints = fill_box_multi_bump_footprints(
            config.requested_extra_length_um,
            config.min_bend_radius_um,
            config.min_straight_um,
            config.max_bumps,
            config.max_meander_height_um.min(config.box_depth_um),
        )
        .map(|entries| entries.take(most_combs).collect::<Vec<_>>())
        .unwrap_or_default();
        self.profile.footprint_s += footprint_start.elapsed().as_secs_f64();
        if footprints.is_empty() {
            self.rejected_planning_failed += 1;
            return None;
        }
        let side_order: &[MeanderSide] = match config.side_policy {
            AutoMeanderSidePolicy::Left => &[MeanderSide::Left],
            AutoMeanderSidePolicy::Right => &[MeanderSide::Right],
            AutoMeanderSidePolicy::Both => &[MeanderSide::Left, MeanderSide::Right],
        };
        for entry in &footprints {
            self.profile.comb_count += 1;
            let footprint = match entry {
                Ok(footprint) => footprint,
                Err(MeanderPlanningError::RequestedExtraLengthDoesNotFit) => {
                    self.rejected_planning_failed += 1;
                    continue;
                }
                Err(_) => {
                    self.rejected_planning_failed += 1;
                    return None;
                }
            };
            let contested = self.contested;
            let is_contested = |run: CenterlineStraightRun, side: MeanderSide| {
                contested.contains(&(run.start_index, side))
            };
            for contested_turn in [false, true] {
                if contested_turn && contested.is_empty() {
                    break;
                }
                for &run in run_order {
                    for &side in side_order {
                        if is_contested(run, side) != contested_turn {
                            continue;
                        }
                        let selected = self.beside(run, side, footprint);
                        if selected.is_some() {
                            return selected;
                        }
                    }
                }
            }
        }
        None
    }

    /// The comb of `footprint` beside one run on one side, when a free
    /// stretch takes it.
    fn beside(
        &mut self,
        run: CenterlineStraightRun,
        side: MeanderSide,
        footprint: &AnalyticMeanderFootprint,
    ) -> Option<SelectedMeander> {
        let strip = MeanderStrip {
            run,
            side,
            depth_um: footprint.amplitude_um + GRID_CLOSING_ROOM_UM,
            required_interval_length_um: footprint
                .insertion_width_um
                .max(self.config.min_segment_length_um),
        };
        self.free_segments(strip)
            .into_iter()
            .find_map(|free_segment| self.in_free_segment(strip, free_segment, footprint))
    }

    /// The free stretches of run beside which the strip's box may lie;
    /// none when the projection fails or the strip is blocked.
    fn free_segments(&mut self, strip: MeanderStrip) -> Vec<StraightSegment> {
        self.profile.run_side_checks += 1;
        let free_interval_start = Instant::now();
        let free_segments = projected_free_interval_segments(
            strip.run,
            strip.side,
            strip.depth_um,
            self.config.endpoint_inset_um,
            strip.required_interval_length_um,
            self.grid,
            &self.occupancy,
            self.config.clearance_radius_cells,
        );
        self.profile.free_interval_s += free_interval_start.elapsed().as_secs_f64();
        let Ok(free_segments) = free_segments else {
            self.rejected_planning_failed += 1;
            return Vec::new();
        };
        if free_segments.is_empty() {
            self.note_rejection(strip, "projected_strip_blocked_or_too_short", None);
            self.rejected_box_blocked += 1;
        }
        self.candidate_intervals += free_segments.len();
        free_segments
    }

    /// The meander centred in a free stretch, when its box (the strip's
    /// depth: the comb and the closing room) is free, the analytic plan
    /// has the requested length and the replacement fits.
    fn in_free_segment(
        &mut self,
        strip: MeanderStrip,
        free_segment: StraightSegment,
        footprint: &AnalyticMeanderFootprint,
    ) -> Option<SelectedMeander> {
        let config = self.config;
        let free_length = segment_length_um(free_segment);
        if free_length + EPS < footprint.insertion_width_um {
            self.rejected_too_short += 1;
            return None;
        }
        let Ok(segment) = centered_subsegment(free_segment, footprint.insertion_width_um) else {
            self.rejected_too_short += 1;
            return None;
        };
        let Ok(box_um) = build_meander_box_for_segment(segment, strip.side, strip.depth_um) else {
            self.rejected_planning_failed += 1;
            return None;
        };
        self.profile.box_checks += 1;
        let box_check_start = Instant::now();
        let rect = check_meander_box_free_with_occupancy(
            box_um,
            self.grid,
            &self.occupancy,
            config.clearance_radius_cells,
        );
        self.profile.box_check_s += box_check_start.elapsed().as_secs_f64();
        let Ok(grid_rect) = rect else {
            self.note_rejection(strip, "candidate_box_blocked", None);
            self.rejected_box_blocked += 1;
            return None;
        };
        let plan_cfg = AnalyticMeanderConfig {
            requested_extra_length_um: config.requested_extra_length_um,
            min_bend_radius_um: config.min_bend_radius_um,
            min_straight_um: config.min_straight_um,
            max_bumps: config.max_bumps,
            max_meander_height_um: footprint.amplitude_um,
            side: strip.side,
            mode: config.mode,
        };
        self.profile.analytic_plan_calls += 1;
        let analytic_plan_start = Instant::now();
        let plan = plan_analytic_meander(segment, box_um, &plan_cfg);
        self.profile.analytic_plan_s += analytic_plan_start.elapsed().as_secs_f64();
        let plan = match plan {
            Ok(plan) => plan,
            Err(err) => {
                self.note_rejection(strip, "analytic_planning_failed", Some(format!("{err:?}")));
                self.rejected_planning_failed += 1;
                return None;
            }
        };
        if (plan.inserted_extra_length_um - config.requested_extra_length_um).abs() > 1.0e-6 {
            self.rejected_exact_length_mismatch += 1;
            return None;
        }
        let replacement_check_start = Instant::now();
        let replacement_clearance_radius_cells =
            replacement_box_clearance_radius_cells(self.grid, config.clearance_radius_cells);
        let replacement_free = check_meander_box_free_with_occupancy(
            box_um,
            self.grid,
            &self.occupancy,
            replacement_clearance_radius_cells,
        )
        .is_ok();
        self.profile.replacement_check_s += replacement_check_start.elapsed().as_secs_f64();
        if !replacement_free {
            self.note_rejection(strip, "replacement_box_blocked", None);
            self.rejected_box_blocked += 1;
            return None;
        }
        Some(SelectedMeander {
            run: strip.run,
            segment,
            box_um,
            grid_rect,
            plan,
            amplitude_um: footprint.amplitude_um,
        })
    }
}

pub(crate) fn extract_axis_aligned_straight_runs(
    centerline: &[(f64, f64)],
    min_length_um: f64,
) -> Vec<CenterlineStraightRun> {
    if centerline.len() < 2 {
        return Vec::new();
    }
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Axis {
        Horizontal,
        Vertical,
    }
    #[derive(Clone, Copy)]
    struct Acc {
        start_index: usize,
        end_index: usize,
        start: (f64, f64),
        end: (f64, f64),
        length_um: f64,
        axis: Axis,
        dir: i8,
        line_coord: f64,
    }
    let mut runs = Vec::new();
    let mut acc: Option<Acc> = None;
    let min_len = min_length_um.max(0.0);
    for i in 0..(centerline.len() - 1) {
        let p0 = centerline[i];
        let p1 = centerline[i + 1];
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let seg_len = distance(p0, p1);
        if seg_len <= EPS {
            continue;
        }
        let segment_kind = if dy.abs() <= EPS && dx.abs() > EPS {
            Some((
                Axis::Horizontal,
                if dx > 0.0 { 1 } else { -1 },
                p0.1,
                seg_len,
            ))
        } else if dx.abs() <= EPS && dy.abs() > EPS {
            Some((Axis::Vertical, if dy > 0.0 { 1 } else { -1 }, p0.0, seg_len))
        } else {
            None
        };
        let Some((axis, dir, line_coord, seg_len)) = segment_kind else {
            if let Some(a) = acc.take() {
                if a.length_um + EPS >= min_len {
                    runs.push(CenterlineStraightRun {
                        start_index: a.start_index,
                        end_index: a.end_index,
                        start: a.start,
                        end: a.end,
                        length_um: a.length_um,
                    });
                }
            }
            continue;
        };
        match acc.as_mut() {
            None => {
                acc = Some(Acc {
                    start_index: i,
                    end_index: i + 1,
                    start: p0,
                    end: p1,
                    length_um: seg_len,
                    axis,
                    dir,
                    line_coord,
                });
            }
            Some(a)
                if a.axis == axis
                    && a.dir == dir
                    && (a.line_coord - line_coord).abs() <= EPS
                    && a.end_index == i
                    && distance(a.end, p0) <= EPS =>
            {
                a.end_index = i + 1;
                a.end = p1;
                a.length_um += seg_len;
            }
            Some(_) => {
                let prev = acc.take().expect("acc exists");
                if prev.length_um + EPS >= min_len {
                    runs.push(CenterlineStraightRun {
                        start_index: prev.start_index,
                        end_index: prev.end_index,
                        start: prev.start,
                        end: prev.end,
                        length_um: prev.length_um,
                    });
                }
                acc = Some(Acc {
                    start_index: i,
                    end_index: i + 1,
                    start: p0,
                    end: p1,
                    length_um: seg_len,
                    axis,
                    dir,
                    line_coord,
                });
            }
        }
    }
    if let Some(a) = acc.take() {
        if a.length_um + EPS >= min_len {
            runs.push(CenterlineStraightRun {
                start_index: a.start_index,
                end_index: a.end_index,
                start: a.start,
                end: a.end,
                length_um: a.length_um,
            });
        }
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::meander::geometry::{plan_fill_box_multi_bump_footprint, MeanderTurnModel};

    fn grid() -> GeometryGridSpec {
        GeometryGridSpec::new(1.0, 0.0, 0.0).unwrap()
    }

    fn default_config() -> AutoMeanderConfig {
        AutoMeanderConfig {
            requested_extra_length_um: 1.0,
            min_bend_radius_um: 0.2,
            min_straight_um: 0.1,
            max_bumps: 2,
            max_meander_height_um: 20.0,
            box_depth_um: 1.6,
            min_segment_length_um: 1.0,
            endpoint_inset_um: 0.0,
            clearance_radius_cells: 0,
            side_policy: AutoMeanderSidePolicy::Both,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        }
    }

    fn straight_centerline() -> Vec<(f64, f64)> {
        vec![(1.5, 2.5), (5.5, 2.5)]
    }

    fn plan_centerline_with_map(
        centerline: &[(f64, f64)],
        map: &ObstacleMap,
        config: &AutoMeanderConfig,
    ) -> Result<AutoRouteAnalyticMeanderPlan, GeometryError> {
        let prefix = DenseOccupancyPrefix::from_obstacle_map(map, None);
        plan_auto_analytic_meander_for_centerline_with_prefix(
            centerline,
            &grid(),
            &prefix,
            None,
            None,
            None,
            None,
            None,
            config,
        )
    }

    #[test]
    fn dense_prefix_counts_blocked_cells_in_rectangles() {
        let mut map = ObstacleMap::new(6, 6);
        assert!(map.add_static_cell(2, 3));
        let prefix = DenseOccupancyPrefix::from_obstacle_map(&map, None);
        assert!(prefix.blocked_count_in_rect(1, 3, 2, 4).unwrap() > 0);
        assert_eq!(prefix.blocked_count_in_rect(0, 1, 0, 1).unwrap(), 0);
    }
    #[test]
    fn meander_replacement_polygon_rejects_blocked_footprint_cell() {
        let g = GeometryGridSpec::new(1.0, 0.0, 0.0).unwrap();
        let replacement = vec![
            PhysicalPoint {
                x_um: 1.0,
                y_um: 1.5,
            },
            PhysicalPoint {
                x_um: 4.0,
                y_um: 1.5,
            },
        ];

        let empty = ObstacleMap::new(8, 4);
        let empty_prefix = DenseOccupancyPrefix::from_obstacle_map(&empty, None);
        assert!(check_meander_replacement_polygon_free(&replacement, &g, &empty_prefix).is_ok());

        let mut blocked = ObstacleMap::new(8, 4);
        assert!(blocked.add_static_cell(2, 1));
        let blocked_prefix = DenseOccupancyPrefix::from_obstacle_map(&blocked, None);
        assert!(check_meander_replacement_polygon_free(&replacement, &g, &blocked_prefix).is_err());
    }

    #[test]
    fn centerline_search_selects_valid_box_on_empty_map() {
        let map = ObstacleMap::new(20, 20);
        let cfg = default_config();

        let plan = plan_centerline_with_map(&straight_centerline(), &map, &cfg)
            .expect("empty map should support an auto meander");

        assert!(!plan.plan.centerline.is_empty());
        assert!(!plan.replacement_centerline.is_empty());
        assert_eq!(plan.selected_run_start_index, 0);
        assert_eq!(plan.selected_run_end_index, 1);
        assert_eq!(plan.candidate_runs, 1);
    }

    #[test]
    fn centerline_search_chooses_right_when_left_box_blocked() {
        let mut map = ObstacleMap::new(20, 20);
        for x in 1..=5 {
            assert!(map.add_static_cell(x, 3));
        }
        let cfg = default_config();

        let plan = plan_centerline_with_map(&straight_centerline(), &map, &cfg)
            .expect("right side should remain available");

        assert_eq!(plan.plan.side, MeanderSide::Right);
        assert!(plan.selected_box.max_y_um <= 2.5 + EPS);
        assert!(plan.rejected_box_blocked >= 1);
    }

    #[test]
    fn centerline_search_returns_no_candidate_when_both_sides_blocked() {
        let mut map = ObstacleMap::new(20, 20);
        for x in 1..=5 {
            assert!(map.add_static_cell(x, 3));
            assert!(map.add_static_cell(x, 1));
        }
        let cfg = default_config();

        let err = plan_centerline_with_map(&straight_centerline(), &map, &cfg).unwrap_err();

        assert!(matches!(
            err,
            GeometryError::NoAutoMeanderCandidate {
                candidate_runs: 1,
                rejected_box_blocked: 2,
                ..
            }
        ));
    }

    #[test]
    fn centerline_search_is_deterministic_for_tie() {
        let map = ObstacleMap::new(30, 30);
        let cfg = default_config();
        let centerline = vec![(2.5, 10.5), (6.5, 10.5), (10.5, 10.5)];

        let first = plan_centerline_with_map(&centerline, &map, &cfg).unwrap();
        let second = plan_centerline_with_map(&centerline, &map, &cfg).unwrap();

        assert_eq!(first.selected_segment_index, 0);
        assert_eq!(first.selected_run_start_index, 0);
        assert_eq!(first.selected_run_end_index, 2);
        assert_eq!(first.plan.side, MeanderSide::Left);
        assert_eq!(first.selected_segment, second.selected_segment);
        assert_eq!(first.selected_grid_rect, second.selected_grid_rect);
        assert_eq!(first.plan.side, second.plan.side);
    }

    /// How far the points reach from the horizontal run at `run_y`.
    fn reach_um(points: &[PhysicalPoint], run_y: f64) -> f64 {
        points
            .iter()
            .map(|p| (p.y_um - run_y).abs())
            .fold(0.0, f64::max)
    }

    #[test]
    fn the_checked_box_is_deeper_than_the_comb_by_the_closing_room() {
        let map = ObstacleMap::new(20, 20);
        let cfg = default_config();

        let plan = plan_centerline_with_map(&straight_centerline(), &map, &cfg).unwrap();

        let amplitude = reach_um(&plan.replacement_centerline, 2.5);
        assert!((plan.selected_box_depth_um - amplitude).abs() < 1.0e-9);
        assert_eq!(plan.plan.side, MeanderSide::Left);
        assert!((plan.selected_box.min_y_um - 2.5).abs() < 1.0e-9);
        let box_depth = plan.selected_box.max_y_um - plan.selected_box.min_y_um;
        assert!(
            (box_depth - (amplitude + GRID_CLOSING_ROOM_UM)).abs() < 1.0e-9,
            "box {box_depth}, comb {amplitude}"
        );
        // along the run the box is the comb's
        assert!((plan.selected_box.min_x_um - plan.selected_segment.start.x_um).abs() < 1.0e-9);
        assert!((plan.selected_box.max_x_um - plan.selected_segment.end.x_um).abs() < 1.0e-9);
        // the reserved cells are the box's
        assert_eq!(
            plan.selected_grid_rect,
            meander_box_to_grid_rect(plan.selected_box, &grid(), cfg.clearance_radius_cells)
                .unwrap()
        );
    }

    /// A run whose comb on the left ends 0.01 um under the cell row 3: the
    /// comb lies in rows 1 and 2, its closing room reaches into row 3.
    fn run_with_its_room_in_the_next_row(cfg: &AutoMeanderConfig) -> (Vec<(f64, f64)>, f64) {
        let footprint = plan_fill_box_multi_bump_footprint(
            cfg.requested_extra_length_um,
            cfg.min_bend_radius_um,
            cfg.min_straight_um,
            cfg.max_bumps,
            cfg.box_depth_um,
        )
        .unwrap();
        let run_y = 3.0 - 0.01 - footprint.amplitude_um;
        assert!(run_y > 2.0 && 0.01 < GRID_CLOSING_ROOM_UM);
        (vec![(1.5, run_y), (5.5, run_y)], run_y)
    }

    #[test]
    fn a_comb_whose_closing_room_is_blocked_is_placed_on_the_other_side() {
        let cfg = default_config();
        let (centerline, run_y) = run_with_its_room_in_the_next_row(&cfg);
        let empty = ObstacleMap::new(20, 20);
        let free = plan_centerline_with_map(&centerline, &empty, &cfg)
            .expect("an empty map takes the comb");
        assert_eq!(free.plan.side, MeanderSide::Left);
        assert_eq!(free.selected_grid_rect.max_y, 3);
        assert!(reach_um(&free.replacement_centerline, run_y) < 3.0 - run_y);

        // row 3 holds no point of the comb, only its closing room
        let mut map = ObstacleMap::new(20, 20);
        for x in 0..20 {
            assert!(map.add_static_cell(x, 3));
        }
        let plan =
            plan_centerline_with_map(&centerline, &map, &cfg).expect("the right side is free");
        assert_eq!(plan.plan.side, MeanderSide::Right);
        assert!(plan.rejected_box_blocked >= 1);
    }

    #[test]
    fn a_comb_whose_closing_room_is_blocked_is_refused() {
        let cfg = AutoMeanderConfig {
            side_policy: AutoMeanderSidePolicy::Left,
            ..default_config()
        };
        let (centerline, _) = run_with_its_room_in_the_next_row(&cfg);
        let mut map = ObstacleMap::new(20, 20);
        for x in 0..20 {
            assert!(map.add_static_cell(x, 3));
        }

        let err = plan_centerline_with_map(&centerline, &map, &cfg).unwrap_err();

        assert!(matches!(
            err,
            GeometryError::NoAutoMeanderCandidate {
                rejected_box_blocked: 1,
                ..
            }
        ));
    }

    #[test]
    fn replacement_leg_point_indices_name_the_legs_in_the_replacement() {
        let map = ObstacleMap::new(40, 40);
        let cfg = AutoMeanderConfig {
            max_bumps: 9,
            requested_extra_length_um: 6.0,
            box_depth_um: 1.0,
            ..default_config()
        };
        // the comb is centred in the run, so the replacement has the run's
        // start before the comb's first point
        let centerline = vec![(1.5, 20.5), (30.5, 20.5)];

        let plan = plan_centerline_with_map(&centerline, &map, &cfg).unwrap();

        assert!(plan.plan.u_turns >= 3);
        assert_eq!(
            plan.replacement_leg_point_indices.len(),
            plan.plan.u_turns + 1
        );
        let leg_length = plan.selected_box_depth_um - 2.0 * cfg.min_bend_radius_um;
        for (&(first, second), &(plan_first, plan_second)) in plan
            .replacement_leg_point_indices
            .iter()
            .zip(&plan.plan.leg_point_indices)
        {
            assert_eq!((first, second), (plan_first + 1, plan_second + 1));
            let (a, b) = (
                plan.replacement_centerline[first],
                plan.replacement_centerline[second],
            );
            assert_eq!(a, plan.plan.centerline[plan_first]);
            assert_eq!(b, plan.plan.centerline[plan_second]);
            assert!((a.x_um - b.x_um).abs() < 1.0e-9);
            assert!(((a.y_um - b.y_um).abs() - leg_length).abs() < 1.0e-9);
        }
    }

    #[test]
    fn replacement_leg_point_indices_follow_a_point_that_is_left_out() {
        // The comb's first point is the run's start: the replacement has it once.
        let run = CenterlineStraightRun {
            start_index: 0,
            end_index: 1,
            start: (0.0, 0.0),
            end: (9.0, 0.0),
            length_um: 9.0,
        };
        let point = |x_um: f64, y_um: f64| PhysicalPoint { x_um, y_um };
        let meander = [
            point(0.0, 0.0),
            point(1.0, 0.0),
            point(2.0, 1.0),
            point(2.0, 3.0),
            point(3.0, 4.0),
            point(9.0, 0.0),
        ];

        let (replacement, legs) = build_run_replacement_centerline(run, &meander, &[(2, 3)]);

        assert_eq!(replacement.len(), 6);
        assert_eq!(legs, vec![(2, 3)]);
        assert_eq!(replacement[2], meander[2]);
        assert_eq!(replacement[3], meander[3]);

        let run_before = CenterlineStraightRun {
            start: (-4.0, 0.0),
            length_um: 13.0,
            ..run
        };
        let (replacement, legs) = build_run_replacement_centerline(run_before, &meander, &[(2, 3)]);
        assert_eq!(replacement.len(), 7);
        assert_eq!(legs, vec![(3, 4)]);
        assert_eq!(replacement[3], meander[2]);
    }

    /// The rules of the tests of the choice: 12 um on a run of 20 um, on
    /// its left side, a radius of 0.5 um and up to 9 U-turns. One U-turn
    /// needs an amplitude of 6.43 um, three need 3.43 um, five 2.43 um,
    /// seven 1.93 um and nine 1.63 um; the comb replaces 2.5, 4.5, 6.5,
    /// 8.5 and 10.5 um of run.
    fn choice_config() -> AutoMeanderConfig {
        AutoMeanderConfig {
            requested_extra_length_um: 12.0,
            min_bend_radius_um: 0.5,
            max_bumps: 9,
            box_depth_um: 20.0,
            side_policy: AutoMeanderSidePolicy::Left,
            ..default_config()
        }
    }

    /// The amplitude at which `u_turns` U-turns add the length of
    /// `choice_config`: A = requested / legs + 4r - 2q, q the sampled
    /// quarter-arc length.
    fn choice_amplitude_um(u_turns: usize) -> f64 {
        12.0 / (u_turns + 1) as f64 + 4.0 * 0.5
            - 2.0 * crate::geometry_realization::sampled_quarter_arc_length_um(0.5)
    }

    /// A run of 20 um along y = `run_y` + 0.5, in the direction of +x: its
    /// left side is +y.
    fn long_run(run_y: i32) -> Vec<(f64, f64)> {
        let y = f64::from(run_y) + 0.5;
        vec![(1.5, y), (21.5, y)]
    }

    /// A 30 x 30 map with the given cells blocked.
    fn map_with(cells: impl IntoIterator<Item = (i32, i32)>) -> ObstacleMap {
        let mut map = ObstacleMap::new(30, 30);
        for (x, y) in cells {
            assert!(map.add_static_cell(x, y));
        }
        map
    }

    /// The cells of row `y` from column `first_x` to `last_x`.
    fn row(y: i32, first_x: i32, last_x: i32) -> impl Iterator<Item = (i32, i32)> {
        (first_x..=last_x).map(move |x| (x, y))
    }

    #[test]
    fn the_fewest_u_turns_within_the_limit_are_taken_where_they_fit() {
        let plan = plan_centerline_with_map(&long_run(2), &map_with([]), &choice_config())
            .expect("an empty map takes the deepest comb");

        assert_eq!(plan.plan.u_turns, 1);
        assert!((plan.selected_box_depth_um - choice_amplitude_um(1)).abs() < 1.0e-9);
        assert_eq!(plan.profile.comb_count, 1);
        assert_eq!(plan.profile.run_side_checks, 1);
    }

    #[test]
    fn the_amplitude_is_within_the_smaller_of_the_height_limit_and_the_box_depth() {
        for (max_meander_height_um, box_depth_um, u_turns) in
            [(5.0, 20.0, 3), (20.0, 5.0, 3), (3.0, 5.0, 5), (5.0, 3.0, 5)]
        {
            let cfg = AutoMeanderConfig {
                max_meander_height_um,
                box_depth_um,
                ..choice_config()
            };

            let plan = plan_centerline_with_map(&long_run(2), &map_with([]), &cfg)
                .expect("an empty map takes the deepest comb within the limit");

            assert_eq!(plan.plan.u_turns, u_turns);
            assert!((plan.selected_box_depth_um - choice_amplitude_um(u_turns)).abs() < 1.0e-9);
            assert_eq!(plan.profile.comb_count, 1);
        }
    }

    #[test]
    fn a_side_too_shallow_for_the_deepest_comb_takes_the_next_at_its_exact_amplitude() {
        // 5.5 um are free above the run: too shallow for one U-turn (6.43 um
        // and the closing room), deep enough for three at 3.43 um, an
        // amplitude no list of depths holds
        let map = map_with(row(8, 0, 29));

        let plan = plan_centerline_with_map(&long_run(2), &map, &choice_config())
            .expect("three U-turns fit under the wall");

        assert_eq!(plan.plan.u_turns, 3);
        assert!((plan.selected_box_depth_um - choice_amplitude_um(3)).abs() < 1.0e-9);
        assert!((plan.plan.inserted_extra_length_um - 12.0).abs() < 1.0e-6);
        assert_eq!(plan.profile.comb_count, 2);
        assert_eq!(plan.rejected_box_blocked, 1);
    }

    #[test]
    fn every_comb_is_checked_beside_a_side_until_one_fits() {
        // 2.5 um are free: one U-turn and three (3.43 um) are refused, each
        // by a strip check of its own, and five at 2.43 um with their
        // closing room of 0.032 um fit
        let map = map_with(row(5, 0, 29));

        let plan = plan_centerline_with_map(&long_run(2), &map, &choice_config())
            .expect("five U-turns fit under the wall");

        assert_eq!(plan.plan.u_turns, 5);
        assert!((plan.selected_box_depth_um - choice_amplitude_um(5)).abs() < 1.0e-9);
        assert_eq!(plan.profile.comb_count, 3);
        assert_eq!(plan.profile.run_side_checks, 3);
        assert_eq!(plan.rejected_box_blocked, 2);
    }

    #[test]
    fn a_comb_too_wide_for_a_deep_pocket_is_followed_by_a_shallower_one() {
        // 2.5 um are free above the run, and 5.5 um in a pocket of 3 um:
        // the pocket is deep enough for three U-turns, but they replace
        // 4.5 um of run and do not fit into it
        let wall = row(5, 0, 9).chain(row(5, 13, 29)).chain(row(8, 10, 12));
        let map = map_with(wall);

        let plan = plan_centerline_with_map(&long_run(2), &map, &choice_config())
            .expect("five U-turns fit under the wall");

        assert_eq!(plan.plan.u_turns, 5);
        assert_eq!(plan.profile.comb_count, 3);
        assert_eq!(plan.profile.run_side_checks, 3);
        assert_eq!(plan.rejected_box_blocked, 2);
    }

    #[test]
    fn fewer_u_turns_on_the_other_side_win_over_more_on_the_first() {
        // the left side takes three U-turns, the right side one
        let map = map_with(row(20, 0, 29));
        let cfg = AutoMeanderConfig {
            side_policy: AutoMeanderSidePolicy::Both,
            ..choice_config()
        };

        let plan =
            plan_centerline_with_map(&long_run(14), &map, &cfg).expect("the right side is free");

        assert_eq!(plan.plan.u_turns, 1);
        assert_eq!(plan.plan.side, MeanderSide::Right);
    }

    #[test]
    fn fewer_u_turns_on_a_shorter_run_win_over_more_on_the_longest() {
        // the run of 20 um has 5.5 um free on both sides (three U-turns);
        // the run of 12 um after it has 2.5 um on its left and the room
        // for one U-turn on its right
        let walls = || {
            row(20, 0, 20)
                .chain(row(8, 0, 20))
                .chain((9..=29).map(|y| (18, y)))
        };
        let map = map_with(walls());
        let centerline = [(1.5, 14.5), (21.5, 14.5), (21.5, 26.5)];
        let cfg = AutoMeanderConfig {
            side_policy: AutoMeanderSidePolicy::Both,
            ..choice_config()
        };

        let plan =
            plan_centerline_with_map(&centerline, &map, &cfg).expect("the shorter run has room");

        assert_eq!(plan.plan.u_turns, 1);
        assert_eq!(plan.selected_run_start_index, 1);
        assert_eq!(plan.plan.side, MeanderSide::Right);

        // without that room the longest run takes its three U-turns
        let hemmed = map_with(walls().chain((9..=29).map(|y| (24, y))));
        let plan = plan_centerline_with_map(&centerline, &hemmed, &cfg)
            .expect("the longest run takes three U-turns");
        assert_eq!(plan.plan.u_turns, 3);
        assert_eq!(plan.selected_run_start_index, 0);
        assert_eq!(plan.plan.side, MeanderSide::Left);
    }

    #[test]
    fn of_two_runs_that_take_the_same_comb_the_longer_wins_wherever_it_comes() {
        // both runs take the comb of one U-turn on their left side; the
        // run of 12 um comes first on the centerline in the one case and
        // last in the other
        let cfg = choice_config();
        for (centerline, longer_run_start_index) in [
            ([(15.5, 2.5), (27.5, 2.5), (27.5, 22.5)], 1),
            ([(27.5, 2.5), (27.5, 22.5), (15.5, 22.5)], 0),
        ] {
            let plan = plan_centerline_with_map(&centerline, &map_with([]), &cfg)
                .expect("an empty map takes the deepest comb");

            assert_eq!(plan.plan.u_turns, 1);
            assert_eq!(plan.selected_run_start_index, longer_run_start_index);
            assert_eq!(plan.profile.run_side_checks, 1);

            // the shorter run alone takes the same comb
            let shorter: Vec<(f64, f64)> = if longer_run_start_index == 1 {
                centerline[..2].to_vec()
            } else {
                centerline[1..].to_vec()
            };
            let plan = plan_centerline_with_map(&shorter, &map_with([]), &cfg)
                .expect("the shorter run takes the comb as well");
            assert_eq!(plan.plan.u_turns, 1);
        }
    }

    #[test]
    fn of_two_runs_of_one_length_the_first_on_the_centerline_wins() {
        // both runs are 20 um long and take the comb of one U-turn
        let centerline = [(7.5, 2.5), (27.5, 2.5), (27.5, 22.5)];

        let plan = plan_centerline_with_map(&centerline, &map_with([]), &choice_config())
            .expect("an empty map takes the deepest comb");

        assert_eq!(plan.plan.u_turns, 1);
        assert_eq!(plan.selected_run_start_index, 0);
    }

    #[test]
    fn a_length_that_fits_beside_no_run_is_no_candidate_with_one_refusal_per_comb() {
        // 1.5 um are free: nine U-turns, the most allowed, need 1.63 um;
        // the five combs (1, 3, 5, 7, 9 U-turns) are refused one by one
        let map = map_with(row(4, 0, 29));

        let err = plan_centerline_with_map(&long_run(2), &map, &choice_config()).unwrap_err();

        assert!(matches!(
            err,
            GeometryError::NoAutoMeanderCandidate {
                candidate_runs: 1,
                candidate_intervals: 0,
                rejected_box_blocked: 5,
                rejected_planning_failed: 0,
                ..
            }
        ));
    }

    #[test]
    fn a_length_no_allowed_number_of_u_turns_gives_is_one_failed_planning() {
        // one U-turn would need 6.43 um of amplitude, the limit is 5 um
        let cfg = AutoMeanderConfig {
            max_bumps: 1,
            max_meander_height_um: 5.0,
            ..choice_config()
        };

        let err = plan_centerline_with_map(&long_run(2), &map_with([]), &cfg).unwrap_err();

        assert!(matches!(
            err,
            GeometryError::NoAutoMeanderCandidate {
                candidate_intervals: 0,
                rejected_box_blocked: 0,
                rejected_planning_failed: 1,
                ..
            }
        ));
    }

    /// Rules under which the comb with the fewest U-turns within the
    /// limit is no comb: 2001 U-turns need the limit of 2 um and 0.9e-9 um
    /// more, which counts as the limit, and at the limit their 2002 legs
    /// miss the length by 1.8e-6 um. 2003 U-turns give the length at an
    /// amplitude just under the limit, and their comb replaces 16.036 um
    /// of run.
    fn config_whose_first_count_misses_the_length() -> AutoMeanderConfig {
        let radius_um = 0.004;
        let limit_um = 2.0;
        let model = MeanderTurnModel::from_u_turns(2001).expect("an odd number of U-turns");
        AutoMeanderConfig {
            requested_extra_length_um: model.legs() as f64 * (limit_um + 0.9e-9)
                + model.fixed_extra_length_term_um(radius_um),
            min_bend_radius_um: radius_um,
            min_straight_um: 0.0,
            max_bumps: 2003,
            max_meander_height_um: limit_um,
            ..choice_config()
        }
    }

    #[test]
    fn a_count_of_u_turns_that_misses_the_length_at_the_limit_is_an_error_entry() {
        let cfg = config_whose_first_count_misses_the_length();

        let entries: Vec<_> = fill_box_multi_bump_footprints(
            cfg.requested_extra_length_um,
            cfg.min_bend_radius_um,
            cfg.min_straight_um,
            cfg.max_bumps,
            cfg.max_meander_height_um,
        )
        .expect("the inputs are valid")
        .collect();

        assert_eq!(entries.len(), 2);
        assert_eq!(
            entries[0],
            Err(MeanderPlanningError::RequestedExtraLengthDoesNotFit)
        );
        assert_eq!(entries[1].as_ref().map(|comb| comb.u_turns), Ok(2003));
    }

    #[test]
    fn a_count_that_misses_the_length_is_counted_and_the_search_goes_on() {
        let cfg = config_whose_first_count_misses_the_length();

        let plan = plan_centerline_with_map(&long_run(2), &map_with([]), &cfg)
            .expect("2003 U-turns give the length");

        assert_eq!(plan.plan.u_turns, 2003);
        assert_eq!(plan.profile.comb_count, 2);
        assert_eq!(plan.rejected_planning_failed, 1);
    }

    #[test]
    fn the_one_comb_step_takes_no_comb_when_the_fewest_u_turns_miss_the_length() {
        let cfg = config_whose_first_count_misses_the_length();
        let map = map_with([]);
        let prefix = DenseOccupancyPrefix::from_obstacle_map(&map, None);
        let run = extract_axis_aligned_straight_runs(&long_run(2), cfg.min_segment_length_um)[0];
        let occupancy = || OverlayOccupancyQuery::new(&prefix, None, None, None, None, None);

        // not the comb of 2003 U-turns, which the whole search takes
        assert!(search_accepts_on_run(&cfg, &grid(), occupancy(), run).is_none());
    }

    #[test]
    fn the_one_comb_step_does_not_go_on_to_more_u_turns() {
        // under a wall that leaves three U-turns, the step the room report
        // asks tries the one comb of fewest U-turns and no other
        let map = map_with(row(8, 0, 29));
        let prefix = DenseOccupancyPrefix::from_obstacle_map(&map, None);
        let cfg = choice_config();
        let occupancy = || OverlayOccupancyQuery::new(&prefix, None, None, None, None, None);
        let run = extract_axis_aligned_straight_runs(&long_run(2), cfg.min_segment_length_um)[0];

        assert!(search_accepts_on_run(&cfg, &grid(), occupancy(), run).is_none());

        let within = AutoMeanderConfig {
            max_meander_height_um: 5.0,
            ..cfg
        };
        let selected = search_accepts_on_run(&within, &grid(), occupancy(), run)
            .expect("three U-turns are the fewest within 5 um");
        assert_eq!(selected.plan.u_turns, 3);
    }
}

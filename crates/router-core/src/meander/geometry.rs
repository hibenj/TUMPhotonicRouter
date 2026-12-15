// -----------------------------------------------------------------------------
// Analytic physical meander planner
// -----------------------------------------------------------------------------

const EPS: f64 = 1.0e-9;

/// The side of a segment a meander bulges to, seen along the segment from
/// its start to its end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MeanderSide {
    /// Counter-clockwise from the direction of travel: +y for a segment
    /// running in +x.
    Left,
    /// Clockwise from the direction of travel: -y for a segment running in
    /// +x.
    Right,
}

/// A point in layout coordinates, in um.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhysicalPoint {
    /// X coordinate in um.
    pub x_um: f64,
    /// Y coordinate in um.
    pub y_um: f64,
}

/// A directed straight piece of a centerline. The meander planner accepts
/// only horizontal and vertical ones.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StraightSegment {
    /// Where the segment begins; a meander's comb starts here.
    pub start: PhysicalPoint,
    /// Where the segment ends.
    pub end: PhysicalPoint,
}

/// An axis-aligned rectangle in layout coordinates (um) that a meander's
/// centerline has to stay inside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeanderBox {
    /// Lower x bound in um.
    pub min_x_um: f64,
    /// Upper x bound in um.
    pub max_x_um: f64,
    /// Lower y bound in um.
    pub min_y_um: f64,
    /// Upper y bound in um.
    pub max_y_um: f64,
}

/// What one analytic meander has to add to a segment and the rules it has
/// to keep.
#[derive(Clone, Debug, PartialEq)]
pub struct AnalyticMeanderConfig {
    /// Length in um the meander has to add to the segment; must be > 0. A
    /// plan matches it to within 1e-6 um or fails.
    pub requested_extra_length_um: f64,
    /// Radius in um every arc of the comb is drawn with; must be > 0.
    pub min_bend_radius_um: f64,
    /// Shortest straight part in um a leg keeps between its two arcs: the
    /// amplitude is at least `2 * radius` plus this. Negative counts as 0.
    pub min_straight_um: f64,
    /// Upper bound on the number of U-turns (the planner uses the odd
    /// counts 1, 3, ...). 0 fails with `MaxBumpsTooSmall`.
    pub max_bumps: usize,
    /// Largest amplitude in um: how far the comb may reach from the
    /// segment, on top of the limit the box sets.
    pub max_meander_height_um: f64,
    /// The side of the segment the comb is drawn on.
    pub side: MeanderSide,
    /// The shape of meander to plan.
    pub mode: MeanderPlanningMode,
}

/// The shape of meander the analytic planner draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeanderPlanningMode {
    /// A comb of U-turns at the bend radius, its amplitude solved so that
    /// the added length is exactly the requested one.
    FillBoxMultiBump,
}

/// A planned meander: the centerline that replaces the segment, and the
/// comb's counts.
#[derive(Clone, Debug, PartialEq)]
pub struct AnalyticMeanderPlan {
    /// The polyline in um from the segment's start through the comb to the
    /// segment's end; arcs are sampled as chords.
    pub centerline: Vec<PhysicalPoint>,
    /// Length in um the meander adds over the straight segment, by the
    /// length model of `MeanderTurnModel`.
    pub inserted_extra_length_um: f64,
    /// The number of U-turns; the same value as `u_turns`.
    pub bumps: usize,
    /// Number of excursions away from the segment and back, `(u_turns + 1)
    /// / 2`.
    pub visual_bumps: usize,
    /// Number of 180-degree turns in the comb; always odd.
    pub u_turns: usize,
    /// Number of quarter arcs in the comb, the entry and exit connectors
    /// included: `4 * visual_bumps`.
    pub quarter_turns: usize,
    /// The side of the segment the comb lies on.
    pub side: MeanderSide,
    /// The comb's legs in the order they are drawn, `u_turns + 1` of them:
    /// for each leg the indices into `centerline` of its two end points,
    /// the end it is entered at first. A leg is the straight piece
    /// perpendicular to the segment between two arcs: its first point is
    /// the last point of the arc before it, its second the point at which
    /// the next arc begins (the point after it is the end of that arc's
    /// first chord). A leg of length 0 (`min_straight_um` 0 at the least
    /// amplitude) has the same index twice.
    pub leg_point_indices: Vec<(usize, usize)>,
}

/// The size of a meander before it is placed: how much of a segment it
/// replaces and how far it reaches sideways.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnalyticMeanderFootprint {
    /// Length in um of segment the comb replaces, `radius * (4 *
    /// visual_bumps + 1)`.
    pub insertion_width_um: f64,
    /// Distance in um from the segment to the far side of the comb's
    /// centerline.
    pub amplitude_um: f64,
    /// Length in um the comb adds over the piece of segment it replaces.
    pub inserted_extra_length_um: f64,
    /// The number of U-turns; the same value as `u_turns`.
    pub bumps: usize,
    /// Number of excursions away from the segment and back, `(u_turns + 1)
    /// / 2`.
    pub visual_bumps: usize,
    /// Number of 180-degree turns in the comb; always odd.
    pub u_turns: usize,
    /// Number of quarter arcs in the comb, the entry and exit connectors
    /// included: `4 * visual_bumps`.
    pub quarter_turns: usize,
}

/// The turn counts of a comb, consistent with each other; the comb's width
/// and added length are computed from them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeanderTurnModel {
    /// Number of excursions away from the segment and back; at least 1.
    pub visual_bumps: usize,
    /// Number of 180-degree turns, `2 * visual_bumps - 1`.
    pub u_turns: usize,
    /// Number of quarter arcs, the entry and exit connectors included: `4 *
    /// visual_bumps`.
    pub quarter_turns: usize,
}

impl MeanderTurnModel {
    /// The smallest comb: one excursion, one U-turn.
    pub(crate) fn smallest() -> Self {
        Self {
            visual_bumps: 1,
            u_turns: 1,
            quarter_turns: 4,
        }
    }

    /// The comb with `visual_bumps` excursions; `None` for 0 or when a
    /// count overflows.
    pub fn from_visual_bumps(visual_bumps: usize) -> Option<Self> {
        if visual_bumps == 0 {
            return None;
        }
        let u_turns = visual_bumps.checked_mul(2)?.checked_sub(1)?;
        let quarter_turns = visual_bumps.checked_mul(4)?;
        Some(Self {
            visual_bumps,
            u_turns,
            quarter_turns,
        })
    }

    /// The comb with `u_turns` U-turns; `None` for 0 and for an even count
    /// (such a comb would end away from the segment).
    pub fn from_u_turns(u_turns: usize) -> Option<Self> {
        if u_turns == 0 || u_turns.is_multiple_of(2) {
            return None;
        }
        let visual_bumps = u_turns.div_ceil(2);
        let quarter_turns = visual_bumps.checked_mul(4)?;
        Some(Self {
            visual_bumps,
            u_turns,
            quarter_turns,
        })
    }

    /// Length in um of segment the comb replaces at the given bend radius.
    pub fn insertion_width_um(self, bend_radius_um: f64) -> f64 {
        bend_radius_um * (4.0 * self.visual_bumps as f64 + 1.0)
    }

    /// Number of vertical legs: one per U-turn plus the entry leg.
    pub fn legs(self) -> usize {
        self.u_turns + 1
    }

    /// Extra length a meander of this shape adds at amplitude 0, i.e. the
    /// part that does not depend on the amplitude. Derived from the geometry
    /// `plan_fill_box_multi_bump_meander` builds: an entry straight of `r`,
    /// `quarter_turns` (= 2 * legs) quarter arcs, `legs` vertical legs of
    /// length `A - 2r`, replacing an axis run of `insertion_width_um` =
    /// `r * (2 * u_turns + 3)`:
    ///   extra(A) = r + legs * (A - 2r) + 2 * legs * q - r * (2 * u_turns + 3)
    ///            = legs * (A - 4r + 2q)
    /// where `q` is the quarter-arc length *as realized* (a polyline of
    /// chords, `sampled_quarter_arc_length_um`; `pi * r / 2` minus ~1 nm at
    /// r = 10 um), so the booked length is the one the GDS will measure.
    /// The amplitude counts once per leg, not once per U-turn: with
    /// `u_turns * A` every planned meander would be physically longer than
    /// the group needs.
    pub fn fixed_extra_length_term_um(self, bend_radius_um: f64) -> f64 {
        let quarter_arc_um =
            crate::geometry_realization::sampled_quarter_arc_length_um(bend_radius_um);
        self.legs() as f64 * (2.0 * quarter_arc_um - 4.0 * bend_radius_um)
    }

    /// Length in um the comb adds at the given bend radius and amplitude:
    /// `legs * amplitude_um` plus the fixed term.
    pub fn inserted_extra_length_um(self, bend_radius_um: f64, amplitude_um: f64) -> f64 {
        self.legs() as f64 * amplitude_um + self.fixed_extra_length_term_um(bend_radius_um)
    }
}

/// Why the analytic planner could not plan a meander.
#[derive(Clone, Debug, PartialEq)]
pub enum MeanderPlanningError {
    /// A coordinate, a length or the radius is NaN or infinite.
    NonFiniteInput,
    /// The segment's start and end coincide.
    NonPositiveSegmentLength,
    /// The bend radius is 0 or negative.
    NonPositiveBendRadius,
    /// The requested extra length is 0 or negative.
    NonPositiveRequestedExtraLength,
    /// The segment is neither horizontal nor vertical.
    UnsupportedSegmentOrientation,
    /// There is no room for the comb: the usable depth is below
    /// `2 * radius + min_straight`, the segment is shorter than the comb is
    /// wide, or the centerline leaves the box.
    AvailableBoxTooSmall,
    /// No allowed number of U-turns gives the requested length at an
    /// amplitude within the limits.
    RequestedExtraLengthDoesNotFit,
    /// `max_bumps` is 0, or not even one U-turn fits along the segment.
    MaxBumpsTooSmall,
}

/// The smallest amplitude in um a comb can have: the two arcs of a leg and
/// the straight part the leg keeps between them (a negative
/// `min_straight_um` counts as 0).
pub(crate) fn min_comb_amplitude_um(bend_radius_um: f64, min_straight_um: f64) -> f64 {
    2.0 * bend_radius_um + min_straight_um.max(0.0)
}

/// The footprint of the comb that adds exactly `requested_extra_length_um`:
/// the fewest U-turns (at most `max_bumps`) whose amplitude falls between
/// `2 * radius + min_straight_um` and `max_meander_height_um`. No segment
/// or box is involved; all lengths are in um.
pub fn plan_fill_box_multi_bump_footprint(
    requested_extra_length_um: f64,
    min_bend_radius_um: f64,
    min_straight_um: f64,
    max_bumps: usize,
    max_meander_height_um: f64,
) -> Result<AnalyticMeanderFootprint, MeanderPlanningError> {
    fill_box_multi_bump_footprints(
        requested_extra_length_um,
        min_bend_radius_um,
        min_straight_um,
        max_bumps,
        max_meander_height_um,
    )?
    .next()
    .unwrap_or(Err(MeanderPlanningError::RequestedExtraLengthDoesNotFit))
}

/// Every comb that adds exactly `requested_extra_length_um`: one footprint
/// per number of U-turns (at most `max_bumps`) whose amplitude falls
/// between `2 * radius + min_straight_um` and `max_meander_height_um`, the
/// fewest U-turns first, which is the deepest comb first. An entry is an
/// error when the amplitude, moved onto a bound it missed by less than
/// 1e-9 um, no longer gives the length to 1e-6 um. All lengths are in um.
pub(crate) fn fill_box_multi_bump_footprints(
    requested_extra_length_um: f64,
    min_bend_radius_um: f64,
    min_straight_um: f64,
    max_bumps: usize,
    max_meander_height_um: f64,
) -> Result<
    impl Iterator<Item = Result<AnalyticMeanderFootprint, MeanderPlanningError>>,
    MeanderPlanningError,
> {
    if !requested_extra_length_um.is_finite()
        || !min_bend_radius_um.is_finite()
        || !min_straight_um.is_finite()
        || !max_meander_height_um.is_finite()
    {
        return Err(MeanderPlanningError::NonFiniteInput);
    }
    if min_bend_radius_um <= 0.0 {
        return Err(MeanderPlanningError::NonPositiveBendRadius);
    }
    if requested_extra_length_um <= 0.0 {
        return Err(MeanderPlanningError::NonPositiveRequestedExtraLength);
    }
    if max_bumps == 0 {
        return Err(MeanderPlanningError::MaxBumpsTooSmall);
    }
    let r = min_bend_radius_um;
    let min_height = min_comb_amplitude_um(r, min_straight_um);
    if max_meander_height_um + EPS < min_height {
        return Err(MeanderPlanningError::AvailableBoxTooSmall);
    }

    let max_visual_bumps = max_bumps.div_ceil(2);
    Ok((1..=max_visual_bumps).filter_map(move |visual_bumps| {
        let model = MeanderTurnModel::from_visual_bumps(visual_bumps)?;
        let amplitude =
            (requested_extra_length_um - model.fixed_extra_length_term_um(r)) / model.legs() as f64;
        if amplitude + EPS < min_height || amplitude - EPS > max_meander_height_um {
            return None;
        }
        let amplitude = amplitude.clamp(min_height, max_meander_height_um);
        let inserted_extra = model.inserted_extra_length_um(r, amplitude);
        if (inserted_extra - requested_extra_length_um).abs() > 1.0e-6 {
            return Some(Err(MeanderPlanningError::RequestedExtraLengthDoesNotFit));
        }
        Some(Ok(AnalyticMeanderFootprint {
            insertion_width_um: model.insertion_width_um(r),
            amplitude_um: amplitude,
            inserted_extra_length_um: inserted_extra,
            bumps: model.u_turns,
            visual_bumps: model.visual_bumps,
            u_turns: model.u_turns,
            quarter_turns: model.quarter_turns,
        }))
    }))
}

/// The smallest whole number of grid cells that covers
/// `min_bend_radius_um`, at least 1. An error when an input is not finite
/// or not positive.
pub fn bend_radius_cells_from_min_radius(
    min_bend_radius_um: f64,
    grid_size_um: f64,
) -> Result<i32, String> {
    if !min_bend_radius_um.is_finite() || min_bend_radius_um <= 0.0 {
        return Err("min_bend_radius_um must be finite and > 0".to_string());
    }
    if !grid_size_um.is_finite() || grid_size_um <= 0.0 {
        return Err("grid_size_um must be finite and > 0".to_string());
    }
    let cells = (min_bend_radius_um / grid_size_um).ceil() as i32;
    Ok(cells.max(1))
}

/// The radius in um of a bend of `bend_radius_cells` grid cells. An error
/// when the cell count is not positive or the grid size is not finite and
/// positive.
pub fn actual_bend_radius_um_from_cells(
    bend_radius_cells: i32,
    grid_size_um: f64,
) -> Result<f64, String> {
    if bend_radius_cells <= 0 {
        return Err("bend_radius_cells must be > 0".to_string());
    }
    if !grid_size_um.is_finite() || grid_size_um <= 0.0 {
        return Err("grid_size_um must be finite and > 0".to_string());
    }
    Ok((bend_radius_cells as f64) * grid_size_um)
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum AxisOrientation {
    Horizontal,
    Vertical,
}

fn is_finite_point(p: PhysicalPoint) -> bool {
    p.x_um.is_finite() && p.y_um.is_finite()
}

fn is_finite_box(b: MeanderBox) -> bool {
    b.min_x_um.is_finite()
        && b.max_x_um.is_finite()
        && b.min_y_um.is_finite()
        && b.max_y_um.is_finite()
}

fn point_in_box(p: PhysicalPoint, b: MeanderBox) -> bool {
    p.x_um >= b.min_x_um - EPS
        && p.x_um <= b.max_x_um + EPS
        && p.y_um >= b.min_y_um - EPS
        && p.y_um <= b.max_y_um + EPS
}

#[cfg_attr(
    not(test),
    expect(dead_code, reason = "only the tests measure a centerline here")
)]
fn centerline_length(points: &[PhysicalPoint]) -> f64 {
    points
        .windows(2)
        .map(|w| {
            let dx = w[1].x_um - w[0].x_um;
            let dy = w[1].y_um - w[0].y_um;
            (dx * dx + dy * dy).sqrt()
        })
        .sum()
}

fn orientation_and_length(
    seg: StraightSegment,
) -> Result<(AxisOrientation, f64), MeanderPlanningError> {
    let dx = seg.end.x_um - seg.start.x_um;
    let dy = seg.end.y_um - seg.start.y_um;
    if dx.abs() <= EPS && dy.abs() <= EPS {
        return Err(MeanderPlanningError::NonPositiveSegmentLength);
    }
    if dy.abs() <= EPS {
        return Ok((AxisOrientation::Horizontal, dx.abs()));
    }
    if dx.abs() <= EPS {
        return Ok((AxisOrientation::Vertical, dy.abs()));
    }
    Err(MeanderPlanningError::UnsupportedSegmentOrientation)
}

fn world_from_local(
    seg: StraightSegment,
    orientation: AxisOrientation,
    side: MeanderSide,
    u: f64,
    v: f64,
) -> PhysicalPoint {
    let dx = seg.end.x_um - seg.start.x_um;
    let dy = seg.end.y_um - seg.start.y_um;
    let (tx, ty) = match orientation {
        AxisOrientation::Horizontal => (dx.signum(), 0.0),
        AxisOrientation::Vertical => (0.0, dy.signum()),
    };
    let (lx, ly) = (-ty, tx);
    let v_signed = match side {
        MeanderSide::Left => v,
        MeanderSide::Right => -v,
    };
    PhysicalPoint {
        x_um: seg.start.x_um + tx * u + lx * v_signed,
        y_um: seg.start.y_um + ty * u + ly * v_signed,
    }
}

fn side_capacity_um(
    seg: StraightSegment,
    orientation: AxisOrientation,
    b: MeanderBox,
    side: MeanderSide,
) -> f64 {
    match orientation {
        AxisOrientation::Horizontal => {
            let y0 = seg.start.y_um;
            match (seg.end.x_um >= seg.start.x_um, side) {
                (true, MeanderSide::Left) | (false, MeanderSide::Right) => b.max_y_um - y0,
                _ => y0 - b.min_y_um,
            }
        }
        AxisOrientation::Vertical => {
            let x0 = seg.start.x_um;
            match (seg.end.y_um >= seg.start.y_um, side) {
                (true, MeanderSide::Left) | (false, MeanderSide::Right) => x0 - b.min_x_um,
                _ => b.max_x_um - x0,
            }
        }
    }
}

/// A centerline drawn in the local frame of a segment: `u` along the
/// segment from its start, `v` towards the meander's side.
struct LocalPath {
    points: Vec<PhysicalPoint>,
    segment: StraightSegment,
    orientation: AxisOrientation,
    side: MeanderSide,
}

impl LocalPath {
    /// A straight to the local point, unless the path is there already.
    fn line_to(&mut self, u: f64, v: f64) {
        let p = world_from_local(self.segment, self.orientation, self.side, u, v);
        if self
            .points
            .last()
            .map(|last| (last.x_um - p.x_um).abs() <= EPS && (last.y_um - p.y_um).abs() <= EPS)
            .unwrap_or(false)
        {
            return;
        }
        self.points.push(p);
    }

    /// A straight from the path's last point to the local point: a leg of
    /// the comb. Returns the indices of the leg's two end points, equal
    /// when the path is at the point already. The path has a point: a
    /// comb begins with its entry connector.
    fn leg_to(&mut self, u: f64, v: f64) -> (usize, usize) {
        let first = self.points.len() - 1;
        self.line_to(u, v);
        (first, self.points.len() - 1)
    }

    /// A quarter arc around `(cx, cy)` from the angle `a0` to `a1`.
    fn quarter_arc(&mut self, (cx, cy): (f64, f64), r: f64, a0: f64, a1: f64) {
        // Start exactly on the arc, so the segment before it is the straight the
        // length model books (not a chord cutting the corner from wherever the
        // previous point was).
        self.line_to(cx + r * a0.cos(), cy + r * a0.sin());
        let samples = crate::geometry_realization::arc_samples_per_90_deg(r);
        for i in 1..=samples {
            let t = (i as f64) / (samples as f64);
            let a = a0 + (a1 - a0) * t;
            let u = cx + r * a.cos();
            let v = cy + r * a.sin();
            self.line_to(u, v);
        }
    }

    /// The dense comb with explicit 180-degree turns: two 90-degree
    /// connectors only at entry and exit, all internal reversals are
    /// U-turns of radius `r` between the baseline and `amplitude`. Ends
    /// at `u = end_u` on the baseline; an even number of U-turns ends
    /// away from the baseline and does not fit. Returns, for each leg in
    /// drawing order, the indices into `points` of its two end points
    /// (`AnalyticMeanderPlan::leg_point_indices`).
    fn comb(
        &mut self,
        r: f64,
        amplitude: f64,
        u_turns: usize,
        end_u: f64,
    ) -> Result<Vec<(usize, usize)>, MeanderPlanningError> {
        use std::f64::consts::{FRAC_PI_2, PI};
        let mut legs = Vec::with_capacity(u_turns + 1);
        self.line_to(0.0, 0.0);
        // Entry connector (90 deg): +x baseline -> +y vertical
        self.quarter_arc((r, r), r, -FRAC_PI_2, 0.0);
        let mut x = 2.0 * r;
        let mut going_up = true;
        for _ in 0..u_turns {
            // The arc before the leg ends on the leg's first point; the arc
            // after it begins on the point `leg_to` adds.
            if going_up {
                legs.push(self.leg_to(x, amplitude - r));
                // Top U-turn (180 deg): +y -> -y
                self.quarter_arc((x + r, amplitude - r), r, PI, FRAC_PI_2);
                self.quarter_arc((x + r, amplitude - r), r, FRAC_PI_2, 0.0);
            } else {
                legs.push(self.leg_to(x, r));
                // Bottom U-turn (180 deg): -y -> +y
                self.quarter_arc((x + r, r), r, PI, 3.0 * FRAC_PI_2);
                self.quarter_arc((x + r, r), r, 3.0 * FRAC_PI_2, 2.0 * PI);
            }
            x += 2.0 * r;
            going_up = !going_up;
        }
        if going_up {
            return Err(MeanderPlanningError::RequestedExtraLengthDoesNotFit);
        }
        legs.push(self.leg_to(x, r));
        // Exit connector (90 deg): -y vertical -> +x baseline
        self.quarter_arc((x + r, r), r, PI, 3.0 * FRAC_PI_2);
        self.line_to(end_u, 0.0);
        Ok(legs)
    }
}

/// The inputs of a fill-box meander are finite and positive where they
/// have to be.
fn validate_fill_box_inputs(
    segment: StraightSegment,
    available_box: MeanderBox,
    config: &AnalyticMeanderConfig,
) -> Result<(), MeanderPlanningError> {
    if !is_finite_point(segment.start)
        || !is_finite_point(segment.end)
        || !is_finite_box(available_box)
        || !config.requested_extra_length_um.is_finite()
        || !config.min_bend_radius_um.is_finite()
        || !config.min_straight_um.is_finite()
    {
        return Err(MeanderPlanningError::NonFiniteInput);
    }
    if config.min_bend_radius_um <= 0.0 {
        return Err(MeanderPlanningError::NonPositiveBendRadius);
    }
    if config.requested_extra_length_um <= 0.0 {
        return Err(MeanderPlanningError::NonPositiveRequestedExtraLength);
    }
    Ok(())
}

/// The largest number of U-turns of radius `r` that `max_bumps` allows and
/// that fit along a segment of `segment_length_um`; 0 when none does.
pub(crate) fn max_feasible_u_turns(max_bumps: usize, r: f64, segment_length_um: f64) -> usize {
    let mut max_feasible_u_turns = 0usize;
    for visual_bumps in 1..=max_bumps.div_ceil(2) {
        let Some(model) = MeanderTurnModel::from_visual_bumps(visual_bumps) else {
            continue;
        };
        if model.insertion_width_um(r) <= segment_length_um + EPS {
            max_feasible_u_turns = model.u_turns;
        }
    }
    max_feasible_u_turns
}

/// Plan the comb on a horizontal or vertical `segment`: on `config.side`,
/// beginning at the segment's start, inside `available_box`, adding exactly
/// the requested length. What is left of the segment after the comb stays
/// straight.
pub fn plan_fill_box_multi_bump_meander(
    segment: StraightSegment,
    available_box: MeanderBox,
    config: &AnalyticMeanderConfig,
) -> Result<AnalyticMeanderPlan, MeanderPlanningError> {
    validate_fill_box_inputs(segment, available_box, config)?;
    let (orientation, segment_length_um) = orientation_and_length(segment)?;
    let r = config.min_bend_radius_um;
    let depth = side_capacity_um(segment, orientation, available_box, config.side)
        .min(config.max_meander_height_um);
    if depth + EPS < min_comb_amplitude_um(r, config.min_straight_um) {
        return Err(MeanderPlanningError::AvailableBoxTooSmall);
    }
    if segment_length_um + EPS < 2.0 * r {
        return Err(MeanderPlanningError::AvailableBoxTooSmall);
    }
    let max_feasible_u_turns = max_feasible_u_turns(config.max_bumps, r, segment_length_um);
    if max_feasible_u_turns == 0 {
        return Err(MeanderPlanningError::MaxBumpsTooSmall);
    }
    let footprint = plan_fill_box_multi_bump_footprint(
        config.requested_extra_length_um,
        config.min_bend_radius_um,
        config.min_straight_um,
        max_feasible_u_turns,
        depth,
    )?;
    if footprint.insertion_width_um - EPS > segment_length_um {
        return Err(MeanderPlanningError::AvailableBoxTooSmall);
    }

    let mut path = LocalPath {
        points: Vec::new(),
        segment,
        orientation,
        side: config.side,
    };
    let leg_point_indices = path.comb(
        r,
        footprint.amplitude_um,
        footprint.u_turns,
        footprint.insertion_width_um,
    )?;
    path.line_to(segment_length_um, 0.0);
    let centerline = path.points;
    for p in centerline.iter().copied() {
        if !point_in_box(p, available_box) {
            return Err(MeanderPlanningError::AvailableBoxTooSmall);
        }
    }
    let inserted_extra = footprint.inserted_extra_length_um;
    if (inserted_extra - config.requested_extra_length_um).abs() > 1.0e-6 {
        return Err(MeanderPlanningError::RequestedExtraLengthDoesNotFit);
    }
    Ok(AnalyticMeanderPlan {
        centerline,
        inserted_extra_length_um: inserted_extra,
        bumps: footprint.u_turns,
        visual_bumps: footprint.visual_bumps,
        u_turns: footprint.u_turns,
        quarter_turns: footprint.quarter_turns,
        side: config.side,
        leg_point_indices,
    })
}

/// Plan a meander on `segment` in the configured mode. `FillBoxMultiBump`
/// is the only mode, so this is `plan_fill_box_multi_bump_meander`.
pub fn plan_analytic_meander(
    segment: StraightSegment,
    available_box: MeanderBox,
    config: &AnalyticMeanderConfig,
) -> Result<AnalyticMeanderPlan, MeanderPlanningError> {
    let _ = config.mode;
    plan_fill_box_multi_bump_meander(segment, available_box, config)
}

#[cfg(test)]
mod analytic_tests {
    use super::*;

    fn assert_plan_basics(plan: &AnalyticMeanderPlan, seg: StraightSegment, b: MeanderBox) {
        assert!(!plan.centerline.is_empty());
        let first = plan.centerline.first().copied().unwrap();
        let last = plan.centerline.last().copied().unwrap();
        assert!((first.x_um - seg.start.x_um).abs() < 1.0e-6);
        assert!((first.y_um - seg.start.y_um).abs() < 1.0e-6);
        assert!((last.x_um - seg.end.x_um).abs() < 1.0e-6);
        assert!((last.y_um - seg.end.y_um).abs() < 1.0e-6);
        for p in &plan.centerline {
            assert!(point_in_box(*p, b));
        }
        let base_len = ((seg.end.x_um - seg.start.x_um).powi(2)
            + (seg.end.y_um - seg.start.y_um).powi(2))
        .sqrt();
        let planned_len = centerline_length(&plan.centerline);
        assert!(plan.inserted_extra_length_um > 0.0);
        assert!(planned_len > base_len);
    }

    #[test]
    fn analytic_meander_horizontal_success() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 200.0,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: -10.0,
            max_x_um: 210.0,
            min_y_um: -5.0,
            max_y_um: 80.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 100.0,
            min_bend_radius_um: 5.0,
            min_straight_um: 2.0,
            max_bumps: 8,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let plan = plan_analytic_meander(seg, b, &cfg).expect("plan should succeed");
        assert_plan_basics(&plan, seg, b);
    }

    #[test]
    fn analytic_meander_vertical_success() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 50.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 50.0,
                y_um: 180.0,
            },
        };
        let b = MeanderBox {
            min_x_um: -20.0,
            max_x_um: 90.0,
            min_y_um: -10.0,
            max_y_um: 200.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 80.0,
            min_bend_radius_um: 4.0,
            min_straight_um: 2.0,
            max_bumps: 6,
            max_meander_height_um: 20.0,
            side: MeanderSide::Right,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let plan = plan_analytic_meander(seg, b, &cfg).expect("plan should succeed");
        assert_plan_basics(&plan, seg, b);
    }

    #[test]
    fn analytic_meander_accepts_exact_width_with_roundoff() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 45.0 - 5.0e-10,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 45.0,
            min_y_um: -25.0,
            max_y_um: 0.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 60.0,
            min_bend_radius_um: 5.0,
            min_straight_um: 1.0,
            max_bumps: 7,
            max_meander_height_um: 80.0,
            side: MeanderSide::Right,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let plan = plan_analytic_meander(seg, b, &cfg).expect("plan should succeed");
        assert_eq!(plan.bumps, 3);
        assert_eq!(plan.visual_bumps, 2);
        assert_eq!(plan.u_turns, 3);
        assert_eq!(plan.quarter_turns, 8);
        assert!((plan.inserted_extra_length_um - 60.0).abs() <= 1.0e-6);
    }

    #[test]
    fn analytic_meander_requested_extra_too_large() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 80.0,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 80.0,
            min_y_um: -2.0,
            max_y_um: 20.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 500.0,
            min_bend_radius_um: 3.0,
            min_straight_um: 2.0,
            max_bumps: 4,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let err = plan_analytic_meander(seg, b, &cfg).unwrap_err();
        assert!(matches!(
            err,
            MeanderPlanningError::RequestedExtraLengthDoesNotFit
                | MeanderPlanningError::AvailableBoxTooSmall
        ));
    }

    #[test]
    fn analytic_meander_diagonal_unsupported() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 100.0,
                y_um: 100.0,
            },
        };
        let b = MeanderBox {
            min_x_um: -10.0,
            max_x_um: 110.0,
            min_y_um: -10.0,
            max_y_um: 110.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 20.0,
            min_bend_radius_um: 2.0,
            min_straight_um: 1.0,
            max_bumps: 2,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let err = plan_analytic_meander(seg, b, &cfg).unwrap_err();
        assert_eq!(err, MeanderPlanningError::UnsupportedSegmentOrientation);
    }

    #[test]
    fn analytic_meander_invalid_inputs() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 100.0,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: -5.0,
            max_x_um: 105.0,
            min_y_um: -5.0,
            max_y_um: 50.0,
        };

        let bad_radius = AnalyticMeanderConfig {
            requested_extra_length_um: 20.0,
            min_bend_radius_um: 0.0,
            min_straight_um: 1.0,
            max_bumps: 2,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let err = plan_analytic_meander(seg, b, &bad_radius).unwrap_err();
        assert_eq!(err, MeanderPlanningError::NonPositiveBendRadius);

        let bad_extra = AnalyticMeanderConfig {
            requested_extra_length_um: 0.0,
            min_bend_radius_um: 2.0,
            min_straight_um: 1.0,
            max_bumps: 2,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let err = plan_analytic_meander(seg, b, &bad_extra).unwrap_err();
        assert_eq!(err, MeanderPlanningError::NonPositiveRequestedExtraLength);
    }

    #[test]
    fn fill_box_multi_bump_produces_multiple_bumps() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 220.0,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 220.0,
            min_y_um: -1.0,
            max_y_um: 30.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 20.0,
            min_bend_radius_um: 2.0,
            min_straight_um: 1.0,
            max_bumps: 20,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let plan = plan_analytic_meander(seg, b, &cfg).unwrap();
        assert!(plan.bumps >= 1);
        assert!((plan.inserted_extra_length_um - cfg.requested_extra_length_um).abs() <= 1.0e-6);
        assert_centerline_adds_the_booked_extra(&plan, &cfg);
    }

    /// The booked extra length must be what the planned centerline physically
    /// adds over the straight run it replaces (its endpoints lie on that run).
    fn assert_centerline_adds_the_booked_extra(
        plan: &AnalyticMeanderPlan,
        cfg: &AnalyticMeanderConfig,
    ) {
        let pts = &plan.centerline;
        let polyline: f64 = pts
            .windows(2)
            .map(|w| ((w[1].x_um - w[0].x_um).powi(2) + (w[1].y_um - w[0].y_um).powi(2)).sqrt())
            .sum();
        let first = pts.first().unwrap();
        let last = pts.last().unwrap();
        let replaced = ((last.x_um - first.x_um).powi(2) + (last.y_um - first.y_um).powi(2)).sqrt();
        let realized_extra = polyline - replaced;
        // The model books the sampled arc length, so this is exact up to
        // floating point.
        let chord_slack = 1.0e-6;
        assert!(
            (realized_extra - plan.inserted_extra_length_um).abs() <= chord_slack,
            "realized extra {realized_extra} vs booked {} (requested {})",
            plan.inserted_extra_length_um,
            cfg.requested_extra_length_um
        );
    }

    #[test]
    fn fill_box_multi_bump_centerline_length_matches_for_many_bump_counts() {
        for (requested, height) in [(8.0, 8.0), (20.0, 12.0), (80.0, 12.0), (300.0, 30.0)] {
            let seg = StraightSegment {
                start: PhysicalPoint {
                    x_um: 0.0,
                    y_um: 0.0,
                },
                end: PhysicalPoint {
                    x_um: 400.0,
                    y_um: 0.0,
                },
            };
            let b = MeanderBox {
                min_x_um: 0.0,
                max_x_um: 400.0,
                min_y_um: -1.0,
                max_y_um: 40.0,
            };
            let cfg = AnalyticMeanderConfig {
                requested_extra_length_um: requested,
                min_bend_radius_um: 2.0,
                min_straight_um: 1.0,
                max_bumps: 60,
                max_meander_height_um: height,
                side: MeanderSide::Left,
                mode: MeanderPlanningMode::FillBoxMultiBump,
            };
            let plan = plan_analytic_meander(seg, b, &cfg).unwrap();
            assert_centerline_adds_the_booked_extra(&plan, &cfg);
        }
    }

    #[test]
    fn fill_box_multi_bump_count_monotonic_with_depth() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 220.0,
                y_um: 0.0,
            },
        };
        let shallow = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 220.0,
            min_y_um: -1.0,
            max_y_um: 16.0,
        };
        let deep = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 220.0,
            min_y_um: -1.0,
            max_y_um: 30.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 10.0,
            min_bend_radius_um: 2.0,
            min_straight_um: 1.0,
            max_bumps: 20,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let p1 = plan_analytic_meander(seg, shallow, &cfg).unwrap();
        let p2 = plan_analytic_meander(seg, deep, &cfg).unwrap();
        assert!(p2.bumps >= p1.bumps);
    }

    /// A comb of `u_turns` U-turns at radius 2 and amplitude 12 on a
    /// segment of 60 um from (5, 7) in the given direction.
    fn comb_plan(
        u_turns: usize,
        direction: (f64, f64),
        side: MeanderSide,
    ) -> (AnalyticMeanderPlan, StraightSegment) {
        let (r, amplitude) = (2.0, 12.0);
        let model = MeanderTurnModel::from_u_turns(u_turns).unwrap();
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 5.0,
                y_um: 7.0,
            },
            end: PhysicalPoint {
                x_um: 5.0 + 60.0 * direction.0,
                y_um: 7.0 + 60.0 * direction.1,
            },
        };
        let b = MeanderBox {
            min_x_um: -100.0,
            max_x_um: 100.0,
            min_y_um: -100.0,
            max_y_um: 100.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: model.inserted_extra_length_um(r, amplitude),
            min_bend_radius_um: r,
            min_straight_um: 1.0,
            max_bumps: 9,
            // a comb of fewer U-turns would need more than this
            max_meander_height_um: amplitude + 0.5,
            side,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let plan = plan_analytic_meander(seg, b, &cfg).expect("the comb plans");
        assert_eq!(plan.u_turns, u_turns);
        (plan, seg)
    }

    #[test]
    fn leg_point_indices_name_the_two_ends_of_every_leg() {
        let (r, amplitude) = (2.0, 12.0);
        let directions = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];
        for u_turns in [1usize, 3, 9] {
            for direction in directions {
                for side in [MeanderSide::Left, MeanderSide::Right] {
                    let (plan, seg) = comb_plan(u_turns, direction, side);
                    let pts = &plan.centerline;
                    // towards the comb's side: the direction turned left or right
                    let away = match side {
                        MeanderSide::Left => (-direction.1, direction.0),
                        MeanderSide::Right => (direction.1, -direction.0),
                    };
                    let along = |p: PhysicalPoint| {
                        (p.x_um - seg.start.x_um) * direction.0
                            + (p.y_um - seg.start.y_um) * direction.1
                    };
                    let off = |p: PhysicalPoint| {
                        (p.x_um - seg.start.x_um) * away.0 + (p.y_um - seg.start.y_um) * away.1
                    };
                    assert_eq!(plan.leg_point_indices.len(), u_turns + 1);
                    let mut previous_second = 0usize;
                    for (number, &(first, second)) in plan.leg_point_indices.iter().enumerate() {
                        let case =
                            format!("{u_turns} U-turns, {direction:?}, {side:?}, leg {number}");
                        assert_eq!(second, first + 1, "{case}: a leg is one piece");
                        assert!(first > previous_second, "{case}: legs follow each other");
                        previous_second = second;
                        let (a, b) = (pts[first], pts[second]);
                        // on the line at 2r, 4r, ... along the segment
                        let station = 2.0 * r * (number as f64 + 1.0);
                        assert!((along(a) - station).abs() < 1.0e-9, "{case}");
                        assert!((along(b) - station).abs() < 1.0e-9, "{case}");
                        // from r above the segment to r below the far side, or back
                        let (near, far) = (r, amplitude - r);
                        let (from, to) = if number % 2 == 0 {
                            (near, far)
                        } else {
                            (far, near)
                        };
                        assert!((off(a) - from).abs() < 1.0e-9, "{case}: {}", off(a));
                        assert!((off(b) - to).abs() < 1.0e-9, "{case}: {}", off(b));
                        // the pieces before and after are chords of arcs: they
                        // leave the leg's line
                        assert!((along(pts[first - 1]) - station).abs() > 1.0e-6, "{case}");
                        assert!((along(pts[second + 1]) - station).abs() > 1.0e-6, "{case}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_leg_of_no_length_names_one_point_twice() {
        let (r, u_turns) = (2.0, 3usize);
        let model = MeanderTurnModel::from_u_turns(u_turns).unwrap();
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 60.0,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 60.0,
            min_y_um: 0.0,
            max_y_um: 10.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: model.inserted_extra_length_um(r, 2.0 * r),
            min_bend_radius_um: r,
            min_straight_um: 0.0,
            max_bumps: 3,
            max_meander_height_um: 2.0 * r,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let plan = plan_analytic_meander(seg, b, &cfg).expect("the comb plans");
        assert_eq!(plan.u_turns, u_turns);
        assert_eq!(plan.leg_point_indices.len(), u_turns + 1);
        for &(first, second) in &plan.leg_point_indices {
            assert_eq!(first, second);
            let p = plan.centerline[first];
            assert!((p.y_um - r).abs() < 1.0e-9);
        }
    }

    #[test]
    fn the_smallest_comb_is_the_comb_of_one_excursion() {
        assert_eq!(
            Some(MeanderTurnModel::smallest()),
            MeanderTurnModel::from_visual_bumps(1)
        );
        assert_eq!(min_comb_amplitude_um(10.0, 1.0), 21.0);
        assert_eq!(min_comb_amplitude_um(10.0, -1.0), 20.0);
    }

    #[test]
    fn bend_radius_cell_conversion_rounds_up() {
        let cells = bend_radius_cells_from_min_radius(5.1, 1.0).unwrap();
        assert_eq!(cells, 6);
        let actual = actual_bend_radius_um_from_cells(cells, 1.0).unwrap();
        assert_eq!(actual, 6.0);
    }

    #[test]
    fn fill_box_multi_bump_fails_if_requested_extra_too_large() {
        let seg = StraightSegment {
            start: PhysicalPoint {
                x_um: 0.0,
                y_um: 0.0,
            },
            end: PhysicalPoint {
                x_um: 80.0,
                y_um: 0.0,
            },
        };
        let b = MeanderBox {
            min_x_um: 0.0,
            max_x_um: 80.0,
            min_y_um: 0.0,
            max_y_um: 12.0,
        };
        let cfg = AnalyticMeanderConfig {
            requested_extra_length_um: 500.0,
            min_bend_radius_um: 2.0,
            min_straight_um: 1.0,
            max_bumps: 20,
            max_meander_height_um: 20.0,
            side: MeanderSide::Left,
            mode: MeanderPlanningMode::FillBoxMultiBump,
        };
        let err = plan_analytic_meander(seg, b, &cfg).unwrap_err();
        assert_eq!(err, MeanderPlanningError::RequestedExtraLengthDoesNotFit);
    }
}

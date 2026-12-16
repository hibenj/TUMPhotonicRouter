//! The second try of the grid-to-port endpoint correction.
//!
//! The first chain
//! (`route_to_port_corrected_centerline_with_options_and_collision_check`)
//! takes up the offset between a route's end on the grid and its port with
//! the runs of the route's straight primitives. A route that has no such
//! run in the direction it needs (two turns back to back between two ports
//! that face each other, for one) fails there. The second try reads every
//! straight piece of the replayed route: the runs of straight primitives,
//! the straight lead and tail inside a turn, and the joint of two
//! primitives where no straight piece lies, which is a piece of length
//! zero that can get longer (a dogleg). It changes the lengths of pieces
//! only: every bend is moved as it is, without turning, so the bends keep
//! their radius and the line stays tangent at every joint. Both ends are
//! solved together, so a piece that one end shortens and the other
//! lengthens is judged by its sum.
//!
//! No second try is taken for a replayed route that has a kink, a point
//! where it turns more than a bend of its primitives does when it is
//! drawn as chords, or for a port that lies more than
//! [`MAX_OFFSET_CELLS`] cells from its end of the route. A line of the
//! second try is returned only when it ends on the ports with its tangent
//! along their headings, turns nowhere more sharply than the replayed
//! route, does not cross itself, stays in the chip and is free
//! ([`SecondTryLimits`]). The engine takes the second try only after the
//! first chain has failed for want of a straight piece
//! (`engine/endpoint_correction.rs`).

use std::fmt;

use super::{
    add, angle_to_unit_vector, arc_samples_per_90_deg, cross, distance, dot, length,
    push_physical_if_different, route_to_primitive_centerline_with_runs, scale,
    segment_is_aligned_with_dir, sub, validate_corrected_endpoint_candidate, GeometryGridSpec, EPS,
};
use crate::primitives::{PrimitiveGeometry, PrimitiveLibrary};
use crate::search::state::{RouteResult, State};

/// How many straight pieces, counted from an end of the route, may take up
/// the offset of that end.
const PIECES_PER_END: usize = 4;
/// How far, in cells, a port may lie from its end of the route for the
/// second try to take up the offset. A route ends on the centre of the
/// cell in front of its port's cell, so a port lies at most one and a half
/// cells from it along the heading and about half a cell beside it (1.55
/// cells at most over the 54 ends of the cases of issue 213). An offset
/// beyond two cells is no offset between the grid and a port, and the
/// second try does not stretch a route to it.
pub const MAX_OFFSET_CELLS: f64 = 2.0;
/// Two piece directions closer to parallel than this sine are not used as
/// a pair.
const MIN_PAIR_SINE: f64 = 0.1;
/// By how much (rad) a vertex of the corrected line may turn more than the
/// sharpest vertex of the replayed line: rounding only.
const TURN_TOLERANCE_RAD: f64 = 1.0e-9;

/// A check of a line (um) that is true when the line is free.
pub type LineIsFree<'a> = dyn Fn(&[(f64, f64)]) -> bool + 'a;

/// What a line of the second try must keep besides its own shape.
pub struct SecondTryLimits<'a> {
    /// The box the chip gives the routes (um): `x_min, y_min, x_max, y_max`.
    pub chip_box_um: (f64, f64, f64, f64),
    /// How far beyond the box a point of the line may lie (um).
    pub chip_tolerance_um: f64,
    /// Whether a line is free: off the obstacles and off the other nets.
    pub is_free: &'a LineIsFree<'a>,
}

/// Why the second try of the endpoint correction gave no line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SecondTryRefusal {
    /// The caller does not know the chip, so no line can be checked
    /// against it.
    ChipNotKnown,
    /// The route cannot be replayed from its primitives.
    RouteNotReplayed,
    /// The replayed route turns more at a point than a bend of its
    /// primitives does when it is drawn as chords: it has a kink, and a
    /// line made from it would have it too.
    RouteHasKink,
    /// A port lies more than [`MAX_OFFSET_CELLS`] cells from its end of
    /// the route.
    PortTooFar,
    /// No choice among the `PIECES_PER_END` straight pieces nearest to
    /// each end gives a line: the pieces of every choice do not span an
    /// offset, or one of them would get shorter than zero, or the line
    /// does not leave or reach a port along its heading. Pieces farther
    /// from the ends are not tried.
    NearestPiecesGiveNoLine,
    /// The nearest choice of pieces gives a line that turns more sharply
    /// at a point than the replayed route does anywhere.
    BendsMoreSharply,
    /// The nearest choice of pieces gives a line that crosses or touches
    /// itself.
    CrossesItself,
    /// The nearest choice of pieces gives a line that leaves the chip.
    LeavesChip,
    /// The nearest choice of pieces gives a line that is not free.
    NotFree,
}

impl fmt::Display for SecondTryRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SecondTryRefusal::ChipNotKnown => write!(f, "the chip is not known to the kernel"),
            SecondTryRefusal::RouteNotReplayed => write!(f, "the route cannot be replayed"),
            SecondTryRefusal::RouteHasKink => write!(
                f,
                "the route on the grid has a kink that no bend of its primitives has"
            ),
            SecondTryRefusal::PortTooFar => write!(
                f,
                "a port lies more than {MAX_OFFSET_CELLS} cells from its end of the route"
            ),
            SecondTryRefusal::NearestPiecesGiveNoLine => write!(
                f,
                "none of the {PIECES_PER_END} straight pieces nearest to each end gives a line \
                 that takes it up"
            ),
            SecondTryRefusal::BendsMoreSharply => write!(
                f,
                "its line would bend more sharply than the turns of the route"
            ),
            SecondTryRefusal::CrossesItself => write!(f, "its line would cross itself"),
            SecondTryRefusal::LeavesChip => write!(f, "its line would leave the chip"),
            SecondTryRefusal::NotFree => write!(f, "its line would not be free"),
        }
    }
}

/// A straight piece of a replayed route, by the indices of the points it
/// runs between: a run of straight primitives or the straight lead or tail
/// of a turn. With `first == last` it is a joint: the point between two
/// primitives where no straight piece lies (two turns back to back, a turn
/// at an end of the route), a piece of length zero along the heading
/// there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Piece {
    first: usize,
    last: usize,
    angle: u8,
}

impl Piece {
    fn is_joint(&self) -> bool {
        self.first == self.last
    }

    fn direction(&self) -> (f64, f64) {
        angle_to_unit_vector(self.angle)
    }

    fn length(&self, line: &[(f64, f64)]) -> f64 {
        distance(line[self.first], line[self.last])
    }
}

/// A way to take up the offset of one end: the changes of length (um) of
/// at most two pieces, each by its index.
type Way = Vec<(usize, f64)>;

/// What the second try reads of the replay of a route.
struct Replayed<'a> {
    /// The replayed centerline (um).
    line: &'a [(f64, f64)],
    /// Per primitive, the index of the point of `line` it ends on.
    primitive_ends: &'a [usize],
    /// The largest turn (rad) at one point that a bend of the route's
    /// primitives has when it is drawn as chords.
    chord_step_rad: f64,
    /// The edge of a cell (um).
    cell_um: f64,
}

/// The port-corrected centerline of a route whose first chain of the
/// endpoint correction failed, or why there is none (see the module).
/// `None` for a port leaves that end where the route has it.
pub fn route_to_port_corrected_centerline_second_try(
    route: &RouteResult,
    primitives: &PrimitiveLibrary,
    grid: &GeometryGridSpec,
    source_port_um: Option<(f64, f64)>,
    target_port_um: Option<(f64, f64)>,
    limits: &SecondTryLimits<'_>,
) -> Result<Vec<(f64, f64)>, SecondTryRefusal> {
    let replay = route_to_primitive_centerline_with_runs(route, primitives, grid)
        .map_err(|_| SecondTryRefusal::RouteNotReplayed)?;
    let replayed = Replayed {
        line: &replay.centerline,
        primitive_ends: &replay.primitive_ends,
        chord_step_rad: largest_chord_step_rad(route, primitives),
        cell_um: grid.grid_size_um,
    };
    corrected_from_replay(&replayed, route, source_port_um, target_port_um, limits)
}

/// The largest turn (rad) at one point of a bend of the route when the
/// replay draws it as chords: a quarter turn over the fewest chords the
/// replay gives one (`arc_samples_per_90_deg` of the bend's radius; the
/// replay rounds the number of chords up, never down). 0 for a route
/// without a bend.
fn largest_chord_step_rad(route: &RouteResult, primitives: &PrimitiveLibrary) -> f64 {
    route
        .primitives
        .iter()
        .zip(&route.states)
        .filter_map(|(id, state)| {
            primitives
                .get_primitives_for_angle(state.angle)
                .iter()
                .find(|primitive| primitive.id == *id)
        })
        .filter_map(|primitive| match primitive.geometry {
            PrimitiveGeometry::Bend { radius_um, .. } => {
                Some(std::f64::consts::FRAC_PI_2 / arc_samples_per_90_deg(radius_um) as f64)
            }
            PrimitiveGeometry::Straight { .. } => None,
        })
        .fold(0.0, f64::max)
}

/// The second try on a replayed route (see the module).
fn corrected_from_replay(
    replayed: &Replayed<'_>,
    route: &RouteResult,
    source_port_um: Option<(f64, f64)>,
    target_port_um: Option<(f64, f64)>,
    limits: &SecondTryLimits<'_>,
) -> Result<Vec<(f64, f64)>, SecondTryRefusal> {
    let line = replayed.line;
    let sharpest_of_route = sharpest_turn_rad(line);
    if sharpest_of_route > replayed.chord_step_rad + TURN_TOLERANCE_RAD {
        return Err(SecondTryRefusal::RouteHasKink);
    }
    let start = source_port_um.unwrap_or(line[0]);
    let end = target_port_um.unwrap_or(line[line.len() - 1]);
    let farthest_um = MAX_OFFSET_CELLS * replayed.cell_um;
    // Written so that an offset that is not a number is refused too.
    let near = |port: (f64, f64), route_end: (f64, f64)| distance(port, route_end) <= farthest_um;
    if !near(start, line[0]) || !near(end, line[line.len() - 1]) {
        return Err(SecondTryRefusal::PortTooFar);
    }
    let pieces = straight_pieces(line, replayed.primitive_ends, &route.states);
    // A piece that gets longer moves everything behind it along its
    // direction; seen from the source it moves everything before it the
    // other way. So the source offset is taken up by its negative.
    let from_source: Vec<usize> = (0..pieces.len()).take(PIECES_PER_END).collect();
    let from_target: Vec<usize> = (0..pieces.len()).rev().take(PIECES_PER_END).collect();
    let source_ways = ways_to_take_up(&pieces, &from_source, sub(line[0], start));
    let target_ways = ways_to_take_up(&pieces, &from_target, sub(end, line[line.len() - 1]));
    let mut choices: Vec<(usize, usize)> = (0..source_ways.len())
        .flat_map(|source| (0..target_ways.len()).map(move |target| (source, target)))
        .collect();
    choices.sort_by_key(|&(source, target)| (source + target, source));

    let sharpest_allowed = sharpest_of_route + TURN_TOLERANCE_RAD;
    let mut refusal = SecondTryRefusal::NearestPiecesGiveNoLine;
    for (source, target) in choices {
        let Some(lengths) =
            changed_lengths(line, &pieces, &source_ways[source], &target_ways[target])
        else {
            continue;
        };
        let Some(candidate) = line_with_lengths(line, &pieces, &lengths, start, end) else {
            continue;
        };
        if validate_corrected_endpoint_candidate(&candidate, route, source_port_um, target_port_um)
            .is_err()
        {
            continue;
        }
        match line_is_legal(&candidate, sharpest_allowed, limits) {
            Ok(()) => return Ok(candidate),
            Err(why) if refusal == SecondTryRefusal::NearestPiecesGiveNoLine => refusal = why,
            Err(_) => {}
        }
    }
    Err(refusal)
}

/// The straight pieces of a replayed line in the order of the route,
/// neighbours along one heading joined to one piece. `primitive_ends`
/// holds, per primitive, the index of the point it ends on; `states` the
/// route's states, one more than primitives.
fn straight_pieces(line: &[(f64, f64)], primitive_ends: &[usize], states: &[State]) -> Vec<Piece> {
    let mut found: Vec<Piece> = Vec::new();
    let mut first = 0;
    for (index, &last) in primitive_ends.iter().enumerate() {
        let (start_angle, end_angle) = (states[index].angle % 8, states[index + 1].angle % 8);
        let runs_along = |a: usize, angle: u8| {
            segment_is_aligned_with_dir(sub(line[a + 1], line[a]), angle_to_unit_vector(angle))
        };
        if last == first + 1 {
            if start_angle == end_angle && runs_along(first, start_angle) {
                found.push(Piece {
                    first,
                    last,
                    angle: start_angle,
                });
            }
        } else if last > first + 1 {
            if runs_along(first, start_angle) {
                found.push(Piece {
                    first,
                    last: first + 1,
                    angle: start_angle,
                });
            }
            if runs_along(last - 1, end_angle) {
                found.push(Piece {
                    first: last - 1,
                    last,
                    angle: end_angle,
                });
            }
        }
        first = last;
    }
    let mut joints: Vec<Piece> = Vec::new();
    for (index, state) in states.iter().enumerate() {
        let at = if index == 0 {
            0
        } else {
            primitive_ends[index - 1]
        };
        let angle = state.angle % 8;
        let lies_here =
            |piece: &Piece| piece.angle == angle && (piece.first == at || piece.last == at);
        if !found.iter().any(lies_here) {
            joints.push(Piece {
                first: at,
                last: at,
                angle,
            });
        }
    }
    found.extend(joints);
    found.sort_by_key(|piece| (piece.first, piece.last));
    let mut pieces: Vec<Piece> = Vec::with_capacity(found.len());
    for piece in found {
        match pieces.last_mut() {
            Some(before)
                if !before.is_joint()
                    && !piece.is_joint()
                    && before.angle == piece.angle
                    && before.last == piece.first =>
            {
                before.last = piece.last;
            }
            _ => pieces.push(piece),
        }
    }
    pieces
}

/// The ways the pieces `nearest` (indices, the nearest to the end first)
/// can take up `wanted` (um): one piece along it, or two pieces whose
/// directions span it. Nearer pieces come first; no offset gives the one
/// way that changes nothing.
fn ways_to_take_up(pieces: &[Piece], nearest: &[usize], wanted: (f64, f64)) -> Vec<Way> {
    if length(wanted) <= EPS {
        return vec![Vec::new()];
    }
    let mut ways: Vec<Way> = Vec::new();
    for (rank, &far) in nearest.iter().enumerate() {
        let far_dir = pieces[far].direction();
        if cross(wanted, far_dir).abs() <= EPS {
            ways.push(vec![(far, dot(wanted, far_dir))]);
        }
        for &near in &nearest[..rank] {
            let near_dir = pieces[near].direction();
            let sine = cross(near_dir, far_dir);
            if sine.abs() < MIN_PAIR_SINE {
                continue;
            }
            let by_near = cross(wanted, far_dir) / sine;
            let by_far = cross(near_dir, wanted) / sine;
            if by_near.abs() > EPS && by_far.abs() > EPS {
                ways.push(vec![(near, by_near), (far, by_far)]);
            }
        }
    }
    ways
}

/// The length of every piece after both ways changed it, or `None` when a
/// piece would get shorter than zero.
fn changed_lengths(
    line: &[(f64, f64)],
    pieces: &[Piece],
    source_way: &[(usize, f64)],
    target_way: &[(usize, f64)],
) -> Option<Vec<f64>> {
    let mut lengths: Vec<f64> = pieces.iter().map(|piece| piece.length(line)).collect();
    for &(piece, change) in source_way.iter().chain(target_way) {
        lengths[piece] += change;
    }
    for length in &mut lengths {
        if *length < -EPS {
            return None;
        }
        *length = length.max(0.0);
    }
    Some(lengths)
}

/// The line from `start` with every piece at its new length and every
/// other segment as it is in `line`; `None` when it does not end on `end`.
fn line_with_lengths(
    line: &[(f64, f64)],
    pieces: &[Piece],
    lengths: &[f64],
    start: (f64, f64),
    end: (f64, f64),
) -> Option<Vec<(f64, f64)>> {
    let mut factors = vec![1.0; line.len() - 1];
    let mut joints: Vec<Option<(f64, f64)>> = vec![None; line.len()];
    for (piece, &new_length) in pieces.iter().zip(lengths) {
        if piece.is_joint() {
            joints[piece.first] = Some(scale(piece.direction(), new_length));
        } else {
            let factor = new_length / piece.length(line);
            factors[piece.first..piece.last].fill(factor);
        }
    }
    let mut out = Vec::with_capacity(line.len() + pieces.len());
    out.push(start);
    let mut at = start;
    for index in 0..line.len() {
        if let Some(joint) = joints[index] {
            at = add(at, joint);
            push_physical_if_different(&mut out, at);
        }
        if index + 1 < line.len() {
            at = add(at, scale(sub(line[index + 1], line[index]), factors[index]));
            push_physical_if_different(&mut out, at);
        }
    }
    if out.len() < 2 || distance(at, end) > 1.0e-6 {
        return None;
    }
    let last = out.len() - 1;
    out[last] = end;
    Some(out)
}

/// The checks of a line of the second try, in the order of their cost.
fn line_is_legal(
    line: &[(f64, f64)],
    sharpest_allowed_rad: f64,
    limits: &SecondTryLimits<'_>,
) -> Result<(), SecondTryRefusal> {
    if sharpest_turn_rad(line) > sharpest_allowed_rad {
        return Err(SecondTryRefusal::BendsMoreSharply);
    }
    if !stays_in_box(line, limits.chip_box_um, limits.chip_tolerance_um) {
        return Err(SecondTryRefusal::LeavesChip);
    }
    if crosses_itself(line) {
        return Err(SecondTryRefusal::CrossesItself);
    }
    if !(limits.is_free)(line) {
        return Err(SecondTryRefusal::NotFree);
    }
    Ok(())
}

/// The largest angle (rad) by which the line turns at one of its points.
/// A bend is drawn as chords, so the turn at a point of a bend is the
/// angle of one chord step. The replayed route may turn no more than a
/// chord step of its bends anywhere (`largest_chord_step_rad`), and a
/// line of the second try no more than the replayed route does.
fn sharpest_turn_rad(line: &[(f64, f64)]) -> f64 {
    line.windows(3)
        .map(|w| {
            let (before, after) = (sub(w[1], w[0]), sub(w[2], w[1]));
            cross(before, after).abs().atan2(dot(before, after))
        })
        .fold(0.0, f64::max)
}

/// Whether every point lies in the box, `tolerance_um` beyond it at most.
fn stays_in_box(line: &[(f64, f64)], box_um: (f64, f64, f64, f64), tolerance_um: f64) -> bool {
    let (x_min, y_min, x_max, y_max) = box_um;
    line.iter().all(|&(x, y)| {
        x >= x_min - tolerance_um
            && x <= x_max + tolerance_um
            && y >= y_min - tolerance_um
            && y <= y_max + tolerance_um
    })
}

/// Whether two segments of the line that are not neighbours cross or
/// touch.
fn crosses_itself(line: &[(f64, f64)]) -> bool {
    let segments = line.len().saturating_sub(1);
    (0..segments).any(|i| {
        (i + 2..segments).any(|j| segments_meet(line[i], line[i + 1], line[j], line[j + 1]))
    })
}

/// Whether the segments `a`-`b` and `c`-`d` have a point in common.
fn segments_meet(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    if a.0.max(b.0) < c.0.min(d.0) - EPS
        || c.0.max(d.0) < a.0.min(b.0) - EPS
        || a.1.max(b.1) < c.1.min(d.1) - EPS
        || c.1.max(d.1) < a.1.min(b.1) - EPS
    {
        return false;
    }
    let side = |from: (f64, f64), to: (f64, f64), point: (f64, f64)| {
        let value = cross(sub(to, from), sub(point, from));
        if value.abs() <= EPS {
            0
        } else if value > 0.0 {
            1
        } else {
            -1
        }
    };
    let (c_side, d_side) = (side(a, b, c), side(a, b, d));
    let (a_side, b_side) = (side(c, d, a), side(c, d, b));
    if c_side == 0 && d_side == 0 {
        // On one line; the boxes overlap, so the segments do.
        return true;
    }
    c_side * d_side <= 0 && a_side * b_side <= 0
}

#[cfg(test)]
mod tests;

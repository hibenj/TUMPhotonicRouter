//! Tests of the second try on the smallest primitives: a grid of 1 um,
//! turns of 1 um radius.

use std::cell::Cell;

use super::*;
use crate::geometry_realization::route_to_port_corrected_centerline_with_options;
use crate::primitives::{
    create_photonic_primitive_library, PrimitiveGeometry, PrimitiveLibraryConfig,
};

/// One move of a test route.
#[derive(Clone, Copy)]
enum Move {
    /// A straight of this many cells (1 or 4).
    Straight(i32),
    /// A turn by this many steps of 45 degrees, counter-clockwise positive.
    Turn(i8),
}

const S1: Move = Move::Straight(1);
const LEFT: Move = Move::Turn(2);
const RIGHT: Move = Move::Turn(-2);

fn lib() -> PrimitiveLibrary {
    create_photonic_primitive_library(PrimitiveLibraryConfig {
        grid_size_um: 1.0,
        straight_short_cells: 1,
        straight_long_cells: 4,
        bend_radius_cells: 1,
        allow_45_degree_turns: true,
    })
}

fn grid() -> GeometryGridSpec {
    GeometryGridSpec::new(1.0, 0.0, 0.0).unwrap()
}

/// The route from cell (0, 0), heading east, that takes the moves.
fn route_of(lib: &PrimitiveLibrary, moves: &[Move]) -> RouteResult {
    route_from(lib, State::new(0, 0, 0), moves)
}

/// The route from `start` that takes the moves.
fn route_from(lib: &PrimitiveLibrary, start: State, moves: &[Move]) -> RouteResult {
    let mut state = start;
    let mut states = vec![state];
    let mut primitives = Vec::new();
    for step in moves {
        let primitive = lib
            .get_primitives_for_angle(state.angle)
            .iter()
            .find(|p| match (*step, &p.geometry) {
                (Move::Straight(cells), PrimitiveGeometry::Straight { .. }) => {
                    p.dx.abs().max(p.dy.abs()) == cells
                }
                (Move::Turn(by), PrimitiveGeometry::Bend { angle_delta, .. }) => *angle_delta == by,
                _ => false,
            })
            .expect("the library has the move");
        state = State::new(
            state.x + primitive.dx,
            state.y + primitive.dy,
            primitive.end_angle,
        );
        states.push(state);
        primitives.push(primitive.id);
    }
    RouteResult {
        states,
        primitives,
        cells: vec![],
        compressed_waypoints: vec![],
        total_length_um: 0.0,
        total_cost: 0.0,
        requested_target: state,
        reached_target: state,
        stats: Default::default(),
    }
}

fn replayed(route: &RouteResult) -> Vec<(f64, f64)> {
    route_to_primitive_centerline_with_runs(route, &lib(), &grid())
        .unwrap()
        .centerline
}

fn pieces_of(route: &RouteResult) -> Vec<Piece> {
    let replay = route_to_primitive_centerline_with_runs(route, &lib(), &grid()).unwrap();
    straight_pieces(&replay.centerline, &replay.primitive_ends, &route.states)
}

fn always_free(_line: &[(f64, f64)]) -> bool {
    true
}

/// A chip that holds every test route, and nothing in the way.
fn wide_open() -> SecondTryLimits<'static> {
    SecondTryLimits {
        chip_box_um: (-100.0, -100.0, 100.0, 100.0),
        chip_tolerance_um: 0.0,
        is_free: &always_free,
    }
}

/// The second try for ports that lie `source_by` and `target_by` (um) off
/// the ends of the replayed route.
fn second_try(
    route: &RouteResult,
    source_by: (f64, f64),
    target_by: (f64, f64),
    limits: &SecondTryLimits<'_>,
) -> Result<Vec<(f64, f64)>, SecondTryRefusal> {
    let line = replayed(route);
    route_to_port_corrected_centerline_second_try(
        route,
        &lib(),
        &grid(),
        Some(add(line[0], source_by)),
        Some(add(line[line.len() - 1], target_by)),
        limits,
    )
}

/// Whether the first chain of the correction fails for these ports, the
/// last resort of inserted geometry allowed.
fn first_chain_fails(route: &RouteResult, source_by: (f64, f64), target_by: (f64, f64)) -> bool {
    let line = replayed(route);
    route_to_port_corrected_centerline_with_options(
        route,
        &lib(),
        &grid(),
        Some(add(line[0], source_by)),
        Some(add(line[line.len() - 1], target_by)),
        true,
    )
    .is_err()
}

fn steps(line: &[(f64, f64)]) -> Vec<(f64, f64)> {
    line.windows(2).map(|w| sub(w[1], w[0])).collect()
}

/// Whether every chord of every bend of the replayed route is a step of
/// `corrected`, in the order of the route: the bends were moved as they
/// are.
fn bends_are_moved_as_they_are(route: &RouteResult, corrected: &[(f64, f64)]) -> bool {
    let line = replayed(route);
    let pieces = pieces_of(route);
    let in_a_piece = |index: usize| {
        pieces
            .iter()
            .any(|piece| piece.first <= index && index < piece.last)
    };
    let corrected_steps = steps(corrected);
    let mut next = 0;
    for (index, chord) in steps(&line).into_iter().enumerate() {
        if in_a_piece(index) {
            continue;
        }
        match (next..corrected_steps.len()).find(|&at| distance(corrected_steps[at], chord) < 1e-9)
        {
            Some(at) => next = at + 1,
            None => return false,
        }
    }
    true
}

/// The lengths of the steps of `line` that run along `angle`, in order.
fn lengths_along(line: &[(f64, f64)], angle: u8) -> Vec<f64> {
    steps(line)
        .into_iter()
        .filter(|step| segment_is_aligned_with_dir(*step, angle_to_unit_vector(angle)))
        .map(length)
        .collect()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

#[test]
fn two_turns_back_to_back_have_a_joint_between_their_runs() {
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let line = replayed(&route);
    let pieces = pieces_of(&route);

    assert_eq!(pieces.len(), 3, "{pieces:?}");
    assert_eq!(
        (pieces[0].first, pieces[0].last, pieces[0].angle),
        (0, 1, 0)
    );
    assert!(pieces[1].is_joint());
    assert_eq!(pieces[1].angle, 2);
    assert!(distance(line[pieces[1].first], (2.5, 1.5)) < 1e-9);
    assert_eq!(pieces[2].last, line.len() - 1);
    assert_eq!(pieces[2].angle, 0);
}

#[test]
fn straight_primitives_along_one_heading_are_one_piece() {
    let route = route_of(&lib(), &[S1, Move::Straight(4), S1, LEFT, S1]);
    let pieces = pieces_of(&route);

    assert_eq!(pieces.len(), 2, "{pieces:?}");
    assert_eq!(
        (pieces[0].first, pieces[0].last, pieces[0].angle),
        (0, 3, 0)
    );
    assert_eq!(pieces[1].angle, 2);
}

#[test]
fn a_shallow_turn_has_a_lead_and_a_tail() {
    // East, 45 degrees up, east again: the lead of the first turn, the
    // tail of the first with the lead of the second, the tail of the
    // second. No straight primitive at all.
    let route = route_of(&lib(), &[Move::Turn(1), Move::Turn(-1)]);
    let line = replayed(&route);
    let pieces = pieces_of(&route);

    assert_eq!(pieces.len(), 3, "{pieces:?}");
    assert_eq!(
        pieces.iter().map(|piece| piece.angle).collect::<Vec<_>>(),
        vec![0, 1, 0]
    );
    assert!(pieces.iter().all(|piece| !piece.is_joint()));
    let trim = (std::f64::consts::PI / 8.0).tan();
    assert!(close(pieces[0].length(&line), 1.0 - trim));
    assert!(close(
        pieces[1].length(&line),
        2.0 * (2.0_f64.sqrt() - trim)
    ));
    assert!(close(pieces[2].length(&line), 1.0 - trim));
}

#[test]
fn a_turn_at_an_end_of_the_route_has_a_joint_at_the_port() {
    let route = route_of(&lib(), &[LEFT, S1, RIGHT]);
    let line = replayed(&route);
    let pieces = pieces_of(&route);

    assert_eq!(pieces.len(), 3, "{pieces:?}");
    assert_eq!(
        (pieces[0].first, pieces[0].last, pieces[0].angle),
        (0, 0, 0)
    );
    assert_eq!(pieces[1].angle, 2);
    let end = line.len() - 1;
    assert_eq!(
        (pieces[2].first, pieces[2].last, pieces[2].angle),
        (end, end, 0)
    );
}

#[test]
fn the_joint_of_two_turns_opens_for_both_ends() {
    // Both ports lie beside their line, so that each end needs the joint
    // to get longer: 0.2 um for the source, 0.3 um for the target. The
    // first chain puts a dogleg there for the source and has nothing left
    // for the target.
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let (source_by, target_by) = ((0.0, -0.2), (0.0, 0.3));
    assert!(first_chain_fails(&route, source_by, target_by));

    let line = replayed(&route);
    let corrected = second_try(&route, source_by, target_by, &wide_open()).unwrap();

    assert_eq!(corrected[0], add(line[0], source_by));
    assert_eq!(
        corrected[corrected.len() - 1],
        add(line[line.len() - 1], target_by)
    );
    assert_eq!(corrected.len(), line.len() + 1);
    let upward = lengths_along(&corrected, 2);
    assert_eq!(upward.len(), 1, "{upward:?}");
    assert!(close(upward[0], 0.5));
    assert!(lengths_along(&corrected, 0)
        .iter()
        .all(|&run| close(run, 1.0)));
    assert!(bends_are_moved_as_they_are(&route, &corrected));
    assert!(close(
        sharpest_turn_rad(&corrected),
        sharpest_turn_rad(&line)
    ));
}

#[test]
fn one_end_may_shorten_the_joint_by_what_the_other_lengthens_it() {
    // The source asks the joint for 0.2 um less, the target for 0.5 um
    // more: 0.3 um together.
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let (source_by, target_by) = ((0.0, 0.2), (0.0, 0.5));
    assert!(first_chain_fails(&route, source_by, target_by));

    let corrected = second_try(&route, source_by, target_by, &wide_open()).unwrap();

    let upward = lengths_along(&corrected, 2);
    assert_eq!(upward.len(), 1, "{upward:?}");
    assert!(close(upward[0], 0.3));
    assert!(bends_are_moved_as_they_are(&route, &corrected));
}

#[test]
fn a_joint_that_both_ends_together_shorten_below_zero_is_refused() {
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);

    let refused = second_try(&route, (0.0, 0.5), (0.0, 0.2), &wide_open());

    assert_eq!(refused, Err(SecondTryRefusal::NearestPiecesGiveNoLine));
}

#[test]
fn the_runs_take_up_what_lies_along_them() {
    // The source port lies 0.4 um behind the route's start and 0.1 um
    // below it, the target port 0.25 um short of the route's end.
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);

    let corrected = second_try(&route, (-0.4, -0.1), (-0.25, 0.0), &wide_open()).unwrap();

    let eastward = lengths_along(&corrected, 0);
    assert_eq!(eastward.len(), 2, "{eastward:?}");
    assert!(close(eastward[0], 1.4));
    assert!(close(eastward[1], 0.75));
    assert!(close(lengths_along(&corrected, 2)[0], 0.1));
    assert!(bends_are_moved_as_they_are(&route, &corrected));
}

#[test]
fn a_run_cannot_get_shorter_than_zero() {
    // The target port lies 1.5 um short of the route's end; the run there
    // is 1 um, the run at the source would have to move both turns.
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);

    let corrected = second_try(&route, (0.0, 0.0), (-1.5, 0.0), &wide_open());

    // The run at the source cannot do it either: it is 1 um too.
    assert_eq!(corrected, Err(SecondTryRefusal::NearestPiecesGiveNoLine));
}

#[test]
fn the_lead_and_the_tail_of_shallow_turns_take_up_an_offset_to_either_side() {
    let route = route_of(&lib(), &[Move::Turn(1), Move::Turn(-1)]);
    let trim = (std::f64::consts::PI / 8.0).tan();
    let diagonal = 2.0 * (2.0_f64.sqrt() - trim);
    for beside in [0.3, -0.3] {
        assert!(first_chain_fails(&route, (0.0, 0.0), (0.0, beside)));

        let corrected = second_try(&route, (0.0, 0.0), (0.0, beside), &wide_open()).unwrap();

        // The diagonal piece takes the offset, the tail gives back what
        // the diagonal piece moved the end along the port's heading.
        // The piece is two steps, the tail of one turn and the lead of
        // the next; both keep their share.
        let along_diagonal = lengths_along(&corrected, 1);
        assert_eq!(along_diagonal.len(), 2, "{along_diagonal:?}");
        assert!(close(along_diagonal[0], along_diagonal[1]));
        assert!(close(
            along_diagonal.iter().sum::<f64>(),
            diagonal + beside * 2.0_f64.sqrt()
        ));
        let eastward = lengths_along(&corrected, 0);
        assert!(close(eastward[0], 1.0 - trim));
        assert!(close(eastward[1], 1.0 - trim - beside));
        assert!(bends_are_moved_as_they_are(&route, &corrected));
    }
}

#[test]
fn an_offset_larger_than_the_pieces_is_refused() {
    let route = route_of(&lib(), &[Move::Turn(1), Move::Turn(-1)]);

    let refused = second_try(&route, (0.0, 0.0), (0.0, -1.9), &wide_open());

    assert_eq!(refused, Err(SecondTryRefusal::NearestPiecesGiveNoLine));
}

#[test]
fn a_port_far_from_its_end_of_the_route_gets_no_second_try() {
    // A grid of 2 um, turns of 3 cells, and a route from cell (10, 10) to
    // cell (18, 16) with two turns back to back. A port 30.25 um beside
    // the end is no offset between the grid and a port: the joint of the
    // turns could take it up as a straight of 30 um, and must not.
    let lib = create_photonic_primitive_library(PrimitiveLibraryConfig {
        grid_size_um: 2.0,
        straight_short_cells: 1,
        straight_long_cells: 4,
        bend_radius_cells: 3,
        allow_45_degree_turns: true,
    });
    let grid = GeometryGridSpec::new(2.0, 0.0, 0.0).unwrap();
    let route = route_from(&lib, State::new(10, 10, 0), &[S1, LEFT, RIGHT, S1]);
    assert_eq!(route.states.last(), Some(&State::new(18, 16, 0)));
    let line = route_to_primitive_centerline_with_runs(&route, &lib, &grid)
        .unwrap()
        .centerline;
    let end = line[line.len() - 1];
    let to_a_port = |beside_um: f64| {
        route_to_port_corrected_centerline_second_try(
            &route,
            &lib,
            &grid,
            None,
            Some(add(end, (0.0, beside_um))),
            &wide_open(),
        )
    };

    assert_eq!(to_a_port(30.25), Err(SecondTryRefusal::PortTooFar));
    // Two cells, 4 um, are the bound.
    assert_eq!(to_a_port(4.1), Err(SecondTryRefusal::PortTooFar));
    let corrected = to_a_port(3.9).unwrap();
    assert!(close(distance(corrected[corrected.len() - 1], end), 3.9));
}

#[test]
fn a_route_with_a_kink_gets_no_second_try() {
    // Two quarter turns back to back, and the same replay with the first
    // turn as one step from its start to its end, as a turn comes out
    // when it cannot be drawn as an arc: 45 degrees at either end of the
    // step, where a turn of this radius drawn as chords has 5.
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let replay = route_to_primitive_centerline_with_runs(&route, &lib(), &grid()).unwrap();
    let (turn_starts, turn_ends) = (replay.primitive_ends[0], replay.primitive_ends[1]);
    let dropped = turn_ends - turn_starts - 1;
    let mut kinked = replay.centerline.clone();
    kinked.drain(turn_starts + 1..turn_ends);
    let mut kinked_ends = replay.primitive_ends.clone();
    kinked_ends[1..].iter_mut().for_each(|end| *end -= dropped);
    let second_try_on = |line: &[(f64, f64)], primitive_ends: &[usize]| {
        corrected_from_replay(
            &Replayed {
                line,
                primitive_ends,
                chord_step_rad: largest_chord_step_rad(&route, &lib()),
                cell_um: 1.0,
            },
            &route,
            Some(add(line[0], (0.0, -0.2))),
            Some(add(line[line.len() - 1], (0.0, 0.3))),
            &wide_open(),
        )
    };

    assert!(second_try_on(&replay.centerline, &replay.primitive_ends).is_ok());
    assert_eq!(
        second_try_on(&kinked, &kinked_ends),
        Err(SecondTryRefusal::RouteHasKink)
    );
}

#[test]
fn a_turn_at_the_port_gets_a_straight_piece_there_and_cannot_lose_one() {
    // The route ends in a turn, heading north; the port lies 0.4 um ahead.
    let route = route_of(&lib(), &[S1, LEFT]);

    let corrected = second_try(&route, (0.0, 0.0), (0.0, 0.4), &wide_open()).unwrap();
    let upward = lengths_along(&corrected, 2);
    assert_eq!(upward.len(), 1, "{upward:?}");
    assert!(close(upward[0], 0.4));
    assert!(bends_are_moved_as_they_are(&route, &corrected));

    let refused = second_try(&route, (0.0, 0.0), (0.0, -0.4), &wide_open());
    assert_eq!(refused, Err(SecondTryRefusal::NearestPiecesGiveNoLine));
}

#[test]
fn a_line_that_leaves_the_chip_is_refused() {
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let line = replayed(&route);
    let top = line[line.len() - 1].1;
    let limits = |tolerance_um: f64| SecondTryLimits {
        chip_box_um: (-100.0, -100.0, 100.0, top + 0.2),
        chip_tolerance_um: tolerance_um,
        is_free: &always_free,
    };

    let refused = second_try(&route, (0.0, -0.2), (0.0, 0.3), &limits(0.0));
    assert_eq!(refused, Err(SecondTryRefusal::LeavesChip));

    let allowed = second_try(&route, (0.0, -0.2), (0.0, 0.3), &limits(0.1));
    assert!(allowed.is_ok());
}

#[test]
fn a_line_that_is_not_free_is_refused() {
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let asked = Cell::new(0);
    let never_free = |_line: &[(f64, f64)]| {
        asked.set(asked.get() + 1);
        false
    };
    let limits = SecondTryLimits {
        is_free: &never_free,
        ..wide_open()
    };

    let refused = second_try(&route, (0.0, -0.2), (0.0, 0.3), &limits);

    assert_eq!(refused, Err(SecondTryRefusal::NotFree));
    assert!(asked.get() >= 1);
}

#[test]
fn the_next_choice_of_pieces_is_taken_when_the_nearest_is_not_free() {
    // Two joints; the one nearer to the target is tried first.
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1, LEFT, RIGHT, S1]);
    let line = replayed(&route);
    let pieces = pieces_of(&route);
    let joints: Vec<f64> = pieces
        .iter()
        .filter(|piece| piece.is_joint())
        .map(|piece| line[piece.first].0)
        .collect();
    assert_eq!(joints.len(), 2);
    let opened_at = |corrected: &[(f64, f64)]| -> f64 {
        corrected
            .windows(2)
            .find(|w| segment_is_aligned_with_dir(sub(w[1], w[0]), angle_to_unit_vector(2)))
            .map(|w| w[0].0)
            .unwrap()
    };

    let nearest = second_try(&route, (0.0, 0.0), (0.0, 0.3), &wide_open()).unwrap();
    assert!(close(opened_at(&nearest), joints[1]));

    let asked = Cell::new(0);
    let second_is_free = |_line: &[(f64, f64)]| {
        asked.set(asked.get() + 1);
        asked.get() > 1
    };
    let limits = SecondTryLimits {
        is_free: &second_is_free,
        ..wide_open()
    };
    let next = second_try(&route, (0.0, 0.0), (0.0, 0.3), &limits).unwrap();
    assert_eq!(asked.get(), 2);
    assert!(close(opened_at(&next), joints[0]));
    assert!(bends_are_moved_as_they_are(&route, &next));
}

#[test]
fn a_route_that_cannot_be_replayed_is_refused() {
    let mut route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    route.primitives.pop();

    let refused = route_to_port_corrected_centerline_second_try(
        &route,
        &lib(),
        &grid(),
        None,
        None,
        &wide_open(),
    );

    assert_eq!(refused, Err(SecondTryRefusal::RouteNotReplayed));
}

#[test]
fn an_end_without_a_port_stays_where_the_route_has_it() {
    let route = route_of(&lib(), &[S1, LEFT, RIGHT, S1]);
    let line = replayed(&route);

    let corrected = route_to_port_corrected_centerline_second_try(
        &route,
        &lib(),
        &grid(),
        None,
        Some(add(line[line.len() - 1], (0.0, 0.3))),
        &wide_open(),
    )
    .unwrap();

    assert_eq!(corrected[0], line[0]);
    assert!(close(lengths_along(&corrected, 2)[0], 0.3));
}

#[test]
fn a_kink_and_a_crossing_fail_the_checks_of_the_line() {
    let route = route_of(&lib(), &[S1, LEFT, S1]);
    let line = replayed(&route);
    let allowed = sharpest_turn_rad(&line) + TURN_TOLERANCE_RAD;
    // The sharpest turn of a replayed route is one chord step of a bend.
    let chords = crate::geometry_realization::arc_samples_per_90_deg(1.0) as f64;
    assert!(close(
        sharpest_turn_rad(&line),
        std::f64::consts::FRAC_PI_2 / chords
    ));
    assert_eq!(line_is_legal(&line, allowed, &wide_open()), Ok(()));

    let kinked = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)];
    assert_eq!(
        line_is_legal(&kinked, allowed, &wide_open()),
        Err(SecondTryRefusal::BendsMoreSharply)
    );

    let looped = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (1.0, 2.0), (1.0, -1.0)];
    assert_eq!(
        line_is_legal(&looped, std::f64::consts::PI, &wide_open()),
        Err(SecondTryRefusal::CrossesItself)
    );
}

#[test]
fn a_line_crosses_itself_where_two_far_segments_cross_touch_or_overlap() {
    let stair = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (4.0, 2.0)];
    assert!(!crosses_itself(&stair));
    let crossing = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (1.0, 2.0), (1.0, -1.0)];
    assert!(crosses_itself(&crossing));
    let touching = [(0.0, 0.0), (3.0, 0.0), (3.0, 1.0), (1.0, 1.0), (1.0, 0.0)];
    assert!(crosses_itself(&touching));
    let back_on_itself = [(0.0, 0.0), (3.0, 0.0), (3.0, 1.0), (3.0, 0.0), (1.0, 0.0)];
    assert!(crosses_itself(&back_on_itself));
    let apart = [(0.0, 0.0), (3.0, 0.0), (3.0, 1.0), (1.0, 1.0), (1.0, 0.5)];
    assert!(!crosses_itself(&apart));
}

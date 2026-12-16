"""`facing_ends` and `distance_beside_heading_um`: how two ends of a net lie (issue 213)."""

from __future__ import annotations

import math

import pytest
from photonic_router.records.grid_geometry import (
    FacingEnds,
    distance_beside_heading_um,
    facing_ends,
)

State = tuple[int, int, int]
Point = tuple[float, float]


@pytest.mark.parametrize(
    ("source", "target", "source_um", "target_um", "said"),
    [
        # east: 40 um ahead, 8 um and 4 cells beside
        ((16, 10, 0), (34, 14, 0), (10.0, 0.0), (50.0, 8.0), FacingEnds(40.0, 8.0, 4, "y")),
        # the same two ports from the other end: west, the offset is not signed
        ((34, 14, 4), (16, 10, 4), (50.0, 8.0), (10.0, 0.0), FacingEnds(40.0, 8.0, 4, "y")),
        # north: the offset lies along x
        ((5, 3, 2), (2, 20, 2), (11.0, 7.0), (4.5, 41.0), FacingEnds(34.0, 6.5, 3, "x")),
        # south, on one line
        ((5, 20, 6), (5, 3, 6), (11.0, 41.0), (11.0, 7.0), FacingEnds(34.0, 0.0, 0, "x")),
        ((16, 10, 0), (34, 14, 2), (10.0, 0.0), (50.0, 8.0), None),  # two headings
        ((16, 10, 1), (34, 28, 1), (10.0, 0.0), (50.0, 40.0), None),  # a diagonal heading
        ((16, 10, 0), (4, 14, 0), (10.0, 0.0), (-14.0, 8.0), None),  # the target lies behind
        ((16, 10, 0), (16, 14, 0), (10.0, 0.0), (10.0, 8.0), None),  # and not ahead beside it
    ],
)
def test_two_ends_face_each_other_on_one_heading_with_the_target_ahead(
    source: State, target: State, source_um: Point, target_um: Point, said: FacingEnds | None
) -> None:
    assert facing_ends(source, target, source_um, target_um) == said


@pytest.mark.parametrize(
    ("point", "on_line", "heading", "beside_um"),
    [
        ((10.0, 0.0), (13.0, 0.75), 0, 0.75),  # a port below the row of the route's first cell
        ((10.0, 0.0), (13.0, 0.75), 4, 0.75),
        ((1.0, 5.0), (0.0, 0.0), 2, 1.0),
        ((1.0, 5.0), (0.0, 0.0), 6, 1.0),
        ((1.0, 0.0), (0.0, 0.0), 1, math.sqrt(0.5)),
        ((3.0, 3.0), (0.0, 0.0), 5, 0.0),  # on the line
        ((3.0, 3.0), (0.0, 0.0), 3, math.sqrt(18.0)),
    ],
)
def test_the_distance_beside_a_heading_is_the_one_across_it(
    point: Point, on_line: Point, heading: int, beside_um: float
) -> None:
    assert distance_beside_heading_um(point, on_line, heading) == pytest.approx(beside_um)

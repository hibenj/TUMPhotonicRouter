"""`records.file_grid`: points and lengths on the grid of the written file."""

from __future__ import annotations

import itertools
import math
from types import SimpleNamespace

import pytest
from photonic_router.records.file_grid import (
    grid_length_um,
    grid_point,
    grid_points,
    layout_database_unit_um,
)

DBU_UM = 0.001


def test_a_point_goes_to_the_nearest_unit_and_a_tie_away_from_zero() -> None:
    assert grid_point((1.0004, -1.0004), DBU_UM) == (1000, -1000)
    assert grid_point((1.0006, -1.0006), DBU_UM) == (1001, -1001)
    # 0.0625 um is a float and half a unit of 0.125 um: a tie, either side of zero
    assert grid_point((0.0625, -0.0625), 0.125) == (1, -1)
    assert grid_point((0.1875, -0.1875), 0.125) == (2, -2)
    assert grid_point((0.0, 12.5), DBU_UM) == (0, 12500)


def test_points_on_one_grid_point_become_one() -> None:
    line = [(0.0, 0.0), (0.0003, -0.0004), (5.0, 0.0), (5.0004, 0.0004), (5.0, 3.0)]
    assert grid_points(line, DBU_UM) == [(0, 0), (5000, 0), (5000, 3000)]
    # a point that comes back to an earlier grid point later is kept
    assert grid_points([(0.0, 0.0), (1.0, 0.0), (0.0, 0.0)], DBU_UM) == [(0, 0), (1000, 0), (0, 0)]
    assert grid_points([], DBU_UM) == []


def test_the_length_of_a_straight_is_a_whole_number_of_units() -> None:
    line = [(0.0002, 7.0), (12.3456, 7.0), (12.3456, -3.0004)]
    assert grid_points(line, DBU_UM) == [(0, 7000), (12346, 7000), (12346, -3000)]
    assert grid_length_um(line, DBU_UM) == pytest.approx(22.346, abs=1e-12)


def test_the_length_of_a_diagonal_is_the_root_over_the_units() -> None:
    assert grid_length_um([(0.0, 0.0), (0.003, 0.004)], DBU_UM) == pytest.approx(0.005, abs=1e-15)
    # the two coordinates of a diagonal point round on their own
    line = [(0.0, 0.0), (10.0004, 10.0006)]
    assert grid_length_um(line, DBU_UM) == pytest.approx(
        math.hypot(10000, 10001) * DBU_UM, abs=1e-12
    )


def test_the_length_of_an_arc_is_the_length_of_its_rounded_chords() -> None:
    radius_um, chords = 10.0, 56
    arc = [
        (
            radius_um * math.sin(step * math.pi / 2 / chords),
            radius_um * (1 - math.cos(step * math.pi / 2 / chords)),
        )
        for step in range(chords + 1)
    ]
    on_grid = grid_points(arc, DBU_UM)
    assert len(on_grid) == chords + 1
    expected = sum(math.dist(a, b) for a, b in itertools.pairwise(on_grid)) * DBU_UM
    length = grid_length_um(arc, DBU_UM)
    assert length == pytest.approx(expected, abs=1e-12)
    # the sampled arc as computed, and the same arc on the grid: nanometres apart
    as_computed = sum(math.dist(a, b) for a, b in itertools.pairwise(arc))
    assert 0.0 < abs(length - as_computed) < 0.02


def test_the_length_of_a_line_that_is_one_grid_point_is_zero() -> None:
    assert grid_length_um([(0.0, 0.0), (0.0004, 0.0004)], DBU_UM) == 0.0


def test_the_database_unit_is_read_from_the_layout_and_never_assumed() -> None:
    assert layout_database_unit_um(SimpleNamespace(kcl=SimpleNamespace(dbu=0.005))) == 0.005
    for layout in (
        SimpleNamespace(name="bare"),
        SimpleNamespace(name="none", kcl=SimpleNamespace(dbu=None)),
        SimpleNamespace(name="zero", kcl=SimpleNamespace(dbu=0.0)),
    ):
        with pytest.raises(ValueError, match="no database unit"):
            layout_database_unit_um(layout)

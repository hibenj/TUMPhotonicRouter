"""The handoff's collinear snap: a snapped endpoint stays inside its port's dense-port opening
and off the end of another net.

Private-circuits plan, 2026-10-06: in the sender-and-receiver cut-out a
coupler sits 1 um above an MMI input whose sibling input is 2 um below it.
Snapping the MMI input onto the coupler's row put the target into the
sibling's half of the runway, which this net never opens; the route could
not reach it. The source is snapped onto the target's row instead.

Issue 243, 2027-01-02: without a dense group nothing kept the target off
the cell of the sibling input, in which another net ends; the two nets
then excluded each other for ten rounds of the repair.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from photonic_router import _rust
from photonic_router.routing.handoff import (
    EndsOfANet,
    _filter_dense_port_opening,
    _passes_the_end_of_another_net,
    _snap_nearly_collinear_states,
    _snap_same_heading_minimum_bend_offset,
)
from photonic_router.static_obstacle_builder import GridSpec

pytestmark = pytest.mark.integration


def _groups(lateral: tuple[float, float], *owners: tuple[str, float]) -> dict:
    """The owner group of each named port: the ports of one face by lateral position."""
    group = (lateral[0], lateral[1], tuple(sorted(owners, key=lambda item: item[1])))
    return {spec: group for spec, _position in owners}


def _state(owner_groups: dict | None = None) -> SimpleNamespace:
    return SimpleNamespace(
        obstacles=SimpleNamespace(
            grid=GridSpec(width=400, height=600, grid_size_um=1.0, origin=(0.0, 0.0), die_bbox=None)
        ),
        rust_backend=_rust,
        ports=SimpleNamespace(
            dense_lateral_owner_groups=owner_groups or {},
        ),
    )


def _port(x: float, y: float) -> SimpleNamespace:
    return SimpleNamespace(center=(x, y))


def _cells(*states) -> list[tuple[int, int, int]]:
    return [(int(s.x), int(s.y), int(s.angle)) for s in states]


def test_target_snaps_onto_the_source_row_without_a_dense_group():
    state = _state()
    source, target = _rust.State(163, 450, 0), _rust.State(334, 449, 0)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        state,
        source,
        target,
        _port(163.5, 450.5),
        _port(334.5, 449.5),
        EndsOfANet("gc,o1", "mmi,o1"),
    )
    assert _cells(new_source, new_target) == [(163, 450, 0), (334, 450, 0)]


def test_source_snaps_instead_when_the_target_row_belongs_to_the_sibling_input():
    # the MMI's lower input sits at y = 449.4, the upper one at 451.4: the
    # rows up to 449 are nearer to the lower input, the source row 450 is
    # the upper input's
    state = _state(_groups((0.0, -1.0), ("mmi,o1", -449.4), ("mmi,o2", -451.4)))
    source, target = _rust.State(163, 450, 0), _rust.State(334, 449, 0)
    new_source, new_target, cells = _snap_nearly_collinear_states(
        state,
        source,
        target,
        _port(163.5, 450.5),
        _port(334.5, 449.5),
        EndsOfANet("gc,o1", "mmi,o1"),
    )
    assert _cells(new_source, new_target) == [(163, 449, 0), (334, 449, 0)]
    assert cells == {(163, 450), (334, 449)}  # the original cells are still opened


def test_nothing_snaps_when_both_rows_are_owned_by_other_ports():
    state = _state(
        {
            **_groups((0.0, -1.0), ("mmi,o1", -449.4), ("mmi,o2", -451.4)),
            **_groups((0.0, -1.0), ("gc,o1", -450.9), ("gc,o2", -448.9)),
        }
    )
    source, target = _rust.State(163, 450, 0), _rust.State(334, 449, 0)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        state,
        source,
        target,
        _port(163.5, 450.5),
        _port(334.5, 449.5),
        EndsOfANet("gc,o1", "mmi,o1"),
    )
    assert _cells(new_source, new_target) == [(163, 450, 0), (334, 449, 0)]


def test_vertical_headings_snap_the_column_the_same_way():
    state = _state(_groups((-1.0, 0.0), ("mmi,o1", -199.4), ("mmi,o2", -201.4)))
    source, target = _rust.State(200, 10, 2), _rust.State(199, 300, 2)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        state,
        source,
        target,
        _port(200.5, 10.5),
        _port(199.5, 300.5),
        EndsOfANet("gc,o1", "mmi,o1"),
    )
    assert _cells(new_source, new_target) == [(199, 10, 2), (199, 300, 2)]


def test_a_cell_in_front_of_a_dense_group_belongs_to_the_nearest_port():
    # three ports of one face at y = 0.5, 4.5 and 10.5; the rows 0 to 11
    state = _state(_groups((0.0, 1.0), ("i,a", 0.5), ("i,b", 4.5), ("i,c", 10.5)))
    cells = {(0, row) for row in range(12)}

    own = {spec: _filter_dense_port_opening(state, spec, cells) for spec in ("i,a", "i,b", "i,c")}

    assert own["i,a"] == {
        (0, row) for row in (0, 1, 2)
    }  # row 2 is 2 um from both: the name decides
    assert own["i,b"] == {(0, row) for row in (3, 4, 5, 6, 7)}
    assert own["i,c"] == {(0, row) for row in (8, 9, 10, 11)}
    assert _filter_dense_port_opening(state, "other,o1", cells) == cells


def _ends(*others: tuple[tuple[int, int], str]) -> EndsOfANet:
    """The ends of the net `gc,o1` to `mmi,o1` beside other nets that end in the given cells."""
    cells: dict[tuple[int, int], frozenset[str]] = {
        (163, 450): frozenset({"gc,o1"}),
        (334, 449): frozenset({"mmi,o1"}),
    }
    for cell, port_spec in others:
        cells[cell] = cells.get(cell, frozenset()) | {port_spec}
    return EndsOfANet("gc,o1", "mmi,o1", cells)


def _snapped(ends: EndsOfANet, target_row: int = 449) -> list[tuple[int, int, int]]:
    source, target = _rust.State(163, 450, 0), _rust.State(334, target_row, 0)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        _state(), source, target, _port(163.5, 450.5), _port(334.5, target_row + 0.5), ends
    )
    return _cells(new_source, new_target)


def test_the_cell_an_end_starts_in_does_not_keep_it_from_snapping():
    assert _snapped(_ends()) == [(163, 450, 0), (334, 450, 0)]


def test_the_own_other_end_of_a_net_does_not_keep_it_from_snapping():
    # two ports that face each other a cell apart have one column: the target is
    # moved onto the cell of the source, as without any other net
    ends = EndsOfANet(
        "gc,o1", "mmi,o1", {(163, 450): frozenset({"gc,o1"}), (163, 449): frozenset({"mmi,o1"})}
    )
    source, target = _rust.State(163, 450, 0), _rust.State(163, 449, 0)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        _state(), source, target, _port(163.5, 450.5), _port(164.5, 449.5), ends
    )
    assert _cells(new_source, new_target) == [(163, 450, 0), (163, 450, 0)]


def test_vertical_headings_stay_off_the_end_of_another_net_the_same_way():
    # heading up, the target a column to the left: another net ends where it would land
    ends = EndsOfANet("gc,o1", "mmi,o1", {(200, 300): frozenset({"mmi,o2"})})
    source, target = _rust.State(200, 10, 2), _rust.State(201, 300, 2)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        _state(), source, target, _port(200.5, 10.5), _port(201.5, 300.5), ends
    )
    assert _cells(new_source, new_target) == [(201, 10, 2), (201, 300, 2)]


def test_a_move_along_two_axes_is_refused_by_name():
    ends = EndsOfANet(end_cells={(9, 9): frozenset({"other,o1"})})
    with pytest.raises(ValueError, match="along one axis"):
        _passes_the_end_of_another_net(ends, (0, 0), _rust.State(2, 1, 0))


def test_source_snaps_instead_when_another_net_ends_in_the_cell_the_target_would_take():
    # issue 243, `pair-14`: the sibling input of the MMI has the row of the coupler
    assert _snapped(_ends(((334, 450), "mmi,o2"))) == [(163, 449, 0), (334, 449, 0)]


def test_source_snaps_instead_when_the_target_would_pass_the_end_of_another_net():
    # two rows apart, and the sibling input ends on the row between them
    assert _snapped(_ends(((334, 449), "mmi,o2")), target_row=448) == [
        (163, 448, 0),
        (334, 448, 0),
    ]


def test_nothing_snaps_when_each_end_would_take_the_end_of_another_net():
    ends = _ends(((334, 450), "mmi,o2"), ((163, 449), "gc,o2"))
    assert _snapped(ends) == [(163, 450, 0), (334, 449, 0)]


def test_a_port_that_ends_elsewhere_on_the_line_keeps_nothing_from_snapping():
    # the cell counts, not the row: another net ends on the source row, further along
    assert _snapped(_ends(((300, 450), "other,o1"))) == [(163, 450, 0), (334, 450, 0)]


def _short_of_two_bends(end_cells: dict | None) -> list[tuple[int, int, int]]:
    """Two same-heading states five rows apart, where two bends of radius 3 need six."""
    state = _state()
    state.kernel = SimpleNamespace(radii=SimpleNamespace(bend_radius_cells=3))
    source, target = _rust.State(10, 20, 0), _rust.State(60, 25, 0)
    new_source, new_target, _ = _snap_same_heading_minimum_bend_offset(
        SimpleNamespace(allow_45_degree_turns=False),
        state,
        source,
        target,
        EndsOfANet(end_cells=end_cells),
    )
    return _cells(new_source, new_target)


def test_a_target_one_row_short_of_two_bends_is_moved_two_rows_out():
    assert _short_of_two_bends(None) == [(10, 20, 0), (60, 27, 0)]


@pytest.mark.parametrize("row_of_the_other_end", [26, 27])
def test_it_stays_when_it_would_take_or_pass_the_end_of_another_net(row_of_the_other_end):
    end_cells = {(60, row_of_the_other_end): frozenset({"mmi,o2"})}
    assert _short_of_two_bends(end_cells) == [(10, 20, 0), (60, 25, 0)]

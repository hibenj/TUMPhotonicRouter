"""The handoff's collinear snap: a snapped endpoint stays inside its port's dense-port opening.

Private-circuits plan, 2026-10-06: in the sender-and-receiver cut-out a
coupler sits 1 um above an MMI input whose sibling input is 2 um below it.
Snapping the MMI input onto the coupler's row put the target into the
sibling's half of the runway, which this net never opens; the route could
not reach it. The source is snapped onto the target's row instead.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from photonic_router import _rust
from photonic_router.routing.handoff import (
    _filter_dense_port_opening,
    _snap_nearly_collinear_states,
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
        state, source, target, _port(163.5, 450.5), _port(334.5, 449.5), "gc,o1", "mmi,o1"
    )
    assert _cells(new_source, new_target) == [(163, 450, 0), (334, 450, 0)]


def test_source_snaps_instead_when_the_target_row_belongs_to_the_sibling_input():
    # the MMI's lower input sits at y = 449.4, the upper one at 451.4: the
    # rows up to 449 are nearer to the lower input, the source row 450 is
    # the upper input's
    state = _state(_groups((0.0, -1.0), ("mmi,o1", -449.4), ("mmi,o2", -451.4)))
    source, target = _rust.State(163, 450, 0), _rust.State(334, 449, 0)
    new_source, new_target, cells = _snap_nearly_collinear_states(
        state, source, target, _port(163.5, 450.5), _port(334.5, 449.5), "gc,o1", "mmi,o1"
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
        state, source, target, _port(163.5, 450.5), _port(334.5, 449.5), "gc,o1", "mmi,o1"
    )
    assert _cells(new_source, new_target) == [(163, 450, 0), (334, 449, 0)]


def test_vertical_headings_snap_the_column_the_same_way():
    state = _state(_groups((-1.0, 0.0), ("mmi,o1", -199.4), ("mmi,o2", -201.4)))
    source, target = _rust.State(200, 10, 2), _rust.State(199, 300, 2)
    new_source, new_target, _ = _snap_nearly_collinear_states(
        state, source, target, _port(200.5, 10.5), _port(199.5, 300.5), "gc,o1", "mmi,o1"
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

"""Endpoints that share a grid cell get the lanes that belong to their ports.

The two inputs of a 2x2 coupler are 1.25 um apart and the grid is 2 um,
so their endpoints share a cell for most heights of the coupler. The
hand-off lets a net open only the cells that are nearest to its own port
(`_filter_dense_port_opening`); the lanes have to be given by the same
rule, or a net ends in a lane it may not open (issue 172).
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from photonic_router import _rust
from photonic_router.routing.crossing_plan_stage import _assign_lane_offsets
from photonic_router.routing.handoff import _filter_dense_port_opening
from photonic_router.static_obstacle_builder import GridSpec

pytestmark = pytest.mark.integration

_GRID_UM = 2.0
_FACE_X_UM = 100.0
#: the grid begins 20 um below y = 0, so that the face straddles y = 0 as a
#: component placed at the origin does: a rule that measured across the face
#: the wrong way round would mirror the ports onto each other there
_ORIGIN_Y_UM = -20.0
#: the row that begins at y = 0, and the column one cell in front of the face
_ROW, _COLUMN = 10, 49
_ROW_Y_UM = 0.0


def _state() -> SimpleNamespace:
    return SimpleNamespace(
        obstacles=SimpleNamespace(
            grid=GridSpec(
                width=200,
                height=200,
                grid_size_um=_GRID_UM,
                origin=(0.0, _ORIGIN_Y_UM),
                die_bbox=None,
            )
        ),
        kernel=SimpleNamespace(frame=SimpleNamespace(origin_x_um=0.0, origin_y_um=_ORIGIN_Y_UM)),
        rust_backend=_rust,
    )


def _jobs(*targets: tuple[str, float]) -> list[SimpleNamespace]:
    """One net per named port of a face that looks west, each from a source of its own."""
    return [
        SimpleNamespace(
            inst1=f"far_{index}",
            port1="o1",
            source_port=SimpleNamespace(center=(0.0, 100.0 + 10.0 * index), orientation=0.0),
            inst2=spec.split(",")[0],
            port2=spec.split(",")[1],
            target_port=SimpleNamespace(center=(_FACE_X_UM, y_um), orientation=180.0),
        )
        for index, (spec, y_um) in enumerate(targets)
    ]


def _owner_groups(*targets: tuple[str, float]) -> dict:
    """The owner group of the face as phase 4 builds it: measured across the way the ports look.

    The ports look west, so across them is down, the other way round than
    across the heading of a route that arrives at them.
    """
    owners = tuple(sorted(((spec, -y_um) for spec, y_um in targets), key=lambda item: item[1]))
    return {spec: (0.0, -1.0, owners) for spec, _y_um in targets}


def _rows(state: SimpleNamespace, targets: tuple[tuple[str, float], ...], groups: dict) -> list:
    """The row each target ends in, in the order given; None without a lane offset."""
    offsets = _assign_lane_offsets(state, _jobs(*targets), groups)
    assert all(offset[0] == 0 for offset in offsets.values())  # lanes lie across the heading
    return [
        _ROW + offsets[(spec, True)][1] if (spec, True) in offsets else None
        for spec, _y_um in targets
    ]


@pytest.mark.parametrize(
    ("height_in_cell_um", "rows"),
    [
        (0.0, [_ROW - 1, _ROW]),
        (0.25, [_ROW - 1, _ROW]),
        (0.374, [_ROW - 1, _ROW]),
        (0.376, [_ROW, _ROW + 1]),
        (0.5, [_ROW, _ROW + 1]),
        (0.74, [_ROW, _ROW + 1]),
    ],
)
def test_two_close_ports_get_the_rows_that_belong_to_them(
    height_in_cell_um: float, rows: list[int]
) -> None:
    state = _state()
    lower_y_um = _ROW_Y_UM + height_in_cell_um
    targets = (("c,o1", lower_y_um), ("c,o2", lower_y_um + 1.25))
    groups = _owner_groups(*targets)

    assert _rows(state, targets, groups) == rows

    # and the hand-off lets each net open the cell it ends in and the cells before it
    state.ports = SimpleNamespace(dense_lateral_owner_groups=groups)
    for (spec, _y_um), row in zip(targets, rows, strict=True):
        approach = {(column, row) for column in range(_COLUMN - 3, _COLUMN + 1)}
        assert _filter_dense_port_opening(state, spec, approach) == approach


@pytest.mark.parametrize(
    ("lower", "upper", "rows"),
    [
        # the row of the shared cell is 0.625 um from both ports: the name decides
        ("c,o1", "c,o2", [_ROW, _ROW + 1]),
        ("c,o4", "c,o3", [_ROW - 1, _ROW]),
    ],
)
def test_a_row_as_near_to_both_ports_goes_to_the_port_the_hand_off_gives_it_to(
    lower: str, upper: str, rows: list[int]
) -> None:
    state = _state()
    targets = ((lower, _ROW_Y_UM + 0.375), (upper, _ROW_Y_UM + 1.625))
    groups = _owner_groups(*targets)

    assert _rows(state, targets, groups) == rows

    state.ports = SimpleNamespace(dense_lateral_owner_groups=groups)
    for (spec, _y_um), row in zip(targets, rows, strict=True):
        assert _filter_dense_port_opening(state, spec, {(_COLUMN, row)}) == {(_COLUMN, row)}


def test_without_a_dense_group_the_ports_get_the_rows_nearest_to_them() -> None:
    low_in_its_cell = (("c,o1", _ROW_Y_UM + 0.1), ("c,o2", _ROW_Y_UM + 1.35))
    higher = (("c,o1", _ROW_Y_UM + 0.5), ("c,o2", _ROW_Y_UM + 1.75))

    assert _rows(_state(), low_in_its_cell, {}) == [_ROW - 1, _ROW]
    assert _rows(_state(), higher, {}) == [_ROW, _ROW + 1]


def test_ports_in_cells_of_their_own_get_no_lane_offset() -> None:
    targets = (("c,o1", _ROW_Y_UM + 1.0), ("c,o2", _ROW_Y_UM + 2.25))

    assert _rows(_state(), targets, _owner_groups(*targets)) == [None, None]


def test_three_ports_in_one_cell_get_the_run_nearest_to_them() -> None:
    # the port in the middle is nearest to no row at all, whichever run is taken
    targets = (
        ("c,o1", _ROW_Y_UM + 0.1),
        ("c,o2", _ROW_Y_UM + 0.6),
        ("c,o3", _ROW_Y_UM + 1.1),
    )

    assert _rows(_state(), targets, _owner_groups(*targets)) == [_ROW - 1, _ROW, _ROW + 1]


def test_equal_runs_begin_in_the_shared_cell_unless_the_dense_group_says_otherwise() -> None:
    # 0.375 um into the cell both runs leave a port 1.375 um from its row, and
    # the row of the shared cell is as near to one port as to the other: the
    # group gives it to the smaller name, here the upper port
    targets = (("c,o4", _ROW_Y_UM + 0.375), ("c,o3", _ROW_Y_UM + 1.625))

    assert _rows(_state(), targets, {}) == [_ROW, _ROW + 1]
    assert _rows(_state(), targets, _owner_groups(*targets)) == [_ROW - 1, _ROW]


def test_a_run_does_not_take_the_cell_of_another_endpoint() -> None:
    # the port below has the row under the shared cell to itself
    pair = (("c,o2", _ROW_Y_UM + 0.1), ("c,o3", _ROW_Y_UM + 1.35))
    with_a_port_below = (("c,o1", _ROW_Y_UM - 1.15), *pair)

    assert _rows(_state(), pair, {}) == [_ROW - 1, _ROW]
    assert _rows(_state(), with_a_port_below, {}) == [None, _ROW, _ROW + 1]


def test_a_run_does_not_leave_the_grid() -> None:
    state = _state()
    bottom_y_um = _ORIGIN_Y_UM
    targets = (("c,o1", bottom_y_um + 0.1), ("c,o2", bottom_y_um + 1.35))

    offsets = _assign_lane_offsets(state, _jobs(*targets), {})

    assert offsets == {("c,o1", True): (0, 0), ("c,o2", True): (0, 1)}


def test_sources_and_faces_that_look_up_are_spread_the_same_way() -> None:
    # two outputs that look north, far into their column: the port to the west
    # keeps the column, the one to the east gets the next one
    state = _state()
    column_x_um = 60.0
    ports = (("o3", column_x_um + 0.65), ("o4", column_x_um + 1.9))
    jobs = [
        SimpleNamespace(
            inst1="c",
            port1=name,
            source_port=SimpleNamespace(center=(x_um, 50.0), orientation=90.0),
            inst2=f"far_{name}",
            port2="o1",
            target_port=SimpleNamespace(center=(300.0, 200.0 + 10.0 * index), orientation=180.0),
        )
        for index, (name, x_um) in enumerate(ports)
    ]
    # across the way these ports look is to the west
    owners = tuple(sorted(((f"c,{name}", -x_um) for name, x_um in ports), key=lambda o: o[1]))
    groups = {spec: (-1.0, 0.0, owners) for spec, _position in owners}

    offsets = _assign_lane_offsets(state, jobs, groups)

    assert offsets == {("c,o3", False): (0, 0), ("c,o4", False): (1, 0)}

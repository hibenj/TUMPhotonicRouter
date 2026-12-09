"""The order and the rows in which one half of a dense port row gets its stubs."""

from __future__ import annotations

from typing import Any

from photonic_router.routing.route_jobs import _stagger_fanout_half

Item = tuple[str, int, Any]


class _Stubs:
    """Stands in for the stub builder: records each call and answers from a table.

    ``free_rows`` gives, per port, the anchor row a call without a target
    row reaches (``None``: the stub cannot be built). A call with a target
    row is answered with that row.
    """

    def __init__(self, free_rows: dict[str, int | None]) -> None:
        self.free_rows = free_rows
        self.calls: list[tuple[str, int | None, int, int]] = []

    def add(
        self,
        item: Item,
        lateral_sign: int,
        *,
        target_anchor_y_cell: int | None,
        initial_forward_cells: int,
        extra_final_forward_cells: int,
    ) -> tuple[int, int] | None:
        del lateral_sign
        name = item[0]
        self.calls.append(
            (name, target_anchor_y_cell, initial_forward_cells, extra_final_forward_cells)
        )
        row = self.free_rows[name] if target_anchor_y_cell is None else target_anchor_y_cell
        return None if row is None else (0, row)

    def placed(self) -> dict[str, int]:
        """The target row of the last call per port that named one."""
        return {name: row for name, row, _, _ in self.calls if row is not None}


def _items(*names: str) -> list[Item]:
    return [(name, index, None) for index, name in enumerate(names)]


def test_the_outer_ports_take_rows_one_lane_spacing_apart_from_the_innermost() -> None:
    stubs = _Stubs({"a": 100, "b": 101, "c": 102})

    _stagger_fanout_half(stubs.add, _items("a", "b", "c"), 1, 0, 11)

    assert stubs.placed() == {"b": 111, "c": 122}


def test_a_half_that_bends_downwards_counts_its_rows_downwards() -> None:
    stubs = _Stubs({"a": 100, "b": 99, "c": 98})

    _stagger_fanout_half(stubs.add, _items("a", "b", "c"), -1, 0, 11)

    assert stubs.placed() == {"b": 89, "c": 78}


def test_a_port_whose_own_stub_reaches_farther_out_keeps_that_row() -> None:
    upwards = _Stubs({"a": 100, "b": 130})
    downwards = _Stubs({"a": 100, "b": 60})

    _stagger_fanout_half(upwards.add, _items("a", "b"), 1, 0, 11)
    _stagger_fanout_half(downwards.add, _items("a", "b"), -1, 0, 11)

    assert upwards.placed() == {"b": 130}
    assert downwards.placed() == {"b": 60}


def test_a_port_whose_free_stub_cannot_be_built_is_still_tried_at_its_row() -> None:
    stubs = _Stubs({"a": 100, "b": None})

    _stagger_fanout_half(stubs.add, _items("a", "b"), 1, 0, 11)

    assert stubs.placed() == {"b": 111}


def test_the_forward_runs_are_staggered_the_first_shrinking_the_last_growing() -> None:
    stubs = _Stubs({"a": 100, "b": 101, "c": 102})

    _stagger_fanout_half(stubs.add, _items("a", "b", "c"), 1, 2, 11)

    forward_runs = {name: (first, last) for name, _, first, last in stubs.calls}
    assert forward_runs == {"a": (4, 0), "b": (2, 2), "c": (0, 4)}


def test_nothing_is_placed_for_the_outer_ports_when_the_innermost_gets_no_anchor() -> None:
    stubs = _Stubs({"a": None, "b": 101, "c": 102})

    _stagger_fanout_half(stubs.add, _items("a", "b", "c"), 1, 1, 11)

    assert [name for name, *_ in stubs.calls] == ["a"]

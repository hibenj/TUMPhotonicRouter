from __future__ import annotations

import itertools
import math
from types import SimpleNamespace
from typing import cast

import pytest
from gdsfactory.typings import Port
from photonic_router.records.file_grid import grid_length_um
from photonic_router.records.route_keys import PortRef
from photonic_router.records.route_records import (
    RouteBookkeeping,
    append_centerline_points,
    with_centerline,
)
from photonic_router.records.route_types import RoutedNetRecord, RouteJob

#: the database unit of the layouts the router writes, in um
DBU_UM = 0.001


def _job(net_id: int, net_name: str) -> RouteJob:
    return RouteJob(
        net_id=net_id,
        route_index=net_id,
        net_name=net_name,
        inst1=f"src{net_id}",
        port1="o1",
        inst2=f"dst{net_id}",
        port2="o2",
        source_port=cast(Port, cast(object, SimpleNamespace())),
        target_port=cast(Port, cast(object, SimpleNamespace())),
    )


def test_route_bookkeeping_preserves_route_order_and_edge_lengths():
    bookkeeping = RouteBookkeeping(route_order=[2, 1], diagnostics_enabled=True)

    bookkeeping.record_route(
        _job(1, "n1"),
        SimpleNamespace(total_length_um=11.5),
        [(1, 1), (2, 2)],
        route_cells={(10, 10)},
    )
    bookkeeping.record_route(
        _job(2, "n2"),
        SimpleNamespace(total_length_um=22.5),
        [(3, 3)],
        route_cells={(20, 20)},
    )

    ordered = bookkeeping.ordered_records()
    assert [record.net_name for record in ordered] == ["n2", "n1"]
    assert bookkeeping.committed_dynamic_cells() == {(10, 10), (20, 20)}
    assert bookkeeping.committed_dynamic_cells(exclude_net_id=1) == {(20, 20)}


def test_route_bookkeeping_clears_a_route():
    bookkeeping = RouteBookkeeping(route_order=[1], diagnostics_enabled=False)
    job = _job(1, "n1")
    route_obj = SimpleNamespace(total_length_um=11.5)

    bookkeeping.record_route(job, route_obj, [(1, 1)], route_cells={(10, 10)})
    assert [record.net_name for record in bookkeeping.ordered_records()] == ["n1"]

    bookkeeping.clear_route(1)
    assert bookkeeping.ordered_records() == []
    assert bookkeeping.committed_dynamic_cells() == set()


def _record(**fields: object) -> RoutedNetRecord:
    return RoutedNetRecord(
        net_name="n0",
        source=PortRef(instance="src", port="o1"),
        target=PortRef(instance="dst", port="o2"),
        route_obj=object(),
        **{"total_length_um": 42.0, **fields},
    )


def test_with_centerline_sets_the_line_and_its_length_together():
    line = [(0.0, 0.0), (3.0, 4.0), (3.0, 10.0)]

    record = with_centerline(_record(), line, DBU_UM)

    assert record.corrected_centerline_um == tuple(line)
    assert record.total_length_um == 11.0
    assert record.total_length_um == grid_length_um(record.corrected_centerline_um, DBU_UM)
    # the length from before the first line
    assert record.base_total_length_um == 42.0


def test_with_centerline_keeps_the_base_length_of_a_record_that_has_a_line():
    first = with_centerline(_record(), [(0.0, 0.0), (10.0, 0.0)], DBU_UM)

    second = with_centerline(first, [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)], DBU_UM)

    assert second.total_length_um == 15.0
    assert second.base_total_length_um == 42.0
    assert (
        with_centerline(
            _record(corrected_centerline_um=((0.0, 0.0), (1.0, 0.0))),
            [(0.0, 0.0), (2.0, 0.0)],
            DBU_UM,
        ).base_total_length_um
        is None
    )


def test_with_centerline_leaves_the_other_fields():
    record = _record(endpoint_correction_error="kept", net_id=7)

    updated = with_centerline(record, [(0.0, 0.0), (1.0, 0.0)], DBU_UM)

    assert updated.endpoint_correction_error == "kept"
    assert updated.net_id == 7
    assert updated.route_obj is record.route_obj


@pytest.mark.parametrize(
    "line",
    [
        [],
        [(0.0, 0.0)],
        [(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)],
        [(0.0, 0.0), (5.0e-10, 0.0)],
        [(0.0, 0.0), (math.nan, 0.0)],
        [(0.0, 0.0), (math.inf, 0.0)],
        # two points, and one point on the grid
        [(0.0, 0.0), (0.0004, 0.0)],
    ],
)
def test_with_centerline_refuses_what_the_kernel_refuses_and_a_line_of_one_grid_point(line):
    with pytest.raises(ValueError, match="'n0'"):
        with_centerline(_record(), line, DBU_UM)


def test_with_centerline_books_the_length_on_the_grid_of_the_file():
    """Decision 0018: the booked length is the length of the line on the
    grid, which a reader computes from the file; the points stay as given."""
    line = [(0.0, 0.0), (10.0004, 0.0), (10.0006, 5.0005), (3.0, 9.0)]

    record = with_centerline(_record(), line, DBU_UM)

    assert record.corrected_centerline_um == tuple(line)
    expected_nm = 10000 + math.hypot(1, 5001) + math.hypot(7001, 3999)
    assert record.total_length_um == pytest.approx(expected_nm * DBU_UM, abs=1e-12)
    as_computed = sum(math.dist(a, b) for a, b in itertools.pairwise(line))
    assert abs(record.total_length_um - as_computed) > 1e-4
    # another database unit, another length
    assert with_centerline(_record(), line, 0.005).total_length_um != record.total_length_um


def test_append_centerline_points_drops_a_repeated_point():
    out = [(0.0, 0.0)]

    append_centerline_points(out, [(0.0, 5.0e-10), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0)])

    assert out == [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]

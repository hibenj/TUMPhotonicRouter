from __future__ import annotations

import math
import random
from types import SimpleNamespace
from typing import cast

import pytest
from gdsfactory.typings import Port
from photonic_router.records.route_keys import PortRef
from photonic_router.records.route_records import (
    RouteBookkeeping,
    append_centerline_points,
    polyline_length_um,
    with_centerline,
)
from photonic_router.records.route_types import RoutedNetRecord, RouteJob
from photonic_router.static_obstacle_builder import load_rust_backend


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

    record = with_centerline(_record(), line)

    assert record.corrected_centerline_um == tuple(line)
    assert record.total_length_um == 11.0
    assert record.total_length_um == polyline_length_um(record.corrected_centerline_um)
    # the length from before the first line
    assert record.base_total_length_um == 42.0


def test_with_centerline_keeps_the_base_length_of_a_record_that_has_a_line():
    first = with_centerline(_record(), [(0.0, 0.0), (10.0, 0.0)])

    second = with_centerline(first, [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)])

    assert second.total_length_um == 15.0
    assert second.base_total_length_um == 42.0
    assert (
        with_centerline(
            _record(corrected_centerline_um=((0.0, 0.0), (1.0, 0.0))), [(0.0, 0.0), (2.0, 0.0)]
        ).base_total_length_um
        is None
    )


def test_with_centerline_leaves_the_other_fields():
    record = _record(endpoint_correction_error="kept", net_id=7)

    updated = with_centerline(record, [(0.0, 0.0), (1.0, 0.0)])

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
    ],
)
def test_with_centerline_refuses_what_the_kernel_refuses(line):
    with pytest.raises(ValueError, match="'n0'"):
        with_centerline(_record(), line)


def test_polyline_length_is_the_kernels_sum_to_the_last_bit():
    """`math.hypot` differs from the kernel's sqrt(dx*dx + dy*dy) in the last bit on such lines."""
    backend = load_rust_backend()
    assert backend is not None
    router = backend.PyPhotonicRouter(
        backend.GridSpec(40, 40, 1.0, 0.0, 0.0),
        backend.PrimitiveLibraryConfig(),
        backend.AStarConfig(max_iterations=10),
    )
    rng = random.Random(20261214)
    for _ in range(50):
        line = [(rng.uniform(0.0, 9000.0), rng.uniform(-900.0, 900.0)) for _ in range(200)]
        assert polyline_length_um(line) == router.centerline_length_um(line)


def test_append_centerline_points_drops_a_repeated_point():
    out = [(0.0, 0.0)]

    append_centerline_points(out, [(0.0, 5.0e-10), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0)])

    assert out == [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]

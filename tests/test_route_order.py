"""Net routing order (the guided router, S3): pure ordering rules on synthetic jobs."""

from __future__ import annotations

from typing import cast

import pytest
from photonic_router.records.route_order import (
    NET_ORDERS,
    default_net_order,
    depth_by_node_from_jobs,
    normalize_net_order,
    order_route_jobs,
)
from photonic_router.records.route_types import RouteJob


def _job(net_id: int, inst1: str, inst2: str) -> RouteJob:
    return RouteJob(
        net_id=net_id,
        route_index=net_id,
        net_name=f"n_{net_id}",
        inst1=inst1,
        port1="o1",
        inst2=inst2,
        port2="o1",
        source_port=cast(object, None),  # type: ignore[arg-type]
        target_port=cast(object, None),  # type: ignore[arg-type]
    )


# Two stages: in -> a/b (depth 0), a/b -> out1/out2 (depth 1). Declaration
# order puts the depth-1 nets first on purpose.
JOBS = [
    _job(1, "a", "out1"),
    _job(2, "b", "out2"),
    _job(3, "a", "out2"),
    _job(4, "in", "a"),
    _job(5, "in", "b"),
]


def _ids(jobs: list[RouteJob]) -> list[int]:
    return [int(job.net_id) for job in jobs]


def test_depth_by_node_counts_hops_from_true_sources():
    depths = depth_by_node_from_jobs(JOBS)
    assert depths == {"in": 0, "a": 1, "b": 1, "out1": 2, "out2": 2}


def test_the_instances_of_a_cycle_share_the_depth_after_what_feeds_it():
    jobs = [_job(0, "in", "a"), _job(1, "a", "b"), _job(2, "b", "a"), _job(3, "b", "out")]
    assert depth_by_node_from_jobs(jobs) == {"in": 0, "a": 1, "b": 1, "out": 2}


def test_a_cycle_that_nothing_feeds_has_depth_zero():
    assert depth_by_node_from_jobs([_job(0, "a", "b"), _job(1, "b", "a")]) == {"a": 0, "b": 0}
    assert depth_by_node_from_jobs([_job(0, "a", "a"), _job(1, "a", "b")]) == {"a": 0, "b": 1}


def test_the_depth_in_a_cycle_does_not_depend_on_names_or_on_the_order_of_the_nets():
    links = [("in", "a"), ("a", "b"), ("b", "c"), ("c", "a"), ("c", "out"), ("in", "side")]
    expected = {"in": 0, "a": 1, "b": 1, "c": 1, "out": 2, "side": 1}
    for renaming in (
        {},
        {"a": "z", "b": "y", "c": "x"},
        {"in": "zz", "a": "m", "out": "aa"},
    ):
        for order in (links, links[::-1], links[3:] + links[:3]):
            jobs = [
                _job(i, renaming.get(one, one), renaming.get(other, other))
                for i, (one, other) in enumerate(order)
            ]
            assert depth_by_node_from_jobs(jobs) == {
                renaming.get(name, name): depth for name, depth in expected.items()
            }


def test_the_depth_of_a_long_chain_needs_no_recursion():
    jobs = [_job(i, f"n{5000 - i}", f"n{4999 - i}") for i in range(5000)]
    assert depth_by_node_from_jobs(jobs)["n0"] == 5000


def test_topological_order_is_depth_then_declaration_order():
    ordered = order_route_jobs(
        JOBS, net_order="topological", depth_by_node=depth_by_node_from_jobs(JOBS)
    )
    assert _ids(ordered) == [4, 5, 1, 2, 3]


def test_topological_reverse_order_is_depth_then_reversed_declaration_order():
    jobs = [_job(0, "a", "b"), _job(1, "a", "c"), _job(2, "b", "d")]
    depth = {"a": 0, "b": 1, "c": 1, "d": 2}
    ordered = order_route_jobs(jobs, net_order="topological-reverse", depth_by_node=depth)
    assert [job.route_index for job in ordered] == [1, 0, 2]


def test_topological_stub_order_routes_longest_port_stub_first_within_a_layer():
    jobs = [_job(0, "a", "b"), _job(1, "a", "c"), _job(2, "a", "d")]
    depth = {"a": 0, "b": 1, "c": 1, "d": 1}
    stubs = {0: 30, 1: 10, 2: 20}
    ordered = order_route_jobs(
        jobs, net_order="topological-stub", depth_by_node=depth, stub_by_net_id=stubs
    )
    assert [job.route_index for job in ordered] == [0, 2, 1]
    with pytest.raises(ValueError, match="stub"):
        order_route_jobs(jobs, net_order="topological-stub", depth_by_node=depth)


def test_topological_span_order_routes_shortest_nets_first_within_a_layer():
    span = {4: 10, 5: 5, 1: 30, 2: 20, 3: 25}
    ordered = order_route_jobs(
        JOBS,
        net_order="topological-span",
        depth_by_node=depth_by_node_from_jobs(JOBS),
        span_by_net_id=span,
    )
    assert _ids(ordered) == [5, 4, 2, 3, 1]


def test_span_order_routes_shortest_nets_first_across_the_layers():
    # the depth-1 net 1 has the shortest span and goes first; within a span
    # the declaration order decides (nets 2 and 4)
    span = {1: 10, 2: 40, 3: 90, 4: 40, 5: 70}
    ordered = order_route_jobs(
        JOBS,
        net_order="span",
        depth_by_node=depth_by_node_from_jobs(JOBS),
        span_by_net_id=span,
    )
    assert _ids(ordered) == [1, 2, 4, 5, 3]
    layered = order_route_jobs(
        JOBS,
        net_order="topological-span",
        depth_by_node=depth_by_node_from_jobs(JOBS),
        span_by_net_id=span,
    )
    assert _ids(layered) == [4, 5, 1, 2, 3]
    with pytest.raises(ValueError, match="needs span_by_net_id"):
        order_route_jobs(JOBS, net_order="span", depth_by_node=depth_by_node_from_jobs(JOBS))


def test_plan_crossing_orders_use_planned_crossing_counts_within_a_layer():
    planned = {1: 2, 2: 0, 3: 1}  # depth-1 nets; depth-0 nets have none
    depths = depth_by_node_from_jobs(JOBS)
    desc = order_route_jobs(
        JOBS,
        net_order="plan-crossings-desc",
        depth_by_node=depths,
        planned_crossings_by_net_id=planned,
    )
    assert _ids(desc) == [4, 5, 1, 3, 2]
    asc = order_route_jobs(
        JOBS,
        net_order="plan-crossings-asc",
        depth_by_node=depths,
        planned_crossings_by_net_id=planned,
    )
    assert _ids(asc) == [4, 5, 2, 3, 1]


def test_plan_crossing_orders_tiebreak_by_declaration_order():
    depths = depth_by_node_from_jobs(JOBS)
    ordered = order_route_jobs(
        JOBS, net_order="plan-crossings-desc", depth_by_node=depths, planned_crossings_by_net_id={}
    )
    assert _ids(ordered) == [4, 5, 1, 2, 3]


def test_orders_require_their_inputs_and_reject_unknown_names():
    depths = depth_by_node_from_jobs(JOBS)
    with pytest.raises(ValueError, match="span"):
        order_route_jobs(JOBS, net_order="topological-span", depth_by_node=depths)
    with pytest.raises(ValueError, match="plan"):
        order_route_jobs(JOBS, net_order="plan-crossings-asc", depth_by_node=depths)
    with pytest.raises(ValueError, match="net_order"):
        order_route_jobs(JOBS, net_order="random", depth_by_node=depths)
    assert NET_ORDERS == (
        "topological",
        "topological-reverse",
        "topological-stub",
        "topological-span",
        "span",
        "plan-crossings-asc",
        "plan-crossings-desc",
        "plan-crossings-hybrid",
    )


def test_default_net_order_is_span_only_for_preplaced_crossing_grids() -> None:
    """The tile router routes planar stubs (shortest span first);
    `discover` and the guided router keep declaration order."""
    assert default_net_order(preplaced_crossing_grids=True) == "topological-span"
    assert default_net_order(preplaced_crossing_grids=False) == "topological"
    # the guided router: the hybrid order is its default (owner decision 2026-09-08)
    assert default_net_order(preplaced_crossing_grids=False, guided=True) == "plan-crossings-hybrid"
    assert default_net_order(preplaced_crossing_grids=True, guided=True) == "topological-span"
    assert normalize_net_order(default_net_order(preplaced_crossing_grids=True)) in NET_ORDERS


def test_hybrid_order_is_desc_in_small_layers_and_declaration_in_large_ones() -> None:
    """plan-crossings-hybrid: desc where the layer has at most
    HYBRID_DESC_MAX_LAYER_NETS nets, declaration order otherwise."""
    from photonic_router.records.route_order import HYBRID_DESC_MAX_LAYER_NETS

    big = [_job(100 + i, f"a{i}", f"b{i}") for i in range(HYBRID_DESC_MAX_LAYER_NETS + 1)]
    small = [_job(200 + i, f"c{i}", f"d{i}") for i in range(3)]
    for i, job in enumerate(big):
        object.__setattr__(job, "route_index", i)
    for i, job in enumerate(small):
        object.__setattr__(job, "route_index", 100 + i)
    jobs = big + small
    depths = {job.inst1: 0 for job in big} | {job.inst1: 1 for job in small}
    planned = {job.net_id: (job.net_id % 7) for job in jobs}
    ordered = order_route_jobs(
        jobs,
        net_order="plan-crossings-hybrid",
        depth_by_node=depths,
        planned_crossings_by_net_id=planned,
    )
    big_out = [job.net_id for job in ordered[: len(big)]]
    small_out = [job.net_id for job in ordered[len(big) :]]
    assert big_out == [job.net_id for job in big]  # declaration order kept
    assert [planned[n] for n in small_out] == sorted(
        (planned[job.net_id] for job in small), reverse=True
    )

"""What the flow says of the checked endpoint correction: a failure, a second try (issue 213)."""

from __future__ import annotations

import logging
from dataclasses import replace
from types import SimpleNamespace
from typing import Any, cast

import pytest
from photonic_router.records import fallbacks
from photonic_router.records.route_keys import PortRef
from photonic_router.records.route_records import format_port_endpoint_correction_error
from photonic_router.records.route_types import RoutedNetRecord, RouteJob
from photonic_router.routing import finalize
from photonic_router.routing.finalize import (
    _checked_correction_failure,
    _take_checked_corrections,
    _take_fanout_stub_corrections,
)
from photonic_router.routing.state import SessionState
from photonic_router.static_obstacle_builder import GridSpec

# the kernel's own words for a correction that finds no straight piece
# (`GeometryError::NoStraightPieceForPortOffset`)
_NO_STRAIGHT_PIECE = (
    "no straight piece of the route can take up the offset between the grid and the port"
)

# two straights that face each other 40 um apart, 13 um beside each other, on
# the 2 um grid of their chip: the cells of the route's ends and the ports
_GRID = GridSpec(
    width=50,
    height=37,
    grid_size_um=2.0,
    origin=(-20.0, -20.25),
    die_bbox=(0.0, -0.25, 60.0, 13.25),
)
_ROUTE = SimpleNamespace(
    states=[SimpleNamespace(x=16, y=10, angle=0), SimpleNamespace(x=34, y=16, angle=0)]
)


def _state() -> SessionState:
    return cast(
        SessionState,
        SimpleNamespace(
            fanout=SimpleNamespace(anchor_by_port_spec={}),
            obstacles=SimpleNamespace(grid=_GRID),
        ),
    )


def _job(source_um: tuple[float, float], target_um: tuple[float, float]) -> RouteJob:
    return RouteJob(
        net_id=1,
        route_index=1,
        net_name="n0",
        inst1="a",
        port1="o2",
        inst2="b",
        port2="o1",
        source_port=cast(Any, SimpleNamespace(center=source_um)),
        target_port=cast(Any, SimpleNamespace(center=target_um)),
    )


def _record() -> RoutedNetRecord:
    return RoutedNetRecord(
        net_name="n0",
        source=PortRef(instance="a", port="o2"),
        target=PortRef(instance="b", port="o1"),
        route_obj=_ROUTE,
        total_length_um=0.0,
    )


def test_the_error_of_a_record_gives_the_kernels_reason_as_it_is() -> None:
    message = format_port_endpoint_correction_error(_record(), _NO_STRAIGHT_PIECE)

    assert message.startswith(
        f"Grid-to-port endpoint correction failed for net 'n0' (a.o2 -> b.o1): {_NO_STRAIGHT_PIECE}. "
    )


def test_a_failed_checked_correction_names_the_ports_and_how_the_ends_lie() -> None:
    message = _checked_correction_failure(
        _state(), _job((10.0, 0.0), (50.0, 13.0)), _record(), _NO_STRAIGHT_PIECE
    )

    assert message == (
        "Checked grid-to-port endpoint correction skipped for net 'n0' (a,o2 -> b,o1): "
        "no straight piece of the route can take up the offset between the grid and the "
        "port. The route found on the grid passes 0.75 um beside a,o2 and 0.25 um beside "
        "b,o1; the two ports face each other 40 um apart with a sideways offset of 13 um."
    )


def test_two_ports_that_do_not_face_each_other_get_no_distance_and_offset() -> None:
    # the target lies behind the source: the route has to turn around
    message = _checked_correction_failure(
        _state(), _job((10.0, 0.0), (-30.0, 13.0)), _record(), "another reason"
    )

    assert message == (
        "Checked grid-to-port endpoint correction skipped for net 'n0' (a,o2 -> b,o1): "
        "another reason. The route found on the grid passes 0.75 um beside a,o2 and "
        "0.25 um beside b,o1."
    )


def test_a_port_without_a_centre_leaves_the_sentence_on_the_ends_out() -> None:
    job = replace(_job((10.0, 0.0), (50.0, 13.0)), target_port=cast(Any, SimpleNamespace()))

    message = _checked_correction_failure(_state(), job, _record(), "another reason")

    assert message == (
        "Checked grid-to-port endpoint correction skipped for net 'n0' (a,o2 -> b,o1): "
        "another reason."
    )


_SECOND_TRY = (
    "Endpoint correction of net {net!r}: no straight run of the route takes up the offset "
    "between the grid and the port; the second try took it up with the straight pieces "
    "inside and between the turns (fallback endpoint.pieces_inside_turns)."
)
_LINE = [(10.0, 0.0), (30.0, 0.0), (50.0, 13.0)]


def _taking_state(jobs: dict[int, RouteJob]) -> SessionState:
    """A state with one record per job, for the functions that take the kernel's corrections."""
    return cast(
        SessionState,
        SimpleNamespace(
            fanout=SimpleNamespace(anchor_by_port_spec={}),
            obstacles=SimpleNamespace(grid=_GRID),
            run=SimpleNamespace(route_jobs_by_id=jobs, collect_timing=False),
            search=SimpleNamespace(
                bookkeeping=SimpleNamespace(records_by_id={net_id: _record() for net_id in jobs})
            ),
            routed_layout=SimpleNamespace(kcl=SimpleNamespace(dbu=0.001)),
            kernel=SimpleNamespace(router=None),
        ),
    )


def test_a_second_try_the_flow_takes_is_counted_as_its_fallback_and_logged(
    caplog: pytest.LogCaptureFixture,
) -> None:
    job = _job((10.0, 0.0), (50.0, 13.0))
    state = _taking_state({1: job, 2: replace(job, net_id=2, net_name="n1"), 3: job})
    # the second try, the first chain, and a correction the kernel gave up on
    corrections = [
        {"net_id": 1, "centerline": _LINE, "second_try": True},
        {"net_id": 2, "centerline": _LINE, "second_try": False},
        {"net_id": 3, "error": f"{_NO_STRAIGHT_PIECE} (second try: its line would not be free)"},
    ]
    fallbacks.reset()

    with caplog.at_level(logging.INFO, logger="photonic_router.routing.finalize"):
        failed = _take_checked_corrections(
            state, corrections, elapsed_per_job_s=0.0, print_warnings=False
        )

    assert failed == [3]
    assert fallbacks.taken() == {"endpoint.pieces_inside_turns": 1}
    fallbacks.reset()
    assert [record.getMessage() for record in caplog.records] == [_SECOND_TRY.format(net="n0")]


def test_a_second_try_the_flow_cannot_join_to_a_stub_is_not_counted(
    caplog: pytest.LogCaptureFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    state = _taking_state({1: _job((10.0, 0.0), (50.0, 13.0))})
    context = {1: (_record(), True, False)}
    corrections = [{"net_id": 1, "centerline": _LINE, "second_try": True}]
    monkeypatch.setattr(finalize, "primitive_centerline_for_record", lambda *_, **__: _LINE)
    joined: list[tuple[tuple[float, float], ...]] = [(), tuple(_LINE)]
    monkeypatch.setattr(
        finalize, "merge_terminal_corrected_route_centerline", lambda **_: joined.pop(0)
    )
    fallbacks.reset()

    with caplog.at_level(logging.INFO, logger="photonic_router.routing.finalize"):
        not_joined = _take_fanout_stub_corrections(
            state, corrections, context, elapsed_per_job_s=0.0, print_warnings=False
        )
        counted_when_not_joined = fallbacks.taken()
        said_when_not_joined = [record.getMessage() for record in caplog.records]
        joined_now = _take_fanout_stub_corrections(
            state, corrections, context, elapsed_per_job_s=0.0, print_warnings=False
        )

    assert not_joined == [1]
    assert counted_when_not_joined == {}
    assert said_when_not_joined == []
    assert joined_now == []
    assert fallbacks.taken() == {"endpoint.pieces_inside_turns": 1}
    fallbacks.reset()
    assert [record.getMessage() for record in caplog.records] == [_SECOND_TRY.format(net="n0")]

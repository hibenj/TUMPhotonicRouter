"""A failed endpoint correction speaks of the route and its ports, not of meanders (issue 213)."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

from photonic_router.records.route_keys import PortRef
from photonic_router.records.route_records import (
    _KERNEL_NO_STRAIGHT_PIECE,
    _NO_STRAIGHT_PIECE,
    endpoint_correction_reason,
    format_port_endpoint_correction_error,
)
from photonic_router.records.route_types import RoutedNetRecord, RouteJob
from photonic_router.routing.finalize import _checked_correction_failure
from photonic_router.routing.state import SessionState
from photonic_router.static_obstacle_builder import GridSpec

REPO = Path(__file__).resolve().parents[1]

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


def test_the_kernels_words_for_no_straight_piece_are_the_ones_its_source_has() -> None:
    # the pair in `route_records.py` replaces a text of the kernel: when the
    # kernel words it otherwise, the pair replaces nothing and this fails
    source = (REPO / "crates/router-core/src/geometry_realization.rs").read_text("utf-8")
    assert f'"{_KERNEL_NO_STRAIGHT_PIECE}"' in source


def test_the_reason_no_longer_speaks_of_meanders() -> None:
    assert endpoint_correction_reason(_KERNEL_NO_STRAIGHT_PIECE) == _NO_STRAIGHT_PIECE
    assert "meander" not in _NO_STRAIGHT_PIECE
    assert endpoint_correction_reason(ValueError(_KERNEL_NO_STRAIGHT_PIECE)) == _NO_STRAIGHT_PIECE
    assert (
        endpoint_correction_reason(f"net 7: {_KERNEL_NO_STRAIGHT_PIECE}")
        == f"net 7: {_NO_STRAIGHT_PIECE}"
    )


def test_another_reason_is_given_as_it_is() -> None:
    other = "port endpoint correction would require an unsupported terminal stub"
    assert endpoint_correction_reason(other) == other


def test_the_error_of_a_record_gives_the_reason_in_the_words_of_the_correction() -> None:
    message = format_port_endpoint_correction_error(_record(), _KERNEL_NO_STRAIGHT_PIECE)

    assert message.startswith(
        f"Grid-to-port endpoint correction failed for net 'n0' (a.o2 -> b.o1): {_NO_STRAIGHT_PIECE}. "
    )
    assert "meander" not in message


def test_a_failed_checked_correction_names_the_ports_and_how_the_ends_lie() -> None:
    message = _checked_correction_failure(
        _state(), _job((10.0, 0.0), (50.0, 13.0)), _record(), _KERNEL_NO_STRAIGHT_PIECE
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

"""The kernel's room report on the Python side: booking it and saying it.

The kernel reads the room (`crates/router-core/src/meander/room.rs`): per
straight of a registered net and per side the free depth beside it, the
longest comb its own acceptance step takes there and who holds the cells
that bound them. This module names the kernel's answer (`KernelRoom`)
and books it by net (`room_report_from_kernel`). It decides nothing.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import TypedDict

from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderNetRoom,
    MeanderRoomReport,
    MeanderStripRoom,
)

_HOLDER_NAMES = {
    "fixed_obstacle": "fixed obstacle",
    "reserved_comb": "planned meander",
    "grid_edge": "grid edge",
}


class KernelRoomComb(TypedDict):
    """One comb the planner's acceptance step took; lengths in um."""

    placeable_extra_um: float
    amplitude_um: float
    u_turns: int


class KernelStripRoom(TypedDict):
    """The kernel's room on one side of one straight run."""

    run_start_index: int
    run_length_um: float
    side: str
    free_depth_um: float
    comb: KernelRoomComb | None
    comb_without_height_limit: KernelRoomComb | None
    #: (kind, registered route index or None)
    holders: list[tuple[str, int | None]]


class KernelNetRoom(TypedDict):
    """The kernel's room of one registered geometry."""

    geometry_index: int
    longest_run_um: float
    placeable_extra_um: float
    placeable_extra_without_height_limit_um: float
    strips: list[KernelStripRoom]


class KernelRoom(TypedDict):
    """What `MeanderPlanner.room` answers."""

    narrowest_comb_um: float
    shallowest_comb_depth_um: float
    smallest_comb_extra_um: float
    nets: list[KernelNetRoom]


def _strip_room(
    raw: KernelStripRoom, edge_by_route_index: Mapping[int, RoutedEdgeKey]
) -> MeanderStripRoom:
    """One strip of the kernel's answer, its holders named."""
    comb = raw["comb"]
    deep = raw["comb_without_height_limit"]
    holders: list[str] = []
    for kind, route_index in raw["holders"]:
        if kind == "route" and route_index is not None:
            edge = edge_by_route_index.get(int(route_index))
            holders.append(f"route {route_index}" if edge is None else edge.net_name)
        else:
            holders.append(_HOLDER_NAMES.get(kind, kind))
    return MeanderStripRoom(
        run_length_um=float(raw["run_length_um"]),
        side=str(raw["side"]),
        free_depth_um=float(raw["free_depth_um"]),
        placeable_extra_um=0.0 if comb is None else float(comb["placeable_extra_um"]),
        placeable_extra_without_height_limit_um=(
            0.0 if deep is None else float(deep["placeable_extra_um"])
        ),
        u_turns=0 if comb is None else int(comb["u_turns"]),
        amplitude_um=0.0 if comb is None else float(comb["amplitude_um"]),
        holders=tuple(holders),
    )


def room_report_from_kernel(
    raw: KernelRoom,
    *,
    edges: list[RoutedEdgeKey],
    edge_by_route_index: Mapping[int, RoutedEdgeKey],
    max_meander_height_um: float,
) -> MeanderRoomReport:
    """Book the kernel's answer by net.

    ``edges`` are the nets that were asked, in the order of the request;
    ``edge_by_route_index`` names the registered routes the kernel gives
    as holders.
    """
    nets = [
        MeanderNetRoom(
            edge=edge,
            longest_straight_um=float(raw_net["longest_run_um"]),
            placeable_extra_um=float(raw_net["placeable_extra_um"]),
            placeable_extra_without_height_limit_um=float(
                raw_net["placeable_extra_without_height_limit_um"]
            ),
            strips=tuple(_strip_room(strip, edge_by_route_index) for strip in raw_net["strips"]),
        )
        for edge, raw_net in zip(edges, raw["nets"], strict=True)
    ]
    return MeanderRoomReport(
        narrowest_comb_um=float(raw["narrowest_comb_um"]),
        shallowest_comb_depth_um=float(raw["shallowest_comb_depth_um"]),
        smallest_comb_extra_um=float(raw["smallest_comb_extra_um"]),
        max_meander_height_um=float(max_meander_height_um),
        nets=tuple(nets),
    )

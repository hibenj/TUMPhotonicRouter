"""The kernel's room report on the Python side: its answer checked, named and booked by net.

The kernel reads the room (`crates/router-core/src/meander/room.rs`): per
straight of a registered net and per side the free depth beside it, one
comb its own acceptance step takes there and who holds the cells that
bound them. This module names the kernel's answer (`KernelRoom`), checks
that it is the answer to what was asked, and books it by net
(`room_report_from_kernel`): a holder by its name and, when it is a net,
by the net's key too. It decides nothing.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import TypedDict

from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderNetRoom,
    MeanderRoomComb,
    MeanderRoomReport,
    MeanderStripRoom,
)

#: the names the report gives a holder that is no net; whoever reads a
#: holder (`plm/matching_failure.py`) compares with these
FIXED_OBSTACLE_HOLDER = "fixed obstacle"
PLANNED_MEANDER_HOLDER = "planned meander"
GRID_EDGE_HOLDER = "grid edge"
HEIGHT_LIMIT_HOLDER = "height limit"

#: the holder kinds of the kernel that are no route, and their names in the report
HOLDER_NAME_OF_KIND = {
    "fixed_obstacle": FIXED_OBSTACLE_HOLDER,
    "reserved_comb": PLANNED_MEANDER_HOLDER,
    "grid_edge": GRID_EDGE_HOLDER,
    "height_limit": HEIGHT_LIMIT_HOLDER,
}

#: a holder as the kernel gives it: (kind, registered route index or None)
KernelRoomHolder = tuple[str, int | None]


class KernelRoomComb(TypedDict):
    """One comb the planner's acceptance step took; lengths in um."""

    extra_um: float
    amplitude_um: float
    u_turns: int


class KernelStripRoom(TypedDict):
    """The kernel's room on one side of one straight run; points (x, y) in um."""

    run_start_um: tuple[float, float]
    run_end_um: tuple[float, float]
    run_length_um: float
    side: str
    free_depth_um: float
    free_depth_holders: list[KernelRoomHolder]
    comb: KernelRoomComb | None
    comb_holders: list[KernelRoomHolder]
    comb_without_height_limit: KernelRoomComb | None


class KernelNetRoom(TypedDict):
    """The kernel's room of one registered geometry."""

    geometry_index: int
    longest_run_um: float
    one_comb_extra_um: float
    one_comb_extra_without_height_limit_um: float
    strips: list[KernelStripRoom]


class KernelRoom(TypedDict):
    """What `MeanderPlanner.room` answers."""

    narrowest_comb_um: float
    shallowest_comb_depth_um: float
    smallest_comb_extra_um: float
    nets: list[KernelNetRoom]


def _holder_names(
    raw: Sequence[KernelRoomHolder], edge_by_route_index: Mapping[int, RoutedEdgeKey]
) -> tuple[str, ...]:
    """The holders of the kernel's answer by name.

    Raises:
        ValueError: a holder of a kind the report does not know, a route
            without an index, or a route the registration does not know.
    """
    names: list[str] = []
    for kind, route_index in raw:
        if kind == "route":
            edge = None if route_index is None else edge_by_route_index.get(int(route_index))
            if edge is None:
                raise ValueError(
                    f"the kernel's room names route {route_index!r} as a holder, "
                    "which is no registered route"
                )
            names.append(edge.net_name)
        elif kind in HOLDER_NAME_OF_KIND:
            names.append(HOLDER_NAME_OF_KIND[kind])
        else:
            raise ValueError(f"the kernel's room names a holder of the unknown kind {kind!r}")
    return tuple(names)


def _holder_edges(
    raw: Sequence[KernelRoomHolder], edge_by_route_index: Mapping[int, RoutedEdgeKey]
) -> tuple[RoutedEdgeKey, ...]:
    """The nets among the holders by their key, each once, in the kernel's order.

    Read after `_holder_names`, which refuses a route the registration
    does not know.
    """
    edges: list[RoutedEdgeKey] = []
    for kind, route_index in raw:
        if kind != "route" or route_index is None:
            continue
        edge = edge_by_route_index[int(route_index)]
        if edge not in edges:
            edges.append(edge)
    return tuple(edges)


def _comb(raw: KernelRoomComb | None) -> MeanderRoomComb | None:
    if raw is None:
        return None
    return MeanderRoomComb(
        extra_um=float(raw["extra_um"]),
        amplitude_um=float(raw["amplitude_um"]),
        u_turns=int(raw["u_turns"]),
    )


def _point(raw: Sequence[float]) -> tuple[float, float]:
    x_um, y_um = raw
    return float(x_um), float(y_um)


def _strip_room(
    raw: KernelStripRoom, edge_by_route_index: Mapping[int, RoutedEdgeKey]
) -> MeanderStripRoom:
    """One strip of the kernel's answer, its holders named."""
    return MeanderStripRoom(
        run_start_um=_point(raw["run_start_um"]),
        run_end_um=_point(raw["run_end_um"]),
        run_length_um=float(raw["run_length_um"]),
        side=str(raw["side"]),
        free_depth_um=float(raw["free_depth_um"]),
        free_depth_holders=_holder_names(raw["free_depth_holders"], edge_by_route_index),
        comb=_comb(raw["comb"]),
        comb_holders=_holder_names(raw["comb_holders"], edge_by_route_index),
        comb_without_height_limit=_comb(raw["comb_without_height_limit"]),
        free_depth_holder_edges=_holder_edges(raw["free_depth_holders"], edge_by_route_index),
        comb_holder_edges=_holder_edges(raw["comb_holders"], edge_by_route_index),
    )


def room_report_from_kernel(
    raw: KernelRoom,
    *,
    edges: Sequence[RoutedEdgeKey],
    geometry_indices: Sequence[int],
    edge_by_route_index: Mapping[int, RoutedEdgeKey],
    max_meander_height_um: float,
) -> MeanderRoomReport:
    """Book the kernel's answer by net.

    ``edges`` are the nets that were asked and ``geometry_indices`` the
    registered geometry of each, in the order of the request;
    ``edge_by_route_index`` names the registered routes the kernel gives
    as holders.

    Raises:
        ValueError: the answer is not that of the request (another number
            of nets, or another geometry at a position), or it names a
            holder the report cannot name.
    """
    raw_nets = raw["nets"]
    if not len(edges) == len(geometry_indices) == len(raw_nets):
        raise ValueError(
            f"the kernel answered the room of {len(raw_nets)} geometries; "
            f"{len(geometry_indices)} were asked for {len(edges)} net(s)"
        )
    nets: list[MeanderNetRoom] = []
    for edge, asked_index, raw_net in zip(edges, geometry_indices, raw_nets, strict=True):
        if int(raw_net["geometry_index"]) != int(asked_index):
            raise ValueError(
                f"the kernel answered the room of geometry {raw_net['geometry_index']} "
                f"where geometry {asked_index} ({edge.net_name}) was asked"
            )
        nets.append(
            MeanderNetRoom(
                edge=edge,
                longest_straight_um=float(raw_net["longest_run_um"]),
                one_comb_extra_um=float(raw_net["one_comb_extra_um"]),
                one_comb_extra_without_height_limit_um=float(
                    raw_net["one_comb_extra_without_height_limit_um"]
                ),
                strips=tuple(
                    _strip_room(strip, edge_by_route_index) for strip in raw_net["strips"]
                ),
            )
        )
    return MeanderRoomReport(
        narrowest_comb_um=float(raw["narrowest_comb_um"]),
        shallowest_comb_depth_um=float(raw["shallowest_comb_depth_um"]),
        smallest_comb_extra_um=float(raw["smallest_comb_extra_um"]),
        max_meander_height_um=float(max_meander_height_um),
        nets=tuple(nets),
    )

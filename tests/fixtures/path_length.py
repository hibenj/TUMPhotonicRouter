"""Fixtures of the path-length-matching tests.

The link-based netlists the graph, requirements, diagnostics and flow tests
build (`schematic_from_links`), the records and edge keys made
from them, the fake Rust backend, router and `MeanderPlanner` the planner
tests drive the Python side with (`fake_backend`, `FakeRouter`,
`FakePlanner`), the real-backend helpers the
other planner tests need, and the small report/config builders around them.
The placed four-instance layout `path_length_schematic` stays in
`synthetic_layouts` beside the other placed layouts, since the electrical
and e2e tests use it too.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from types import SimpleNamespace
from typing import Any

import pytest
from photonic_router.plm.meander_planning import _MeanderSearchConfig
from photonic_router.records.route_keys import PortRef, RoutedEdgeKey
from photonic_router.records.route_types import (
    MeanderEdgeReport,
    MeanderInsertionReport,
    RoutedNetRecord,
)
from photonic_router.schematic_protocols import PlacedSchematicLike
from photonic_router.static_obstacle_builder import load_rust_backend

GridCell = tuple[int, int]
Centerline = list[tuple[float, float]]


# --- netlists from links ----------------------------------------------------


class _Bundle:
    def __init__(self, links: dict[str, str]):
        self.links = links


class _Netlist:
    def __init__(self, instances: dict[str, object], routes: dict[str, _Bundle]):
        self.instances = instances
        self.routes = routes


class _Schematic:
    def __init__(self, netlist: _Netlist):
        self.netlist = netlist
        self.placements: dict[str, object] = {}


def schematic_from_links(
    instances: list[str] | Mapping[str, str],
    links_by_net: Mapping[str, Mapping[str, str]],
) -> PlacedSchematicLike:
    """A netlist-only schematic: the instances by name (with a `component`
    name each when a mapping is given, for the tests that tell nodes by
    structure rather than by name) and one bundle per net, its links
    `{"inst,port": "inst,port"}`."""
    if isinstance(instances, Mapping):
        instance_objects: dict[str, object] = {
            name: SimpleNamespace(component=component, settings={})
            for name, component in instances.items()
        }
    else:
        instance_objects = {name: object() for name in instances}
    routes = {net_name: _Bundle(dict(links)) for net_name, links in links_by_net.items()}
    return _Schematic(_Netlist(instance_objects, routes))


def edge_key(net_name: str, p1: str, p2: str) -> RoutedEdgeKey:
    """The edge key of net `net_name` from `"inst,port"` to `"inst,port"`."""
    a, pa = p1.split(",")
    b, pb = p2.split(",")
    return RoutedEdgeKey(net_name=net_name, source=PortRef(a, pa), target=PortRef(b, pb))


def records_from_links(
    nets: Mapping[str, tuple[str, str]],
    lengths: Mapping[str, float],
) -> list[RoutedNetRecord]:
    """One unrouted record per net (`route_obj=None`) at the given length."""
    return [
        RoutedNetRecord(
            net_name=name,
            source=edge_key(name, *ends).source,
            target=edge_key(name, *ends).target,
            route_obj=None,
            total_length_um=lengths[name],
        )
        for name, ends in nets.items()
    ]


# --- the fake Rust backend --------------------------------------------------


class FakeRouter:
    """The router the fake backend builds: it keeps the static cells it is
    given. `centerline` is what a test takes its records' corrected
    centerlines from."""

    def __init__(
        self,
        *_args: object,
        centerline: Callable[[Any], Centerline] | None = None,
        **_kwargs: object,
    ) -> None:
        self.static_cells: list[GridCell] = []
        self._centerline = centerline

    def set_static_cells(self, cells: Any) -> None:
        self.static_cells = list(cells)

    def add_static_cells(self, _cells: object) -> None:
        return None

    def route_port_corrected_centerline(self, route_obj: Any) -> Centerline:
        return [] if self._centerline is None else self._centerline(route_obj)


class FakePlanner:
    """The `MeanderPlanner` stand-in: registration answers index lists, and
    the planning call records its arguments (`calls`) and answers from
    `plan_in_order`."""

    def __init__(
        self,
        router: Any,
        *,
        plan_in_order: Callable[..., dict[str, object]] | None = None,
    ) -> None:
        self.router = router
        self.calls: list[dict[str, object]] = []
        self._plan_in_order = plan_in_order

    def register(
        self,
        routes: list[Any],
        base_static_cells: list[GridCell] | None = None,
        base_static_cell_handle: object | None = None,
        route_clearance_radius_cells: int = 0,
        reset: bool = True,
    ) -> tuple[list[int], list[int], int]:
        return list(range(len(routes))), [len(route.cells) for route in routes], 0

    def profile(self) -> dict[str, float]:
        return {}

    def register_geometries(
        self,
        centerlines: list[Centerline],
        _registered_opened_cell_indices: list[int],
        _max_bumps_by_edge: list[int],
    ) -> list[int]:
        return list(range(len(centerlines)))

    def plan_in_order(
        self,
        identities: list[list[str]],
        missing_um: list[float],
        credit_slots: list[int],
        own_geometry_indices: list[int | None],
        ways: list[list[tuple[list[int], float, list[int]]]],
        credit_slot_missing_um: list[float | None],
        geometry_identities: list[list[str]],
        **kwargs: object,
    ) -> dict[str, object]:
        call: dict[str, object] = {
            "identities": identities,
            "missing_um": missing_um,
            "credit_slots": credit_slots,
            "own_geometry_indices": own_geometry_indices,
            "ways": ways,
            "credit_slot_missing_um": credit_slot_missing_um,
            "geometry_identities": geometry_identities,
            **kwargs,
        }
        self.calls.append(call)
        assert self._plan_in_order is not None, "the fake planner has no plan_in_order answer"
        return self._plan_in_order(call)


def fake_backend(
    *,
    centerline: Callable[[Any], Centerline] | None = None,
    plan_in_order: Callable[..., dict[str, object]] | None = None,
) -> Any:
    """A class standing in for the loaded Rust module: the three config
    constructors record their arguments, `PyPhotonicRouter` builds a
    `FakeRouter` answering `centerline`, `MeanderPlanner` a `FakePlanner`
    answering `plan_in_order` (called with the planner's recorded call),
    and the meander search policy is the real backend's. The routers and
    planners built are kept on the class (`routers`, `planners`) for the
    assertions."""

    class _FakeBackend:
        routers: list[FakeRouter] = []
        planners: list[FakePlanner] = []
        GridSpec = staticmethod(lambda *args, **kwargs: ("grid", args, kwargs))
        PrimitiveLibraryConfig = staticmethod(lambda *args, **kwargs: ("primitive", args, kwargs))
        AStarConfig = staticmethod(lambda *args, **kwargs: ("astar", args, kwargs))

        @staticmethod
        def PyPhotonicRouter(*args: object, **kwargs: object) -> FakeRouter:
            router = FakeRouter(*args, centerline=centerline, **kwargs)
            _FakeBackend.routers.append(router)
            return router

        @staticmethod
        def MeanderPlanner(router: Any) -> FakePlanner:
            planner = FakePlanner(router, plan_in_order=plan_in_order)
            _FakeBackend.planners.append(planner)
            return planner

        @staticmethod
        def auto_meander_search_config_rs(*args: object, **kwargs: object) -> dict[str, object]:
            return real_search_config_rs()(*args, **kwargs)

    return _FakeBackend


def planned_meander(requested: float, grid_rect: tuple[int, int, int, int]) -> dict[str, object]:
    """The plan dict a fake planner answers for one edge: `requested` inserted
    exactly, one bump on the left in a 10 um box at `grid_rect`. Its line is
    no comb: the two legs it names have no length."""
    return {
        "inserted_extra_length_um": float(requested),
        "effective_bend_radius_um": 4.0,
        "primitive_bend_radius_um": 4.0,
        "selected_box": (0.0, 10.0, 0.0, 10.0),
        "selected_grid_rect": grid_rect,
        "bumps": 1,
        "side": "left",
        "box_depth_um": 10.0,
        "endpoint_inset_um": 4.0,
        "endpoint_insets_um": [4.0],
        "selected_run_start_index": 0,
        "selected_run_end_index": 1,
        "centerline": [(0.0, 0.0), (1.0, 0.0)],
        "leg_point_indices": [(0, 0), (1, 1)],
        "planning_mode": "fill_box_multi_bump",
    }


def tried_ways(*ways: tuple[list[dict[str, object]] | None, str]) -> dict[str, object]:
    """The search's account of the ways of one requirement the fake planner
    tried: per way its plans (None when it did not plan) and its reason. The
    first way with plans is the selected one."""
    selected = next((index for index, (plans, _) in enumerate(ways) if plans is not None), None)
    return {
        "status": "no_candidate" if selected is None else "planned",
        "selected_candidate_index": selected,
        "plans": [] if selected is None else ways[selected][0],
        "candidate_results": [
            {
                "candidate_index": index,
                "status": "no_candidate" if plans is None else "planned",
                "reason": reason,
                "failed_edge_index": 0 if plans is None else None,
                "plans": plans or [],
            }
            for index, (plans, reason) in enumerate(ways)
        ],
        "endpoint_inset_um": 4.0,
        "endpoint_insets_um": [4.0],
    }


def pass_outcome(
    status: str,
    requested_um: float,
    *,
    way_requests: list[tuple[list[float], float, float, bool]] | None = None,
    asked_way_indices: list[int] | None = None,
    selected_way_index: int | None = None,
    result: dict[str, object] | None = None,
) -> dict[str, object]:
    """One requirement's outcome in the fake planner's answer to `plan_in_order`.

    A way request is (asked totals um, credit um, most already carried um,
    already satisfied)."""
    return {
        "status": status,
        "requested_extra_length_um": float(requested_um),
        "slack_um": 0.0,
        "way_requests": way_requests or [],
        "asked_way_indices": asked_way_indices or [],
        "selected_way_index": selected_way_index,
        "result": result,
    }


def pass_answer(
    outcomes: list[dict[str, object]],
    plans: list[tuple[int, dict[str, object]]] | None = None,
    *,
    room_geometry_indices: list[int] | None = None,
) -> dict[str, object]:
    """The fake planner's answer to `plan_in_order`: the outcomes in the order
    given (also the order of the pass), the comb per geometry, and a room in
    which no asked geometry has a strip (none when none is asked)."""
    room: dict[str, object] | None = None
    if room_geometry_indices is not None:
        room = {
            "narrowest_comb_um": 50.0,
            "shallowest_comb_depth_um": 21.032,
            "smallest_comb_extra_um": 24.83,
            "nets": [
                {
                    "geometry_index": index,
                    "longest_run_um": 0.0,
                    "one_comb_extra_um": 0.0,
                    "one_comb_extra_without_height_limit_um": 0.0,
                    "strips": [],
                }
                for index in room_geometry_indices
            ],
        }
    return {
        "order": list(range(len(outcomes))),
        "requirements": outcomes,
        "plans": plans or [],
        "room": room,
    }


class FakeLayout:
    """The layout `layout_from_schematic` is patched to return in the flow
    tests: a name, a bbox and the `info` dict the flow fills."""

    def __init__(self, name: str = "dummy_layout") -> None:
        self.name = name
        self.bbox = (0, 0, 1, 1)
        self.info: dict[str, object] = {}

    def show(self) -> None:
        return None


# --- the real backend -------------------------------------------------------


def real_backend() -> Any:
    backend = load_rust_backend()
    if backend is None:
        pytest.skip("Rust backend unavailable.")
    return backend


def real_search_config_rs() -> Any:
    """The real backend's search policy for the fake backends."""
    return staticmethod(real_backend().auto_meander_search_config_rs)


def real_route_obj(
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    *,
    grid_size_um: float = 1.0,
    bend_radius_cells: int = 4,
    allow_45_degree_turns: bool = True,
) -> Any:
    """One net routed by the real router on an empty 256x256 grid."""
    rust_backend = real_backend()
    grid = rust_backend.GridSpec(256, 256, grid_size_um, 0.0, 0.0)
    primitive = rust_backend.PrimitiveLibraryConfig(
        grid_size_um=grid_size_um,
        bend_radius_cells=bend_radius_cells,
        allow_45_degree_turns=allow_45_degree_turns,
    )
    astar = rust_backend.AStarConfig(max_iterations=200_000)
    router = rust_backend.PyPhotonicRouter(grid, primitive, astar)
    source = rust_backend.State(x0, y0, 0)
    target = rust_backend.State(x1, y1, 0)
    return router.route_single_net(source, target)


def real_centerline(
    route_obj: Any,
    *,
    grid_size_um: float = 1.0,
    bend_radius_cells: int = 4,
    allow_45_degree_turns: bool = True,
) -> tuple[tuple[float, float], ...]:
    """The centerline of a route of `real_route_obj`, as a record carries it corrected."""
    rust_backend = real_backend()
    grid = rust_backend.GridSpec(256, 256, grid_size_um, 0.0, 0.0)
    primitive = rust_backend.PrimitiveLibraryConfig(
        grid_size_um=grid_size_um,
        bend_radius_cells=bend_radius_cells,
        allow_45_degree_turns=allow_45_degree_turns,
    )
    router = rust_backend.PyPhotonicRouter(
        grid, primitive, rust_backend.AStarConfig(max_iterations=200_000)
    )
    return tuple((float(x), float(y)) for x, y in router.route_port_corrected_centerline(route_obj))


# --- reports and configs ----------------------------------------------------


def meander_report(
    results: list[MeanderEdgeReport],
    *,
    realized: dict[RoutedEdgeKey, float] | None = None,
) -> MeanderInsertionReport:
    """A meander report with the given results and realized placement."""
    requested = sum(entry.requested_extra_length_um for entry in results)
    inserted = sum(entry.inserted_extra_length_um for entry in results)
    return MeanderInsertionReport(
        results=results,
        total_requested_extra_length_um=requested,
        total_inserted_extra_length_um=inserted,
        total_physical_inserted_extra_length_um=inserted,
        total_disregarded_extra_length_um=0.0,
        unmatched_length_um=max(0.0, requested - inserted),
        realized_extra_by_edge=dict(realized or {}),
        minimum_insertable_extra_length_um=0.0,
    )


def search_config() -> _MeanderSearchConfig:
    return _MeanderSearchConfig(
        min_straight_um=1.0,
        min_segment_um=1.0,
        max_height_um=80.0,
        endpoint_inset_um=0.0,
        endpoint_insets_um=[0.0],
    )

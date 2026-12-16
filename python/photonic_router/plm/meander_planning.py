"""Meander planning for path-length matching: the Python side of the PLM stage.

Who decides what: Python turns the timing requirements into one request,
Rust decides every plan. The request names every requirement with its ways
(the delay-insertion candidates: shared upstream bundle, recursive upstream,
direct edge, in that order; per way its nets, the most it adds and the
requirement edges it serves). One call to the registered Rust planner
(``_MeanderPlannerContext.plan_in_order``) plans them in one ordered pass:
the room of every net that may take length is read first, the requirement
with the least slack is taken first, each planned comb is reserved for
those after it, and a net that is asked again is planned for its total.
The combs the nets carry when the pass ends are committed to the records:
a committed record holds the centerline with the meander in it and the
length of that line (``_planned_record``). The room the pass read is booked
in the report. The timers,
counters and per-candidate attempts are built only under ``--debug-meanders``
(``MeanderPlanningProfile``); the report the flow and the acceptance
diagnostics read is ``MeanderInsertionReport``.
"""

from __future__ import annotations

import importlib
import itertools
import math
import time
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import Any, NamedTuple, Protocol, TypedDict, cast

from photonic_router.plm.meander_room import KernelRoom, room_report_from_kernel
from photonic_router.plm.path_length_graph import DelayInsertionCandidate, MissingLengthRequirement
from photonic_router.plm.path_length_requirements import edge_identity
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_records import meander_point_indices, with_meander
from photonic_router.records.route_types import (
    DEFAULT_MEANDER_MIN_STRAIGHT_UM,
    MeanderCandidateRequest,
    MeanderEdgeReport,
    MeanderInsertionConfig,
    MeanderInsertionReport,
    MeanderPlanningProfile,
    MeanderRoomReport,
    RoutedNetRecord,
    as_float,
    as_int,
    edge_key_info,
    edge_key_to_dict,
)

_sob = importlib.import_module("photonic_router.static_obstacle_builder")
load_rust_backend = _sob.load_rust_backend

EXACT_MEANDER_EPS_UM = 1.0e-6
GridCell = tuple[int, int]


class MeanderRustBackendLike(Protocol):
    """Structural type for the loaded Rust backend used by meander planning."""

    def GridSpec(self, *args: object, **kwargs: object) -> object:
        """Build the kernel's grid description.

        The planner context passes the width and height in cells, the grid
        size in um and the origin x and y in um, in this order.
        """
        ...

    def PrimitiveLibraryConfig(self, *args: object, **kwargs: object) -> object:
        """Build the kernel's primitive library configuration.

        The planner context passes ``grid_size_um``, ``bend_radius_cells``
        and ``allow_45_degree_turns``.
        """
        ...

    def AStarConfig(self, *args: object, **kwargs: object) -> object:
        """Build the search configuration the router constructor takes.

        The planner context passes ``max_iterations=1``.
        """
        ...

    def auto_meander_search_config_rs(
        self,
        *args: object,
        **kwargs: object,
    ) -> dict[str, object]:
        """Return the meander search policy for an effective bend radius in um.

        Takes the bend radius and the keywords
        ``min_candidate_straight_length_um``, ``max_meander_height_um`` and
        ``auto_endpoint_inset_um``. `_meander_search_config` reads the keys
        ``min_straight_um``, ``min_segment_um``, ``max_height_um``,
        ``endpoint_insets_um`` and ``endpoint_inset_um`` from the result.
        """
        ...

    def PyPhotonicRouter(self, *args: object, **kwargs: object) -> MeanderRouterLike:
        """Build a router from a grid spec, a primitive library config and a search config."""
        ...

    def MeanderPlanner(self, router: MeanderRouterLike) -> MeanderPlannerLike:
        """Build the meander planner of ``router``, with nothing registered yet."""
        ...


class MeanderRouterLike(Protocol):
    """Structural type for the PyO3 router the planner context is built on."""

    def set_static_cells(self, cells: list[GridCell]) -> None:
        """Set the router's static (blocked) cells, given as ``(x, y)`` grid cells.

        The planner context calls this only when no record has a centerline
        to register; otherwise `MeanderPlannerLike.register` passes the
        static cells.
        """
        ...

    # The value comes from the untyped extension, so it is `object` here and
    # `_record_centerline_for_registration` checks its shape before use.
    def route_port_corrected_centerline(
        self,
        route: object,
        **kwargs: Any,
    ) -> object:
        """Return the port-corrected centerline of a routed kernel route.

        Expected to be a sequence of ``(x, y)`` points in um; the context
        uses it for a record that carries no ``corrected_centerline_um``.
        """
        ...


class MeanderPlannerLike(Protocol):
    """Structural type for the PyO3 `MeanderPlanner` (`crates/router-py/src/meander_py.rs`),
    the registration state and planning calls of one router.

    The planning method is the ordered pass
    (`plan_registered_requirements_in_order` in `src/meander/plan.rs`).
    """

    def register(
        self,
        routes: list[object],
        base_static_cells: list[GridCell] | None = None,
        base_static_cell_handle: object | None = None,
        route_clearance_radius_cells: int = 0,
        reset: bool = True,
    ) -> tuple[list[int], list[int], int]:
        """Register the routes as occupied cells.

        The routes' cells are inflated by ``route_clearance_radius_cells``;
        each route's own cells stay open to its meanders where no other
        route or base static cell claims them. Returns the registered route
        indices, their open-cell counts and the number of distinct route
        cells. With ``reset`` the router starts over from
        ``base_static_cells``, or from the kernel handle
        ``base_static_cell_handle``; without it the routes are added to
        the router's current static map.
        """
        ...

    def register_geometries(
        self,
        centerlines: list[list[tuple[float, float]]],
        registered_opened_cell_indices: list[int],
        max_bumps_by_edge: list[int],
    ) -> list[int]:
        """Register one centerline per route to plan meanders on.

        The three lists run in parallel: the centerline (points in um), the
        route's index among the registered routes as `register` returned
        it, and its bump cap. Returns the geometry indices the planning
        calls take.
        """
        ...

    def profile(self) -> dict[str, int | float]:
        """Return the timers and counts of the last `register` call (empty before one)."""
        ...

    def plan_in_order(
        self,
        identities: list[list[str]],
        missing_um: list[float],
        credit_slots: list[int],
        own_geometry_indices: list[int | None],
        ways: list[list[tuple[list[int], float, list[int]]]],
        credit_slot_missing_um: list[float | None],
        geometry_identities: list[list[str]],
        **kwargs: Any,
    ) -> dict[str, object]:
        """Plan every path-length requirement in one ordered pass.

        The first five lists hold one entry per requirement: what names
        its net, the length it misses (um), its credit slot, the registered
        geometry of its own net and its ways, each
        ``(geometry indices, extra length um, credit slots)``.
        ``credit_slot_missing_um`` is what each slot misses in all and
        ``geometry_identities`` names the net of each registered geometry.
        The answer holds ``order``, ``requirements`` (one outcome per
        requirement, in the order given), ``plans`` (the comb of each net,
        with its geometry index) and ``room``, the kernel's room report of
        the nets that may take length (`registered_room` in
        `src/meander/room.rs`), or None.
        """
        ...


@dataclass
class _CandidateWorkItem:
    """One delay-insertion candidate of a requirement, with what the pass asked of it."""

    candidate: DelayInsertionCandidate
    affected_edges: tuple[RoutedEdgeKey, ...]
    #: requested extra length per candidate edge: the credit plus the extra
    #: the edge already carries from earlier requirements (its new total)
    requests_by_edge: dict[RoutedEdgeKey, float]
    #: what this requirement is credited when the candidate plans
    credit_extra_length: float
    existing_physical_extra_length: float
    already_satisfied: bool = False


@dataclass(frozen=True)
class _CandidateStatus:
    """What the planner said about one candidate of a requirement (debug profile only)."""

    #: the reason of the work item's candidate
    candidate_reason: str
    status: str
    reason: str
    failed_edge_index: object


@dataclass
class _RequirementPlanOutcome:
    """What Rust decided for one requirement (debug profile only)."""

    #: the index into the work items of the candidate Rust planned, or None
    selected_work_index: int | None
    reason: str
    #: the plans Rust evaluated: one per edge of every tried candidate up to
    #: the failing edge
    edge_calls: int
    candidate_statuses: list[_CandidateStatus] = field(default_factory=list)
    #: the requirement's slack before the first comb (um)
    slack_um: float = 0.0


class _KernelOutcome(TypedDict):
    """What the ordered pass answers for one requirement."""

    #: `nothing_asked`, `below_minimum`, `planned` or `no_candidate`
    status: str
    #: what the requirement still asked at its turn (um)
    requested_extra_length_um: float
    #: its slack before the first comb (um)
    slack_um: float
    #: per way: the total asked of each net, the credit, the most a net
    #: carried already (um) and whether nothing was left to ask
    way_requests: list[tuple[list[float], float, float, bool]]
    #: the ways that were in the planning, by index
    asked_way_indices: list[int]
    #: the way that planned, or None
    selected_way_index: int | None
    #: the search's account of the ways tried, or None when none was asked
    result: Mapping[str, object] | None


@dataclass(frozen=True)
class _PassAnswer:
    """The kernel's answer to the ordered pass, its nets named."""

    #: the requirements by index, in the order the pass took them
    order: list[int]
    #: one outcome per requirement, in the order they were given
    outcomes: list[_KernelOutcome]
    #: the comb each net carries when the pass ends
    plans: list[tuple[RoutedEdgeKey, dict[str, object]]]
    #: the room the pass read; None when no net was asked
    room: MeanderRoomReport | None


@dataclass(frozen=True)
class MeanderPlanningSpace:
    """Where meanders may be planned: the grid, the turn rules, what is blocked and the clearances."""

    #: (width cells, height cells, grid size um, origin x um, origin y um)
    realization_grid_spec: tuple[int, int, float, float, float]
    allow_45_degree_turns: bool
    bend_radius_cells: int
    #: the database unit of the layout in um; the length of a line is booked on its grid
    dbu_um: float
    #: cells no meander may use; None blocks nothing beyond the handle
    static_blocked_cells: Iterable[tuple[int, int]] | None = None
    #: the kernel's own handle of the blocked cells, used instead of the list when given
    static_blocked_cell_handle: object | None = None
    #: keepout around a registered route; None uses the kernel's default
    route_occupancy_radius_cells: int | None = None
    meander_box_clearance_radius_cells: int = 0
    route_clearance_radius_cells: int | None = None


@dataclass(frozen=True)
class _MeanderSearchConfig:
    min_straight_um: float
    min_segment_um: float
    max_height_um: float
    endpoint_inset_um: float
    endpoint_insets_um: list[float]


@dataclass
class _ContextProfile:
    """The planner context's timers, kept only under ``--debug-meanders``."""

    setup_profile: dict[str, float] = field(default_factory=dict)
    commit_profile: dict[str, float] = field(default_factory=dict)
    rust_planner_profile: dict[str, float] = field(default_factory=dict)
    rust_wrapper_profile: dict[str, float] = field(default_factory=dict)
    commit_elapsed_s: float = 0.0

    def add_commit_time(self, key: str, elapsed_s: float) -> None:
        self.commit_profile[key] = self.commit_profile.get(key, 0.0) + max(0.0, float(elapsed_s))

    def add_rust_profiles(self, result: Mapping[str, object]) -> None:
        _add_numeric_profile(self.rust_planner_profile, result.get("planner_profile_total"))
        _add_numeric_profile(self.rust_wrapper_profile, result.get("wrapper_profile_total"))


def _add_numeric_profile(target: dict[str, float], profile: object) -> None:
    if not isinstance(profile, Mapping):
        return
    for key, value in profile.items():
        if not isinstance(key, str):
            continue
        try:
            numeric_value = float(value)
        except (TypeError, ValueError):
            continue
        target[key] = target.get(key, 0.0) + numeric_value


def _float_list_from_mapping_value(value: object) -> list[float] | None:
    if not isinstance(value, list):
        return None
    values: list[float] = []
    for item in value:
        try:
            values.append(float(item))
        except (TypeError, ValueError):
            return None
    return values


def _planner_kwargs(
    *,
    search_config: _MeanderSearchConfig,
    auto_endpoint_inset_um: float | None,
    clearance_radius_cells: int,
) -> dict[str, object]:
    """The planner options every registered Rust call takes."""
    return {
        "min_bend_radius_um": None,
        "min_straight_um": search_config.min_straight_um,
        "max_meander_height_um": search_config.max_height_um,
        "min_segment_length_um": search_config.min_segment_um,
        "auto_endpoint_inset_um": auto_endpoint_inset_um,
        "clearance_radius_cells": clearance_radius_cells,
        "side_policy": "both",
        "planning_mode": "fill_box_multi_bump",
    }


def _candidate_statuses(
    result: Mapping[str, object],
    work_items: Sequence[_CandidateWorkItem],
    candidate_work_indices: Sequence[int],
) -> list[_CandidateStatus]:
    """The planner's verdict per candidate that was in the planning."""
    raw_candidate_results = result.get("candidate_results", [])
    if not isinstance(raw_candidate_results, list):
        return []
    statuses: list[_CandidateStatus] = []
    for raw_candidate in raw_candidate_results:
        if not isinstance(raw_candidate, Mapping):
            continue
        rust_index = as_int(raw_candidate.get("candidate_index"), -1)
        if not 0 <= rust_index < len(candidate_work_indices):
            continue
        statuses.append(
            _CandidateStatus(
                candidate_reason=work_items[candidate_work_indices[rust_index]].candidate.reason,
                status=str(raw_candidate.get("status", "")),
                reason=str(raw_candidate.get("reason", "")),
                failed_edge_index=raw_candidate.get("failed_edge_index"),
            )
        )
    return statuses


def _first_failure_reason(result: Mapping[str, object], default: str) -> str:
    """The failing edge's reason of the first candidate Rust rejected."""
    raw_candidate_results = result.get("candidate_results", [])
    if isinstance(raw_candidate_results, list):
        for raw_candidate in raw_candidate_results:
            if isinstance(raw_candidate, Mapping) and str(raw_candidate.get("reason", "")):
                return str(raw_candidate["reason"])
    return str(result.get("reason", "")) or default


def _candidate_edge_calls(result: Mapping[str, object]) -> int:
    """The plans Rust evaluated: every planned edge plus the failing edge per candidate."""
    raw_candidate_results = result.get("candidate_results", [])
    if not isinstance(raw_candidate_results, list):
        return 0
    calls = 0
    for raw_candidate in raw_candidate_results:
        if not isinstance(raw_candidate, Mapping):
            continue
        plans = raw_candidate.get("plans", [])
        calls += len(plans) if isinstance(plans, list) else 0
        if raw_candidate.get("status") != "planned":
            calls += 1
    return calls


@dataclass
class _MeanderPlannerContext:
    """One Rust `MeanderPlanner` with the routes and their geometries registered."""

    planner: MeanderPlannerLike
    by_edge: dict[RoutedEdgeKey, RoutedNetRecord]
    updated: dict[RoutedEdgeKey, RoutedNetRecord]
    registered_geometry_index_by_edge: dict[RoutedEdgeKey, int]
    max_bumps_by_edge: dict[RoutedEdgeKey, int]
    base_static_cells: set[GridCell]
    grid_size_um: float
    bend_radius_um: float
    dbu_um: float
    profile: _ContextProfile | None = None
    grid_width_cells: int = 0
    grid_height_cells: int = 0
    route_occupancy_radius_cells: int = 0
    meander_box_clearance_radius_cells: int = 0
    #: the net of each registered route, by the index `register` gave it
    edge_by_route_index: dict[int, RoutedEdgeKey] = field(default_factory=dict)

    def plan_in_order(
        self,
        request: _PassRequest,
        *,
        min_insertable_extra_um: float,
        search_config: _MeanderSearchConfig,
        auto_endpoint_inset_um: float | None,
    ) -> _PassAnswer:
        """One Rust call plans every requirement of ``request`` in one ordered pass.

        The kernel reads the room, orders the requirements, plans and
        reserves; nothing is committed here. Without a requirement the
        kernel is not asked.

        Raises:
            RuntimeError: the kernel refused the request (it answers
                "nothing fits" with a status, and raises only for a request
                it cannot read), or its answer is not that of the request.
            ValueError: the room of the answer names a holder the report
                cannot name.
        """
        if not request.identities:
            return _PassAnswer(order=[], outcomes=[], plans=[], room=None)
        try:
            raw = self.planner.plan_in_order(
                request.identities,
                request.missing_um,
                request.credit_slots,
                request.own_geometry_indices,
                request.ways,
                request.credit_slot_missing_um,
                request.geometry_identities,
                min_insertable_extra_length_um=float(min_insertable_extra_um),
                **_planner_kwargs(
                    search_config=search_config,
                    auto_endpoint_inset_um=auto_endpoint_inset_um,
                    clearance_radius_cells=self.meander_box_clearance_radius_cells,
                ),
            )
        except (RuntimeError, TypeError, ValueError) as exc:
            raise RuntimeError(
                f"the meander planner refused the request for {len(request.identities)} "
                f"requirement(s): {exc}"
            ) from exc
        outcomes = cast(list[_KernelOutcome], raw.get("requirements", []))
        if len(outcomes) != len(request.identities):
            raise RuntimeError(
                f"the meander planner answered {len(outcomes)} requirement(s) where "
                f"{len(request.identities)} were asked"
            )
        edge_by_geometry_index = {
            index: edge for edge, index in self.registered_geometry_index_by_edge.items()
        }
        plans: list[tuple[RoutedEdgeKey, dict[str, object]]] = []
        for geometry_index, plan in cast(list[tuple[int, dict[str, object]]], raw.get("plans", [])):
            edge = edge_by_geometry_index.get(int(geometry_index))
            if edge is None:
                raise RuntimeError(
                    f"the meander planner answered a plan for geometry {geometry_index}, "
                    "which is no registered net"
                )
            plans.append((edge, plan))
        raw_room = cast("KernelRoom | None", raw.get("room"))
        room: MeanderRoomReport | None = None
        if raw_room is not None:
            geometry_indices = [int(net["geometry_index"]) for net in raw_room["nets"]]
            unknown = [index for index in geometry_indices if index not in edge_by_geometry_index]
            if unknown:
                raise RuntimeError(
                    f"the meander planner answered the room of geometry {unknown[0]}, "
                    "which is no registered net"
                )
            room = room_report_from_kernel(
                raw_room,
                edges=[edge_by_geometry_index[index] for index in geometry_indices],
                geometry_indices=geometry_indices,
                edge_by_route_index=self.edge_by_route_index,
                max_meander_height_um=search_config.max_height_um,
            )
        return _PassAnswer(
            order=[as_int(index, -1) for index in cast(list[object], raw.get("order", []))],
            outcomes=outcomes,
            plans=plans,
            room=room,
        )

    def max_bumps_for_edge(
        self,
        edge_key: RoutedEdgeKey,
        record: RoutedNetRecord,
    ) -> int:
        max_bumps = self.max_bumps_by_edge.get(edge_key)
        if max_bumps is None:
            max_bumps = _route_geometry_max_meander_bumps(
                record=record,
                grid_size_um=self.grid_size_um,
                bend_radius_um=self.bend_radius_um,
            )
            self.max_bumps_by_edge[edge_key] = max_bumps
        return max_bumps

    def commit_planned_edge(
        self,
        *,
        selected_edge_key: RoutedEdgeKey,
        record: RoutedNetRecord,
        rr: dict[str, object],
        requested: float,
        max_bumps: int,
        search_config: _MeanderSearchConfig,
        endpoint_inset_um: float,
    ) -> None:
        """Record the planned meander: the record of the net takes the line with it."""
        t_commit_start = time.perf_counter()
        parsed_grid_rect = _parse_grid_rect(rr.get("selected_grid_rect"))
        if parsed_grid_rect is None:
            return
        t_blocked_check_start = time.perf_counter()
        blocked = (
            _grid_rect_cell_set_overlap_count(
                parsed_grid_rect,
                self.base_static_cells,
                stop_after_first=True,
            )
            > 0
        )
        if self.profile is not None:
            self.profile.add_commit_time(
                "blocked_recheck_s", time.perf_counter() - t_blocked_check_start
            )
        if blocked:
            return
        t_record_start = time.perf_counter()
        self.updated[selected_edge_key] = _planned_record(
            spliced=_spliced_meander(record, rr, self.dbu_um),
            requested=requested,
            search_config=search_config,
            max_bumps=max_bumps,
            endpoint_inset_um=endpoint_inset_um,
            meander_box_clearance_radius_cells=self.meander_box_clearance_radius_cells,
        )
        if self.profile is not None:
            self.profile.add_commit_time("planned_record_s", time.perf_counter() - t_record_start)
            self.profile.commit_elapsed_s += time.perf_counter() - t_commit_start


def _record_edge_key(record: RoutedNetRecord) -> RoutedEdgeKey:
    return RoutedEdgeKey(
        net_name=record.net_name,
        source=record.source,
        target=record.target,
    )


def _record_centerline_for_registration(record: RoutedNetRecord) -> list[tuple[float, float]]:
    """The corrected centerline the meander planner registers for a record.

    Raises:
        RuntimeError: the record has none. Until 2026-11-24 the kernel was
            asked for an unchecked correction here, and a record without
            one stood as an obstacle with its requirement left to fail.
    """
    if not record.corrected_centerline_um:
        reason = record.endpoint_correction_error or "no stage gave it one"
        raise RuntimeError(
            f"net {record.net_name!r} reached path-length matching without a "
            f"corrected centerline: {reason}"
        )
    return [(float(x_um), float(y_um)) for x_um, y_um in record.corrected_centerline_um]


def _grid_rect_area(parsed_grid_rect: tuple[int, int, int, int]) -> int:
    min_x, max_x, min_y, max_y = parsed_grid_rect
    return max(0, max_x - min_x + 1) * max(0, max_y - min_y + 1)


def _grid_rect_cell_set_overlap_count(
    parsed_grid_rect: tuple[int, int, int, int],
    cells: set[GridCell],
    *,
    stop_after_first: bool = False,
) -> int:
    """How many cells of `cells` lie in the rectangle; with `stop_after_first` 1 if any does.

    Walks whichever is smaller, the rectangle or the set.
    """
    if not cells:
        return 0
    min_x, max_x, min_y, max_y = parsed_grid_rect
    if max_x < min_x or max_y < min_y:
        return 0
    hits = (
        ((x, y) in cells for x in range(min_x, max_x + 1) for y in range(min_y, max_y + 1))
        if _grid_rect_area(parsed_grid_rect) <= len(cells)
        else (min_x <= x <= max_x and min_y <= y <= max_y for x, y in cells)
    )
    if stop_after_first:
        return 1 if any(hits) else 0
    return sum(hits)


def _parse_grid_rect(grid_rect: object) -> tuple[int, int, int, int] | None:
    if not isinstance(grid_rect, (tuple, list)) or len(grid_rect) != 4:
        return None
    min_x = as_int(grid_rect[0], 0)
    max_x = as_int(grid_rect[1], -1)
    min_y = as_int(grid_rect[2], 0)
    max_y = as_int(grid_rect[3], -1)
    if max_x < min_x or max_y < min_y:
        return None
    return min_x, max_x, min_y, max_y


class _SplicedMeander(NamedTuple):
    """A record with a planned comb in its line, and where the comb is in that line."""

    record: RoutedNetRecord
    #: the first and the last point of what replaced the run
    replaced_run: tuple[int, int]
    #: the two end points of each leg of the comb, in drawing order
    legs: tuple[tuple[int, int], ...]
    #: what the kernel's plan says of the box it checked for the comb: the
    #: side of the run, the box in um and in cells, and its depth in um
    side: object
    selected_box: object
    selected_grid_rect: object
    box_depth_um: float


def _spliced_meander(
    record: RoutedNetRecord, rr: Mapping[str, object], dbu_um: float
) -> _SplicedMeander:
    """``record`` with the comb of the plan ``rr`` in its centerline.

    The record's line becomes the line that is drawn and its length the
    length of that line on the grid of ``dbu_um`` (`with_meander`). The
    indices are into that line: the kernel's ``leg_point_indices`` index
    the plan's meander points and are moved by `meander_point_indices`.

    Raises:
        RuntimeError: the plan names no run of the centerline, carries no
            meander points or names no legs in them, or the record cannot
            take the meander (`with_meander`).
    """
    start_index = rr.get("selected_run_start_index")
    end_index = rr.get("selected_run_end_index")
    meander = rr.get("centerline")
    if (
        not isinstance(start_index, int)
        or not isinstance(end_index, int)
        or not isinstance(meander, list)
        or len(meander) < 2
    ):
        raise RuntimeError(
            f"meander plan of net {record.net_name!r} carries no meander centerline "
            f"or no run to replace (run {start_index!r}..={end_index!r})"
        )
    points = [(float(point[0]), float(point[1])) for point in meander]
    legs = _plan_leg_point_indices(rr.get("leg_point_indices"), len(points))
    if not legs:
        raise RuntimeError(
            f"meander plan of net {record.net_name!r} names no legs in its "
            f"{len(points)} meander points: {rr.get('leg_point_indices')!r}"
        )
    try:
        index_in_line = meander_point_indices(record, (start_index, end_index), points)
        with_line = with_meander(record, (start_index, end_index), points, dbu_um)
    except ValueError as exc:
        raise RuntimeError(f"meander plan of net {record.net_name!r}: {exc}") from exc
    return _SplicedMeander(
        record=with_line,
        replaced_run=(index_in_line[0], index_in_line[-1]),
        legs=tuple((index_in_line[first], index_in_line[second]) for first, second in legs),
        side=rr.get("side"),
        selected_box=rr.get("selected_box"),
        selected_grid_rect=rr.get("selected_grid_rect"),
        box_depth_um=as_float(rr.get("box_depth_um", 20.0), 20.0),
    )


def _planned_record(
    *,
    spliced: _SplicedMeander,
    requested: float,
    search_config: _MeanderSearchConfig,
    max_bumps: int,
    endpoint_inset_um: float,
    meander_box_clearance_radius_cells: int,
) -> RoutedNetRecord:
    """The spliced record with the plan beside it.

    The plan kept on the record says where the comb is in the record's
    line, as indices into it: ``replaced_run_point_indices`` are the first
    and the last point of what replaced the run, ``leg_point_indices`` the
    two end points of each leg of the comb in drawing order.
    """
    return replace(
        spliced.record,
        meander_auto_plan={
            "requested_extra_length_um": requested,
            "min_bend_radius_um": None,
            "min_straight_um": search_config.min_straight_um,
            "max_bumps": max_bumps,
            "max_meander_height_um": search_config.max_height_um,
            "box_depth_um": spliced.box_depth_um,
            "min_segment_length_um": search_config.min_segment_um,
            "endpoint_inset_um": endpoint_inset_um,
            "clearance_radius_cells": int(meander_box_clearance_radius_cells),
            "side_policy": "both",
            "selected_side": spliced.side,
            "selected_box": spliced.selected_box,
            "selected_grid_rect": spliced.selected_grid_rect,
            "planning_mode": "fill_box_multi_bump",
            "replaced_run_point_indices": spliced.replaced_run,
            "leg_point_indices": spliced.legs,
        },
    )


def _plan_leg_point_indices(raw: object, point_count: int) -> tuple[tuple[int, int], ...]:
    """The legs a kernel plan names: pairs of indices into its ``point_count`` meander points.

    Empty when ``raw`` is not a list of pairs of indices in rising order
    that lie in the points.
    """
    if not isinstance(raw, (list, tuple)):
        return ()
    legs: list[tuple[int, int]] = []
    for pair in raw:
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            return ()
        first, second = pair
        if not isinstance(first, int) or not isinstance(second, int):
            return ()
        if not 0 <= first <= second < point_count:
            return ()
        legs.append((first, second))
    return tuple(legs)


def _base_static_cells(space: MeanderPlanningSpace) -> tuple[set[GridCell], bool, bool]:
    """The static cells of the planning space as a set.

    Returns the set, whether it is the caller's own set (not copied), and
    whether it was read out of the Rust handle.
    """
    static_blocked_cells = space.static_blocked_cells
    if static_blocked_cells is None:
        if space.static_blocked_cell_handle is None:
            return set(), False, False
        cells = cast(Iterable[tuple[int, int]], cast(Any, space.static_blocked_cell_handle).cells())
        return {(int(x), int(y)) for x, y in cells}, False, True
    if isinstance(static_blocked_cells, set):
        return cast(set[GridCell], static_blocked_cells), True, False
    return {(int(x), int(y)) for x, y in static_blocked_cells}, False, False


@dataclass
class _Registration:
    """What registering the routes with the planner gave; empty when there is no route."""

    geometry_index_by_edge: dict[RoutedEdgeKey, int] = field(default_factory=dict)
    max_bumps_by_edge: dict[RoutedEdgeKey, int] = field(default_factory=dict)
    #: the net of each registered route, by the index `register` gave it
    edge_by_route_index: dict[int, RoutedEdgeKey] = field(default_factory=dict)
    open_cell_count: int = 0
    unique_route_cell_count: int = 0
    #: seconds spent registering the cells and the geometries
    cells_s: float = 0.0
    geometry_s: float = 0.0
    #: the planner's own profile of the registration, under ``debug_meanders``
    rust_profile: dict[str, float] = field(default_factory=dict)


def _register_routes(
    planner: Any,
    by_edge: Mapping[RoutedEdgeKey, RoutedNetRecord],
    centerlines_by_edge: Mapping[RoutedEdgeKey, list[tuple[float, float]]],
    *,
    static: set[GridCell] | object,
    route_occupancy_radius_cells: int,
    lengths: tuple[float, float],
    profiled: bool,
) -> _Registration:
    """Register every route with the planner: its cells with their keepout, then its geometry.

    ``static`` is the set of static cells, or the Rust handle of them
    when they arrive as one.
    ``lengths`` is (grid size, bend radius) in um.
    """
    grid_size_um, bend_radius_um = lengths
    edge_keys = list(centerlines_by_edge)
    registration = _Registration()
    t_register_start = time.perf_counter()
    route_objects = [by_edge[edge_key].route_obj for edge_key in edge_keys]
    if isinstance(static, set):
        indices, open_counts, unique_count = planner.register(
            route_objects,
            base_static_cells=list(static),
            route_clearance_radius_cells=route_occupancy_radius_cells,
        )
    else:
        indices, open_counts, unique_count = planner.register(
            route_objects,
            base_static_cell_handle=static,
            route_clearance_radius_cells=route_occupancy_radius_cells,
        )
    registration.cells_s = time.perf_counter() - t_register_start
    registration.edge_by_route_index = {
        int(raw_index): edge_key for edge_key, raw_index in zip(edge_keys, indices, strict=True)
    }
    registration.unique_route_cell_count = int(unique_count)
    registration.open_cell_count = int(sum(int(raw_count) for raw_count in open_counts))
    if profiled:
        raw_profile = planner.profile()
        if isinstance(raw_profile, Mapping):
            for key, value in raw_profile.items():
                if isinstance(key, str) and isinstance(value, (int, float)):
                    registration.rust_profile[key] = float(value)
    t_geometry_start = time.perf_counter()
    geometry_max_bumps: list[int] = []
    for edge_key in edge_keys:
        max_bumps = _route_geometry_max_meander_bumps(
            record=by_edge[edge_key],
            grid_size_um=grid_size_um,
            bend_radius_um=bend_radius_um,
        )
        registration.max_bumps_by_edge[edge_key] = max_bumps
        geometry_max_bumps.append(max_bumps)
    geometry_indices = planner.register_geometries(
        [centerlines_by_edge[edge_key] for edge_key in edge_keys],
        [int(raw_index) for raw_index in indices],
        geometry_max_bumps,
    )
    registration.geometry_s = time.perf_counter() - t_geometry_start
    for edge_key, raw_index in zip(edge_keys, geometry_indices, strict=False):
        registration.geometry_index_by_edge[edge_key] = int(raw_index)
    return registration


def _build_planner_context(
    *,
    rust_backend: MeanderRustBackendLike,
    routed_net_records: list[RoutedNetRecord],
    space: MeanderPlanningSpace,
    debug_meanders: bool = False,
) -> _MeanderPlannerContext:
    """A fresh router and its `MeanderPlanner`: static cells, the routes as
    occupied cells (with their keepout radius) and the route geometries the
    planner needs. Every record is registered with its corrected centerline.
    Timers only under ``debug_meanders``."""
    realization_grid_spec = space.realization_grid_spec
    allow_45_degree_turns = space.allow_45_degree_turns
    bend_radius_cells = space.bend_radius_cells
    static_blocked_cell_handle = space.static_blocked_cell_handle
    route_occupancy_radius_cells = space.route_occupancy_radius_cells
    meander_box_clearance_radius_cells = space.meander_box_clearance_radius_cells
    route_clearance_radius_cells = space.route_clearance_radius_cells
    t_total_start = time.perf_counter()
    width, height, grid_size_um_cfg, origin_x_um, origin_y_um = realization_grid_spec
    t_router_start = time.perf_counter()
    grid_spec = rust_backend.GridSpec(
        int(width),
        int(height),
        float(grid_size_um_cfg),
        float(origin_x_um),
        float(origin_y_um),
    )
    primitive_cfg = rust_backend.PrimitiveLibraryConfig(
        grid_size_um=float(grid_size_um_cfg),
        bend_radius_cells=int(bend_radius_cells),
        allow_45_degree_turns=allow_45_degree_turns,
    )
    astar_cfg = rust_backend.AStarConfig(max_iterations=1)
    router = rust_backend.PyPhotonicRouter(grid_spec, primitive_cfg, astar_cfg)
    planner = rust_backend.MeanderPlanner(router)
    router_init_s = time.perf_counter() - t_router_start
    by_edge = {_record_edge_key(r): r for r in routed_net_records}
    if route_occupancy_radius_cells is None:
        route_occupancy_radius_cells = (
            0 if route_clearance_radius_cells is None else int(route_clearance_radius_cells)
        )
    route_occupancy_radius_cells = max(0, int(route_occupancy_radius_cells))
    meander_box_clearance_radius_cells = max(0, int(meander_box_clearance_radius_cells))
    centerline_lists_by_edge = {
        edge_key: _record_centerline_for_registration(record)
        for edge_key, record in by_edge.items()
    }
    registerable_edge_keys = list(centerline_lists_by_edge)
    # One backend: the combined static-and-route registration runs whenever
    # there is a record; the handle form when the static cells arrive as a
    # Rust handle.
    can_use_registered_route_cells = bool(registerable_edge_keys)
    use_static_handle = static_blocked_cell_handle is not None and can_use_registered_route_cells
    base_static_cells, base_static_reused, base_static_from_handle = _base_static_cells(space)
    bend_radius_um = float(grid_size_um_cfg) * float(bend_radius_cells)
    if not can_use_registered_route_cells:
        router.set_static_cells(list(base_static_cells))
    registration = _Registration()
    if can_use_registered_route_cells:
        registration = _register_routes(
            planner,
            by_edge,
            centerline_lists_by_edge,
            static=static_blocked_cell_handle if use_static_handle else base_static_cells,
            route_occupancy_radius_cells=route_occupancy_radius_cells,
            lengths=(float(grid_size_um_cfg), bend_radius_um),
            profiled=debug_meanders,
        )
    profile: _ContextProfile | None = None
    if debug_meanders:
        setup_profile = {
            "total_s": time.perf_counter() - t_total_start,
            "router_init_s": router_init_s,
            "register_route_cells_s": registration.cells_s,
            "register_route_geometry_s": registration.geometry_s,
            "base_static_reused": float(base_static_reused),
            "base_static_from_handle": float(base_static_from_handle),
            "combined_static_route_registration_handle": float(use_static_handle),
            "route_occupancy_radius_cells": float(route_occupancy_radius_cells),
            "meander_box_clearance_radius_cells": float(meander_box_clearance_radius_cells),
            "registered_route_cell_acceleration_enabled": float(can_use_registered_route_cells),
            "registered_record_count": float(len(registerable_edge_keys)),
            "routed_record_count": float(len(by_edge)),
            "unique_route_cell_count": float(registration.unique_route_cell_count),
            "registered_open_cell_count": float(registration.open_cell_count),
            "base_static_cell_count": float(len(base_static_cells)),
        }
        for key, value in registration.rust_profile.items():
            setup_profile[f"rust_registration_{key}"] = float(value)
        profile = _ContextProfile(setup_profile=setup_profile)
    return _MeanderPlannerContext(
        planner=planner,
        by_edge=by_edge,
        updated=dict(by_edge),
        registered_geometry_index_by_edge=registration.geometry_index_by_edge,
        max_bumps_by_edge=registration.max_bumps_by_edge,
        base_static_cells=base_static_cells,
        grid_width_cells=int(width),
        grid_height_cells=int(height),
        grid_size_um=float(grid_size_um_cfg),
        bend_radius_um=bend_radius_um,
        dbu_um=float(space.dbu_um),
        route_occupancy_radius_cells=route_occupancy_radius_cells,
        meander_box_clearance_radius_cells=meander_box_clearance_radius_cells,
        edge_by_route_index=registration.edge_by_route_index,
        profile=profile,
    )


def _meander_search_config(
    *,
    config: MeanderInsertionConfig,
    bend_radius_um: float,
    rust_backend: MeanderRustBackendLike | None = None,
) -> _MeanderSearchConfig:
    """The search policy (straights, height limit, endpoint insets) as Rust defines it."""
    backend = rust_backend if rust_backend is not None else load_rust_backend()
    if backend is None:
        raise RuntimeError(
            "Rust router backend unavailable for meander analysis. Build it with "
            "`maturin develop --release` so photonic_router._rust can be imported."
        )
    raw_config = backend.auto_meander_search_config_rs(
        float(bend_radius_um),
        min_candidate_straight_length_um=float(
            config.min_candidate_straight_length_um,
        ),
        max_meander_height_um=float(config.max_meander_height_um),
        auto_endpoint_inset_um=config.auto_meander_endpoint_inset_um,
    )
    min_straight_um = as_float(raw_config.get("min_straight_um"), 0.0)
    min_segment_um = as_float(raw_config.get("min_segment_um"), 0.5)
    max_height_um = as_float(
        raw_config.get("max_height_um"),
        float(config.max_meander_height_um),
    )
    endpoint_insets_um = _float_list_from_mapping_value(
        raw_config.get("endpoint_insets_um"),
    )
    if endpoint_insets_um is None:
        raise RuntimeError("Rust PLM search config returned a malformed list of endpoint insets")
    endpoint_inset_um = as_float(
        raw_config.get("endpoint_inset_um"),
        endpoint_insets_um[0] if endpoint_insets_um else 0.0,
    )
    return _MeanderSearchConfig(
        min_straight_um=min_straight_um,
        min_segment_um=min_segment_um,
        max_height_um=max_height_um,
        endpoint_inset_um=endpoint_inset_um,
        endpoint_insets_um=endpoint_insets_um,
    )


def _meander_search_config_to_debug_dict(
    search_config: _MeanderSearchConfig,
) -> dict[str, object]:
    return {
        "min_straight_um": float(search_config.min_straight_um),
        "min_segment_um": float(search_config.min_segment_um),
        "max_height_um": float(search_config.max_height_um),
        "endpoint_inset_um": float(search_config.endpoint_inset_um),
        "endpoint_insets_um": [float(value) for value in search_config.endpoint_insets_um],
        "endpoint_inset_policy": (
            "adaptive" if len(search_config.endpoint_insets_um) > 1 else "fixed"
        ),
    }


def _candidates_for_requirement(
    req: MissingLengthRequirement,
    *,
    requirement_delay_candidates: Mapping[
        RoutedEdgeKey,
        Iterable[DelayInsertionCandidate],
    ]
    | None,
) -> list[DelayInsertionCandidate]:
    if requirement_delay_candidates is not None:
        explicit_candidates = list(requirement_delay_candidates.get(req.edge_key, ()))
        if explicit_candidates:
            return explicit_candidates

    return [
        DelayInsertionCandidate(
            requirement_edge_key=req.edge_key,
            edge_keys=(req.edge_key,),
            extra_length_um=float(req.missing_length_um),
            reason="direct_edge",
            affected_requirement_edge_keys=(req.edge_key,),
        )
    ]


def _requirement_missing_by_edge(
    requirements: Iterable[MissingLengthRequirement],
) -> dict[RoutedEdgeKey, float]:
    missing_by_edge: dict[RoutedEdgeKey, float] = {}
    for req in requirements:
        missing_by_edge[req.edge_key] = missing_by_edge.get(req.edge_key, 0.0) + float(
            req.missing_length_um
        )
    return missing_by_edge


def _record_candidate_profile(
    profile: dict[str, dict[str, object]],
    *,
    reason: str,
    status: str,
    edge_count: int,
    edge_calls: int,
    elapsed_s: float,
) -> None:
    entry = profile.setdefault(
        reason,
        {
            "candidate_attempts": 0,
            "edge_calls": 0,
            "elapsed_s": 0.0,
            "planned": 0,
            "no_candidate": 0,
            "already_satisfied": 0,
            "edge_count_total": 0,
        },
    )
    entry["candidate_attempts"] = as_int(entry.get("candidate_attempts"), 0) + 1
    entry["edge_calls"] = as_int(entry.get("edge_calls"), 0) + int(edge_calls)
    entry["elapsed_s"] = as_float(entry.get("elapsed_s"), 0.0) + float(elapsed_s)
    entry["edge_count_total"] = as_int(entry.get("edge_count_total"), 0) + int(edge_count)
    status_key = (
        status if status in {"planned", "no_candidate", "already_satisfied"} else "no_candidate"
    )
    entry[status_key] = as_int(entry.get(status_key), 0) + 1


def _minimum_four_bend_extra_length_um(
    *,
    grid_size_um: float,
    bend_radius_cells: int,
    min_straight_um: float = DEFAULT_MEANDER_MIN_STRAIGHT_UM,
) -> float:
    """Minimum practical matching request for the analytic fill-box meander."""
    bend_radius_um = max(0.0, float(grid_size_um) * float(bend_radius_cells))
    min_straight = max(0.0, float(min_straight_um))
    # One U-turn at the minimum amplitude (2r + min_straight), from the
    # fill-box model `extra = legs * (A - 4r + pi*r)` with legs = 2:
    return max(0.0, 2.0 * (min_straight + (math.pi - 2.0) * bend_radius_um))


def _normalize_minimum_insertable_request(
    requested: float,
    *,
    minimum_insertable_extra_um: float,
    tolerance_um: float = EXACT_MEANDER_EPS_UM,
) -> float:
    """Snap roundoff-sized deficits up to the minimum insertable request."""
    requested = float(requested)
    minimum = max(0.0, float(minimum_insertable_extra_um))
    tolerance = max(0.0, float(tolerance_um))
    if requested > 0.0 and requested < minimum and minimum - requested <= tolerance:
        return minimum
    return requested


def _route_geometry_max_meander_bumps(
    *,
    record: RoutedNetRecord,
    grid_size_um: float,
    bend_radius_um: float,
) -> int:
    """Derive the odd internal U-turn cap from visible lobe width.

    One visible lobe consumes four 90-degree bend radii along the selected
    straight run. Rust's comb planner reports odd internal bump counts where
    visual_bumps = (u_turns + 1) / 2. The returned value is still the legacy
    ``max_bumps`` U-turn cap accepted by the Rust binding.
    """
    radius = float(bend_radius_um)
    grid_size = float(grid_size_um)
    if (
        not math.isfinite(radius)
        or radius <= 0.0
        or not math.isfinite(grid_size)
        or grid_size <= 0.0
    ):
        return 1

    longest_straight_um = _longest_axis_aligned_centerline_run_um(record.corrected_centerline_um)
    if longest_straight_um <= 0.0:
        waypoints = getattr(record.route_obj, "compressed_waypoints", None) or []
        for p0, p1 in itertools.pairwise(waypoints):
            if (
                not isinstance(p0, (tuple, list))
                or not isinstance(p1, (tuple, list))
                or len(p0) != 2
                or len(p1) != 2
            ):
                continue
            x0 = as_int(p0[0], 0)
            y0 = as_int(p0[1], 0)
            x1 = as_int(p1[0], 0)
            y1 = as_int(p1[1], 0)
            if x0 == x1:
                longest_straight_um = max(longest_straight_um, abs(y1 - y0) * grid_size)
            elif y0 == y1:
                longest_straight_um = max(longest_straight_um, abs(x1 - x0) * grid_size)

    visible_lobes = math.floor(longest_straight_um / (4.0 * radius))
    return max(1, 2 * visible_lobes - 1)


def _longest_axis_aligned_centerline_run_um(
    centerline: tuple[tuple[float, float], ...],
) -> float:
    lengths = _axis_aligned_centerline_run_lengths_um(centerline)
    return max(lengths, default=0.0)


def _axis_aligned_centerline_run_lengths_um(
    centerline: tuple[tuple[float, float], ...],
) -> list[float]:
    if len(centerline) < 2:
        return []
    eps = 1.0e-9
    lengths: list[float] = []
    current = 0.0
    current_axis: str | None = None
    current_line_coord = 0.0
    current_dir = 0
    for p0, p1 in itertools.pairwise(centerline):
        dx = float(p1[0]) - float(p0[0])
        dy = float(p1[1]) - float(p0[1])
        if abs(dy) <= eps and abs(dx) > eps:
            axis = "x"
            line_coord = float(p0[1])
            direction = 1 if dx > 0 else -1
            length = abs(dx)
        elif abs(dx) <= eps and abs(dy) > eps:
            axis = "y"
            line_coord = float(p0[0])
            direction = 1 if dy > 0 else -1
            length = abs(dy)
        else:
            if current > eps:
                lengths.append(current)
            current = 0.0
            current_axis = None
            continue
        if (
            axis == current_axis
            and direction == current_dir
            and abs(line_coord - current_line_coord) <= eps
        ):
            current += length
        else:
            if current > eps:
                lengths.append(current)
            current = length
            current_axis = axis
            current_line_coord = line_coord
        current_dir = direction
    if current > eps:
        lengths.append(current)
    lengths.sort(reverse=True)
    return lengths


def _mirror_entry(entry: MeanderEdgeReport, virtual_entry: MeanderEdgeReport) -> None:
    """A requirement satisfied through another's candidate reports that result."""
    virtual_entry.status = entry.status
    virtual_entry.reason = entry.reason
    virtual_entry.inserted_extra_length_um = entry.inserted_extra_length_um
    virtual_entry.physical_inserted_extra_length_um = entry.physical_inserted_extra_length_um
    virtual_entry.unmatched_length_um = entry.unmatched_length_um
    virtual_entry.candidate_reason = entry.candidate_reason
    virtual_entry.planned_edges = entry.planned_edges
    virtual_entry.planner_requested_extra_length_um = entry.planner_requested_extra_length_um
    virtual_entry.existing_physical_extra_length_um = entry.existing_physical_extra_length_um
    virtual_entry.plan = entry.plan
    virtual_entry.candidate_requests = entry.candidate_requests
    virtual_entry.slack_um = entry.slack_um


@dataclass
class _PassRequest:
    """The requirements as the kernel's ordered pass takes them (`plan_in_order`).

    One entry per requirement in each of the first five lists. A credit
    slot stands for a requirement edge: the kernel keeps there what the
    combs planned so far serve of it.
    """

    identities: list[list[str]] = field(default_factory=list)
    missing_um: list[float] = field(default_factory=list)
    credit_slots: list[int] = field(default_factory=list)
    own_geometry_indices: list[int | None] = field(default_factory=list)
    #: per requirement its ways: (geometry indices, extra length um, credit slots)
    ways: list[list[tuple[list[int], float, list[int]]]] = field(default_factory=list)
    #: per credit slot what its edge misses in all (um); None for an edge without a requirement
    credit_slot_missing_um: list[float | None] = field(default_factory=list)
    #: per registered geometry what names its net
    geometry_identities: list[list[str]] = field(default_factory=list)
    #: per requirement its candidates, in the order of its ways when it has ways
    candidates: list[list[DelayInsertionCandidate]] = field(default_factory=list)
    #: per requirement: a candidate names a net that is not registered, and no way was sent
    unprepared: list[bool] = field(default_factory=list)


def _pass_request(
    requirements: list[MissingLengthRequirement],
    requirement_delay_candidates: Mapping[RoutedEdgeKey, Iterable[DelayInsertionCandidate]] | None,
    context: _MeanderPlannerContext,
) -> _PassRequest:
    """Build the request of the ordered pass: the requirements, their ways and the credit slots.

    A way is a delay-insertion candidate: its nets, the most it adds and
    the requirement edges it serves. A requirement of which one candidate
    names a net without a routed record or a registered geometry is sent
    without ways, as the candidates were taken out of the call before.
    """
    request = _PassRequest()
    missing_by_edge = _requirement_missing_by_edge(requirements)
    slot_by_edge: dict[RoutedEdgeKey, int] = {}

    def slot_of(edge: RoutedEdgeKey) -> int:
        if edge not in slot_by_edge:
            slot_by_edge[edge] = len(request.credit_slot_missing_um)
            request.credit_slot_missing_um.append(missing_by_edge.get(edge))
        return slot_by_edge[edge]

    geometry_index_by_edge = context.registered_geometry_index_by_edge
    geometry_count = max(geometry_index_by_edge.values(), default=-1) + 1
    request.geometry_identities = [[] for _ in range(geometry_count)]
    for edge, geometry_index in geometry_index_by_edge.items():
        request.geometry_identities[geometry_index] = list(edge_identity(edge))

    for req in requirements:
        edge = req.edge_key
        candidates = (
            _candidates_for_requirement(
                req, requirement_delay_candidates=requirement_delay_candidates
            )
            if float(req.missing_length_um) > EXACT_MEANDER_EPS_UM
            else []
        )
        registered = all(
            candidate_edge in context.by_edge and candidate_edge in geometry_index_by_edge
            for candidate in candidates
            for candidate_edge in candidate.edge_keys
        )
        ways: list[tuple[list[int], float, list[int]]] = []
        if registered:
            for candidate in candidates:
                for candidate_edge in candidate.edge_keys:
                    context.max_bumps_for_edge(candidate_edge, context.by_edge[candidate_edge])
                ways.append(
                    (
                        [geometry_index_by_edge[e] for e in candidate.edge_keys],
                        float(candidate.extra_length_um),
                        [slot_of(e) for e in candidate.affected_requirement_edge_keys or (edge,)],
                    )
                )
        request.identities.append(list(edge_identity(edge)))
        request.missing_um.append(float(req.missing_length_um))
        request.credit_slots.append(slot_of(edge))
        request.own_geometry_indices.append(
            geometry_index_by_edge.get(edge) if edge in context.by_edge else None
        )
        request.ways.append(ways)
        request.candidates.append(candidates)
        request.unprepared.append(bool(candidates) and not registered)
    return request


def _work_items_of(
    candidates: list[DelayInsertionCandidate],
    edge_key: RoutedEdgeKey,
    way_requests: Sequence[tuple[Sequence[float], float, float, bool]],
) -> list[_CandidateWorkItem]:
    """What the pass asked of each candidate of a requirement at its turn."""
    work_items: list[_CandidateWorkItem] = []
    for candidate, (asked_totals, credit, existing, already_satisfied) in zip(
        candidates, way_requests, strict=True
    ):
        work_items.append(
            _CandidateWorkItem(
                candidate=candidate,
                affected_edges=tuple(candidate.affected_requirement_edge_keys or (edge_key,)),
                requests_by_edge=dict(
                    zip(candidate.edge_keys, (float(total) for total in asked_totals), strict=True)
                ),
                credit_extra_length=float(credit),
                existing_physical_extra_length=float(existing),
                already_satisfied=bool(already_satisfied),
            )
        )
    return work_items


def _candidate_requests(
    work_items: list[_CandidateWorkItem],
    asked_work_indices: Sequence[int],
) -> tuple[MeanderCandidateRequest, ...]:
    """What the planner was asked for a requirement it could not place.

    One entry per candidate that was in the planning, with the total asked
    of each of its nets. A candidate that was not in it is no entry: the
    list holds what was tried, nothing else.
    """
    return tuple(
        MeanderCandidateRequest(
            reason=work_items[work_index].candidate.reason,
            edges=tuple(work_items[work_index].candidate.edge_keys),
            requested_total_um=tuple(
                float(work_items[work_index].requests_by_edge.get(candidate_edge, 0.0))
                for candidate_edge in work_items[work_index].candidate.edge_keys
            ),
            requested_for_requirement_um=float(work_items[work_index].credit_extra_length),
        )
        for work_index in asked_work_indices
    )


@dataclass
class _Booking:
    """The answer of the ordered pass, booked: the report entries and the totals.

    The entries stand in the order of the requirements as they were handed
    over, not in the order the pass took them.
    """

    context: _MeanderPlannerContext
    #: the least extra length a meander can add (um): four 90-degree bends
    min_insertable_extra_um: float
    #: the comb each net carries when the pass ends
    final_plan_by_edge: dict[RoutedEdgeKey, dict[str, object]]
    #: None without ``debug_meanders``
    profile: MeanderPlanningProfile | None
    results: list[MeanderEdgeReport] = field(default_factory=list)
    #: the requests below the least insertable length, summed (um)
    total_disregarded: float = 0.0
    #: a planned requirement's credit, once per requirement edge it serves, summed (um)
    total_inserted: float = 0.0
    #: per net that carries a comb, in the order of the entries, what the comb adds (um)
    realized_extra_by_edge: dict[RoutedEdgeKey, float] = field(default_factory=dict)

    def book(
        self,
        req: MissingLengthRequirement,
        candidates: list[DelayInsertionCandidate],
        unprepared: bool,
        outcome: _KernelOutcome,
    ) -> None:
        """Report one requirement from the kernel's outcome of it."""
        status = outcome["status"]
        if status == "nothing_asked":
            return
        edge_key = req.edge_key
        requested = as_float(outcome["requested_extra_length_um"], 0.0)
        entry = MeanderEdgeReport(
            edge=edge_key,
            requested_extra_length_um=requested,
            status="no_candidate",
            reason="no_matching_routed_record",
            unmatched_length_um=requested,
        )
        self.results.append(entry)
        if status == "below_minimum":
            self.total_disregarded += requested
            entry.status = "below_minimum_bump"
            entry.reason = (
                "requested extra length is below the four-90-degree-bend "
                f"minimum ({self.min_insertable_extra_um:.6g} um)"
            )
            entry.unmatched_length_um = 0.0
            return
        if unprepared:
            # a candidate names a net without a routed record: no way was sent
            entry.reason = "Rust registered PLM planner could not prepare candidate inputs"
            return
        work_items = _work_items_of(candidates, edge_key, outcome["way_requests"])
        asked = [int(index) for index in outcome["asked_way_indices"]]
        result = outcome["result"]
        selected = outcome["selected_way_index"]
        planned = status == "planned" and selected is not None
        if self.profile is not None:
            self._profile_attempt(
                edge_key, requested, work_items, asked, outcome, selected if planned else None
            )
        if not planned:
            no_candidate = f"no exact meander candidate found (|inserted-requested| <= {EXACT_MEANDER_EPS_UM} um)"
            if isinstance(result, Mapping):
                entry.reason = _first_failure_reason(result, no_candidate)
            else:
                entry.reason = no_candidate
            entry.candidate_requests = _candidate_requests(work_items, asked)
            entry.slack_um = float(outcome["slack_um"])
            return
        self._book_planned(entry, work_items[as_int(selected, -1)], result)

    def _book_planned(
        self,
        entry: MeanderEdgeReport,
        item: _CandidateWorkItem,
        result: object,
    ) -> None:
        """Report a planned requirement: its credit, and the combs its nets carry in the end."""
        planned_edges = tuple(item.candidate.edge_keys)
        final_plans = [self.final_plan_by_edge[planned_edge] for planned_edge in planned_edges]
        # what the nets took at the requirement's turn; a net asked again later carries more
        taken_at_its_turn = [
            as_float(plan.get("inserted_extra_length_um"), 0.0)
            for plan in (
                cast(list[Mapping[str, object]], result.get("plans", []))
                if isinstance(result, Mapping)
                else []
            )
        ]
        entry.status = "planned"
        entry.reason = ""
        entry.inserted_extra_length_um = item.credit_extra_length
        entry.physical_inserted_extra_length_um = sum(
            as_float(plan.get("inserted_extra_length_um", 0.0), 0.0) for plan in final_plans
        )
        entry.unmatched_length_um = 0.0
        entry.candidate_reason = item.candidate.reason
        entry.planned_edges = planned_edges
        entry.planner_requested_extra_length_um = max(
            taken_at_its_turn, default=item.credit_extra_length
        )
        entry.existing_physical_extra_length_um = item.existing_physical_extra_length
        entry.plan = final_plans[0]
        self.total_inserted += item.credit_extra_length * len(item.affected_edges)
        for planned_edge, plan in zip(planned_edges, final_plans, strict=True):
            realized = as_float(plan.get("inserted_extra_length_um", 0.0), 0.0)
            if realized > EXACT_MEANDER_EPS_UM:
                self.realized_extra_by_edge.setdefault(planned_edge, realized)
        for affected_edge in item.affected_edges:
            if affected_edge == entry.edge:
                continue
            virtual_entry = MeanderEdgeReport(
                edge=affected_edge,
                requested_extra_length_um=entry.requested_extra_length_um,
                status=entry.status,
                satisfied_by_requirement_edge=entry.edge,
            )
            _mirror_entry(entry, virtual_entry)
            self.results.append(virtual_entry)

    def _profile_attempt(
        self,
        edge_key: RoutedEdgeKey,
        requested: float,
        work_items: list[_CandidateWorkItem],
        asked: list[int],
        outcome: _KernelOutcome,
        selected: object,
    ) -> None:
        """The debug record of one requirement, and the kernel's profiles of it."""
        assert self.profile is not None
        result = outcome["result"]
        edge_calls = 0
        statuses: list[_CandidateStatus] = []
        reason = ""
        if isinstance(result, Mapping):
            if self.context.profile is not None:
                self.context.profile.add_rust_profiles(result)
            edge_calls = _candidate_edge_calls(result)
            statuses = _candidate_statuses(result, work_items, asked)
            if selected is None:
                reason = _first_failure_reason(result, "")
        self.profile.planner_calls += edge_calls
        _record_requirement_attempt(
            self.profile,
            edge_key=edge_key,
            requested=requested,
            work_items=work_items,
            outcome=_RequirementPlanOutcome(
                selected_work_index=None if selected is None else as_int(selected, -1),
                reason=reason,
                edge_calls=edge_calls,
                candidate_statuses=statuses,
                slack_um=float(outcome["slack_um"]),
            ),
        )


def analyze_meander_insertion_for_requirements(
    routed_net_records: list[RoutedNetRecord],
    requirements: list[MissingLengthRequirement],
    *,
    config: MeanderInsertionConfig,
    space: MeanderPlanningSpace,
    requirement_delay_candidates: Mapping[
        RoutedEdgeKey,
        Iterable[DelayInsertionCandidate],
    ]
    | None = None,
    debug_meanders: bool = False,
) -> tuple[list[RoutedNetRecord], MeanderInsertionReport]:
    """Plan the meanders that satisfy the path-length requirements.

    One kernel call plans every requirement in one ordered pass
    (`_MeanderPlannerContext.plan_in_order`): the tightest first, each comb
    reserved for those after it. The combs the nets carry when the pass
    ends are committed to the records, and the report is booked in the
    order of ``requirements``. With ``debug_meanders`` the report carries a
    ``MeanderPlanningProfile``; without it no timer, counter or attempt
    list is built.
    """
    rust_backend = load_rust_backend()
    if rust_backend is None:
        raise RuntimeError(
            "Rust router backend unavailable for meander analysis. Build it with "
            "`maturin develop --release` so photonic_router._rust can be imported."
        )
    rust_backend = cast(MeanderRustBackendLike, rust_backend)
    context = _build_planner_context(
        rust_backend=rust_backend,
        routed_net_records=routed_net_records,
        space=space,
        debug_meanders=debug_meanders,
    )
    search_config = _meander_search_config(
        config=config,
        bend_radius_um=context.bend_radius_um,
        rust_backend=rust_backend,
    )
    min_insertable_extra_um = _minimum_four_bend_extra_length_um(
        grid_size_um=float(space.realization_grid_spec[2]),
        bend_radius_cells=int(space.bend_radius_cells),
        min_straight_um=search_config.min_straight_um,
    )
    total_requested = sum(
        requested
        for requested in (
            _normalize_minimum_insertable_request(
                float(req.missing_length_um),
                minimum_insertable_extra_um=min_insertable_extra_um,
            )
            for req in requirements
        )
        if requested >= min_insertable_extra_um
    )
    profile = MeanderPlanningProfile() if debug_meanders else None
    request = _pass_request(requirements, requirement_delay_candidates, context)
    t_plan_start = time.perf_counter()
    answer = context.plan_in_order(
        request,
        min_insertable_extra_um=min_insertable_extra_um,
        search_config=search_config,
        auto_endpoint_inset_um=config.auto_meander_endpoint_inset_um,
    )
    if profile is not None:
        profile.planner_elapsed_s = time.perf_counter() - t_plan_start
        profile.pass_order = [edge_key_info(requirements[index].edge_key) for index in answer.order]

    booking = _Booking(
        context=context,
        min_insertable_extra_um=min_insertable_extra_um,
        final_plan_by_edge=dict(answer.plans),
        profile=profile,
    )
    for req, candidates, unprepared, outcome in zip(
        requirements, request.candidates, request.unprepared, answer.outcomes, strict=True
    ):
        booking.book(req, candidates, unprepared, outcome)
    for edge_key, plan in answer.plans:
        record = context.by_edge[edge_key]
        inserted = as_float(plan.get("inserted_extra_length_um", 0.0), 0.0)
        context.commit_planned_edge(
            selected_edge_key=edge_key,
            record=record,
            rr=plan,
            requested=inserted,
            max_bumps=context.max_bumps_for_edge(edge_key, record),
            search_config=search_config,
            endpoint_inset_um=as_float(
                plan.get("endpoint_inset_um", search_config.endpoint_inset_um),
                search_config.endpoint_inset_um,
            ),
        )
    if profile is not None:
        _fill_run_profile(profile, context_profile=context.profile, search_config=search_config)
    total_physical_inserted = sum(booking.realized_extra_by_edge.values())
    return (
        [context.updated.get(_record_edge_key(record), record) for record in routed_net_records],
        MeanderInsertionReport(
            results=booking.results,
            total_requested_extra_length_um=float(total_requested),
            total_inserted_extra_length_um=float(booking.total_inserted),
            total_physical_inserted_extra_length_um=float(total_physical_inserted),
            total_disregarded_extra_length_um=float(booking.total_disregarded),
            unmatched_length_um=float(max(0.0, total_requested - booking.total_inserted)),
            realized_extra_by_edge=booking.realized_extra_by_edge,
            minimum_insertable_extra_length_um=float(min_insertable_extra_um),
            profile=profile,
            room=answer.room,
        ),
    )


def _fill_run_profile(
    profile: MeanderPlanningProfile,
    *,
    context_profile: _ContextProfile | None,
    search_config: _MeanderSearchConfig,
) -> None:
    """The run's timers: the context's setup, the kernel's splits, the commits."""
    profile.search_config = _meander_search_config_to_debug_dict(search_config)
    if context_profile is None:
        return
    profile.commit_elapsed_s = context_profile.commit_elapsed_s
    profile.setup_profile = dict(context_profile.setup_profile)
    profile.commit_profile = context_profile.commit_profile
    profile.rust_planner_profile = dict(context_profile.rust_planner_profile)
    profile.rust_wrapper_profile = dict(context_profile.rust_wrapper_profile)


def _record_requirement_attempt(
    profile: MeanderPlanningProfile,
    *,
    edge_key: RoutedEdgeKey,
    requested: float,
    work_items: list[_CandidateWorkItem],
    outcome: _RequirementPlanOutcome,
) -> None:
    """The debug record of one requirement: what was asked of its candidates and what Rust decided."""
    status_by_reason = {status.candidate_reason: status for status in outcome.candidate_statuses}
    candidates: list[dict[str, object]] = []
    for work_index, work_item in enumerate(work_items):
        if work_item.already_satisfied:
            status = "already_satisfied"
        elif outcome.selected_work_index == work_index:
            status = "planned"
        else:
            status = "no_candidate"
        rust_status = status_by_reason.get(work_item.candidate.reason)
        candidates.append(
            {
                "candidate_reason": work_item.candidate.reason,
                "edges": [edge_key_to_dict(edge) for edge in work_item.candidate.edge_keys],
                "requested_extra_lengths_um": [
                    float(work_item.requests_by_edge[edge])
                    for edge in work_item.candidate.edge_keys
                ],
                "credit_extra_length_um": float(work_item.credit_extra_length),
                "status": status,
                "reason": rust_status.reason
                if rust_status is not None and status == "no_candidate"
                else "",
                "failed_edge_index": None if rust_status is None else rust_status.failed_edge_index,
            }
        )
        _record_candidate_profile(
            profile.candidate_profile,
            reason=work_item.candidate.reason,
            status=status,
            edge_count=len(work_item.candidate.edge_keys),
            edge_calls=0,
            elapsed_s=0.0,
        )
    if outcome.selected_work_index is not None:
        selected_reason: str | None = work_items[outcome.selected_work_index].candidate.reason
    else:
        selected_reason = None
    # the plans go to the candidate that planned (or, failing all, the last tried)
    charged_reason = selected_reason
    if charged_reason is None and candidates:
        charged_reason = str(candidates[-1]["candidate_reason"])
    if charged_reason is not None and charged_reason in profile.candidate_profile:
        charged = profile.candidate_profile[charged_reason]
        charged["edge_calls"] = as_int(charged.get("edge_calls"), 0) + outcome.edge_calls
    profile.requirement_attempts.append(
        {
            "edge": edge_key_to_dict(edge_key),
            "requested_extra_length_um": float(requested),
            "slack_um": float(outcome.slack_um),
            "planner_edge_calls": int(outcome.edge_calls),
            "selected_candidate_reason": selected_reason,
            "reason": outcome.reason,
            "candidates": candidates,
        }
    )

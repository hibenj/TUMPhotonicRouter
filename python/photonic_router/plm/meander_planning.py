"""Meander planning for path-length matching: the Python side of the PLM stage.

Who decides what: Python turns the timing requirements into
request vectors, Rust decides every plan. For each requirement the selection
pass sends one call to the registered Rust planner with the candidate bundles
(shared upstream bundle, recursive upstream, direct edge, in that order; one
requested extra length per edge, the edge's new total where it already carries
a planned meander) and the same-edge split fallback; Rust returns the first
bundle that plans as one sequence, or the split, or nothing. The final pass
sends every physical edge with its total as one vector; Rust tries the whole
sequence, then each edge direct, then split, and reports the plans that are
committed to the records: a committed record holds the centerline with the
meander in it and the length of that line (``_planned_record``). Before the
selection pass the kernel is asked once for the room of every net that may
take length (``_MeanderPlannerContext.room_of``); the answer is booked in
the report and plans nothing. The timers,
counters and per-candidate attempts are built only under ``--debug-meanders``
(``MeanderPlanningProfile``); the report the flow and the acceptance
diagnostics read is ``MeanderInsertionReport``.
"""

from __future__ import annotations

import importlib
import itertools
import math
import time
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import Any, NamedTuple, Protocol, cast

from photonic_router.plm.meander_room import KernelRoom, room_report_from_kernel
from photonic_router.plm.path_length_graph import DelayInsertionCandidate, MissingLengthRequirement
from photonic_router.records import fallbacks
from photonic_router.records.route_keys import RoutedEdgeKey
from photonic_router.records.route_records import meander_point_indices, with_meander
from photonic_router.records.route_types import (
    DEFAULT_MEANDER_MIN_STRAIGHT_UM,
    SPLIT_OVER_RUNS,
    MeanderCandidateRequest,
    MeanderEdgeReport,
    MeanderInsertionConfig,
    MeanderInsertionReport,
    MeanderPlanningProfile,
    MeanderRoomReport,
    RoutedNetRecord,
    as_float,
    as_int,
    edge_key_to_dict,
)

_sob = importlib.import_module("photonic_router.static_obstacle_builder")
load_rust_backend = _sob.load_rust_backend

EXACT_MEANDER_EPS_UM = 1.0e-6
#: the most same-edge chunks the split fallback tries (selection and final pass)
MAX_SPLIT_PARTS = 8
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
        ``box_depths_um``, ``endpoint_insets_um`` and ``endpoint_inset_um``
        from the result.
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

    The two planning methods are the request-vector form of the selection
    pass and the final pass (`plan_registered_geometry_requirement_requests`
    and `plan_registered_geometry_final_requests` in `src/meander/plan.rs`).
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

    def reserve_rect(self, min_x: int, max_x: int, min_y: int, max_y: int) -> int:
        """Reserve a planned meander's rectangle, in grid cells, for the following plans.

        Returns the number of newly reserved cells.
        """
        ...

    def profile(self) -> dict[str, int | float]:
        """Return the timers and counts of the last `register` call (empty before one)."""
        ...

    def room(self, geometry_indices: list[int], **kwargs: Any) -> KernelRoom:
        """Read the room of the registered geometries; nothing is planned or reserved.

        Per geometry: per straight and side the free depth beside it, one
        comb the planner's acceptance step takes there and who holds the
        cells that bound them (`registered_room` in
        `src/meander/room.rs`). The keywords are those of `plan_requests`.
        """
        ...

    def plan_requests(
        self,
        candidate_geometry_indices: list[list[int]],
        candidate_requested_extra_lengths_um: list[list[float]],
        **kwargs: Any,
    ) -> dict[str, object]:
        """Plan one path-length requirement from its candidate bundles.

        ``candidate_geometry_indices[i]`` is the i-th bundle of registered
        geometries and ``candidate_requested_extra_lengths_um[i]`` its
        requested extra length per edge, in um. The bundles are tried in
        order and the first that plans as one sequence wins; when none
        plans and the keyword ``split_geometry_index`` is given, that
        geometry is tried as same-edge chunks of
        ``split_requested_extra_length_um``. The result's ``status`` is
        ``"planned"`` on success.
        """
        ...

    def plan_final(
        self,
        geometry_indices: list[int],
        requested_extra_lengths_um: list[float],
        min_insertable_extra_length_um: float,
        **kwargs: Any,
    ) -> dict[str, object]:
        """Plan every physical edge's total extra length (um) in one call.

        Rust tries the whole sequence, then each edge direct, then the
        same-edge split. The result's ``status`` is ``"planned"`` on
        success, ``planning_mode`` names the branch that planned, and
        ``plan_input_indices`` gives, for each of ``plans``, the position
        of its edge in ``geometry_indices``.
        """
        ...


#: (edge, record, the Rust plan dict, max_bumps)
PlannedEdgeInsertion = tuple[RoutedEdgeKey, RoutedNetRecord, dict[str, object], int]


@dataclass
class _CandidateWorkItem:
    """One delay-insertion candidate of a requirement, as a planner request."""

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

    #: the reason of the work item's candidate, or `split_route_runs` for the split
    candidate_reason: str
    status: str
    reason: str
    failed_edge_index: object


@dataclass
class _RequirementPlanOutcome:
    """What Rust decided for one requirement's request vector."""

    #: the index into the work items Rust planned, or None
    selected_work_index: int | None
    #: the planned same-edge split, when the candidates failed and it planned
    split_part_count: int | None
    plans: list[PlannedEdgeInsertion]
    reason: str
    elapsed_s: float
    #: the plans Rust evaluated: one per edge of every tried candidate up to
    #: the failing edge (the old ``planner_calls`` count)
    edge_calls: int
    candidate_statuses: list[_CandidateStatus] = field(default_factory=list)
    #: of an outcome without a plan: the work items that were in the call
    #: (their indices), and whether the call asked for the split as well
    asked_work_indices: tuple[int, ...] = ()
    split_asked: bool = False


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


@dataclass
class _SelectedMeanderRequirement:
    entry: MeanderEdgeReport
    virtual_entries: list[MeanderEdgeReport]
    edge_key: RoutedEdgeKey
    affected_edges: tuple[RoutedEdgeKey, ...]
    physical_edges: tuple[RoutedEdgeKey, ...]
    credit_extra_length: float


@dataclass
class _FinalMeanderPlanningResult:
    updated_records: list[RoutedNetRecord]
    total_inserted: float
    total_physical_inserted: float
    #: Realized extra length per physical edge (the edge the meander was
    #: drawn on, which is the requiring edge or a delay-insertion candidate
    #: upstream of it): what the bookkeeping must report per net.
    realized_extra_by_edge: dict[RoutedEdgeKey, float]
    planning_mode: str
    planner_calls: int
    planner_elapsed_s: float
    final_context: _MeanderPlannerContext


@dataclass(frozen=True)
class _MeanderSearchConfig:
    min_straight_um: float
    min_segment_um: float
    max_height_um: float
    box_depths_um: list[float]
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


def _merged_numeric_profiles(
    *profiles: Mapping[str, float],
) -> dict[str, float]:
    merged: dict[str, float] = {}
    for profile in profiles:
        for key, value in profile.items():
            merged[key] = merged.get(key, 0.0) + float(value)
    return merged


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
    """The planner's verdict per candidate; an index beyond the candidates is the split."""
    raw_candidate_results = result.get("candidate_results", [])
    if not isinstance(raw_candidate_results, list):
        return []
    statuses: list[_CandidateStatus] = []
    for raw_candidate in raw_candidate_results:
        if not isinstance(raw_candidate, Mapping):
            continue
        rust_index = as_int(raw_candidate.get("candidate_index"), -1)
        statuses.append(
            _CandidateStatus(
                candidate_reason=(
                    work_items[candidate_work_indices[rust_index]].candidate.reason
                    if 0 <= rust_index < len(candidate_work_indices)
                    else SPLIT_OVER_RUNS
                ),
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


def _count_planning_mode(planning_mode: str) -> None:
    """Count the same-edge split, the one mode of the planner that is a fallback."""
    if planning_mode == "rust_registered_split_route_runs":
        fallbacks.take("plm.meander_split")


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

    def room_of(
        self,
        edges: list[RoutedEdgeKey],
        *,
        search_config: _MeanderSearchConfig,
        auto_endpoint_inset_um: float | None,
    ) -> MeanderRoomReport | None:
        """The kernel's room report of the registered nets among ``edges``.

        One kernel call reads the occupancy as it stands; nothing is
        planned or reserved. None when none of the nets is registered.

        Raises:
            RuntimeError: the kernel refused the request.
            ValueError: the kernel's answer is not that of the request.
        """
        asked = [edge for edge in edges if edge in self.registered_geometry_index_by_edge]
        if not asked:
            return None
        geometry_indices = [self.registered_geometry_index_by_edge[edge] for edge in asked]
        try:
            raw = self.planner.room(
                geometry_indices,
                **_planner_kwargs(
                    search_config=search_config,
                    auto_endpoint_inset_um=auto_endpoint_inset_um,
                    clearance_radius_cells=self.meander_box_clearance_radius_cells,
                ),
            )
        except (RuntimeError, TypeError, ValueError) as exc:
            raise RuntimeError(
                f"the meander planner refused the room request for {len(asked)} net(s): {exc}"
            ) from exc
        return room_report_from_kernel(
            raw,
            edges=asked,
            geometry_indices=geometry_indices,
            edge_by_route_index=self.edge_by_route_index,
            max_meander_height_um=search_config.max_height_um,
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

    def _registered_candidate_inputs(
        self, work_items: list[_CandidateWorkItem]
    ) -> tuple[list[int], list[list[int]], list[list[float]]] | None:
        """The planner inputs of the work items that still need length.

        Three parallel lists, one entry per such work item: its index in
        ``work_items``, the registered geometry index of each of its edges
        and the length requested on each edge (0.0 for an edge without a
        request). None when an edge has no routed record or no registered
        geometry; the work items before it have been looked at by then.
        """
        work_indices: list[int] = []
        geometry_indices_by_item: list[list[int]] = []
        requests_by_item: list[list[float]] = []
        for work_index, work_item in enumerate(work_items):
            if work_item.already_satisfied:
                continue
            geometry_indices: list[int] = []
            requests: list[float] = []
            for candidate_edge_key in work_item.candidate.edge_keys:
                record = self.by_edge.get(candidate_edge_key)
                geometry_index = self.registered_geometry_index_by_edge.get(candidate_edge_key)
                if record is None or geometry_index is None:
                    return None
                self.max_bumps_for_edge(candidate_edge_key, record)
                geometry_indices.append(geometry_index)
                requests.append(float(work_item.requests_by_edge.get(candidate_edge_key, 0.0)))
            work_indices.append(work_index)
            geometry_indices_by_item.append(geometry_indices)
            requests_by_item.append(requests)
        return work_indices, geometry_indices_by_item, requests_by_item

    def plan_requirement_requests_registered(
        self,
        *,
        work_items: list[_CandidateWorkItem],
        split_edge_key: RoutedEdgeKey,
        split_requested: float,
        min_insertable_extra_um: float,
        search_config: _MeanderSearchConfig,
        auto_endpoint_inset_um: float | None,
    ) -> _RequirementPlanOutcome:
        """One Rust call decides the requirement: a candidate, the split, or nothing.

        The vector carries the work items that still need length (one
        request per edge); the split fallback is the requiring edge itself.
        A candidate whose edge is not registered (no routed record, no
        geometry) takes the candidates out of the call, as the batch did
        before; the split is still tried.
        """
        inputs = self._registered_candidate_inputs(work_items)
        prepared = inputs is not None
        candidate_work_indices, candidate_geometry_indices, candidate_requests = (
            inputs if inputs is not None else ([], [], [])
        )

        split_geometry_index = (
            self.registered_geometry_index_by_edge.get(split_edge_key)
            if split_edge_key in self.by_edge and split_requested > 0.0
            else None
        )
        if not candidate_geometry_indices and split_geometry_index is None:
            return _RequirementPlanOutcome(
                selected_work_index=None,
                split_part_count=None,
                plans=[],
                reason=(
                    "no exact meander candidate found "
                    f"(|inserted-requested| <= {EXACT_MEANDER_EPS_UM} um)"
                    if prepared
                    else "Rust registered PLM planner could not prepare candidate inputs"
                ),
                elapsed_s=0.0,
                edge_calls=0,
            )

        t_plan_start = time.perf_counter()
        try:
            result = cast(
                dict[str, object],
                self.planner.plan_requests(
                    candidate_geometry_indices,
                    candidate_requests,
                    split_geometry_index=split_geometry_index,
                    split_requested_extra_length_um=(
                        None if split_geometry_index is None else float(split_requested)
                    ),
                    min_insertable_extra_length_um=float(min_insertable_extra_um),
                    max_split_parts=MAX_SPLIT_PARTS,
                    **_planner_kwargs(
                        search_config=search_config,
                        auto_endpoint_inset_um=auto_endpoint_inset_um,
                        clearance_radius_cells=self.meander_box_clearance_radius_cells,
                    ),
                ),
            )
        except (RuntimeError, TypeError, ValueError) as exc:
            # the planner answers "nothing fits" with a status; it raises only
            # for a request it cannot read
            raise RuntimeError(
                f"the meander planner refused the request for {split_edge_key.net_name} "
                f"({split_requested:.6g} um, {len(candidate_geometry_indices)} candidate(s)): {exc}"
            ) from exc
        elapsed_s = time.perf_counter() - t_plan_start
        if self.profile is not None:
            self.profile.add_rust_profiles(result)

        candidate_statuses = (
            _candidate_statuses(result, work_items, candidate_work_indices)
            if self.profile is not None
            else []
        )

        edge_calls = _candidate_edge_calls(result)
        if result.get("status") != "planned":
            return _RequirementPlanOutcome(
                selected_work_index=None,
                split_part_count=None,
                plans=[],
                reason=_first_failure_reason(
                    result,
                    "no exact meander candidate found "
                    f"(|inserted-requested| <= {EXACT_MEANDER_EPS_UM} um)",
                ),
                elapsed_s=elapsed_s,
                edge_calls=edge_calls,
                candidate_statuses=candidate_statuses,
                asked_work_indices=tuple(candidate_work_indices),
                split_asked=split_geometry_index is not None,
            )

        raw_plans = cast(list[dict[str, object]], result.get("plans", []))
        planning_mode = str(result.get("planning_mode", ""))
        _count_planning_mode(planning_mode)
        if planning_mode == "rust_registered_split_route_runs":
            record = self.by_edge[split_edge_key]
            max_bumps = self.max_bumps_for_edge(split_edge_key, record)
            return _RequirementPlanOutcome(
                selected_work_index=None,
                split_part_count=as_int(result.get("split_part_count"), len(raw_plans)),
                plans=[(split_edge_key, record, rr, max_bumps) for rr in raw_plans],
                reason="",
                elapsed_s=elapsed_s,
                edge_calls=edge_calls,
                candidate_statuses=candidate_statuses,
            )
        selected_rust_index = as_int(result.get("selected_candidate_index"), -1)
        if not (0 <= selected_rust_index < len(candidate_work_indices)):
            return _RequirementPlanOutcome(
                selected_work_index=None,
                split_part_count=None,
                plans=[],
                reason="Rust registered PLM planner selected an unknown candidate",
                elapsed_s=elapsed_s,
                edge_calls=edge_calls,
                candidate_statuses=candidate_statuses,
                asked_work_indices=tuple(candidate_work_indices),
                split_asked=split_geometry_index is not None,
            )
        selected_work_index = candidate_work_indices[selected_rust_index]
        candidate_edge_keys = work_items[selected_work_index].candidate.edge_keys
        if len(raw_plans) != len(candidate_edge_keys):
            return _RequirementPlanOutcome(
                selected_work_index=None,
                split_part_count=None,
                plans=[],
                reason="Rust registered PLM planner returned wrong plan count",
                elapsed_s=elapsed_s,
                edge_calls=edge_calls,
                candidate_statuses=candidate_statuses,
                asked_work_indices=tuple(candidate_work_indices),
                split_asked=split_geometry_index is not None,
            )
        plans: list[PlannedEdgeInsertion] = []
        for candidate_edge_key, rr in zip(candidate_edge_keys, raw_plans, strict=True):
            record = self.by_edge[candidate_edge_key]
            plans.append(
                (
                    candidate_edge_key,
                    record,
                    rr,
                    self.max_bumps_for_edge(candidate_edge_key, record),
                )
            )
        return _RequirementPlanOutcome(
            selected_work_index=selected_work_index,
            split_part_count=None,
            plans=plans,
            reason="",
            elapsed_s=elapsed_s,
            edge_calls=edge_calls,
            candidate_statuses=candidate_statuses,
        )

    def plan_final_requests_registered(
        self,
        *,
        edge_keys: list[RoutedEdgeKey],
        planner_requests_by_edge: Mapping[RoutedEdgeKey, float],
        min_insertable_extra_um: float,
        search_config: _MeanderSearchConfig,
        auto_endpoint_inset_um: float | None,
    ) -> tuple[list[PlannedEdgeInsertion], str, float, int, str] | None:
        """Plan every physical edge's total in one Rust call.

        Rust tries all edges as one sequence, then each edge direct, then
        split, and stops at the first edge nothing plans. Returns the plans,
        the failure reason (empty when planned), the elapsed time, the edge
        calls and Rust's planning mode; None when an edge is not registered.
        """
        if not edge_keys:
            return ([], "", 0.0, 0, "none")

        geometry_indices: list[int] = []
        requested_lengths: list[float] = []
        for edge_key in edge_keys:
            record = self.by_edge.get(edge_key)
            geometry_index = self.registered_geometry_index_by_edge.get(edge_key)
            if record is None or geometry_index is None:
                return None
            self.max_bumps_for_edge(edge_key, record)
            geometry_indices.append(int(geometry_index))
            requested_lengths.append(float(planner_requests_by_edge.get(edge_key, 0.0)))

        t_plan_start = time.perf_counter()
        try:
            result = cast(
                dict[str, object],
                self.planner.plan_final(
                    geometry_indices,
                    requested_lengths,
                    min_insertable_extra_um,
                    max_split_parts=MAX_SPLIT_PARTS,
                    **_planner_kwargs(
                        search_config=search_config,
                        auto_endpoint_inset_um=auto_endpoint_inset_um,
                        clearance_radius_cells=self.meander_box_clearance_radius_cells,
                    ),
                ),
            )
        except (RuntimeError, TypeError, ValueError) as exc:
            names = ", ".join(edge_key.net_name for edge_key in edge_keys)
            raise RuntimeError(
                f"the meander planner refused the final request for {names}: {exc}"
            ) from exc
        elapsed_s = time.perf_counter() - t_plan_start
        if self.profile is not None:
            self.profile.add_rust_profiles(result)
        planning_mode = str(result.get("planning_mode", "rust_registered_final_requests"))
        edge_calls = _candidate_edge_calls(result)
        if result.get("status") != "planned":
            return (
                [],
                _first_failure_reason(result, "no exact final aggregate meander candidate found"),
                elapsed_s,
                edge_calls,
                planning_mode,
            )
        raw_plans = cast(list[dict[str, object]], result.get("plans", []))
        plan_input_indices = [
            as_int(index, -1) for index in cast(list[object], result.get("plan_input_indices", []))
        ]
        if len(raw_plans) != len(plan_input_indices) or any(
            not (0 <= index < len(edge_keys)) for index in plan_input_indices
        ):
            return (
                [],
                "final aggregate planner returned mismatched plan indices",
                elapsed_s,
                edge_calls,
                planning_mode,
            )
        # The fallback is counted by the caller, where a plan of this result
        # is taken: a split before an edge that then fails produces none.
        plans: list[PlannedEdgeInsertion] = []
        for raw_plan, input_index in zip(raw_plans, plan_input_indices, strict=True):
            edge_key = edge_keys[input_index]
            record = self.by_edge[edge_key]
            plans.append((edge_key, record, raw_plan, self.max_bumps_for_edge(edge_key, record)))
        return (plans, "", elapsed_s, max(len(edge_keys), len(plans)), planning_mode)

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
        """Reserve the plan's box in the router and record the planned meander."""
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
        min_x, max_x, min_y, max_y = parsed_grid_rect
        t_rust_reserved_start = time.perf_counter()
        self.planner.reserve_rect(min_x, max_x, min_y, max_y)
        if self.profile is not None:
            self.profile.add_commit_time(
                "rust_reserved_rect_update_s", time.perf_counter() - t_rust_reserved_start
            )
        t_record_start = time.perf_counter()
        if self.updated.get(selected_edge_key) is not self.by_edge.get(selected_edge_key):
            # The plan's run indexes the line this context registered, which
            # is the line of `record`, not of the record already planned.
            raise RuntimeError(
                f"net {record.net_name!r} was given a second meander plan in one pass"
            )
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
    """The search policy (straights, box depths, endpoint insets) as Rust defines it."""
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
    box_depths_um = _float_list_from_mapping_value(
        raw_config.get("box_depths_um"),
    )
    endpoint_insets_um = _float_list_from_mapping_value(
        raw_config.get("endpoint_insets_um"),
    )
    if box_depths_um is None or endpoint_insets_um is None:
        raise RuntimeError("Rust PLM search config returned malformed candidate lists")
    endpoint_inset_um = as_float(
        raw_config.get("endpoint_inset_um"),
        endpoint_insets_um[0] if endpoint_insets_um else 0.0,
    )
    return _MeanderSearchConfig(
        min_straight_um=min_straight_um,
        min_segment_um=min_segment_um,
        max_height_um=max_height_um,
        box_depths_um=box_depths_um,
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
        "box_depths_um": [float(value) for value in search_config.box_depths_um],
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


@dataclass(frozen=True)
class _MeanderSelection:
    """What the selection pass hands the final pass: the requirements it chose
    and, per physical edge in planning order, the total extra length to insert."""

    requirements: list[_SelectedMeanderRequirement]
    physical_edge_order: list[RoutedEdgeKey]
    physical_planned_extra_by_edge: Mapping[RoutedEdgeKey, float]


def _settle_requirements_with_final_plans(
    selected_requirements: list[_SelectedMeanderRequirement],
    final_plan_by_edge: Mapping[RoutedEdgeKey, list[PlannedEdgeInsertion]],
    final_failure_by_edge: Mapping[RoutedEdgeKey, str],
    final_edge_requests: Mapping[RoutedEdgeKey, float],
) -> float:
    """Write the final plans into the report entry of every requirement; the length inserted.

    A requirement whose physical edges did not all plan becomes
    ``no_candidate`` with its credit unmatched, and carries as its one
    candidate request what the final pass asked of those edges
    (`final_edge_requests`, the total per edge), marked ``final_pass``:
    the selection pass had chosen that candidate. The returned total
    counts a planned requirement's credit once per affected edge.
    """
    total_inserted = 0.0
    for selected in selected_requirements:
        entry = selected.entry
        missing_final_edges = [
            edge_key for edge_key in selected.physical_edges if edge_key not in final_plan_by_edge
        ]
        if missing_final_edges:
            entry.status = "no_candidate"
            entry.reason = final_failure_by_edge.get(
                missing_final_edges[0],
                "final aggregate physical meander planning failed",
            )
            entry.inserted_extra_length_um = 0.0
            entry.physical_inserted_extra_length_um = 0.0
            entry.unmatched_length_um = selected.credit_extra_length
            entry.planned_edges = ()
            entry.plan = None
            entry.candidate_requests = (
                MeanderCandidateRequest(
                    reason=entry.candidate_reason or "final_pass",
                    edges=tuple(selected.physical_edges),
                    requested_total_um=tuple(
                        float(final_edge_requests.get(edge_key, selected.credit_extra_length))
                        for edge_key in selected.physical_edges
                    ),
                    requested_for_requirement_um=float(selected.credit_extra_length),
                    final_pass=True,
                ),
            )
        else:
            final_plans = [
                final_plan
                for edge_key in selected.physical_edges
                for final_plan in final_plan_by_edge[edge_key]
            ]
            entry.physical_inserted_extra_length_um = sum(
                as_float(rr.get("inserted_extra_length_um", 0.0), 0.0)
                for _, _, rr, _ in final_plans
            )
            entry.plan = final_plans[0][2]
            entry.planned_edges = tuple(edge_key for edge_key, *_ in final_plans)
            total_inserted += selected.credit_extra_length * len(selected.affected_edges)
        for virtual_entry in selected.virtual_entries:
            _mirror_entry(entry, virtual_entry)
    return total_inserted


def _plan_and_commit_final_physical_meanders(
    *,
    rust_backend: MeanderRustBackendLike,
    routed_net_records: list[RoutedNetRecord],
    space: MeanderPlanningSpace,
    config: MeanderInsertionConfig,
    search_config: _MeanderSearchConfig,
    selection: _MeanderSelection,
    debug_meanders: bool,
) -> _FinalMeanderPlanningResult:
    """The final pass: every physical edge's total in one Rust call, committed.

    A fresh context (the selection pass reserved nothing), one vector with
    every edge that carries a planned total; Rust decides sequence, direct
    or split per edge. A requirement whose physical edges did not all plan
    is reported ``no_candidate`` with its credit unmatched.
    """
    selected_requirements = selection.requirements
    physical_edge_order = selection.physical_edge_order
    physical_planned_extra_by_edge = selection.physical_planned_extra_by_edge
    min_insertable_extra_um = _minimum_four_bend_extra_length_um(
        grid_size_um=float(space.realization_grid_spec[2]),
        bend_radius_cells=int(space.bend_radius_cells),
        min_straight_um=search_config.min_straight_um,
    )
    final_context = _build_planner_context(
        rust_backend=rust_backend,
        routed_net_records=routed_net_records,
        space=space,
        debug_meanders=debug_meanders,
    )
    final_plan_by_edge: dict[RoutedEdgeKey, list[PlannedEdgeInsertion]] = {}
    final_failure_by_edge: dict[RoutedEdgeKey, str] = {}
    final_planning_mode = "none"
    final_planner_calls = 0
    final_planner_elapsed_s = 0.0

    final_edge_keys = [
        edge_key
        for edge_key in physical_edge_order
        if physical_planned_extra_by_edge.get(edge_key, 0.0) > EXACT_MEANDER_EPS_UM
    ]
    final_edge_requests = {
        edge_key: float(physical_planned_extra_by_edge[edge_key]) for edge_key in final_edge_keys
    }

    final_attempt = final_context.plan_final_requests_registered(
        edge_keys=final_edge_keys,
        planner_requests_by_edge=final_edge_requests,
        min_insertable_extra_um=min_insertable_extra_um,
        search_config=search_config,
        auto_endpoint_inset_um=config.auto_meander_endpoint_inset_um,
    )
    if final_attempt is not None:
        commit_plans, failure_reason, final_planner_elapsed_s, final_planner_calls, mode = (
            final_attempt
        )
        final_planning_mode = mode
        if commit_plans:
            chunks_by_edge = Counter(edge_key for edge_key, *_ in commit_plans)
            for selected_edge_key, record, rr, max_bumps in commit_plans:
                if chunks_by_edge[selected_edge_key] > 1:
                    # A record draws one meander. Until 2026-12-02 every chunk
                    # of a split was booked and only the last one drawn: the
                    # layout was short of the booked length without a word.
                    final_failure_by_edge[selected_edge_key] = (
                        f"the final pass split the edge into "
                        f"{chunks_by_edge[selected_edge_key]} meanders; a net can carry one"
                    )
                    continue
                requested = final_edge_requests.get(
                    selected_edge_key,
                    as_float(rr.get("inserted_extra_length_um", 0.0), 0.0),
                )
                final_plan_by_edge.setdefault(selected_edge_key, []).append(
                    (selected_edge_key, record, rr, max_bumps)
                )
                final_context.commit_planned_edge(
                    selected_edge_key=selected_edge_key,
                    record=record,
                    rr=rr,
                    requested=as_float(rr.get("inserted_extra_length_um", requested), requested),
                    max_bumps=max_bumps,
                    search_config=search_config,
                    endpoint_inset_um=as_float(
                        rr.get("endpoint_inset_um", search_config.endpoint_inset_um),
                        search_config.endpoint_inset_um,
                    ),
                )
        elif final_edge_keys:
            final_failure_by_edge[final_edge_keys[0]] = (
                failure_reason or "no exact final aggregate meander candidate found"
            )
    elif final_edge_keys:
        final_failure_by_edge[final_edge_keys[0]] = (
            "Rust registered PLM planner could not prepare final aggregate input"
        )

    if final_plan_by_edge:
        # Counted when a plan of the final pass is taken. A split edge is
        # refused above; the other edges of the same result are taken, and
        # they come from the pass that plans edge by edge.
        _count_planning_mode(final_planning_mode)

    total_inserted = _settle_requirements_with_final_plans(
        selected_requirements, final_plan_by_edge, final_failure_by_edge, final_edge_requests
    )

    total_physical_inserted = sum(
        as_float(rr.get("inserted_extra_length_um", 0.0), 0.0)
        for final_plans in final_plan_by_edge.values()
        for _, _, rr, _ in final_plans
    )
    realized_extra_by_edge: dict[RoutedEdgeKey, float] = {}
    for edge_key, final_plans in final_plan_by_edge.items():
        realized = sum(
            as_float(rr.get("inserted_extra_length_um", 0.0), 0.0) for _, _, rr, _ in final_plans
        )
        if realized > EXACT_MEANDER_EPS_UM:
            realized_extra_by_edge[edge_key] = realized
    return _FinalMeanderPlanningResult(
        updated_records=[
            final_context.updated.get(_record_edge_key(record), record)
            for record in routed_net_records
        ],
        total_inserted=total_inserted,
        total_physical_inserted=total_physical_inserted,
        realized_extra_by_edge=realized_extra_by_edge,
        planning_mode=final_planning_mode,
        planner_calls=final_planner_calls,
        planner_elapsed_s=final_planner_elapsed_s,
        final_context=final_context,
    )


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


class _Choice(NamedTuple):
    """What the planner chose for one requirement."""

    candidate: DelayInsertionCandidate
    #: the extra length the requirement is credited (um)
    credit: float
    #: the requirement edges the choice satisfies
    affected_edges: tuple[RoutedEdgeKey, ...]
    #: the extra length the candidate's edges already carried (um)
    existing_physical_extra: float


@dataclass
class _SelectionPass:
    """The selection pass: per requirement, in order, the planner decides how it is met.

    A requirement is credited with what earlier requirements already
    inserted on its edge. The pass keeps what the final pass needs: the
    chosen requirements and, per physical edge in planning order, the
    total extra length to insert.
    """

    context: _MeanderPlannerContext
    config: MeanderInsertionConfig
    search_config: _MeanderSearchConfig
    #: the least extra length a meander can add (um): four 90-degree bends
    min_insertable_extra_um: float
    #: per requirement edge, the length it misses (um)
    requirement_missing_by_edge: Mapping[RoutedEdgeKey, float]
    requirement_delay_candidates: Mapping[RoutedEdgeKey, Iterable[DelayInsertionCandidate]] | None
    #: None without ``debug_meanders``
    profile: MeanderPlanningProfile | None
    results: list[MeanderEdgeReport] = field(default_factory=list)
    #: the requests below the least insertable length, summed (um)
    total_disregarded: float = 0.0
    #: per requirement edge, what the requirements so far are credited (um)
    credited_by_requirement_edge: dict[RoutedEdgeKey, float] = field(default_factory=dict)
    physical_planned_extra_by_edge: dict[RoutedEdgeKey, float] = field(default_factory=dict)
    physical_edge_order: list[RoutedEdgeKey] = field(default_factory=list)
    selected_requirements: list[_SelectedMeanderRequirement] = field(default_factory=list)

    def select(self, req: MissingLengthRequirement) -> None:
        """Decide one requirement and report it in `results`."""
        edge_key = req.edge_key
        requested = _normalize_minimum_insertable_request(
            max(
                0.0,
                float(req.missing_length_um) - self.credited_by_requirement_edge.get(edge_key, 0.0),
            ),
            minimum_insertable_extra_um=self.min_insertable_extra_um,
        )
        if requested <= EXACT_MEANDER_EPS_UM:
            return
        entry = MeanderEdgeReport(
            edge=edge_key,
            requested_extra_length_um=requested,
            status="no_candidate",
            reason="no_matching_routed_record",
            unmatched_length_um=requested,
        )
        self.results.append(entry)
        if requested < self.min_insertable_extra_um:
            self.total_disregarded += requested
            entry.status = "below_minimum_bump"
            entry.reason = (
                "requested extra length is below the four-90-degree-bend "
                f"minimum ({self.min_insertable_extra_um:.6g} um)"
            )
            entry.unmatched_length_um = 0.0
            return
        work_items = self._work_items(req, requested)
        outcome = self.context.plan_requirement_requests_registered(
            work_items=work_items,
            split_edge_key=edge_key,
            split_requested=requested,
            min_insertable_extra_um=self.min_insertable_extra_um,
            search_config=self.search_config,
            auto_endpoint_inset_um=self.config.auto_meander_endpoint_inset_um,
        )
        if self.profile is not None:
            self.profile.planner_calls += outcome.edge_calls
            self.profile.planner_elapsed_s += outcome.elapsed_s
            _record_requirement_attempt(
                self.profile,
                edge_key=edge_key,
                requested=requested,
                work_items=work_items,
                outcome=outcome,
            )
        choice = _choice_of(outcome, work_items, edge_key, requested)
        if choice is None:
            entry.status = "no_candidate"
            entry.reason = outcome.reason
            entry.candidate_requests = _candidate_requests(work_items, edge_key, requested, outcome)
            return
        self._commit(entry, requested, choice, outcome)

    def _work_items(
        self, req: MissingLengthRequirement, requested: float
    ) -> list[_CandidateWorkItem]:
        """The request vector: one work item per candidate, each edge asked
        for its new total (the credit plus what it already carries)."""
        work_items: list[_CandidateWorkItem] = []
        for candidate in _candidates_for_requirement(
            req,
            requirement_delay_candidates=self.requirement_delay_candidates,
        ):
            affected_edges = candidate.affected_requirement_edge_keys or (req.edge_key,)
            remaining_for_affected = [
                max(
                    0.0,
                    self.requirement_missing_by_edge.get(affected_edge, requested)
                    - self.credited_by_requirement_edge.get(affected_edge, 0.0),
                )
                for affected_edge in affected_edges
            ]
            if not remaining_for_affected:
                continue
            candidate_requested = _normalize_minimum_insertable_request(
                min(float(candidate.extra_length_um), min(remaining_for_affected)),
                minimum_insertable_extra_um=self.min_insertable_extra_um,
            )
            existing_physical_extra = max(
                (
                    self.physical_planned_extra_by_edge.get(candidate_edge, 0.0)
                    for candidate_edge in candidate.edge_keys
                ),
                default=0.0,
            )
            already_satisfied = candidate_requested <= EXACT_MEANDER_EPS_UM
            work_items.append(
                _CandidateWorkItem(
                    candidate=candidate,
                    affected_edges=tuple(affected_edges),
                    requests_by_edge={
                        candidate_edge: candidate_requested
                        + self.physical_planned_extra_by_edge.get(candidate_edge, 0.0)
                        for candidate_edge in candidate.edge_keys
                    },
                    credit_extra_length=0.0 if already_satisfied else candidate_requested,
                    existing_physical_extra_length=existing_physical_extra,
                    already_satisfied=already_satisfied,
                )
            )
        return work_items

    def _commit(
        self,
        entry: MeanderEdgeReport,
        requested: float,
        choice: _Choice,
        outcome: _RequirementPlanOutcome,
    ) -> None:
        """Report the planned requirement and credit the edges its choice satisfies."""
        edge_key = entry.edge
        physical_total_by_edge: dict[RoutedEdgeKey, float] = {}
        for planned_edge, _record, rr, _max_bumps in outcome.plans:
            physical_total_by_edge[planned_edge] = physical_total_by_edge.get(
                planned_edge, 0.0
            ) + as_float(rr.get("inserted_extra_length_um", 0.0), 0.0)
        entry.status = "planned"
        entry.reason = ""
        # what was asked of the candidates is kept for a requirement without a plan only
        entry.candidate_requests = ()
        entry.inserted_extra_length_um = choice.credit
        entry.physical_inserted_extra_length_um = sum(physical_total_by_edge.values())
        entry.unmatched_length_um = 0.0
        entry.candidate_reason = choice.candidate.reason
        entry.planned_edges = tuple(planned_edge for planned_edge, *_ in outcome.plans)
        entry.planner_requested_extra_length_um = max(
            physical_total_by_edge.values(), default=choice.credit
        )
        entry.existing_physical_extra_length_um = choice.existing_physical_extra
        entry.plan = outcome.plans[0][2]
        for affected_edge in choice.affected_edges:
            self.credited_by_requirement_edge[affected_edge] = (
                self.credited_by_requirement_edge.get(affected_edge, 0.0) + choice.credit
            )
        for planned_edge, physical_total in physical_total_by_edge.items():
            self.physical_planned_extra_by_edge[planned_edge] = physical_total
            if planned_edge not in self.physical_edge_order:
                self.physical_edge_order.append(planned_edge)
        virtual_entries: list[MeanderEdgeReport] = []
        for affected_edge in choice.affected_edges:
            if affected_edge == edge_key:
                continue
            virtual_entry = MeanderEdgeReport(
                edge=affected_edge,
                requested_extra_length_um=requested,
                status=entry.status,
                satisfied_by_requirement_edge=edge_key,
            )
            _mirror_entry(entry, virtual_entry)
            self.results.append(virtual_entry)
            virtual_entries.append(virtual_entry)
        self.selected_requirements.append(
            _SelectedMeanderRequirement(
                entry=entry,
                virtual_entries=virtual_entries,
                edge_key=edge_key,
                affected_edges=choice.affected_edges,
                physical_edges=tuple(physical_total_by_edge.keys()),
                credit_extra_length=choice.credit,
            )
        )


def _candidate_requests(
    work_items: list[_CandidateWorkItem],
    edge_key: RoutedEdgeKey,
    requested: float,
    outcome: _RequirementPlanOutcome,
) -> tuple[MeanderCandidateRequest, ...]:
    """What the planner was asked for a requirement it could not place.

    One entry per candidate that was in the planner's call, with the total
    asked of each of its nets, and after them the split over the runs of
    the requirement's own net (`SPLIT_OVER_RUNS`) when the call asked for
    it. A candidate that was not in the call, and a split that was not
    asked for, is no entry: the list holds what was tried, nothing else.
    """
    requests = [
        MeanderCandidateRequest(
            reason=work_items[work_index].candidate.reason,
            edges=tuple(work_items[work_index].candidate.edge_keys),
            requested_total_um=tuple(
                float(work_items[work_index].requests_by_edge.get(candidate_edge, 0.0))
                for candidate_edge in work_items[work_index].candidate.edge_keys
            ),
            requested_for_requirement_um=float(work_items[work_index].credit_extra_length),
        )
        for work_index in outcome.asked_work_indices
    ]
    if outcome.split_asked:
        requests.append(
            MeanderCandidateRequest(
                reason=SPLIT_OVER_RUNS,
                edges=(edge_key,),
                requested_total_um=(requested,),
                requested_for_requirement_um=requested,
            )
        )
    return tuple(requests)


def _room_edges(
    requirements: list[MissingLengthRequirement],
    requirement_delay_candidates: Mapping[RoutedEdgeKey, Iterable[DelayInsertionCandidate]] | None,
) -> list[RoutedEdgeKey]:
    """The nets that may take a requirement's length, each once, in the order of the requirements.

    Per requirement its own net and the nets of its candidates.
    """
    edges: dict[RoutedEdgeKey, None] = {}
    for req in requirements:
        if float(req.missing_length_um) <= EXACT_MEANDER_EPS_UM:
            continue
        edges[req.edge_key] = None
        for candidate in _candidates_for_requirement(
            req, requirement_delay_candidates=requirement_delay_candidates
        ):
            edges.update(dict.fromkeys(candidate.edge_keys))
    return list(edges)


def _choice_of(
    outcome: _RequirementPlanOutcome,
    work_items: list[_CandidateWorkItem],
    edge_key: RoutedEdgeKey,
    requested: float,
) -> _Choice | None:
    """The planner's choice: the split of the edge's own route, a candidate, or None."""
    if outcome.split_part_count is not None:
        return _Choice(
            candidate=DelayInsertionCandidate(
                requirement_edge_key=edge_key,
                edge_keys=(edge_key,),
                extra_length_um=requested,
                reason=SPLIT_OVER_RUNS,
                affected_requirement_edge_keys=(edge_key,),
            ),
            credit=requested,
            affected_edges=(edge_key,),
            existing_physical_extra=0.0,
        )
    if outcome.selected_work_index is None:
        return None
    selected_item = work_items[outcome.selected_work_index]
    return _Choice(
        candidate=selected_item.candidate,
        credit=selected_item.credit_extra_length,
        affected_edges=selected_item.affected_edges,
        existing_physical_extra=selected_item.existing_physical_extra_length,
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

    Selection pass: for each requirement (in order, each credited with what
    earlier requirements already inserted on its edge) one Rust call decides
    among its candidates and the same-edge split (`_SelectionPass`). Final
    pass: one Rust call plans every physical edge's total and the plans are
    committed to the records. With ``debug_meanders`` the report carries a
    ``MeanderPlanningProfile``; without it no timer, counter or attempt list
    is built.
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
    normalized_requested_values = [
        _normalize_minimum_insertable_request(
            float(req.missing_length_um),
            minimum_insertable_extra_um=min_insertable_extra_um,
        )
        for req in requirements
    ]
    total_requested = sum(
        requested
        for requested in normalized_requested_values
        if requested >= min_insertable_extra_um
    )
    selection = _SelectionPass(
        context=context,
        config=config,
        search_config=search_config,
        min_insertable_extra_um=min_insertable_extra_um,
        requirement_missing_by_edge=_requirement_missing_by_edge(requirements),
        requirement_delay_candidates=requirement_delay_candidates,
        profile=MeanderPlanningProfile() if debug_meanders else None,
    )
    t_room_start = time.perf_counter()
    room = context.room_of(
        _room_edges(requirements, requirement_delay_candidates),
        search_config=search_config,
        auto_endpoint_inset_um=config.auto_meander_endpoint_inset_um,
    )
    if selection.profile is not None:
        selection.profile.room_elapsed_s = time.perf_counter() - t_room_start
    for req in requirements:
        selection.select(req)

    final_result = _plan_and_commit_final_physical_meanders(
        rust_backend=rust_backend,
        routed_net_records=routed_net_records,
        space=space,
        config=config,
        search_config=search_config,
        selection=_MeanderSelection(
            requirements=selection.selected_requirements,
            physical_edge_order=selection.physical_edge_order,
            physical_planned_extra_by_edge=selection.physical_planned_extra_by_edge,
        ),
        debug_meanders=debug_meanders,
    )
    profile = selection.profile
    if profile is not None:
        _fill_run_profile(
            profile,
            selection_profile=context.profile,
            final_result=final_result,
            search_config=search_config,
        )
    return (
        final_result.updated_records,
        MeanderInsertionReport(
            results=selection.results,
            total_requested_extra_length_um=float(total_requested),
            total_inserted_extra_length_um=float(final_result.total_inserted),
            total_physical_inserted_extra_length_um=float(final_result.total_physical_inserted),
            total_disregarded_extra_length_um=float(selection.total_disregarded),
            unmatched_length_um=float(max(0.0, total_requested - final_result.total_inserted)),
            realized_extra_by_edge=final_result.realized_extra_by_edge,
            minimum_insertable_extra_length_um=float(min_insertable_extra_um),
            final_planning_mode=final_result.planning_mode,
            profile=profile,
            room=room,
        ),
    )


def _fill_run_profile(
    profile: MeanderPlanningProfile,
    *,
    selection_profile: _ContextProfile | None,
    final_result: _FinalMeanderPlanningResult,
    search_config: _MeanderSearchConfig,
) -> None:
    """The run's timers: the two contexts' setup and Rust splits, the final pass, the commits."""
    final_profile = final_result.final_context.profile
    profile.planner_calls += final_result.planner_calls
    profile.planner_elapsed_s += final_result.planner_elapsed_s
    profile.final_planner_calls = final_result.planner_calls
    profile.final_planner_elapsed_s = final_result.planner_elapsed_s
    profile.search_config = _meander_search_config_to_debug_dict(search_config)
    if final_profile is None or selection_profile is None:
        return
    profile.commit_elapsed_s = final_profile.commit_elapsed_s
    profile.setup_profile = _merged_numeric_profiles(
        selection_profile.setup_profile, final_profile.setup_profile
    )
    profile.selection_setup_profile = selection_profile.setup_profile
    profile.final_setup_profile = final_profile.setup_profile
    profile.commit_profile = final_profile.commit_profile
    profile.rust_planner_profile = _merged_numeric_profiles(
        selection_profile.rust_planner_profile, final_profile.rust_planner_profile
    )
    profile.rust_wrapper_profile = _merged_numeric_profiles(
        selection_profile.rust_wrapper_profile, final_profile.rust_wrapper_profile
    )


def _record_requirement_attempt(
    profile: MeanderPlanningProfile,
    *,
    edge_key: RoutedEdgeKey,
    requested: float,
    work_items: list[_CandidateWorkItem],
    outcome: _RequirementPlanOutcome,
) -> None:
    """The debug record of one requirement: its request vector and what Rust decided."""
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
    split_tried = outcome.split_part_count is not None or any(
        status.candidate_reason == SPLIT_OVER_RUNS for status in outcome.candidate_statuses
    )
    if split_tried:
        split_status = "planned" if outcome.split_part_count is not None else "no_candidate"
        candidates.append(
            {
                "candidate_reason": SPLIT_OVER_RUNS,
                "edges": [edge_key_to_dict(edge_key)],
                "requested_extra_lengths_um": [float(requested)],
                "split_part_count": outcome.split_part_count,
                "status": split_status,
                "reason": outcome.reason if split_status == "no_candidate" else "",
            }
        )
        _record_candidate_profile(
            profile.candidate_profile,
            reason=SPLIT_OVER_RUNS,
            status=split_status,
            edge_count=outcome.split_part_count or 1,
            edge_calls=0,
            elapsed_s=0.0,
        )
    if outcome.split_part_count is not None:
        selected_reason: str | None = SPLIT_OVER_RUNS
    elif outcome.selected_work_index is not None:
        selected_reason = work_items[outcome.selected_work_index].candidate.reason
    else:
        selected_reason = None
    # the call's cost goes to the candidate that planned (or, failing all, the last tried)
    charged_reason = selected_reason
    if charged_reason is None and candidates:
        charged_reason = str(candidates[-1]["candidate_reason"])
    if charged_reason is not None and charged_reason in profile.candidate_profile:
        charged = profile.candidate_profile[charged_reason]
        charged["edge_calls"] = as_int(charged.get("edge_calls"), 0) + outcome.edge_calls
        charged["elapsed_s"] = as_float(charged.get("elapsed_s"), 0.0) + outcome.elapsed_s
    profile.requirement_attempts.append(
        {
            "edge": edge_key_to_dict(edge_key),
            "requested_extra_length_um": float(requested),
            "planner_edge_calls": int(outcome.edge_calls),
            "planning_elapsed_s": float(outcome.elapsed_s),
            "selected_candidate_reason": selected_reason,
            "reason": outcome.reason,
            "candidates": candidates,
        }
    )

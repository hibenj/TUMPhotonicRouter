"""Post-route verification for photonic waveguide routing."""

from __future__ import annotations

import math
from collections.abc import Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any, Literal, NamedTuple

import klayout.db as kdb
import numpy as np
import shapely
from gdsfactory.component import Component
from shapely.geometry import LineString, Point

from photonic_router.records.polygon_realization import (
    RealizationRouter,
    realization_router,
    realized_record_polygons,
)
from photonic_router.records.route_types import RoutedNetRecord

Layer = tuple[int, int]
PortEndpoint = tuple[str, str]
RouteKey = tuple[str, PortEndpoint, PortEndpoint]
NetIdPair = tuple[int, int]


@dataclass(frozen=True)
class PhotonicVerificationIssue:
    """One finding of the photonic verification.

    `code` names the check that found it (`missing_route_record`,
    `empty_route_geometry`, ...) and `message` says it in a sentence.
    `severity` is "error" or "warning"; only errors make the verification
    fail. `net_name` is the net concerned, when there is one, and `details`
    carries data specific to the check.
    """

    code: str
    message: str
    severity: str = "error"
    net_name: str | None = None
    details: dict[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class PhotonicVerificationResult:
    """What `verify_photonic_routing` returns: every issue found and the run's metrics."""

    issues: tuple[PhotonicVerificationIssue, ...]
    metrics: dict[str, object]

    @property
    def success(self) -> bool:
        """Whether no issue of severity "error" was found; warnings do not count."""
        return self.error_count == 0

    @property
    def error_count(self) -> int:
        """The number of issues of severity "error"."""
        return sum(1 for issue in self.issues if issue.severity == "error")

    @property
    def warning_count(self) -> int:
        """The number of issues of severity "warning"."""
        return sum(1 for issue in self.issues if issue.severity == "warning")

    def as_dict(self) -> dict[str, object]:
        """The result as a JSON-serializable dict, provided metrics and details are.

        Carries `success`, the two counts, a copy of the metrics and one dict
        per issue with the issue's five fields.
        """
        return {
            "success": self.success,
            "error_count": self.error_count,
            "warning_count": self.warning_count,
            "metrics": dict(self.metrics),
            "issues": [
                {
                    "code": issue.code,
                    "message": issue.message,
                    "severity": issue.severity,
                    "net_name": issue.net_name,
                    "details": dict(issue.details),
                }
                for issue in self.issues
            ],
        }


@dataclass(frozen=True)
class RealizedRouteGeometry:
    """How the routes under verification were realized into polygons, and where."""

    #: (width cells, height cells, grid size um, origin x um, origin y um)
    realization_grid_spec: tuple[int, int, float, float, float]
    route_width_um: float = 0.5
    route_layer: Layer = (1, 0)
    #: layers whose shapes a route must not touch
    obstacle_layers: Iterable[Layer] = ((1, 0),)
    #: the die the routes may use; None does not check it
    routable_bbox_um: tuple[float, float, float, float] | None = None


@dataclass(frozen=True)
class LegalCrossings:
    """Where two routes may overlap: the crossings the plan placed."""

    #: polygons any pair of routes may overlap in
    overlap_polygons_um: Iterable[Iterable[tuple[float, float]]] = ()
    #: polygons one pair of nets may overlap in
    overlap_polygons_by_net_id_pair_um: (
        Mapping[NetIdPair, Iterable[Iterable[tuple[float, float]]]] | None
    ) = None
    #: the placed crossing components, as a record or as the footprint polygon
    component_footprints_um: Iterable[Mapping[str, object] | Iterable[tuple[float, float]]] = ()


@dataclass(frozen=True)
class VerificationChecks:
    """Which checks run, and the areas and radii below which a finding is ignored."""

    check_route_coverage: bool = True
    check_endpoint_connectivity: bool = True
    #: None uses the larger of the route width and the grid size
    port_contact_radius_um: float | None = None
    port_obstacle_exemption_radius_um: float = 25.0
    min_route_overlap_area_um2: float = 0.05
    #: Measured on `main` at b4511b92 on 2026-12-14 (issue 179), on 23 public
    #: circuits in their default configuration, 2,761 nets: no route needs
    #: any overlap outside the shapes of its own two instances, so the need
    #: is 0. The smallest wrong clip found by hand is
    #: 0.125 um2. The margin is for slivers of polygon rounding; the largest
    #: seen is 0.0015 um2, and those lie on the route's own instance.
    min_obstacle_overlap_area_um2: float = 0.01
    min_crossing_component_route_overlap_area_um2: float = 0.25
    min_crossing_component_overlap_area_um2: float = 0.25
    #: the resolved `waveguide_clearance_um` of the run: a route closer than
    #: this to a route-layer shape of a foreign instance is a warning
    waveguide_clearance_um: float = 0.0


def _crossing_clip_plan_info(
    polygons_by_net_id_pair_um: Mapping[tuple[int, int], Iterable[object]],
) -> Mapping[str, object] | None:
    """The legal crossing polygons as the crossing plan record the realization clips by.

    One ``legal_verification_clip`` intersection per polygon; a pair whose
    net ids are not integers is left out. None without any polygon.
    """

    crossing_clip_intersections: list[dict[str, object]] = []
    for pair, polygons in polygons_by_net_id_pair_um.items():
        try:
            net_id_a = int(pair[0])
            net_id_b = int(pair[1])
        except (TypeError, ValueError, IndexError):
            continue
        for polygon in polygons:
            crossing_clip_intersections.append(
                {
                    "classification": "legal_verification_clip",
                    "net_id_a": net_id_a,
                    "net_id_b": net_id_b,
                    "crossing_footprint_polygon_um": polygon,
                }
            )
    return (
        {"enabled": True, "realized_intersections": crossing_clip_intersections}
        if crossing_clip_intersections
        else None
    )


def verify_photonic_routing(
    routed_layout: Component,
    schematic: Any,
    *,
    routed_net_records: Iterable[RoutedNetRecord],
    geometry: RealizedRouteGeometry,
    unrouted_layout: Component | None = None,
    crossings: LegalCrossings | None = None,
    checks: VerificationChecks | None = None,
) -> PhotonicVerificationResult:
    """Verify routed optical topology and realized waveguide geometry.

    The topology check compares the routed records against
    ``schematic.netlist.routes``. Geometry checks are performed on the realized
    polygons for each route, so post-processing such as endpoint correction and
    path-length meanders is covered.

    A route may lie on a shape of an obstacle layer in two places only: in a
    legal crossing region, and inside the window around one of its two ports
    on a shape of the instance that port belongs to. The instances are the
    top-level instances of ``unrouted_layout``, compared by name with
    ``record.source.instance`` and ``record.target.instance``; without
    ``unrouted_layout`` they are those of ``routed_layout``, whose route
    layer is not checked. A shape drawn in the top cell belongs to no
    instance, and a record whose instance name no instance of the layout
    carries has no shape of its own: nothing is legal inside that port's
    window.
    """
    crossings = crossings if crossings is not None else LegalCrossings()
    checks = checks if checks is not None else VerificationChecks()
    port_contact_radius_um = checks.port_contact_radius_um
    route_width_um = float(geometry.route_width_um)
    if route_width_um <= 0.0:
        raise ValueError("route_width_um must be > 0")
    if port_contact_radius_um is None:
        port_contact_radius_um = max(route_width_um, float(geometry.realization_grid_spec[2]))

    records = tuple(routed_net_records)
    issues: list[PhotonicVerificationIssue] = []
    expected_keys = _expected_route_keys(schematic)
    actual_keys = [_record_key(record) for record in records]

    if checks.check_route_coverage:
        _verify_record_coverage(issues, expected_keys, actual_keys)

    dbu = _component_dbu(routed_layout)
    all_port_contact_windows = kdb.Region()
    route_obstacle_windows_by_key: dict[RouteKey, tuple[_PortWindow, ...]] = {}
    non_route_obstacle_windows_by_key: dict[RouteKey, tuple[_PortWindow, ...]] = {}
    legal_route_overlap_region = _polygons_region_um(crossings.overlap_polygons_um, dbu)
    legal_route_overlap_regions_by_pair = _polygon_regions_by_pair_um(
        crossings.overlap_polygons_by_net_id_pair_um or {},
        dbu,
    )
    route_regions_by_key: dict[RouteKey, kdb.Region] = {}
    record_by_key: dict[RouteKey, RoutedNetRecord] = {}
    net_id_by_key: dict[RouteKey, int] = {}
    crossing_component_footprints = tuple(crossings.component_footprints_um)
    crossing_clip_plan_info = _crossing_clip_plan_info(
        crossings.overlap_polygons_by_net_id_pair_um or {}
    )

    # No router is built for the realization: the kernel's method reads
    # nothing of one. A router per record cost 13 s of 26 s on Benes 64x64
    # with the tile router (5,824 records, profiled 2026-09-25); one router
    # per pass followed, and since 2026-12-08 none.
    router = realization_router()
    for record in records:
        key = _record_key(record)
        if key in record_by_key:
            continue
        record_by_key[key] = record
        if record.net_id is not None:
            net_id_by_key[key] = int(record.net_id)
        route_region = _realized_record_region(
            record,
            route_width_um=route_width_um,
            realization_grid_spec=geometry.realization_grid_spec,
            dbu=dbu,
            router=router,
            crossing_plan_info=crossing_clip_plan_info,
        )
        route_regions_by_key[key] = route_region
        _verify_record_connectivity(
            issues,
            record,
            route_region,
            dbu=dbu,
            port_contact_radius_um=float(port_contact_radius_um),
            check_endpoint_connectivity=checks.check_endpoint_connectivity,
        )
        all_port_contact_windows += _record_port_windows_region(
            record,
            dbu=dbu,
            radius_um=float(port_contact_radius_um),
        )
        obstacle_port_contact_radius_um = min(
            float(port_contact_radius_um),
            float(checks.port_obstacle_exemption_radius_um),
        )
        route_obstacle_windows_by_key[key] = _record_port_windows(
            record,
            dbu=dbu,
            radius_um=max(0.0, obstacle_port_contact_radius_um),
        )
        non_route_obstacle_windows_by_key[key] = _record_port_windows(
            record,
            dbu=dbu,
            radius_um=max(
                float(port_contact_radius_um),
                float(checks.port_obstacle_exemption_radius_um),
            ),
        )

    cross_net_overlap_count = _verify_cross_net_route_overlaps(
        issues,
        route_regions_by_key,
        dbu=dbu,
        legal_overlap_region=_combined_region(
            all_port_contact_windows,
            legal_route_overlap_region,
        ),
        net_id_by_key=net_id_by_key,
        legal_overlap_regions_by_net_id_pair=legal_route_overlap_regions_by_pair,
        min_overlap_area_um2=float(checks.min_route_overlap_area_um2),
    )
    normalized_obstacle_layers = tuple(
        _normalize_layer(layer) for layer in geometry.obstacle_layers
    )
    obstacle_sources = _ObstacleSources(
        obstacle_component=unrouted_layout,
        routed_layout=routed_layout,
        route_layer=geometry.route_layer,
        obstacle_layers=normalized_obstacle_layers,
    )
    legal_obstacle_overlaps = _LegalOverlaps(
        everywhere=legal_route_overlap_region,
        by_key=route_obstacle_windows_by_key,
        by_layer={
            layer: non_route_obstacle_windows_by_key
            for layer in normalized_obstacle_layers
            if layer != _normalize_layer(geometry.route_layer)
        },
    )
    obstacle_overlap_count = _verify_route_obstacle_overlaps(
        issues,
        route_regions_by_key,
        obstacles=obstacle_sources,
        legal=legal_obstacle_overlaps,
        dbu=dbu,
        min_overlap_area_um2=float(checks.min_obstacle_overlap_area_um2),
    )
    crossing_component_route_overlap_count = _verify_crossing_component_route_overlaps(
        issues,
        route_regions_by_key,
        crossing_component_footprints,
        dbu=dbu,
        min_overlap_area_um2=float(checks.min_crossing_component_route_overlap_area_um2),
    )
    crossing_component_overlap_count = _verify_crossing_component_overlaps(
        issues,
        crossing_component_footprints,
        dbu=dbu,
        min_overlap_area_um2=float(checks.min_crossing_component_overlap_area_um2),
    )
    self_intersecting_route_count = _verify_self_intersecting_routes(
        issues,
        record_by_key.values(),
    )
    outside_chip_route_count = _verify_routes_inside_routable_bbox(
        issues,
        record_by_key.values(),
        routable_bbox_um=geometry.routable_bbox_um,
        tolerance_um=0.5 * float(geometry.realization_grid_spec[2]) + 1e-6,
    )

    # After every check that can append an error: the warnings come last.
    nearest, shortfall_count = _verify_foreign_shape_distances(
        issues,
        route_regions_by_key,
        obstacles=obstacle_sources,
        legal=legal_obstacle_overlaps,
        dbu=dbu,
        clearance_um=float(checks.waveguide_clearance_um),
    )

    return PhotonicVerificationResult(
        issues=tuple(issues),
        metrics={
            "expected_route_count": len(expected_keys),
            "routed_record_count": len(records),
            "unique_routed_record_count": len(set(actual_keys)),
            "cross_net_waveguide_overlap_count": cross_net_overlap_count,
            "waveguide_obstacle_overlap_count": obstacle_overlap_count,
            "crossing_component_route_overlap_count": (crossing_component_route_overlap_count),
            "crossing_component_overlap_count": crossing_component_overlap_count,
            "self_intersecting_route_count": self_intersecting_route_count,
            "outside_chip_route_count": outside_chip_route_count,
            "waveguide_clearance_um": float(checks.waveguide_clearance_um),
            "foreign_distance_shortfall_count": shortfall_count,
            "smallest_foreign_distance_um": nearest.distance_um if nearest else None,
            "smallest_foreign_distance_net": nearest.key[0] if nearest else None,
            "smallest_foreign_distance_instance": nearest.instance if nearest else None,
        },
    )


def _expected_route_keys(schematic: Any) -> set[RouteKey]:
    routes = getattr(getattr(schematic, "netlist", None), "routes", {})
    expected: set[RouteKey] = set()
    for net_name, bundle in routes.items():
        links = getattr(bundle, "links", {})
        for port1_spec, port2_spec in links.items():
            expected.add(
                (
                    str(net_name),
                    _parse_port_spec(str(port1_spec)),
                    _parse_port_spec(str(port2_spec)),
                )
            )
    return expected


def _parse_port_spec(port_spec: str) -> PortEndpoint:
    instance, port = port_spec.split(",", 1)
    return instance, port


def _record_key(record: RoutedNetRecord) -> RouteKey:
    return (
        record.net_name,
        (record.source.instance, record.source.port),
        (record.target.instance, record.target.port),
    )


def _verify_record_coverage(
    issues: list[PhotonicVerificationIssue],
    expected_keys: set[RouteKey],
    actual_keys: list[RouteKey],
) -> None:
    actual_key_set = set(actual_keys)
    duplicate_keys = sorted(key for key in actual_key_set if actual_keys.count(key) > 1)
    for key in sorted(expected_keys - actual_key_set):
        issues.append(
            PhotonicVerificationIssue(
                code="missing_route_record",
                message=f"No routed record was produced for {key[0]} {key[1]} -> {key[2]}.",
                net_name=key[0],
                details={"source": key[1], "target": key[2]},
            )
        )
    for key in sorted(actual_key_set - expected_keys):
        issues.append(
            PhotonicVerificationIssue(
                code="extra_route_record",
                message=f"Unexpected routed record for {key[0]} {key[1]} -> {key[2]}.",
                net_name=key[0],
                details={"source": key[1], "target": key[2]},
            )
        )
    for key in duplicate_keys:
        issues.append(
            PhotonicVerificationIssue(
                code="duplicate_route_record",
                message=f"Duplicate routed records were produced for {key[0]}.",
                net_name=key[0],
                details={"source": key[1], "target": key[2]},
            )
        )


def _realized_record_region(
    record: RoutedNetRecord,
    *,
    route_width_um: float,
    realization_grid_spec: tuple[int, int, float, float, float],
    dbu: float,
    router: RealizationRouter,
    crossing_plan_info: Mapping[str, object] | None = None,
) -> kdb.Region:
    # The region comes straight from the router's polygon, with no scratch
    # `Component`/`add_polygon`/`get_polygons` round trip (measured
    # 2026-09-25: that was 12 s of the 26 s on Benes 64x64
    # the tile router). `realized_record_polygons` is proven bit-identical to
    # that round trip by
    # `tests/test_photonic_verification.py::test_realized_record_region_equals_component_path`.
    polygons = realized_record_polygons(
        record,
        route_width_um=route_width_um,
        realization_grid_spec=realization_grid_spec,
        dbu=dbu,
        router=router,
        crossing_plan_info=crossing_plan_info,
    )
    region = kdb.Region()
    for polygon in polygons:
        region.insert(polygon)
    return region


def _verify_record_connectivity(
    issues: list[PhotonicVerificationIssue],
    record: RoutedNetRecord,
    route_region: kdb.Region,
    *,
    dbu: float,
    port_contact_radius_um: float,
    check_endpoint_connectivity: bool = True,
) -> None:
    if route_region.is_empty():
        issues.append(
            PhotonicVerificationIssue(
                code="empty_route_geometry",
                message=f"Route geometry for {record.net_name} is empty.",
                net_name=record.net_name,
            )
        )
        return
    if not check_endpoint_connectivity:
        return
    if record.endpoint_correction_error is not None:
        issues.append(
            PhotonicVerificationIssue(
                code="endpoint_correction_error",
                message=record.endpoint_correction_error,
                net_name=record.net_name,
            )
        )
    if not record.corrected_centerline_um:
        issues.append(
            PhotonicVerificationIssue(
                code="missing_corrected_centerline",
                message=f"Route {record.net_name} has no corrected centerline.",
                net_name=record.net_name,
            )
        )

    _verify_one_port_connection(
        issues,
        record,
        route_region,
        dbu=dbu,
        role="source",
        port_contact_radius_um=port_contact_radius_um,
    )
    _verify_one_port_connection(
        issues,
        record,
        route_region,
        dbu=dbu,
        role="target",
        port_contact_radius_um=port_contact_radius_um,
    )


def _verify_one_port_connection(
    issues: list[PhotonicVerificationIssue],
    record: RoutedNetRecord,
    route_region: kdb.Region,
    *,
    dbu: float,
    role: Literal["source", "target"],
    port_contact_radius_um: float,
) -> None:
    """Check that the route of ``record`` meets its source or target port.

    Appends an issue when the record has no centre for that port, when
    ``route_region`` does not touch the square of half side
    ``port_contact_radius_um`` around the centre, or when the corrected
    centerline ends farther from the centre than that radius.
    """

    if role == "source":
        center_um, endpoint = record.source_port_center_um, record.source
    else:
        center_um, endpoint = record.target_port_center_um, record.target
    if center_um is None:
        issues.append(
            PhotonicVerificationIssue(
                code=f"{role}_port_center_missing",
                message=f"{role.title()} port center is missing for {record.net_name}.",
                net_name=record.net_name,
                details={"instance": endpoint.instance, "port": endpoint.port},
            )
        )
        return
    port_box = _box_region_around(center_um, port_contact_radius_um, dbu)
    if (route_region & port_box).is_empty():
        issues.append(
            PhotonicVerificationIssue(
                code=f"{role}_port_not_connected",
                message=(
                    f"Route {record.net_name} does not touch {role} port "
                    f"{endpoint.instance},{endpoint.port}."
                ),
                net_name=record.net_name,
                details={
                    "instance": endpoint.instance,
                    "port": endpoint.port,
                    "center_um": center_um,
                    "contact_radius_um": port_contact_radius_um,
                },
            )
        )
    if record.corrected_centerline_um:
        expected_point = (
            record.corrected_centerline_um[0]
            if role == "source"
            else record.corrected_centerline_um[-1]
        )
        distance = math.hypot(
            float(expected_point[0]) - float(center_um[0]),
            float(expected_point[1]) - float(center_um[1]),
        )
        if distance > max(port_contact_radius_um, 1.0e-6):
            issues.append(
                PhotonicVerificationIssue(
                    code=f"{role}_endpoint_mismatch",
                    message=(
                        f"Corrected centerline endpoint for {record.net_name} is "
                        f"{distance:.3f}um away from {role} port."
                    ),
                    net_name=record.net_name,
                    details={
                        "instance": endpoint.instance,
                        "port": endpoint.port,
                        "distance_um": distance,
                        "tolerance_um": port_contact_radius_um,
                    },
                )
            )


def _verify_cross_net_route_overlaps(
    issues: list[PhotonicVerificationIssue],
    route_regions_by_key: dict[RouteKey, kdb.Region],
    *,
    dbu: float,
    legal_overlap_region: kdb.Region,
    net_id_by_key: Mapping[RouteKey, int] | None = None,
    legal_overlap_regions_by_net_id_pair: Mapping[NetIdPair, kdb.Region] | None = None,
    min_overlap_area_um2: float = 0.0,
) -> int:
    overlap_count = 0
    items = [(key, region) for key, region in route_regions_by_key.items() if not region.is_empty()]
    bboxes = [region.bbox() for _key, region in items]
    # Performance pass 2026-09-25: candidate pairs come from a
    # `_BoxBucketIndex` over `bboxes` instead of a quadratic Python double
    # loop -- 209 million pair visits at N = 20,480 records (Benes 128x128
    # the tile router), almost all Python iteration paid before the cheap
    # bbox test below ever ran (a boolean is rare). Before the 2026-09-07
    # bounding-box prefilter this loop paid a region boolean on every pair
    # unconditionally: 663k pairs and 90 s on benes_32x32 in grid mode
    # (1152 routes).
    #
    # Why the issues are identical to the old double loop: that loop
    # visited (i, j) for every i < j in ascending record order and emitted
    # an issue only when box i and box j overlapped or touched. A box is
    # registered in every grid cell its bounding box covers, and a query
    # over box i's bbox visits every cell box i covers, so `index.candidates
    # (left_bbox)` returns every j whose box can meet box i's bbox
    # (conservative coverage), in ascending j (`candidates()` sorts) --
    # a superset of the pairs the old loop tested, filtered here to j > i.
    # The same bbox overlap-or-touch test then filters exactly the same
    # pairs, so the sequence of (i, j) that reaches the boolean below, and
    # therefore the issues appended, is identical.
    index = _BoxBucketIndex(bboxes)
    for index_left, (left_key, left_region) in enumerate(items):
        left_bbox = bboxes[index_left]
        for index_right in index.candidates(left_bbox):
            if index_right <= index_left:
                continue
            right_key, right_region = items[index_right]
            right_bbox = bboxes[index_right]
            if not left_bbox.overlaps(right_bbox) and not left_bbox.touches(right_bbox):
                continue
            allowed_region = legal_overlap_region
            if (
                net_id_by_key is not None
                and legal_overlap_regions_by_net_id_pair is not None
                and left_key in net_id_by_key
                and right_key in net_id_by_key
            ):
                allowed_region = _combined_region(
                    legal_overlap_region,
                    legal_overlap_regions_by_net_id_pair.get(
                        _net_id_pair(net_id_by_key[left_key], net_id_by_key[right_key]),
                        kdb.Region(),
                    ),
                )
            overlap = (left_region & right_region) - allowed_region
            if overlap.is_empty():
                continue
            overlap_area_um2 = _region_area_um2(overlap, dbu)
            if overlap_area_um2 <= float(min_overlap_area_um2):
                continue
            overlap_count += 1
            issues.append(
                PhotonicVerificationIssue(
                    code="cross_net_waveguide_overlap",
                    message=(f"Waveguide for {left_key[0]} overlaps waveguide for {right_key[0]}."),
                    net_name=left_key[0],
                    details={
                        "other_net_name": right_key[0],
                        "overlap_area_um2": overlap_area_um2,
                        "overlap_bbox_um": _region_bbox_um(overlap, dbu),
                    },
                )
            )
    return overlap_count


class _BoxBucketIndex:
    """Uniform grid index over a list of `kdb.Box` bounding boxes.

    Performance pass 2026-09-25: `_verify_route_obstacle_overlaps`
    used to boolean every route against the whole residue (thousands of
    legal crossing-tile overlap polygons under the tile router, on every
    obstacle layer): 510 of 551 s of verification on Benes 64x64. This index
    lets that check ask only the residue polygons whose bounding box can
    possibly meet a route's bounding box; `_verify_cross_net_route_overlaps`
    uses the same index over the route bboxes to find
    candidate pairs instead of a quadratic Python double loop.

    Cell-size decision (2026-09-25): the cell
    size is the larger of the median box extent and
    `ceil(sqrt(area(bbox of all boxes) / n_boxes))`. A query box always lies
    inside the indexed boxes' own bbox, so it covers at most
    `area(query) / cell^2 <= area(bbox of all boxes) / cell^2 <= n_boxes`
    cells -- a query is never worse than a linear scan of the boxes, no
    matter how large the query box is relative to the individual boxes. A
    dense set (Benes crossing tiles: thousands of polygons at one pitch)
    still gets a cell near the tile pitch from the median term; a sparse
    one on a chip-wide bbox (multiportmmi: 42 sub-micron slivers on a
    layer spanning the whole chip) gets a chip-scale cell from the area
    term instead of the tiny median, which is what made a route's bbox
    query cost millions of empty cells before this term was added.
    Registration stays cheap either way because the cell is never smaller
    than the median box extent.
    """

    def __init__(self, boxes: list[kdb.Box]) -> None:
        self._boxes = boxes
        self._cell = self._cell_size(boxes)
        self._buckets: dict[tuple[int, int], list[int]] = {}
        for index, box in enumerate(boxes):
            for grid_x in range(box.left // self._cell, box.right // self._cell + 1):
                for grid_y in range(box.bottom // self._cell, box.top // self._cell + 1):
                    self._buckets.setdefault((grid_x, grid_y), []).append(index)

    @staticmethod
    def _cell_size(boxes: list[kdb.Box]) -> int:
        if not boxes:
            return 1
        widths = sorted(box.width() for box in boxes)
        heights = sorted(box.height() for box in boxes)
        median_width = widths[len(widths) // 2]
        median_height = heights[len(heights) // 2]
        median_extent = max(int(median_width), int(median_height))
        bbox = kdb.Box()
        for box in boxes:
            bbox += box
        region_area = int(bbox.width()) * int(bbox.height())
        bounded_extent = math.ceil(math.sqrt(region_area / len(boxes)))
        return max(median_extent, bounded_extent, 1)

    def candidates(self, box: kdb.Box) -> list[int]:
        indices: set[int] = set()
        for grid_x in range(box.left // self._cell, box.right // self._cell + 1):
            for grid_y in range(box.bottom // self._cell, box.top // self._cell + 1):
                indices.update(self._buckets.get((grid_x, grid_y), ()))
        return sorted(indices)


class _ObstacleSources(NamedTuple):
    """The layers a route must not overlap, and the layout each is read from.

    The layout that gives the shapes also gives their owners: its top-level
    instances, by name.
    """

    #: the layout without the routes; None reads `routed_layout`, where the
    #: route layer holds the routes themselves and is left out
    obstacle_component: Component | None
    routed_layout: Component
    route_layer: Layer
    obstacle_layers: tuple[Layer, ...]

    def component_of_layer(self, layer: Layer) -> Component | None:
        """The layout `layer` is read from; None when the layer is not checked."""
        if self.obstacle_component is not None:
            return self.obstacle_component
        return None if layer == self.route_layer else self.routed_layout


class _PortWindow(NamedTuple):
    """The box around one port of a route, and the name of the instance the port belongs to."""

    instance: str
    region: kdb.Region


class _LegalOverlaps(NamedTuple):
    """Where a route may lie on an obstacle layer."""

    #: for every route on every layer, whatever the shape belongs to
    everywhere: kdb.Region
    #: per route its port windows, on every layer `by_layer` does not name;
    #: inside a window only a shape of the window's instance is legal
    by_key: Mapping[RouteKey, tuple[_PortWindow, ...]] | None = None
    #: per layer and route, in place of `by_key`
    by_layer: Mapping[Layer, Mapping[RouteKey, tuple[_PortWindow, ...]]] | None = None

    def of_layer(self, layer: Layer) -> Mapping[RouteKey, tuple[_PortWindow, ...]]:
        """The port windows per route that hold on `layer`."""
        by_key = self.by_key
        if self.by_layer is not None:
            by_key = self.by_layer.get(layer, by_key)
        return by_key if by_key is not None else {}


class _OwnedPiece(NamedTuple):
    """A piece of a layer's residue and the instance whose shape lies there.

    `owner` is None where no top-level instance has a shape: on a shape
    drawn in the top cell.
    """

    owner: str | None
    polygon: kdb.Polygon


def _illegal_layer_residue(
    route_regions_by_key: dict[RouteKey, kdb.Region],
    source_component: Component,
    layer: Layer,
    legal: _LegalOverlaps,
) -> kdb.Region | None:
    """What all routes together cover of an obstacle layer outside the legal crossings.

    The port windows are not taken off here. None when the layer has no
    obstacle or leaves no such area.
    """
    obstacle_region = _component_layer_region(source_component, layer)
    if obstacle_region.is_empty():
        return None
    # Performance pass 2026-09-03 (P5): one boolean per layer over the
    # union of all routes decides whether ANY illegal overlap exists;
    # the per-route booleans against the whole obstacle layer (223
    # routes x 7 layers x ~10 ms on multiportmmi_16x16 = 17 s of a 66 s
    # run) then only run for routes that touch that residue. Issues are
    # identical: the per-route computation below is unchanged.
    all_routes_region = kdb.Region()
    for route_region in route_regions_by_key.values():
        all_routes_region.insert(route_region)
    residue = (all_routes_region & obstacle_region) - legal.everywhere
    return None if residue.is_empty() else residue


def _residue_pieces_by_owner(
    residue: kdb.Region, source_component: Component, layer: Layer
) -> list[_OwnedPiece]:
    """The residue of a layer cut by the top-level instance whose shape lies there.

    Where the shapes of two instances lie on each other the area is in a
    piece of each. What no instance covers is a piece without an owner.
    """
    # Once per layer, so that a route is never intersected with the shapes
    # of an instance: every instance whose box on the layer meets a residue
    # polygon is intersected with those polygons alone. The residue is
    # small (see `_route_overlaps_with_residue`), and all instances
    # together are the obstacle layer once more, which
    # `_illegal_layer_residue` has paid already.
    residue_polygons = list(residue.each())
    residue_index = _BoxBucketIndex([polygon.bbox() for polygon in residue_polygons])
    pieces: list[_OwnedPiece] = []
    owned = kdb.Region()
    for name, instance_region in _instance_layer_regions(source_component, layer).items():
        near = kdb.Region()
        for candidate_index in residue_index.candidates(instance_region.bbox()):
            near.insert(residue_polygons[candidate_index])
        on_instance = near & instance_region
        pieces.extend(_OwnedPiece(name, polygon) for polygon in on_instance.each())
        owned += on_instance
    pieces.extend(_OwnedPiece(None, polygon) for polygon in (residue - owned).each())
    return pieces


def _illegal_part_on_owner(
    route_region: kdb.Region,
    owner: str | None,
    owner_pieces: kdb.Region,
    windows: Sequence[_PortWindow],
) -> kdb.Region:
    """What a route covers of one owner's pieces outside the windows of that owner's ports."""
    illegal = route_region & owner_pieces
    for window in windows:
        if illegal.is_empty():
            break
        if window.instance == owner:
            illegal -= window.region
    return illegal


def _route_overlaps_with_residue(
    pieces: Sequence[_OwnedPiece],
    route_regions_by_key: dict[RouteKey, kdb.Region],
    windows_by_key: Mapping[RouteKey, tuple[_PortWindow, ...]],
) -> Iterator[tuple[RouteKey, kdb.Region, list[str]]]:
    """Per route, the illegal part of what it covers of the residue, when not empty.

    A piece is legal for a route inside the window of a port of the route
    whose instance owns the piece, and nowhere else: not on the shape of
    another instance, not on a shape without an owner, and not inside the
    window of a port whose instance name owns no piece. With the region
    come the names of the instances whose shapes the route lies on
    illegally, sorted.
    """
    # Performance pass 2026-09-25: route & residue equals
    # route & candidates when candidates holds every residue polygon
    # whose bounding box overlaps or touches the route's bounding box,
    # because a polygon whose bounding box is disjoint from the
    # route's contributes nothing to the intersection; the issue below
    # is built from the emptiness, area and bounding box of the
    # result, all properties of the point set. The index's coverage is
    # conservative -- a polygon sits in every cell its bounding box
    # covers, and a query returns every cell the route's bounding box
    # covers -- so a polygon whose bounding box meets the query box is
    # always among the candidates.
    #
    # (route & obstacle) - (legal crossings | windows) is computed on the
    # residue, which already excludes the legal crossings and holds the
    # route as part of all routes; the residue is tiny while the obstacle
    # layer is the whole chip (2026-09-07: 916 grid-mode routes on
    # multiportmmi_32x32 spent 16 s here). Since 2026-12-14 the candidates
    # are grouped by owner, and the route pays at most three booleans
    # whatever lies in its bounding box: one for the pieces of each
    # instance that has a window of the route, one for all the rest
    # together. A chip-spanning or meandered route has the pieces of
    # hundreds of instances in its box; a boolean of the whole route per
    # owner would pay for each of them.
    piece_index = _BoxBucketIndex([piece.polygon.bbox() for piece in pieces])
    for key, route_region in route_regions_by_key.items():
        candidate_indices = piece_index.candidates(route_region.bbox())
        if not candidate_indices:
            continue
        windows = windows_by_key.get(key, ())
        window_owners = {window.instance for window in windows}
        own_pieces: dict[str, kdb.Region] = {}
        foreign_pieces: dict[str | None, list[kdb.Polygon]] = {}
        for candidate_index in candidate_indices:
            owner, polygon = pieces[candidate_index]
            if owner in window_owners:
                own_pieces.setdefault(owner, kdb.Region()).insert(polygon)
            else:
                foreign_pieces.setdefault(owner, []).append(polygon)
        overlap, touched = _illegal_part_on_foreign(route_region, foreign_pieces)
        for owner, owner_pieces in own_pieces.items():
            illegal = _illegal_part_on_owner(route_region, owner, owner_pieces, windows)
            if illegal.is_empty():
                continue
            overlap += illegal
            touched.append(owner)
        if not overlap.is_empty():
            # Two owners' pieces can hold the same area. The region is not
            # merged for that: its area and its box, all that is read of
            # it, count such an area once.
            yield key, overlap, sorted(touched)


def _illegal_part_on_foreign(
    route_region: kdb.Region, foreign_pieces: Mapping[str | None, list[kdb.Polygon]]
) -> tuple[kdb.Region, list[str]]:
    """What a route covers of the pieces no window of it makes legal, and whose they are.

    One boolean of the route for all the pieces together. The names of
    the owners are looked for only when that leaves an area, and then in
    that area, not in the route.
    """
    illegal = route_region & _polygons_region(
        polygon for polygons in foreign_pieces.values() for polygon in polygons
    )
    if illegal.is_empty():
        return illegal, []
    names = [owner for owner in foreign_pieces if owner is not None]
    if len(foreign_pieces) > 1:
        names = [
            owner
            for owner in names
            if not (illegal & _polygons_region(foreign_pieces[owner])).is_empty()
        ]
    return illegal, names


def _polygons_region(polygons: Iterable[kdb.Polygon]) -> kdb.Region:
    region = kdb.Region()
    for polygon in polygons:
        region.insert(polygon)
    return region


def _verify_route_obstacle_overlaps(
    issues: list[PhotonicVerificationIssue],
    route_regions_by_key: dict[RouteKey, kdb.Region],
    *,
    obstacles: _ObstacleSources,
    legal: _LegalOverlaps,
    dbu: float,
    min_overlap_area_um2: float = 0.0,
) -> int:
    """Append a `waveguide_obstacle_overlap` issue per route and obstacle layer it lies on.

    An overlap inside `legal` or of at most `min_overlap_area_um2` is not
    an issue. The details name the instances whose shapes the route lies
    on (`obstacle_instances`; empty where the shape belongs to none).
    Returns the number of issues appended.
    """
    overlap_count = 0
    for layer in obstacles.obstacle_layers:
        source_component = obstacles.component_of_layer(layer)
        if source_component is None:
            continue
        residue = _illegal_layer_residue(route_regions_by_key, source_component, layer, legal)
        if residue is None:
            continue
        pieces = _residue_pieces_by_owner(residue, source_component, layer)
        for key, overlap, instance_names in _route_overlaps_with_residue(
            pieces, route_regions_by_key, legal.of_layer(layer)
        ):
            overlap_area_um2 = _region_area_um2(overlap, dbu)
            if overlap_area_um2 <= float(min_overlap_area_um2):
                continue
            overlap_count += 1
            whose = f" on instance {', '.join(instance_names)}" if instance_names else ""
            issues.append(
                PhotonicVerificationIssue(
                    code="waveguide_obstacle_overlap",
                    message=f"Waveguide for {key[0]} overlaps obstacle layer {layer}{whose}.",
                    net_name=key[0],
                    details={
                        "obstacle_layer": layer,
                        "obstacle_instances": instance_names,
                        "overlap_area_um2": overlap_area_um2,
                        "overlap_bbox_um": _region_bbox_um(overlap, dbu),
                    },
                )
            )
    return overlap_count


class _ForeignDistance(NamedTuple):
    """The smallest distance between a route and the route-layer shapes of one foreign instance."""

    distance_um: float
    key: RouteKey
    instance: str


#: The first reach of the search for the nearest foreign shape; doubled
#: until one is found.
_FOREIGN_DISTANCE_FIRST_REACH_UM = 8.0


def _foreign_shape_distances(
    route_regions_by_key: dict[RouteKey, kdb.Region],
    *,
    obstacles: _ObstacleSources,
    legal: _LegalOverlaps,
    dbu: float,
    reach_um: float,
) -> list[_ForeignDistance]:
    """Edge-to-edge distances of routes to foreign shapes on the route layer, smallest first.

    Foreign is what the overlap check calls foreign: a shape of a named
    top-level instance of the layout without routes that is the instance
    of neither port of the route. The route's own two instances are
    exempt everywhere, and so is an instance whose shapes the route
    covers in legal crossing regions only. Crossing components and
    pre-placed tiles are not in that layout. A shape drawn in the top
    cell has no instance and is not measured.

    Holds every pair of a route and an instance closer than `reach_um`.
    When there is none, the reach is doubled until a pair is found, so
    the first entry is the smallest distance of the run in every case.
    Empty without a layout without routes or without a foreign shape.
    """
    layer = _normalize_layer(obstacles.route_layer)
    source_component = obstacles.obstacle_component
    if source_component is None or not route_regions_by_key:
        return []
    instance_regions = _instance_layer_regions(source_component, layer)
    owners: list[str] = []
    pieces: list[shapely.Polygon] = []
    for name, region in instance_regions.items():
        for polygon in region.each_merged():
            owners.append(name)
            pieces.append(_shapely_polygon_um(polygon, dbu))
    if not pieces:
        return []
    keys = list(route_regions_by_key)
    routes = [
        shapely.MultiPolygon(
            [
                _shapely_polygon_um(polygon, dbu)
                for polygon in route_regions_by_key[key].each_merged()
            ]
        )
        for key in keys
    ]
    windows_by_key = legal.of_layer(layer)
    own = [{window.instance for window in windows_by_key.get(key, ())} for key in keys]
    tree = shapely.STRtree(pieces)
    xmin, ymin, xmax, ymax = shapely.total_bounds(np.array(pieces + routes, dtype=object))
    farthest_um = math.hypot(xmax - xmin, ymax - ymin)
    reach = max(float(reach_um), _FOREIGN_DISTANCE_FIRST_REACH_UM)
    while True:
        smallest: dict[tuple[int, str], float] = {}
        route_indices, piece_indices = tree.query(routes, predicate="dwithin", distance=reach)
        for route_index, piece_index in zip(
            route_indices.tolist(), piece_indices.tolist(), strict=True
        ):
            pair = (route_index, owners[piece_index])
            if pair[1] in own[route_index]:
                continue
            distance = routes[route_index].distance(pieces[piece_index])
            if distance < smallest.get(pair, math.inf):
                smallest[pair] = distance
        found = sorted(
            _ForeignDistance(distance, keys[route_index], name)
            for (route_index, name), distance in smallest.items()
            if distance > 0.0
            or not _covers_in_legal_crossings_only(
                route_regions_by_key[keys[route_index]], instance_regions[name], legal.everywhere
            )
        )
        if found or reach > farthest_um:
            return found
        reach *= 2.0


def _covers_in_legal_crossings_only(
    route_region: kdb.Region, instance_region: kdb.Region, legal_everywhere: kdb.Region
) -> bool:
    """Whether a route lies on shapes of an instance, and inside legal crossing regions alone."""
    if legal_everywhere.is_empty():
        return False
    covered = route_region & instance_region
    return not covered.is_empty() and (covered - legal_everywhere).is_empty()


def _shapely_polygon_um(polygon: kdb.Polygon, dbu: float) -> shapely.Polygon:
    # As arrays: a tuple per point cost 0.2 s of 0.3 s on heater_s_mod (121,000 points).
    def ring(points: Iterator[kdb.Point]) -> np.ndarray:
        return np.array([(point.x, point.y) for point in points], dtype=float) * dbu

    return shapely.Polygon(
        ring(polygon.each_point_hull()),
        [ring(polygon.each_point_hole(hole)) for hole in range(polygon.holes())],
    )


def _verify_foreign_shape_distances(
    issues: list[PhotonicVerificationIssue],
    route_regions_by_key: dict[RouteKey, kdb.Region],
    *,
    obstacles: _ObstacleSources,
    legal: _LegalOverlaps,
    dbu: float,
    clearance_um: float,
) -> tuple[_ForeignDistance | None, int]:
    """Append a `waveguide_foreign_distance` warning per route and instance below the clearance.

    A warning and not an error while the cells the search opens at a port
    do not follow `waveguide_clearance_um` (issue 187); none at a clearance
    of 0. Returns the smallest distance of the run with its net and
    instance (None without a foreign shape) and the number of warnings.
    """
    distances = _foreign_shape_distances(
        route_regions_by_key, obstacles=obstacles, legal=legal, dbu=dbu, reach_um=clearance_um
    )
    count = 0
    for distance_um, key, instance in distances:
        if distance_um >= clearance_um - 1e-9:
            break
        count += 1
        net = f"{key[0]} ({','.join(key[1])} -> {','.join(key[2])})"
        issues.append(
            PhotonicVerificationIssue(
                code="waveguide_foreign_distance",
                message=(
                    f"Waveguide for {net} passes instance {instance} at {distance_um:.3f} um, "
                    f"below waveguide_clearance_um={clearance_um:g}."
                ),
                severity="warning",
                net_name=key[0],
                details={
                    "obstacle_instance": instance,
                    "distance_um": distance_um,
                    "waveguide_clearance_um": clearance_um,
                },
            )
        )
    return (distances[0] if distances else None), count


@dataclass(frozen=True)
class _CrossingFootprint:
    region: kdb.Region
    details: dict[str, object]


def _verify_crossing_component_route_overlaps(
    issues: list[PhotonicVerificationIssue],
    route_regions_by_key: Mapping[RouteKey, kdb.Region],
    crossing_component_footprints_um: Iterable[
        Mapping[str, object] | Iterable[tuple[float, float]]
    ],
    *,
    dbu: float,
    min_overlap_area_um2: float = 0.0,
) -> int:
    overlap_count = 0
    footprints = _crossing_footprints_from_metadata(
        crossing_component_footprints_um,
        dbu=dbu,
    )
    for footprint_index, footprint in enumerate(footprints):
        owner_net_names = _crossing_footprint_owner_net_names(footprint.details)
        for key, route_region in route_regions_by_key.items():
            if route_region.is_empty():
                continue
            if key[0] in owner_net_names:
                continue
            overlap = route_region & footprint.region
            if overlap.is_empty():
                continue
            overlap_area_um2 = _region_area_um2(overlap, dbu)
            if overlap_area_um2 <= float(min_overlap_area_um2):
                continue
            overlap_count += 1
            issues.append(
                PhotonicVerificationIssue(
                    code="crossing_component_route_overlap",
                    message=(
                        f"Waveguide for {key[0]} overlaps a realized crossing component footprint."
                    ),
                    net_name=key[0],
                    details={
                        "crossing_index": footprint_index,
                        "crossing": dict(footprint.details),
                        "overlap_area_um2": overlap_area_um2,
                        "overlap_bbox_um": _region_bbox_um(overlap, dbu),
                    },
                )
            )
    return overlap_count


def _crossing_footprint_owner_net_names(
    details: Mapping[str, object],
) -> set[str]:
    names: set[str] = set()
    for key in ("net_name_a", "net_name_b"):
        value = details.get(key)
        if isinstance(value, str) and value:
            names.add(value)
    raw_shared_names = details.get("shared_owner_net_names")
    if isinstance(raw_shared_names, Iterable) and not isinstance(
        raw_shared_names,
        (str, bytes, bytearray),
    ):
        for value in raw_shared_names:
            if isinstance(value, str) and value:
                names.add(value)
    return names


def _verify_crossing_component_overlaps(
    issues: list[PhotonicVerificationIssue],
    crossing_component_footprints_um: Iterable[
        Mapping[str, object] | Iterable[tuple[float, float]]
    ],
    *,
    dbu: float,
    min_overlap_area_um2: float = 0.0,
) -> int:
    overlap_count = 0
    footprints = _crossing_footprints_from_metadata(
        crossing_component_footprints_um,
        dbu=dbu,
    )
    for left_index, left in enumerate(footprints):
        if left.region.is_empty():
            continue
        for right_index, right in enumerate(footprints[left_index + 1 :], start=left_index + 1):
            if right.region.is_empty():
                continue
            overlap = left.region & right.region
            if overlap.is_empty():
                continue
            overlap_area_um2 = _region_area_um2(overlap, dbu)
            if overlap_area_um2 <= float(min_overlap_area_um2):
                continue
            overlap_count += 1
            issues.append(
                PhotonicVerificationIssue(
                    code="crossing_component_overlap",
                    message="Realized crossing component footprints overlap.",
                    net_name=_footprint_net_name(left.details),
                    details={
                        "left_crossing_index": left_index,
                        "right_crossing_index": right_index,
                        "left_crossing": dict(left.details),
                        "right_crossing": dict(right.details),
                        "overlap_area_um2": overlap_area_um2,
                        "overlap_bbox_um": _region_bbox_um(overlap, dbu),
                    },
                )
            )
    return overlap_count


def _verify_self_intersecting_routes(
    issues: list[PhotonicVerificationIssue],
    records: Iterable[RoutedNetRecord],
) -> int:
    """A single net's own realized centerline must not cross itself.

    Complements the router-side rejection (`polyline_self_intersects` in
    `crates/router-core/src/search/geometry.rs`, applied to the raw
    grid-cell search result) as defense in depth: this
    checks the *final*, post-endpoint-correction physical centerline, so
    it also catches a self-crossing introduced downstream of the search
    (e.g. by endpoint correction's own centerline splicing), not just one
    produced by the search itself. Found necessary by a real bug: a net
    negotiating several closely-spaced crossings produced a route whose
    own path looped back and crossed itself. The other checks
    (cross-*net* overlap, obstacle overlap, crossing-component overlap)
    cannot catch that, since all of them compare a route against
    something else, never against its own earlier segments.
    """
    self_intersecting_route_count = 0
    for record in records:
        centerline = record.corrected_centerline_um
        if not centerline:
            continue
        offending_point = _polyline_self_intersects_um(centerline)
        if offending_point is None:
            continue
        self_intersecting_route_count += 1
        issues.append(
            PhotonicVerificationIssue(
                code="self_intersecting_route",
                message=f"Route for net {record.net_name!r} crosses its own path.",
                net_name=record.net_name,
                details={
                    "net_id": record.net_id,
                    "intersection_point_um": offending_point,
                    "centerline_point_count": len(centerline),
                },
            )
        )
    return self_intersecting_route_count


def _verify_routes_inside_routable_bbox(
    issues: list[PhotonicVerificationIssue],
    records: Iterable[RoutedNetRecord],
    *,
    routable_bbox_um: tuple[float, float, float, float] | None,
    tolerance_um: float,
) -> int:
    """Every realized centerline must stay inside the routable die.

    Defense in depth for the chip-boundary keepout
    (`static_obstacle_builder.chip_boundary_keepout_rects`): the router marks
    the grid padding outside `routable_bbox` static, this checks the final
    centerlines against the same bbox. `tolerance_um` is half a grid cell: the
    keepout snaps the bbox bounds to cells like ports do, so a centerline may
    legitimately sit on the center of the cell that holds the bound (at most
    half a cell beyond it), never further. Found necessary by a
    real layout: a multiportmmi_32x32 route ran east of the output couplers
    through the 20 um `security_margin_um` padding and came back.
    """
    if routable_bbox_um is None:
        return 0
    xmin, ymin, xmax, ymax = (float(value) for value in routable_bbox_um)
    outside_route_count = 0
    for record in records:
        centerline = record.corrected_centerline_um
        if not centerline:
            continue
        offending = None
        for point in centerline:
            x, y = float(point[0]), float(point[1])
            if (
                x < xmin - tolerance_um
                or x > xmax + tolerance_um
                or y < ymin - tolerance_um
                or y > ymax + tolerance_um
            ):
                offending = (x, y)
                break
        if offending is None:
            continue
        outside_route_count += 1
        issues.append(
            PhotonicVerificationIssue(
                code="route_outside_chip",
                message=(
                    f"Route for net {record.net_name!r} leaves the routable die "
                    f"at {offending} (bbox {routable_bbox_um})."
                ),
                net_name=record.net_name,
                details={
                    "net_id": record.net_id,
                    "point_um": offending,
                    "routable_bbox_um": tuple(routable_bbox_um),
                    "tolerance_um": tolerance_um,
                },
            )
        )
    return outside_route_count


def _polyline_self_intersects_um(
    points: tuple[tuple[float, float], ...],
    *,
    tolerance_um: float = 1.0e-6,
) -> tuple[float, float] | None:
    """Returns the first offending intersection point, or `None` if this
    physical-unit polyline does not cross itself.

    Mirrors the semantics of `polyline_self_intersects`/`segments_intersect`
    (`crates/router-core/src/search/geometry.rs`) exactly, at float
    precision: permissive on a simple shared-vertex touch between two
    non-adjacent segments (e.g. a one-cell
    overshoot-and-return to satisfy a required terminal heading is *not*
    flagged -- see that Rust function's own doc comment for why), but
    rejects a genuine transversal crossing, a T-junction into a
    previously-drawn segment's interior, or a collinear overlap spanning
    more than a single point. Keeping this in sync with the Rust version
    by hand (rather than exposing the Rust check to Python) is an accepted
    tradeoff: the input domains differ enough (exact grid-cell integers
    pre-correction here vs. physical float coordinates post-correction)
    that sharing one implementation would need its own float-tolerance
    design anyway.
    """
    if len(points) < 4:
        return None
    # A meandered centerline is tens of thousands of points. A simple line
    # has no pair to look at: GEOS answers that in O(n log n). `is_simple`
    # is stricter than the rule below (it refuses the permitted
    # endpoint-to-endpoint touch and a fold of adjacent segments), so a
    # line it refuses goes to the exact rule.
    if LineString(points).is_simple:
        return None
    for i, j in _segment_pairs_with_overlapping_boxes(points, tolerance_um):
        offending_point = _segment_pair_intersection_um(
            (points[i], points[i + 1]), (points[j], points[j + 1]), tolerance_um
        )
        if offending_point is not None:
            return offending_point
    return None


def _segment_pair_intersection_um(
    first: tuple[tuple[float, float], tuple[float, float]],
    second: tuple[tuple[float, float], tuple[float, float]],
    tolerance_um: float,
) -> tuple[float, float] | None:
    """Where two non-adjacent segments of one polyline meet against the rule, or `None`.

    Permitted: no common point, a single common point within
    ``tolerance_um`` of an endpoint of each segment, and any pair with a
    segment not longer than ``tolerance_um``. Refused: a single common
    point inside one of the segments (returned), and a common stretch (its
    centroid is returned).
    """
    if any(math.hypot(q[0] - p[0], q[1] - p[1]) <= tolerance_um for p, q in (first, second)):
        return None
    intersection = LineString(first).intersection(LineString(second))
    if intersection.is_empty:
        return None
    if isinstance(intersection, Point):
        point = (intersection.x, intersection.y)
        if all(
            any(math.hypot(point[0] - ep[0], point[1] - ep[1]) <= tolerance_um for ep in segment)
            for segment in (first, second)
        ):
            return None
        return point
    centroid = intersection.centroid
    return (centroid.x, centroid.y)


def _segment_pairs_with_overlapping_boxes(
    points: Sequence[tuple[float, float]], tolerance_um: float
) -> list[tuple[int, int]]:
    """The pairs of non-adjacent segments of a polyline that can touch, in rising order.

    Segment ``i`` runs from ``points[i]`` to ``points[i + 1]``. A pair
    ``(i, j)`` has ``j >= i + 2`` and bounding boxes that overlap when each
    is grown by ``tolerance_um``. The boxes are looked up in an R-tree, so the cost
    follows the number of such pairs, not the square of the points.
    """
    coords = np.asarray(points, dtype=float)
    starts, ends = coords[:-1], coords[1:]
    lower = np.minimum(starts, ends) - tolerance_um
    upper = np.maximum(starts, ends) + tolerance_um
    boxes = shapely.box(lower[:, 0], lower[:, 1], upper[:, 0], upper[:, 1])
    # without a predicate the tree answers on the boxes alone, bounds included
    first, second = shapely.STRtree(boxes).query(boxes)
    keep = second >= first + 2
    return sorted(zip(first[keep].tolist(), second[keep].tolist(), strict=True))


def _crossing_footprints_from_metadata(
    crossing_component_footprints_um: Iterable[
        Mapping[str, object] | Iterable[tuple[float, float]]
    ],
    *,
    dbu: float,
) -> tuple[_CrossingFootprint, ...]:
    footprints: list[_CrossingFootprint] = []
    for raw in crossing_component_footprints_um:
        details = dict(raw) if isinstance(raw, Mapping) else {}
        region = _crossing_footprint_region(raw, dbu=dbu)
        if region.is_empty():
            continue
        footprints.append(_CrossingFootprint(region=region, details=details))
    return tuple(footprints)


def _crossing_footprint_region(
    raw: Mapping[str, object] | Iterable[tuple[float, float]],
    *,
    dbu: float,
) -> kdb.Region:
    if isinstance(raw, Mapping):
        polygon = raw.get(
            "crossing_footprint_polygon_um",
            raw.get("footprint_polygon_um", raw.get("polygon_um")),
        )
        if isinstance(polygon, Iterable) and not isinstance(
            polygon,
            (str, bytes, bytearray),
        ):
            region = _polygons_region_um((polygon,), dbu)
            if not region.is_empty():
                return region
        center = _as_point(raw.get("point_um", raw.get("center_um")))
        bbox = _as_point(raw.get("component_bbox_um"))
        if center is None or bbox is None:
            return kdb.Region()
        half_width = max(0.0, float(bbox[0]) / 2.0)
        half_height = max(0.0, float(bbox[1]) / 2.0)
        return kdb.Region(
            kdb.Box(
                _um_to_dbu(float(center[0]) - half_width, dbu),
                _um_to_dbu(float(center[1]) - half_height, dbu),
                _um_to_dbu(float(center[0]) + half_width, dbu),
                _um_to_dbu(float(center[1]) + half_height, dbu),
            )
        )
    return _polygons_region_um((raw,), dbu)


def _footprint_net_name(details: Mapping[str, object]) -> str | None:
    for key in ("net_name_a", "net_name_b", "net_name"):
        value = details.get(key)
        if value is not None:
            return str(value)
    return None


def _record_port_windows_region(
    record: RoutedNetRecord,
    *,
    dbu: float,
    radius_um: float,
) -> kdb.Region:
    region = kdb.Region()
    for center in (record.source_port_center_um, record.target_port_center_um):
        if center is None:
            continue
        region += _box_region_around(center, radius_um, dbu)
    return region


def _record_port_windows(
    record: RoutedNetRecord,
    *,
    dbu: float,
    radius_um: float,
) -> tuple[_PortWindow, ...]:
    """The window around each port of `record` that has a centre, with the port's instance."""
    return tuple(
        _PortWindow(endpoint.instance, _box_region_around(center, radius_um, dbu))
        for endpoint, center in (
            (record.source, record.source_port_center_um),
            (record.target, record.target_port_center_um),
        )
        if center is not None
    )


def _instance_layer_regions(component: Component, layer: Layer) -> dict[str, kdb.Region]:
    """Per name of a top-level instance, its shapes on `layer` in the top cell's coordinates.

    The shapes of the whole hierarchy below the instance, every element of
    an array included. Instances that share a name share one region. An
    instance without a shape on the layer is left out, and so are the
    shapes drawn in the top cell itself.
    """
    layout = component.kcl.layout
    layer_index = layout.find_layer(layer[0], layer[1])
    regions: dict[str, kdb.Region] = {}
    if layer_index is None:
        return regions
    for placed in component.insts:
        instance = placed.instance
        if instance.bbox(layer_index).empty():
            continue
        in_cell = kdb.Region(layout.cell(instance.cell_index).begin_shapes_rec(layer_index))
        region = regions.setdefault(str(placed.name), kdb.Region())
        for trans in _instance_transformations(instance):
            region += in_cell.transformed(trans)
    return regions


def _instance_transformations(instance: kdb.Instance) -> list[kdb.ICplxTrans]:
    """Where an instance places its cell: once, or once per element of a regular array."""
    if not instance.is_regular_array():
        return [instance.cplx_trans]
    return [
        kdb.ICplxTrans(kdb.Trans(instance.a * column + instance.b * row)) * instance.cplx_trans
        for column in range(instance.na)
        for row in range(instance.nb)
    ]


def _component_layer_region(component: Component, layer: Layer) -> kdb.Region:
    region = kdb.Region()
    for polygon in component.get_polygons(merge=False, by="tuple").get(layer, []):
        region.insert(polygon)
    return region


def _combined_region(*regions: kdb.Region) -> kdb.Region:
    combined = kdb.Region()
    for region in regions:
        combined += region
    return combined


def _polygons_region_um(
    polygons_um: Iterable[Iterable[object]],
    dbu: float,
) -> kdb.Region:
    region = kdb.Region()
    for polygon in polygons_um:
        points: list[kdb.Point] = []
        for raw_point in polygon:
            if not isinstance(raw_point, (tuple, list)) or len(raw_point) != 2:
                points = []
                break
            points.append(
                kdb.Point(
                    _um_to_dbu(float(raw_point[0]), dbu),
                    _um_to_dbu(float(raw_point[1]), dbu),
                )
            )
        if len(points) < 3:
            continue
        region.insert(kdb.Polygon(points))
    return region


def _polygon_regions_by_pair_um(
    polygons_by_pair: Mapping[
        NetIdPair,
        Iterable[Iterable[tuple[float, float]]],
    ],
    dbu: float,
) -> dict[NetIdPair, kdb.Region]:
    return {
        _net_id_pair(pair[0], pair[1]): _polygons_region_um(polygons, dbu)
        for pair, polygons in polygons_by_pair.items()
    }


def _net_id_pair(net_id_a: int, net_id_b: int) -> NetIdPair:
    a = int(net_id_a)
    b = int(net_id_b)
    return (a, b) if a <= b else (b, a)


def _box_region_around(
    center_um: tuple[float, float],
    radius_um: float,
    dbu: float,
) -> kdb.Region:
    x, y = float(center_um[0]), float(center_um[1])
    radius = float(radius_um)
    return kdb.Region(
        kdb.Box(
            _um_to_dbu(x - radius, dbu),
            _um_to_dbu(y - radius, dbu),
            _um_to_dbu(x + radius, dbu),
            _um_to_dbu(y + radius, dbu),
        )
    )


def _component_dbu(component: Component) -> float:
    kcl = getattr(component, "kcl", None)
    dbu = getattr(kcl, "dbu", None)
    if dbu is None:
        return 0.001
    return float(dbu)


def _um_to_dbu(value_um: float, dbu: float) -> int:
    return round(float(value_um) / float(dbu))


def _dbu_to_um(value_dbu: float, dbu: float) -> float:
    return float(value_dbu) * float(dbu)


def _region_area_um2(region: kdb.Region, dbu: float) -> float:
    return float(region.area()) * float(dbu) * float(dbu)


def _region_bbox_um(region: kdb.Region, dbu: float) -> tuple[float, float, float, float] | None:
    if region.is_empty():
        return None
    bbox = region.bbox()
    return (
        _dbu_to_um(bbox.left, dbu),
        _dbu_to_um(bbox.bottom, dbu),
        _dbu_to_um(bbox.right, dbu),
        _dbu_to_um(bbox.top, dbu),
    )


def _as_point(value: object) -> tuple[float, float] | None:
    if not isinstance(value, (tuple, list)) or len(value) < 2:
        return None
    try:
        x = float(value[0])
        y = float(value[1])
    except (TypeError, ValueError):
        return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    return x, y


def _normalize_layer(layer: Iterable[int]) -> Layer:
    layer_number, datatype = tuple(layer)
    return int(layer_number), int(datatype)

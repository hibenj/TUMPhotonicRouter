"""Extract fixed geometry and ports from gdsfactory benchmark components."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Any

from photonic_router.gds.instance_shapes import shapes_with_owners

Point = tuple[float, float]
Polygon = list[Point]
BBox = tuple[float, float, float, float]
Layer = tuple[int, int]


@dataclass(frozen=True)
class Port:
    """Router-facing port metadata in physical micrometer coordinates."""

    name: str
    position: Point
    orientation: float | None
    width: float | None = None
    layer: Any | None = None
    port_type: str | None = None


@dataclass(frozen=True)
class ExtractedBenchmark:
    """Geometry extracted from a gdsfactory component.

    Attributes:
        polygons: Flattened fixed layout polygons in micrometers.
        ports: Top-level and direct component-reference ports.
        bbox: Bounding box `(xmin, ymin, xmax, ymax)` in micrometers.
        polygon_layers: Per polygon its layer as (layer, datatype).
        polygon_owners: Per polygon the name of the top-level instance it
            lies below, None for a shape the top cell draws itself.

    The two lists are as long as `polygons`, or both empty for geometry
    that was not extracted from a layout (a benchmark put together by
    hand): its shapes have no layer to split by and no owner.
    """

    polygons: list[Polygon]
    ports: list[Port]
    bbox: BBox
    polygon_layers: list[Layer] = field(default_factory=list)
    polygon_owners: list[str | None] = field(default_factory=list)


def extract_benchmark(
    component: Any,
    layers: Iterable[Any] | None = None,
    *,
    as_bounding_boxes: bool = False,
) -> ExtractedBenchmark:
    """Extract flattened geometry, reference ports, and bbox from a component.

    Args:
        component: A `gdsfactory.Component`.
        layers: The layers to take the shapes of; None takes every layer.
        as_bounding_boxes: If true, represent each polygon by its physical
            bounding box. This is equivalent for bounding-box obstacle mode and
            avoids expensive hull-point conversion.

    Returns:
        Extracted benchmark data in physical micrometer units.
    """

    dbu = float(getattr(component.kcl, "dbu", 1.0))
    polygons: list[Polygon] = []
    polygon_layers: list[Layer] = []
    polygon_owners: list[str | None] = []
    for layer, owner, polygon in shapes_with_owners(component, layers):
        points = (
            _polygon_bbox_points_um(polygon, dbu)
            if as_bounding_boxes
            else _polygon_points_um(polygon, dbu)
        )
        if len(points) >= 3:
            polygons.append(points)
            polygon_layers.append(layer)
            polygon_owners.append(owner)
    ports = _extract_ports(component)
    bbox = _compute_bbox(polygons, ports)
    return ExtractedBenchmark(
        polygons=polygons,
        ports=ports,
        bbox=bbox,
        polygon_layers=polygon_layers,
        polygon_owners=polygon_owners,
    )


def _polygon_bbox_points_um(polygon: Any, dbu: float) -> Polygon:
    """Convert a KLayout/kfactory polygon bbox to a rectangle in micrometers."""

    if not hasattr(polygon, "bbox"):
        return _polygon_points_um(polygon, dbu)

    bbox = polygon.bbox()
    left = float(bbox.left) * dbu
    right = float(bbox.right) * dbu
    bottom = float(bbox.bottom) * dbu
    top = float(bbox.top) * dbu
    return [(left, bottom), (right, bottom), (right, top), (left, top)]


def _polygon_points_um(polygon: Any, dbu: float) -> Polygon:
    """Convert a KLayout/kfactory polygon hull to micrometer points."""

    if hasattr(polygon, "to_dtype"):
        dpolygon = polygon.to_dtype(dbu)
        return [(float(point.x), float(point.y)) for point in dpolygon.each_point_hull()]

    return [(float(point.x) * dbu, float(point.y) * dbu) for point in polygon.each_point_hull()]


def _extract_ports(component: Any) -> list[Port]:
    ports: list[Port] = []

    for port in component.ports:
        ports.append(_port_from_gdsfactory_port(port))

    for instance in getattr(component, "insts", []):
        instance_name = str(getattr(instance, "name", "") or "")
        for port in instance.ports:
            extracted = _port_from_gdsfactory_port(port)
            name = f"{instance_name},{extracted.name}" if instance_name else extracted.name
            ports.append(
                Port(
                    name=name,
                    position=extracted.position,
                    orientation=extracted.orientation,
                    width=extracted.width,
                    layer=extracted.layer,
                    port_type=extracted.port_type,
                )
            )

    return ports


def _port_from_gdsfactory_port(port: Any) -> Port:
    center = getattr(port, "dcenter", None)
    if center is None:
        center = port.center

    return Port(
        name=str(getattr(port, "name", "")),
        position=(float(center[0]), float(center[1])),
        orientation=_optional_float(getattr(port, "orientation", None)),
        width=_optional_float(getattr(port, "width", None)),
        layer=getattr(port, "layer", None),
        port_type=getattr(port, "port_type", None),
    )


def _optional_float(value: Any) -> float | None:
    if value is None:
        return None
    return float(value)


def _compute_bbox(polygons: list[Polygon], ports: list[Port]) -> BBox:
    xs: list[float] = []
    ys: list[float] = []

    for polygon in polygons:
        for x, y in polygon:
            xs.append(x)
            ys.append(y)

    for port in ports:
        xs.append(port.position[0])
        ys.append(port.position[1])

    if not xs:
        return (0.0, 0.0, 0.0, 0.0)

    return (min(xs), min(ys), max(xs), max(ys))

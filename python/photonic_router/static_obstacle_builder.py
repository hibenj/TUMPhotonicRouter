"""Build a static grid obstacle map from extracted gdsfactory benchmark geometry."""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, replace
from importlib import import_module
from pathlib import Path
from typing import Any, Protocol, runtime_checkable

from photonic_router.benchmark_extractor import (
    BBox,
    ExtractedBenchmark,
    Point,
    Polygon,
    extract_benchmark,
)
from photonic_router.routing_layers import HEATER_METAL_OBSTACLE_LAYERS

GridCell = tuple[int, int]
GridRect = tuple[int, int, int, int]


@runtime_checkable
class ObstacleMapBuilder(Protocol):
    """The interface of a static obstacle-map builder: layout geometry in, grid cells out."""

    def build(
        self,
        component: object,
        config: StaticObstacleMapConfig,
    ) -> StaticObstacleMapData:
        """Rasterize the fixed geometry of `component` into a static obstacle map.

        `config` gives the grid size, the margins and clearances (um) and the
        layers that count as obstacles.
        """
        ...


@dataclass(frozen=True)
class StaticObstacleMapConfig:
    """Configuration for converting physical layout geometry into grid cells."""

    grid_size_um: float = 0.5
    security_margin_um: float = 20.0
    clearance_um: float = 0.5
    heater_clearance_um: float | None = None
    clearance_metric: str = "chebyshev"
    port_open_radius_um: float = 0.5
    obstacle_mode: str = "bounding_boxes"
    clear_port_open_cells_from_static: bool = False
    materialize_bbox_cells: bool = True
    materialize_cell_sets: bool = True
    populate_obstacle_map: bool = True
    die_bbox: BBox | None = None
    chip_add_x_um: float = 0.0
    chip_add_y_um: float = 0.0
    obstacle_layers: tuple[tuple[int, int], ...] | None = None
    heater_obstacle_layers: tuple[tuple[int, int], ...] | None = HEATER_METAL_OBSTACLE_LAYERS


@dataclass(frozen=True)
class GridSpec:
    """Rectangular grid definition for the Rust router."""

    width: int
    height: int
    grid_size_um: float
    origin: Point
    die_bbox: BBox


@dataclass(frozen=True)
class StaticObstacleMapData:
    """Static obstacle-map payload ready to pass to Rust later."""

    grid: GridSpec
    raw_blocked_cells: set[GridCell]
    blocked_cells: set[GridCell]
    port_open_cells: set[GridCell]
    benchmark: ExtractedBenchmark
    raw_static_rects: tuple[GridRect, ...] = ()
    blocked_static_rects: tuple[GridRect, ...] = ()
    build_stats: dict[str, Any] | None = None
    rust_blocked_cell_handle: Any | None = None
    # Chip-boundary keepout: static bands over every grid cell outside
    # `routable_bbox` (see `resolve_routable_bbox`). Handed to the router in
    # addition to `blocked_static_rects`; empty until `build_static_obstacle_map`
    # attaches it.
    routable_bbox: BBox | None = None
    chip_boundary_rects: tuple[GridRect, ...] = ()

    def export_debug_svg(
        self,
        path: str | Path,
        *,
        max_cell_px: int = 8,
        show_ports: bool = True,
    ) -> None:
        """Export a simple SVG view of blocked cells and optional port openings."""

        path = Path(path)
        path.write_text(
            grid_to_svg(
                self.grid,
                self.blocked_cells,
                self.port_open_cells if show_ports else set(),
                max_cell_px=max_cell_px,
            ),
            encoding="utf-8",
        )


def build_static_obstacle_map(
    component: object,
    config: StaticObstacleMapConfig | None = None,
) -> StaticObstacleMapData:
    """Extract and rasterize fixed geometry from a gdsfactory component.

    Rasterisation runs in the Rust extension (`photonic_router._rust`); there
    is no Python fallback, the routing flow needs the extension anyway.
    """

    config = config or StaticObstacleMapConfig()
    benchmark = extract_benchmark(
        component,
        layers=config.obstacle_layers,
        as_bounding_boxes=config.obstacle_mode == "bounding_boxes",
    )
    return build_static_obstacle_map_of_shapes(benchmark, config)


def build_static_obstacle_map_of_shapes(
    benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
) -> StaticObstacleMapData:
    """The static obstacle map of shapes and ports that are already extracted.

    `build_static_obstacle_map` is this after the extraction. With a heater
    clearance the shapes are split by their layer, so `benchmark` has to
    say the layer of each (`polygon_layers`).
    """
    data = _static_obstacle_data_of_shapes(benchmark, config)
    return _attach_chip_boundary_keepout(data, config)


def _static_obstacle_data_of_shapes(
    benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
    *,
    rects_and_raw_cells_only: bool = False,
    heater_band: bool = True,
) -> StaticObstacleMapData:
    """What the map holds for the shapes of `benchmark`: the one rule of every mode.

    The map of a layout is this for all its shapes, and the part of one
    instance is this for the shapes of that instance (`static_part_of_shapes`):
    a shape is widened by itself, so the map is the union of its parts.
    `rects_and_raw_cells_only` leaves out what a part is not read for:
    the cells of the widened heater rectangles one by one, the counts and
    the kernel's handle of the merged map. `heater_band=False` leaves the
    shapes of a heater layer as they are, without the band of
    `heater_clearance_um` beside them (only with
    `rects_and_raw_cells_only`).
    """
    split_layers = _split_obstacle_layers_for_heater_clearance(config)
    if split_layers is not None:
        return _build_static_obstacle_map_split_by_heater_clearance(
            benchmark,
            config,
            split_layers=split_layers,
            rects_and_raw_cells_only=rects_and_raw_cells_only,
            heater_band=heater_band,
        )
    return _build_static_obstacle_map_rust(benchmark, config, _require_rust_backend())


@dataclass(frozen=True)
class StaticPart:
    """The cells the kernel holds static for some shapes of the map, and the cells under them.

    A cell is static when it lies in one of `static_rects` or is one of
    `static_cells`; it lies under a shape when it lies in one of
    `raw_rects` (the bounding box of the shape) or is one of `raw_cells`
    (the shape itself, rasterised).
    """

    static_rects: tuple[GridRect, ...]
    static_cells: frozenset[GridCell]
    raw_rects: tuple[GridRect, ...]
    raw_cells: frozenset[GridCell]


def kernel_reads_rects(data: StaticObstacleMapData) -> bool:
    """Whether the kernel is handed the map as rectangles; otherwise as the cells under its shapes.

    The hand-off gives the kernel `blocked_static_rects` when the map has
    any, and `raw_blocked_cells` when it has none. The rasterised mode
    makes no rectangle of a shape, so two things hold there, both older
    than the rule that reads this and both issue 252: without a heater
    shape the kernel gets the cells under the shapes and no clearance
    around them, and a shape narrower than a cell that covers no cell
    centre has no cell at all; with a heater shape in the layout the band
    beside it is the only rectangle, the kernel gets that alone, and the
    rasterised cells of every other shape never reach it.
    """
    return bool(data.blocked_static_rects)


def static_part(data: StaticObstacleMapData, *, as_rects: bool) -> StaticPart:
    """What the kernel holds static of `data`, read as the whole map is read (`as_rects`)."""
    return StaticPart(
        static_rects=tuple(data.blocked_static_rects) if as_rects else (),
        static_cells=frozenset() if as_rects else frozenset(data.raw_blocked_cells),
        raw_rects=tuple(data.raw_static_rects),
        raw_cells=frozenset(data.raw_blocked_cells),
    )


def static_part_of_shapes(
    obstacle_map: StaticObstacleMapData,
    config: StaticObstacleMapConfig,
    shape_indices: Sequence[int],
    *,
    heater_band: bool = True,
) -> StaticPart:
    """The part of `obstacle_map` that the shapes `shape_indices` of its benchmark make.

    Built by the call that built the map, for those shapes alone, on the
    map's grid and without ports: the cells a shape blocks do not depend on
    the other shapes. `config` is the configuration the map was built with.

    With `heater_band` the part is read as the kernel reads the map
    (`kernel_reads_rects`), and the parts of all shapes together are what
    the kernel holds static. Without it a shape of a heater layer is left
    as it is, without the band of `heater_clearance_um` beside it, and the
    part is its rectangles where the mode makes rectangles and the cells
    under its shapes where it does not: what a net keeps closed at a port
    for a foreign shape (`routing.shape_owners`).

    Raises:
        ValueError: the part comes out on another grid than the map's.
    """
    whole = obstacle_map.benchmark
    part_config = replace(
        config,
        die_bbox=obstacle_map.grid.die_bbox,
        clear_port_open_cells_from_static=False,
        materialize_bbox_cells=False,
        materialize_cell_sets=True,
        populate_obstacle_map=False,
    )
    part = _static_obstacle_data_of_shapes(
        ExtractedBenchmark(
            polygons=[whole.polygons[index] for index in shape_indices],
            ports=[],
            bbox=whole.bbox,
            polygon_layers=(
                [whole.polygon_layers[index] for index in shape_indices]
                if whole.polygon_layers
                else []
            ),
        ),
        part_config,
        rects_and_raw_cells_only=True,
        heater_band=heater_band,
    )
    if (part.grid.width, part.grid.height, part.grid.origin) != (
        obstacle_map.grid.width,
        obstacle_map.grid.height,
        obstacle_map.grid.origin,
    ):
        raise ValueError(
            f"the part of a static obstacle map came out on the grid {part.grid}, "
            f"not on the map's {obstacle_map.grid}"
        )
    as_rects = kernel_reads_rects(obstacle_map) if heater_band else kernel_reads_rects(part)
    return static_part(part, as_rects=as_rects)


def _attach_chip_boundary_keepout(
    data: StaticObstacleMapData,
    config: StaticObstacleMapConfig,
) -> StaticObstacleMapData:
    routable_bbox = resolve_routable_bbox(data.benchmark, config)
    return replace(
        data,
        routable_bbox=routable_bbox,
        chip_boundary_rects=chip_boundary_keepout_rects(data.grid, routable_bbox),
    )


def _split_obstacle_layers_for_heater_clearance(
    config: StaticObstacleMapConfig,
) -> tuple[tuple[tuple[int, int], ...], tuple[tuple[int, int], ...]] | None:
    if config.heater_clearance_um is None:
        return None
    if config.obstacle_layers is None or config.heater_obstacle_layers is None:
        return None

    obstacle_layers = _normalize_layers(config.obstacle_layers)
    heater_layers = _normalize_layers(config.heater_obstacle_layers)
    selected_heater_layers = tuple(layer for layer in obstacle_layers if layer in heater_layers)
    if not selected_heater_layers:
        return None

    waveguide_layers = tuple(layer for layer in obstacle_layers if layer not in heater_layers)
    return waveguide_layers, selected_heater_layers


def _build_static_obstacle_map_split_by_heater_clearance(
    all_benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
    *,
    split_layers: tuple[tuple[tuple[int, int], ...], tuple[tuple[int, int], ...]],
    rects_and_raw_cells_only: bool = False,
    heater_band: bool = True,
) -> StaticObstacleMapData:
    waveguide_layers, heater_layers = split_layers
    heater_clearance_um = config.heater_clearance_um
    if heater_clearance_um is None:
        raise ValueError("heater_clearance_um is required when splitting heater obstacles")

    shared_die_bbox = resolve_die_bbox(all_benchmark, config)

    rust_backend = _require_rust_backend()
    waveguide_data = _build_layer_group_static_obstacles(
        all_benchmark,
        replace(
            config,
            clearance_um=float(config.clearance_um),
            heater_clearance_um=None,
            obstacle_layers=waveguide_layers,
            die_bbox=shared_die_bbox,
        ),
        rust_backend,
    )
    heater_data = _build_layer_group_static_obstacles(
        all_benchmark,
        replace(
            config,
            clearance_um=0.0,
            heater_clearance_um=None,
            obstacle_layers=heater_layers,
            die_bbox=shared_die_bbox,
        ),
        rust_backend,
    )
    if heater_band or not rects_and_raw_cells_only:
        heater_data = _apply_perpendicular_heater_clearance(
            heater_data,
            clearance_um=float(heater_clearance_um),
            materialize_cells=not rects_and_raw_cells_only,
        )
    if rects_and_raw_cells_only:
        return StaticObstacleMapData(
            grid=waveguide_data.grid,
            raw_blocked_cells=waveguide_data.raw_blocked_cells | heater_data.raw_blocked_cells,
            blocked_cells=set(),
            port_open_cells=set(),
            benchmark=all_benchmark,
            raw_static_rects=waveguide_data.raw_static_rects + heater_data.raw_static_rects,
            blocked_static_rects=(
                waveguide_data.blocked_static_rects + heater_data.blocked_static_rects
            ),
        )
    return _merge_static_obstacle_data(
        all_benchmark,
        waveguide_data,
        heater_data,
        rust_backend=rust_backend,
    )


def _build_layer_group_static_obstacles(
    all_benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
    rust_backend: Any,
) -> StaticObstacleMapData:
    """The obstacles of the shapes of `all_benchmark` on `config.obstacle_layers`.

    Raises:
        ValueError: the shapes do not say their layers.
    """
    if all_benchmark.polygons and len(all_benchmark.polygon_layers) != len(all_benchmark.polygons):
        raise ValueError(
            "a static obstacle map with a heater clearance splits its shapes by layer; "
            "the benchmark it is built from has to give `polygon_layers`"
        )
    group_layers = set(_normalize_layers(config.obstacle_layers or ()))
    indices = [
        index for index, layer in enumerate(all_benchmark.polygon_layers) if layer in group_layers
    ]
    # the die box is given, so the box of the shapes is not read again
    benchmark = ExtractedBenchmark(
        polygons=[all_benchmark.polygons[index] for index in indices],
        ports=all_benchmark.ports,
        bbox=all_benchmark.bbox,
        polygon_layers=[all_benchmark.polygon_layers[index] for index in indices],
        polygon_owners=(
            [all_benchmark.polygon_owners[index] for index in indices]
            if all_benchmark.polygon_owners
            else []
        ),
    )

    if not benchmark.polygons:
        return _empty_layer_group_static_obstacles(benchmark, config)
    return _build_static_obstacle_map_rust(benchmark, config, rust_backend)


def _apply_perpendicular_heater_clearance(
    data: StaticObstacleMapData,
    *,
    clearance_um: float,
    materialize_cells: bool = True,
) -> StaticObstacleMapData:
    radius = math.ceil(max(0.0, clearance_um) / data.grid.grid_size_um)
    raw_rects = data.raw_static_rects or tuple(
        rect
        for polygon in data.benchmark.polygons
        if (rect := polygon_to_grid_rect(polygon, data.grid)) is not None
    )
    if radius <= 0 or not raw_rects:
        return StaticObstacleMapData(
            grid=data.grid,
            raw_blocked_cells=data.raw_blocked_cells,
            blocked_cells=data.blocked_cells,
            port_open_cells=data.port_open_cells,
            raw_static_rects=raw_rects,
            blocked_static_rects=data.blocked_static_rects or raw_rects,
            benchmark=data.benchmark,
            build_stats=data.build_stats,
            rust_blocked_cell_handle=data.rust_blocked_cell_handle,
        )

    blocked_rects = tuple(
        _expand_rect_perpendicular_to_long_axis(rect, radius) for rect in raw_rects
    )
    blocked_cells = (
        set(_materialize_grid_rects(blocked_rects, data.grid)) if materialize_cells else set()
    )
    return StaticObstacleMapData(
        grid=data.grid,
        raw_blocked_cells=data.raw_blocked_cells,
        blocked_cells=blocked_cells,
        port_open_cells=data.port_open_cells,
        raw_static_rects=raw_rects,
        blocked_static_rects=blocked_rects,
        benchmark=data.benchmark,
        build_stats=data.build_stats,
        # Expanded rects invalidate the old handle; merge rebuilds it from rects/cells.
        rust_blocked_cell_handle=None,
    )


def _expand_rect_perpendicular_to_long_axis(rect: GridRect, radius: int) -> GridRect:
    x_min, y_min, x_max, y_max = rect
    width = x_max - x_min + 1
    height = y_max - y_min + 1
    if width >= height:
        return (x_min, y_min - radius, x_max, y_max + radius)
    return (x_min - radius, y_min, x_max + radius, y_max)


def _materialize_grid_rects(rects: Iterable[GridRect], grid: GridSpec) -> Iterable[GridCell]:
    for x_min, y_min, x_max, y_max in rects:
        for y in range(max(0, y_min), min(grid.height - 1, y_max) + 1):
            for x in range(max(0, x_min), min(grid.width - 1, x_max) + 1):
                yield (x, y)


def _merge_static_obstacle_data(
    benchmark: ExtractedBenchmark,
    *data_items: StaticObstacleMapData,
    rust_backend: Any | None = None,
) -> StaticObstacleMapData:
    if not data_items:
        raise ValueError("at least one static obstacle map is required")

    grid = data_items[0].grid
    for data in data_items[1:]:
        if data.grid != grid:
            raise ValueError("split static obstacle maps produced different grids")

    build_stats = _merge_build_stats(data_items)
    raw_blocked_cells = set().union(*(data.raw_blocked_cells for data in data_items))
    blocked_cells = set().union(*(data.blocked_cells for data in data_items))
    port_open_cells = set().union(*(data.port_open_cells for data in data_items))
    raw_static_rects = tuple(rect for data in data_items for rect in data.raw_static_rects)
    blocked_static_rects = tuple(rect for data in data_items for rect in data.blocked_static_rects)
    if build_stats is not None:
        # Every layer group sees all the ports, so the sums count them once
        # per group; the merged map has each port and each opened cell once.
        build_stats["port_count"] = len(benchmark.ports)
        build_stats["port_open_cell_count"] = len(port_open_cells)
        # The groups' obstacles overlap, so neither is the blocked area a sum.
        # A handle-only map has neither cells nor rectangles here and keeps the sum.
        if raw_blocked_cells or raw_static_rects:
            build_stats["raw_blocked_cell_count"] = _blocked_area_cells(
                raw_blocked_cells, raw_static_rects, rust_backend
            )
        if blocked_cells or blocked_static_rects:
            build_stats["blocked_cell_count"] = _blocked_area_cells(
                blocked_cells, blocked_static_rects, rust_backend
            )
    return StaticObstacleMapData(
        grid=grid,
        raw_blocked_cells=raw_blocked_cells,
        blocked_cells=blocked_cells,
        port_open_cells=port_open_cells,
        raw_static_rects=raw_static_rects,
        blocked_static_rects=blocked_static_rects,
        benchmark=benchmark,
        build_stats=build_stats,
        rust_blocked_cell_handle=_merge_rust_static_cell_handles(
            data_items,
            blocked_cells=blocked_cells,
            rust_backend=rust_backend,
        ),
    )


def _blocked_area_cells(
    cells: set[GridCell], rects: Sequence[GridRect], rust_backend: Any | None
) -> int:
    """The number of cells a merged map blocks: its cells and its rectangles together.

    A cell that is in the set and under a rectangle, or under several
    rectangles, counts once.
    """
    blocked_area = getattr(rust_backend, "static_blocked_area_rs", None)
    if blocked_area is None:
        raise RuntimeError(
            "The Rust extension has no static_blocked_area_rs. Rebuild "
            "photonic_router._rust with `python3 -m maturin develop --release`."
        )
    return int(blocked_area(list(cells), list(rects)))


def _merge_rust_static_cell_handles(
    data_items: Iterable[StaticObstacleMapData],
    *,
    blocked_cells: set[GridCell],
    rust_backend: Any | None,
) -> Any | None:
    handle_cls = (
        getattr(rust_backend, "PyStaticCellSet", None) if rust_backend is not None else None
    )
    if handle_cls is None:
        return None
    handle = None
    for data in data_items:
        data_handle = data.rust_blocked_cell_handle
        if data_handle is not None:
            handle = data_handle if handle is None else handle.merged_with(data_handle)
        elif handle is not None and data.blocked_static_rects:
            handle = handle.merged_with_rects(
                list(data.blocked_static_rects),
                int(data.grid.width),
                int(data.grid.height),
            )
        elif data.blocked_cells:
            if handle is None:
                handle = handle_cls(list(data.blocked_cells))
            else:
                handle = handle.merged_with_cells(list(data.blocked_cells))
    return handle if handle is not None else handle_cls(list(blocked_cells))


def _merge_build_stats(data_items: Iterable[StaticObstacleMapData]) -> dict[str, Any] | None:
    merged: dict[str, Any] = {}
    saw_stats = False
    for data in data_items:
        stats = data.build_stats
        if not stats:
            continue
        saw_stats = True
        for key, value in stats.items():
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                merged[key] = merged.get(key, 0) + value
            elif key not in merged:
                merged[key] = value
    return merged if saw_stats else None


def _normalize_layers(layers: Iterable[Any]) -> tuple[tuple[int, int], ...]:
    normalized: list[tuple[int, int]] = []
    for layer in layers:
        if not isinstance(layer, tuple) or len(layer) < 2:
            raise ValueError(f"layer must be a (layer, datatype) tuple, got {layer!r}")
        normalized.append((int(layer[0]), int(layer[1])))
    return tuple(normalized)


def _empty_layer_group_static_obstacles(
    benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
) -> StaticObstacleMapData:
    """Obstacle data for a layer group without geometry: only the port openings.

    Used by the heater-clearance split when one of the two layer groups has no
    polygons; the grid and the port-opening cells match what the Rust builder
    produces for the other group, so the two merge cell for cell.
    """

    grid = make_grid_spec(
        benchmark,
        grid_size_um=config.grid_size_um,
        security_margin_um=config.security_margin_um,
        die_bbox=config.die_bbox,
        chip_add_x_um=config.chip_add_x_um,
        chip_add_y_um=config.chip_add_y_um,
    )
    port_radius = math.ceil(config.port_open_radius_um / config.grid_size_um)
    port_open_cells = build_port_open_cells(benchmark, grid, port_radius)
    return StaticObstacleMapData(
        grid=grid,
        raw_blocked_cells=set(),
        blocked_cells=set(),
        port_open_cells=port_open_cells,
        benchmark=benchmark,
    )


def _build_static_obstacle_map_rust(
    benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
    rust_backend: Any,
) -> StaticObstacleMapData:
    ports = [(port.position[0], port.position[1]) for port in benchmark.ports]
    effective_die_bbox = resolve_die_bbox(benchmark, config)
    result = rust_backend.build_static_obstacle_map_rs(
        benchmark.polygons,
        ports,
        config.grid_size_um,
        config.security_margin_um,
        config.clearance_um,
        config.clearance_metric,
        config.port_open_radius_um,
        effective_die_bbox,
        config.obstacle_mode,
        config.clear_port_open_cells_from_static,
        config.materialize_bbox_cells,
        config.populate_obstacle_map,
        config.materialize_cell_sets,
    )

    width_raw, height_raw, grid_size_raw, origin_raw, die_bbox_raw = result["grid"]
    width = int(width_raw)
    height = int(height_raw)
    grid_size_um = float(grid_size_raw)
    origin = (float(origin_raw[0]), float(origin_raw[1]))
    die_bbox = (
        float(die_bbox_raw[0]),
        float(die_bbox_raw[1]),
        float(die_bbox_raw[2]),
        float(die_bbox_raw[3]),
    )
    blocked_cells = (
        set(map(tuple, result.get("blocked_cells", ()))) if config.materialize_cell_sets else set()
    )
    port_open_cells = (
        set(map(tuple, result.get("port_open_cells", ())))
        if config.materialize_cell_sets
        else set()
    )

    def _coerce_grid_rects(rects: Iterable[Sequence[Any]]) -> tuple[GridRect, ...]:
        coerced: list[GridRect] = []
        for rect in rects:
            if len(rect) != 4:
                raise ValueError(f"grid rect must contain exactly 4 coordinates, got {rect!r}")
            coerced.append((int(rect[0]), int(rect[1]), int(rect[2]), int(rect[3])))
        return tuple(coerced)

    raw_static_rects = _coerce_grid_rects(result.get("raw_static_rects", ()))
    blocked_static_rects = _coerce_grid_rects(result.get("blocked_static_rects", ()))
    compact_bbox_requested = (
        config.obstacle_mode == "bounding_boxes" and not config.materialize_bbox_cells
    )
    if compact_bbox_requested and not blocked_static_rects:
        extension_path = getattr(rust_backend, "__file__", "<unknown>")
        raise RuntimeError(
            "Compact bounding-box mode requested, but the Rust obstacle builder "
            "returned no blocked_static_rects. "
            f"Loaded extension: {extension_path}. "
            "Rebuild photonic_router._rust with "
            "`python3 -m maturin develop --release` and verify the active extension path."
        )

    rust_blocked_cell_handle = result.get("blocked_cell_handle")
    if not config.materialize_cell_sets and rust_blocked_cell_handle is None:
        extension_path = getattr(rust_backend, "__file__", "<unknown>")
        raise RuntimeError(
            "Handle-only static obstacle mode requested, but the Rust obstacle "
            "builder returned no blocked_cell_handle. "
            f"Loaded extension: {extension_path}. "
            "Rebuild photonic_router._rust with "
            "`python3 -m maturin develop --release` or enable "
            "materialize_cell_sets."
        )

    stats_raw = result.get("stats")
    build_stats = (
        {str(key): value for key, value in stats_raw.items()}
        if isinstance(stats_raw, dict)
        else None
    )
    return StaticObstacleMapData(
        grid=GridSpec(
            width=width,
            height=height,
            grid_size_um=grid_size_um,
            origin=origin,
            die_bbox=die_bbox,
        ),
        raw_blocked_cells=(
            set(map(tuple, result.get("raw_blocked_cells", ())))
            if config.materialize_cell_sets
            else set()
        ),
        blocked_cells=blocked_cells,
        port_open_cells=port_open_cells,
        raw_static_rects=raw_static_rects,
        blocked_static_rects=blocked_static_rects,
        benchmark=benchmark,
        build_stats=build_stats,
        rust_blocked_cell_handle=rust_blocked_cell_handle,
    )


def load_rust_backend() -> Any | None:
    """Return the compiled extension `photonic_router._rust`, or None when it is not installed.

    The installed module is the only kernel: `maturin develop --release`
    puts it there. Up to 2026-12-07 a library found under the repository's
    `target/` was loaded when the import failed, without a word; that could
    be a build of another state of the sources (review of 2026-12-02, B6-06).
    """
    try:
        return import_module("photonic_router._rust")
    except ImportError:
        return None


def _require_rust_backend() -> Any:
    backend = load_rust_backend()
    if backend is None:
        raise ImportError(
            "photonic_router._rust is not importable; build the extension with "
            "`maturin develop --release` using the interpreter that runs the flow"
        )
    return backend


def make_grid_spec(
    benchmark: ExtractedBenchmark,
    *,
    grid_size_um: float,
    security_margin_um: float,
    die_bbox: BBox | None = None,
    chip_add_x_um: float = 0.0,
    chip_add_y_um: float = 0.0,
) -> GridSpec:
    """Compute die bounds, grid dimensions, and grid origin."""

    if grid_size_um <= 0:
        raise ValueError("grid_size_um must be positive")

    if die_bbox is not None:
        bbox = die_bbox
    else:
        bbox = expand_bbox(benchmark.bbox, security_margin_um)
        bbox = expand_bbox_xy(
            bbox,
            chip_add_x_um=chip_add_x_um,
            chip_add_y_um=chip_add_y_um,
        )
    xmin, ymin, xmax, ymax = bbox
    if xmax < xmin or ymax < ymin:
        raise ValueError(f"invalid die bbox: {bbox}")

    width = math.ceil((xmax - xmin) / grid_size_um)
    height = math.ceil((ymax - ymin) / grid_size_um)

    return GridSpec(
        width=max(width, 0),
        height=max(height, 0),
        grid_size_um=grid_size_um,
        origin=(xmin, ymin),
        die_bbox=bbox,
    )


def resolve_die_bbox(
    benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
) -> BBox:
    """Resolve the effective die bbox used by static obstacle builders."""

    return make_grid_spec(
        benchmark,
        grid_size_um=config.grid_size_um,
        security_margin_um=config.security_margin_um,
        die_bbox=config.die_bbox,
        chip_add_x_um=config.chip_add_x_um,
        chip_add_y_um=config.chip_add_y_um,
    ).die_bbox


def grid_spec_of_component(component: object, config: StaticObstacleMapConfig) -> GridSpec:
    """The grid `build_static_obstacle_map` gives `component`, without rasterising it.

    The box is the one the map is built on: the geometry on
    `config.obstacle_layers` and the ports, not everything the layout holds.
    A shape on another layer (a frame around a circuit read from a GDS) does
    not move it.
    """
    benchmark = extract_benchmark(component, layers=config.obstacle_layers, as_bounding_boxes=True)
    return make_grid_spec(
        benchmark,
        grid_size_um=config.grid_size_um,
        security_margin_um=config.security_margin_um,
        die_bbox=config.die_bbox,
        chip_add_x_um=config.chip_add_x_um,
        chip_add_y_um=config.chip_add_y_um,
    )


def expand_bbox(bbox: BBox, margin_um: float) -> BBox:
    """Expand a physical bbox by `margin_um` on every side."""

    xmin, ymin, xmax, ymax = bbox
    return (
        xmin - margin_um,
        ymin - margin_um,
        xmax + margin_um,
        ymax + margin_um,
    )


def expand_bbox_xy(
    bbox: BBox,
    *,
    chip_add_x_um: float,
    chip_add_y_um: float,
) -> BBox:
    """Expand a physical bbox by independent x/y margins on each side."""

    add_x = _validate_nonnegative_margin(chip_add_x_um, "chip_add_x_um")
    add_y = _validate_nonnegative_margin(chip_add_y_um, "chip_add_y_um")
    xmin, ymin, xmax, ymax = bbox
    return (
        xmin - add_x,
        ymin - add_y,
        xmax + add_x,
        ymax + add_y,
    )


def resolve_routable_bbox(
    benchmark: ExtractedBenchmark,
    config: StaticObstacleMapConfig,
) -> BBox:
    """Return the chip area routes may use, in micrometers.

    An explicit `die_bbox` is routable as a whole. Otherwise the routable area
    is the component bbox (polygons and ports) plus the explicit
    `chip_add_x_um`/`chip_add_y_um` margins. The `security_margin_um` padding
    that `make_grid_spec` adds around it is grid slack for clearances and
    port stubs, never routing space: without this rule a route could leave
    the chip east of the output couplers and come back.
    """

    if config.die_bbox is not None:
        return config.die_bbox
    return expand_bbox_xy(
        benchmark.bbox,
        chip_add_x_um=config.chip_add_x_um,
        chip_add_y_um=config.chip_add_y_um,
    )


def _outside_cell_counts(
    origin: float,
    grid_size_um: float,
    cells: int,
    lo: float,
    hi: float,
) -> tuple[int, int]:
    """Cells on one axis below the cell of `lo` / above the cell of `hi` (count, count).

    `lo`/`hi` snap to cells exactly like port coordinates (`floor_snap_to_grid`),
    so a port sitting on the routable bbox keeps its cell.
    """

    below = min(max(floor_snap_to_grid(lo, origin, grid_size_um), 0), cells)
    first_above = floor_snap_to_grid(hi, origin, grid_size_um) + 1
    first_above = min(max(first_above, below), cells)
    return below, cells - first_above


def chip_boundary_keepout_rects(grid: GridSpec, routable_bbox: BBox) -> tuple[GridRect, ...]:
    """Static rects covering every grid cell outside `routable_bbox`.

    At most four disjoint bands (west, east, south, north). The bbox bounds
    snap to cells like ports do, so a port sitting on the component bbox keeps
    its cell routable.
    """

    if grid.width <= 0 or grid.height <= 0:
        return ()
    xmin, ymin, xmax, ymax = routable_bbox
    ox, oy = grid.origin
    west, east = _outside_cell_counts(ox, grid.grid_size_um, grid.width, xmin, xmax)
    south, north = _outside_cell_counts(oy, grid.grid_size_um, grid.height, ymin, ymax)
    x_hi = grid.width - 1
    y_hi = grid.height - 1
    rects: list[GridRect] = []
    if west > 0:
        rects.append((0, 0, west - 1, y_hi))
    if east > 0:
        rects.append((grid.width - east, 0, x_hi, y_hi))
    inner_x_lo = west
    inner_x_hi = grid.width - east - 1
    if inner_x_hi >= inner_x_lo:
        if south > 0:
            rects.append((inner_x_lo, 0, inner_x_hi, south - 1))
        if north > 0:
            rects.append((inner_x_lo, grid.height - north, inner_x_hi, y_hi))
    return tuple(rects)


@dataclass(frozen=True)
class ChipEdgeRoom:
    """A port that faces a chip edge with less room than a route needs to turn away."""

    #: "left", "right", "bottom" or "top"
    edge: str
    #: "x" or "y": the `--chip-add-<axis>-um` switch that moves this edge
    axis: str
    #: both as the router counts them: whole cells from the port's cell to the last routable one
    room_um: float
    needed_um: float


def missing_room_at_chip_edge(
    grid: GridSpec,
    routable_bbox: BBox,
    port_xy: Point,
    heading: int,
    needed_cells: int,
) -> ChipEdgeRoom | None:
    """The room a port lacks towards the chip edge it faces; None when it has enough.

    `heading` is the port's outward direction in eighths of a turn (0 east,
    2 north); a diagonal one faces no edge. The room is counted in cells
    from the port's cell to the last cell inside `routable_bbox`, snapped
    like `chip_boundary_keepout_rects` snaps it. `needed_cells` is what the
    caller's router needs there: with fewer cells no route leaves the port.
    """
    if heading % 2:
        return None
    axis = (heading // 2) % 2
    outward = heading % 8 in (0, 2)
    edge_um = routable_bbox[axis + (2 if outward else 0)]
    size = grid.grid_size_um
    edge_cell = floor_snap_to_grid(edge_um, grid.origin[axis], size)
    port_cell = floor_snap_to_grid(port_xy[axis], grid.origin[axis], size)
    room_cells = max(0, edge_cell - port_cell if outward else port_cell - edge_cell)
    if room_cells >= needed_cells:
        return None
    return ChipEdgeRoom(
        edge=(("left", "right"), ("bottom", "top"))[axis][outward],
        axis="xy"[axis],
        room_um=room_cells * size,
        needed_um=needed_cells * size,
    )


def _validate_nonnegative_margin(value: float, name: str) -> float:
    value = float(value)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be a finite non-negative value")
    return value


def floor_snap_to_grid(coord: float, origin: float, grid_size_um: float) -> int:
    """Floor-snap one physical micrometer coordinate to a grid-cell index."""

    return math.floor((coord - origin) / grid_size_um)


def cell_center_coordinate(cell: int, origin: float, grid_size_um: float) -> float:
    """Return the physical coordinate of one grid-cell center on one axis."""

    return origin + (cell + 0.5) * grid_size_um


def physical_to_grid(x: float, y: float, grid: GridSpec) -> GridCell:
    """Convert physical micrometer coordinates to integer grid coordinates."""

    xmin, ymin = grid.origin
    gx = floor_snap_to_grid(x, xmin, grid.grid_size_um)
    gy = floor_snap_to_grid(y, ymin, grid.grid_size_um)
    return gx, gy


def grid_cell_center(gx: int, gy: int, grid: GridSpec) -> Point:
    """Return the physical center of a grid cell in micrometers."""

    xmin, ymin = grid.origin
    return (
        cell_center_coordinate(gx, xmin, grid.grid_size_um),
        cell_center_coordinate(gy, ymin, grid.grid_size_um),
    )


def polygon_to_grid_rect(polygon: Polygon, grid: GridSpec) -> GridRect | None:
    """Conservatively map a polygon bbox to an inclusive grid rectangle."""

    if len(polygon) < 3:
        return None

    min_x = min(point[0] for point in polygon)
    max_x = max(point[0] for point in polygon)
    min_y = min(point[1] for point in polygon)
    max_y = max(point[1] for point in polygon)

    gx_min = math.floor((min_x - grid.origin[0]) / grid.grid_size_um)
    gy_min = math.floor((min_y - grid.origin[1]) / grid.grid_size_um)
    gx_max = math.ceil((max_x - grid.origin[0]) / grid.grid_size_um) - 1
    gy_max = math.ceil((max_y - grid.origin[1]) / grid.grid_size_um) - 1

    gx_min = max(gx_min, 0)
    gy_min = max(gy_min, 0)
    gx_max = min(gx_max, grid.width - 1)
    gy_max = min(gy_max, grid.height - 1)

    if gx_min > gx_max or gy_min > gy_max:
        return None

    return gx_min, gy_min, gx_max, gy_max


def inflate_cells(
    cells: Iterable[GridCell],
    width: int,
    height: int,
    radius: int,
    *,
    metric: str,
) -> set[GridCell]:
    """Expand cells by Manhattan or Chebyshev distance, clipped to grid bounds."""

    if radius < 0:
        raise ValueError("radius must be non-negative")

    normalized_metric = metric.lower()
    if normalized_metric not in {"manhattan", "chebyshev"}:
        raise ValueError("metric must be 'manhattan' or 'chebyshev'")

    inflated: set[GridCell] = set()
    for gx, gy in cells:
        if not in_bounds(gx, gy, width, height):
            continue
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                if normalized_metric == "manhattan":
                    include = abs(dx) + abs(dy) <= radius
                else:
                    include = max(abs(dx), abs(dy)) <= radius

                if not include:
                    continue

                nx = gx + dx
                ny = gy + dy
                if in_bounds(nx, ny, width, height):
                    inflated.add((nx, ny))

    return inflated


def build_port_open_cells(
    benchmark: ExtractedBenchmark,
    grid: GridSpec,
    radius: int,
) -> set[GridCell]:
    """Generate temporary opening cells around every extracted port."""

    base_cells = [
        physical_to_grid(port.position[0], port.position[1], grid) for port in benchmark.ports
    ]
    return inflate_cells(base_cells, grid.width, grid.height, radius, metric="chebyshev")


def in_bounds(gx: int, gy: int, width: int, height: int) -> bool:
    """Whether the cell (gx, gy) lies inside a grid of `width` by `height` cells."""
    return 0 <= gx < width and 0 <= gy < height


def grid_to_svg(
    grid: GridSpec,
    blocked_cells: Iterable[GridCell],
    port_open_cells: Iterable[GridCell] = (),
    *,
    max_cell_px: int = 8,
) -> str:
    """Render die, grid, obstacle cells, and port openings as a compact SVG string."""

    if grid.width <= 0 or grid.height <= 0:
        return '<svg xmlns="http://www.w3.org/2000/svg" width="1" height="1" />\n'

    cell_px = max(1, min(max_cell_px, 1200 // max(grid.width, grid.height, 1)))
    width_px = grid.width * cell_px
    height_px = grid.height * cell_px

    parts: list[str] = [
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width_px}" height="{height_px}" '
            f'viewBox="0 0 {grid.width} {grid.height}">'
        ),
        '<rect width="100%" height="100%" fill="#eeeeee" />',
        '<path d="'
        + " ".join(f"M {x} 0 V {grid.height}" for x in range(grid.width + 1))
        + " "
        + " ".join(f"M 0 {y} H {grid.width}" for y in range(grid.height + 1))
        + '" stroke="#3fa34d" stroke-width="0.025" vector-effect="non-scaling-stroke" '
        + 'opacity="0.75" fill="none" />',
    ]

    for gx, gy in sorted(blocked_cells):
        svg_y = grid.height - gy - 1
        parts.append(f'<rect x="{gx}" y="{svg_y}" width="1" height="1" fill="#000000" />')

    for gx, gy in sorted(port_open_cells):
        svg_y = grid.height - gy - 1
        parts.append(
            f'<rect class="port-access" x="{gx}" y="{svg_y}" width="1" height="1" '
            'fill="#d93025" opacity="0.38" />'
        )

    parts.append("</svg>")
    return "\n".join(parts) + "\n"

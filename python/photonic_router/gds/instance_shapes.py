"""The shapes of a layout by the top-level instance they belong to.

One copy of the answer to "whose shape is this" for the verifier, which
judges a route on the shape of an instance that owns neither of its ports
(`verify.photonic_verification`), and for the obstacle map, whose shapes
are extracted here with their owners (`benchmark_extractor`) so that the
search can keep the cells a foreign shape blocks closed at a port
(`routing.shape_owners`).
"""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from typing import TYPE_CHECKING, Any

import klayout.db as kdb

if TYPE_CHECKING:
    from gdsfactory.component import Component

Layer = tuple[int, int]


def layers_of(component: Component) -> list[Layer]:
    """Every layer the layout of `component` knows, as (layer, datatype)."""
    return [(int(info.layer), int(info.datatype)) for info in component.kcl.layout.layer_infos()]


def resolved_layer(component: Component, layer: Any) -> Layer:
    """A layer given as (layer, datatype), as a name of the active PDK or as a layer index.

    The three forms `Component.get_polygons(layers=...)` takes.

    Raises:
        ValueError: `layer` is none of the three; the message names it.
    """
    if isinstance(layer, (tuple, list)) and len(layer) == 2:
        try:
            return (int(layer[0]), int(layer[1]))
        except (TypeError, ValueError):
            pass
    elif isinstance(layer, (str, int)):
        import gdsfactory as gf

        layout = component.kcl.layout
        try:
            index = int(gf.get_layer(layer))
        except (ValueError, TypeError, KeyError):
            index = -1
        if index >= 0 and layout.is_valid_layer(index):
            info = layout.get_info(index)
            return (int(info.layer), int(info.datatype))
    raise ValueError(
        f"layer {layer!r} is not a layer of the layout: give (layer, datatype) as two "
        "integers, the name of a layer of the active PDK, or a layer index of the layout"
    )


def shapes_with_owners(
    component: Component, layers: Iterable[Any] | None
) -> Iterator[tuple[Layer, str | None, kdb.Polygon]]:
    """Every shape of `component` on `layers`, with its layer and the instance it belongs to.

    The owner is the name of the top-level instance the shape lies below,
    None for a shape the top cell draws itself. `layers=None` takes every
    layer of the layout; a layer is given in one of the forms of
    `resolved_layer`. The shapes are the ones
    `Component.get_polygons(merge=False, layers=layers)` gives, point for
    point in database units; only their order differs (per layer the top
    cell first, then instance by instance).
    """
    for raw_layer in layers_of(component) if layers is None else layers:
        layer = resolved_layer(component, raw_layer)
        for polygon in top_cell_layer_region(component, layer).each():
            yield layer, None, polygon
        for owner, region in instance_layer_regions(component, layer).items():
            for polygon in region.each():
                yield layer, owner, polygon


def instance_layer_regions(component: Component, layer: Layer) -> dict[str, kdb.Region]:
    """Per name of a top-level instance, its shapes on `layer` in the top cell's coordinates.

    The shapes of the whole hierarchy below the instance, every element of
    an array included. Instances that share a name share one region. An
    instance without a shape on the layer is left out, and so are the
    shapes drawn in the top cell itself (`top_cell_layer_region`). The
    shapes are not merged: `each()` of a region gives them one by one, as
    `Component.get_polygons(merge=False)` does for the whole layout.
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
        region = regions.setdefault(str(placed.name), kdb.Region())
        region += region_below(layout, instance, layer_index)
    return regions


def region_below(layout: kdb.Layout, instance: kdb.Instance, layer_index: int) -> kdb.Region:
    """The shapes on a layer below one instance of the top cell, in the top cell's coordinates.

    A shape is transformed once, by the placement of the instance and the
    placements below it together, and rounded to the database unit once:
    transformed in two steps, a shape of a child placed at an angle that is
    no multiple of 90 degrees came out 1 dbu beside where
    `Component.get_polygons` has it.
    """
    region = kdb.Region()
    cell = layout.cell(instance.cell_index)
    for trans in _instance_transformations(instance):
        region += kdb.Region(cell.begin_shapes_rec(layer_index), trans)
    return region


def top_cell_layer_region(component: Component, layer: Layer) -> kdb.Region:
    """The shapes on `layer` that the top cell draws itself, below no instance; not merged."""
    layout = component.kcl.layout
    layer_index = layout.find_layer(layer[0], layer[1])
    if layer_index is None:
        return kdb.Region()
    return kdb.Region(layout.cell(component.cell_index()).shapes(layer_index))


def _instance_transformations(instance: kdb.Instance) -> list[kdb.ICplxTrans]:
    """Where an instance places its cell: once, or once per element of a regular array."""
    if not instance.is_regular_array():
        return [instance.cplx_trans]
    return [
        kdb.ICplxTrans(kdb.Trans(instance.a * column + instance.b * row)) * instance.cplx_trans
        for column in range(instance.na)
        for row in range(instance.nb)
    ]

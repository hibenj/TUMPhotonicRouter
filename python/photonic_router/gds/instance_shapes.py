"""The shapes of a layout by the top-level instance they belong to.

One copy of the answer to "whose shape is this" for the verifier, which
judges a route on the shape of an instance that owns neither of its ports
(`verify.photonic_verification`), and for the search, which keeps the
cells around such a shape closed at a port (`routing.shape_owners`).
"""

from __future__ import annotations

import klayout.db as kdb
from gdsfactory.component import Component

Layer = tuple[int, int]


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
        in_cell = kdb.Region(layout.cell(instance.cell_index).begin_shapes_rec(layer_index))
        region = regions.setdefault(str(placed.name), kdb.Region())
        for trans in _instance_transformations(instance):
            region += in_cell.transformed(trans)
    return regions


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

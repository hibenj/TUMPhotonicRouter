"""The shapes of a layout by the top-level instance they belong to.

One copy of the answer to "whose shape is this" for the verifier, which
judges a route on the shape of an instance that owns neither of its ports
(`verify.photonic_verification`), and for the hand-off, which refuses a
port whose route starts on such a shape (`routing.shape_owners`).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import klayout.db as kdb

if TYPE_CHECKING:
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
        region = regions.setdefault(str(placed.name), kdb.Region())
        cell = layout.cell(instance.cell_index)
        for placement in placements_of(instance):
            region += region_below(cell, placement, layer_index)
    return regions


def region_below(
    cell: kdb.Cell,
    placement: kdb.ICplxTrans,
    layer_index: int,
    *,
    touching: kdb.Box | None = None,
) -> kdb.Region:
    """The shapes on a layer below one placement of `cell` in the top cell, in its coordinates.

    `placement` is one of `placements_of` an instance of the top cell. A
    shape is transformed once, by that placement and the placements below
    it together, and rounded to the database unit once, which is where
    `Component.get_polygons` has it. Transformed in two steps (into the
    cell of the instance, rounded, then into the top cell, rounded again)
    a shape comes out up to 1 dbu beside that where both the placement
    of the instance and a placement below it are at an angle that is no
    multiple of 90 degrees; with either of them at a multiple of 90
    degrees the two ways give the same shape.

    With `touching`, a box of the top cell, only the shapes whose own box
    touches it, found by the index of the cell and not by a pass over
    all its shapes.
    """
    if touching is None:
        shapes = cell.begin_shapes_rec(layer_index)
    else:
        # one unit wider: the box is rounded when it is turned into the cell
        shapes = cell.begin_shapes_rec_touching(
            layer_index, touching.enlarged(1, 1).transformed(placement.inverted())
        )
    return kdb.Region(shapes, placement)


def top_cell_layer_region(
    component: Component, layer: Layer, *, touching: kdb.Box | None = None
) -> kdb.Region:
    """The shapes on `layer` that the top cell draws itself, below no instance; not merged.

    With `touching`, only the shapes whose own box touches that box, found
    by the index of the cell.
    """
    layout = component.kcl.layout
    layer_index = layout.find_layer(layer[0], layer[1])
    if layer_index is None:
        return kdb.Region()
    cell = layout.cell(component.cell_index())
    if touching is None:
        return kdb.Region(cell.shapes(layer_index))
    shapes = cell.begin_shapes_rec_touching(layer_index, touching)
    shapes.max_depth = 0
    return kdb.Region(shapes)


def placements_of(instance: kdb.Instance) -> list[kdb.ICplxTrans]:
    """Where an instance places its cell: once, or once per element of a regular array."""
    if not instance.is_regular_array():
        return [instance.cplx_trans]
    return [
        kdb.ICplxTrans(kdb.Trans(instance.a * column + instance.b * row)) * instance.cplx_trans
        for column in range(instance.na)
        for row in range(instance.nb)
    ]

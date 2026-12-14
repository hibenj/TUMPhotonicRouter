"""The routed result of a GDS circuit: the user's file with the routes added.

While it routes, the flow works on flat copies of the cells of the file
(`gds_source.py`). The file it writes at the end should not hold those
copies: the user gave cells with names, an inner structure and texts,
and wants them back as they were, with the waveguides, crossings, wires
and pads the router added. So the result is the file as it was read,
and into its top cell go the shapes the routed top cell draws itself
and the instances of it that are no copy of a cell of the file.

The copies are told apart by the names `gds_source` registered them
under. Each instance of the file has to stand in the routed layout as
one such copy at its place; when the places do not agree, a stage has
moved, replaced or flattened a component, or the file is not the one
that was read. The file with the routes added would then not be the
routed layout, and the caller writes the routed layout itself. The same
holds for a file whose database unit the routes do not fit on, and for
an added instance that is an array (no stage makes one today).
"""

from __future__ import annotations

from pathlib import Path

import klayout.db as kdb
from gdsfactory.component import Component

from photonic_router.circuits.gds_source import is_copy_of_a_cell_of_a_file
from photonic_router.gds.gds_write_options import gds_save_options

#: how far the ratio of the two database units may be from a whole number
_SCALE_TOLERANCE = 1e-9


def write_file_with_routes(gds_file: Path, routed_layout: Component, out_file: Path) -> bool:
    """Write `gds_file` with what the router added to `out_file`; False when it cannot be.

    False means nothing was written: the routed layout does not hold one
    copy for each instance of the file at its place, the file is not the
    one that was read (it cannot be read or has no single top cell any
    more), its database unit is no whole fraction of the routed
    layout's, or the router added an array.
    """
    result = kdb.Layout()
    try:
        result.read(str(gds_file))
    except RuntimeError:
        return False
    tops = result.top_cells()
    if len(tops) != 1:
        return False
    top = tops[0]
    routed = routed_layout.kcl.layout
    routed_top = routed_layout.kdb_cell
    added = [
        instance
        for instance in routed_top.each_inst()
        if not is_copy_of_a_cell_of_a_file(routed.cell(instance.cell_index).name)
    ]
    scale = routed.dbu / result.dbu
    if abs(scale - round(scale)) > _SCALE_TOLERANCE:
        # the grid of the file is coarser than the routes: they would be moved onto it
        return False
    if any(instance.is_regular_array() for instance in added):
        return False
    if not _copies_stand_where_the_file_has_its_instances(result, top, routed, routed_top):
        return False

    _add(result, top, routed, routed_top, added, kdb.ICplxTrans(scale))
    out_file.parent.mkdir(parents=True, exist_ok=True)
    result.write(str(out_file), gds_save_options())
    return True


def _copies_stand_where_the_file_has_its_instances(
    result: kdb.Layout, top: kdb.Cell, routed: kdb.Layout, routed_top: kdb.Cell
) -> bool:
    copies = [
        _place(instance)
        for instance in routed_top.each_inst()
        if is_copy_of_a_cell_of_a_file(routed.cell(instance.cell_index).name)
    ]
    in_file = [_place(instance) for instance in top.each_inst()]
    # as the reader decides it: texts are no shape it copies, and what the
    # top cell draws is one more copy at the origin
    if any(not kdb.Region(top.shapes(index)).is_empty() for index in result.layer_indexes()):
        in_file.append(_place_of(kdb.DCplxTrans()))
    return sorted(copies) == sorted(in_file)


def _add(
    result: kdb.Layout,
    top: kdb.Cell,
    routed: kdb.Layout,
    routed_top: kdb.Cell,
    added: list[kdb.Instance],
    to_file: kdb.ICplxTrans,
) -> None:
    """Put the shapes of the routed top cell and its added instances into the file's top cell."""
    for layer_index in routed.layer_indexes():
        shapes = routed_top.shapes(layer_index)
        if shapes.is_empty():
            continue
        target = top.shapes(result.layer(routed.get_info(layer_index)))
        for shape in shapes.each():
            target.insert(shape, to_file)
    cell_of: dict[int, int] = {}
    for instance in added:
        if instance.cell_index not in cell_of:
            source = routed.cell(instance.cell_index)
            # a name the file already uses gets a suffix from KLayout
            cell = result.create_cell(source.name)
            cell.copy_tree(source)
            cell_of[instance.cell_index] = cell.cell_index()
        top.insert(kdb.DCellInstArray(cell_of[instance.cell_index], instance.dcplx_trans))


def _place(instance: kdb.Instance) -> tuple[float, float, float, bool]:
    return _place_of(instance.dcplx_trans)


def _place_of(trans: kdb.DCplxTrans) -> tuple[float, float, float, bool]:
    """Where an instance stands, to the nanometre and the thousandth of a degree."""
    return (
        round(trans.disp.x, 3),
        round(trans.disp.y, 3),
        round(trans.angle % 360.0, 3) % 360.0,
        bool(trans.is_mirror()),
    )

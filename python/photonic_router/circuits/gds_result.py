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
one such copy; when the count does not agree, a stage has replaced or
flattened a component, the file with the routes added would not be the
routed layout, and the caller writes the routed layout itself.
"""

from __future__ import annotations

from pathlib import Path

import klayout.db as kdb
from gdsfactory.component import Component

from photonic_router.circuits.gds_source import is_copy_of_a_cell_of_a_file
from photonic_router.gds.gds_write_options import gds_save_options


def write_file_with_routes(gds_file: Path, routed_layout: Component, out_file: Path) -> bool:
    """Write `gds_file` with what the router added to `out_file`; False when it cannot be.

    False means nothing was written: the routed layout does not hold one
    copy for each instance of the file, or the file is not the one that
    was read (it has no single top cell any more).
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
    copies = sum(1 for _ in routed_top.each_inst()) - len(added)
    # as the reader decides it: texts are no shape it copies
    own_shapes = any(
        not kdb.Region(top.shapes(index)).is_empty() for index in result.layer_indexes()
    )
    if copies != sum(1 for _ in top.each_inst()) + (1 if own_shapes else 0):
        return False

    to_file = kdb.ICplxTrans(routed.dbu / result.dbu)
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
    result.write(str(out_file), gds_save_options())
    return True

"""KLayout save options shared by every GDS this repository writes."""

from __future__ import annotations

import klayout.db as kdb

from photonic_router.records.centerline_paths import CenterlinePaths

# A GDSII XY record holds at most 8191 points by convention, but its 16-bit
# record-length field overflows at 4095 points (8 bytes each), and KLayout's
# default split threshold (8000) sits above that: a long, finely sampled
# meander then produces records other readers reject. Splitting at 4000
# keeps every record well inside the format.
GDS_MAX_VERTEX_COUNT = 4000


def centerline_paths_on(layer: tuple[int, int] | None) -> CenterlinePaths | None:
    """The centre-line paths on ``layer`` with the split threshold of the file; None for None.

    A path is one XY record like a polygon's, and KLayout does not split a
    path when it writes: one of 4001 to 8191 points is read back with a
    warning, a longer one gives a file KLayout refuses to read. So the
    writer of the paths cuts at `GDS_MAX_VERTEX_COUNT` itself.
    """
    if layer is None:
        return None
    return CenterlinePaths(layer=layer, max_point_count=GDS_MAX_VERTEX_COUNT)


def gds_save_options() -> kdb.SaveLayoutOptions:
    """Return the save options every GDS write of this repository uses.

    A new KLayout options object whose only non-default setting is the split
    threshold: polygons are written with at most `GDS_MAX_VERTEX_COUNT`
    vertices.
    """
    options = kdb.SaveLayoutOptions()
    options.gds2_max_vertex_count = GDS_MAX_VERTEX_COUNT
    return options

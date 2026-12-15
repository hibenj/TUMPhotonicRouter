"""Files made with KLayout alone for the checks of a written GDS (`verify.gds_lengths`,
`verify.gds_connectivity`): pins with a port each, strips drawn from a centre line, paths."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import klayout.db as kdb
from photonic_router.records.centerline_paths import NET_NAME_PROPERTY, PIECE_NUMBER_PROPERTY
from photonic_router.routing_layers import CENTERLINE_LAYER

WIDTH_DBU = 500


@dataclass(frozen=True)
class PathOfFile:
    """One path of the centre-line layer: a piece of the line of `name`."""

    name: str | None
    points: list[tuple[int, int]]
    number: int | None = 0
    width: int = WIDTH_DBU


def write_gds(
    path: Path,
    strips: list[list[tuple[int, int]]],
    pins: dict[str, tuple[int, int]],
    *,
    pieces: list[kdb.Polygon] | None = None,
    more_pins: list[tuple[str, tuple[int, int]]] | None = None,
    paths: list[PathOfFile] | None = None,
) -> Path:
    """A file with one pin instance per entry of `pins` and one strip per centre line (dbu).

    `paths` go on the centre-line layer, each with the properties it names.
    """
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("top")
    pin = layout.create_cell("pin")
    pin.add_meta_info(
        kdb.LayoutMetaInfo(
            "kfactory:ports:0",
            {"name": "o1", "port_type": "optical", "trans": kdb.Trans(0, 0)},
            None,
            True,
        )
    )
    for name, (x, y) in [*pins.items(), *(more_pins or [])]:
        instance = top.insert(kdb.CellInstArray(pin.cell_index(), kdb.Trans(x, y)))
        instance.set_property(0, name)
    layer = layout.layer(1, 0)
    for points in strips:
        top.shapes(layer).insert(
            kdb.Path([kdb.Point(x, y) for x, y in points], WIDTH_DBU).polygon()
        )
    for piece in pieces or []:
        top.shapes(layer).insert(piece)
    for line in paths or []:
        properties = {NET_NAME_PROPERTY: line.name, PIECE_NUMBER_PROPERTY: line.number}
        top.shapes(layout.layer(*CENTERLINE_LAYER)).insert(
            kdb.PathWithProperties(
                kdb.Path([kdb.Point(x, y) for x, y in line.points], line.width),
                {key: value for key, value in properties.items() if value is not None},
            )
        )
    layout.write(str(path))
    return path

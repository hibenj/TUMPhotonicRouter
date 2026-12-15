"""`missing_room_at_chip_edge`: when a port faces a chip edge too closely (issue 180)."""

from __future__ import annotations

import pytest
from photonic_router.static_obstacle_builder import (
    ChipEdgeRoom,
    GridSpec,
    missing_room_at_chip_edge,
)

# a chip of 100 um x 20 um on a 2 um grid that begins 20 um outside it
CHIP = (0.0, 0.0, 100.0, 20.0)
GRID = GridSpec(width=70, height=30, grid_size_um=2.0, origin=(-20.0, -20.0), die_bbox=CHIP)


@pytest.mark.parametrize(
    ("port_xy", "heading", "said"),
    [
        ((50.0, 20.0), 2, ChipEdgeRoom(edge="top", axis="y", room_um=0.0, needed_um=10.0)),
        ((50.0, 12.0), 2, ChipEdgeRoom(edge="top", axis="y", room_um=8.0, needed_um=10.0)),
        ((50.0, 10.0), 2, None),  # five cells: enough
        ((50.0, 20.0), 6, None),  # it looks into the chip
        ((50.0, 4.0), 6, ChipEdgeRoom(edge="bottom", axis="y", room_um=4.0, needed_um=10.0)),
        ((0.0, 10.0), 4, ChipEdgeRoom(edge="left", axis="x", room_um=0.0, needed_um=10.0)),
        ((94.0, 10.0), 0, ChipEdgeRoom(edge="right", axis="x", room_um=6.0, needed_um=10.0)),
        ((100.0, 20.0), 1, None),  # a diagonal heading faces no edge
    ],
)
def test_a_port_lacks_room_when_fewer_cells_than_needed_lie_before_the_edge(
    port_xy: tuple[float, float], heading: int, said: ChipEdgeRoom | None
) -> None:
    assert missing_room_at_chip_edge(GRID, CHIP, port_xy, heading, needed_cells=5) == said

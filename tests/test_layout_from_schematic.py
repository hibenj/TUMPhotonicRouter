from __future__ import annotations

import pytest
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Placement
from photonic_router.records.layout_from_schematic import layout_from_schematic

get_generic_pdk().activate()


def _bbox_tuple(ref) -> tuple[float, float, float, float]:
    bbox = ref.dbbox()
    return (
        float(bbox.left),
        float(bbox.bottom),
        float(bbox.right),
        float(bbox.top),
    )


def test_no_anchor_rotation_is_applied_before_translation(single_rectangle_schematic) -> None:
    layout = layout_from_schematic(single_rectangle_schematic(Placement(x=100, y=0, rotation=90)))

    assert _bbox_tuple(layout.insts["rect_0"]) == pytest.approx((98, 0, 100, 10))


def test_no_anchor_mirror_is_applied_before_translation(single_rectangle_schematic) -> None:
    layout = layout_from_schematic(single_rectangle_schematic(Placement(x=100, y=0, mirror=True)))

    assert _bbox_tuple(layout.insts["rect_0"]) == pytest.approx((90, 0, 100, 2))


@pytest.mark.parametrize("placement", [Placement(y=0), Placement(x=0), Placement()])
def test_a_placement_without_a_coordinate_is_refused(single_rectangle_schematic, placement) -> None:
    """Review of 2026-12-02, B6-01: it was placed at 0 without a word."""
    with pytest.raises(ValueError, match=r"rect_0.*needs x and y"):
        layout_from_schematic(single_rectangle_schematic(placement))

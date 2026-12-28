from __future__ import annotations

import pytest
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Placement
from photonic_router.circuit_error import CircuitContentError
from photonic_router.records.layout_from_schematic import (
    ANCHORS,
    layout_from_schematic,
    what_is_not_read,
)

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


@pytest.mark.parametrize(
    ("placement", "says"),
    [
        (
            Placement(x="a,o2", y=60),
            (
                "instance 'rect_0': x and y of a placement are read as numbers in um; a place "
                "given relative to another instance (x='a,o2', y=60.0) is not read"
            ),
        ),
        (
            Placement(x=0, y="a,o2", port="sw"),
            (
                "instance 'rect_0': x and y of a placement are read as numbers in um; a place "
                "given relative to another instance (x=0.0, y='a,o2') is not read"
            ),
        ),
        (
            Placement(x=float("nan"), y=0),
            "instance 'rect_0': x and y of a placement are numbers in um, got x=nan, y=0.0",
        ),
        (
            Placement(x=0, y=0, port="o1"),
            (
                "instance 'rect_0': port='o1' of a placement is not read; x and y can be given "
                "for a point of the bounding box (sw, se, nw, ne, sc, nc, cw, ce, cc, center), "
                "not for a port of the instance"
            ),
        ),
        (
            Placement(x=0, y=0, dx=3),
            (
                "instance 'rect_0': a shift of a placement (dx=3.0, dy=0) is not read; "
                "add it to x and y"
            ),
        ),
        (
            Placement(x=0, y=0, dy=-2, port="sw"),
            (
                "instance 'rect_0': a shift of a placement (dx=0, dy=-2.0) is not read; "
                "add it to x and y"
            ),
        ),
        (
            Placement(x=0, y=0, xmin=5, ymax=7),
            (
                "instance 'rect_0': xmin=5.0, ymax=7.0 of a placement is not read; give x and y, "
                "with port for the point of the bounding box they are meant for"
            ),
        ),
    ],
)
def test_a_placement_that_says_what_is_not_read_is_refused_with_a_sentence(
    single_rectangle_schematic, placement, says
) -> None:
    """Issue 283: the first two ended as a TypeError or ValueError with a traceback, the
    shift and the edge were passed over and the instance placed without them."""
    with pytest.raises(CircuitContentError) as refused:
        layout_from_schematic(single_rectangle_schematic(placement))

    assert str(refused.value) == says == what_is_not_read("rect_0", placement)


@pytest.mark.parametrize("anchor", ANCHORS)
def test_a_placement_for_a_point_of_the_box_is_read_also_when_it_writes_out_what_it_leaves(
    single_rectangle_schematic, anchor
) -> None:
    """The circuits read from YAML write `dx: 0, dy: 0` and `xmin: null` out: that is no shift."""
    placement = Placement(x=100, y=50, port=anchor, dx=0, dy=0, xmin=None)

    layout = layout_from_schematic(single_rectangle_schematic(placement))

    left, bottom, right, top = _bbox_tuple(layout.insts["rect_0"])
    assert what_is_not_read("rect_0", placement) == ""
    assert (right - left, top - bottom) == pytest.approx((10, 2))
    # the point the name says lies at x, y: s, n, w, e are the sides, c and "center" the middle
    vertical, horizontal = ("c", "c") if anchor == "center" else tuple(anchor)
    at_x = {"w": left, "e": right, "c": (left + right) / 2}[horizontal]
    at_y = {"s": bottom, "n": top, "c": (bottom + top) / 2}[vertical]
    assert (at_x, at_y) == pytest.approx((100, 50))

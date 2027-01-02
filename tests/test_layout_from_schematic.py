from __future__ import annotations

import math

import gdsfactory as gf
import pytest
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Placement, Schematic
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


def _placed(kind: str, placement: Placement):
    schematic = Schematic()
    schematic.add_instance("a", Instance(component=kind), placement)
    (reference,) = layout_from_schematic(schematic).insts
    return reference


def _ports(reference) -> dict[str, tuple[float, float]]:
    return {
        str(port.name): (round(port.center[0], 3), round(port.center[1], 3))
        for port in reference.ports
    }


@pytest.mark.parametrize(
    ("kind", "placement", "box", "o1"),
    [
        # its own box is -10 to 15.5 um: mirrored at x = 10
        ("mmi1x2", Placement(x=0, y=0, mirror=True), (4.5, -1.25, 30.0, 1.25), (30.0, 0.0)),
        ("mmi1x2", Placement(x=30, y=10, mirror=True), (34.5, 8.75, 60.0, 11.25), (60.0, 10.0)),
        # mirrored, then turned about the origin, then moved
        (
            "mmi1x2",
            Placement(x=0, y=0, mirror=True, rotation=90),
            (-1.25, 4.5, 1.25, 30.0),
            (0.0, 30.0),
        ),
        (
            "mmi1x2",
            Placement(x=30, y=10, mirror=True, rotation=270),
            (28.75, -20.0, 31.25, 5.5),
            (30.0, -20.0),
        ),
        # its own box begins at 0.471 um: 0.942 um beside the mirror image at the origin
        (
            "grating_coupler_te",
            Placement(x=0, y=0, mirror=True),
            (-41.493, -12.973, -1.413, 12.973),
            (-1.413, 0.0),
        ),
    ],
)
def test_a_mirrored_placement_without_an_anchor_stands_where_the_router_puts_it(
    kind: str, placement: Placement, box: tuple[float, ...], o1: tuple[float, float]
) -> None:
    """The router's own convention (issue 248), which every Benes and cascade circuit is
    pinned with: the mirror of a reference in gdsfactory, left to right at x = -left of the
    cell, then the turn, then the move. A gdsfactory that mirrors a reference otherwise
    fails here."""
    reference = _placed(kind, placement)

    assert _bbox_tuple(reference) == pytest.approx(box, abs=1e-3)
    assert _ports(reference)["o1"] == pytest.approx(o1, abs=1e-3)


@pytest.mark.parametrize("rotation", [0, 90, 180, 270])
@pytest.mark.parametrize("kind", ["mmi1x2", "grating_coupler_te"])
def test_a_mirrored_placement_of_gdsfactory_is_said_here_with_half_a_turn_and_a_shift(
    kind: str, rotation: int
) -> None:
    """`gf.read.from_yaml` mirrors top to bottom and leaves the box where it was; the same
    place is said to the router as the docstring of `layout_from_schematic` and the user
    guide (section 7.2) give it."""
    theirs = gf.read.from_yaml(
        f"name: mirrored_{kind}_{rotation}\ninstances:\n  a:\n    component: {kind}\n"
        f"placements:\n  a:\n    x: 30\n    y: 10\n    mirror: true\n    rotation: {rotation}\n"
    )
    (given,) = theirs.insts
    left = gf.get_component(kind).dbbox().left
    turn = math.radians(rotation + 180)

    here = _placed(
        kind,
        Placement(
            x=30 + 2 * left * math.cos(turn),
            y=10 + 2 * left * math.sin(turn),
            rotation=(rotation + 180) % 360,
            mirror=True,
        ),
    )

    assert _bbox_tuple(here) == pytest.approx(_bbox_tuple(given), abs=1e-3)
    ports, theirs_ports = _ports(here), _ports(given)
    assert sorted(ports) == sorted(theirs_ports)
    for name, place in ports.items():
        # a place rounded to the nanometre may fall to either side of a half
        assert place == pytest.approx(theirs_ports[name], abs=1e-3)
    # and as it is written for gdsfactory it stands elsewhere
    as_written = _placed(kind, Placement(x=30, y=10, rotation=rotation, mirror=True))
    assert _bbox_tuple(as_written) != pytest.approx(_bbox_tuple(given), abs=1e-3)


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

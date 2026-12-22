"""A placed circuit drawn to images (`photonic_router.ui.view`)."""

from __future__ import annotations

import struct

import klayout.lay as lay
import pytest
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic
from photonic_router.circuit_error import CircuitContentError
from photonic_router.ui.view import MAX_PIXELS, MIN_PIXELS, Box, CircuitView

from tests.fixtures.circuits import circuit_of


def _schematic(*nets: Net) -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=120, y=60))
    for net in nets:
        schematic.add_net(net)
    return schematic


@pytest.fixture
def view() -> CircuitView:
    return CircuitView(circuit_of(_schematic(Net(p1="a,o2", p2="b,o1", name="n0"))))


def _size(png: bytes) -> tuple[int, int]:
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    width, height = struct.unpack(">II", png[16:24])
    return width, height


def _colours(png: bytes) -> set[int]:
    pixels = lay.PixelBuffer.from_png_data(png)
    return {
        pixels.pixel(x, y) & 0xFFFFFF
        for x in range(0, pixels.width(), 2)
        for y in range(0, pixels.height(), 2)
    }


def test_the_instances_are_listed_with_their_component_and_their_box(view):
    assert [(i.name, i.component) for i in view.instances] == [("a", "straight"), ("b", "straight")]
    first, second = view.instances
    assert (first.box.x0, first.box.x1) == pytest.approx((0.0, 20.0))
    assert (second.box.x0, second.box.x1) == pytest.approx((120.0, 140.0))
    assert second.box.y0 < 60.0 < second.box.y1


def test_a_net_is_the_line_between_the_centres_of_its_two_ports(view):
    (net,) = view.nets
    assert (net.name, net.source, net.target) == ("n0", "a,o2", "b,o1")
    assert net.line.as_list() == pytest.approx([20.0, 0.0, 120.0, 60.0])
    assert view.warnings == ()


def test_the_box_of_the_view_holds_the_circuit_with_a_margin(view):
    assert view.box.x0 < 0.0 and view.box.x1 > 140.0
    assert view.box.y0 < 0.0 and view.box.y1 > 60.0
    assert view.box.width < 1.2 * 140.0


def test_an_image_has_the_size_asked_for_and_one_scale(view):
    png, shown = view.image(view.box, 640, 360)

    assert _size(png) == (640, 360)
    assert shown.width / 640 == pytest.approx(shown.height / 360)
    assert shown.x0 <= view.box.x0 + 1e-6 and shown.x1 >= view.box.x1 - 1e-6
    assert shown.y0 <= view.box.y0 + 1e-6 and shown.y1 >= view.box.y1 - 1e-6


def test_the_image_shows_the_waveguides_and_the_line_of_the_net(view):
    whole, _ = view.image(view.box, 400, 300)
    beside, _ = view.image(Box(1000.0, 1000.0, 1100.0, 1050.0), 400, 300)

    assert _colours(beside) == {0xFFFFFF}  # nothing is there
    assert 0xC0392B in _colours(whole)  # the line of the net
    assert len(_colours(whole)) >= 3  # the paper, the net, a layer of the layout


def test_a_closer_box_gives_another_image(view):
    whole, _ = view.image(view.box, 400, 300)
    close, shown = view.image(Box(0.0, -5.0, 20.0, 5.0), 400, 300)

    assert close != whole
    assert shown.width == pytest.approx(20.0)


def test_the_size_of_an_image_is_held_between_the_limits(view):
    small, _ = view.image(view.box, 1, 1)
    large, _ = view.image(view.box, 10**6, 20)

    assert _size(small) == (MIN_PIXELS, MIN_PIXELS)
    assert _size(large) == (MAX_PIXELS, 20)


def test_a_net_at_a_port_the_layout_does_not_have_is_refused_as_the_run_refuses_it():
    broken = circuit_of(
        _schematic(Net(p1="a,o2", p2="b,o1", name="n0"), Net(p1="a,o1", p2="b,o9", name="n1"))
    )

    with pytest.raises(CircuitContentError, match="net n1: the layout has no b,o9"):
        CircuitView(broken)


@pytest.mark.parametrize(
    ("box", "size", "fitted"),
    [
        (Box(0, 0, 100, 50), (200, 100), Box(0, 0, 100, 50)),
        (Box(0, 0, 100, 50), (100, 100), Box(0, -25, 100, 75)),
        (Box(0, 0, 100, 50), (400, 100), Box(-50, 0, 150, 50)),
        (Box(5, 5, 5, 5), (10, 10), Box(4.5, 4.5, 5.5, 5.5)),
    ],
)
def test_a_box_is_fitted_to_the_shape_of_an_image_around_its_centre(box, size, fitted):
    assert box.fitted(*size).as_list() == pytest.approx(fitted.as_list())

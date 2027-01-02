"""A port whose route starts on a foreign shape is refused before the search, and nothing else is.

The hand-off asks one thing of the shapes of other instances (issue 187,
step 2): does every realised route of a net lie on one where it starts.
The start, one straight move from the port on the line of the port, is
asked about in slices as wide as a route and the margin a realised route
has there. The cells a net opens are not part of the question, and
neither is a distance.

The layout of these tests, on a grid of 1 um: the source `a` has its port
at (10.5, 20.5) looking east, its own shape is the block x 5..9. The target
`b` is far away. The foreign instance is called `wall`. A route is 0.5 um
wide, and the bend radius is 2 um.
"""

from __future__ import annotations

import copy
import math
import pickle
from collections import Counter
from types import SimpleNamespace

import klayout.db as kdb
import pytest
import shapely
from gdsfactory.component import Component
from gdsfactory.gpdk import get_generic_pdk
from photonic_router import _rust
from photonic_router.gds.instance_shapes import (
    instance_layer_regions,
    placements_of,
    region_below,
)
from photonic_router.gds.obstacle_overlap import (
    MIN_OBSTACLE_OVERLAP_AREA_UM2,
    area_um2,
    is_an_overlap,
)
from photonic_router.records.route_types import RouteJob
from photonic_router.routing import handoff
from photonic_router.routing import shape_owners as shape_owners_module
from photonic_router.routing.blocked_ports import (
    BlockedPortError,
    blocked_ports,
    most_a_start_leaves_its_line_um,
)
from photonic_router.routing.handoff import states_and_openings
from photonic_router.routing.no_route import NoRouteError
from photonic_router.routing.products import JudgedAtAPort
from photonic_router.routing.route_jobs import FanoutAnchor
from photonic_router.routing.shape_owners import ShapeOwners, Slice
from photonic_router.static_obstacle_builder import GridSpec

from tests.fixtures.sessions import settings_for_test, state_for_test

pytestmark = pytest.mark.integration

get_generic_pdk().activate()

_WIDTH, _HEIGHT = 80, 40
_GRID = GridSpec(
    width=_WIDTH,
    height=_HEIGHT,
    grid_size_um=1.0,
    origin=(0.0, 0.0),
    die_bbox=(0.0, 0.0, float(_WIDTH), float(_HEIGHT)),
)
_ROW = 20
#: the cell the route of `a,o1` starts in, one cell in front of the port at x = 10.5
_SOURCE_CELL = (11, _ROW)
#: the lane of the source port: twelve cells ahead of the port, three to each side
_LANE = {(x, y) for x in range(11, 23) for y in range(_ROW - 3, _ROW + 4)}
_OWN_SHAPE = (5, _ROW - 2, 9, _ROW + 2)
_WAVEGUIDE = (1, 0)
_HEATER = (47, 0)
#: what a bend of 2 um, 0.25 um inside its centre line, leaves its line by after 1 um,
#: rounded up to the database unit
_MARGIN_AFTER_A_CELL_UM = 0.314

Rect = tuple[int, int, int, int]
#: a shape of a test: its cells as a rectangle (both ends included) or its corners in um
Shape = Rect | tuple[tuple[float, float], ...]


def _corners_um(shape: Shape) -> list[tuple[float, float]]:
    if isinstance(shape[0], tuple):
        return [(float(x), float(y)) for x, y in shape]  # type: ignore[misc]
    x_min, y_min, x_max, y_max = shape  # type: ignore[misc]
    return [
        (float(x_min), float(y_min)),
        (float(x_max + 1), float(y_min)),
        (float(x_max + 1), float(y_max + 1)),
        (float(x_min), float(y_max + 1)),
    ]


def _layout(shapes: dict[Shape, str | None], heater_shapes: dict[Shape, str | None]) -> Component:
    """A layout with one instance per owner that holds its shapes; None draws in the top cell."""
    top = Component()
    cells: dict[str, Component] = {}
    for layer, group in ((_WAVEGUIDE, shapes), (_HEATER, heater_shapes)):
        for shape, owner in group.items():
            if owner is None:
                top.add_polygon(_corners_um(shape), layer=layer)
                continue
            if owner not in cells:
                cells[owner] = Component()
                top.add_ref(cells[owner]).name = owner
            cells[owner].add_polygon(_corners_um(shape), layer=layer)
    return top


def _job(**fields: object) -> RouteJob:
    return RouteJob(
        **{
            "net_id": 1,
            "route_index": 1,
            "net_name": "n1",
            "inst1": "a",
            "port1": "o1",
            "inst2": "b",
            "port2": "o1",
            "source_port": SimpleNamespace(center=(10.5, _ROW + 0.5), orientation=0.0),
            "target_port": SimpleNamespace(center=(69.5, _ROW + 0.5), orientation=180.0),
            **fields,
        }
    )


def _state(
    shapes: dict[Shape, str | None],
    *,
    heater_shapes: dict[Shape, str | None] | None = None,
    bend_radius_cells: int = 2,
    **more: object,
):
    return state_for_test(
        **{
            "grid": _GRID,
            "rust_backend": _rust,
            "bend_radius_cells": bend_radius_cells,
            "primitive_cfg": _rust.PrimitiveLibraryConfig(
                grid_size_um=1.0, bend_radius_cells=bend_radius_cells
            ),
            "shape_owners": ShapeOwners(
                _layout(shapes, heater_shapes or {}), (_WAVEGUIDE, _HEATER)
            ),
            "access_cells_by_spec": {"a,o1": set(_LANE)},
            "access_candidate_cells_by_spec": {"a,o1": set(_LANE)},
            **more,
        }
    )


def _asked(state, job: RouteJob | None = None):
    """The blocked ports of `job` on `state` and what was asked at its two ends."""
    job = job or _job()
    openings = states_and_openings(settings_for_test(), state, job)
    return blocked_ports(
        settings_for_test(), state, job, (openings.source_state, openings.target_state)
    )


def _refused(state, job: RouteJob | None = None) -> BlockedPortError:
    blocked, _judged = _asked(state, job)
    assert blocked
    return BlockedPortError(blocked)


# -- what is asked ---------------------------------------------------------------------------


def test_the_start_is_one_straight_move_from_the_port_on_the_line_of_the_port():
    blocked, (source, target) = _asked(_state({_OWN_SHAPE: "a"}))

    assert blocked == []
    # the search leaves a port with a straight move, one cell of 1 um at the least
    assert shapely.union_all([shapely.Polygon(s.ring_um) for s in source.slices]).bounds[
        ::2
    ] == pytest.approx((10.5, 11.5))
    assert shapely.union_all([shapely.Polygon(s.ring_um) for s in target.slices]).bounds[
        ::2
    ] == pytest.approx((68.5, 69.5))
    assert 1.75 - math.sqrt(1.75**2 - 1.0) == pytest.approx(_MARGIN_AFTER_A_CELL_UM, abs=1e-3)
    assert source.slices[-1].margin_um == pytest.approx(_MARGIN_AFTER_A_CELL_UM)
    assert source.stub_um == ()


def test_the_margin_is_what_a_bend_of_the_bend_radius_or_a_turned_run_leaves_the_line_by():
    # the default grid of 2 um and bend radius of 6 um, a route 0.5 um wide, after one cell
    assert most_a_start_leaves_its_line_um(6.0, 0.25, 2.0) == pytest.approx(
        5.75 - math.sqrt(5.75**2 - 4.0)
    )
    assert most_a_start_leaves_its_line_um(6.0, 0.25, 2.0) == pytest.approx(0.359, abs=5e-4)
    # at a wide bend the 5 degrees a short run is turned by are more
    assert most_a_start_leaves_its_line_um(100.0, 0.25, 2.0) == pytest.approx(
        2.0 * math.tan(math.radians(5.0)) + 0.25 * (1.0 / math.cos(math.radians(5.0)) - 1.0)
    )
    # it grows along the line and is not bounded where a bend may have turned the route away
    assert most_a_start_leaves_its_line_um(6.0, 0.25, 1.0) < 0.1
    assert most_a_start_leaves_its_line_um(6.0, 0.25, 5.75) is None
    assert most_a_start_leaves_its_line_um(0.2, 0.25, 0.0) is None


def _bend_from(x: float, y: float, side: float, radius: float = 2.0) -> shapely.Polygon:
    """A route 0.5 um wide that turns away from (x, y), heading +x, to `side` at once."""
    centre = shapely.Point(x, y + side * radius)
    ring = centre.buffer(radius + 0.25, 256).difference(centre.buffer(radius - 0.25, 256))
    return ring.intersection(shapely.box(x, y - 3 * radius, x + 3 * radius, y + 3 * radius))


def test_the_slices_of_a_start_hold_a_route_that_turns_away_at_the_port_to_either_side():
    _blocked, (source, _target) = _asked(_state({_OWN_SHAPE: "a"}))

    slices = source.slices
    rings = [shapely.Polygon(piece.ring_um) for piece in slices]
    # four to a cell over one straight move, each as wide as a route and its margin
    assert [ring.bounds[0] for ring in rings] == pytest.approx([10.5, 10.75, 11.0, 11.25])
    assert rings[-1].bounds[1] == pytest.approx(20.25 - _MARGIN_AFTER_A_CELL_UM)
    for side in (1.0, -1.0):
        route = _bend_from(10.5, 20.5, side)
        for ring, piece in zip(rings, slices, strict=True):
            # all of a slice but its spare area is route, wherever the route lies in it
            assert ring.intersection(route).area >= ring.area - piece.spare_um2() - 1e-3
    straight = shapely.box(10.5, 20.25, 12.0, 20.75)
    assert [
        ring.intersection(straight).area == pytest.approx(ring.area - piece.spare_um2())
        for ring, piece in zip(rings, slices, strict=True)
    ] == [True] * 4


def test_the_slices_end_below_the_bend_radius_and_what_is_asked_there_still_refuses():
    # a bend of 1 um: its inner edge has a radius of 0.75 um, and the margin of a slice is
    # the one at its far end, so of the four slices of a cell two are asked about
    across = ((10.7, 19.0), (10.9, 19.0), (10.9, 22.0), (10.7, 22.0))

    _blocked, (source, _target) = _asked(_state({_OWN_SHAPE: "a"}, bend_radius_cells=1))
    refused = _refused(_state({_OWN_SHAPE: "a", across: "wall"}, bend_radius_cells=1))

    assert [shapely.Polygon(piece.ring_um).bounds[2] for piece in source.slices] == pytest.approx(
        [10.75, 11.0]
    )
    # 0.05 um of the wall in the first slice and 0.15 um in the second, 0.5 um wide each
    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.1)


def test_with_a_bend_radius_of_at_most_half_a_route_nothing_is_asked_and_that_is_handed_on():
    across = (11, _ROW - 5, 11, _ROW + 5)
    state = _state({_OWN_SHAPE: "a", across: "wall"}, bend_radius_cells=1)
    settings = settings_for_test(route_width_um=2.0)
    openings = states_and_openings(settings, state, _job())

    blocked, judged = blocked_ports(
        settings, state, _job(), (openings.source_state, openings.target_state)
    )

    assert blocked == []
    assert judged == (JudgedAtAPort(), JudgedAtAPort())


def test_at_a_port_that_does_not_face_along_its_state_nothing_is_asked():
    # 20 degrees off the heading of the state: how a route is realised there is not derived
    turned = _job(source_port=SimpleNamespace(center=(10.5, _ROW + 0.5), orientation=20.0))
    across = (11, _ROW - 5, 11, _ROW + 5)
    state = _state({_OWN_SHAPE: "a", across: "wall"})

    blocked, (source, target) = _asked(state, turned)

    assert blocked == []
    assert source == JudgedAtAPort() and len(target.slices) == 4
    assert _refused(state).ports[0].port_spec == "a,o1"


def test_the_start_of_a_shifted_state_lies_on_the_line_of_the_port_not_in_its_row():
    # off the row of the state, on the line of the port 0.6 um ahead of it
    thin = ((11.1, 20.3), (11.4, 20.3), (11.4, 20.7), (11.1, 20.7))
    # 1.25 um below the row of the state, 2.25 um below the route on the line of the port
    below = ((10.0, 17.0), (14.0, 17.0), (14.0, 18.0), (10.0, 18.0))
    shifted = {"state_lane_offsets": {("a,o1", False): (0, -1)}}

    _blocked, (source, _target) = _asked(_state({_OWN_SHAPE: "a", below: "wall"}, **shifted))
    refused = _refused(_state({_OWN_SHAPE: "a", thin: "wall"}, **shifted))

    rings = [shapely.Polygon(piece.ring_um) for piece in source.slices]
    assert shapely.union_all(rings).centroid.y == pytest.approx(20.5)
    assert rings[0].bounds[0] == pytest.approx(10.5)
    # narrower than a route: what of it lies in the core of the slices is under every route
    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.024, abs=1e-3)


# -- a port is refused for an overlap and for nothing else -----------------------------------


def test_a_route_that_would_start_on_a_foreign_shape_ends_the_net_before_the_search():
    wall = (11, _ROW - 5, 11, _ROW + 5)

    refused = _refused(_state({_OWN_SHAPE: "a", wall: "wall"}))

    # the start runs from the port at x = 10.5 for one straight move, to x = 11.5; the wall
    # lies across it from x = 11, so a route lies on it whichever side it turns to
    assert str(refused) == (
        "No route for n1: port a,o1 at (10.5, 20.5) um blocked by instance wall. "
        "The piece its route starts with lies on a shape of it on layer (1, 0) by 0.250 um2. "
        "Nothing was searched."
    )
    assert isinstance(refused, NoRouteError)
    (port,) = refused.ports
    assert (port.net_name, port.port_spec, port.found.owner) == ("n1", "a,o1", "wall")
    assert port.found.overlap_um2 == pytest.approx(0.25)


def test_a_thin_foreign_shape_between_the_port_and_the_centre_of_its_cell_blocks_the_port():
    # 0.5 um wide, 0.2 um in front of the port: in the cell the port stands in
    thin = ((10.7, 10.0), (11.2, 10.0), (11.2, 30.0), (10.7, 30.0))

    refused = _refused(_state({_OWN_SHAPE: "a", thin: "wall"}))

    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.25)


def test_a_distance_never_refuses_a_port():
    # across the line from x = 13, 1.5 um beyond one straight move from the port
    wall = (13, _ROW - 5, 13, _ROW + 5)
    # along the line 0.05 um beside a straight route, from the port on
    beside = ((10.5, 20.8), (14.0, 20.8), (14.0, 21.2), (10.5, 21.2))

    for shapes in ({_OWN_SHAPE: "a", wall: "wall"}, {_OWN_SHAPE: "a", beside: "wall"}):
        blocked, _judged = _asked(_state(shapes))

        # the placement puts the port there: the verifier reports the distance on the route
        assert blocked == []


def test_a_shape_a_route_can_turn_away_from_at_the_port_does_not_refuse_the_port():
    # 0.05 um into the side of a straight route over its second half: 0.025 um2 of it. A
    # route that turns away at the port lies clear of it
    in_the_side = ((11.0, 20.7), (11.5, 20.7), (11.5, 21.2), (11.0, 21.2))
    # across the line: a route lies on it whichever side it turns to
    across = ((11.0, 19.0), (11.5, 19.0), (11.5, 22.0), (11.0, 22.0))

    blocked, _judged = _asked(_state({_OWN_SHAPE: "a", in_the_side: "wall"}))
    refused = _refused(_state({_OWN_SHAPE: "a", across: "wall"}))

    assert blocked == []
    assert shapely.box(10.5, 20.25, 11.5, 20.75).intersection(
        shapely.Polygon(in_the_side)
    ).area == pytest.approx(0.025)
    assert not _bend_from(10.5, 20.5, -1.0).intersects(shapely.Polygon(in_the_side))
    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.25)


def test_an_area_at_the_threshold_of_the_verifier_is_no_overlap_and_one_above_it_is():
    # across the start, 0.02 um along the line: a route 0.5 um wide has 0.0100 um2 on it
    # wherever it lies, the area the verifier still lets pass
    at_the_threshold = ((11.0, 19.0), (11.02, 19.0), (11.02, 22.0), (11.0, 22.0))
    above_it = ((11.0, 19.0), (11.021, 19.0), (11.021, 22.0), (11.0, 22.0))

    blocked, _judged = _asked(_state({_OWN_SHAPE: "a", at_the_threshold: "wall"}))
    refused = _refused(_state({_OWN_SHAPE: "a", above_it: "wall"}))

    assert blocked == []
    assert refused.ports[0].found.overlap_um2 == area_um2(21 * 500, 0.001)
    # the one conversion and the one comparison, the verifier's
    assert area_um2(20 * 500, 0.001) == MIN_OBSTACLE_OVERLAP_AREA_UM2
    assert not is_an_overlap(area_um2(20 * 500, 0.001), MIN_OBSTACLE_OVERLAP_AREA_UM2)
    assert is_an_overlap(area_um2(20 * 500 + 1, 0.001), MIN_OBSTACLE_OVERLAP_AREA_UM2)


def test_the_target_port_is_named_and_a_shape_the_top_cell_draws_is_foreign_to_every_net():
    drawn = (68, _ROW, 71, _ROW)

    refused = _refused(_state({_OWN_SHAPE: "a", drawn: None}))

    # the shape reaches 0.25 um beyond the route to either side: in the last slice, whose
    # margin is 0.314 um, 0.064 um of a route's width may lie beside it on each side
    assert str(refused) == (
        "No route for n1: port b,o1 at (69.5, 20.5) um blocked by a shape the top cell draws. "
        "The piece its route ends with lies on a shape of it on layer (1, 0) by 0.468 um2. "
        "Nothing was searched."
    )


def test_the_shapes_of_all_foreign_owners_count_together_and_the_one_with_most_is_named():
    # each 0.012 um along the line: 0.006 um2 of a route, below the threshold by itself
    first = ((11.0, 19.0), (11.012, 19.0), (11.012, 22.0), (11.0, 22.0))
    second = ((11.2, 19.0), (11.213, 19.0), (11.213, 22.0), (11.2, 22.0))

    alone, _judged = _asked(_state({_OWN_SHAPE: "a", first: "wall"}))
    refused = _refused(_state({_OWN_SHAPE: "a", first: "wall", second: "fence"}))
    # an area two owners share counts once, as in the verifier's boolean of regions
    doubled = Component()
    for name in ("wall", "fence"):
        cell = Component()
        cell.add_polygon(_corners_um(first), layer=_WAVEGUIDE)
        doubled.add_ref(cell).name = name
    same_place, _judged = _asked(_state({}, shape_owners=ShapeOwners(doubled, (_WAVEGUIDE,))))

    assert alone == [] and same_place == []
    assert refused.ports[0].found.owner == "fence"
    assert refused.ports[0].found.overlap_um2 == area_um2(25 * 500, 0.001)


def test_a_foreign_heater_on_the_way_blocks_the_port_and_one_beside_it_does_not():
    beside = (10, _ROW + 2, 30, _ROW + 2)
    across = (11, _ROW - 5, 11, _ROW + 5)

    blocked, _judged = _asked(_state({_OWN_SHAPE: "a"}, heater_shapes={beside: "wall"}))
    refused = _refused(_state({_OWN_SHAPE: "a"}, heater_shapes={across: "wall"}))

    assert blocked == []
    assert "lies on a shape of it on layer (47, 0) by 0.250 um2" in str(refused)


def test_a_layer_that_is_no_obstacle_layer_blocks_no_port():
    across = (11, _ROW - 5, 11, _ROW + 5)
    layout = _layout({_OWN_SHAPE: "a"}, {across: "wall"})

    blocked, _judged = _asked(_state({}, shape_owners=ShapeOwners(layout, (_WAVEGUIDE,))))

    assert blocked == []


def test_the_shapes_of_the_two_instances_of_a_net_block_none_of_its_ports():
    across = (11, _ROW - 5, 11, _ROW + 5)
    state = _state({_OWN_SHAPE: "a", across: "b"})

    blocked, _judged = _asked(state)

    assert blocked == []
    assert _refused(state, _job(inst2="c")).ports[0].found.owner == "b"


def test_a_net_whose_straight_route_gets_a_bump_is_asked_about_its_start_all_the_same():
    # the target port 0.4 um beside the line of the source port, in the same row; the
    # shape on the line of the source port 0.6 um ahead of it, where no bump has left the line
    bumped = _job(target_port=SimpleNamespace(center=(69.5, _ROW + 0.9), orientation=180.0))
    thin = ((11.1, 20.3), (11.4, 20.3), (11.4, 20.7), (11.1, 20.7))

    _blocked, (source, target) = _asked(_state({_OWN_SHAPE: "a"}), bumped)
    refused = _refused(_state({_OWN_SHAPE: "a", thin: "wall"}), bumped)

    assert len(source.slices) == len(target.slices) == 4
    assert refused.ports[0].found.overlap_um2 == pytest.approx(0.024, abs=1e-3)


def test_a_port_along_a_diagonal_is_asked_about_with_its_outline_rounded_to_the_database_unit():
    diagonal = _job(source_port=SimpleNamespace(center=(10.5, _ROW + 0.5), orientation=45.0))
    # across the diagonal, 0.5 um ahead of the port along it
    across = ((10.0, 21.7), (11.7, 20.0), (12.0, 20.3), (10.3, 22.0))
    state = _state({_OWN_SHAPE: "a", across: "wall"})

    refused = _refused(state, diagonal)

    way = refused.ports[0]
    assert way.port_spec == "a,o1"
    # 0.424 um of the wall along the line, 0.5 um wide: less by the rounding of the outlines
    assert 0.18 < way.found.overlap_um2 < 0.2122


def test_both_ends_of_a_net_and_every_net_are_named_in_one_error():
    wall = (11, _ROW - 5, 11, _ROW + 5)
    drawn = (68, _ROW, 71, _ROW)
    state = _state(
        {_OWN_SHAPE: "a", wall: "wall", drawn: None},
        router=SimpleNamespace(build_dynamic_clearance_exempt_cells_for_routes=None),
    )
    first = _job()
    second = _job(net_id=2, net_name="n2")
    # a third net between two instances of its own stands free
    third = _job(net_id=3, net_name="n3", inst1="wall", inst2="wall")

    with pytest.raises(BlockedPortError) as refused:
        jobs = [first, second, third]
        handoff._precompute_openings(settings_for_test(), state, jobs, jobs)

    assert [(port.net_name, port.port_spec) for port in refused.value.ports] == [
        ("n1", "a,o1"),
        ("n1", "b,o1"),
        ("n2", "a,o1"),
        ("n2", "b,o1"),
        # for `n3` the wall is its own; the shape of the top cell is foreign to every net
        ("n3", "wall,o1"),
    ]
    message = str(refused.value)
    assert message.count("No route for ") == 5
    assert message.endswith("None of 3 nets was searched.")
    assert "\n" not in message


def test_the_cells_a_net_opens_do_not_depend_on_the_foreign_shapes():
    # beside the lane, on the lane and behind the port: no cell is closed for any of them
    shapes = {
        _OWN_SHAPE: "a",
        (14, _ROW + 2, 18, _ROW + 6): "wall",
        (4, _ROW + 4, 6, _ROW + 4): "wall",
        (13, _ROW - 5, 13, _ROW - 1): None,
    }

    with_shapes = states_and_openings(settings_for_test(), _state(shapes), _job())
    without = states_and_openings(settings_for_test(), _state({}), _job())

    assert with_shapes.opened_cells == without.opened_cells
    assert with_shapes.opened_candidate_cells == without.opened_candidate_cells
    assert with_shapes.opened_cells_set >= _LANE


# -- fan-out stubs -----------------------------------------------------------------------


def _anchored_state(shapes: dict[Shape, str | None]):
    """`a,o1` with a fan-out stub of five cells to an anchor at x = 16."""
    stub = tuple((x, _ROW) for x in range(11, 17))
    anchor = FanoutAnchor(
        port_spec="a,o1",
        state_x=16,
        state_y=_ROW,
        physical_angle=0,
        center_um=(16.5, _ROW + 0.5),
        stub_center_cells=stub,
        stub_centerline_um=((10.5, _ROW + 0.5), (16.5, _ROW + 0.5)),
    )
    around_the_stub = {(x, y) for x, _y in stub for y in range(_ROW - 2, _ROW + 3)}
    return _state(
        shapes,
        anchor_by_port_spec={"a,o1": anchor},
        stub_static_cells_by_spec={"a,o1": around_the_stub},
        stub_static_cells=set(around_the_stub),
        stub_center_cells=set(stub),
    )


def test_a_fan_out_stub_through_a_foreign_shape_blocks_its_port():
    # the wall crosses the stub between the port and the anchor; the anchor itself is free
    wall = (13, _ROW - 5, 13, _ROW + 5)

    refused = _refused(_anchored_state({_OWN_SHAPE: "a", wall: "wall"}))

    assert str(refused) == (
        "No route for n1: port a,o1 at (10.5, 20.5) um blocked by instance wall. "
        "Its fan-out stub lies on a shape of it on layer (1, 0) by 0.500 um2. "
        "Nothing was searched."
    )


def test_an_anchor_in_a_foreign_shape_blocks_its_port():
    wall = (16, _ROW - 5, 16, _ROW + 5)

    refused = _refused(_anchored_state({_OWN_SHAPE: "a", wall: "wall"}))

    # the stub ends at the centre of the anchor's cell, 0.5 um into the wall
    assert "Its fan-out stub lies on a shape of it on layer (1, 0) by 0.250 um2" in str(refused)


def test_a_fan_out_stub_beside_a_foreign_shape_does_not_block_its_port():
    # 1.25 um beside the stub
    beside = (11, _ROW + 2, 12, _ROW + 2)

    blocked, (source, _target) = _asked(_anchored_state({_OWN_SHAPE: "a", beside: "wall"}))

    assert blocked == []
    assert source.stub_um == ((10.5, 20.5), (16.5, 20.5))
    # the route begins where the stub ends
    assert shapely.Polygon(source.slices[0].ring_um).bounds[0] == pytest.approx(16.5)


# -- whose shape ---------------------------------------------------------------------------


def _piece(x_min: float, y_min: float, x_max: float, y_max: float) -> Slice:
    return Slice(((x_min, y_max), (x_max, y_max), (x_max, y_min), (x_min, y_min)))


def test_a_shape_deep_in_an_instance_and_every_element_of_an_array_belong_to_the_instance():
    leaf = Component()
    leaf.add_polygon([(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (0.0, 1.0)], layer=(1, 0))
    middle = Component()
    middle.add_ref(leaf).dmove((2.0, 0.0))
    middle.add_ref(leaf).dmove((2.0, 6.0))
    top = Component()
    nested = top.add_ref(middle)
    nested.name = "nested"
    nested.dmove((100.0, 0.0))
    row = top.add_ref(leaf, columns=3, rows=1, column_pitch=10.0)
    row.name = "row"
    owners = ShapeOwners(top, ((1, 0),))

    def owner_at(x: float, y: float) -> str | None:
        found = owners.lies_on([_piece(x, y, x + 0.5, y + 0.5)], set())
        return None if found is None else found.owner

    assert [owner_at(103.0, 0.2), owner_at(103.0, 6.2)] == ["nested", "nested"]
    assert [owner_at(1.0, 0.2), owner_at(11.0, 0.2), owner_at(21.0, 0.2)] == ["row"] * 3
    assert owner_at(6.0, 0.2) is None and owner_at(103.0, 3.0) is None
    assert owners.lies_on([_piece(103.0, 0.2, 103.5, 0.7)], {"nested"}) is None


def _points(polygon: kdb.Polygon) -> tuple[tuple[int, int], ...]:
    return tuple((point.x, point.y) for point in polygon.each_point_hull())


def _nested(shape: list[tuple[float, float]], inner_deg: float, outer_deg: float) -> Component:
    """A top cell with the instance `f` at `outer_deg`, whose cell holds `shape` at `inner_deg`."""
    inner = Component()
    inner.add_polygon(shape, layer=(1, 0))
    middle = Component()
    turned = middle.add_ref(inner)
    turned.rotate(inner_deg)
    turned.move((1.2345, 2.3455))
    top = Component()
    placed = top.add_ref(middle, name="f")
    placed.rotate(outer_deg)
    placed.move((100, 50))
    return top


_FIVE_CORNERS = [(0, 0), (10.001, 0), (10.001, 0.5), (3.333, 0.777), (0, 0.5)]
_RECTANGLE = [(0, 0), (7.777, 0), (7.777, 0.5), (0, 0.5)]


@pytest.mark.parametrize(
    ("shape", "inner_deg", "outer_deg"),
    [(_FIVE_CORNERS, 30, 17.3), (_RECTANGLE, 30, 315), (_RECTANGLE, 30, 0), (_RECTANGLE, 45, 90)],
)
def test_a_shape_below_a_child_placed_at_an_angle_is_where_the_layout_has_it(
    shape, inner_deg, outer_deg
):
    top = _nested(shape, inner_deg, outer_deg)
    (placed,) = top.insts
    cell = top.kcl.layout.cell(placed.instance.cell_index)
    (placement,) = placements_of(placed.instance)

    of_the_layout = Counter(
        _points(polygon)
        for polygon in top.get_polygons(merge=False, by="tuple", layers=[(1, 0)])[(1, 0)]
    )
    layer_index = top.kcl.layout.find_layer(1, 0)
    below = region_below(cell, placement, layer_index)
    at_its_box = region_below(cell, placement, layer_index, touching=below.bbox())
    elsewhere = region_below(cell, placement, layer_index, touching=kdb.Box(0, 0, 1000, 1000))

    assert Counter(_points(polygon) for polygon in below.each()) == of_the_layout
    assert Counter(_points(polygon) for polygon in at_its_box.each()) == of_the_layout
    assert elsewhere.is_empty()
    # the verifier reads the owner of a shape from the same shapes
    (of_the_instance,) = instance_layer_regions(top, (1, 0)).values()
    assert Counter(_points(polygon) for polygon in of_the_instance.each()) == of_the_layout


@pytest.mark.parametrize(
    ("length_um", "inner_deg", "outer_deg", "differs"),
    [
        # both placements at an angle that is no multiple of 90 degrees
        (7.777, 30, 315, True),
        # one of the two at a multiple of 90 degrees: the same shape
        (7.776, 30, 0, False),
        (7.776, 30, 90, False),
        (7.776, 45, 0, False),
        (7.777, 0, 315, False),
        # but for a corner on half a database unit in the cell of the instance (7.777 um at
        # 30 degrees: 3888.5 units up), which the two ways round to different sides
        (7.777, 30, 0, True),
    ],
)
def test_two_steps_of_rounding_move_a_shape_where_both_angles_are_no_multiple_of_90(
    length_um, inner_deg, outer_deg, differs
):
    # the verifier used to turn a shape into the cell of its instance, round it, and then
    # into the top cell, and round it again: that is not the shape `get_polygons` gives
    # (the test above), by 1 database unit at a corner
    shape = [(0, 0), (length_um, 0), (length_um, 0.5), (0, 0.5)]
    top = _nested(shape, inner_deg, outer_deg)
    (placed,) = top.insts
    cell = top.kcl.layout.cell(placed.instance.cell_index)
    layer_index = top.kcl.layout.find_layer(1, 0)

    in_two_steps = kdb.Region(cell.begin_shapes_rec(layer_index)).transformed(
        placed.instance.cplx_trans
    )
    in_one_step = region_below(cell, placed.instance.cplx_trans, layer_index)

    assert ((in_two_steps ^ in_one_step).area() > 0) is differs


def test_the_shapes_of_a_layout_are_read_from_a_component_of_the_database_only():
    with pytest.raises(TypeError, match="not from a SimpleNamespace"):
        ShapeOwners(SimpleNamespace(), ((1, 0),))


def test_only_the_elements_of_an_array_at_a_place_are_read(monkeypatch):
    leaf = Component()
    leaf.add_polygon([(0.0, 0.0), (4.0, 0.0), (4.0, 1.0), (0.0, 1.0)], layer=(1, 0))
    top = Component()
    top.add_ref(leaf, columns=40, rows=30, column_pitch=10.0, row_pitch=10.0).name = "field"
    owners = ShapeOwners(top, ((1, 0),))
    read: list[kdb.ICplxTrans] = []
    below = shape_owners_module.region_below

    def counted(cell, placement, layer_index, *, touching=None):
        read.append(placement)
        return below(cell, placement, layer_index, touching=touching)

    monkeypatch.setattr(shape_owners_module, "region_below", counted)

    found = owners.lies_on([_piece(201.0, 100.2, 201.5, 100.7)], set())

    assert found is not None and found.owner == "field"
    assert [(placement.disp.x, placement.disp.y) for placement in read] == [(200000, 100000)]


# -- the net ends within the start ---------------------------------------------------------


def _short_job(target_x: float, target_y: float = _ROW + 0.5) -> RouteJob:
    return _job(target_port=SimpleNamespace(center=(target_x, target_y), orientation=180.0))


@pytest.mark.parametrize(("target_x", "asked_to"), [(11.0, 11.0), (11.3, 11.25), (11.5, 11.5)])
def test_the_start_is_asked_about_no_further_than_the_other_end_of_its_net(target_x, asked_to):
    # a foreign shape 0.1 um behind the target port, across the line of the source port:
    # no route of the net reaches it
    behind = (
        (target_x + 0.1, 15.0),
        (target_x + 0.6, 15.0),
        (target_x + 0.6, 26.0),
        (target_x + 0.1, 26.0),
    )
    state = _state({_OWN_SHAPE: "a", behind: "wall"})
    job = _short_job(target_x)
    states = (_rust.State(11, _ROW, 0), _rust.State(12, _ROW, 4))

    blocked, (source, _target) = blocked_ports(settings_for_test(), state, job, states)

    asked = [x for piece in source.slices for x, _y in piece.ring_um]
    if target_x < 11.5:
        assert blocked == []
        assert max(asked) == pytest.approx(asked_to)
    else:
        # the other end lies at the end of the start, not within it: asked about in full
        assert max(asked) == pytest.approx(11.5)


def test_an_other_end_beside_the_start_does_not_shorten_it():
    wall = (11, _ROW - 5, 11, _ROW + 5)
    state = _state({_OWN_SHAPE: "a", wall: "wall"})
    # 0.6 um ahead of the source port and 3 um beside its line: a route passes the whole
    # start before it comes there
    job = _short_job(11.1, _ROW + 3.5)
    states = (_rust.State(11, _ROW, 0), _rust.State(12, _ROW + 3, 4))

    blocked, (source, _target) = blocked_ports(settings_for_test(), state, job, states)

    assert len(source.slices) == 4
    assert [port.port_spec for port in blocked][:1] == ["a,o1"]


# -- the error ---------------------------------------------------------------------------


def test_the_error_of_a_blocked_port_is_pickled_and_copied_with_its_ports():
    refused = _refused(_state({_OWN_SHAPE: "a", (11, _ROW - 5, 11, _ROW + 5): "wall"}))

    for again in (pickle.loads(pickle.dumps(refused)), copy.copy(refused), copy.deepcopy(refused)):
        assert type(again) is BlockedPortError
        assert str(again) == str(refused)
        assert again.ports == refused.ports


def test_a_net_is_not_snapped_onto_the_cell_in_which_another_net_ends():
    """Issue 243: a coupler on the row of the lower of two ports a row apart, feeding the upper."""
    state = _state({})
    upper = _job(
        inst2="mmi",
        port2="o2",
        target_port=SimpleNamespace(center=(69.5, _ROW + 1.5), orientation=180.0),
    )
    lower = _job(
        net_id=2,
        net_name="n2",
        inst1="c",
        source_port=SimpleNamespace(center=(10.5, _ROW - 9.5), orientation=0.0),
        inst2="mmi",
        port2="o1",
    )

    alone = states_and_openings(settings_for_test(), state, upper)
    beside = states_and_openings(
        settings_for_test(), state, upper, handoff.end_cells_of(state, [upper, lower])
    )
    end_of_lower = states_and_openings(settings_for_test(), state, lower)[1]

    # alone the target is moved onto the row of the source: the cell in which `lower` ends
    assert (int(alone[1].x), int(alone[1].y)) == (int(end_of_lower.x), int(end_of_lower.y))
    # beside the other net the source is moved onto the row of the target
    assert (int(beside[0].y), int(beside[1].y)) == (_ROW + 1, _ROW + 1)


def test_the_hand_off_gives_every_net_the_ends_of_the_others():
    """The run, not only a call with the ends given, keeps a snap off another net's end."""
    state = _state(
        {},
        router=SimpleNamespace(build_dynamic_clearance_exempt_cells_for_routes=lambda *_: []),
    )
    upper = _job(
        inst2="mmi",
        port2="o2",
        target_port=SimpleNamespace(center=(69.5, _ROW + 1.5), orientation=180.0),
    )
    lower = _job(
        net_id=2,
        net_name="n2",
        inst1="c",
        source_port=SimpleNamespace(center=(10.5, _ROW - 9.5), orientation=0.0),
        inst2="mmi",
        port2="o1",
    )
    jobs = [upper, lower]

    openings, _exempt, _judged = handoff._precompute_openings(
        settings_for_test(), state, jobs, jobs
    )
    # a debug run that routes the first net alone still knows where the second one ends
    alone, _exempt, _judged = handoff._precompute_openings(
        settings_for_test(), state, [upper], jobs
    )

    ends = {net_id: (int(states[1].x), int(states[1].y)) for net_id, states in openings.items()}
    assert ends[1] != ends[2]
    assert ends[1][1] == _ROW + 1
    assert (int(alone[1][1].x), int(alone[1][1].y)) == ends[1]

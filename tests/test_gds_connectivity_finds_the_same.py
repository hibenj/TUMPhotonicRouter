"""The check of the circuit made cheaper finds what it found before (issue 202).

Rule (c) of `verify.gds_connectivity` (a route on an instance that is not
its own) was changed for speed in two places: the routes are cut to the
boxes of the instances once, before each layer is cut from them, and the
instances and route polygons near a piece are found from their boxes held
as arrays. Neither may change a finding. `_routes_on_instances_plainly`
below is the rule as it was, word for word, and the yardstick: on files
with many instances and routes laid over them at random, both give the
same findings in the same order, text and place included.

The whole report was also compared by hand, before and after, on ten
routed files and on 24 copies of four of them with one defect planted in
each (101 findings); the pull request names them.
"""

from __future__ import annotations

import random
from collections.abc import Mapping
from pathlib import Path

import klayout.db as kdb
import pytest
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.verify.gds_connectivity import (
    LEFT_OVER_SHRINK_DBU,
    FileFinding,
    _Boxes,
    _routes_on_instances,
    _um,
)
from photonic_router.verify.gds_lengths import GdsFileView, NetEnds, NetPath

LAYERS = [(1, 0), (2, 0), (47, 0)]


def _routes_on_instances_plainly(
    view: GdsFileView,
    nets: Mapping[str, NetEnds],
    through: Mapping[str, tuple[str, ...]],
    net_of_polygon: Mapping[int, str],
) -> list[FileFinding]:
    """Rule (c) as it stood before issue 202: every layer cut from all routes, and a loop
    over every instance and every route polygon for each piece."""
    routes = kdb.Region()
    for polygon in view.polygons:
        routes.insert(polygon)
    hits: dict[tuple[str, str], tuple[kdb.Point, list[str], list[int]]] = {}
    for layer in view.layers():
        if layer == tuple(CENTERLINE_LAYER):
            continue
        for piece in (routes & view.shapes_below_top(layer)).sized(-LEFT_OVER_SHRINK_DBU).each():
            box, near = piece.bbox(), kdb.Region(piece.sized(LEFT_OVER_SHRINK_DBU + 1))
            touched = {
                name
                for name, instance in view.instances.items()
                if instance.box.touches(box)
                and not (view.instance_shapes(name, layer) & near).is_empty()
            }
            for index, polygon in enumerate(view.polygons):
                if not polygon.bbox().touches(box) or (kdb.Region(polygon) & near).is_empty():
                    continue
                net = net_of_polygon.get(index, "")
                own = {end[0] for end in nets.get(net, ())} | set(through.get(net, ()))
                for foreign in sorted(touched - own) if touched else [""]:
                    _, layers, areas = hits.setdefault((net, foreign), (box.center(), [], []))
                    layers.append(f"{layer[0]}/{layer[1]}")
                    areas.append(piece.area())
    return [
        FileFinding(
            "route_on_instance",
            f"{net or 'a route shape of no net'} lies on "
            f"{instance or 'an instance without a name'} on layer(s) "
            f"{', '.join(dict.fromkeys(layers))}, first at {_um(view, at.x, at.y)} um "
            f"({sum(areas) * view.dbu * view.dbu:.4f} um2 after the shrink)",
            (net,) if net else (),
            (instance,) if instance else (),
            _um(view, at.x, at.y),
        )
        for (net, instance), (at, layers, areas) in hits.items()
    ]


def _file_with_routes_over_instances(path: Path, seed: int) -> tuple[Path, list[str]]:
    """Forty instances with shapes on three layers and sixty strips on the route layer,
    laid at random over a field of 200 um: many strips run over instances, some end on one,
    some touch one at a side. Two instances have one name, one has none, one cell is empty."""
    rng = random.Random(seed)
    layout = kdb.Layout()
    layout.dbu = 0.001
    top = layout.create_cell("top")
    names = []
    for number in range(40):
        cell = layout.create_cell(f"cell_{number}")
        for _ in range(0 if number == 7 else rng.randint(1, 3)):
            x, y = rng.randrange(-4, 5) * 1_000, rng.randrange(-4, 5) * 1_000
            box = kdb.Box(x, y, x + rng.randint(1, 12) * 1_000, y + rng.randint(1, 12) * 1_000)
            cell.shapes(layout.layer(*rng.choice(LAYERS))).insert(box)
        at = kdb.Trans(
            rng.randrange(4), False, rng.randrange(0, 40) * 5_000, rng.randrange(0, 40) * 5_000
        )
        instance = top.insert(kdb.CellInstArray(cell.cell_index(), at))
        name = "twice" if number in (3, 4) else f"i{number}"
        if number != 5:
            instance.set_property(0, name)
            names.append(name)
    for _ in range(60):
        x, y = rng.randrange(0, 40) * 5_000, rng.randrange(0, 40) * 5_000
        length = rng.randint(2, 30) * 5_000
        end = (x + length, y) if rng.random() < 0.5 else (x, y + length)
        strip = kdb.Path([kdb.Point(x, y), kdb.Point(*end)], 500).polygon()
        top.shapes(layout.layer(1, 0)).insert(strip)
    layout.write(str(path))
    return path, names


@pytest.mark.parametrize("seed", range(12))
def test_rule_c_finds_what_the_plain_loops_find(tmp_path: Path, seed: int) -> None:
    file, names = _file_with_routes_over_instances(tmp_path / "routes.gds", seed)
    view = GdsFileView.read(file)
    rng = random.Random(seed)
    # some polygons belong to a net, some to none; a net owns two instances and runs
    # through a third, so that "its own" and "foreign" both occur
    nets = {
        f"n{number}": ((rng.choice(names), "o1"), (rng.choice(names), "o1")) for number in range(6)
    }
    through = {name: (rng.choice(names),) for name in list(nets)[:3]}
    net_of_polygon = {
        index: f"n{index % 6}" for index in range(len(view.polygons)) if index % 4 != 3
    }

    plain = _routes_on_instances_plainly(view, nets, through, net_of_polygon)
    found = _routes_on_instances(view, nets, through, net_of_polygon)

    assert found == plain
    assert len(plain) >= 5, "the file is to hold routes on instances"


def test_the_files_hold_a_route_on_a_nameless_and_on_a_twice_named_instance(
    tmp_path: Path,
) -> None:
    """What the twelve files are to exercise is in them, over all seeds."""
    seen_nameless = seen_twice = seen_no_net = False
    for seed in range(12):
        file, _ = _file_with_routes_over_instances(tmp_path / f"{seed}.gds", seed)
        view = GdsFileView.read(file)
        for finding in _routes_on_instances(view, {}, {}, {}):
            seen_no_net |= not finding.nets
            seen_twice |= finding.instances == ("twice",)
            # an instance without a name is called by its cell and its place
            seen_nameless |= finding.instances[:1] != () and finding.instances[0].startswith(
                "cell_5_"
            )
    assert seen_no_net and seen_twice and seen_nameless


def test_the_boxes_that_touch_are_those_klayout_says_touch() -> None:
    rng = random.Random(202)
    boxes = [kdb.Box()]  # an empty box touches none
    for _ in range(300):
        x, y = rng.randrange(-50, 50), rng.randrange(-50, 50)
        boxes.append(kdb.Box(x, y, x + rng.randrange(0, 20), y + rng.randrange(0, 20)))
    held = _Boxes(boxes)
    asked = [kdb.Box(), kdb.Box(0, 0, 0, 0), kdb.Box(-50, -50, 70, 70)]
    for _ in range(200):
        x, y = rng.randrange(-60, 60), rng.randrange(-60, 60)
        asked.append(kdb.Box(x, y, x + rng.randrange(0, 15), y + rng.randrange(0, 15)))

    touching = 0
    for box in asked:
        plain = [number for number, other in enumerate(boxes) if other.touches(box)]
        assert held.touching(box) == plain
        touching += len(plain)
    # a side and a corner in common count, as for KLayout
    assert _Boxes([kdb.Box(0, 0, 10, 10)]).touching(kdb.Box(10, 10, 20, 20)) == [0]
    assert _Boxes([kdb.Box(0, 0, 10, 10)]).touching(kdb.Box(11, 0, 20, 10)) == []
    assert _Boxes([]).touching(kdb.Box(0, 0, 1, 1)) == []
    assert touching > 1_000


def test_a_path_is_widened_once_and_as_before(tmp_path: Path) -> None:
    file, _ = _file_with_routes_over_instances(tmp_path / "routes.gds", 0)
    view = GdsFileView.read(file)
    path = NetPath("n", ((0, 0), (10_000, 0), (10_000, 7_000)), 500)
    plain = kdb.Path([kdb.Point(x, y) for x, y in path.points], path.width_dbu).polygon()

    first = view.widened(path)

    assert first == plain
    assert view.widened(path) is first
    # another path under the same name is another polygon
    other = NetPath("n", ((0, 0), (5_000, 0)), 500)
    assert view.widened(other) == kdb.Path([kdb.Point(0, 0), kdb.Point(5_000, 0)], 500).polygon()

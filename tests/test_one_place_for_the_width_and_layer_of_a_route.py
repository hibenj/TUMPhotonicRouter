"""The width and the layer of a route are said in one place (issue 241).

`routing_layers.ROUTE_WIDTH_UM` and `ROUTE_LAYER`. They were written
out in eight places, each on its own. Here: the places hold the value of
the one, and no line of the package writes the number again under one
of the names of a route. That the places follow a change of the one is
`tests/e2e/test_another_waveguide_in_the_one_place.py`.
"""

from __future__ import annotations

import re
from pathlib import Path

import photonic_router
from photonic_router import routing_layers
from photonic_router.circuits import gds_source
from photonic_router.crossings.preplaced_crossing_grids import CrossingGridGeometry
from photonic_router.records.obstacle_config import default_obstacle_layers
from photonic_router.records.polygon_realization import RealizationGeometry
from photonic_router.routing.options import RealizationOptions
from photonic_router.verify import gds_lengths
from photonic_router.verify.photonic_verification import RealizedRouteGeometry

PACKAGE = Path(photonic_router.__file__).parent
THE_ONE_PLACE = PACKAGE / "routing_layers.py"

#: a name of a route given a number or a layer written out: `route_width_um = 0.5`,
#: `route_layer: Layer = (1, 0)`, `ROUTE_LAYER = (1, 0)`, `LayerInfo(1, 0)`
WRITTEN_OUT = re.compile(
    r"""
      \broute_(?:width|layer)\w*(?:\s*:\s*[^=\n]+?)?\s*=\s*(?:[0-9.]+\b|\(\s*\d+\s*,\s*\d+\s*\))
    | \bROUTE_(?:WIDTH|LAYER)\w*(?:\s*:\s*[^=\n]+?)?\s*=\s*(?:[0-9.]+\b|\(\s*\d+\s*,\s*\d+\s*\))
    | \broute_layer\s*[!=]=\s*\(\s*\d+\s*,\s*\d+\s*\)
    | \bLayerInfo\(\s*1\s*,\s*0\s*\)
    """,
    re.VERBOSE,
)


def test_the_values_have_not_changed() -> None:
    # a change of either is a change of every drawing: it is the owner's (issue 241)
    assert routing_layers.ROUTE_WIDTH_UM == 0.5
    assert routing_layers.ROUTE_LAYER == (1, 0)


def test_the_places_hold_the_value_of_the_one() -> None:
    width, layer = routing_layers.ROUTE_WIDTH_UM, routing_layers.ROUTE_LAYER
    grid = (10, 10, 1.0, 0.0, 0.0)

    assert (RealizationOptions().route_width_um, RealizationOptions().route_layer) == (
        width,
        layer,
    )
    drawing = RealizationGeometry(grid)
    assert (drawing.route_width_um, drawing.route_layer) == (width, layer)
    verifier = RealizedRouteGeometry(grid)
    assert (verifier.route_width_um, verifier.route_layer) == (width, layer)
    assert tuple(verifier.obstacle_layers) == (layer,)
    assert gds_lengths.ROUTE_LAYER is routing_layers.ROUTE_LAYER
    assert CrossingGridGeometry().route_width_um == width
    assert (layer,) == routing_layers.OPTICAL_OBSTACLE_LAYERS
    assert default_obstacle_layers(layer) == routing_layers.get_routing_obstacle_layers()
    assert (width, layer) == (gds_source._WIDTH_UM, gds_source._LAYER)


def test_no_other_file_of_the_package_writes_the_width_or_the_layer_of_a_route_out() -> None:
    found = [
        f"{file.relative_to(PACKAGE)}:{number}: {line.strip()}"
        for file in sorted(PACKAGE.rglob("*.py"))
        if file != THE_ONE_PLACE
        for number, line in enumerate(file.read_text(encoding="utf-8").splitlines(), start=1)
        if WRITTEN_OUT.search(line.split("#", 1)[0])
    ]

    assert not found, (
        "the width or the layer of a route is written out as a number; it belongs in "
        "python/photonic_router/routing_layers.py (ROUTE_WIDTH_UM, ROUTE_LAYER), and a "
        "line that needs it reads it from there:\n  " + "\n  ".join(found)
    )


def test_the_one_place_says_each_once() -> None:
    lines = THE_ONE_PLACE.read_text(encoding="utf-8").splitlines()
    written = [line for line in lines if WRITTEN_OUT.search(line.split("#", 1)[0])]

    assert written == ["ROUTE_WIDTH_UM: float = 0.5", "ROUTE_LAYER: Layer = (1, 0)"]

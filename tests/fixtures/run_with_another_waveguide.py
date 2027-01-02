"""Run the package with another waveguide in its one place, and say what followed.

    python run_with_another_waveguide.py <folder>

A script for a process of its own
(`tests/e2e/test_another_waveguide_in_the_one_place.py`): the defaults
of the package are bound when it is imported, so the one place has to
be changed before that. It loads `photonic_router/routing_layers.py`
with its two lines for the width and the layer of a route replaced,
puts the module where the package will look for it, imports the
package, routes a circuit of two components whose ports are that
waveguide, and prints one JSON object.
"""

from __future__ import annotations

import contextlib
import importlib.util
import io
import json
import sys
import types
from pathlib import Path

WIDTH_UM = 0.45
LAYER = (3, 0)
#: the line of the one place -> the line it is run with
REPLACED = {
    "ROUTE_WIDTH_UM: float = 0.5\n": f"ROUTE_WIDTH_UM: float = {WIDTH_UM}\n",
    "ROUTE_LAYER: Layer = (1, 0)\n": f"ROUTE_LAYER: Layer = {LAYER}\n",
}

NETLIST = """\
* two straights whose ports are 0.45 um wide on layer 3/0
.subckt straight o1 o2
.ends
.subckt top
+ left right
Xa left middle straight
Xb middle right straight
.ends
"""


def the_one_place_with_another_waveguide() -> None:
    """Put a `photonic_router.routing_layers` with the other width and layer into `sys.modules`."""
    package = importlib.util.find_spec("photonic_router")
    assert package is not None and package.submodule_search_locations
    file = Path(next(iter(package.submodule_search_locations))) / "routing_layers.py"
    source = file.read_text(encoding="utf-8")
    for line, other in REPLACED.items():
        found = source.count(line)
        if found != 1:
            sys.exit(
                f"{file}: the line {line.strip()!r} is there {found} times, not once; "
                "the one place for the width and the layer of a route has moved or "
                f"changed, and {Path(__file__).name} has to follow it"
            )
        source = source.replace(line, other)
    module = types.ModuleType("photonic_router.routing_layers")
    module.__file__ = str(file)
    sys.modules[module.__name__] = module
    exec(compile(source, str(file), "exec"), module.__dict__)


def write_the_circuit(folder: Path) -> Path:
    """Two straights, 300 um and 40 um apart, drawn 0.45 um wide on layer 3/0."""
    import gdsfactory as gf
    from gdsfactory.gpdk import get_generic_pdk

    get_generic_pdk().activate()
    straight = gf.components.straight(
        length=30, cross_section=gf.cross_section.cross_section(width=WIDTH_UM, layer=LAYER)
    )
    chip = gf.Component("chip")
    chip.add_ref(straight, name="a")
    chip.add_ref(straight, name="b").move((300, 40))
    gds_file = folder / "chip.gds"
    chip.write_gds(gds_file)
    gds_file.with_suffix(".cir").write_text(NETLIST, encoding="utf-8")
    return gds_file


def _line(printed: str, first_word: str) -> str:
    """The line of `printed` that starts with `first_word`, or what was printed at all."""
    for line in printed.splitlines():
        if line.startswith(first_word + " "):
            return line
    return f"no line {first_word} in: {printed[-400:]}"


def main(folder: Path) -> dict[str, object]:
    the_one_place_with_another_waveguide()

    import klayout.db as kdb
    from photonic_router import cli, routing_layers
    from photonic_router.circuits import gds_source
    from photonic_router.crossings.preplaced_crossing_grids import CrossingGridGeometry
    from photonic_router.gds.route_overview_svg import layout_overview_shapes
    from photonic_router.records.obstacle_config import default_obstacle_layers
    from photonic_router.records.polygon_realization import RealizationGeometry
    from photonic_router.routing.options import RealizationOptions
    from photonic_router.verify import gds_lengths
    from photonic_router.verify.gds_connectivity import report_connectivity
    from photonic_router.verify.gds_lengths import report_net_lengths
    from photonic_router.verify.photonic_verification import RealizedRouteGeometry

    grid = (10, 10, 1.0, 0.0, 0.0)
    said: dict[str, object] = {
        "the one place": [routing_layers.ROUTE_WIDTH_UM, routing_layers.ROUTE_LAYER],
        "the options of a run": [
            RealizationOptions().route_width_um,
            RealizationOptions().route_layer,
        ],
        "the drawing": [
            RealizationGeometry(grid).route_width_um,
            RealizationGeometry(grid).route_layer,
        ],
        "the verifier": [
            RealizedRouteGeometry(grid).route_width_um,
            RealizedRouteGeometry(grid).route_layer,
        ],
        "the verifier's obstacle layers": list(RealizedRouteGeometry(grid).obstacle_layers),
        "the reader of the written file": gds_lengths.ROUTE_LAYER,
        "the tiles": CrossingGridGeometry().route_width_um,
        "the obstacle layers of the route layer": list(default_obstacle_layers(LAYER)),
        "the obstacle layers of layer 1/0": list(default_obstacle_layers((1, 0))),
        "the optical obstacle layers": list(routing_layers.OPTICAL_OBSTACLE_LAYERS),
        "the reader of a GDS": [gds_source._WIDTH_UM, gds_source._LAYER],
    }

    gds_file = write_the_circuit(folder)
    build = folder / "build"
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        routed_component = cli.main([str(gds_file), "--output-dir", str(build)])
    said["the run"] = _line(printed.getvalue(), "SUMMARY")
    said["routes the overview draws"] = len(
        layout_overview_shapes(routed_component).waveguide_polygons
    )
    routed = build / "routed_chip.gds"
    layout = kdb.Layout()
    layout.read(str(routed))
    top = layout.top_cell()
    said["layers the top cell draws on"] = sorted(
        (layout.get_info(index).layer, layout.get_info(index).datatype)
        for index in layout.layer_indexes()
        if not top.shapes(index).is_empty()
    )
    paths = [
        shape.path
        for shape in top.shapes(layout.layer(*routing_layers.CENTERLINE_LAYER)).each()
        if shape.is_path()
    ]
    said["widths of the paths, um"] = sorted({round(path.width * layout.dbu, 6) for path in paths})
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        report_net_lengths(str(gds_file), routed)
        report_connectivity(str(gds_file), routed)
    said["the lengths"] = _line(printed.getvalue(), "LENGTHS")
    said["the check of the circuit"] = _line(printed.getvalue(), "CONNECTIVITY")
    return said


if __name__ == "__main__":
    result = main(Path(sys.argv[1]))
    print("SAID " + json.dumps(result))

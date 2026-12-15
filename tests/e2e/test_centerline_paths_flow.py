"""A routed file holds the centre line of every net as a path (decision 0018), end to end.

`cascade_8_folded` is matched: its nets carry meanders, and five lines
have more points than a GDS record holds (the longest 9047, a comb of 77
U-turns). `cascade_8_compact` stood here until the comb was chosen from
the room (design note 0011, slice R2): its longest line then fell from
4529 points to 3173 and is no longer cut. `benes_4x4_flat` routes through
crossings, where a polygon is cut and the line is not. Each is routed
with the paths and without, and the written files are read with KLayout
alone.
"""

from __future__ import annotations

import importlib
import itertools
import math
from collections import defaultdict
from pathlib import Path

import klayout.db as kdb
import pytest
from photonic_router import cli
from photonic_router.circuits.gds_source import is_copy_of_a_cell_of_a_file
from photonic_router.gds.gds_write_options import GDS_MAX_VERTEX_COUNT
from photonic_router.records.file_grid import grid_points
from photonic_router.routing.stage_observer import observe_stages
from photonic_router.routing_layers import CENTERLINE_LAYER

from tests.fixtures.gds_circuits import write_gds_and_netlist

pytestmark = [pytest.mark.integration, pytest.mark.e2e]

ROUTE_LAYER = (1, 0)
#: the matched circuit: the smallest of the thirteen with lines over the vertex limit
MATCHED = "cascade_8_folded"


def _read(gds_file: Path) -> kdb.Layout:
    layout = kdb.Layout()
    layout.read(str(gds_file))
    return layout


def _lines_by_net(
    layout: kdb.Layout, top: kdb.Cell | None = None
) -> dict[str, list[tuple[int, int]]]:
    """Per net the points of its paths in `top` (the layout's top cell when None), the
    pieces joined in their order.

    Asserts on the way what every path is: a path with flush ends, its
    pieces numbered from 0 without a gap, each beginning where the one
    before ends.
    """
    pieces: dict[str, dict[int, list[tuple[int, int]]]] = defaultdict(dict)
    top = layout.top_cell() if top is None else top
    for shape in top.shapes(layout.layer(*CENTERLINE_LAYER)).each():
        assert shape.is_path()
        path = shape.path
        assert (path.bgn_ext, path.end_ext, path.round) == (0, 0, False)
        number = int(shape.property(1))
        assert number not in pieces[shape.property(0)]
        pieces[shape.property(0)][number] = [(p.x, p.y) for p in path.each_point()]
    lines = {}
    for name, by_number in pieces.items():
        assert sorted(by_number) == list(range(len(by_number)))
        line = by_number[0]
        for number in range(1, len(by_number)):
            assert by_number[number][0] == line[-1]
            line = line + by_number[number][1:]
        lines[name] = line
    return lines


@pytest.fixture(scope="module", params=[MATCHED, "benes_4x4_flat"])
def run(request, tmp_path_factory):
    name = request.param
    seen = {}

    def observer(stage: str, _settings: object, product: object) -> None:
        if stage == "realized":
            seen["records"] = list(product.records)
            seen["width_um"] = float(product.route_width_um)
            seen["dbu_um"] = float(product.routed_layout.kcl.dbu)

    files = {}
    with pytest.MonkeyPatch.context() as patch:
        for switch in ("true", "false"):
            directory = tmp_path_factory.mktemp(f"{name}_{switch}")
            patch.chdir(directory)
            if switch == "true":
                with observe_stages(observer):
                    cli.main([name, "--centerline-paths", switch])
            else:
                cli.main([name, "--centerline-paths", switch])
            files[switch] = directory / "build" / f"routed_{name}.gds"
    return {"name": name, "with": files["true"], "without": files["false"], **seen}


def test_every_net_has_its_line_on_the_grid_as_a_path_of_the_route_width(run) -> None:
    layout = _read(run["with"])
    dbu_um = run["dbu_um"]
    assert layout.dbu == dbu_um
    lines = _lines_by_net(layout)
    records = {record.net_name: record for record in run["records"]}

    assert len(records) == len(run["records"])
    assert lines.keys() == records.keys()
    for name, record in records.items():
        assert lines[name] == grid_points(record.corrected_centerline_um, dbu_um), name
    widths = {
        shape.path.width
        for shape in layout.top_cell().shapes(layout.layer(*CENTERLINE_LAYER)).each()
    }
    assert widths == {round(run["width_um"] / dbu_um)}


def test_the_length_of_a_path_is_the_length_its_net_books(run) -> None:
    layout = _read(run["with"])
    lines = _lines_by_net(layout)

    for record in run["records"]:
        line = lines[record.net_name]
        units = sum(
            math.hypot(end[0] - start[0], end[1] - start[1])
            for start, end in itertools.pairwise(line)
        )
        assert units * layout.dbu == pytest.approx(record.total_length_um, abs=1e-9), (
            record.net_name
        )


def test_no_path_holds_more_points_than_a_record_and_the_matched_circuit_has_a_cut_net(
    run,
) -> None:
    layout = _read(run["with"])
    shapes = list(layout.top_cell().shapes(layout.layer(*CENTERLINE_LAYER)).each())

    assert max(shape.path.num_points() for shape in shapes) <= GDS_MAX_VERTEX_COUNT
    cut = len(shapes) > len(run["records"])
    assert cut == (run["name"] == MATCHED)
    if run["name"] == MATCHED:
        # not by a margin a change of one comb takes away: several nets are cut
        assert len(shapes) >= len(run["records"]) + 5


def test_klayout_reads_the_file_without_a_warning(run, capfd: pytest.CaptureFixture[str]) -> None:
    capfd.readouterr()

    _read(run["with"])

    assert capfd.readouterr().err == ""


def test_switched_off_the_file_has_no_path_and_the_same_routes(run) -> None:
    with_paths = _read(run["with"])
    without = _read(run["without"])

    off_layer = without.find_layer(*CENTERLINE_LAYER)
    assert off_layer is None or not any(
        True for _ in without.top_cell().begin_shapes_rec(off_layer)
    )
    routes = [
        kdb.Region(layout.top_cell().begin_shapes_rec(layout.layer(*ROUTE_LAYER)))
        for layout in (with_paths, without)
    ]
    assert not routes[0].is_empty()
    assert (routes[0] ^ routes[1]).is_empty()
    layers = [
        {
            (info.layer, info.datatype)
            for info in (layout.get_info(index) for index in layout.layer_indexes())
            if any(True for _ in layout.top_cell().begin_shapes_rec(layout.layer(info)))
        }
        for layout in (with_paths, without)
    ]
    assert layers[0] - layers[1] == {CENTERLINE_LAYER}
    assert layers[1] <= layers[0]


def test_a_gds_circuit_gets_its_file_back_with_a_path_per_net(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The file of the user with the routes added holds the paths as the routed layout does."""
    monkeypatch.chdir(tmp_path)
    gds_file = tmp_path / "chip.gds"
    schematic = importlib.import_module("benchmarks.benes_4x4").build_schematic()
    write_gds_and_netlist(schematic, gds_file)

    routed = cli.main([str(gds_file), "--crossings", "true"])

    result = _read(tmp_path / "build" / "routed_chip.gds")
    in_file = _lines_by_net(result)
    in_layout = _lines_by_net(routed.kcl.layout, routed.kdb_cell)
    assert len(in_file) == len(schematic.nets)
    assert in_file == in_layout
    # the file with the routes added, not the routed layout with its flat copies
    assert not any(is_copy_of_a_cell_of_a_file(cell.name) for cell in result.each_cell())

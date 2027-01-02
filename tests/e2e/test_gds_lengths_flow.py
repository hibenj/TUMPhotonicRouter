"""The lengths and drawings of routed files, read back from the files (`verify.gds_lengths`).

`cascade_8_compact` is matched and has meanders: every net is measured by
its path, the path length is the length its record books, every polygon
is its path widened, and the groups are matched on the lengths of the
file. Written without the paths, the same circuit is measured from the
polygon sides. `benes_4x4_flat` runs four nets through a crossing: as
components the router places, and as pre-placed tiles
(`--configuration tiles`), where such a net is two records and two paths.
"""

from __future__ import annotations

import contextlib
import io
from pathlib import Path

import pytest
from photonic_router import cli
from photonic_router.circuits import read_circuit
from photonic_router.plm.path_length_diagnostics import realized_spread_within_tolerance
from photonic_router.routing.stage_observer import observe_stages
from photonic_router.verify.gds_lengths import (
    GdsFileView,
    net_ends_of_schematic,
    report_net_lengths,
)

pytestmark = [pytest.mark.integration, pytest.mark.e2e]


def _route(name: str, directory: Path, *flags: str) -> dict:
    """Route `name` in `directory`: the file, the records' lengths by name, the routed layout."""
    booked: dict[str, float] = {}

    def observer(stage: str, _settings: object, product: object) -> None:
        if stage == "realized":
            booked.update(
                {str(record.net_name): float(record.total_length_um) for record in product.records}
            )

    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(directory)
        with observe_stages(observer), contextlib.redirect_stdout(io.StringIO()):
            layout = cli.main([name, *flags])
    return {
        "file": directory / "build" / f"routed_{name}.gds",
        "booked": booked,
        "layout": layout,
        "ends": net_ends_of_schematic(read_circuit(name).schematic),
    }


def _last_line_of_the_command(name: str, file: Path, exit_code: int) -> str:
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert report_net_lengths(name, file) == exit_code
    return out.getvalue().splitlines()[-1]


@pytest.fixture(scope="module")
def cascade(tmp_path_factory: pytest.TempPathFactory) -> dict:
    return _route("cascade_8_compact", tmp_path_factory.mktemp("with_paths"))


def test_every_net_of_a_matched_run_is_measured_by_its_path_and_drawn_as_its_path(
    cascade: dict,
) -> None:
    """Booked is the record's length: the line as it is drawn, a meander included."""
    view = GdsFileView.read(cascade["file"])
    assert view.has_paths
    assert view.shapes_of_no_net == 0
    measured = view.net_lengths(cascade["ends"])
    booked = cascade["booked"]
    assert set(measured) == set(booked)
    assert len(booked) == 81
    for name, result in measured.items():
        assert result.measure == "path", name
        assert result.length_um == pytest.approx(booked[name], abs=1e-6), name
    drawings = [view.net_drawing(name, ends) for name, ends in cascade["ends"].items()]
    assert [drawing.net for drawing in drawings if drawing.equal is not True] == []

    last = _last_line_of_the_command("cascade_8_compact", cascade["file"], 0)
    assert last.startswith(
        f"LENGTHS file={cascade['file']} nets=81 measured=81 not_measured=0 total_um="
    )
    assert last.endswith("measure=path drawing_checked=81 drawing_unequal=0 shapes_of_no_net=0")


def test_the_groups_of_a_matched_run_are_matched_on_the_lengths_of_the_file(
    cascade: dict,
) -> None:
    """The arrivals walked again with the path lengths read from the file.

    Of the run only the graph is used (which nets enter a node, the
    internal delays, the order) and which groups it matched; no length of
    a record. An arrival is the latest incoming one plus the internal
    delay, as `plm.path_length_diagnostics.realized_arrivals` walks it.
    """
    lengths = GdsFileView.read(cascade["file"]).net_lengths(cascade["ends"])
    analysis = cascade["layout"].info["path_length_analysis"]
    timings = analysis["node_timings_um"]
    output_arrival: dict[str, float] = {}
    arrivals_into: dict[str, list[float]] = {}
    for node in analysis["topological_order"]:
        arrivals = []
        for incoming in timings[node]["incoming_edges"]:
            edge = incoming["edge"]
            ends = {edge["source"]["instance"], edge["target"]["instance"]}
            (source,) = ends - {node}
            length_um = lengths[edge["net_name"]].length_um
            assert length_um is not None
            arrivals.append(output_arrival[source] + length_um)
        arrivals_into[node] = arrivals
        output_arrival[node] = max(arrivals, default=0.0) + float(
            timings[node]["internal_delay_um"]
        )

    groups = analysis["matching_group_diagnostics"]
    assert len(groups) == 26
    for group in groups:
        arrivals = arrivals_into[group["node_name"]]
        assert len(arrivals) == group["incoming_count"] >= 2
        spread = max(arrivals) - min(arrivals)
        assert realized_spread_within_tolerance(spread), (group["node_name"], spread)
        assert spread == pytest.approx(group["realized_arrival_spread_um"], abs=1e-6)
    (outputs,) = analysis["output_matching_diagnostics"]
    at_outputs = [output_arrival[name] for name in outputs["realized_output_arrivals_um"]]
    assert len(at_outputs) == 8
    assert realized_spread_within_tolerance(max(at_outputs) - min(at_outputs))
    assert max(at_outputs) - min(at_outputs) == pytest.approx(
        outputs["realized_arrival_spread_um"], abs=1e-6
    )


def test_written_without_the_paths_the_file_is_measured_from_the_sides(
    tmp_path: Path, cascade: dict
) -> None:
    """The same routes: the sides give the booked length to 5 nm + 5 ppm (note 0010, 3.3)."""
    run = _route("cascade_8_compact", tmp_path, "--centerline-paths", "false")
    assert run["booked"] == cascade["booked"]
    view = GdsFileView.read(run["file"])
    assert not view.has_paths
    measured = view.net_lengths(run["ends"])
    assert len(measured) == 81
    for name, result in measured.items():
        assert result.measure == "sides", name
        assert result.length_um is not None, name
        booked = run["booked"][name]
        assert abs(result.length_um - booked) <= 0.005 + 5e-6 * booked, name
    assert view.net_drawing(*next(iter(run["ends"].items()))).equal is None

    last = _last_line_of_the_command("cascade_8_compact", run["file"], 0)
    assert last.endswith("measure=sides drawing_checked=0 drawing_unequal=0 shapes_of_no_net=0")
    assert " nets=81 measured=81 not_measured=0 " in last


def test_a_net_through_a_crossing_component_is_measured_and_its_drawing_not_checked(
    tmp_path: Path,
) -> None:
    """Its path runs through the crossing and its polygon is cut there."""
    run = _route("benes_4x4_flat", tmp_path)
    view = GdsFileView.read(run["file"])
    measured = view.net_lengths(run["ends"])
    assert len(measured) == 40
    for name, result in measured.items():
        assert result.length_um == pytest.approx(run["booked"][name], abs=1e-6), name
    drawings = {name: view.net_drawing(name, ends) for name, ends in run["ends"].items()}
    assert [name for name, drawing in drawings.items() if drawing.equal is False] == []
    not_checked = [drawing for drawing in drawings.values() if drawing.equal is None]
    assert len(not_checked) == 4
    for drawing in not_checked:
        assert drawing.reason.startswith("the polygon is cut at crossing_"), drawing
        assert drawing.reason.endswith(
            ", which the net runs through; the check of the circuit compares such a drawing"
        )

    last = _last_line_of_the_command("benes_4x4_flat", run["file"], 0)
    assert last.endswith("measure=path drawing_checked=36 drawing_unequal=0 shapes_of_no_net=0")


def test_a_net_through_a_pre_placed_grid_is_measured_in_its_two_pieces(tmp_path: Path) -> None:
    """`--configuration tiles`: a path per record, named `<net>__to_grid` and `<net>__from_grid`."""
    run = _route("benes_4x4_flat", tmp_path, "--configuration", "tiles")
    view = GdsFileView.read(run["file"])
    booked = run["booked"]
    assert len(booked) == 44
    measured = view.net_lengths(run["ends"])
    through_a_grid = [name for name, result in measured.items() if not result.measured]
    assert len(through_a_grid) == 4
    rows = 0
    for name, ends in run["ends"].items():
        pieces = view.grid_pieces(name, ends)
        assert [piece.name for piece in pieces] == (
            [f"{name}__to_grid", f"{name}__from_grid"] if name in through_a_grid else []
        )
        if name in through_a_grid:
            assert measured[name].reason.startswith("the net is drawn in 2 piece(s) through")
        for row, row_ends in [(piece.name, piece.ends) for piece in pieces] or [(name, ends)]:
            assert row_ends is not None, row
            assert view.net_length(row, row_ends).length_um == pytest.approx(
                booked[row], abs=1e-6
            ), row
            assert view.net_drawing(row, row_ends).equal is True, row
            rows += 1
    assert rows == len(booked)

    last = _last_line_of_the_command("benes_4x4_flat", run["file"], 1)
    assert last.endswith(
        "measure=path drawing_checked=44 drawing_unequal=0 shapes_of_no_net=0 "
        "grid_pieces=8 grid_pieces_measured=8"
    )
    assert " nets=40 measured=36 not_measured=4 " in last

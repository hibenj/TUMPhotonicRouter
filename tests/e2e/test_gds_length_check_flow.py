"""A run with path-length matching checks the GDS it wrote (decision 0015).

`cascade_8_compact` is matched and has meanders. Its run reads the file
back: every net by its path, the booked lengths, the spreads of the
groups and the drawings. Written without the paths the same run measures
from the polygon sides and takes the named fallback. A file that is
changed between the writing and the check ends the run with `ok=no` and
the net by name. A run without matching is not checked.
"""

from __future__ import annotations

import contextlib
import io
import json
import re
from pathlib import Path

import klayout.db as kdb
import pytest
from photonic_router import cli
from photonic_router import flow as routing_flow
from photonic_router.gds.gds_write_options import gds_save_options
from photonic_router.records import fallbacks
from photonic_router.records.centerline_paths import NET_NAME_PROPERTY
from photonic_router.routing_layers import CENTERLINE_LAYER
from photonic_router.run_result import RunNotInOrderError

pytestmark = [pytest.mark.integration, pytest.mark.e2e]

CHECK = "gds length check: "


def _run(name: str, directory: Path, *flags: str) -> dict:
    """Route `name` in `directory`: the layout or the error of the run, and what it printed."""
    out = io.StringIO()
    result: dict = {"layout": None, "error": None}
    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(directory)
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            try:
                result["layout"] = cli.main([name, *flags])
            except RunNotInOrderError as error:
                result["error"] = error
    lines = out.getvalue().splitlines()
    result["check"] = [line.strip(" -") for line in lines if CHECK in line]
    result["summary"] = next(line for line in lines if line.startswith("SUMMARY "))
    result["taken"] = fallbacks.taken()
    result["report"] = directory / "build" / "verification" / f"{name}_gds_verification.json"
    return result


def _fields(line: str) -> dict[str, str]:
    return dict(re.findall(r"(\w+)=(\S+)", line))


def test_a_matched_run_checks_its_file_and_every_net_is_measured_by_its_path(
    tmp_path: Path,
) -> None:
    run = _run("cascade_8_compact", tmp_path)

    assert run["error"] is None
    assert " ok=yes " in run["summary"]
    (line,) = run["check"]
    assert line.startswith(
        "gds length check: passed=yes nets=81 measured=81 groups=26 largest_spread_um=0.00"
    )
    fields = _fields(line)
    assert fields["spreads"] == "judged"
    assert (fields["over_tolerance"], fields["declared_unmatched"]) == ("0", "0")
    assert float(fields["largest_spread_um"]) <= 2e-3
    assert float(fields["output_spread_um"]) <= 2e-3
    assert float(fields["largest_length_difference_um"]) <= 1e-6
    assert " drawings_equal=81 drawings_unequal=0 drawings_not_checked=0 measure=path " in line
    assert fields["failures"] == "0"
    assert "verify.lengths_from_polygon_sides" not in run["taken"]
    # the SUMMARY line carries the count of the failures and the largest spread of the line
    of_summary = _fields(run["summary"])
    assert of_summary["gds_length_errors"] == "0"
    assert of_summary["plm_measured_spread_um"] == max(
        fields["largest_spread_um"], fields["output_spread_um"], key=float
    )
    assert (
        " meander_inserted_um=7834.8 gds_length_errors=0 plm_measured_spread_um=0.000"
        in (run["summary"])
    )

    info = run["layout"].info["gds_length_check"]
    assert (info["passed"], info["measure"], info["nets"], info["measured"]) == (
        True,
        "path",
        81,
        81,
    )
    report = json.loads(run["report"].read_text(encoding="utf-8"))["lengths"]
    assert report["failures"] == []
    assert len(report["nets"]) == 81
    assert len(report["groups"]) == 27
    assert all(net["drawing_equal"] is True for net in report["nets"])
    # the spreads of the file are the spreads the acceptance booked
    analysis = run["layout"].info["path_length_analysis"]
    booked = {
        group["node_name"]: group["realized_arrival_spread_um"]
        for group in [
            *analysis["matching_group_diagnostics"],
            *analysis["output_matching_diagnostics"],
        ]
    }
    assert {group["name"] for group in report["groups"]} == set(booked)
    for group in report["groups"]:
        assert group["spread_um"] == pytest.approx(booked[group["name"]], abs=1e-6), group


def test_written_without_the_paths_the_check_takes_the_named_fallback(tmp_path: Path) -> None:
    run = _run("cascade_8_compact", tmp_path, "--centerline-paths", "false")

    assert run["error"] is None
    assert " ok=yes " in run["summary"]
    assert run["taken"].get("verify.lengths_from_polygon_sides") == 1
    (line,) = run["check"]
    assert line.startswith("gds length check: passed=yes nets=81 measured=81 groups=26 ")
    assert " spreads=reported_not_judged over_tolerance=0 " in line
    assert " drawings_equal=0 drawings_unequal=0 drawings_not_checked=81 measure=sides " in line
    fields = _fields(line)
    # from the sides a net is read to 5 nm + 5 ppm, and a group to tens of nanometres
    assert 1e-6 < float(fields["largest_length_difference_um"]) < 0.05
    assert float(fields["largest_spread_um"]) < 0.1
    # reported and not judged, and the SUMMARY line shows the measured number
    of_summary = _fields(run["summary"])
    assert of_summary["gds_length_errors"] == "0"
    assert of_summary["plm_measured_spread_um"] == max(
        fields["largest_spread_um"], fields["output_spread_um"], key=float
    )


def _move_a_point_of_the_path(file: Path, net: str) -> None:
    """Move an inner point of the path of `net` by a micrometre along both axes, in the file."""
    layout = kdb.Layout()
    layout.read(str(file))
    shapes = layout.top_cell().shapes(layout.find_layer(*CENTERLINE_LAYER))
    (shape,) = [shape for shape in shapes.each() if shape.property(NET_NAME_PROPERTY) == net]
    points = list(shape.path.each_point())
    assert len(points) > 2
    points[1] = kdb.Point(points[1].x + 1000, points[1].y + 1000)
    shape.path = kdb.Path(points, shape.path.width)
    layout.write(str(file), gds_save_options())


def test_a_file_changed_before_the_check_ends_the_run_not_in_order_and_names_the_net(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The path of one net of a matched group is moved between the writing and the check."""
    write = routing_flow.write_or_show_routed_layout
    net: list[str] = []

    def write_and_change(**arguments: object) -> Path | None:
        file = write(**arguments)
        analysis = arguments["routed_layout"].info["path_length_analysis"]  # type: ignore[attr-defined]
        net.append(
            analysis["matching_group_diagnostics"][0]["incoming_edges"][0]["edge"]["net_name"]
        )
        _move_a_point_of_the_path(file, net[0])
        return file

    monkeypatch.setattr(routing_flow, "write_or_show_routed_layout", write_and_change)
    run = _run("cascade_8_compact", tmp_path)

    error = run["error"]
    assert isinstance(error, RunNotInOrderError)
    assert " ok=no " in run["summary"]
    assert " verifier_errors=0 " in run["summary"]
    assert int(_fields(run["summary"])["gds_length_errors"]) == len(
        json.loads(run["report"].read_text(encoding="utf-8"))["lengths"]["failures"]
    )
    assert "the written GDS does not hold the lengths of the path-length matching: " in str(error)
    assert f"net {net[0]}: the file holds " in str(error)
    line = run["check"][0]
    assert line.startswith("gds length check: passed=no nets=81 measured=81 ")
    assert " drawings_equal=80 drawings_unequal=1 " in line
    report = json.loads(run["report"].read_text(encoding="utf-8"))["lengths"]
    # the one net: its length, its drawing, and the groups its length enters
    of_the_net = [failure for failure in report["failures"] if failure.startswith("net ")]
    assert [failure.split(":")[0] for failure in of_the_net] == [f"net {net[0]}"] * 2
    assert any(failure.startswith("group ") for failure in report["failures"])
    assert error.routed_layout.info["gds_length_check"]["passed"] is False


def test_a_run_without_matching_is_not_checked_for_its_lengths(tmp_path: Path) -> None:
    run = _run("cascade_8_compact", tmp_path, "--path-length-matching", "false")

    assert run["error"] is None
    assert " ok=yes " in run["summary"]
    assert " plm_groups=- " in run["summary"]
    assert " gds_length_errors=- plm_measured_spread_um=- " in run["summary"]
    assert run["check"] == []
    assert "gds_length_check" not in run["layout"].info
    # the report of the file has the check of the circuit only (decision 0023)
    assert list(json.loads(run["report"].read_text(encoding="utf-8"))) == ["connectivity"]

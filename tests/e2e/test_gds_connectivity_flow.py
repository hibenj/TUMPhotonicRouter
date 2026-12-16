"""Every run that writes a GDS checks the circuit in it (decision 0023).

`benes_4x4_flat` has no path-length matching and two crossings. In each
of the three crossing modes its run reads the file back, finds every net
connected and the two crossings, and writes the report under
`connectivity`. A file that loses a route polygon between the writing
and the check ends the run with `ok=no`, the net by name and exit code 1.

A circuit read from a GDS gets its own file back with the routes added
(`circuits/gds_result.py`). The crossing components the router adds
stand in it with their names and port records, so the check finds the
crossings there too, and a copy without one of them is reported.
"""

from __future__ import annotations

import contextlib
import importlib
import io
import json
from pathlib import Path

import klayout.db as kdb
import pytest
from gdsfactory.schematic import Instance, Net, Placement, Schematic
from photonic_router import cli
from photonic_router import flow as routing_flow
from photonic_router.circuits import read_circuit
from photonic_router.gds.gds_write_options import gds_save_options
from photonic_router.verify.gds_connectivity import check_written_connectivity
from photonic_router.verify.gds_lengths import GdsFileView, net_ends_of_schematic

from tests.fixtures.gds_circuits import remove_instance_names, write_gds_and_netlist

pytestmark = [pytest.mark.integration, pytest.mark.e2e]

NAME = "benes_4x4_flat"
CHECK = "gds connectivity check: "


def _run(directory: Path, *flags: str) -> dict:
    """Route the benchmark in `directory` as the program: what it printed and how it ended."""
    out, err = io.StringIO(), io.StringIO()
    result: dict = {"exit": 0}
    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(directory)
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                cli.run_as_program(lambda: cli.main([NAME, *flags]))
            except SystemExit as end:
                result["exit"] = end.code
    lines = out.getvalue().splitlines()
    result["check"] = [line.strip(" -") for line in lines if CHECK in line]
    result["summary"] = next(line for line in lines if line.startswith("SUMMARY "))
    result["stderr"] = err.getvalue()
    report = directory / "build" / "verification" / f"{NAME}_gds_verification.json"
    result["report"] = json.loads(report.read_text(encoding="utf-8"))
    return result


@pytest.mark.parametrize(
    "flags",
    [
        ("--crossing-mode", "discover"),
        ("--crossing-mode", "guided"),
        ("--preplaced-crossing-grids", "true"),
    ],
    ids=["discover", "guided", "tiles"],
)
def test_a_run_without_matching_checks_the_circuit_in_its_file(
    tmp_path: Path, flags: tuple[str, ...]
) -> None:
    run = _run(tmp_path, *flags)

    assert run["exit"] == 0
    assert " ok=yes " in run["summary"]
    (line,) = run["check"]
    assert line.startswith(
        "gds connectivity check: passed=yes nets=40 connected=40 crossings=2 "
        "nets_through_a_crossing=4 findings=0 paths=yes gds_connectivity_check_s="
    )
    assert list(run["report"]) == ["connectivity"]
    of_the_file = run["report"]["connectivity"]
    assert of_the_file["findings"] == []
    assert of_the_file["summary"]["passed"] is True
    assert len(of_the_file["nets"]) == 40
    assert sorted(len(nets) for nets in of_the_file["crossings"].values())[-2:] == [2, 2]


def _delete_the_largest_route_polygon(file: Path) -> None:
    """Take the route polygon with the largest area out of the top cell of the file."""
    layout = kdb.Layout()
    layout.read(str(file))
    shapes = layout.top_cell().shapes(layout.find_layer(1, 0))
    largest = max((shape for shape in shapes.each() if shape.is_polygon()), key=kdb.Shape.area)
    shapes.erase(largest)
    layout.write(str(file), gds_save_options())


def test_a_file_that_lost_a_route_ends_the_run_not_in_order_with_exit_code_1(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A route polygon is deleted between the writing and the check."""
    write = routing_flow.write_or_show_routed_layout

    def write_and_delete(**arguments: object) -> Path | None:
        file = write(**arguments)
        _delete_the_largest_route_polygon(file)
        return file

    monkeypatch.setattr(routing_flow, "write_or_show_routed_layout", write_and_delete)
    run = _run(tmp_path, "--crossing-mode", "discover")

    assert run["exit"] == cli.EXIT_RESULT_NOT_IN_ORDER == 1
    assert " ok=no " in run["summary"]
    assert " verifier_errors=0 " in run["summary"]
    assert run["check"][0].startswith("gds connectivity check: passed=no nets=40 connected=39 ")
    (finding,) = run["report"]["connectivity"]["findings"]
    assert finding["kind"] == "not_connected"
    (net,) = finding["nets"]
    warning, error = run["stderr"].splitlines()
    assert warning.startswith(f"gds connectivity check: not_connected: {net}: ")
    assert error.startswith("error: ")
    assert f"the written GDS does not hold the circuit: not_connected: {net}: " in run["stderr"]


def test_the_result_of_a_gds_circuit_with_crossings_holds_the_circuit_and_a_copy_without_one_does_not(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)
    gds_file = tmp_path / "chip.gds"
    write_gds_and_netlist(
        importlib.import_module("benchmarks.benes_4x4").build_schematic(), gds_file
    )

    cli.main([str(gds_file), "--crossings", "true"])

    printed = capsys.readouterr().out.splitlines()
    assert " ok=yes " in next(line for line in printed if line.startswith("SUMMARY "))
    (line,) = [line.strip(" -") for line in printed if CHECK in line]
    assert line.startswith(
        "gds connectivity check: passed=yes nets=16 connected=16 crossings=2 "
        "nets_through_a_crossing=4 findings=0 paths=yes "
    )

    # the same file without one of the two crossing components the router added
    result = tmp_path / "build" / "routed_chip.gds"
    schematic = read_circuit(str(gds_file)).schematic
    nets, named = net_ends_of_schematic(schematic), set(schematic.netlist.instances)
    layout = kdb.Layout()
    layout.read(str(result))
    added = [
        instance
        for instance in layout.top_cell().each_inst()
        if isinstance(instance.property(0), str) and instance.property(0) not in named
    ]
    assert len(added) == 2
    place = added[0].bbox().center()
    layout.top_cell().erase(added[0])
    damaged = tmp_path / "damaged.gds"
    layout.write(str(damaged), gds_save_options())

    check = check_written_connectivity(damaged, nets, named)
    assert sorted({finding.kind for finding in check.findings}) == [
        "meet_without_crossing",
        "not_connected",
    ]
    (meeting,) = [f for f in check.findings if f.kind == "meet_without_crossing"]
    assert meeting.at_um == pytest.approx((place.x * layout.dbu, place.y * layout.dbu), abs=0.01)
    assert sum(1 for net in check.nets if not net.connected) == 2
    assert check_written_connectivity(result, nets, named).passed


def test_a_gds_circuit_whose_instances_have_no_name_is_routed_and_its_file_holds_the_circuit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """A file of a tool that names no instance: the reader names each by its cell and
    place, one of them a negative place, the result keeps them without a name, and the
    checks find them all the same."""
    monkeypatch.chdir(tmp_path)
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=-300, y=-50))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=300, y=50))
    schematic.add_net(Net(p1="a,o3", p2="b,o2", name="n"))
    gds_file = tmp_path / "chip.gds"
    write_gds_and_netlist(schematic, gds_file)
    renamed = remove_instance_names(gds_file)
    assert all(name.startswith("mmi2x2") for name in renamed.values())
    # a negative place puts a minus sign into the name (issue 228)
    assert renamed["a"].endswith("_-300000_-50000")

    cli.main([str(gds_file)])

    printed = capsys.readouterr().out.splitlines()
    assert " ok=yes " in next(line for line in printed if line.startswith("SUMMARY "))
    (line,) = [line.strip(" -") for line in printed if CHECK in line]
    assert line.startswith(
        "gds connectivity check: passed=yes nets=1 connected=1 crossings=0 "
        "nets_through_a_crossing=0 findings=0 paths=yes "
    )
    result = tmp_path / "build" / "routed_chip.gds"
    layout = kdb.Layout()
    layout.read(str(result))
    assert [instance.property(0) for instance in layout.top_cell().each_inst()] == [None, None]
    # the length of the net is measured in the file as well (`lengths`, the length check)
    nets = net_ends_of_schematic(read_circuit(str(gds_file)).schematic)
    ((net, ends),) = nets.items()
    assert set(ends) == {(renamed["a"], "o3"), (renamed["b"], "o2")}
    assert GdsFileView.read(result).net_lengths(nets)[net].measured

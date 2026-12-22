"""A waveguide of another component close in front of a port is not routed through.

The circuit of issue 179: the unconnected `wall` stands 2 um in front of
the port `s,o2`, across the way of the net `n1`, in the cell the route of
`n1` starts in. The search used to go through it (the cell of a net's own
endpoint was opened for it whatever lay there) and the verifier refused
the result. Since issue 187 the cells opened around a port keep
`waveguide_clearance_um` to the shapes of foreign instances: the net ends
before the search with the port and the instance named, and a foreign
waveguide beside the way of a route is gone around at the set distance.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]

_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    s = Schematic()
    gc = Instance(component="grating_coupler_te")
    s.add_instance("a", gc, Placement(x=0, y=0, mirror=True))
    s.add_instance(
        "s", Instance(component="straight", settings={"length": 50.0}), Placement(x=60, y=0)
    )
    s.add_instance(
        "wall",
        Instance(component="straight", settings={"length": 100.0}),
        Placement(x=112, y=-50, rotation=90),
    )
    s.add_instance("b", gc, Placement(x=300, y=0))
    s.add_net(Net(p1="a,o1", p2="s,o1", name="n0"))
    s.add_net(Net(p1="s,o2", p2="b,o1", name="n1"))
    return s
"""


def _route(
    tmp_path: Path, name: str, circuit_text: str, *flags: str
) -> subprocess.CompletedProcess:
    circuit = tmp_path / f"{name}.py"
    circuit.write_text(circuit_text, encoding="utf-8")
    return subprocess.run(
        [sys.executable, "-m", "photonic_router", "route", str(circuit), *flags],
        cwd=tmp_path,
        env=dict(
            os.environ,
            BROWSER="/bin/true",
            PYTHONPATH=os.pathsep.join([str(REPO_ROOT / "python"), str(REPO_ROOT)]),
        ),
        capture_output=True,
        text=True,
        check=False,
    )


def test_a_port_with_a_foreign_waveguide_in_front_of_it_ends_the_run_as_blocked(
    tmp_path: Path,
) -> None:
    run = _route(tmp_path, "through", _CIRCUIT)

    # a net without a route: exit code 3 (decision 0022)
    assert run.returncode == 3, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    assert run.stderr.startswith("error: No route for n1: port s,o2 blocked by instance wall. ")
    assert "lies in the bounding box of a shape of it. Nothing was searched." in run.stderr
    (summary,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    assert " ok=no " in summary
    # nothing was searched, so nothing was verified
    assert not (tmp_path / "build" / "verification" / "through_photonic_verification.json").exists()


def test_a_port_within_the_clearance_of_a_foreign_waveguide_ends_the_run_as_blocked(
    tmp_path: Path,
) -> None:
    # the wall 6 um in front of the port: two cells from the cell the route starts in
    further = _CIRCUIT.replace("Placement(x=112, y=-50", "Placement(x=116, y=-50")
    assert further != _CIRCUIT

    run = _route(tmp_path, "within", further, "--waveguide-clearance-um", "3")

    assert run.returncode == 3, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    assert run.stderr.startswith("error: No route for n1: port s,o2 blocked by instance wall. ")
    assert (
        "is one of the cells the obstacle map blocks around a shape of it. "
        "The map keeps 3 um to a shape and 10 um beside a heater, in cells of 2 um. "
        "Nothing was searched."
    ) in run.stderr
    assert len(run.stderr.splitlines()) == 1


_ARC_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    s = Schematic()
    s.add_instance(
        "s", Instance(component="straight", settings={"length": 10.0}), Placement(x=100, y=0)
    )
    s.add_instance(
        "arc",
        Instance(component="bend_circular", settings={"radius": 30.0}),
        Placement(x=119.5, y=23, rotation=180),
    )
    s.add_instance(
        "b", Instance(component="grating_coupler_te"), Placement(x=300, y=0)
    )
    s.add_net(Net(p1="s,o2", p2="b,o1", name="n1"))
    return s
"""


def test_a_port_in_the_box_of_a_foreign_bend_and_far_from_its_arc_routes_in_the_rasterised_mode(
    tmp_path: Path,
) -> None:
    # the port of `s` lies in the bounding box of the bend `arc`, about 19 um from its arc
    rasterised = _route(tmp_path, "arc", _ARC_CIRCUIT, "--obstacle-mode", "rasterized_polygons")
    as_boxes = _route(tmp_path, "arc", _ARC_CIRCUIT)

    assert rasterised.returncode == 0, rasterised.stderr[-1500:]
    (summary,) = (line for line in rasterised.stdout.splitlines() if line.startswith("SUMMARY "))
    assert " ok=yes " in summary
    assert " verifier_errors=0 " in summary
    # with bounding boxes the map blocks the whole box, and the message says which it is
    assert as_boxes.returncode == 3
    assert as_boxes.stderr.startswith("error: No route for n1: port s,o2 blocked by instance arc. ")
    assert "lies in the bounding box of a shape of it" in as_boxes.stderr


def test_a_foreign_waveguide_beside_the_way_out_of_a_port_is_gone_around(tmp_path: Path) -> None:
    # 4 um of waveguide parallel to the way of `n1`, 18 um in front of the port and 3 um
    # beside its line: 2.5 um edge to edge from a straight route, inside the lane of the port
    beside = _CIRCUIT.replace('{"length": 100.0}', '{"length": 4.0}').replace(
        "Placement(x=112, y=-50, rotation=90)", "Placement(x=128, y=3)"
    )
    assert beside != _CIRCUIT

    run = _route(tmp_path, "beside", beside, "--waveguide-clearance-um", "3")

    assert run.returncode == 0, run.stderr[-1500:]
    (summary,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    assert " ok=yes " in summary
    assert " verifier_warnings=0 " in summary
    report = json.loads(
        (tmp_path / "build" / "verification" / "beside_photonic_verification.json").read_text(
            encoding="utf-8"
        )
    )
    assert report["issues"] == []
    metrics = report["metrics"]
    assert metrics["foreign_distance_shortfall_count"] == 0
    assert metrics["smallest_foreign_distance_instance"] == "wall"
    assert metrics["smallest_foreign_distance_um"] >= 3.0

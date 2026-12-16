"""A waveguide of another component close in front of a port is not a routed result.

The circuit of issue 179: the unconnected `wall` stands 2 um in front of
the port `s,o2`, across the way of the net `n1`. The search still goes
through it (the cell of a net's own endpoint is opened for it); the
verifier has to refuse the result, where it used to accept every overlap
inside the window around a port and every overlap of at most 2 um2.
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


def test_a_route_through_a_foreign_waveguide_at_its_port_fails_the_run(tmp_path: Path) -> None:
    circuit = tmp_path / "through.py"
    circuit.write_text(_CIRCUIT, encoding="utf-8")

    run = subprocess.run(
        [sys.executable, "-m", "photonic_router", "route", str(circuit)],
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

    assert run.returncode == 1, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    assert run.stderr.startswith("error: Photonic geometry verification failed before GDS write: 1")
    (summary,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    assert " ok=no " in summary
    assert " verifier_errors=1 " in summary
    report = json.loads(
        (tmp_path / "build" / "verification" / "through_photonic_verification.json").read_text(
            encoding="utf-8"
        )
    )
    (issue,) = report["issues"]
    assert issue["code"] == "waveguide_obstacle_overlap"
    assert issue["net_name"] == "n1"
    assert issue["details"]["obstacle_instances"] == ["wall"]
    # the route is 0.5 um wide and so is the wall, crossed at a right angle at x = 112 um
    assert abs(issue["details"]["overlap_area_um2"] - 0.25) < 1e-9
    assert issue["details"]["overlap_bbox_um"] == [111.75, -0.25, 112.25, 0.25]

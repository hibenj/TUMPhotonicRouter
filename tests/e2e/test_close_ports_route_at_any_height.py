"""Two ports closer than a grid cell route wherever their component sits on the grid.

The two inputs of `mmi2x2` are 1.25 um apart and the grid is 2 um. The
endpoints of their nets share a cell for most heights of the coupler and
are spread over two lanes; begun in the shared cell always, the lower
port got the lane that belongs to the upper one for 0.375 um of every
2 um, and its net found no route (issue 172). Only heights are varied:
the faces of this circuit look east and west.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]

_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic

GRATING_Y_UM = {grating_y_um}
MMI_Y_UM = {mmi_y_um}


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    coupler = Instance(component="grating_coupler_te")
    for name, y in (("in_1", GRATING_Y_UM), ("in_2", -GRATING_Y_UM)):
        schematic.add_instance(name, coupler, Placement(x=0, y=y, mirror=True))
    for name, y in (("out_1", GRATING_Y_UM), ("out_2", -GRATING_Y_UM)):
        schematic.add_instance(name, coupler, Placement(x=800, y=y))
    schematic.add_instance("split", Instance(component="mmi2x2"), Placement(x=150, y=MMI_Y_UM))
    schematic.add_instance(
        "phase", Instance(component="straight", settings={{"length": 60}}), Placement(x=350, y=80)
    )
    schematic.add_instance("join", Instance(component="mmi2x2"), Placement(x=600, y=MMI_Y_UM))
    for first, second in (
        ("in_1,o1", "split,o2"),
        ("in_2,o1", "split,o1"),
        ("split,o3", "phase,o1"),
        ("phase,o2", "join,o2"),
        ("split,o4", "join,o1"),
        ("join,o3", "out_1,o1"),
        ("join,o4", "out_2,o1"),
    ):
        schematic.add_net(Net(p1=first, p2=second))
    return schematic
"""


# The grid begins 20 um below the lowest shape, so the height of the grating
# couplers decides where the rows lie: with them at 40 um the MMI failed at 0,
# 1.75 and 2 um, with them at 63.5 um at 0.25 and 0.5 um.
@pytest.mark.parametrize("grating_y_um", [40.0, 63.5])
@pytest.mark.parametrize("quarter_microns", range(8))
def test_an_mmi_routes_at_every_quarter_micron_of_a_grid_cell(
    grating_y_um: float, quarter_microns: int, tmp_path: Path
) -> None:
    circuit = tmp_path / "interferometer.py"
    circuit.write_text(
        _CIRCUIT.format(grating_y_um=grating_y_um, mmi_y_um=quarter_microns * 0.25),
        encoding="utf-8",
    )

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

    assert run.returncode == 0, run.stderr[-1500:]
    (summary,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    assert " ok=yes nets=7 failed_attempts=0 " in summary
    assert " verifier_errors=0 " in summary

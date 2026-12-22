"""A waveguide of another component close in front of a port is not routed through.

The circuit of issue 179: the unconnected `wall` stands 2 um in front of
the port `s,o2`, across the way of the net `n1`, in the cell the route of
`n1` starts in. The search used to go through it (the cell of a net's own
endpoint was opened for it whatever lay there) and the verifier refused
the result. Since issue 187 the piece of a route that is certain at its
port (the stretch every route of the net contains: one straight move from
the port, on the line of the port) is measured against the shapes of
foreign instances as the verifier
measures the realised route: a net whose piece lies on one, or closer to
one than `waveguide_clearance_um`, ends before the search with the port
and the instance named. A port is not refused for the cells the obstacle
map rounds a clearance up to, and a foreign waveguide beside the way of a
route is gone around at the set distance.

The port `s,o2` stands at (110, 0) um, a route is 0.5 um wide, the grid
has cells of 2 um.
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


def _summary(run: subprocess.CompletedProcess) -> str:
    (summary,) = (line for line in run.stdout.splitlines() if line.startswith("SUMMARY "))
    return summary


def _metrics(tmp_path: Path, name: str) -> dict:
    report = json.loads(
        (tmp_path / "build" / "verification" / f"{name}_photonic_verification.json").read_text(
            encoding="utf-8"
        )
    )
    assert report["issues"] == []
    return report["metrics"]


def _with_the_wall(length_um: float, x: float, y: float, rotation: int) -> str:
    changed = _CIRCUIT.replace('{"length": 100.0}', f'{{"length": {length_um}}}').replace(
        "Placement(x=112, y=-50, rotation=90)", f"Placement(x={x}, y={y}, rotation={rotation})"
    )
    assert changed != _CIRCUIT
    return changed


def test_a_port_with_a_foreign_waveguide_in_front_of_it_ends_the_run_as_blocked(
    tmp_path: Path,
) -> None:
    run = _route(tmp_path, "through", _CIRCUIT)

    # a net without a route: exit code 3 (decision 0022)
    assert run.returncode == 3, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    # the certain piece is one straight move of 2 um from the port; the wall begins at 111.75
    assert run.stderr.strip() == (
        "error: No route for n1: port s,o2 at (110, 0) um blocked by instance wall. "
        "The piece its route starts with lies on a shape of it on layer (1, 0) by 0.125 um2. "
        "Nothing was searched."
    )
    assert " ok=no " in _summary(run)
    # nothing was searched, so nothing was verified
    assert not (tmp_path / "build" / "verification" / "through_photonic_verification.json").exists()


def test_a_foreign_waveguide_a_fifth_of_a_micrometre_in_front_of_a_port_blocks_it(
    tmp_path: Path,
) -> None:
    # the wall from x = 109.95 to 110.45: in the cell the port stands in, before the cell
    # the route starts in. At a clearance of 0 the route would lie on it.
    run = _route(tmp_path, "close", _with_the_wall(100.0, 110.2, -50, 90))

    assert run.returncode == 3, run.stderr[-1500:]
    assert run.stderr.strip() == (
        "error: No route for n1: port s,o2 at (110, 0) um blocked by instance wall. "
        "The piece its route starts with lies on a shape of it on layer (1, 0) by 0.225 um2. "
        "Nothing was searched."
    )


def test_a_port_within_the_clearance_of_a_foreign_waveguide_ends_the_run_as_blocked(
    tmp_path: Path,
) -> None:
    # the wall 4 um in front of the port, from x = 113.75: 1.75 um beyond the piece every
    # route of the net contains, one straight move of 2 um from the port
    run = _route(
        tmp_path, "within", _with_the_wall(100.0, 114, -50, 90), "--waveguide-clearance-um", "3"
    )

    assert run.returncode == 3, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    assert run.stderr.strip() == (
        "error: No route for n1: port s,o2 at (110, 0) um blocked by instance wall. "
        "The piece its route starts with passes a shape of it at 1.750 um, "
        "below waveguide_clearance_um=3. Nothing was searched."
    )


def test_a_foreign_waveguide_behind_a_port_and_within_the_clearance_blocks_it(
    tmp_path: Path,
) -> None:
    # 20 um of waveguide across the component of the port, from x = 105.95 to 106.45: 3.55 um
    # behind the port, beside the first piece of its route
    run = _route(
        tmp_path, "behind", _with_the_wall(20.0, 106.2, -10, 90), "--waveguide-clearance-um", "4"
    )

    assert run.returncode == 3, run.stderr[-1500:]
    assert run.stderr.strip() == (
        "error: No route for n1: port s,o2 at (110, 0) um blocked by instance wall. "
        "The piece its route starts with passes a shape of it at 3.550 um, "
        "below waveguide_clearance_um=4. Nothing was searched."
    )


def test_a_foreign_waveguide_beside_a_port_and_beyond_the_clearance_leaves_it_free(
    tmp_path: Path,
) -> None:
    # 4 um of waveguide parallel to the way of `n1`, its near side 4.5 um and 3.5 um from the
    # side of a straight route. At a clearance of 3 um the map blocks two cells around it,
    # the cell the route starts in among them: the port is free all the same.
    for name, x, y, distance_um in (("beside5", 112, 5, 4.5), ("beside4", 114, 4, 3.5)):
        run = _route(tmp_path, name, _with_the_wall(4.0, x, y, 0), "--waveguide-clearance-um", "3")

        assert run.returncode == 0, run.stderr[-1500:]
        assert " ok=yes " in _summary(run)
        assert " verifier_warnings=0 " in _summary(run)
        metrics = _metrics(tmp_path, name)
        assert metrics["foreign_distance_shortfall_count"] == 0
        assert metrics["smallest_foreign_distance_instance"] == "wall"
        assert metrics["smallest_foreign_distance_um"] == distance_um


_PAIR_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    s = Schematic()
    gc = Instance(component="grating_coupler_te")
    straight = Instance(component="straight", settings={"length": 50.0})
    s.add_instance("s1", straight, Placement(x=60, y=0))
    s.add_instance("s2", straight, Placement(x=60, y=PITCH))
    s.add_instance("b1", gc, Placement(x=300, y=-40))
    s.add_instance("b2", gc, Placement(x=300, y=40))
    s.add_net(Net(p1="s1,o2", p2="b1,o1", name="n1"))
    s.add_net(Net(p1="s2,o2", p2="b2,o1", name="n2"))
    return s
"""


def test_two_components_side_by_side_beyond_the_clearance_both_route(tmp_path: Path) -> None:
    # two straights at a pitch of 4 um and of 4.5 um, a net out of each: the neighbour is
    # 3.5 um and 4 um from the side of a route, and at a clearance of 3 um the map blocks
    # two cells around it, the cell of the other port among them
    for name, pitch, distance_um in (("pair4", "4", 3.5), ("pair45", "4.5", 4.0)):
        run = _route(
            tmp_path,
            name,
            _PAIR_CIRCUIT.replace("PITCH", pitch),
            "--waveguide-clearance-um",
            "3",
        )

        assert run.returncode == 0, run.stderr[-1500:]
        assert " ok=yes " in _summary(run)
        assert " verifier_errors=0 " in _summary(run)
        assert " verifier_warnings=0 " in _summary(run)
        metrics = _metrics(tmp_path, name)
        assert metrics["foreign_distance_shortfall_count"] == 0
        assert metrics["smallest_foreign_distance_um"] == distance_um


def test_two_components_side_by_side_within_the_clearance_block_each_other(
    tmp_path: Path,
) -> None:
    run = _route(
        tmp_path, "pair3", _PAIR_CIRCUIT.replace("PITCH", "3"), "--waveguide-clearance-um", "3"
    )

    assert run.returncode == 3, run.stderr[-1500:]
    # every blocked port of the circuit, in one error
    assert run.stderr.strip() == (
        "error: No route for n1: port s1,o2 at (110, 0) um blocked by instance s2. "
        "The piece its route starts with passes a shape of it at 2.500 um, "
        "below waveguide_clearance_um=3. "
        "No route for n2: port s2,o2 at (110, 3) um blocked by instance s1. "
        "The piece its route starts with passes a shape of it at 2.500 um, "
        "below waveguide_clearance_um=3. None of 2 nets was searched."
    )


_HEATER_CIRCUIT = _CIRCUIT.replace(
    """    s.add_instance(
        "wall",
        Instance(component="straight", settings={"length": 100.0}),
        Placement(x=112, y=-50, rotation=90),
    )
""",
    """    s.add_instance(
        "h", Instance(component="straight_heater_metal", settings={}), Placement(x=100, y=PITCH)
    )
""",
)


def test_a_foreign_heater_beside_a_port_within_the_band_beside_a_heater_leaves_it_free(
    tmp_path: Path,
) -> None:
    # a heater 12 um and 8 um beside the line of the port, with the defaults: 0 um to a
    # waveguide and 10 um beside a heater. The band the map keeps beside a heater covers
    # the port at 8 um; it is no reason to refuse it (issue 217 gives heaters a clearance)
    assert "PITCH" in _HEATER_CIRCUIT
    for name, pitch in (("heater12", "12"), ("heater8", "8")):
        run = _route(tmp_path, name, _HEATER_CIRCUIT.replace("PITCH", pitch))

        assert run.returncode == 0, run.stderr[-1500:]
        assert " ok=yes " in _summary(run)
        assert " verifier_errors=0 " in _summary(run)
        assert _metrics(tmp_path, name)["smallest_foreign_distance_instance"] == "h"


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


def test_a_port_in_the_box_of_a_foreign_bend_and_far_from_its_arc_is_not_refused(
    tmp_path: Path,
) -> None:
    # the port of `s` lies in the bounding box of the bend `arc`, about 19 um from its arc
    rasterised = _route(tmp_path, "arc", _ARC_CIRCUIT, "--obstacle-mode", "rasterized_polygons")
    as_boxes = _route(tmp_path, "arc", _ARC_CIRCUIT)

    assert rasterised.returncode == 0, rasterised.stderr[-1500:]
    assert " ok=yes " in _summary(rasterised)
    assert " verifier_errors=0 " in _summary(rasterised)
    # with bounding boxes the map blocks the whole box of the bend. The port is not refused
    # for that, and the search finds no way out of the box: the error is the search's
    assert as_boxes.returncode == 3
    assert as_boxes.stderr.startswith("error: No route found for n1: s,o2 -> b,o1.")
    assert "blocked by" not in as_boxes.stderr


def test_a_foreign_waveguide_beside_the_way_out_of_a_port_is_gone_around(tmp_path: Path) -> None:
    # 4 um of waveguide parallel to the way of `n1`, 18 um in front of the port and 3 um
    # beside its line: 2.5 um edge to edge from a straight route, inside the lane of the port
    beside = _CIRCUIT.replace('{"length": 100.0}', '{"length": 4.0}').replace(
        "Placement(x=112, y=-50, rotation=90)", "Placement(x=128, y=3)"
    )
    assert beside != _CIRCUIT

    run = _route(tmp_path, "beside", beside, "--waveguide-clearance-um", "3")

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert " verifier_warnings=0 " in _summary(run)
    metrics = _metrics(tmp_path, "beside")
    assert metrics["foreign_distance_shortfall_count"] == 0
    assert metrics["smallest_foreign_distance_instance"] == "wall"
    assert metrics["smallest_foreign_distance_um"] >= 3.0


# -- the piece that is judged is a piece the route contains -------------------------------

_MMI_CIRCUIT = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    s = Schematic()
    gc = Instance(component="grating_coupler_te")
    s.add_instance("m", Instance(component="mmi2x2"), Placement(x=60, y=0))
    s.add_instance("b1", gc, Placement(B1))
    s.add_instance("b2", gc, Placement(B2))
    s.add_instance(
        "wall", Instance(component="straight", settings={"length": LENGTH}), Placement(WALL)
    )
    s.add_net(Net(p1="m,o3", p2="b1,o1", name="n1"))
    s.add_net(Net(p1="m,o4", p2="b2,o1", name="n2"))
    return s
"""


def _mmi(
    wall_length_um: float, wall: str, b1: str = "x=300, y=40", b2: str = "x=300, y=-40"
) -> str:
    """Two nets out of the two outputs of an MMI, 1.25 um apart in one row of cells of 2 um.

    The state of `m,o4` is shifted into the row below, 1.35 um beside the line of its port
    at (75.5, -0.625); its route is realised on that line.
    """
    return (
        _MMI_CIRCUIT.replace("LENGTH", str(wall_length_um))
        .replace("WALL", wall)
        .replace("B1", b1)
        .replace("B2", b2)
    )


def test_a_waveguide_beside_the_row_of_a_shifted_state_and_clear_of_its_route_is_no_refusal(
    tmp_path: Path,
) -> None:
    # 2 um of waveguide 3.6 um below the route of `n2` on the line of its port, and 2.25 um
    # below a route in the row of its state, which no route of the net runs in
    run = _route(
        tmp_path, "shifted", _mmi(2.0, "x=76.5, y=-4.725"), "--waveguide-clearance-um", "3"
    )

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert " verifier_warnings=0 " in _summary(run)
    metrics = _metrics(tmp_path, "shifted")
    assert metrics["smallest_foreign_distance_instance"] == "wall"
    assert round(metrics["smallest_foreign_distance_um"], 6) == 3.6


def test_a_waveguide_on_the_line_of_the_port_of_a_shifted_state_blocks_the_port(
    tmp_path: Path,
) -> None:
    # 0.6 um of waveguide on the line of `m,o4` from 1.7 um ahead of the port, off the row
    # of its state: the certain piece, 2 um from the port on that line, lies on it
    run = _route(tmp_path, "on_the_line", _mmi(0.6, "x=77.2, y=-0.625"))

    assert run.returncode == 3, run.stderr[-1500:]
    assert run.stderr.strip() == (
        "error: No route for n2: port m,o4 at (75.5, -0.625) um blocked by instance wall. "
        "The piece its route starts with lies on a shape of it on layer (1, 0) by 0.150 um2. "
        "Nothing was searched."
    )


def test_the_row_ahead_of_a_shifted_state_is_not_reopened_for_a_route_that_would_pass_too_close(
    tmp_path: Path,
) -> None:
    # 12 um of waveguide from x = 92, its lower edge at y = 2: 2.375 um from a route of `n2`
    # straight on the line of its port, 3.72 um from the row of its state. The row stays as
    # the map blocks it, and the route goes another way
    circuit = _mmi(12.0, "x=92, y=2.25", b1="x=150, y=60", b2="x=300, y=-0.625").replace(
        '    s.add_net(Net(p1="m,o3"',
        '    s.add_instance("z", gc, Placement(x=330, y=-40))\n    s.add_net(Net(p1="m,o3"',
    )
    assert '"z"' in circuit

    run = _route(tmp_path, "row", circuit, "--waveguide-clearance-um", "3")

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert " verifier_warnings=0 " in _summary(run)
    assert _metrics(tmp_path, "row")["foreign_distance_shortfall_count"] == 0


_BUMP_CIRCUIT = _CIRCUIT.replace("Placement(x=300, y=0)", "Placement(x=300, y=0.6)")


def test_where_a_straight_route_gets_a_bump_the_port_is_left_to_the_verifier(
    tmp_path: Path,
) -> None:
    # the ports of `n1` face each other 0.6 um beside each other's line, in one row of
    # cells: a straight route is realised with a bump that begins at a port, so no piece
    # is certain before the search. 0.6 um of waveguide on the line of `s,o2`, 0.9 um
    # ahead of it, refuses the port of a net without a bump and not this one
    assert _BUMP_CIRCUIT != _CIRCUIT
    thin = (
        ('{"length": 100.0}', '{"length": 0.6}'),
        (
            "Placement(x=112, y=-50, rotation=90)",
            "Placement(x=111.2, y=0)",
        ),
    )
    straight, bumped = _CIRCUIT, _BUMP_CIRCUIT
    for old, new in thin:
        straight, bumped = straight.replace(old, new), bumped.replace(old, new)

    refused = _route(tmp_path, "straight", straight)
    left = _route(tmp_path, "bumped", bumped)
    free = _route(
        tmp_path,
        "free",
        _BUMP_CIRCUIT.replace("Placement(x=112, y=-50, rotation=90)", "Placement(x=200, y=60)"),
        "--verify-stages",
    )

    assert refused.returncode == 3
    assert "port s,o2 at (110, 0) um blocked by instance wall" in refused.stderr
    # the route is searched, lies on the waveguide and the verifier says so
    assert left.returncode == 1, left.stderr[-1500:]
    assert "blocked by" not in left.stderr
    assert "waveguide_obstacle_overlap n1" in left.stderr
    # and without a shape in the way the bump is routed; the stage checks hold, among them
    # that every certain piece lies in its route (`realized.certain_piece_outside_route`)
    assert free.returncode == 0, free.stderr[-1500:]
    assert " ok=yes " in _summary(free)

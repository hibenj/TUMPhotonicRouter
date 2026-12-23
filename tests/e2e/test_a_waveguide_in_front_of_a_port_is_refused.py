"""A waveguide of another component on the start of a route refuses the port, and only that does.

The circuit of issue 179: the unconnected `wall` stands 2 um in front of
the port `s,o2`, across the way of the net `n1`, in the cell the route of
`n1` starts in. The search used to go through it (the cell of a net's own
endpoint was opened for it whatever lay there) and the verifier refused
the result. Since issue 187 the start of a route (one straight move from
the port along its line) is held against the shapes of foreign instances
before the search: a net whose every realised route would lie on one
there ends with the port and the instance named.

A distance below `waveguide_clearance_um` refuses no port, and no cell a
net opens at a port is closed for one: every circuit in this file that
is not refused routes as it does without the rule, and the verifier
reports what the realised route passes.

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
            # the package of this checkout, whatever `PYTHONPATH` the test run itself has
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


def _with_the_wall(
    length_um: float, x: float, y: float, rotation: int, circuit: str | None = None
) -> str:
    circuit = _CIRCUIT if circuit is None else circuit
    changed = circuit.replace('{"length": 100.0}', f'{{"length": {length_um}}}').replace(
        "Placement(x=112, y=-50, rotation=90)", f"Placement(x={x}, y={y}, rotation={rotation})"
    )
    assert changed != circuit
    return changed


def test_a_port_with_a_foreign_waveguide_in_front_of_it_ends_the_run_as_blocked(
    tmp_path: Path,
) -> None:
    run = _route(tmp_path, "through", _CIRCUIT)

    # a net without a route: exit code 3 (decision 0022)
    assert run.returncode == 3, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    # the start is one straight move of 2 um from the port; the wall lies across it from 111.75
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


def test_a_port_within_the_clearance_of_a_foreign_waveguide_is_not_refused_for_the_distance(
    tmp_path: Path,
) -> None:
    # the wall 4 um in front of the port, from x = 113.75: 1.75 um beyond the start of the
    # route, at a clearance of 3 um. The search finds no way past it, as without the rule:
    # the port is not refused, the error is the search's
    run = _route(
        tmp_path, "within", _with_the_wall(100.0, 114, -50, 90), "--waveguide-clearance-um", "3"
    )

    assert run.returncode == 3, run.stderr[-1500:]
    assert "Traceback" not in run.stderr
    assert "blocked by" not in run.stderr
    assert run.stderr.strip().startswith("error: No route found for n1: s,o2 -> b,o1.")


def test_a_foreign_waveguide_behind_a_port_and_within_the_clearance_is_the_verifiers_to_report(
    tmp_path: Path,
) -> None:
    # 20 um of waveguide across the component of the port, from x = 105.95 to 106.45: 3.55 um
    # behind the port, beside the start of its route. No route of the net can pass it further
    # away
    run = _route(
        tmp_path, "behind", _with_the_wall(20.0, 106.2, -10, 90), "--waveguide-clearance-um", "4"
    )

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert " verifier_warnings=1 " in _summary(run)
    assert run.stderr.strip() == (
        "WARNING: Waveguide for n1 (s,o2 -> b,o1) passes instance wall at 3.550 um, "
        "below waveguide_clearance_um=4."
    )


def test_a_foreign_waveguide_beside_a_port_and_beyond_the_clearance_leaves_it_free(
    tmp_path: Path,
) -> None:
    # 4 um of waveguide parallel to the way of `n1`, its near side 4.5 um and 3.5 um from the
    # side of a straight route. At a clearance of 3 um the map blocks two cells around it,
    # the cell the route starts in among them: the port is free all the same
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


def test_two_components_side_by_side_within_the_clearance_route_and_the_verifier_reports_it(
    tmp_path: Path,
) -> None:
    run = _route(
        tmp_path, "pair3", _PAIR_CIRCUIT.replace("PITCH", "3"), "--waveguide-clearance-um", "3"
    )

    # the placement puts each port 2.5 um from the other component: both nets route
    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert sorted(run.stderr.strip().splitlines()) == [
        f"WARNING: Waveguide for {net} ({own},o2 -> {to},o1) passes instance {other} at "
        "2.500 um, below waveguide_clearance_um=3."
        for net, own, to, other in (("n1", "s1", "b1", "s2"), ("n2", "s2", "b2", "s1"))
    ]


_END_COMPONENTS = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    s = Schematic()
    gc = Instance(component="grating_coupler_te")
    end = Instance(component="straight", settings={"length": 10.0})
    stop = Instance(component="straight", settings={"length": 13.0})
    for k in range(12):
        s.add_instance(f"end_{k}", end, Placement(x=100, y=20 * k))
        s.add_instance(f"stop_{k}", stop, Placement(x=100, y=20 * k + 2))
        s.add_instance(f"g_{k}", gc, Placement(x=300, y=20 * k - 9 * (k % 2)))
        s.add_net(Net(p1=f"end_{k},o2", p2=f"g_{k},o1", name=f"n{k}"))
    return s
"""


def test_end_components_side_by_side_route_with_the_distance_the_placement_forces(
    tmp_path: Path,
) -> None:
    # twelve end components, each with a neighbour 2 um beside it that reaches 3 um beyond
    # its port: the straight approach to `end_k,o2` passes `stop_k` at 1.5 um, and no route
    # can do better. A rule that closed the cells of that approach left none of them routed
    run = _route(
        tmp_path,
        "ends",
        _END_COMPONENTS,
        "--waveguide-clearance-um",
        "3",
        "--grid-size-um",
        "1",
        "--bend-radius-um",
        "4",
        "--allow-45-degree-turns",
        "false",
        "--crossings",
        "false",
        "--include-heater-obstacles",
        "true",
    )

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert " verifier_errors=0 " in _summary(run)
    assert sorted(run.stderr.strip().splitlines()) == sorted(
        f"WARNING: Waveguide for n{k} (end_{k},o2 -> g_{k},o1) passes instance stop_{k} at "
        "1.500 um, below waveguide_clearance_um=3."
        for k in range(12)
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


def test_a_foreign_waveguide_beside_the_straight_approach_is_the_verifiers_to_report(
    tmp_path: Path,
) -> None:
    # 4 um of waveguide parallel to the way of `n1`, 18 um in front of the port and 3 um
    # beside its line: 2.5 um edge to edge from a straight route, inside the lane of the
    # port. The search could pass it further away; it runs straight on, as without the rule
    beside = _CIRCUIT.replace('{"length": 100.0}', '{"length": 4.0}').replace(
        "Placement(x=112, y=-50, rotation=90)", "Placement(x=128, y=3)"
    )
    assert beside != _CIRCUIT

    run = _route(tmp_path, "beside", beside, "--waveguide-clearance-um", "3")

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert run.stderr.strip() == (
        "WARNING: Waveguide for n1 (s,o2 -> b,o1) passes instance wall at 2.500 um, "
        "below waveguide_clearance_um=3."
    )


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


def test_a_waveguide_on_the_line_of_a_port_that_a_route_can_turn_away_from_is_not_refused(
    tmp_path: Path,
) -> None:
    # 0.6 um of waveguide on the line of `m,o4` from 1.7 um ahead of the port, as wide as a
    # route: a route that turns away at the port with the bend radius covers less of it
    # there than is certain, so the port is not refused. The search runs straight on, and
    # the verifier refuses the result, as without the rule
    run = _route(tmp_path, "on_the_line", _mmi(0.6, "x=77.2, y=-0.625"))

    assert run.returncode == 1, run.stderr[-1500:]
    assert "blocked by" not in run.stderr
    assert "waveguide_obstacle_overlap n2" in run.stderr


def test_a_waveguide_across_the_line_of_the_port_of_a_shifted_state_blocks_the_port(
    tmp_path: Path,
) -> None:
    # 1.5 um of waveguide across the line of `m,o4`, 0.75 um ahead of the port, short of the
    # line of `m,o3`: the state of the port is shifted into the row below, and its route
    # starts on the line of the port
    run = _route(tmp_path, "across", _mmi(1.5, "x=76.5, y=-1.375, rotation=90"))

    assert run.returncode == 3, run.stderr[-1500:]
    assert run.stderr.strip() == (
        "error: No route for n2: port m,o4 at (75.5, -0.625) um blocked by instance wall. "
        "The piece its route starts with lies on a shape of it on layer (1, 0) by 0.250 um2. "
        "Nothing was searched."
    )


def test_two_nets_out_of_an_mmi_pass_a_foreign_waveguide_within_the_clearance_and_are_warned_of(
    tmp_path: Path,
) -> None:
    # 12 um of waveguide from x = 92, its lower edge at y = 2: 2.375 um from a route of `n2`
    # straight on the line of its port, and `n1` turns upwards 1.537 um in front of it. No
    # cell is closed for either, and the verifier reports both distances
    circuit = _mmi(12.0, "x=92, y=2.25", b1="x=150, y=60", b2="x=300, y=-0.625").replace(
        '    s.add_net(Net(p1="m,o3"',
        '    s.add_instance("z", gc, Placement(x=330, y=-40))\n    s.add_net(Net(p1="m,o3"',
    )
    assert '"z"' in circuit

    run = _route(tmp_path, "row", circuit, "--waveguide-clearance-um", "3")

    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert sorted(run.stderr.strip().splitlines()) == [
        f"WARNING: Waveguide for {net} passes instance wall at {distance_um} um, "
        "below waveguide_clearance_um=3."
        for net, distance_um in (("n1 (m,o3 -> b1,o1)", "1.537"), ("n2 (m,o4 -> b2,o1)", "2.375"))
    ]


_BUMP_CIRCUIT = _CIRCUIT.replace("Placement(x=300, y=0)", "Placement(x=300, y=0.6)")


def test_where_a_straight_route_gets_a_bump_the_start_is_held_against_the_shapes_all_the_same(
    tmp_path: Path,
) -> None:
    # the ports of `n1` face each other 0.6 um beside each other's line, in one row of
    # cells: a straight route is realised with a bump that begins at a port. 0.6 um of
    # waveguide on the line of `s,o2`, 0.9 um ahead of it, lies under the route whichever
    # side the bump turns to: the port is refused with and without a bump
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

    for name, circuit in (("straight", straight), ("bumped", bumped)):
        refused = _route(tmp_path, name, circuit)

        assert refused.returncode == 3
        assert refused.stderr.strip() == (
            "error: No route for n1: port s,o2 at (110, 0) um blocked by instance wall. "
            "The piece its route starts with lies on a shape of it on layer (1, 0) by "
            "0.030 um2. Nothing was searched."
        )
    # without a shape in the way the bump is routed; the stage checks hold, among them that
    # the route covers what was asked about (`realized.judged_piece_outside_route`)
    free = _route(
        tmp_path,
        "free",
        _BUMP_CIRCUIT.replace("Placement(x=112, y=-50, rotation=90)", "Placement(x=200, y=60)"),
        "--verify-stages",
    )
    assert free.returncode == 0, free.stderr[-1500:]
    assert " ok=yes " in _summary(free)


def _routes_clean(tmp_path: Path, name: str, circuit: str, *flags: str) -> dict:
    run = _route(tmp_path, name, circuit, *flags)
    assert run.returncode == 0, run.stderr[-1500:]
    assert " ok=yes " in _summary(run)
    assert " verifier_errors=0 " in _summary(run)
    assert " verifier_warnings=0 " in _summary(run)
    return _metrics(tmp_path, name)


def test_a_net_with_a_bump_routes_past_a_waveguide_beyond_the_clearance_beside_its_row(
    tmp_path: Path,
) -> None:
    # 30 um of waveguide along the row of `n1`, 4.1 um above and 3.5 um below the route. At
    # a clearance of 3 um the map blocks two cells of 2 um around it, the row in front of
    # the port among them; the cells the net opens there are not closed for it
    for name, y, distance_um in (("above", 4.6, 4.1), ("below", -4.0, 3.5)):
        metrics = _routes_clean(
            tmp_path,
            name,
            _with_the_wall(30.0, 112, y, 0, _BUMP_CIRCUIT),
            "--waveguide-clearance-um",
            "3",
            "--verify-stages",
        )

        assert metrics["smallest_foreign_distance_instance"] == "wall"
        assert round(metrics["smallest_foreign_distance_um"], 3) == distance_um


_CROSSED_CIRCUIT = _CIRCUIT.replace(
    '    s.add_net(Net(p1="a,o1"',
    '    v = Instance(component="straight", settings={"length": 10.0})\n'
    '    s.add_instance("v1", v, Placement(x=140, y=-70, rotation=90))\n'
    '    s.add_instance("v2", v, Placement(x=140, y=60, rotation=90))\n'
    '    s.add_net(Net(p1="v1,o2", p2="v2,o1", name="nv"))\n'
    '    s.add_net(Net(p1="a,o1"',
)


def test_a_route_that_a_crossing_turns_away_from_its_line_at_the_port_is_not_refused(
    tmp_path: Path,
) -> None:
    # `nv` crosses `n1` on its first straight run, and the stretch between the port and the
    # crossing is realised by itself, with a bump from the port on that leaves the line of
    # the port upwards. 0.4 um of waveguide below the line, 2.9 um and 2.95 um from a
    # straight route there, is passed by the realised route at more than the clearance
    assert _CROSSED_CIRCUIT != _CIRCUIT
    for wall_y, distances_um in ((-3.4, (3.023, 3.039)), (-3.45, (3.072, 3.088))):
        for wall_x, distance_um in zip((111.5, 111.6), distances_um, strict=True):
            metrics = _routes_clean(
                tmp_path,
                f"crossed_{wall_y}_{wall_x}".replace(".", "_").replace("-", "m"),
                _with_the_wall(0.4, wall_x, wall_y, 0, _CROSSED_CIRCUIT),
                "--waveguide-clearance-um",
                "3",
                "--verify-stages",
            )

            assert metrics["smallest_foreign_distance_instance"] == "wall"
            assert round(metrics["smallest_foreign_distance_um"], 3) == distance_um


def test_a_port_that_does_not_face_along_the_grid_is_left_to_the_search_and_the_verifier(
    tmp_path: Path,
) -> None:
    # `s` turned by 20 degrees: its port faces 20 degrees off the heading of its state, and
    # how a route is realised there is not derived, so nothing is asked at that port. 0.4 um
    # of waveguide 1.1 um to 1.3 um from the realised route at a clearance of 1 um
    turned = _CIRCUIT.replace("Placement(x=60, y=0)", "Placement(x=60, y=0, rotation=20)").replace(
        "Placement(x=300, y=0)", "Placement(x=300, y=40)"
    )
    assert "rotation=20" in turned and "y=40" in turned
    for wall_y, distance_um in ((18.7, 1.099), (18.8, 1.199), (18.9, 1.299)):
        metrics = _routes_clean(
            tmp_path,
            f"turned_{round(wall_y * 10)}",
            _with_the_wall(0.4, 108.6, wall_y, 0, turned),
            "--waveguide-clearance-um",
            "1",
        )

        assert metrics["smallest_foreign_distance_instance"] == "wall"
        assert round(metrics["smallest_foreign_distance_um"], 3) == distance_um


_TURN_CIRCUIT = _CIRCUIT.replace("Placement(x=300, y=0)", "Placement(x=200, y=120)")


def test_a_route_turns_in_front_of_a_foreign_waveguide_across_the_row_ahead_of_its_port(
    tmp_path: Path,
) -> None:
    # the target lies above: `n1` leaves `s,o2` for 3.5 um and bends upwards. 18 um of
    # waveguide across the row ahead, its near side between the clearance and 1.5 um more
    # from the outside of that bend. The map blocks the cells out to the clearance rounded
    # outward to cells, and the first turn of the search lands in them: a rule that closed
    # the opened cells there left all ten without a route (issue 187, the fifth review)
    assert _TURN_CIRCUIT != _CIRCUIT
    cases = (
        ("3", 6.6, 0.0, 3.093),
        ("3", 7.0, 0.0, 3.493),
        ("3", 7.4, 0.0, 3.893),
        ("3", 8.0, 0.0, 4.493),
        # the line of the port 0.7 um off the centre of its row of cells
        ("3", 7.0, 0.7, 3.493),
        ("3", 8.0, 0.7, 4.493),
        ("1", 4.6, 0.0, 1.093),
        ("1", 5.0, 0.0, 1.493),
        ("1", 5.4, 0.0, 1.893),
        ("1", 6.0, 0.0, 2.493),
    )
    for clearance_um, ahead_um, off_um, distance_um in cases:
        circuit = _with_the_wall(18.0, 116.5 + ahead_um, -9, 90, _TURN_CIRCUIT)
        if off_um:
            shifted = circuit.replace("x=0, y=0, mirror", f"x=0, y={off_um}, mirror").replace(
                "Placement(x=60, y=0)", f"Placement(x=60, y={off_um})"
            )
            assert shifted.count(f"y={off_um}") == 2
            circuit = shifted
        metrics = _routes_clean(
            tmp_path,
            f"turn_c{clearance_um}_{round(ahead_um * 10)}_{round(off_um * 10)}",
            circuit,
            "--waveguide-clearance-um",
            clearance_um,
            "--verify-stages",
        )

        assert metrics["smallest_foreign_distance_instance"] == "wall"
        assert round(metrics["smallest_foreign_distance_um"], 3) == distance_um


_SHORT_CIRCUIT = _CIRCUIT.replace(
    '    s.add_instance("b", gc, Placement(x=300, y=0))\n',
    "    s.add_instance(\n"
    '        "b", Instance(component="straight", settings={"length": 0.3}), Placement(x=111, y=0)\n'
    "    )\n"
    '    s.add_instance("z", gc, Placement(x=250, y=-60))\n'
    '    s.add_instance("z2", gc, Placement(x=250, y=60))\n',
)


def test_a_net_that_ends_within_its_start_is_not_asked_about_what_lies_behind_its_other_end(
    tmp_path: Path,
) -> None:
    # the port `b,o1` 0.5 to 3 um ahead of `s,o2` on its line, and 0.4 um behind it a
    # foreign waveguide across the line, within the one straight move a start is asked
    # about (2 um, and 4 um on the grid of 4 um). No route of `n1` reaches that waveguide:
    # the net is not refused for it, and the search finds no route so short, as without it
    assert _SHORT_CIRCUIT != _CIRCUIT
    cases = (
        (0.5, 2, ()),
        (1.0, 2, ()),
        (1.5, 2, ()),
        (2.0, 4, ("--grid-size-um", "4")),
        (3.0, 4, ("--grid-size-um", "4")),
    )
    for gap_um, grid_um, flags in cases:
        circuit = _with_the_wall(
            2.0 * grid_um,
            110 + gap_um + 0.65,
            -grid_um,
            90,
            _SHORT_CIRCUIT.replace("Placement(x=111, y=0)", f"Placement(x={110 + gap_um}, y=0)"),
        )
        run = _route(tmp_path, f"short_{round(gap_um * 10)}_g{grid_um}", circuit, *flags)

        assert run.returncode == 3, run.stderr[-1500:]
        assert "blocked by" not in run.stderr
        assert run.stderr.strip().startswith("error: No route found for n1: s,o2 -> b,o1.")
        assert run.stderr.strip().endswith("error=No route found")


def test_a_net_that_has_to_cross_its_own_other_instance_is_the_verifiers_to_report(
    tmp_path: Path,
) -> None:
    # `b` is 100 um of waveguide across the line of `s,o2`, 0.75 um ahead of it, and its
    # port `b,o1` lies 50 um below: the route of `n1` starts across the instance it ends
    # at. The two instances of a net are exempt before the search wherever their shapes
    # lie; the verifier lets a route lie on them at their port only and reports this one
    own_across = _CIRCUIT.replace(
        '    s.add_instance("b", gc, Placement(x=300, y=0))\n',
        "    s.add_instance(\n"
        '        "b",\n'
        '        Instance(component="straight", settings={"length": 100.0}),\n'
        "        Placement(x=111, y=-50, rotation=90),\n"
        "    )\n"
        '    s.add_instance("z", gc, Placement(x=250, y=-60))\n'
        '    s.add_instance("z2", gc, Placement(x=250, y=60))\n',
    ).replace(
        '    s.add_instance(\n        "wall",\n'
        '        Instance(component="straight", settings={"length": 100.0}),\n'
        "        Placement(x=112, y=-50, rotation=90),\n    )\n",
        "",
    )
    assert '"wall"' not in own_across and "x=111, y=-50" in own_across

    run = _route(tmp_path, "own_across", own_across)

    assert run.returncode == 1, run.stderr[-1500:]
    assert "blocked by" not in run.stderr
    assert (
        "waveguide_obstacle_overlap n1: Waveguide for n1 overlaps obstacle layer (1, 0) "
        "on instance b. (area=0.25," in run.stderr
    )

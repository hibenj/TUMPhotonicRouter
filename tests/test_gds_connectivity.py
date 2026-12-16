"""The circuit read from a written GDS (`verify.gds_connectivity`), on files made with KLayout alone."""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import klayout.db as kdb
import pytest
from photonic_router.verify.gds_connectivity import check_written_connectivity

from tests.fixtures.written_gds import PathOfFile, write_gds

LINE = [(0, 0), (100_000, 0)]
PINS = {"a": (0, 0), "b": (100_000, 0)}
NET = {"n": (("a", "o1"), ("b", "o1"))}

# two nets that cross at (50, 0) um in the four-port instance `x`, 10 um across
CROSS_PINS = {**PINS, "c": (50_000, -50_000), "d": (50_000, 50_000)}
CROSS_NETS = {**NET, "m": (("c", "o1"), ("d", "o1"))}
CROSS_STRIPS = [
    [(0, 0), (45_000, 0)],
    [(55_000, 0), (100_000, 0)],
    [(50_000, -50_000), (50_000, -5_000)],
    [(50_000, 5_000), (50_000, 50_000)],
]
WHOLE = [PathOfFile("n", LINE), PathOfFile("m", [(50_000, -50_000), (50_000, 50_000)])]
PIECES = [
    PathOfFile(f"{net}__{piece}", CROSS_STRIPS[index])
    for index, (net, piece) in enumerate(
        [("n", "to_grid"), ("n", "from_grid"), ("m", "to_grid"), ("m", "from_grid")]
    )
]
ARMS = [kdb.Box(-5_000, -250, 5_000, 250), kdb.Box(-250, -5_000, 250, 5_000)]
#: port -> quarter turns of its heading, x, y in the cell
ARM_PORTS = {"o1": (2, -5_000, 0), "o2": (1, 0, 5_000), "o3": (0, 5_000, 0), "o4": (3, 0, -5_000)}


def _add_instance(
    file: Path,
    name: str,
    at: tuple[int, int],
    boxes: list[kdb.Box],
    ports: dict[str, tuple[int, int, int]],
    layer: tuple[int, int] = (1, 0),
) -> Path:
    """Add to `file` an instance `name` of a new cell with `boxes` on `layer` and `ports`."""
    layout = kdb.Layout()
    layout.read(str(file))
    top = layout.top_cell()
    cell = layout.create_cell(f"cell_{name}")
    for box in boxes:
        cell.shapes(layout.layer(*layer)).insert(box)
    for number, (port, (turns, x, y)) in enumerate(ports.items()):
        value = {"name": port, "trans": kdb.Trans(turns, False, x, y)}
        cell.add_meta_info(kdb.LayoutMetaInfo(f"kfactory:ports:{number}", value, None, True))
    top.insert(kdb.CellInstArray(cell.cell_index(), kdb.Trans(*at))).set_property(0, name)
    layout.write(str(file))
    return file


def _kinds(file: Path, nets: dict, instances: set[str]) -> list[str]:
    return [finding.kind for finding in check_written_connectivity(file, nets, instances).findings]


def test_a_strip_between_two_pins_is_connected(tmp_path: Path) -> None:
    file = write_gds(tmp_path / "s.gds", [LINE], PINS, paths=[PathOfFile("n", LINE)])
    check = check_written_connectivity(file, NET, set(PINS))
    assert check.passed
    assert check.log_line().startswith(
        "gds connectivity check: passed=yes nets=1 connected=1 crossings=0 "
        "nets_through_a_crossing=0 findings=0 paths=yes gds_connectivity_check_s="
    )
    assert json.loads(check.report_json())["connectivity"]["summary"]["connected"] == 1


@pytest.mark.parametrize(
    ("strips", "reason"),
    [
        ([], "n: 0 route polygons end at port a,o1, expected one"),
        ([[(0, 5), (100_000, 5)]], "n: 0 route polygons end at port a,o1, expected one"),
        (
            [[(0, 0), (30_000, 0), (30_000, 9_000), (60_000, 9_000), (60_000, 0), (100_000, 0)]],
            "n: its polygons are not its paths widened",
        ),
    ],
    ids=["removed", "beside the port", "not the path"],
)
def test_a_net_that_is_not_drawn_to_its_ports_is_not_connected(
    tmp_path: Path, strips: list[list[tuple[int, int]]], reason: str
) -> None:
    file = write_gds(tmp_path / "s.gds", strips, PINS, paths=[PathOfFile("n", LINE)])
    finding = check_written_connectivity(file, NET, set(PINS)).findings[0]
    assert (finding.kind, finding.nets) == ("not_connected", ("n",))
    assert finding.text.startswith(reason)


@pytest.mark.parametrize("paths", [WHOLE, PIECES, None], ids=["whole", "pieces", "no paths"])
def test_two_nets_cross_in_an_added_instance(tmp_path: Path, paths: list[PathOfFile]) -> None:
    """A crossing component (whole paths), a tile (pieces), and the same without paths."""
    file = write_gds(tmp_path / "x.gds", CROSS_STRIPS, CROSS_PINS, paths=paths)
    check = check_written_connectivity(
        _add_instance(file, "x", (50_000, 0), ARMS, ARM_PORTS), CROSS_NETS, set(CROSS_PINS)
    )
    assert check.findings == ()
    assert check.notes == ()
    assert check.has_paths is (paths is not None)
    assert check.crossings == {"x": ("m", "n")}
    assert [net.through for net in check.nets] == [("x",), ("x",)]


def test_two_nets_that_meet_without_an_instance_are_found(tmp_path: Path) -> None:
    """The instance removed: the strips stop. Its arms drawn as plain shapes: one polygon."""
    removed = write_gds(tmp_path / "r.gds", CROSS_STRIPS, CROSS_PINS, paths=WHOLE)
    assert _kinds(removed, CROSS_NETS, set(CROSS_PINS)) == [
        "not_connected",
        "not_connected",
        "meet_without_crossing",
    ]
    arms = [kdb.Polygon(box.moved(50_000, 0)) for box in ARMS]
    for paths, meetings in [(WHOLE, 2), (None, 1)]:
        drawn = write_gds(tmp_path / "d.gds", CROSS_STRIPS, CROSS_PINS, pieces=arms, paths=paths)
        findings = check_written_connectivity(drawn, CROSS_NETS, set(CROSS_PINS)).findings
        assert [finding.kind for finding in findings] == [
            "not_connected",
            "not_connected",
            *["meet_without_crossing"] * meetings,
        ]
        assert findings[2].nets == ("m", "n")
        assert findings[-1].at_um == (50.0, 0.0)


def test_the_command_ends_with_zero_one_or_two(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    import photonic_router.circuits as circuits
    from photonic_router import __main__ as entry

    schematic = SimpleNamespace(
        nets=[SimpleNamespace(name="n", p1="a,o1", p2="b,o1")],
        netlist=SimpleNamespace(instances=dict.fromkeys(PINS)),
    )
    monkeypatch.setattr(
        circuits, "read_circuit", lambda _name: SimpleNamespace(schematic=schematic)
    )
    no_layout = tmp_path / "no.gds"
    no_layout.write_text("not a layout")
    for code, file in [
        (0, write_gds(tmp_path / "0.gds", [LINE], PINS)),
        (1, write_gds(tmp_path / "1.gds", [], PINS)),
        (2, no_layout),
    ]:
        with pytest.raises(SystemExit) as stop:
            entry.main(["connectivity", "any", str(file)])
        assert stop.value.code == code
        last = capsys.readouterr().out.splitlines()[-1:]
        assert code == 2 or last[0].startswith(f"CONNECTIVITY file={file} passed=")


# --- rule (c): a route on an instance, a route shape of no net ---

PAD = [kdb.Box(-1_000, -1_000, 3_000, 1_000)]


@pytest.mark.parametrize("own", [False, True], ids=["a third instance", "its own instance"])
def test_a_route_may_lie_on_the_instances_of_its_ports_only(tmp_path: Path, own: bool) -> None:
    """`pad` has a port at the place of `a,o1` and a shape on layer (2, 0) under the strip."""
    file = write_gds(tmp_path / "p.gds", [LINE], PINS)
    _add_instance(file, "pad", (0, 0), PAD, {"o1": (0, 0, 0)}, layer=(2, 0))
    nets = {"n": (("pad" if own else "a", "o1"), ("b", "o1"))}
    findings = check_written_connectivity(file, nets, {*PINS, "pad"}).findings
    if own:
        assert findings == ()
    else:
        assert [(f.kind, f.nets, f.instances) for f in findings] == [
            ("route_on_instance", ("n",), ("pad",))
        ]


def test_a_route_polygon_that_ends_at_no_port_is_a_shape_of_no_net(tmp_path: Path) -> None:
    file = write_gds(tmp_path / "s.gds", [LINE, [(0, 20_000), (10_000, 20_000)]], PINS)
    (finding,) = check_written_connectivity(file, NET, set(PINS)).findings
    assert (finding.kind, finding.at_um) == ("route_shape_of_no_net", (5.0, 20.0))


# --- rule (a): the way through a bend, and added instances that abut ---

BEND_PINS = {"a": (0, 0), "b": (50_000, 50_000)}
BEND_NET = {"n": (("a", "o1"), ("b", "o1"))}
BEND_STRIPS = [[(0, 0), (40_000, 0)], [(50_000, 5_000), (50_000, 50_000)]]
BEND_PIECES = [
    PathOfFile("n__to_grid", BEND_STRIPS[0]),
    PathOfFile("n__from_grid", BEND_STRIPS[1]),
]
#: a straight piece `s` from (40, 0) to (45, 0) um and a bend `k` from there to (50, 5) um
LINK = [kdb.Box(0, -250, 5_000, 250)]
LINK_PORTS = {"o1": (2, 0, 0), "o2": (0, 5_000, 0)}
BEND = [kdb.Box(0, -250, 5_250, 250), kdb.Box(4_750, -250, 5_250, 5_000)]
BEND_PORTS = {"w": (2, 0, 0), "t": (1, 5_000, 5_000)}


def _bend_file(tmp_path: Path, paths: list[PathOfFile] | None = None, **changed: object) -> Path:
    """`a` - strip - `s` - `k` - strip - `b`; `changed` replaces a part by its name here."""
    parts = {"link": LINK, "link_ports": LINK_PORTS, "bend": BEND, "bend_ports": BEND_PORTS}
    parts.update(changed)
    file = write_gds(tmp_path / "k.gds", BEND_STRIPS, BEND_PINS, paths=paths or BEND_PIECES)
    _add_instance(file, "s", (40_000, 0), parts["link"], parts["link_ports"])
    return _add_instance(file, "k", (45_000, 0), parts["bend"], parts["bend_ports"])


def test_a_net_goes_on_through_a_bend_and_through_instances_that_abut(tmp_path: Path) -> None:
    check = check_written_connectivity(_bend_file(tmp_path), BEND_NET, set(BEND_PINS))
    assert check.findings == ()
    assert check.notes == ()
    assert check.nets[0].through == ("s", "k")
    assert check.crossings == {"k": ("n",), "s": ("n",)}


@pytest.mark.parametrize(
    ("changed", "reason"),
    [
        (
            {
                "link": [kdb.Box(0, -250, 4_990, 250)],
                "link_ports": {"o1": (2, 0, 0), "o2": (0, 4_990, 0)},
            },
            "n: 0 route polygon(s) end at port s,o2 and 0 port(s) of other added instances abut it",
        ),
        ({"bend": []}, "n: the shapes of k do not join its ports w and t"),
        (
            {"bend": [BEND[0], kdb.Box(4_750, 300, 5_250, 5_000)]},
            "n: the shapes of k do not join its ports w and t",
        ),
        (
            {"bend_ports": {**BEND_PORTS, "x": (3, 2_500, -250)}},
            "n: k,w has no port straight across and no one other port without one",
        ),
        (
            {"paths": [PathOfFile("n", [(0, 0), (50_000, 0), (50_000, 50_000)])]},
            "n: its polygons are not its paths widened",
        ),
    ],
    ids=["a gap", "no shapes", "shapes apart", "a third port", "a path on the bend"],
)
def test_a_way_through_added_instances_that_the_file_does_not_hold_is_found(
    tmp_path: Path, changed: dict, reason: str
) -> None:
    check = check_written_connectivity(_bend_file(tmp_path, **changed), BEND_NET, set(BEND_PINS))
    finding = check.findings[0]
    assert (finding.kind, finding.nets) == ("not_connected", ("n",))
    assert finding.text.startswith(reason)
    assert not check.nets[0].connected


# --- the file of a run with tiles, bends and straight pieces that abut ---


def _instance(top: kdb.Cell, name: str) -> kdb.Instance:
    return next(instance for instance in top.each_inst() if instance.property(0) == name)


def _erase_route_polygon(layout: kdb.Layout, polygon: kdb.Polygon) -> None:
    """Erase the shapes of the top cell that make up the merged route polygon `polygon`."""
    shapes = layout.top_cell().shapes(layout.layer(1, 0))
    inside = kdb.Region(polygon)
    for shape in [s for s in shapes.each() if not (kdb.Region(s.polygon) & inside).is_empty()]:
        shapes.erase(shape)


@pytest.mark.e2e
def test_the_file_of_a_run_with_tiles_holds_its_circuit_and_a_damaged_copy_does_not(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """`multiportmmi_8x8` with tiles: nets run through bends with two ports at a right
    angle, through tiles with a bend beside a crossing, and from one added instance into
    the next with no route polygon between. Each copy below is damaged in one place."""
    from photonic_router import cli
    from photonic_router.circuits import read_circuit
    from photonic_router.verify.gds_connectivity import _abutting, _straight_across
    from photonic_router.verify.gds_lengths import GdsFileView, net_ends_of_schematic

    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("BROWSER", "/bin/true")
    cli.main(["multiportmmi_8x8", "--configuration", "tiles"])
    written = tmp_path / "build" / "routed_multiportmmi_8x8.gds"
    schematic = read_circuit("multiportmmi_8x8").schematic
    nets, named = net_ends_of_schematic(schematic), set(schematic.netlist.instances)

    whole = check_written_connectivity(written, nets, named)
    assert whole.findings == ()
    assert whole.notes == ()
    view = GdsFileView.read(written)
    added = set(view.instances) - named
    bends = sorted(
        port[0]
        for port in view.ports
        if port[0] in added
        and sum(1 for other in view.ports if other[0] == port[0]) == 2
        and _straight_across(view, port) is None
    )
    # a bend with a route polygon at each port, a bend that abuts, a net through a bend
    bend = next(name for name in bends if all(view.caps_at(*p) for p in view.ports if p[0] == name))
    abuts = next(
        name for name in bends if any(_abutting(view, p, added) for p in view.ports if p[0] == name)
    )
    of_bend = next(net.net for net in whole.nets if bend in net.through)
    of_abuts = next(net.net for net in whole.nets if abuts in net.through)
    first_polygon = view.polygons[view.caps_at(*nets[of_bend][0])[0].polygon]
    # two nets through added instances that end at two instances of one cell
    ended = [(net.net, nets[net.net][1][0]) for net in whole.nets if net.through]
    outputs = next(
        [one, other]
        for one in ended
        for other in ended
        if one[1] != other[1] and view.instances[one[1]].cell == view.instances[other[1]].cell
    )
    box = view.instances[bend].box

    def bend_removed(layout: kdb.Layout) -> None:
        _instance(layout.top_cell(), bend).delete()

    def abutting_bend_moved(layout: kdb.Layout) -> None:
        _instance(layout.top_cell(), abuts).transform(kdb.Trans(2_000, 2_000))

    def polygon_at_the_first_port_erased(layout: kdb.Layout) -> None:
        _erase_route_polygon(layout, first_polygon)

    def names_of_two_outputs_swapped(layout: kdb.Layout) -> None:
        one, other = (_instance(layout.top_cell(), name) for _, name in outputs)
        one.set_property(0, outputs[1][1])
        other.set_property(0, outputs[0][1])

    def stray_polygon_on_the_bend(layout: kdb.Layout) -> None:
        layout.top_cell().shapes(layout.layer(1, 0)).insert(box.enlarged(-1_000, -1_000))

    cases = [
        (bend_removed, "not_connected", {of_bend}),
        (abutting_bend_moved, "not_connected", {of_abuts}),
        (polygon_at_the_first_port_erased, "not_connected", {of_bend}),
        (names_of_two_outputs_swapped, "not_connected", {net for net, _ in outputs}),
        (stray_polygon_on_the_bend, "route_shape_of_no_net", set()),
        (stray_polygon_on_the_bend, "route_on_instance", set()),
    ]
    for damage, kind, of_nets in cases:
        layout = kdb.Layout()
        layout.read(str(written))
        damage(layout)
        copy = tmp_path / f"{damage.__name__}.gds"
        layout.write(str(copy))
        findings = check_written_connectivity(copy, nets, named).findings
        found = [finding for finding in findings if finding.kind == kind]
        assert found, damage.__name__
        assert of_nets <= {net for finding in found for net in finding.nets}, damage.__name__

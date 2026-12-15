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

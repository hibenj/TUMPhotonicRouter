"""Nets drawn and removed on the page, as the server does it: the changes become a whole circuit.

The page sends the nets it removed and drew, with the moves; the server
applies them to the schematic of the loaded circuit and has the writer
write the GDS, its netlist and its `.toml` (note 0014, slice 2). The
loaded circuit is never written, and no file is written over.
"""

from __future__ import annotations

from pathlib import Path

import gdsfactory as gf
import klayout.db as kdb
import pytest
from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits import CircuitError, find_circuit, read_circuit
from photonic_router.circuits.gds_writer import along_the_light, write_circuit
from photonic_router.ui.changes import Changes, changed_circuit, circuit_file_named, save_changed

from tests import test_ui_server as server_tests

session = server_tests.session
page = server_tests.page
started = server_tests.started

#: `mine.py` of the page: two straights `a` and `b` and the net `n0` from `a,o2` to `b,o1`
_FREE = ["a,o1", "b,o2"]

_WITH_A_HEATER = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="straight", settings={"length": 20}), Placement(x=0, y=0))
    schematic.add_instance("h", Instance(component="straight_heater_metal"), Placement(x=120, y=60))
    schematic.add_net(Net(p1="a,o2", p2="h,o1", name="net_1"))
    schematic.add_instance("c", Instance(component="straight", settings={"length": 20}), Placement(x=600, y=0))
    schematic.add_net(Net(p1="h,o2", p2="c,o1", name="NET_2"))
    return schematic
"""


def _nets(answer) -> list[tuple[str, str, str]]:
    return [(net["name"], net["from"], net["to"]) for net in answer.json()["circuit"]["nets"]]


def _files_of(folder: Path) -> list[str]:
    return sorted(path.name for path in folder.iterdir() if path.name != "__pycache__")


def _everything_in(folder: Path) -> dict[str, bytes]:
    return {
        str(path.relative_to(folder)): path.read_bytes()
        for path in sorted(folder.rglob("*"))
        if path.is_file() and "__pycache__" not in path.parts
    }


# --- what is saved --------------------------------------------------------


def test_a_net_removed_and_one_drawn_are_saved_as_a_whole_circuit_that_is_loaded(
    page, tmp_path
) -> None:
    assert _nets(page.post("/api/circuit", json={"path": "mine.py"})) == [("n0", "a,o2", "b,o1")]
    circuit_as_it_was = Path("mine.py").read_bytes()

    answer = page.post(
        "/api/changes",
        json={"name": "mine_2", "removed_nets": ["n0"], "drawn_nets": [["b,o2", "a,o1"]]},
    )

    assert answer.status_code == 200, answer.text
    saved = tmp_path / "mine_2.gds"
    assert answer.json()["saved"] == answer.json()["source"] == str(saved)
    assert _nets(answer) == [("net_1", "b,o2", "a,o1")]
    assert answer.json()["circuit"]["name"] == "mine_2"
    assert page.get("/api/circuit").json()["source"] == str(saved)
    assert Path("mine.py").read_bytes() == circuit_as_it_was
    assert _files_of(tmp_path) == ["mine.py", "mine_2.cir", "mine_2.gds", "mine_2.toml"]
    # what was written is a circuit the reader reads without the page
    read = read_circuit(str(saved))
    assert [(net.name, net.p1, net.p2) for net in read.schematic.nets] == [
        ("net_1", "b,o2", "a,o1")
    ]


def test_a_drawn_net_comes_last_under_the_first_number_no_net_has(page, tmp_path) -> None:
    Path("heated.py").write_text(_WITH_A_HEATER)
    page.post("/api/circuit", json={"path": "heated.py"})

    answer = page.post("/api/changes", json={"name": "more", "drawn_nets": [["a,o1", "c,o2"]]})

    assert answer.status_code == 200, answer.text
    # `NET_2` takes the number 2: a netlist does not tell capitals apart
    assert [name for name, _from, _to in _nets(answer)] == ["net_1", "NET_2", "net_3"]


def test_the_moves_of_the_page_are_in_the_circuit_that_is_saved(page, tmp_path) -> None:
    before = {
        entry["name"]: (entry["x"], entry["y"])
        for entry in page.post("/api/circuit", json={"path": "mine.py"}).json()["circuit"][
            "instances"
        ]
    }

    answer = page.post(
        "/api/changes",
        json={"name": "moved", "moves": {"b": [5, -10]}, "removed_nets": ["n0"]},
    )

    assert answer.status_code == 200, answer.text
    after = {
        entry["name"]: (entry["x"], entry["y"]) for entry in answer.json()["circuit"]["instances"]
    }
    assert after["a"] == before["a"]
    assert (after["b"][0] - before["b"][0], after["b"][1] - before["b"][1]) == (5, -10)
    assert _nets(answer) == []


def test_the_places_of_a_loaded_placement_file_are_in_the_circuit_that_is_saved(
    page, tmp_path
) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    placed = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [5, -10]}})
    assert placed.status_code == 200, placed.text
    where = {e["name"]: (e["x"], e["y"]) for e in placed.json()["circuit"]["instances"]}

    answer = page.post("/api/changes", json={"name": "whole", "drawn_nets": [_FREE]})

    assert answer.status_code == 200, answer.text
    assert {e["name"]: (e["x"], e["y"]) for e in answer.json()["circuit"]["instances"]} == where
    # the light leaves a straight by `o2`, whichever port was pressed first
    assert _nets(answer) == [("n0", "a,o2", "b,o1"), ("net_1", "b,o2", "a,o1")]


# --- which way a drawn net points -------------------------------------------


def test_a_net_drawn_against_the_light_is_saved_along_it(tmp_path: Path) -> None:
    """`in_0` is an input of `benes_4x4` by its table: the light leaves it, whichever port
    was pressed first."""
    given = read_circuit("benes_4x4")
    net = next(net for net in given.schematic.nets if net.name == "n_in_0_to_s0_0")

    save_changed(
        "benes_4x4",
        Changes(removed_nets=("n_in_0_to_s0_0",), drawn_nets=((str(net.p2), str(net.p1)),)),
        tmp_path / "turned.gds",
    )

    last = read_circuit(str(tmp_path / "turned.gds")).schematic.nets[-1]
    assert (last.name, last.p1, last.p2) == ("net_1", net.p1, net.p2)


def test_a_net_of_which_nothing_says_the_direction_stays_as_it_was_drawn(tmp_path: Path) -> None:
    given = read_circuit("benes_4x4")
    net = next(net for net in given.schematic.nets if net.name == "n_s0_0_o1_to_s1_1_i0")

    circuit = changed_circuit(
        "benes_4x4",
        Changes(removed_nets=(str(net.name),), drawn_nets=((str(net.p2), str(net.p1)),)),
        "as_drawn",
    )

    last = circuit.schematic.nets[-1]
    assert (last.p1, last.p2) == (net.p2, net.p1)
    assert len(circuit.schematic.nets) == len(given.schematic.nets)
    assert "n_s0_0_o1_to_s1_1_i0" not in circuit.schematic.netlist.routes


@pytest.mark.parametrize(
    ("node_types", "input_ports", "along"),
    [
        # the sides of a straight are known without a table: the light leaves it by `o2`
        ({}, {}, ("b,o2", "a,o1")),
        # a component declared without an input side says nothing: as drawn
        ({}, {"straight": ()}, ("a,o1", "b,o2")),
        ({"b": "input"}, {}, ("b,o2", "a,o1")),
        ({"a": "output"}, {}, ("b,o2", "a,o1")),
        ({"a": "input"}, {"straight": ("o1",)}, ("a,o1", "b,o2")),
        ({}, {"straight": ("o1",)}, ("b,o2", "a,o1")),
        ({}, {"straight": ("o2",)}, ("a,o1", "b,o2")),
        # a type the analysis does not know decides nothing (issue 294): the ports do
        ({"a": "delay"}, {}, ("b,o2", "a,o1")),
    ],
)
def test_the_direction_of_a_net_is_asked_of_the_node_types_and_then_of_the_ports(
    node_types, input_ports, along, tmp_path: Path, monkeypatch
) -> None:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(server_tests._CIRCUIT)
    schematic = read_circuit("mine.py").schematic
    tables = DeclaredTables(node_types=node_types, input_ports_by_component=input_ports)

    assert along_the_light(schematic, tables, "a,o1", "b,o2") == along


# --- what is refused --------------------------------------------------------


@pytest.mark.parametrize(
    ("changes", "says"),
    [
        ({"removed_nets": ["n1"]}, "the circuit has no net 'n1'"),
        ({"drawn_nets": [["a,o1", "z,o1"]]}, "the circuit has no instance 'z'"),
        (
            {"drawn_nets": [["a,o1", "b,o9"]]},
            "'o9' is not a port of instance 'b', which has o1, o2",
        ),
        (
            {"drawn_nets": [["a,o1", "a,o1"]]},
            "a net joins two ports, and 'a,o1' was given for both ends",
        ),
        (
            {"drawn_nets": [["a,o1", "b,o1"]]},
            "'b,o1' is an end of the net 'n0' already; a port has one net",
        ),
        (
            {"drawn_nets": [_FREE, _FREE]},
            "'a,o1' is an end of the net 'net_1' already; a port has one net",
        ),
        ({"drawn_nets": [["a", "b,o2"]]}, "'a' is no end of a net"),
        (
            {"drawn_nets": [_FREE], "moves": {"z": [1, 1]}},
            "the circuit has no instance 'z'",
        ),
    ],
)
def test_a_change_that_does_not_fit_the_circuit_saves_nothing(
    page, tmp_path, changes, says
) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "other", **changes})

    assert answer.status_code == 400, answer.text
    assert says in answer.json()["error"]
    assert answer.json()["kind"] == "CircuitError"
    assert _everything_in(tmp_path) == before
    assert page.get("/api/circuit").json()["source"] == "mine.py"


def test_a_port_the_router_does_not_join_is_refused_with_the_sentence_of_the_reader(
    page, tmp_path
) -> None:
    Path("heated.py").write_text(_WITH_A_HEATER)
    page.post("/api/circuit", json={"path": "heated.py"})
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "wired", "drawn_nets": [["a,o1", "h,l_e1"]]})

    assert answer.status_code == 400, answer.text
    # said by the server before anything is written, in the words the page has for the port
    assert answer.json()["error"] == (
        "no net ends at 'h,l_e1': the router joins optical ports 0.5 um wide on layer 1/0 and "
        "no others, and this is a port of the type 'electrical'"
    )
    assert _everything_in(tmp_path) == before


@pytest.mark.parametrize("name", ["other.toml", "sub/other", "other.gds", "a b", "../other"])
def test_what_names_no_circuit_is_refused(page, tmp_path, name: str) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/changes", json={"name": name, "drawn_nets": [_FREE]})

    assert answer.status_code == 400, answer.text
    assert f"'{name}' names no circuit" in answer.json()["error"]
    assert "saved whole" in answer.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]


def test_a_name_is_the_gds_of_that_name_in_the_directory(tmp_path: Path) -> None:
    assert circuit_file_named("mine_2", tmp_path) == tmp_path / "mine_2.gds"
    with pytest.raises(CircuitError, match="names no circuit"):
        circuit_file_named("mine-2", tmp_path)


@pytest.mark.parametrize("ending", [".gds", ".cir", ".toml", ".py"])
def test_no_file_is_written_over(page, tmp_path, ending: str) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    there = tmp_path / f"taken{ending}"
    there.write_text("mine")
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "taken", "drawn_nets": [_FREE]})

    assert answer.status_code == 400, answer.text
    assert there.name in answer.json()["error"]
    assert _everything_in(tmp_path) == before
    assert page.get("/api/circuit").json()["source"] == "mine.py"


@pytest.mark.parametrize(
    "body",
    [
        {"name": "", "drawn_nets": [_FREE]},
        {"drawn_nets": [_FREE]},
        {"name": "other", "drawn_nets": [["a,o1"]]},
        {"name": "other", "drawn_nets": [["a,o1", 3]]},
        {"name": "other", "drawn_nets": "a,o1 b,o2"},
        {"name": "other", "removed_nets": "n0"},
        {"name": "other", "removed_nets": [0]},
        {"name": "other", "drawn_nets": [_FREE], "moves": {"b": [5]}},
        {"name": "other", "drawn_nets": [_FREE], "turns": {"b": [90]}},
    ],
)
def test_a_request_that_is_not_of_the_form_saves_nothing(page, tmp_path, body) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/changes", json=body)

    assert answer.status_code == 400, answer.text
    assert "a circuit is saved whole with `name`" in answer.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]


@pytest.mark.parametrize(
    "changes",
    [{}, {"moves": {"b": [5, -10]}}, {"removed_nets": [], "drawn_nets": []}],
)
def test_the_places_of_a_python_circuit_alone_are_not_saved_whole(page, tmp_path, changes) -> None:
    """They are a placement file, which names the circuit and does not copy it."""
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/changes", json={"name": "other", **changes})

    assert answer.status_code == 400, answer.text
    assert answer.json()["error"] == (
        "no net and no instance was added or removed: the places of a circuit alone are saved "
        "as a placement file"
    )
    assert _files_of(tmp_path) == ["mine.py"]


def test_without_a_circuit_nothing_is_saved(page, tmp_path) -> None:
    answer = page.post("/api/changes", json={"name": "other", "drawn_nets": [_FREE]})

    assert answer.status_code == 400, answer.text
    assert answer.json()["error"] == "no circuit is loaded"
    assert _files_of(tmp_path) == ["mine.py"]


def test_while_a_run_goes_on_nothing_is_saved(page, started, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    assert page.post("/api/run", json={}).status_code == 200
    before = _files_of(tmp_path)

    answer = page.post("/api/changes", json={"name": "other", "drawn_nets": [_FREE]})

    assert answer.status_code == 409, answer.text
    assert "a run goes on" in answer.json()["error"]
    assert _files_of(tmp_path) == before


def test_what_the_page_saved_whole_is_changed_again_and_saved_under_another_name(
    page, tmp_path
) -> None:
    """Design note 0014, slice 4: a circuit given as a GDS is moved and rewired like any
    other; every save of it is whole, and the file it was read from stays as it is."""
    page.post("/api/circuit", json={"path": "mine.py"})
    first = page.post("/api/changes", json={"name": "whole", "drawn_nets": [_FREE]})
    assert first.status_code == 200, first.text
    assert first.json()["placing"] == {
        "save_as": "whole_2",
        "refused": "",
        "not_turned": {},
        "whole": True,
    }
    where = {e["name"]: (e["x"], e["y"]) for e in first.json()["circuit"]["instances"]}
    written = _everything_in(tmp_path)

    # places alone: no placement file names a GDS, so this too is the whole circuit
    moved = page.post("/api/changes", json={"name": "whole_2", "moves": {"b": [5, -10]}})

    assert moved.status_code == 200, moved.text
    assert moved.json()["source"] == str(tmp_path / "whole_2.gds")
    after = {e["name"]: (e["x"], e["y"]) for e in moved.json()["circuit"]["instances"]}
    assert after["a"] == where["a"]
    assert (after["b"][0] - where["b"][0], after["b"][1] - where["b"][1]) == (5, -10)
    assert _nets(moved) == _nets(first)
    assert moved.json()["placing"]["save_as"] == "whole_3"

    rewired = page.post("/api/changes", json={"name": "whole_3", "removed_nets": ["net_1"]})

    assert rewired.status_code == 200, rewired.text
    assert _nets(rewired) == [("n0", "a,o2", "b,o1")]
    assert {name: held for name, held in _everything_in(tmp_path).items() if name in written} == (
        written
    )
    assert _files_of(tmp_path) == sorted(
        [
            "mine.py",
            *(
                f"{name}{ending}"
                for name in ("whole", "whole_2", "whole_3")
                for ending in (".cir", ".gds", ".toml")
            ),
        ]
    )


def test_the_places_of_a_gds_are_not_saved_as_a_placement_file(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    assert (
        page.post("/api/changes", json={"name": "whole", "drawn_nets": [_FREE]}).status_code == 200
    )
    before = _everything_in(tmp_path)

    answer = page.post("/api/placement", json={"name": "placed", "moves": {"b": [5, -10]}})

    assert answer.status_code == 400, answer.text
    assert (
        "saved whole, under a name of its own, and not as a placement file"
        in (answer.json()["error"])
    )
    assert _everything_in(tmp_path) == before


def framed(folder: Path) -> None:
    """`framed.gds`: two couplers and a frame on 99/0 and a label that the top cell holds."""
    top = gf.Component()
    top.add_ref(gf.get_component("mmi2x2"), name="a")
    top.add_ref(gf.get_component("mmi2x2"), name="b").movex(200)
    top.add_polygon([(-60, -60), (260, -60), (260, 60), (-60, 60)], layer=(99, 0))
    top.add_label("MY CHIP", position=(0, 50), layer=(66, 0))
    top.write_gds(folder / "framed.gds")
    (folder / "framed.cir").write_text(
        ".subckt mmi o1 o2 o3 o4\n.ends\n.subckt top i1 i2 o1 o2\n"
        "Xa i1 i2 n3 n4 mmi\nXb n3 n4 o1 o2 mmi\n.ends\n",
        encoding="utf-8",
    )


def frame_of(gds_file: Path) -> tuple[float, float, float, float]:
    """Left, bottom, right and top in um of what the top cell of `gds_file` draws on 99/0."""
    layout = kdb.Layout()
    layout.read(str(gds_file))
    box = kdb.Region(layout.top_cell().shapes(layout.layer(99, 0))).bbox()
    return tuple(
        round(value * layout.dbu, 3) for value in (box.left, box.bottom, box.right, box.top)
    )


def test_a_gds_whose_top_cell_draws_shapes_of_its_own_is_changed_and_saved_with_them(
    page, tmp_path
) -> None:
    """The frame is one more instance of the page and no component: it is not refused, a
    component is moved and the frame stays; the label is said as not kept."""
    framed(tmp_path)

    loaded = page.post("/api/circuit", json={"path": "framed.gds"})

    assert loaded.status_code == 200, loaded.text
    assert loaded.json()["placing"] == {
        "save_as": "framed_2",
        "refused": "",
        "not_turned": {},
        "whole": True,
    }
    kinds = loaded.json()["circuit"]["kinds"]
    assert sorted(
        (kind["named"].split("_gds_")[0], kind["component"]) for kind in kinds.values()
    ) == [
        ("mmi2x2", True),
        ("top_cell_shapes", False),
    ]
    answer = page.post("/api/changes", json={"name": "framed_2", "moves": {"a": [5, 0]}})
    assert answer.status_code == 200, answer.text
    (not_kept,) = answer.json()["not_kept"]
    assert not_kept.startswith("The top cell of 'framed.gds' holds 1 text(s). The reader of")
    assert frame_of(tmp_path / "framed_2.gds") == frame_of(tmp_path / "framed.gds")
    assert frame_of(tmp_path / "framed_2.gds") == (-60.0, -60.0, 260.0, 60.0)
    again = page.get("/api/circuit").json()
    assert {i["name"]: i["x"] for i in again["circuit"]["instances"]}["a"] == 5.0
    assert again["not_kept"] == []


def test_the_frame_of_a_gds_is_moved_and_removed_on_the_page_and_not_copied(page, tmp_path) -> None:
    framed(tmp_path)
    page.post("/api/circuit", json={"path": "framed.gds"})
    frame = "shapes_of_the_top_cell"
    before = _everything_in(tmp_path)

    copied = page.post(
        "/api/changes",
        json={
            "name": "copied",
            "added_instances": [
                {"name": "frame_2", "like": frame, "x": 0, "y": 0, "angle": 0, "mirror": False}
            ],
        },
    )

    assert copied.status_code == 400, copied.text
    assert copied.json()["error"].endswith(
        f"'{frame}' is what the top cell of the GDS draws itself and no component: "
        "'frame_2' cannot be a copy of it"
    )
    assert _everything_in(tmp_path) == before
    moved = page.post("/api/changes", json={"name": "moved", "moves": {frame: [10, -5]}})
    assert moved.status_code == 200, moved.text
    assert frame_of(tmp_path / "moved.gds") == (-50.0, -65.0, 270.0, 55.0)
    page.post("/api/circuit", json={"path": "framed.gds"})
    removed = page.post("/api/changes", json={"name": "removed", "removed_instances": [frame]})
    assert removed.status_code == 200, removed.text
    assert sorted(read_circuit(str(tmp_path / "removed.gds")).schematic.netlist.instances) == [
        "a",
        "b",
    ]


def test_a_public_circuit_given_as_a_gds_is_moved_rewired_and_saved_again(tmp_path: Path) -> None:
    """`benes_4x4` as the writer writes it: its tables are those the reader derives, and the
    circuit saved from it holds the move, the nets and those tables."""
    source = find_circuit("benes_4x4")
    first = tmp_path / "benes.gds"
    write_circuit(first, source.read(), flags=source.flags, settings=source.settings)
    given = read_circuit(str(first))
    net = given.schematic.nets[5]
    stood = given.schematic.placements["sw_s0_0"]

    save_changed(
        str(first),
        Changes(
            moves={"sw_s0_0": (5.0, -3.0)},
            removed_nets=(str(net.name),),
            drawn_nets=((str(net.p1), str(net.p2)),),
        ),
        tmp_path / "benes_2.gds",
    )

    read = read_circuit(str(tmp_path / "benes_2.gds"))
    kept = [(n.name, n.p1, n.p2) for n in given.schematic.nets if n.name != net.name]
    assert [(n.name, n.p1, n.p2) for n in read.schematic.nets] == [
        *kept,
        ("net_1", net.p1, net.p2),
    ]
    stands = read.schematic.placements["sw_s0_0"]
    assert (stands.x, stands.y) == (stood.x + 5.0, stood.y - 3.0)
    assert (stands.rotation, stands.mirror) == (stood.rotation, stood.mirror)
    assert read.tables.node_types == given.tables.node_types
    assert read.tables.internal_delays_um == given.tables.internal_delays_um
    again = find_circuit(str(tmp_path / "benes_2.gds"))
    assert (dict(again.flags), dict(again.settings)) == (dict(source.flags), dict(source.settings))


@pytest.mark.e2e
def test_a_circuit_changed_twice_on_the_page_is_routed_and_found_connected(
    page, tmp_path, monkeypatch
) -> None:
    """The second save is of a circuit given as a GDS. What a run routes is the saved file,
    and the check of the written layout takes that file as the circuit."""
    from photonic_router import cli
    from photonic_router.__main__ import main as command

    page.post("/api/circuit", json={"path": "mine.py"})
    first = page.post(
        "/api/changes",
        json={"name": "one", "removed_nets": ["n0"], "drawn_nets": [["a,o2", "b,o1"]]},
    )
    assert first.status_code == 200, first.text
    second = page.post("/api/changes", json={"name": "two", "moves": {"b": [5, -10]}})
    assert second.status_code == 200, second.text
    assert _nets(second) == [("net_1", "a,o2", "b,o1")]

    cli.main([str(tmp_path / "two.gds"), "--electrical-routing", "false"])

    (routed,) = tmp_path.rglob("routed_two.gds")
    with pytest.raises(SystemExit) as ended:
        command(["connectivity", str(tmp_path / "two.gds"), str(routed)])
    assert ended.value.code == 0


_NOT_KEPT = (
    "The schematic names 2 port(s) of the circuit as a whole (in, out). The written form of a "
    "circuit has no place for them: the circuit that was written has none. The router reads "
    "no such port."
)

_WITH_PORTS = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=120, y=60))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    schematic.netlist.ports = {"in": "a,o1", "out": "b,o2"}
    return schematic
"""


def test_a_save_says_which_ports_of_the_circuit_as_a_whole_the_file_does_not_keep(
    page, tmp_path
) -> None:
    Path("ported.py").write_text(_WITH_PORTS)
    page.post("/api/circuit", json={"path": "ported.py"})

    answer = page.post("/api/changes", json={"name": "ported_2", "removed_nets": ["n0"]})

    assert answer.status_code == 200, answer.text
    assert answer.json()["not_kept"] == [_NOT_KEPT]
    assert read_circuit(str(tmp_path / "ported_2.gds")).schematic.netlist.ports == {}
    # what was loaded then has none, and a circuit without such ports loses nothing
    assert page.get("/api/circuit").json()["not_kept"] == []
    again = page.post("/api/changes", json={"name": "ported_3", "drawn_nets": [["a,o2", "b,o1"]]})
    assert again.status_code == 200, again.text
    assert again.json()["not_kept"] == []

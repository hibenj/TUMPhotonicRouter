"""Nets drawn and removed on the page, as the server does it: the changes become a whole circuit.

The page sends the nets it removed and drew, with the moves; the server
applies them to the schematic of the loaded circuit and has the writer
write the GDS, its netlist and its `.toml` (note 0014, slice 2). The
loaded circuit is never written, and no file is written over.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router.benchmark_metadata import DeclaredTables
from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.circuits.gds_writer import along_the_light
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
    assert "the router joins optical ports" in answer.json()["error"]
    assert "h,l_e1" in answer.json()["error"]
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
        {"name": "other"},
        {"name": "other", "moves": {"b": [5, -10]}},
        {"name": "other", "removed_nets": [], "drawn_nets": []},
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
    assert "places alone are saved as a placement" in answer.json()["error"]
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


def test_a_circuit_given_as_a_gds_is_not_changed_here(page, tmp_path) -> None:
    """What the page saved whole is a GDS: until its instances can be moved (note 0014,
    slice 4) it is changed from the circuit it was made from."""
    page.post("/api/circuit", json={"path": "mine.py"})
    assert (
        page.post("/api/changes", json={"name": "whole", "drawn_nets": [_FREE]}).status_code == 200
    )
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "again", "removed_nets": ["net_1"]})

    assert answer.status_code == 400, answer.text
    assert (
        "The instances of a circuit given as a GDS cannot be moved here" in answer.json()["error"]
    )
    assert _everything_in(tmp_path) == before

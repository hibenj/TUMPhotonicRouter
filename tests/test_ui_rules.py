"""The rules of a change that the page checks before a save are said once, by the server.

The page repeated four sentences of the server and its pattern of a name
(issue 42). Now the server sends them with every loaded circuit and
refuses with the same functions; the browser tests hold what the page
says, and these hold that the two are one text.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router.circuits import CircuitError
from photonic_router.ui import changes, placing, rules

from tests import test_ui_server as server_tests
from tests.test_ui_changes import _everything_in

session = server_tests.session
page = server_tests.page

_TAPERED = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("b", straight, Placement(x=0, y=100))
    schematic.add_instance("t", Instance(component="taper", settings={"width2": 3.0}), Placement(x=120, y=60))
    schematic.add_net(Net(p1="a,o2", p2="t,o1", name="n0"))
    return schematic
"""

_WHY = (
    "the router joins optical ports 0.5 um wide on layer 1/0 and no others, and this is 3 um "
    "on layer 1/0"
)


def test_the_page_is_sent_the_pattern_of_a_name_and_the_four_sentences(page) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    sent = page.get("/api/circuit").json()["rules"]

    assert sent == rules.for_the_page()
    assert sent == {
        "name": "[A-Za-z0-9_]+",
        "not_of_a_name": "[^A-Za-z0-9_]",
        "no_name_of_an_instance": "'{name}' names no instance: give a name of letters, digits "
        "and '_'",
        "instance_is_there": "the circuit has an instance '{taken}' already; a netlist does "
        "not tell capitals apart",
        "port_has_a_net": "'{end}' is an end of the net '{net}' already; a port has one net",
        "no_net_ends_at": "no net ends at '{end}': {why}",
    }


def _added(name: str) -> dict[str, object]:
    return {"name": name, "like": "a", "x": 300.0, "y": 0.0, "angle": 0.0, "mirror": False}


@pytest.mark.parametrize(
    ("change", "sentence"),
    [
        ({"added_instances": [_added("my new")]}, rules.no_name_of_an_instance("my new")),
        ({"added_instances": [_added("B")]}, rules.instance_is_there("b")),
        ({"drawn_nets": [["b,o1", "a,o2"]]}, rules.port_has_a_net("a,o2", "n0")),
        ({"drawn_nets": [["b,o1", "t,o2"]]}, rules.no_net_ends_at("t,o2", _WHY)),
    ],
)
def test_the_server_refuses_a_change_with_the_sentence_it_sent_the_page(
    page, tmp_path, change, sentence
) -> None:
    """What the page fills into a sentence of `rules` is what the server says of the same
    change, should it be sent all the same; and nothing is written."""
    Path("tapered.py").write_text(_TAPERED)
    page.post("/api/circuit", json={"path": "tapered.py"})
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "changed", **change})

    assert answer.status_code == 400, answer.text
    assert answer.json()["error"] == sentence
    assert _everything_in(tmp_path) == before


def test_a_sentence_for_the_page_is_the_sentence_of_the_server_with_its_keys() -> None:
    sent = rules.for_the_page()
    filled = {
        "no_name_of_an_instance": (rules.no_name_of_an_instance("x y"), {"name": "x y"}),
        "instance_is_there": (rules.instance_is_there("a"), {"taken": "a"}),
        "port_has_a_net": (rules.port_has_a_net("a,o1", "n0"), {"end": "a,o1", "net": "n0"}),
        "no_net_ends_at": (rules.no_net_ends_at("t,o2", _WHY), {"end": "t,o2", "why": _WHY}),
    }
    assert set(filled) == set(sent) - {"name", "not_of_a_name"}
    for key, (sentence, about) in filled.items():
        assert str(sent[key]).format(**about) == sentence


@pytest.mark.parametrize(
    ("name", "is_one"),
    [("mine_2", True), ("A9", True), ("", False), ("a b", False), ("a,o1", False), ("ä", False)],
)
def test_one_pattern_says_what_a_name_is_for_an_instance_a_circuit_and_a_placement(
    tmp_path, name, is_one
) -> None:
    assert bool(rules.NAME.fullmatch(name)) is is_one
    if is_one:
        assert changes.circuit_file_named(name, tmp_path) == tmp_path / f"{name}.gds"
        assert placing.file_named(name, tmp_path) == tmp_path / f"{name}.toml"
    else:
        with pytest.raises(CircuitError):
            changes.circuit_file_named(name, tmp_path)
        with pytest.raises(CircuitError):
            placing.file_named(name, tmp_path)

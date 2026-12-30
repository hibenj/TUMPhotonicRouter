"""Instances added and removed on the page, as the server does it (note 0014, slice 3).

The page sends the instances it removed (by name) and added (a name,
the instance of the loaded circuit it is a copy of, and where it is
drawn); the server applies them to the schematic of the loaded circuit
and has the writer write the whole circuit. A removed instance takes
its nets with it; the nets that stay keep their order.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router.circuits import CircuitError, find_circuit, read_circuit
from photonic_router.ui.changes import Added, Changes, changed_circuit
from photonic_router.ui.placing import Turn

from tests import test_ui_server as server_tests
from tests.test_ui_changes import _everything_in, _files_of, _nets

session = server_tests.session
page = server_tests.page

#: `a` to `h` to `c` to `d`; `e` stands alone. `a` is where the light comes in.
_CHAIN = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic

NODE_TYPES = {"a": "input", "d": "output"}
INTERNAL_DELAYS_UM = {"h": 320.0}


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    schematic.add_instance("a", straight, Placement(x=0, y=0))
    schematic.add_instance("h", Instance(component="straight_heater_metal"), Placement(x=120, y=60))
    schematic.add_instance("c", straight, Placement(x=600, y=0))
    schematic.add_instance("d", straight, Placement(x=800, y=100))
    schematic.add_instance("e", straight, Placement(x=0, y=300))
    schematic.add_net(Net(p1="a,o2", p2="h,o1", name="first"))
    schematic.add_net(Net(p1="h,o2", p2="c,o1", name="second"))
    schematic.add_net(Net(p1="c,o2", p2="d,o1", name="third"))
    return schematic
"""


def _added(name: str, like: str, x: float, y: float, angle: float = 0.0, mirror: bool = False):
    return {"name": name, "like": like, "x": x, "y": y, "angle": angle, "mirror": mirror}


def _instances(answer) -> dict[str, dict]:
    return {entry["name"]: entry for entry in answer.json()["circuit"]["instances"]}


@pytest.fixture
def chain(page):
    Path("chain.py").write_text(_CHAIN)
    answer = page.post("/api/circuit", json={"path": "chain.py"})
    assert answer.status_code == 200, answer.text
    return answer


# --- an instance is added -------------------------------------------------


def test_an_added_instance_is_a_copy_of_one_of_the_circuit_where_the_page_drew_it(
    page, chain, tmp_path
) -> None:
    before = _instances(chain)
    as_it_was = Path("chain.py").read_bytes()

    answer = page.post(
        "/api/changes", json={"name": "more", "added_instances": [_added("h_2", "h", 150, -200)]}
    )

    assert answer.status_code == 200, answer.text
    after = _instances(answer)
    assert sorted(after) == ["a", "c", "d", "e", "h", "h_2"]
    assert after["h_2"]["kind"] == after["h"]["kind"]
    assert (after["h_2"]["x"], after["h_2"]["y"]) == (150, -200)
    assert (after["h_2"]["angle"], after["h_2"]["mirror"]) == (0, False)
    # the others stand where they stood, and the nets are those of the circuit
    for name, entry in before.items():
        assert (after[name]["x"], after[name]["y"]) == (entry["x"], entry["y"])
    assert _nets(answer) == _nets(chain)
    assert Path("chain.py").read_bytes() == as_it_was
    assert _files_of(tmp_path) == ["chain.py", "mine.py", "more.cir", "more.gds", "more.toml"]


@pytest.mark.parametrize(
    ("angle", "mirror"),
    [(90.0, False), (180.0, False), (270.0, False), (0.0, True), (90.0, True), (180.0, True)],
)
def test_an_added_instance_stands_turned_and_mirrored_as_the_page_drew_it(
    page, chain, angle, mirror
) -> None:
    answer = page.post(
        "/api/changes",
        json={"name": "more", "added_instances": [_added("new", "h", 40.5, 700.25, angle, mirror)]},
    )

    assert answer.status_code == 200, answer.text
    new = _instances(answer)["new"]
    assert (new["x"], new["y"], new["angle"], new["mirror"]) == (40.5, 700.25, angle, mirror)


def test_a_net_is_drawn_to_an_added_instance_and_comes_last(page, chain) -> None:
    answer = page.post(
        "/api/changes",
        json={
            "name": "more",
            "added_instances": [_added("f", "c", 1000, 100)],
            # given against the light: a straight is left by `o2`
            "drawn_nets": [["f,o1", "e,o2"]],
        },
    )

    assert answer.status_code == 200, answer.text
    assert _nets(answer) == [*_nets(chain), ("net_1", "e,o2", "f,o1")]


def test_an_added_instance_has_what_the_tables_say_of_the_one_it_copies(page, chain) -> None:
    answer = page.post(
        "/api/changes",
        json={
            "name": "more",
            "added_instances": [
                _added("a_2", "a", 0, -100),
                _added("h_2", "h", 120, -100),
                _added("a_3", "a", 0, -200),
            ],
            # the last: only that `a_3` is an input says which way the light goes
            "drawn_nets": [["h_2,o1", "a_2,o2"], ["h_2,o2", "e,o1"], ["e,o2", "a_3,o1"]],
        },
    )

    assert answer.status_code == 200, answer.text
    # an input is where the light comes from, whichever end was pressed first
    assert _nets(answer)[-3:] == [
        ("net_1", "a_2,o2", "h_2,o1"),
        ("net_2", "h_2,o2", "e,o1"),
        ("net_3", "a_3,o1", "e,o2"),
    ]
    read = read_circuit("more.gds")
    assert read.tables.node_types["a_2"] == read.tables.node_types["a"] == "input"
    assert read.tables.internal_delays_um["h_2"] == read.tables.internal_delays_um["h"] == 320.0


def test_two_instances_are_added_in_one_save(page, chain) -> None:
    answer = page.post(
        "/api/changes",
        json={
            "name": "more",
            "added_instances": [_added("x1", "a", 0, 500), _added("x2", "x1", 0, 600)],
        },
    )

    # a copy is of an instance of the loaded circuit, not of one added with it
    assert answer.status_code == 400, answer.text
    assert answer.json()["error"] == (
        "the circuit has no instance 'x1', which 'x2' was to be a copy of"
    )

    answer = page.post(
        "/api/changes",
        json={
            "name": "more",
            "added_instances": [_added("x1", "a", 0, 500), _added("x2", "a", 0, 600)],
        },
    )
    assert answer.status_code == 200, answer.text
    assert sorted(_instances(answer)) == ["a", "c", "d", "e", "h", "x1", "x2"]


# --- an instance is removed -----------------------------------------------


def test_a_removed_instance_takes_its_nets_and_the_others_keep_their_order(
    page, chain, tmp_path
) -> None:
    answer = page.post("/api/changes", json={"name": "less", "removed_instances": ["c"]})

    assert answer.status_code == 200, answer.text
    assert sorted(_instances(answer)) == ["a", "d", "e", "h"]
    assert _nets(answer) == [("first", "a,o2", "h,o1")]


def test_the_nets_that_stay_keep_the_order_they_were_loaded_in() -> None:
    loaded = find_circuit("benes_4x4").read()
    order = [str(net.name) for net in loaded.schematic.nets]

    changed = changed_circuit("benes_4x4", Changes(removed_instances=("sw_s1_0",)), "less")

    gone = {
        str(net.name)
        for net in loaded.schematic.nets
        if "sw_s1_0" in (net.p1.split(",")[0], net.p2.split(",")[0])
    }
    assert len(gone) == 4
    assert [str(net.name) for net in changed.schematic.nets] == [
        name for name in order if name not in gone
    ]
    assert "sw_s1_0" not in changed.schematic.netlist.instances
    assert "sw_s1_0" not in changed.schematic.placements
    assert "sw_s1_0" not in changed.tables.node_types
    assert "sw_s1_0" not in changed.tables.internal_delays_um
    # the loaded circuit is as it was
    again = find_circuit("benes_4x4").read()
    assert [str(net.name) for net in again.schematic.nets] == order
    assert "sw_s1_0" in again.tables.internal_delays_um


def test_an_instance_without_a_net_is_removed_alone(page, chain) -> None:
    answer = page.post("/api/changes", json={"name": "less", "removed_instances": ["e"]})

    assert answer.status_code == 200, answer.text
    assert sorted(_instances(answer)) == ["a", "c", "d", "h"]
    assert _nets(answer) == _nets(chain)


def test_a_net_removed_by_name_and_its_instance_removed_with_it_are_one_save(page, chain) -> None:
    """The page sends a net the user removed first and then the instance it ended at."""
    answer = page.post(
        "/api/changes",
        json={"name": "less", "removed_nets": ["second"], "removed_instances": ["h"]},
    )

    assert answer.status_code == 200, answer.text
    assert _nets(answer) == [("third", "c,o2", "d,o1")]


def test_the_name_of_a_removed_instance_is_free_for_an_added_one(page, chain) -> None:
    answer = page.post(
        "/api/changes",
        json={
            "name": "other",
            "removed_instances": ["h"],
            "added_instances": [_added("h", "a", 120, 60)],
            "drawn_nets": [["a,o2", "h,o1"]],
        },
    )

    assert answer.status_code == 200, answer.text
    after = _instances(answer)
    assert after["h"]["kind"] == after["a"]["kind"]
    assert _nets(answer) == [("third", "c,o2", "d,o1"), ("net_1", "a,o2", "h,o1")]


def test_a_port_a_removed_instance_leaves_free_takes_a_drawn_net(page, chain) -> None:
    answer = page.post(
        "/api/changes",
        json={"name": "short", "removed_instances": ["h"], "drawn_nets": [["c,o1", "a,o2"]]},
    )

    assert answer.status_code == 200, answer.text
    assert _nets(answer) == [("third", "c,o2", "d,o1"), ("net_1", "a,o2", "c,o1")]


# --- what is refused ------------------------------------------------------


@pytest.mark.parametrize(
    ("changes", "sentence"),
    [
        ({"removed_instances": ["z"]}, "the circuit has no instance 'z'"),
        ({"removed_instances": ["c", "c"]}, "the circuit has no instance 'c'"),
        (
            {"added_instances": [_added("n", "z", 0, 0)]},
            "the circuit has no instance 'z', which 'n' was to be a copy of",
        ),
        (
            {"added_instances": [_added("A", "a", 0, 500)]},
            "the circuit has an instance 'a' already; a netlist does not tell capitals apart",
        ),
        (
            {"added_instances": [_added("n", "a", 0, 500), _added("N", "a", 0, 600)]},
            "the circuit has an instance 'n' already; a netlist does not tell capitals apart",
        ),
        (
            {"added_instances": [_added("", "a", 0, 500)]},
            "'' names no instance: give a name of letters, digits and '_'",
        ),
        (
            {"added_instances": [_added("n,o1", "a", 0, 500)]},
            "'n,o1' names no instance: give a name of letters, digits and '_'",
        ),
        (
            {"added_instances": [_added("my new", "a", 0, 500)]},
            "'my new' names no instance: give a name of letters, digits and '_'",
        ),
        (
            {"removed_instances": ["h"], "drawn_nets": [["h,o2", "e,o1"]]},
            "the circuit has no instance 'h'",
        ),
        (
            {"removed_instances": ["h"], "removed_nets": ["first", "first"]},
            "the circuit has no net 'first'",
        ),
    ],
)
def test_what_does_not_fit_the_circuit_is_refused_and_nothing_is_written(
    page, chain, tmp_path, changes, sentence
) -> None:
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "other", **changes})

    assert answer.status_code == 400, answer.text
    assert answer.json()["error"] == sentence
    assert _everything_in(tmp_path) == before
    assert page.get("/api/circuit").json()["source"] == "chain.py"


@pytest.mark.parametrize(
    "added",
    [
        "a",
        [["n", "a", 0, 0, 0, False]],
        [{"name": "n", "like": "a", "x": 0, "y": 0, "angle": 0}],
        [{**_added("n", "a", 0, 0), "settings": {}}],
        [{**_added("n", "a", 0, 0), "x": "0"}],
        [{**_added("n", "a", 0, 0), "y": float("inf")}],
        [{**_added("n", "a", 0, 0), "angle": None}],
        [{**_added("n", "a", 0, 0), "mirror": 1}],
        [{**_added("n", "a", 0, 0), "name": 7}],
        [{**_added("n", "a", 0, 0), "like": None}],
    ],
)
def test_an_added_instance_not_of_the_form_is_a_request_that_is_refused(
    page, chain, tmp_path, added
) -> None:
    before = _everything_in(tmp_path)

    answer = page.post(
        "/api/changes",
        content=__import__("json").dumps({"name": "other", "added_instances": added}),
        headers={"Content-Type": "application/json"},
    )

    assert answer.status_code == 400, answer.text
    assert (
        "`added_instances` (each with `name`, `like` or `kind`, `x`, `y`, `angle` and `mirror`)"
        in (answer.json()["error"])
    )
    assert _everything_in(tmp_path) == before


@pytest.mark.parametrize("removed", ["c", [1], [["c"]], {"c": True}])
def test_removed_instances_not_of_the_form_are_a_request_that_is_refused(
    page, chain, tmp_path, removed
) -> None:
    answer = page.post("/api/changes", json={"name": "other", "removed_instances": removed})

    assert answer.status_code == 400, answer.text
    assert "`removed_instances` (names of instances)" in answer.json()["error"]
    assert _files_of(tmp_path) == ["chain.py", "mine.py"]


# --- the changes as a circuit ---------------------------------------------


def test_the_tables_of_the_loaded_circuit_are_not_written_into() -> None:
    at = Turn(x=0.0, y=900.0, angle=0.0, mirror=False, cell_left=0.0)
    changes = Changes(added=(Added("in_9", "in_1", at),), removed_instances=("in_0",))

    changed = changed_circuit("benes_4x4", changes, "more")

    assert changed.tables.node_types["in_9"] == "input"
    assert changed.tables.internal_delays_um["in_9"] == 0.0
    assert "in_0" not in changed.tables.node_types
    loaded = find_circuit("benes_4x4").read()
    assert "in_9" not in loaded.tables.node_types
    assert "in_0" in loaded.tables.node_types
    assert "in_9" not in loaded.schematic.netlist.instances
    assert changes.of_the_circuit


def test_a_copy_does_not_share_its_settings_with_the_one_it_copies() -> None:
    at = Turn(x=0.0, y=900.0, angle=0.0, mirror=False, cell_left=0.0)

    changed = changed_circuit("benes_4x4", Changes(added=(Added("in_9", "in_1", at),)), "more")

    copy, like = (changed.schematic.netlist.instances[name] for name in ("in_9", "in_1"))
    assert copy == like
    assert copy is not like
    assert copy.settings is not like.settings


def test_an_instance_alone_makes_the_circuit_another_one() -> None:
    at = Turn(x=0.0, y=0.0, angle=0.0, mirror=False, cell_left=0.0)

    assert Changes(removed_instances=("a",)).of_the_circuit
    assert Changes(added=(Added("n", "a", at),)).of_the_circuit
    assert not Changes(moves={"a": (1.0, 0.0)}).of_the_circuit
    with pytest.raises(CircuitError, match="no net and no instance was added or removed"):
        changed_circuit("benes_4x4", Changes(moves={"in_0": (1.0, 0.0)}), "moved")

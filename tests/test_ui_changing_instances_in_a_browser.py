"""Adding and removing components on the page, in a browser: add, move, wire, remove, undo, save.

The page is played by a script of the test (`played` of the page's own
browser tests): it uses the controls as a user does and reports what
the page then holds and says. What is saved is read again by the
reader, without the page.
"""

from __future__ import annotations

from pathlib import Path

from photonic_router.circuits import read_circuit

from tests import test_ui_page_in_a_browser as browser
from tests.test_ui_drawing_nets_in_a_browser import _NETS

pytestmark = browser.pytestmark

session = browser.session
served = browser.served
played = browser.played

#: `add(name)` adds a component of the chosen kind, under `name` when one is given;
#: `state()` is what the page holds and says of its instances and nets.
_INSTANCES = (
    _NETS
    + """
const add = (name) => {
  if (name !== undefined) { $("add-name").value = name; $("add-name").dispatchEvent(new Event("input")); }
  $("add").click();
};
const state = () => Object.assign(now(), {
  instances: circuit.instances.map((instance) => instance.name), proposed: $("add-name").value,
  kinds: [...$("add-kind").options].map((option) => [option.textContent, option.value]),
  shown: [...$("instances").children].map((li) => li.textContent),
  remove_instance: [!$("remove-instance").disabled, $("remove-instance").textContent, $("remove-instance").title],
  add: !$("add").disabled, moving: $("move").checked,
});
"""
)


def test_a_component_is_added_wired_removed_with_its_nets_and_all_is_taken_back(
    session, served, played
):
    said = played(
        served,
        _INSTANCES
        + """
        said.loaded = state();
        const middle = [view.x, view.y];
        add();
        said.added = state();
        said.at = [placeOf("straight_1"), circuit.instanceOf["straight_1"].box, middle];
        dragBy("straight_1", 40, 30);
        said.moved = [placeOf("straight_1"), moves.length];
        key("r");
        said.turned = circuit.instanceOf["straight_1"].angle;
        $("draw-nets").click();
        pressOn("b,o2"); pressOn("straight_1,o1");
        said.wired = state();
        pick({what: "instance", name: "b"}, true);
        said.before_removing = state().remove_instance;
        $("remove-instance").click();
        said.removed = state();
        key("z", {ctrlKey: true});
        said.back = state();
        pick({what: "instance", name: "straight_1"}, true);
        said.before_removing_the_added = state().remove_instance;
        key("Delete");
        said.added_removed = state();
        for (let i = 0; i < 20 && moves.length; i++) $("undo").click();
        said.undone = state();
        """,
    )

    loaded = said["loaded"]
    assert loaded["instances"] == ["a", "b"] and loaded["kinds"] == [["straight", "a"]]
    assert loaded["proposed"] == "straight_1" and loaded["add"] is True
    assert loaded["remove_instance"][:2] == [False, "Remove component"]
    added = said["added"]
    assert added["instances"] == ["a", "b", "straight_1"]
    assert added["shown"] == ["astraight", "bstraight", "straight_1straight"]
    assert added["picked"] == {"what": "instance", "name": "straight_1"} and added["moving"] is True
    assert added["counts"] == "3 instances, 1 nets" and added["steps"] == 1
    assert added["save"] == "Save circuit as" and "1 instance added and not saved." in added["note"]
    assert added["buttons"]["save"] is True and added["buttons"]["route"] is False
    assert added["proposed"] == "straight_2"
    # the middle of its box is at the middle of the view, to the micrometre a move steps by
    (x, y), box, middle = said["at"]
    assert x == round(x) and y == round(y)
    assert abs((box[0] + box[2]) / 2 - middle[0]) <= 0.5
    assert abs((box[1] + box[3]) / 2 - middle[1]) <= 0.5
    assert said["moved"] == [[x + 40, y + 30], 2]
    assert said["turned"] == 90
    wired = said["wired"]
    assert wired["nets"] == [["n0", "a,o2", "b,o1"], ["net_1", "b,o2", "straight_1,o1"]]
    assert "1 net drawn, 1 instance added and not saved." in wired["note"]
    # how many nets go with a component is said before it is removed
    assert said["before_removing"] == [
        True,
        "Remove with 2 nets",
        "Remove 'b' and the 2 nets that end at it (Delete)",
    ]
    removed = said["removed"]
    assert removed["instances"] == ["a", "straight_1"] and removed["nets"] == []
    # what went with it is said, above what is not saved
    assert removed["note"] == (
        "'b' was removed with 2 nets: n0, net_1. Undo takes it back."
        "1 instance added, 1 instance removed and not saved. A run routes what is saved: save "
        "the circuit to route it. It is saved whole, under a name of its own: <name>.gds, "
        "<name>.cir and <name>.toml in the directory the server was started in. The loaded "
        "circuit stays as it is."
    )
    assert removed["counts"] == "2 instances, 0 nets" and removed["picked"] is None
    assert removed["steps"] == wired["steps"] + 1
    # one step takes the component and its nets back, each net where it was
    back = said["back"]
    assert back["instances"] == ["a", "b", "straight_1"] and back["nets"] == wired["nets"]
    assert back["steps"] == wired["steps"]
    assert said["before_removing_the_added"] == [
        True,
        "Remove with 1 net",
        "Remove 'straight_1' and the net that ends at it (Delete)",
    ]
    gone = said["added_removed"]
    assert gone["instances"] == ["a", "b"] and gone["nets"] == [["n0", "a,o2", "b,o1"]]
    # nothing is to be saved: what was added is gone again
    assert gone["save"] == "Save as" and gone["buttons"]["save"] is False
    assert gone["buttons"]["route"] is True
    undone = said["undone"]
    assert undone["instances"] == ["a", "b"] and undone["nets"] == loaded["nets"]
    assert undone["steps"] == 0 and undone["proposed"] == "straight_1"
    assert undone["shown"] == loaded["shown"]


def test_the_name_of_an_added_component_is_checked_at_once_and_a_freed_name_is_taken(
    session, served, played
):
    said = played(
        served,
        _INSTANCES
        + """
        add("A");
        said.taken = state();
        add("my new");
        said.no_word = state();
        add("b,o1");
        said.with_a_comma = state();
        add("");
        said.empty = state();
        pick({what: "instance", name: "b"}, true);
        key("Delete");
        said.only_removed = state();
        add("b");
        said.freed = state();
        said.sent = {moves: movesToSave(), turns: turnsToSave()};
        add();
        said.next = state();
        """,
    )

    for name in ("taken", "no_word", "with_a_comma", "empty"):
        assert said[name]["instances"] == ["a", "b"] and said[name]["steps"] == 0
    assert said["taken"]["note"] == (
        "The circuit has an instance 'a' already; a netlist does not tell capitals apart."
    )
    assert said["no_word"]["note"] == (
        "'my new' names no instance: give a name of letters, digits and '_'."
    )
    assert said["with_a_comma"]["note"] == (
        "'b,o1' names no instance: give a name of letters, digits and '_'."
    )
    assert said["empty"]["note"] == "'' names no instance: give a name of letters, digits and '_'."
    # what the user typed stays in the field until a component is added under it
    assert said["empty"]["proposed"] == ""
    freed = said["freed"]
    # a component removed is a circuit to save, by itself
    only_removed = said["only_removed"]
    assert only_removed["save"] == "Save circuit as" and only_removed["buttons"]["save"] is True
    assert only_removed["buttons"]["route"] is False
    assert freed["instances"] == ["a", "b"] and freed["nets"] == []
    assert "1 instance added, 1 instance removed and not saved." in freed["note"]
    # the added one is sent where it stands, not as a move of the one whose name it took
    assert said["sent"] == {"moves": {}, "turns": {}}
    assert freed["proposed"] == "straight_1"
    assert said["next"]["instances"] == ["a", "b", "straight_1"]
    assert said["next"]["proposed"] == "straight_2"


def test_a_circuit_with_a_component_added_and_one_removed_is_saved_whole_and_loaded(
    session, served, played, tmp_path
):
    circuit_as_it_was = Path("mine.py").read_bytes()

    said = played(
        served,
        _INSTANCES
        + """
        add("c");
        dragBy("c", 200, 0);
        key("m");
        const c = circuit.instanceOf["c"];
        said.c = [c.x, c.y, c.angle, c.mirror];
        $("draw-nets").click();
        pressOn("c,o1"); pressOn("b,o2");
        pick({what: "instance", name: "a"}, true);
        $("remove-instance").click();
        said.before = state();
        $("save-name").value = "mine_3";
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        said.saved = state();
        const again = circuit.instanceOf["c"];
        said.c_loaded = again && [again.x, again.y, again.angle, again.mirror];
        said.path = $("path").value;
        """,
    )

    assert said["before"]["instances"] == ["b", "c"]
    assert said["before"]["nets"] == [["net_1", "c,o1", "b,o2"]]
    assert (
        "1 net drawn, 1 instance added, 1 instance removed and not saved."
        in (said["before"]["note"])
    )
    saved = said["saved"]
    assert saved["instances"] == ["b", "c"] and saved["steps"] == 0
    # the reader points the net along the light: a straight is left by `o2`
    assert saved["nets"] == [["net_1", "b,o2", "c,o1"]]
    assert "Saved as" in saved["note"] and saved["save"] == "Save as"
    assert said["c_loaded"] == said["c"]
    assert said["path"] == str(tmp_path / "mine_3.gds")
    read = read_circuit(str(tmp_path / "mine_3.gds"))
    assert sorted(read.schematic.netlist.instances) == ["b", "c"]
    assert [(net.name, net.p1, net.p2) for net in read.schematic.nets] == [
        ("net_1", "b,o2", "c,o1")
    ]
    assert Path("mine.py").read_bytes() == circuit_as_it_was

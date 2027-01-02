"""Adding and removing components on the page, in a browser: add, move, wire, remove, undo, save.

The page is played by a script of the test (`played` of the page's own
browser tests): it uses the controls as a user does and reports what
the page then holds and says. What is saved is read again by the
reader, without the page.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from photonic_router.circuits import read_circuit
from photonic_router.ui.pdk_kinds import kind_of_the_pdk, kinds_of_the_pdk

from tests import test_ui_page_in_a_browser as browser
from tests.test_ui_changes import frame_of, framed
from tests.test_ui_drawing_nets_in_a_browser import _NETS

pytestmark = browser.pytestmark

session = browser.session
served = browser.served
played = browser.played


#: `add(name)` adds a component of the chosen kind, under `name` when one is given;
#: `state()` is what the page holds and says of its instances and nets.
@pytest.fixture
def listed() -> None:
    """The kinds of the PDK are built before the browser starts.

    The server of these tests is a thread of this process, and the first listing builds
    every kind of the PDK in the layout of the process. That takes 5 s in a fresh process
    and grows with what the process holds already: 50.9 s where the whole suite reaches
    these tests, with 3,425 cells in the layout (measured on 2026-12-30). The browser is
    given 60 s, and the test ran into that limit in two runs of the whole suite out of
    three. What is tested here is the page, which
    asks, says that it waits and shows what it is sent; how long gdsfactory builds beside
    the cells of 2,700 tests is not. The process keeps the listing, so the page of the test
    is answered at once.
    """
    kinds_of_the_pdk()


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


def test_a_component_of_a_kind_of_the_pdk_is_added_wired_and_saved(
    session, served, played, tmp_path, listed
):
    said = played(
        served,
        _INSTANCES
        + """
        const pdk = () => [...$("add-kind").options].filter((option) => option.dataset.pdk).map((option) => option.textContent);
        const choose = (name) => {
          [...$("add-kind").options].find((option) => option.dataset.pdk === name).selected = true;
          $("add-kind").dispatchEvent(new Event("change"));
        };
        said.before = {pdk: pdk(), note: $("kinds-note").textContent, groups: [...$("add-kind").children].map((group) => group.label)};
        $("add-kind").dispatchEvent(new Event("focus"));
        said.asking = $("kinds-note").textContent;
        for (let i = 0; i < 2400 && !pdkKinds; i++) await wait(25);
        const offered = pdk();
        said.offered = {n: offered.length, has: ["straight", "mmi2x2", "straight_heater_metal"].map((name) => offered.includes(name)),
                        lacks: ["pad", "circle", "bbox", "straight_all_angle"].map((name) => offered.includes(name)),
                        note: $("kinds-note").textContent, groups: [...$("add-kind").children].map((group) => group.label),
                        still: $("add-kind").selectedOptions[0].textContent};
        choose("mmi2x2");
        said.proposed = $("add-name").value;
        $("add").click();
        for (let i = 0; i < 400 && !circuit.instanceOf["mmi2x2_1"]; i++) await wait(25);
        said.added = state();
        const m = circuit.instanceOf["mmi2x2_1"];
        said.m = {component: m.component, ports: circuit.kinds[m.kind].ports.map((port) => port.name).sort(), box: circuit.kinds[m.kind].box,
                  drawn: circuit.kinds[m.kind].path instanceof Path2D && circuit.kinds[m.kind].size > 0};
        // the list made anew keeps what was chosen
        offerKinds();
        said.kept = $("add-kind").selectedOptions[0].textContent;
        said.of_the_circuit = [...$("add-kind").children[0].children].map((option) => [option.textContent, option.value]);
        dragBy("mmi2x2_1", 100, 80);
        choose("straight_heater_metal");
        $("add").click();
        for (let i = 0; i < 400 && !circuit.instanceOf["straight_heater_metal_1"]; i++) await wait(25);
        dragBy("straight_heater_metal_1", -100, -200);
        $("draw-nets").click();
        show(circuit.box);
        pressOn("straight_heater_metal_1,l_e1");
        said.electrical = now().note;
        pressOn("mmi2x2_1,o1"); pressOn("b,o2");
        pressOn("mmi2x2_1,o3"); pressOn("straight_heater_metal_1,o1");
        said.wired = state();
        $("save-name").value = "with_an_mmi";
        $("save").click();
        for (let i = 0; i < 800 && moves.length; i++) await wait(25);
        said.saved = state();
        said.kinds_after = {pdk: pdk().length, note: $("kinds-note").textContent};
        """,
    )

    # the PDK is asked when the list is first used, and the page says that it waits
    assert said["before"] == {
        "pdk": [],
        "note": "",
        "groups": ["Of this circuit, as they are in it"],
    }
    assert said["asking"].startswith("Asking the server for the kinds of the PDK.")
    offered = said["offered"]
    assert offered["has"] == [True, True, True] and offered["lacks"] == [False] * 4
    assert offered["groups"] == [
        "Of this circuit, as they are in it",
        "Of the PDK, with its settings",
    ]
    assert offered["still"] == "straight"  # what was chosen stays chosen
    # how many are left out and why is said, by the server's count
    kinds = kinds_of_the_pdk()
    assert offered["n"] == len(kinds.offered)
    assert offered["note"] == kinds.not_offered
    assert " kinds of the PDK are not offered: " in offered["note"]
    assert "have no optical port of the router's width and layer" in offered["note"]
    assert said["proposed"] == "mmi2x2_1"
    added = said["added"]
    assert added["instances"] == ["a", "b", "mmi2x2_1"]
    assert added["picked"] == {"what": "instance", "name": "mmi2x2_1"} and added["moving"] is True
    assert said["m"]["component"] == "mmi2x2" and said["m"]["ports"] == ["o1", "o2", "o3", "o4"]
    assert said["m"]["box"] == kind_of_the_pdk("mmi2x2")["box"] and said["m"]["drawn"] is True
    assert said["kept"] == "mmi2x2"
    # the added component is not offered as one of the circuit to copy: the server knows
    # the instances of the loaded circuit and no other
    assert said["of_the_circuit"] == [["straight", "a"]]
    assert said["electrical"].startswith(
        "No net ends at 'straight_heater_metal_1,l_e1': the router joins optical ports 0.5 um "
        "wide on layer 1/0 and no others, and this is a port of the type 'electrical'."
    )
    wired = said["wired"]
    assert wired["nets"][1:] == [
        ["net_1", "mmi2x2_1,o1", "b,o2"],
        ["net_2", "mmi2x2_1,o3", "straight_heater_metal_1,o1"],
    ]
    assert "2 nets drawn, 2 instances added and not saved." in wired["note"]
    saved = said["saved"]
    assert saved["steps"] == 0 and "Saved as" in saved["note"]
    assert saved["instances"] == ["a", "b", "mmi2x2_1", "straight_heater_metal_1"]
    assert saved["nets"] == [
        ["n0", "a,o2", "b,o1"],
        ["net_1", "b,o2", "mmi2x2_1,o1"],
        ["net_2", "mmi2x2_1,o3", "straight_heater_metal_1,o1"],
    ]
    # the saved circuit offers the two kinds as its own, and the PDK's are still listed. The
    # reader names a kind by the function that built it, which for the heater of the PDK is
    # the one behind it.
    assert sorted(name for name, _like in saved["kinds"][:3]) == [
        "mmi2x2",
        "straight",
        "straight_heater_metal_undercut",
    ]
    assert said["kinds_after"] == {"pdk": len(kinds.offered), "note": kinds.not_offered}
    read = read_circuit(str(tmp_path / "with_an_mmi.gds"))
    assert sorted(read.schematic.netlist.instances) == [
        "a",
        "b",
        "mmi2x2_1",
        "straight_heater_metal_1",
    ]


_TAPERED = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="straight", settings={"length": 20}), Placement(x=0, y=0))
    schematic.add_instance("t", Instance(component="taper", settings={"width2": 3.0}), Placement(x=120, y=60))
    return schematic
"""

_RULE = "the router joins optical ports 0.5 um wide on layer 1/0 and no others, and this is "


def test_a_net_at_an_optical_port_of_another_width_is_refused_when_the_port_is_pressed(
    session, served, played, tmp_path, listed
):
    """Design note 0014, section 3.3: refused at once, with the sentence the reader would give.
    The page knew the type of a port alone, so the wide end of a taper took a net that only
    the save refused: of a loaded circuit, and of a kind of the PDK."""
    Path("tapered.py").write_text(_TAPERED)

    said = played(
        served,
        _INSTANCES
        + """
        await load("tapered.py");
        for (let i = 0; i < 400 && !(circuit && circuit.name === "tapered"); i++) await wait(25);
        $("draw-nets").click();
        show(circuit.box);
        pressOn("t,o2");
        said.loaded = now();
        $("add-kind").dispatchEvent(new Event("focus"));
        for (let i = 0; i < 2400 && !pdkKinds; i++) await wait(25);
        [...$("add-kind").options].find((option) => option.dataset.pdk === "taper_w10_l100").selected = true;
        $("add-kind").dispatchEvent(new Event("change"));
        $("add").click();
        for (let i = 0; i < 400 && !circuit.instanceOf["taper_w10_l100_1"]; i++) await wait(25);
        dragBy("taper_w10_l100_1", -100, -200);
        $("draw-nets").click();
        show(circuit.box);
        pressOn("taper_w10_l100_1,o2");
        said.added = now();
        // the narrow ends are ports like any other
        pressOn("a,o2"); pressOn("t,o1");
        pressOn("a,o1"); pressOn("taper_w10_l100_1,o1");
        said.narrow = now();
        $("save-name").value = "tapered_2";
        $("save").click();
        for (let i = 0; i < 800 && moves.length; i++) await wait(25);
        said.saved = now();
        """,
    )

    loaded = said["loaded"]
    assert loaded["note"].startswith(f"No net ends at 't,o2': {_RULE}3 um on layer 1/0.")
    assert loaded["nets"] == [] and loaded["start"] is None and loaded["steps"] == 0
    added = said["added"]
    assert added["note"].startswith(
        f"No net ends at 'taper_w10_l100_1,o2': {_RULE}10 um on layer 1/0."
    )
    assert added["nets"] == [] and added["start"] is None
    assert [net[1:] for net in said["narrow"]["nets"]] == [
        ["a,o2", "t,o1"],
        ["a,o1", "taper_w10_l100_1,o1"],
    ]
    # and what the page let through is what the reader takes
    assert said["saved"]["steps"] == 0, said["saved"]["note"]
    read = read_circuit(str(tmp_path / "tapered_2.gds"))
    assert len(read.schematic.nets) == 2


def test_a_kind_a_saved_circuit_does_not_keep_is_refused_when_it_is_added(
    session, served, played, listed
):
    """`ring_single_pn` was added, wired and refused only by the save. The server tries a write
    of the one kind that is added and says the writer's sentence then."""
    said = played(
        served,
        _INSTANCES
        + """
        $("add-kind").dispatchEvent(new Event("focus"));
        for (let i = 0; i < 2400 && !pdkKinds; i++) await wait(25);
        [...$("add-kind").options].find((option) => option.dataset.pdk === "ring_single_pn").selected = true;
        $("add-kind").dispatchEvent(new Event("change"));
        $("add").click();
        for (let i = 0; i < 400 && !$("placing-note").textContent; i++) await wait(25);
        said.refused = state();
        """,
    )

    refused = said["refused"]
    assert refused["note"].startswith(
        "'ring_single_pn' is a kind of the PDK that cannot be added: a circuit with one is not "
        "saved (not written: the circuit does not come back from the files as it was given "
    )
    assert refused["instances"] == ["a", "b"] and refused["steps"] == 0


def test_a_proposed_name_has_every_sign_that_is_no_part_of_a_name_replaced(session, served, played):
    """The page has what is no part of a name from the server (`rules.not_of_a_name`). A kind
    read from a GDS may be called by a cell name with other signs in it."""
    said = played(
        served,
        _INSTANCES
        + """
        circuit.kinds[circuit.instances[0].kind].named = "bend-euler.r10 a";
        proposeName();
        said.proposed = $("add-name").value;
        said.rules = rules.not_of_a_name;
        """,
    )

    assert said["rules"] == "[^A-Za-z0-9_]"
    assert said["proposed"] == "bend_euler_r10_a_1"


def test_a_gds_with_a_frame_is_moved_and_saved_with_the_frame_and_the_frame_is_not_offered(
    session, served, played, tmp_path
):
    """What the top cell of a GDS draws itself is an instance of the page and no component:
    the circuit is changed like any other, the list beside "Add" does not hold the frame,
    the saved file draws it where it was, and the label it loses is said."""
    framed(tmp_path)

    said = played(
        served,
        _INSTANCES
        + """
        await load("framed.gds");
        for (let i = 0; i < 400 && !(circuit && circuit.name === "framed"); i++) await wait(25);
        said.loaded = Object.assign(state(), {proposed_file: $("save-name").value, note: $("placing-note").textContent});
        $("move").click();
        dragBy("a", 10, 0);
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        said.notes = [...$("placing-note").children].map((div) => [div.className, div.textContent]);
        said.saved = state();
        """,
    )

    frame = "shapes_of_the_top_cell"
    assert said["loaded"]["instances"] == ["a", "b", frame]
    assert [named for named, _first in said["loaded"]["kinds"]] == ["mmi2x2"]
    assert said["loaded"]["proposed_file"] == "framed_2"
    assert "draws shapes of its own" not in said["loaded"]["note"]
    (good, warning) = said["notes"]
    assert good[0] == "note good" and good[1].startswith(f"Saved as {tmp_path / 'framed_2.gds'}")
    assert warning[0] == "note warning"
    assert warning[1].startswith("The top cell of 'framed.gds' holds 1 text(s).")
    assert said["saved"]["instances"] == ["a", "b", frame]
    assert frame_of(tmp_path / "framed_2.gds") == frame_of(tmp_path / "framed.gds")

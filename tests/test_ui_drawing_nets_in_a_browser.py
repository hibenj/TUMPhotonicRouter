"""Drawing and removing nets on the page, in a browser: press two ports, remove, undo, save.

The page is played by a script of the test (`played` of the page's own
browser tests): it presses ports as a user does, with pointer events and
keys on the stage, and reports what the page then holds and says. What
is saved is read again by the reader, without the page.
"""

from __future__ import annotations

from pathlib import Path

from photonic_router.circuits import read_circuit

from tests import test_ui_page_in_a_browser as browser
from tests.test_ui_changes import _NOT_KEPT, _WITH_PORTS
from tests.test_ui_placing_in_a_browser import _USER

pytestmark = browser.pytestmark

session = browser.session
served = browser.served
played = browser.played

#: `pressOn(end)` presses the port `end` (`instance,port`) with the pointer; `said_now()` is
#: what the page holds and says of its nets.
_NETS = (
    _USER
    + """
const pressOn = (end) => {
  const [px, py] = pixelOf(...circuit.portAt[end]);
  pointer("pointerdown", px, py); pointer("pointerup", px, py);
};
const now = () => ({nets: circuit.nets.map((net) => [net.name, net.from, net.to]), start, picked, steps: moves.length,
                    list: [...$("nets").children].map((li) => li.textContent), counts: $("counts").textContent,
                    note: $("placing-note").textContent, save: $("save").textContent, placeholder: $("save-name").placeholder,
                    buttons: Object.assign(buttons(), {remove: !$("remove-net").disabled})});
"""
)


def test_a_net_is_drawn_between_two_ports_removed_and_taken_back(session, served, played):
    said = played(
        served,
        _NETS
        + """
        pressOn("a,o1");
        said.without_drawing = now();
        $("draw-nets").click();
        pressOn("a,o2");
        said.taken = now();
        pressOn("a,o1");
        said.begun = now();
        pressOn("a,o1");
        said.let_go = now();
        pressOn("a,o1"); key("Escape");
        said.escaped = now();
        pressOn("a,o1"); pressOn("b,o2");
        said.drawn = now();
        key("Delete");
        said.removed_again = now();
        key("z", {ctrlKey: true});
        said.back = now();
        pick({what: "net", name: "n0"}, true);
        said.picked_n0 = now().buttons;
        $("remove-net").click();
        said.both = now();
        $("undo").click(); $("undo").click();
        said.undone = now();
        """,
    )

    loaded = [["n0", "a,o2", "b,o1"]]
    # not drawing: a press on a port picks what is under it and draws nothing
    assert said["without_drawing"]["nets"] == loaded and said["without_drawing"]["start"] is None
    assert said["without_drawing"]["save"] == "Save as"
    # a port that has a net is refused at once, in the words of the server
    assert said["taken"]["start"] is None
    assert "'a,o2' is an end of the net 'n0' already; a port has one net." in said["taken"]["note"]
    assert said["begun"]["start"] == "a,o1" and "A net begins at 'a,o1'" in said["begun"]["note"]
    assert said["let_go"]["start"] is None and said["let_go"]["note"] == ""
    assert said["escaped"]["start"] is None and said["escaped"]["nets"] == loaded
    drawn = said["drawn"]
    assert drawn["nets"] == [*loaded, ["net_1", "a,o1", "b,o2"]]
    assert drawn["picked"] == {"what": "net", "name": "net_1"} and drawn["steps"] == 1
    assert drawn["list"] == ["n0a,o2 to b,o1", "net_1a,o1 and b,o2 (drawn)"]
    assert drawn["counts"] == "2 instances, 2 nets"
    assert drawn["buttons"] == {"undo": True, "save": True, "route": False, "remove": True}
    # which file the save writes is said before it is saved
    assert drawn["save"] == "Save circuit as"
    assert drawn["placeholder"] == "Save as: a name of letters, digits and _"
    assert "1 net drawn and not saved." in drawn["note"]
    assert (
        "It is saved whole, under a name of its own: <name>.gds, <name>.cir and <name>.toml"
        in (drawn["note"])
    )
    # a drawn net that is removed again leaves nothing to save, and two steps to take back
    assert said["removed_again"]["nets"] == loaded and said["removed_again"]["steps"] == 2
    assert said["removed_again"]["buttons"] == {
        "undo": True,
        "save": False,
        "route": True,
        "remove": False,
    }
    assert said["removed_again"]["save"] == "Save as" and said["removed_again"]["note"] == ""
    assert (
        said["back"]["nets"] == [*loaded, ["net_1", "a,o1", "b,o2"]] and said["back"]["steps"] == 1
    )
    assert said["picked_n0"]["remove"] is True
    assert said["both"]["nets"] == [["net_1", "a,o1", "b,o2"]]
    assert "1 net drawn, 1 net removed and not saved." in said["both"]["note"]
    assert said["both"]["counts"] == "2 instances, 1 nets"
    assert said["undone"]["nets"] == loaded and said["undone"]["steps"] == 0
    assert said["undone"]["note"] == "" and said["undone"]["save"] == "Save as"
    assert said["undone"]["placeholder"] == "Save as: a name, or a path ending in .toml"


def test_the_changed_circuit_is_saved_whole_under_a_name_and_loaded(
    session, served, played, tmp_path
):
    circuit_as_it_was = Path("mine.py").read_bytes()

    said = played(
        served,
        _NETS
        + """
        said.loaded = placeOf("b");
        $("move").click();
        dragBy("b", 10, -5);
        said.moved = now();
        $("draw-nets").click();
        said.modes = {move: $("move").checked, draw: $("draw-nets").checked};
        pressOn("a,o1"); pressOn("b,o2");
        said.drawn = now();
        $("save-name").value = "elsewhere/mine.toml";
        $("save").click();
        for (let i = 0; i < 400 && !$("placing-note").textContent.includes("names no circuit"); i++) await wait(25);
        said.refused = now();
        $("save-name").value = "mine_2";
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        await wait(300);
        said.saved = Object.assign(now(), {path: $("path").value, name: $("name").textContent, b: placeOf("b"),
                                           draw_off: $("draw-nets").disabled, move_off: $("move").disabled,
                                           proposed: $("save-name").value});
        // what was saved is a GDS: it is changed again, and every save of it is the whole circuit
        $("move").click();
        dragBy("a", -3, 2);
        said.moved_again = now();
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        await wait(300);
        said.again = Object.assign(now(), {path: $("path").value, proposed: $("save-name").value});
        """,
    )

    assert said["moved"]["save"] == "Save placement as"
    assert said["moved"]["placeholder"] == "Save as: a name, or a path ending in .toml"
    assert said["modes"] == {"move": False, "draw": True}
    assert said["drawn"]["save"] == "Save circuit as"
    assert "1 net drawn, 1 instance moved and not saved." in said["drawn"]["note"]
    # a path of a placement names no circuit: the server says so and nothing is lost
    assert "'elsewhere/mine.toml' names no circuit" in said["refused"]["note"]
    assert said["refused"]["steps"] == 2 and said["refused"]["buttons"]["save"] is True
    saved = tmp_path / "mine_2.gds"
    assert said["saved"]["path"] == str(saved) and said["saved"]["name"] == "mine_2"
    assert said["saved"]["note"] == (
        f"Saved as {saved} with its netlist and its .toml, and loaded. The circuit it was made "
        "from is as it was."
    )
    # the light leaves a straight by `o2`: the reader gave the drawn net its direction
    assert said["saved"]["nets"] == [["n0", "a,o2", "b,o1"], ["net_1", "b,o2", "a,o1"]]
    assert said["saved"]["steps"] == 0 and said["saved"]["save"] == "Save as"
    assert not said["saved"]["draw_off"] and not said["saved"]["move_off"]
    assert said["saved"]["proposed"] == "mine_3"
    # places alone, of a GDS: the whole circuit again, under the next name
    assert said["moved_again"]["save"] == "Save circuit as"
    assert "1 instance moved and not saved." in said["moved_again"]["note"]
    assert "It is saved whole, under a name of its own" in said["moved_again"]["note"]
    assert said["again"]["path"] == str(tmp_path / "mine_3.gds")
    assert said["again"]["nets"] == said["saved"]["nets"] and said["again"]["proposed"] == "mine_4"
    assert sorted(path.name for path in tmp_path.glob("mine_3.*")) == [
        "mine_3.cir",
        "mine_3.gds",
        "mine_3.toml",
    ]
    assert Path("mine.py").read_bytes() == circuit_as_it_was
    assert sorted(path.name for path in tmp_path.glob("mine_2.*")) == [
        "mine_2.cir",
        "mine_2.gds",
        "mine_2.toml",
    ]
    read = read_circuit(str(saved))
    assert [(net.name, net.p1, net.p2) for net in read.schematic.nets] == [
        ("n0", "a,o2", "b,o1"),
        ("net_1", "b,o2", "a,o1"),
    ]
    # the move went into the circuit that was saved
    x, y = said["loaded"]
    assert said["saved"]["b"] == [x + 10, y - 5]


def test_a_drawn_net_has_on_the_page_the_name_it_is_saved_under(session, served, played, tmp_path):
    """A netlist does not tell capitals apart: beside `NET_1` the first number no net has is 2.
    The page names a drawn net by the rule of the server, so the name does not change with the
    save."""
    Path("named.py").write_text(browser._CIRCUIT.replace('name="n0"', 'name="NET_1"'))

    said = played(
        served,
        _NETS
        + """
        await load("named.py");
        for (let i = 0; i < 400 && !(circuit && circuit.name === "named"); i++) await wait(25);
        $("draw-nets").click();
        pressOn("a,o1"); pressOn("b,o2");
        said.drawn = now().nets.map((net) => net[0]);
        $("save-name").value = "named_2";
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        await wait(300);
        said.saved = now().nets.map((net) => net[0]);
        said.note = $("placing-note").textContent;
        """,
    )

    assert said["drawn"] == ["NET_1", "net_2"]
    assert said["saved"] == ["NET_1", "net_2"], said["note"]
    assert (tmp_path / "named_2.gds").is_file()


def test_what_the_saved_file_does_not_keep_is_said_with_the_save(session, served, played, tmp_path):
    Path("ported.py").write_text(_WITH_PORTS)

    said = played(
        served,
        _NETS
        + """
        await load("ported.py");
        for (let i = 0; i < 400 && !(circuit && circuit.name === "ported"); i++) await wait(25);
        pick({what: "net", name: "n0"}, true);
        $("remove-net").click();
        $("save-name").value = "ported_2";
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        said.notes = [...$("placing-note").children].map((div) => [div.className, div.textContent]);
        """,
    )

    saved = tmp_path / "ported_2.gds"
    good = (
        f"Saved as {saved} with its netlist and its .toml, and loaded. The circuit it was made "
        "from is as it was."
    )
    assert said["notes"] == [["note good", good], ["note warning", _NOT_KEPT]]


def test_a_net_drawn_against_the_light_is_shown_as_drawn_until_it_is_saved(
    session, served, played, tmp_path
):
    """Design note 0014, section 3.3, as built: the page does not know the reader's rule for
    the direction of a net, so it shows a net from the port pressed first; the save points it
    along the light, and what is loaded then shows that."""
    said = played(
        served,
        _NETS
        + """
        pick({what: "net", name: "n0"}, true);
        $("remove-net").click();
        $("draw-nets").click();
        pressOn("b,o1"); pressOn("a,o2");
        said.drawn = now().nets;
        $("save-name").value = "mine_2";
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        said.saved = now().nets;
        """,
    )

    assert said["drawn"] == [["net_1", "b,o1", "a,o2"]]
    assert said["saved"] == [["net_1", "a,o2", "b,o1"]]
    (net,) = read_circuit(str(tmp_path / "mine_2.gds")).schematic.nets
    assert (net.p1, net.p2) == ("a,o2", "b,o1")

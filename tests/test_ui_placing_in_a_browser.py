"""Placing by hand on the page, in a browser: drag, undo, save, load, route.

The page is played by a script of the test (`played` of the page's own
browser tests): it moves an instance as a user does, with pointer events
and keys on the stage, and reports what the page then holds and says.
"""

from __future__ import annotations

import json
import time
import urllib.request
from pathlib import Path

import klayout.db as kdb
import pytest
from photonic_router.circuits.placement_file import PlacementFile, read_placement_file
from photonic_router.ui import server
from photonic_router.ui.server import Session

from tests import test_ui_page_in_a_browser as browser

pytestmark = browser.pytestmark

session = browser.session
served = browser.served
played = browser.played

#: Waits for the circuit, and plays a user: `dragBy(name, dx, dy)` drags the instance `name`
#: by so many micrometres with the pointer, `key(...)` presses a key on the stage.
_USER = """
for (let i = 0; i < 400 && !(circuit && view); i++) await wait(25);
const pointer = (type, px, py) => {
  const rect = stage.getBoundingClientRect();   // now: the stage moves when the header wraps
  stage.dispatchEvent(new PointerEvent(type, {clientX: rect.left + px, clientY: rect.top + py, pointerId: 1, bubbles: true}));
};
const dragBy = (name, dx, dy, end = "pointerup") => {
  const b = circuit.instanceOf[name].box;
  const [px, py] = pixelOf((b[0] + b[2]) / 2, (b[1] + b[3]) / 2);
  pointer("pointerdown", px, py);
  pointer("pointermove", px + dx * view.scale / 2, py - dy * view.scale / 2);
  pointer("pointermove", px + dx * view.scale, py - dy * view.scale);
  pointer(end, px + dx * view.scale, py - dy * view.scale);
};
const key = (name, more = {}) => stage.dispatchEvent(new KeyboardEvent("keydown", Object.assign({key: name, bubbles: true}, more)));
const placeOf = (name) => [circuit.instanceOf[name].x, circuit.instanceOf[name].y];
const buttons = () => ({undo: !$("undo").disabled, save: !$("save").disabled, route: !$("route").disabled});
"""


def test_a_component_is_dragged_its_net_follows_and_the_moves_are_undone(session, served, played):
    said = played(
        served,
        _USER
        + """
        said.loaded = {b: placeOf("b"), port: circuit.portAt["b,o1"], buttons: buttons(), box: circuit.box};
        const before = {x: view.x, y: view.y};
        dragBy("b", 10, 5);
        said.without_placing = {b: placeOf("b"), view_moved: view.x !== before.x && view.y !== before.y, moves: moves.length};
        show(circuit.box);
        $("move").click();
        dragBy("b", 10, -5);
        said.dragged = {b: placeOf("b"), port: circuit.portAt["b,o1"], line: lineOf(circuit.nets[0]),
                        buttons: buttons(), note: $("placing-note").textContent, picked, box: circuit.box};
        key("ArrowLeft");
        key("ArrowUp", {shiftKey: true});
        said.keyed = {b: placeOf("b"), moves: moves.length};
        dragBy("a", -4, 0, "pointercancel");
        said.cancelled = {a: placeOf("a"), moves: moves.length};
        key("z", {ctrlKey: true});
        said.undone_once = {b: placeOf("b"), moves: moves.length};
        $("undo").click(); $("undo").click();
        said.undone = {b: placeOf("b"), port: circuit.portAt["b,o1"], buttons: buttons(),
                       note: $("placing-note").textContent, box: circuit.box};
        """,
    )

    x, y = said["loaded"]["b"]
    port_x, port_y = said["loaded"]["port"]
    assert said["loaded"]["buttons"] == {"undo": False, "save": False, "route": True}
    # not placing: a drag moves the view and no component
    assert said["without_placing"] == {"b": [x, y], "view_moved": True, "moves": 0}
    dragged = said["dragged"]
    assert dragged["b"] == [x + 10, y - 5]
    assert dragged["port"] == pytest.approx([port_x + 10, port_y - 5])
    assert dragged["line"][1] == dragged["port"]  # the net ends where the port is now
    assert dragged["buttons"] == {"undo": True, "save": True, "route": False}
    assert "1 instance moved and not saved" in dragged["note"]
    assert dragged["picked"] == {"what": "instance", "name": "b"}
    assert dragged["box"] != said["loaded"]["box"]
    # the picked component moves by the keys: 1 um, with Shift 10 um
    assert said["keyed"] == {"b": [x + 9, y + 5], "moves": 3}
    # a drag the browser took away is no move
    assert said["cancelled"]["moves"] == 3 and said["cancelled"]["a"] == [0, 0]
    assert said["undone_once"] == {"b": [x + 9, y - 5], "moves": 2}
    assert said["undone"]["b"] == [x, y] and said["undone"]["port"] == [port_x, port_y]
    assert said["undone"]["buttons"] == {"undo": False, "save": False, "route": True}
    assert said["undone"]["note"] == "" and said["undone"]["box"] == said["loaded"]["box"]


def test_leaving_the_page_is_asked_about_only_while_something_is_not_saved(session, served, played):
    """Issue 42: moves that were not saved were lost without a word when the page was loaded again."""
    said = played(
        served,
        _USER
        + """
        // what a browser does before it leaves the page; a handler that cancels it makes it ask
        const asks = () => !window.dispatchEvent(new Event("beforeunload", {cancelable: true}));
        said.loaded = asks();
        $("move").click();
        dragBy("b", 10, -5);
        said.moved = asks();
        $("undo").click();
        said.undone = asks();
        dragBy("b", 10, -5);
        dragBy("b", -10, 5);
        said.back_by_hand = {asks: asks(), moves: moves.length};
        pick({what: "instance", name: "a"}, true);
        key("r");
        said.turned = asks();
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        await wait(300);
        said.saved = {asks: asks(), note: $("placing-note").textContent};
        """,
    )

    assert said["loaded"] is False
    assert said["moved"] is True
    assert said["undone"] is False
    # two moves that end where the circuit has the component: nothing to lose
    assert said["back_by_hand"] == {"asks": False, "moves": 2}
    assert said["turned"] is True
    assert said["saved"]["asks"] is False and "Saved" in said["saved"]["note"]


def test_a_move_drops_what_the_last_run_wrote_and_undoing_it_shows_it_again(
    session, served, played, tmp_path
):
    browser._a_run_that_ended(session, tmp_path)

    said = played(
        served,
        _USER
        + """
        for (let i = 0; i < 400 && !routes; i++) await wait(25);
        said.before = {routes: !!routes, outcome: $("outcome").textContent, klayout: !$("klayout").hidden};
        $("move").click();
        dragBy("b", 10, -5);
        await wait(300);
        said.moved = {routes: !!routes, outcome: $("outcome").textContent, klayout: !$("klayout").hidden,
                      notes: $("notes").textContent, progress: $("progress").textContent};
        $("undo").click();
        for (let i = 0; i < 400 && !routes; i++) await wait(25);
        said.undone = {routes: !!routes, outcome: $("outcome").textContent, klayout: !$("klayout").hidden,
                       notes: $("notes").textContent};
        """,
    )

    assert said["before"]["routes"] and said["before"]["klayout"]
    assert "In order" in said["before"]["outcome"]
    assert said["moved"] == {
        "routes": False,
        "outcome": "",
        "klayout": False,
        "notes": "The last run was of the placement before the move: its routes and its result "
        "are no longer shown.",
        "progress": "",
    }
    assert said["undone"]["routes"] and said["undone"]["klayout"]
    assert "In order" in said["undone"]["outcome"] and said["undone"]["notes"] == ""


def test_the_moves_are_saved_under_a_name_and_the_saved_file_is_loaded(
    session, served, played, tmp_path
):
    circuit_as_it_was = Path("mine.py").read_bytes()

    said = played(
        served,
        _USER
        + """
        said.loaded = {b: placeOf("b"), a: placeOf("a")};
        $("move").click();
        dragBy("b", 10, -5);
        said.proposed = $("save-name").value;
        const kept = {x: view.x, y: view.y, scale: view.scale};
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        await wait(300);
        said.saved = {path: $("path").value, name: $("name").textContent, note: $("placing-note").textContent,
                      b: placeOf("b"), buttons: buttons(), proposed: $("save-name").value,
                      view_kept: view.x === kept.x && view.y === kept.y && view.scale === kept.scale,
                      offered: [...$("circuits").children].map((option) => option.value).slice(0, 2),
                      placing: $("move").checked};
        $("move").click();
        dragBy("a", -3, 2);
        $("save").click();
        for (let i = 0; i < 400 && !$("placing-note").textContent.includes("there already"); i++) await wait(25);
        said.asked = {note: $("placing-note").textContent, moves: moves.length, buttons: buttons()};
        $("save").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        said.again = {note: $("placing-note").textContent, a: placeOf("a"), b: placeOf("b")};
        """,
    )

    saved = tmp_path / "mine_by_hand.toml"
    x, y = said["loaded"]["b"]
    assert said["proposed"] == "mine_by_hand"
    assert said["saved"] == {
        "path": str(saved),
        "name": "mine_by_hand",
        "note": f"Saved as {saved} and loaded. The circuit it was made from is as it was.",
        "b": [x + 10, y - 5],
        "buttons": {"undo": False, "save": False, "route": True},
        "proposed": "mine_by_hand",
        "view_kept": True,
        "offered": ["mine.py", "mine_by_hand.toml"],
        "placing": False,
    }
    # the same name again: said first, written over at the second press
    assert "mine_by_hand.toml is there already" in said["asked"]["note"]
    assert said["asked"]["moves"] == 1 and said["asked"]["buttons"]["save"]
    assert said["again"]["note"].startswith(f"Saved as {saved} and loaded.")
    assert said["again"]["b"] == [x + 10, y - 5]
    assert said["again"]["a"] == [said["loaded"]["a"][0] - 3, said["loaded"]["a"][1] + 2]
    assert read_placement_file(saved) == PlacementFile(
        "mine.py", {"b": (130.0, 55.0), "a": (-3.0, 2.0)}
    )
    assert Path("mine.py").read_bytes() == circuit_as_it_was
    assert session.source == str(saved)


def test_a_save_that_is_refused_is_said_and_the_moves_stay(session, served, played, tmp_path):
    (tmp_path / "notes.toml").write_text("to do = 1\n")

    said = played(
        served,
        _USER
        + """
        $("move").click();
        dragBy("b", 10, -5);
        const b = placeOf("b");
        const refused = async (name) => {
          if ($("save-name").value !== name) {   // typed anew; the same name is a second press
            $("save-name").value = name;
            $("save-name").dispatchEvent(new Event("input"));
          }
          $("save").click();
          for (let i = 0; i < 400 && $("save").disabled; i++) await wait(25);
          await wait(100);
          return {note: $("placing-note").textContent, kind: $("placing-note").firstChild.className,
                  moves: moves.length, stayed: placeOf("b")[0] === b[0], path: $("path").value};
        };
        said.no_name = await refused("by hand");
        said.circuit = await refused("mine");
        said.other_file = await refused("notes");
        said.other_file_again = await refused("notes");
        """,
    )

    for case in ("no_name", "circuit", "other_file", "other_file_again"):
        assert said[case]["moves"] == 1 and said[case]["stayed"], case
        assert said[case]["path"] == "mine.py", case
    assert "names no placement file" in said["no_name"]["note"]
    assert said["no_name"]["kind"] == "note error"
    assert "flags and settings of the circuit 'mine.py' beside it" in said["circuit"]["note"]
    # a file that is there: asked first, and then refused because it is no placement file
    assert "is there already" in said["other_file"]["note"]
    assert said["other_file"]["kind"] == "note warning"
    assert "is no placement file" in said["other_file_again"]["note"]
    assert (tmp_path / "notes.toml").read_text() == "to do = 1\n"
    assert session.source == "mine.py"


def test_a_circuit_whose_instances_cannot_be_moved_says_why_and_is_not_moved(
    session, served, played
):
    said = played(
        served,
        _USER
        + """
        const answer = await (await api("/api/circuit")).json();
        answer.placing = {save_as: "", refused: "The instances of a circuit given as a GDS cannot be moved here."};
        describe(answer);
        said.told = {note: $("placing-note").textContent, move: $("move").disabled, name: $("save-name").disabled};
        const b = placeOf("b");
        $("move").checked = true;
        dragBy("b", 10, -5);
        pick({what: "instance", name: "b"}, false);
        key("ArrowLeft");
        said.after = {stayed: placeOf("b")[0] === b[0] && placeOf("b")[1] === b[1], moves: moves.length};
        """,
    )

    assert said["told"] == {
        "note": "The instances of a circuit given as a GDS cannot be moved here.",
        "move": True,
        "name": True,
    }
    assert said["after"] == {"stayed": True, "moves": 0}


def _ask(address: str, path: str, body: dict | None = None) -> dict:
    """What the server at `address` (with its token) answers a request of the page."""
    base, _, token = address.partition("/?token=")
    request = urllib.request.Request(
        base + path,
        data=None if body is None else json.dumps(body).encode(),
        headers={"X-Token": token, "Content-Type": "application/json"},
        method="GET" if body is None else "POST",
    )
    with urllib.request.urlopen(request, timeout=30) as answer:
        return json.loads(answer.read())


def test_a_placement_made_on_the_page_is_routed_and_the_component_stands_where_it_was_put(
    session: Session, served, played, tmp_path, monkeypatch
):
    """Drag and save in the browser; the run the button asks for; the page of that run."""
    page_itself = server._PAGE
    try:
        said = played(
            served,
            _USER
            + """
            $("move").click();
            dragBy("b", 10, -5);
            $("save").click();
            for (let i = 0; i < 400 && moves.length; i++) await wait(25);
            said.loaded = $("name").textContent;
            """,
        )
        assert said["loaded"] == "mine_by_hand"

        # what the button "Route" sends; the run takes longer than a played page lives
        _ask(served, "/api/run", {"values": {}, "settings": ""})
        end = time.monotonic() + 120
        while _ask(served, "/api/run")["run"]["status"] == "running" and time.monotonic() < end:
            time.sleep(0.2)
        run = _ask(served, "/api/run")["run"]
        monkeypatch.setattr(
            server, "_PAGE", page_itself
        )  # the next script alone, not after the first
        shown = played(
            served,
            """
            for (let i = 0; i < 400 && !routes; i++) await wait(25);
            said.name = $("name").textContent;
            said.outcome = $("outcome").textContent;
            said.routed = routes ? routes.pieces.filter((piece) => piece.of === "n0").length : 0;
            said.b = [circuit.instanceOf["b"].x, circuit.instanceOf["b"].y];
            """,
        )
    finally:
        session.close()

    assert run["status"] == "done" and run["result"]["ok"], run
    written = Path(run["result"]["gds_file"])
    assert written.name == "routed_mine_by_hand.gds"
    layout = kdb.Layout()
    layout.read(str(written))
    places = {
        str(instance.property(0)): (instance.dtrans.disp.x, instance.dtrans.disp.y)
        for instance in layout.top_cell().each_inst()
    }
    assert places == {"a": (0.0, 0.0), "b": (130.0, 55.0)}
    assert shown["name"] == "mine_by_hand" and shown["b"] == [130, 55]
    assert "In order" in shown["outcome"] and shown["routed"] >= 1
    assert not (tmp_path / "build" / "routed_mine.gds").exists()


# --- the review of the page and the server (follow-up) ---------------------


def test_a_component_moved_there_and_back_leaves_nothing_to_save_and_the_run_can_be_asked_for(
    session, served, played
):
    """Moves that end where the loaded circuit has the component are no placement to save."""
    said = played(
        served,
        _USER
        + """
        $("move").click();
        pick({what: "instance", name: "b"}, true);
        key("ArrowRight");
        said.apart = {buttons: buttons(), note: $("placing-note").textContent, moves: moves.length};
        key("ArrowLeft");
        said.back = {buttons: buttons(), note: $("placing-note").textContent, moves: moves.length,
                     b: placeOf("b"), title: $("route").title};
        key("z", {ctrlKey: true});
        said.undone = {buttons: buttons(), b: placeOf("b"), moves: moves.length};
        """,
    )

    assert said["apart"]["buttons"] == {"undo": True, "save": True, "route": False}
    assert "1 instance moved and not saved" in said["apart"]["note"]
    # back where it was: two moves that can be taken back, nothing to save, and a run is of this
    assert said["back"]["moves"] == 2 and said["back"]["b"] == [120, 60]
    assert said["back"]["buttons"] == {"undo": True, "save": False, "route": True}
    assert said["back"]["note"] == "" and said["back"]["title"] == ""
    assert said["undone"]["b"] == [121, 60] and said["undone"]["moves"] == 1
    assert said["undone"]["buttons"] == {"undo": True, "save": True, "route": False}


def test_loading_a_circuit_over_moves_that_are_not_saved_is_said_first(session, served, played):
    said = played(
        served,
        _USER
        + """
        $("move").click();
        dragBy("b", 10, -5);
        const moved = placeOf("b");
        $("load").click();
        await wait(400);
        said.first = {note: $("placing-note").textContent, kind: $("placing-note").firstChild.className,
                      moves: moves.length, stayed: placeOf("b")[0] === moved[0] && placeOf("b")[1] === moved[1]};
        $("load").click();
        for (let i = 0; i < 400 && moves.length; i++) await wait(25);
        await wait(100);
        said.second = {moves: moves.length, b: placeOf("b"), note: $("placing-note").textContent,
                       buttons: buttons()};
        """,
    )

    assert said["first"]["moves"] == 1 and said["first"]["stayed"]
    assert "1 instance is moved and not saved" in said["first"]["note"]
    assert "load again to drop it" in said["first"]["note"]
    assert said["first"]["kind"] == "note warning"
    assert said["second"] == {
        "moves": 0,
        "b": [120, 60],
        "note": "",
        "buttons": {"undo": False, "save": False, "route": True},
    }
    assert session.source == "mine.py"


def test_nothing_moves_while_a_placement_is_being_saved_and_a_drag_under_way_is_taken_back(
    session, served, played, tmp_path
):
    """The answer to saving is the circuit as it was sent: a move in between would be lost unsaid."""
    said = played(
        served,
        _USER
        + """
        const errors = [];
        window.addEventListener("error", (event) => errors.push(event.message));
        $("move").click();
        dragBy("b", 10, -5);
        // a drag of `a` is under way when saving is asked for
        const box = circuit.instanceOf.a.box, [px, py] = pixelOf((box[0] + box[2]) / 2, (box[1] + box[3]) / 2);
        pointer("pointerdown", px, py);
        pointer("pointermove", px + 8 * view.scale, py);
        said.dragged = placeOf("a");
        $("save-name").value = "by_hand";
        $("save").click();
        said.taken_back = placeOf("a");
        said.still_dragging = stage.classList.contains("dragging");
        // while the answer is awaited: no drag, no key, no undo
        said.asking = asking;
        dragBy("b", 20, 0);
        pick({what: "instance", name: "b"}, true);
        key("ArrowUp");
        key("z", {ctrlKey: true});
        undo();   // and not by a call past the button either
        said.meanwhile = {b: placeOf("b"), moves: moves.length, buttons: buttons()};
        for (let i = 0; i < 400 && !$("placing-note").textContent.startsWith("Saved"); i++) await wait(25);
        // the pointer of the drag that was ended is let go, and there is nothing to take back
        pointer("pointerup", px + 8 * view.scale, py);
        key("z", {ctrlKey: true});
        undo();
        said.after = {a: placeOf("a"), b: placeOf("b"), moves: moves.length, asking, name: $("name").textContent,
                      note: $("placing-note").textContent};
        $("move").click();   // saving loaded the file, and placing by hand is off with a new circuit
        dragBy("b", 3, 0);
        said.moves_again = {b: placeOf("b"), moves: moves.length};
        said.errors = errors;
        """,
    )

    assert said["dragged"] == [8, 0] and said["taken_back"] == [0, 0]
    assert said["still_dragging"] is False
    assert said["asking"] is True
    assert said["meanwhile"] == {
        "b": [130, 55],
        "moves": 1,
        "buttons": {"undo": False, "save": False, "route": False},
    }
    assert said["after"]["a"] == [0, 0] and said["after"]["b"] == [130, 55]
    assert said["after"]["moves"] == 0 and said["after"]["asking"] is False
    assert said["after"]["name"] == "by_hand" and said["after"]["note"].startswith("Saved as")
    assert said["moves_again"] == {"b": [133, 55], "moves": 1}
    assert said["errors"] == []
    assert read_placement_file(tmp_path / "by_hand.toml") == PlacementFile(
        "mine.py", {"b": (130.0, 55.0)}
    )


# --- turning and mirroring ----------------------------------------------------

_KINDS = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    schematic.add_instance(
        "a", Instance(component="straight", settings={"length": 20}), Placement(x=0, y=0)
    )
    schematic.add_instance("b", Instance(component="mmi1x2"), Placement(x=120, y=60))
    schematic.add_instance(
        "c", Instance(component="bend_euler"), Placement(x=200, y=-40, rotation=90, mirror=True)
    )
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    schematic.add_net(Net(p1="b,o2", p2="c,o1", name="n1"))
    return schematic
"""

#: After `_USER`: loads the circuit with three kinds and says where a component is.
_TURNING = (
    _USER
    + """
await load("kinds.py");
for (let i = 0; i < 400 && !(circuit && circuit.name === "kinds"); i++) await wait(25);
const middleOf = (name) => { const b = circuit.instanceOf[name].box; return [+((b[0] + b[2]) / 2).toFixed(6), +((b[1] + b[3]) / 2).toFixed(6)]; };
const sizeOf = (name) => { const b = circuit.instanceOf[name].box; return [+(b[2] - b[0]).toFixed(6), +(b[3] - b[1]).toFixed(6)]; };
const is = (name) => ({where: whereOf(circuit.instanceOf[name]), middle: middleOf(name), size: sizeOf(name),
                       o2: circuit.portAt[name + ",o2"].map((v) => +v.toFixed(6))});
const turning = () => ({turn: !$("turn").disabled, flip: !$("flip").disabled});
"""
)


def test_the_picked_component_is_turned_and_mirrored_about_its_middle_and_undone(
    session, served, played, tmp_path
):
    (tmp_path / "kinds.py").write_text(_KINDS)

    said = played(
        served,
        _TURNING
        + """
        said.off = turning();
        $("move").click();
        said.nothing_picked = turning();
        pick({what: "instance", name: "b"}, true);
        said.picked = turning();
        said.loaded = is("b");
        key("r");
        said.turned = is("b");
        said.after_one = {moves: moves.length, buttons: buttons(), note: $("placing-note").textContent};
        key("R", {shiftKey: true});
        said.turned_back = is("b");
        said.back = {moves: moves.length, buttons: buttons()};
        key("m");
        said.mirrored = is("b");
        $("turn").click();
        said.mirrored_and_turned = is("b");
        $("flip").click();
        $("flip").click();
        said.mirrored_twice_more = is("b");
        const count = moves.length;
        for (let i = 0; i < count; i++) key("z", {ctrlKey: true});
        said.undone = is("b");
        said.moves = [count, moves.length];
        // a net is not turned, and with placing off nothing is
        pick({what: "net", name: "n0"}, true);
        said.a_net_picked = turning();
        key("r");
        pick({what: "instance", name: "b"}, true);
        $("move").click();
        said.placing_off = turning();
        key("r");
        said.untouched = is("b");
        // a component turned where its origin is has moved by nothing and is to be saved all the same
        moveTo(circuit.instanceOf.b, 120, 60, 90, false);
        moved("b", [120, 60, 0, false], [120, 60, 90, false]);
        said.in_place = {moves: movesToSave(), turns: turnsToSave(), unsaved: unsaved()};
        """,
    )

    assert said["off"] == said["nothing_picked"] == {"turn": False, "flip": False}
    assert said["picked"] == {"turn": True, "flip": True}
    loaded = said["loaded"]
    assert loaded["where"] == [120, 60, 0, False]
    width, height = loaded["size"]
    assert width != height  # a turn shows in the box
    # a quarter turn: the middle stays, the box lies the other way, the port goes round the middle
    turned = said["turned"]
    assert turned["where"][2:] == [90, False]
    assert turned["middle"] == loaded["middle"] and turned["size"] == [height, width]
    cx, cy = loaded["middle"]
    px, py = loaded["o2"]
    assert turned["o2"] == pytest.approx([cx - (py - cy), cy + (px - cx)])
    assert said["after_one"]["moves"] == 1
    assert said["after_one"]["buttons"] == {"undo": True, "save": True, "route": False}
    assert "1 instance turned and not saved" in said["after_one"]["note"]
    # the other way: where it was, and nothing to save
    assert said["turned_back"] == loaded
    assert said["back"] == {"moves": 2, "buttons": {"undo": True, "save": False, "route": True}}
    # mirrored left to right: the middle stays, the port is on the other side at its height
    mirrored = said["mirrored"]
    assert mirrored["where"][2:] == [180, True]
    assert mirrored["middle"] == loaded["middle"] and mirrored["size"] == loaded["size"]
    assert mirrored["o2"] == pytest.approx([2 * cx - px, py])
    assert said["mirrored_and_turned"]["where"][2:] == [270, True]
    assert said["mirrored_and_turned"]["middle"] == loaded["middle"]
    assert said["mirrored_twice_more"] == said["mirrored_and_turned"]
    assert said["undone"] == loaded and said["moves"] == [6, 0]
    assert said["a_net_picked"] == said["placing_off"] == {"turn": False, "flip": False}
    assert said["untouched"] == loaded
    assert said["in_place"] == {"moves": {"b": [0, 0]}, "turns": {"b": [90, False]}, "unsaved": 1}


def test_a_turned_and_mirrored_component_is_saved_and_loaded_where_the_page_had_it(
    session, served, played, tmp_path
):
    """The file says the turn in the terms of the schematic; read again it is drawn as it was."""
    (tmp_path / "kinds.py").write_text(_KINDS)

    said = played(
        served,
        _TURNING
        + """
        $("move").click();
        pick({what: "instance", name: "b"}, true);
        key("r"); key("m");
        dragBy("b", 6, -4);
        pick({what: "instance", name: "c"}, true);   // placed turned and mirrored by the circuit
        key("R", {shiftKey: true});
        dragBy("a", -3, 2);
        said.before = {a: is("a"), b: is("b"), c: is("c")};
        said.sent = {moves: movesToSave(), turns: turnsToSave()};
        $("save-name").value = "turned";
        $("save").click();
        for (let i = 0; i < 400 && !$("placing-note").textContent.startsWith("Saved"); i++) await wait(25);
        said.note = $("placing-note").textContent;
        said.after = {a: is("a"), b: is("b"), c: is("c")};
        said.left = {moves: moves.length, unsaved: unsaved(), name: $("name").textContent};
        """,
    )

    assert said["note"].startswith("Saved as"), said["note"]
    assert set(said["sent"]["moves"]) == {"a", "b", "c"} and set(said["sent"]["turns"]) == {
        "b",
        "c",
    }
    assert said["before"]["b"]["where"][2:] == [90, True]
    assert said["before"]["c"]["where"][2:] != said["before"]["b"]["where"][2:]
    # the circuit the server read from the saved file is drawn as the page had it
    for name in ("a", "b", "c"):
        assert said["after"][name]["where"] == pytest.approx(said["before"][name]["where"]), name
        assert said["after"][name]["o2"] == pytest.approx(said["before"][name]["o2"]), name
    assert said["left"] == {"moves": 0, "unsaved": 0, "name": "turned"}
    places = read_placement_file(tmp_path / "turned.toml").places
    assert set(places) == {"a", "b", "c"}
    assert places["a"].rotation is None and places["a"].mirror is None
    assert places["b"].mirror is True and places["c"].rotation is not None
    assert session.source == str(tmp_path / "turned.toml")


def test_a_component_that_is_not_turned_by_hand_says_so_when_it_is_tried(
    session, served, played, tmp_path
):
    """b is placed by the right middle of its box: it is moved, not turned, and that is said at once."""
    (tmp_path / "kinds.py").write_text(
        _KINDS.replace("Placement(x=120, y=60)", 'Placement(x=120, y=60, port="ce")')
    )

    said = played(
        served,
        _TURNING
        + """
        const note = () => $("placing-note").textContent;
        $("move").click();
        pick({what: "instance", name: "a"}, true);
        said.a = Object.assign(turning(), {title: $("turn").title});
        pick({what: "instance", name: "b"}, true);
        said.b = Object.assign(turning(), {title: $("turn").title, flip_title: $("flip").title});
        const before = is("b");
        key("r"); key("m");
        said.b_keyed = {same: JSON.stringify(is("b")) === JSON.stringify(before), moves: moves.length, note: note()};
        dragBy("b", 10, -5);
        said.b_dragged = {moves: moves.length, note: note()};
        pick({what: "instance", name: "a"}, true);
        key("r");
        said.both = {moves: moves.length, note: note()};
        """,
    )

    assert said["a"] == {"turn": True, "flip": True, "title": ""}
    # b: the buttons are off and say why; the keys change nothing and say why
    assert said["b"]["turn"] is False and said["b"]["flip"] is False
    why = "The place of 'b' is given for a point of its box (port='ce') and cannot be turned "
    assert said["b"]["title"] == said["b"]["flip_title"] == why + "or mirrored by hand."
    assert said["b_keyed"] == {"same": True, "moves": 0, "note": said["b"]["title"]}
    # moved it is
    assert said["b_dragged"]["moves"] == 1
    assert "1 instance moved and not saved" in said["b_dragged"]["note"]
    # one moved and one turned
    assert said["both"]["moves"] == 2
    assert "2 instances moved or turned and not saved" in said["both"]["note"]

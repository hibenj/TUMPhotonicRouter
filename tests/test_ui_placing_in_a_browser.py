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

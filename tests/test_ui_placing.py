"""Placing by hand on the page, as the server does it: moves become a placement file.

The page sends how far each instance was moved; the server writes the
placement file the reader takes (decision 0026) and loads it. The loaded
circuit is never written.
"""

from __future__ import annotations

import os
import stat
from pathlib import Path

import pytest
from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.circuits.placement_file import Place, PlacementFile, read_placement_file
from photonic_router.ui.placing import (
    OWN_SHAPES,
    PlacementThereError,
    Placing,
    Turn,
    file_named,
    placement_of_moves,
    placing_of,
    save_moves,
)
from photonic_router.ui.server import circuits_to_pick

from tests import test_ui_server as server_tests
from tests.test_route_file import _CIRCUIT

session = server_tests.session
page = server_tests.page
started = server_tests.started

_MINE_BY_HAND = 'circuit = "mine.py"\n\n[place.b]\nx = 125.0\ny = 50.0\n'


def _places(answer) -> dict[str, tuple[float, float]]:
    return {
        entry["name"]: (entry["x"], entry["y"]) for entry in answer.json()["circuit"]["instances"]
    }


def _everything_in(folder: Path) -> dict[str, bytes]:
    """Every file under `folder` with what it holds; what Python keeps of a module it ran is left out."""
    return {
        str(path.relative_to(folder)): path.read_bytes()
        for path in sorted(folder.rglob("*"))
        if path.is_file() and "__pycache__" not in path.parts
    }


def _files_of(folder: Path) -> list[str]:
    return sorted(path.name for path in folder.iterdir() if path.name != "__pycache__")


# --- what the page is told ----------------------------------------------


def test_the_page_is_told_the_name_it_proposes(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    Path("placed_twice.toml").write_text('circuit = "mine.py"\n')

    assert placing_of("mine.py") == Placing(save_as="mine_by_hand", refused="")
    assert placing_of("placed_twice.toml") == Placing(save_as="placed_twice", refused="")
    assert placing_of("benes_4x4_flat") == Placing(save_as="benes_4x4_flat_by_hand", refused="")
    assert placing_of("private.some_circuit").save_as == "some_circuit_by_hand"


def test_a_gds_is_changed_like_any_circuit_and_is_always_saved_whole(
    tmp_path: Path, monkeypatch
) -> None:
    """Design note 0014, slice 4: the page proposes a name of its own, counted on from the
    name of the file; no placement file names a GDS."""
    monkeypatch.chdir(tmp_path)
    Path("chip.gds").write_bytes(b"")
    Path("chip_9.gds").write_bytes(b"")
    Path("mine.py").write_text(_CIRCUIT)

    assert placing_of("chip.gds") == Placing(save_as="chip_2", refused="", whole=True)
    assert placing_of("chip_9.gds") == Placing(save_as="chip_10", refused="", whole=True)
    assert placing_of("mine.py").whole is False
    with pytest.raises(CircuitError, match="saved whole, under a name of its own, and not as a"):
        placement_of_moves("chip.gds", {"a": (1.0, 0.0)}, tmp_path / "x.toml")


def test_a_gds_whose_top_cell_draws_shapes_of_its_own_is_not_changed(
    tmp_path: Path, monkeypatch
) -> None:
    monkeypatch.chdir(tmp_path)
    Path("chip.gds").write_bytes(b"")

    told = placing_of("chip.gds", own_shapes=True)

    assert told == Placing(save_as="", refused=OWN_SHAPES, whole=True)
    assert "draws shapes of its own" in told.refused and "issue 42" in told.refused


def test_the_answer_for_a_circuit_says_what_placing_needs(page) -> None:
    assert page.get("/api/circuit").json()["placing"] is None

    answer = page.post("/api/circuit", json={"path": "mine.py"}).json()

    assert answer["placing"] == {
        "save_as": "mine_by_hand",
        "refused": "",
        "not_turned": {},
        "whole": False,
    }
    assert answer["saved"] is None


# --- where the file goes ------------------------------------------------


def test_a_name_is_a_file_of_the_directory_and_a_path_is_itself(tmp_path: Path) -> None:
    elsewhere = tmp_path.parent / "elsewhere" / "p.toml"

    assert file_named("by_hand", tmp_path) == tmp_path / "by_hand.toml"
    assert file_named("sub/p.toml", tmp_path) == tmp_path / "sub" / "p.toml"
    assert file_named(str(elsewhere), tmp_path) == elsewhere


@pytest.mark.parametrize("name", ["by hand", "by-hand", "p.txt", "sub/p", "a.b", "mine.py"])
def test_what_names_no_placement_file_is_refused(tmp_path: Path, name: str) -> None:
    with pytest.raises(CircuitError, match="names no placement file: give a name of letters"):
        file_named(name, tmp_path)


# --- saving through the server ------------------------------------------


def test_a_move_is_saved_as_a_placement_file_and_that_file_is_loaded(page, tmp_path) -> None:
    before = _places(page.post("/api/circuit", json={"path": "mine.py"}))
    circuit_as_it_was = Path("mine.py").read_bytes()

    answer = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [5, -10]}})

    assert answer.status_code == 200, answer.text
    saved = tmp_path / "by_hand.toml"
    assert answer.json()["saved"] == answer.json()["source"] == str(saved)
    assert saved.read_text() == _MINE_BY_HAND
    after = _places(answer)
    assert after["a"] == before["a"]
    assert (after["b"][0] - before["b"][0], after["b"][1] - before["b"][1]) == (5, -10)
    assert answer.json()["circuit"]["name"] == "by_hand"
    assert answer.json()["placing"] == {
        "save_as": "by_hand",
        "refused": "",
        "not_turned": {},
        "whole": False,
    }
    assert page.get("/api/circuit").json()["source"] == str(saved)
    assert Path("mine.py").read_bytes() == circuit_as_it_was
    assert _files_of(tmp_path) == ["by_hand.toml", "mine.py"]


def test_what_is_saved_is_the_circuit_the_reader_reads_with_those_places(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [5, -10], "a": [0.5, 0]}})

    placements = read_circuit(str(tmp_path / "by_hand.toml")).schematic.placements
    assert [(placements[name].x, placements[name].y) for name in ("a", "b")] == [
        (0.5, 0.0),
        (125.0, 50.0),
    ]


def test_an_instance_that_was_not_moved_gets_no_place(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [0, 0]}})

    assert answer.status_code == 200
    assert (tmp_path / "by_hand.toml").read_text() == 'circuit = "mine.py"\n'


def test_a_placement_saved_from_a_placement_names_the_circuit_and_keeps_its_places(
    page, tmp_path
) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [5, -10]}})

    answer = page.post("/api/placement", json={"name": "again", "moves": {"a": [-2, 3]}})

    assert answer.status_code == 200, answer.text
    # `b` was not moved this time: its place is the one of the file that was loaded
    assert read_placement_file(tmp_path / "again.toml") == PlacementFile(
        "mine.py", {"b": (125.0, 50.0), "a": (-2.0, 3.0)}
    )
    assert (tmp_path / "by_hand.toml").read_text() == _MINE_BY_HAND

    further = page.post("/api/placement", json={"name": "third", "moves": {"b": [1, 1]}})

    assert further.status_code == 200, further.text
    # a move is counted from where the loaded file has the instance
    assert read_placement_file(tmp_path / "third.toml") == PlacementFile(
        "mine.py", {"b": (126.0, 51.0), "a": (-2.0, 3.0)}
    )


def test_a_file_that_is_there_is_written_over_only_when_that_is_said(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [5, -10]}})

    refused = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [1, 0]}})

    assert refused.status_code == 409
    assert refused.json()["there"] is True and "is there already" in refused.json()["error"]
    assert (tmp_path / "by_hand.toml").read_text() == _MINE_BY_HAND

    again = page.post(
        "/api/placement", json={"name": "by_hand", "moves": {"b": [1, 0]}, "replace": True}
    )

    assert again.status_code == 200, again.text
    assert read_placement_file(tmp_path / "by_hand.toml").places == {"b": Place(126.0, 50.0)}


@pytest.mark.parametrize(
    ("name", "there", "message"),
    [
        ("mine", None, "the file with the flags and settings of the circuit 'mine.py' beside it"),
        ("other", "[flags]\ncrossings = true\n", "the file that is there is no placement file"),
        ("notes.toml", "to do: route\n", "the file that is there is no placement file"),
        ("mine.py", None, "names no placement file"),
    ],
)
def test_nothing_but_a_placement_file_is_ever_written_over(
    page, tmp_path, name: str, there: str | None, message: str
) -> None:
    if there is not None:
        Path(name).with_suffix(".toml").write_text(there)
    page.post("/api/circuit", json={"path": "mine.py"})
    as_it_was = _everything_in(tmp_path)

    answer = page.post(
        "/api/placement", json={"name": name, "moves": {"b": [5, -10]}, "replace": True}
    )

    assert answer.status_code == 400
    assert message in answer.json()["error"]
    assert _everything_in(tmp_path) == as_it_was
    assert page.get("/api/circuit").json()["source"] == "mine.py"


@pytest.mark.skipif(
    os.name != "posix" or os.geteuid() == 0, reason="needs a directory it may not write"
)
def test_a_circuit_in_a_directory_that_cannot_be_written_is_placed_and_stays_as_it_is(
    page, tmp_path
) -> None:
    kept = tmp_path / "installed"
    kept.mkdir()
    (kept / "theirs.py").write_text(_CIRCUIT)
    (kept / "theirs.toml").write_text("[flags]\ncrossings = true\n")
    as_it_was = _everything_in(kept)
    kept.chmod(stat.S_IRUSR | stat.S_IXUSR)
    try:
        page.post("/api/circuit", json={"path": "installed/theirs.py"})

        saved = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [5, -10]}})

        assert saved.status_code == 200, saved.text
        assert (tmp_path / "by_hand.toml").read_text() == (
            'circuit = "installed/theirs.py"\n\n[place.b]\nx = 125.0\ny = 50.0\n'
        )
        assert _everything_in(kept) == as_it_was

        beside = page.post(
            "/api/placement", json={"name": "installed/beside.toml", "moves": {"a": [1, 1]}}
        )

        assert beside.status_code == 400
        assert "beside.toml: cannot be written: Permission denied" in beside.json()["error"]
        assert _everything_in(kept) == as_it_was
        assert page.get("/api/circuit").json()["source"] == str(tmp_path / "by_hand.toml")
    finally:
        kept.chmod(stat.S_IRWXU)


def test_a_placement_elsewhere_names_its_circuit_by_its_whole_path(page, tmp_path) -> None:
    elsewhere = tmp_path / "placements"
    elsewhere.mkdir()
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post(
        "/api/placement", json={"name": "placements/p.toml", "moves": {"b": [5, -10]}}
    )

    assert answer.status_code == 200, answer.text
    assert read_placement_file(elsewhere / "p.toml").circuit == str(tmp_path / "mine.py")
    assert read_circuit(str(elsewhere / "p.toml")).schematic.placements["b"].x == 125.0


def test_a_benchmark_is_named_by_its_name(tmp_path: Path) -> None:
    placement = placement_of_moves("benes_4x4_flat", {"in_3": (-20.0, -15.0)}, tmp_path / "p.toml")

    assert placement == PlacementFile("benes_4x4_flat", {"in_3": (-20.0, -60.0)})


@pytest.mark.parametrize(
    "body",
    [
        {},
        {"name": "by_hand"},
        {"moves": {"b": [1, 2]}},
        {"name": "", "moves": {}},
        {"name": 3, "moves": {}},
        {"name": "by_hand", "moves": [["b", 1, 2]]},
        {"name": "by_hand", "moves": {"b": [1]}},
        {"name": "by_hand", "moves": {"b": [1, "2"]}},
        {"name": "by_hand", "moves": {"b": [True, 2]}},
        {"name": "by_hand", "moves": {"b": {"dx": 1, "dy": 2}}},
        {"name": "by_hand", "moves": {"b": [1, 2]}, "replace": "yes"},
    ],
)
def test_a_request_that_is_not_of_the_form_saves_nothing(page, tmp_path, body) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/placement", json=body)

    assert answer.status_code == 400
    assert "a placement is saved with `name`" in answer.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]


def test_a_move_of_an_instance_the_circuit_does_not_have_saves_nothing(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/placement", json={"name": "by_hand", "moves": {"c": [1, 2]}})

    assert answer.status_code == 400
    assert answer.json()["error"] == "the circuit has no instance 'c'"
    assert _files_of(tmp_path) == ["mine.py"]


def test_without_a_circuit_nothing_is_saved(page, tmp_path) -> None:
    answer = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [1, 2]}})

    assert (answer.status_code, answer.json()["error"]) == (400, "no circuit is loaded")
    assert _files_of(tmp_path) == ["mine.py"]


def test_while_a_run_goes_on_nothing_is_saved(page, started, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})

    answer = page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [1, 2]}})

    assert answer.status_code == 409
    assert "a run goes on" in answer.json()["error"]
    assert not (tmp_path / "by_hand.toml").exists()
    assert page.get("/api/circuit").json()["source"] == "mine.py"


def test_saving_drops_the_run_of_the_placement_before(page, session, started, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    page.post("/api/run", json={"values": {}, "settings": ""})
    server_tests._ends_with_a_layout(started[0], tmp_path)
    assert page.get("/api/routes").status_code == 200

    page.post("/api/placement", json={"name": "by_hand", "moves": {"b": [1, 2]}})

    assert page.get("/api/run").json() == {"run": None}
    assert page.get("/api/routes").status_code == 404


def test_an_instance_placed_relative_to_another_is_not_moved(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    Path("relative.py").write_text(
        _CIRCUIT.replace("Placement(x=120, y=60)", 'Placement(x="a,o2", y=60)')
    )

    with pytest.raises(
        CircuitError, match=r"instance 'b': .* relative to another instance \(x='a,o2', y=60.0\)"
    ):
        placement_of_moves("relative.py", {"b": (1.0, 0.0)}, tmp_path / "p.toml")


def test_save_moves_says_that_the_file_is_there_before_it_writes(
    tmp_path: Path, monkeypatch
) -> None:
    monkeypatch.chdir(tmp_path)
    Path("mine.py").write_text(_CIRCUIT)
    target = tmp_path / "p.toml"
    save_moves("mine.py", {"b": (5.0, -10.0)}, target, replace=False)
    written = target.read_text()

    with pytest.raises(PlacementThereError, match=r"p\.toml is there already"):
        save_moves("mine.py", {"b": (6.0, 0.0)}, target, replace=False)

    assert target.read_text() == written


# --- what the page offers -----------------------------------------------


def test_the_placement_files_of_the_directory_are_offered_with_the_circuits(tmp_path: Path) -> None:
    (tmp_path / "mine.py").write_text(_CIRCUIT)
    (tmp_path / "mine.toml").write_text("[flags]\ncrossings = true\n")
    (tmp_path / "by_hand.toml").write_text('circuit = "mine.py"\n')
    (tmp_path / "settings.toml").write_text("[tool]\nname = 1\n")
    (tmp_path / "broken.toml").write_text('circuit = "mine.py"\n[place.a]\nx = 1\n')
    (tmp_path / "_hidden.toml").write_text('circuit = "mine.py"\n')
    (tmp_path / "no_toml.toml").write_text('circuit = "mine.py\n')

    offered = circuits_to_pick(tmp_path)

    # one with a mistake in a place is offered: loading it says the mistake
    assert offered[:3] == ["broken.toml", "by_hand.toml", "mine.py"]
    assert not {"mine.toml", "settings.toml", "_hidden.toml", "no_toml.toml"} & set(offered)


def test_an_offered_placement_file_with_a_mistake_says_it_when_it_is_loaded(page, tmp_path) -> None:
    (tmp_path / "broken.toml").write_text('circuit = "mine.py"\n[place.a]\nx = 1\n')
    assert "broken.toml" in page.get("/api/circuits").json()["circuits"]

    answer = page.post("/api/circuit", json={"path": "broken.toml"})

    assert answer.status_code == 400
    assert "broken.toml:2: the place of 'a' has no y" in answer.json()["error"]


# --- the review of the page and the server (follow-up) ---------------------


def test_a_move_no_float_can_hold_is_a_request_not_of_the_form(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post(
        "/api/placement",
        content='{"name": "by_hand", "moves": {"b": [1' + "0" * 400 + ", 0]}}",
        headers={"Content-Type": "application/json"},
    )

    assert answer.status_code == 400
    assert "a placement is saved with `name`" in answer.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]


def test_a_name_with_a_null_character_names_no_file(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    saved = page.post("/api/placement", json={"name": "a\0b.toml", "moves": {"b": [1, 2]}})
    loaded = page.post("/api/circuit", json={"path": "a\0b.py"})

    assert saved.status_code == 400 and "names no placement file" in saved.json()["error"]
    assert loaded.status_code == 400 and "null character" in loaded.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]
    assert page.get("/api/circuit").json()["source"] == "mine.py"


def test_a_toml_python_cannot_read_and_a_file_left_unfinished_are_not_offered(
    tmp_path: Path,
) -> None:
    (tmp_path / "mine.py").write_text(_CIRCUIT)
    (tmp_path / "huge.toml").write_text('circuit = "mine.py"\n[place.b]\nx = 1' + "0" * 5000 + "\n")
    (tmp_path / ".by_hand.toml.0a1b2c3d.unfinished").write_text(_MINE_BY_HAND)

    offered = circuits_to_pick(tmp_path)

    assert [name for name in offered if not name.isidentifier()] == ["mine.py"]


def test_a_placement_is_not_saved_over_a_directory_a_link_or_a_toml_that_holds_more(
    page, tmp_path
) -> None:
    Path("folder.toml").mkdir()
    # the page follows a link to the file it names; that file is what must be a placement file
    Path("flags_of_something.toml").write_text("[flags]\ncrossings = true\n")
    Path("linked.toml").symlink_to("flags_of_something.toml")
    Path("more.toml").write_text('circuit = "mine.py"\n\n[tool]\nkeep = "this"\n')
    page.post("/api/circuit", json={"path": "mine.py"})
    as_it_was = _everything_in(tmp_path)

    for name in ("folder", "linked", "more"):
        answer = page.post(
            "/api/placement", json={"name": name, "moves": {"b": [5, -10]}, "replace": True}
        )
        assert answer.status_code == 400, name
        assert "the file that is there is no placement file" in answer.json()["error"], name

    assert _everything_in(tmp_path) == as_it_was
    assert Path("folder.toml").is_dir() and Path("linked.toml").is_symlink()
    assert page.get("/api/circuit").json()["source"] == "mine.py"


def test_a_move_keeps_the_turn_and_the_mirror_the_loaded_placement_file_says(
    page, tmp_path
) -> None:
    Path("turned.toml").write_text(
        'circuit = "mine.py"\n\n[place.b]\nx = 125.0\ny = 50.0\nrotation = 90.0\nmirror = true\n'
    )
    page.post("/api/circuit", json={"path": "turned.toml"})

    answer = page.post(
        "/api/placement", json={"name": "again", "moves": {"b": [1, 2], "a": [3, 0]}}
    )

    assert answer.status_code == 200, answer.text
    assert read_placement_file(tmp_path / "again.toml") == PlacementFile(
        "mine.py", {"b": Place(126.0, 52.0, 90.0, True), "a": (3.0, 0.0)}
    )
    (b,) = (entry for entry in answer.json()["circuit"]["instances"] if entry["name"] == "b")
    assert (b["angle"], b["mirror"]) != (0.0, False)


# --- turned and mirrored on the page ----------------------------------------

_WITH_AN_MMI = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    schematic.add_instance(
        "a", Instance(component="straight", settings={"length": 20}), Placement(x=0, y=0)
    )
    # a kind whose box does not begin at its origin, placed turned and mirrored already
    schematic.add_instance("b", Instance(component="mmi1x2"), Placement(%s))
    schematic.add_instance("c", Instance(component="bend_euler"), Placement(x=200, y=-40))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    schematic.add_net(Net(p1="b,o2", p2="c,o1", name="n1"))
    return schematic
"""


def _drawn(answer, name: str) -> tuple[float, float, float, bool]:
    (entry,) = (e for e in answer.json()["circuit"]["instances"] if e["name"] == name)
    return entry["x"], entry["y"], entry["angle"], entry["mirror"]


@pytest.mark.parametrize("placed", ["x=120, y=60", "x=120, y=60, rotation=90, mirror=True"])
@pytest.mark.parametrize("angle", [0.0, 90.0, 180.0, 270.0])
@pytest.mark.parametrize("mirror", [False, True])
def test_a_turned_component_is_saved_so_that_it_is_drawn_where_the_page_had_it(
    page, tmp_path, placed: str, angle: float, mirror: bool
) -> None:
    """The page says where it draws the component; the file says what the schematic needs for that."""
    Path("kinds.py").write_text(_WITH_AN_MMI % placed)
    loaded = page.post("/api/circuit", json={"path": "kinds.py"})
    x, y, _angle, _mirror = _drawn(loaded, "b")
    others = {name: _drawn(loaded, name) for name in ("a", "c")}

    answer = page.post(
        "/api/placement",
        json={"name": "turned", "moves": {"b": [7, -3]}, "turns": {"b": [angle, mirror]}},
    )

    assert answer.status_code == 200, answer.text
    assert _drawn(answer, "b") == (x + 7, y - 3, angle, mirror)
    assert {name: _drawn(answer, name) for name in ("a", "c")} == others
    place = read_placement_file(tmp_path / "turned.toml").places["b"]
    assert place.rotation is not None and place.mirror is not None
    assert set(read_placement_file(tmp_path / "turned.toml").places) == {"b"}


def test_a_component_turned_in_its_place_and_one_only_moved_are_saved_together(
    page, tmp_path
) -> None:
    Path("kinds.py").write_text(_WITH_AN_MMI % "x=120, y=60")
    loaded = page.post("/api/circuit", json={"path": "kinds.py"})
    b, c = _drawn(loaded, "b"), _drawn(loaded, "c")

    answer = page.post(
        "/api/placement",
        json={"name": "both", "moves": {"c": [5, 5]}, "turns": {"b": [90, False]}},
    )

    assert answer.status_code == 200, answer.text
    assert _drawn(answer, "b") == (b[0], b[1], 90.0, False)
    assert _drawn(answer, "c") == (c[0] + 5, c[1] + 5, c[2], c[3])
    places = read_placement_file(tmp_path / "both.toml").places
    assert places["b"] == Place(120.0, 60.0, 90.0, False)
    # only moved: what the file does not say of it stays as the circuit has it
    assert places["c"] == Place(205.0, -35.0)

    # saved again from that file with nothing new: the turn stays said, and nothing moves
    again = page.post("/api/placement", json={"name": "again", "moves": {"c": [1, 0]}})

    assert again.status_code == 200, again.text
    assert _drawn(again, "b") == (b[0], b[1], 90.0, False)
    assert read_placement_file(tmp_path / "again.toml").places["b"] == Place(
        120.0, 60.0, 90.0, False
    )


@pytest.mark.parametrize(
    "turns",
    [
        ["b", 90, False],
        {"b": [90]},
        {"b": [90, 0]},
        {"b": ["90", False]},
        {"b": [True, False]},
        {"b": {"angle": 90, "mirror": False}},
    ],
)
def test_turns_that_are_not_of_the_form_save_nothing(page, tmp_path, turns) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post("/api/placement", json={"name": "by_hand", "moves": {}, "turns": turns})

    assert answer.status_code == 400
    assert "may hold `turns`" in answer.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]


def test_a_turn_of_an_instance_the_circuit_does_not_have_saves_nothing(page, tmp_path) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})

    answer = page.post(
        "/api/placement", json={"name": "by_hand", "moves": {}, "turns": {"z": [90, False]}}
    )

    assert answer.status_code == 400
    assert "the circuit has no instance 'z'" in answer.json()["error"]
    assert _files_of(tmp_path) == ["mine.py"]


def test_an_instance_placed_by_a_point_of_its_box_is_not_turned_by_hand(
    tmp_path: Path, monkeypatch
) -> None:
    monkeypatch.chdir(tmp_path)
    Path("anchored.py").write_text(_WITH_AN_MMI % 'x=120, y=60, port="ce"')
    turn = Turn(x=120.0, y=60.0, angle=90.0, mirror=False, cell_left=-10.0)

    with pytest.raises(
        CircuitError, match=r"\(port='ce'\) and cannot be turned or mirrored by hand"
    ):
        placement_of_moves("anchored.py", {}, tmp_path / "x.toml", {"b": turn})

    # moved it is, as before
    moved = placement_of_moves("anchored.py", {"b": (1.0, 2.0)}, tmp_path / "x.toml")
    assert moved.places == {"b": Place(121.0, 62.0)}


def test_the_page_is_told_which_instances_are_not_turned_and_why(page, tmp_path: Path) -> None:
    """What the page is told at loading is what a save of that turn is refused with."""
    (tmp_path / "held.py").write_text(_WITH_AN_MMI % 'x=120, y=60, port="ce"')
    turn = Turn(x=120.0, y=60.0, angle=90.0, mirror=False, cell_left=-10.0)

    placing = page.post("/api/circuit", json={"path": "held.py"}).json()["placing"]

    assert placing["not_turned"] == {
        "b": "the place of 'b' is given for a point of its box (port='ce') and cannot be "
        "turned or mirrored by hand"
    }
    with pytest.raises(CircuitError) as refused:
        placement_of_moves("held.py", {}, tmp_path / "x.toml", {"b": turn})
    assert str(refused.value) == placing["not_turned"]["b"]


@pytest.mark.parametrize(
    ("placement", "says"),
    [
        ('x="a,o2", y=60', "a place given relative to another instance (x='a,o2', y=60.0)"),
        ('x=120, y=60, port="o1"', "port='o1' of a placement is not read"),
        ("x=120, y=60, dx=3", "a shift of a placement (dx=3.0, dy=0) is not read"),
        ("x=120, y=60, xmin=5", "xmin=5.0 of a placement is not read"),
    ],
)
def test_a_circuit_whose_placement_is_not_read_is_refused_by_the_page_and_by_a_save(
    page, tmp_path: Path, placement: str, says: str
) -> None:
    """Issue 283: the first two were an answer 500 with a traceback in the log, the other
    two were shown with the instance where the circuit does not have it."""
    page.post("/api/circuit", json={"path": "mine.py"})
    (tmp_path / "held.py").write_text(_WITH_AN_MMI % placement)

    answer = page.post("/api/circuit", json={"path": "held.py"})

    assert answer.status_code == 400 and answer.json()["kind"] == "CircuitContentError"
    assert answer.json()["error"].startswith("instance 'b': ") and says in answer.json()["error"]
    with pytest.raises(CircuitError) as refused:
        placement_of_moves("held.py", {"b": (1.0, 2.0)}, tmp_path / "x.toml")
    assert str(refused.value) == answer.json()["error"]
    turn = Turn(x=120.0, y=60.0, angle=90.0, mirror=False, cell_left=-10.0)
    with pytest.raises(CircuitError) as refused:
        placement_of_moves("held.py", {}, tmp_path / "x.toml", {"b": turn})
    assert str(refused.value) == answer.json()["error"]

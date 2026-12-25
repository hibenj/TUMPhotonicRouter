"""A placement file: its form, what is refused, and that it is the circuit with its places.

Decision 0026 and design note 0012: a circuit placed by hand is saved as
a `.toml` that names the circuit and holds places for some of its
instances; the reader takes it as a third source.
"""

from __future__ import annotations

import os
import stat
import sys
from pathlib import Path

import klayout.db as kdb
import photonic_router
import pytest
from photonic_router.__main__ import main as command
from photonic_router.circuits import CircuitError, find_circuit, read_circuit
from photonic_router.circuits.placement_file import (
    Place,
    PlacementFile,
    read_placement_file,
    text_of,
    write_placement_file,
)
from photonic_router.flow_options import FlowOptions, OutputOptions
from photonic_router.run_arguments import loading_options
from photonic_router.ui.server import Session

_CIRCUIT = "benes_4x4_flat"
_MOVED = "in_3"

_CIRCUIT_FILE = """from gdsfactory.schematic import Placement, Schematic

NODE_TYPES = {"a": "input"}
_ONE = Schematic()
_ONE.placements["a"] = Placement(x=1.0, y=2.0)
_ONE.placements["b"] = Placement(x=3.0, y=4.0)


def build_schematic():
    return _ONE
"""


@pytest.fixture
def benchmarks_package(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """A `benchmarks` package of this test's own with the circuit `c`, first on the import path."""
    package = tmp_path / "benchmarks"
    package.mkdir()
    (package / "__init__.py").write_text("", encoding="utf-8")
    (package / "c.py").write_text(_CIRCUIT_FILE, encoding="utf-8")
    monkeypatch.syspath_prepend(str(tmp_path))
    for name in [name for name in sys.modules if name.split(".")[0] == "benchmarks"]:
        monkeypatch.delitem(sys.modules, name)
    return package


def _file(folder: Path, text: str, name: str = "by_hand.toml") -> Path:
    file = folder / name
    file.write_text(text, encoding="utf-8")
    return file


# --- the form -----------------------------------------------------------


def test_a_placement_file_says_its_circuit_and_its_places_in_file_order(tmp_path: Path) -> None:
    file = _file(
        tmp_path,
        'circuit = "c"\n\n[place.b]\nx = 120\ny = -35.5\n\n[place."a.b c"]\nx = 0.0\ny = 1e2\n',
    )

    read = read_placement_file(file)

    assert read.circuit == "c"
    assert list(read.places.items()) == [("b", Place(120.0, -35.5)), ("a.b c", Place(0.0, 100.0))]


def test_a_placement_file_without_places_is_its_circuit_as_it_is(tmp_path: Path) -> None:
    assert read_placement_file(_file(tmp_path, 'circuit = "c"\n')) == PlacementFile("c", {})


@pytest.mark.parametrize(
    "placement",
    [
        PlacementFile("c"),
        PlacementFile("benes_4x4_flat", {"in_3": (-20.0, -60.0), "sw_s0_0__mmi_in": (0.1, 1e-7)}),
        PlacementFile('a "quoted" \\ path/mine.py', {"a.b": (1.0, 2.0), 'q"uote': (3.0, 4.0)}),
        PlacementFile("c", {"käse": (1.0, 2.0), "tab\there": (0.0, -0.0), "": (5.0, 6.0)}),
    ],
)
def test_what_is_written_is_read_again_as_it_was(tmp_path: Path, placement: PlacementFile) -> None:
    file = tmp_path / "saved.toml"

    write_placement_file(file, placement)

    assert read_placement_file(file) == placement
    assert file.read_text(encoding="utf-8") == text_of(placement)
    assert [entry.name for entry in tmp_path.iterdir()] == ["saved.toml"]


def test_the_text_of_a_placement_file_is_the_form_of_the_note() -> None:
    placement = PlacementFile("benes_4x4_flat", {"sw_s0_0__mmi_in": (120.0, -35.0)})

    assert text_of(placement) == (
        'circuit = "benes_4x4_flat"\n\n[place.sw_s0_0__mmi_in]\nx = 120.0\ny = -35.0\n'
    )


# --- what the reader of the form refuses --------------------------------


@pytest.mark.parametrize(
    ("text", "message"),
    [
        (
            "[flags]\ncrossings = true\n",
            r"by_hand\.toml: a \.toml given as a circuit is a placement",
        ),
        ("circuit = 3\n", r"by_hand\.toml:1: 'circuit' must be the name or the path .* it is 3"),
        ('circuit = " "\n', r"by_hand\.toml:1: 'circuit' must be the name"),
        (
            'circuit = "c"\n[flags]\na = 1\n',
            r"by_hand\.toml:2: 'flags' is not known; a placement file holds 'circuit' and",
        ),
        ('circuit = "c"\nplaces = 1\n', r"by_hand\.toml:2: 'places' is not known"),
        ('circuit = "c"\nplace = 1\n', r"by_hand\.toml:2: 'place' must hold one table .* it is 1"),
        (
            'circuit = "c"\n[place]\na = 1\n',
            r"by_hand\.toml: the place of 'a' must be a table with x and y \(\[place\.a\]\), it is 1",
        ),
        (
            'circuit = "c"\n\n[place.a]\nx = 1\ny = 2\nport = "o1"\n',
            r"by_hand\.toml:3: 'port' is not known in the place of 'a'",
        ),
        (
            'circuit = "c"\n[place.b]\nx=1\ny=2\n[place.a]\nx = 1\n',
            r"by_hand\.toml:5: the place of 'a' has no y",
        ),
        ('circuit = "c"\n[place.a]\ny = 1\n', r"by_hand\.toml:2: the place of 'a' has no x"),
        (
            'circuit = "c"\n[place.a]\nx = "1"\ny = 2\n',
            r"by_hand\.toml:2: x of 'a' must be a finite number in micrometres, it is '1'",
        ),
        (
            'circuit = "c"\n[place.a]\nx = 1\ny = true\n',
            r"by_hand\.toml:2: y of 'a' must be a finite number in micrometres, it is true",
        ),
        (
            'circuit = "c"\n[place.a]\nx = inf\ny = 2\n',
            r"by_hand\.toml:2: x of 'a' must be a finite number in micrometres, it is inf",
        ),
        (
            'circuit = "c"\n[place."a b"]\nx = nan\ny = 2\n',
            r"by_hand\.toml:2: x of 'a b' must be a finite number",
        ),
        ('circuit = "c"\n[place.a\n', r"by_hand\.toml: not valid TOML: "),
    ],
)
def test_a_file_that_is_not_of_the_form_is_refused_with_its_line(
    tmp_path: Path, text: str, message: str
) -> None:
    with pytest.raises(CircuitError, match=message):
        read_placement_file(_file(tmp_path, text))


def test_a_file_that_cannot_be_read_is_refused(tmp_path: Path) -> None:
    with pytest.raises(CircuitError, match=r"gone\.toml: cannot be read: No such file"):
        read_placement_file(tmp_path / "gone.toml")
    (tmp_path / "bytes.toml").write_bytes(b"circuit = \xff\n")
    with pytest.raises(CircuitError, match=r"bytes\.toml: not valid TOML"):
        read_placement_file(tmp_path / "bytes.toml")


# --- what the writer refuses --------------------------------------------


@pytest.mark.parametrize(
    ("name", "message"),
    [
        ("saved.txt", r"saved\.txt: a placement file ends in \.toml"),
        ("my-file.toml", r"letters, digits and '_', which 'my-file' is not"),
        ("a.b.toml", r"letters, digits and '_', which 'a\.b' is not"),
        ("c.toml", r"c\.toml: a placement file has a name of its own; this one has the name of"),
    ],
)
def test_a_name_that_no_run_could_take_is_not_written(
    tmp_path: Path, name: str, message: str
) -> None:
    with pytest.raises(CircuitError, match=message):
        write_placement_file(tmp_path / name, PlacementFile("c"))

    assert list(tmp_path.iterdir()) == []


def test_the_name_of_a_circuit_given_by_its_path_is_not_taken_either(tmp_path: Path) -> None:
    with pytest.raises(CircuitError, match=r"has the name of its circuit, 'mine'"):
        write_placement_file(tmp_path / "mine.toml", PlacementFile("elsewhere/mine.py"))


@pytest.mark.parametrize("ending", [".py", ".gds"])
def test_the_file_beside_a_circuit_of_its_name_is_never_written(
    tmp_path: Path, ending: str
) -> None:
    (tmp_path / f"mine{ending}").write_text("", encoding="utf-8")
    defaults = _file(tmp_path, "[flags]\ncrossings = true\n", "mine.toml")

    with pytest.raises(CircuitError, match=rf"flags and settings of the circuit 'mine\{ending}'"):
        write_placement_file(defaults, PlacementFile("c"))

    assert defaults.read_text(encoding="utf-8") == "[flags]\ncrossings = true\n"


@pytest.mark.parametrize("there", ["[flags]\ncrossings = true\n", "no toml [", ""])
def test_a_placement_is_never_saved_over_a_file_that_is_none(tmp_path: Path, there: str) -> None:
    other = _file(tmp_path, there, "other.toml")

    with pytest.raises(CircuitError, match=r"other\.toml: not written: the file that is there"):
        write_placement_file(other, PlacementFile("c", {"a": (1.0, 2.0)}))

    assert other.read_text(encoding="utf-8") == there
    assert [entry.name for entry in tmp_path.iterdir()] == ["other.toml"]


def test_a_placement_file_that_is_there_is_written_over(tmp_path: Path) -> None:
    file = tmp_path / "saved.toml"
    write_placement_file(file, PlacementFile("c", {"a": (1.0, 2.0)}))

    write_placement_file(file, PlacementFile("c", {"b": (3.0, 4.0)}))

    assert read_placement_file(file) == PlacementFile("c", {"b": (3.0, 4.0)})


@pytest.mark.skipif(os.name != "posix", reason="the modes of POSIX")
def test_a_written_file_can_be_read_as_any_file_the_process_makes_and_keeps_its_mode(
    tmp_path: Path,
) -> None:
    mask = os.umask(0o022)
    try:
        file = tmp_path / "saved.toml"
        write_placement_file(file, PlacementFile("c"))
        assert stat.S_IMODE(file.stat().st_mode) == 0o644

        file.chmod(0o660)
        write_placement_file(file, PlacementFile("c", {"a": (1.0, 2.0)}))
        assert stat.S_IMODE(file.stat().st_mode) == 0o660
    finally:
        os.umask(mask)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), True, "1"])
def test_a_place_that_is_no_finite_number_is_not_written(tmp_path: Path, value: object) -> None:
    placement = PlacementFile("c", {"a": (1.0, value)})  # type: ignore[dict-item]

    with pytest.raises(CircuitError, match=r"saved\.toml: not written: y of 'a' must be a finite"):
        write_placement_file(tmp_path / "saved.toml", placement)

    assert list(tmp_path.iterdir()) == []


@pytest.mark.skipif(
    os.name != "posix" or os.geteuid() == 0, reason="needs a directory it may not write"
)
def test_a_directory_that_cannot_be_written_is_said_and_nothing_is_left(tmp_path: Path) -> None:
    folder = tmp_path / "read_only"
    folder.mkdir()
    folder.chmod(stat.S_IRUSR | stat.S_IXUSR)
    try:
        with pytest.raises(
            CircuitError, match=r"saved\.toml: cannot be written: Permission denied"
        ):
            write_placement_file(folder / "saved.toml", PlacementFile("c"))
        assert list(folder.iterdir()) == []
    finally:
        folder.chmod(stat.S_IRWXU)


# --- the reader of circuits takes one as a source -----------------------


def test_a_placement_file_is_its_circuit_under_its_own_name_with_the_circuits_defaults(
    benchmarks_package: Path, tmp_path: Path
) -> None:
    (benchmarks_package / "c.toml").write_text(
        "[flags]\ncrossings = true\n\n[config]\nrouter.search.weight = 0.5\n", encoding="utf-8"
    )
    file = _file(tmp_path, 'circuit = "c"\n\n[place.b]\nx = 30.0\ny = -4.5\n')

    source = find_circuit(str(file))
    circuit = source.read()

    assert (source.name, source.file) == ("by_hand", file.resolve())
    assert (dict(source.flags), dict(source.settings)) == (
        {"crossings": "true"},
        {"router.search.weight": "0.5"},
    )
    assert circuit.name == "by_hand"
    assert circuit.tables.node_types == {"a": "input"}
    placements = circuit.schematic.placements
    assert [(placements[name].x, placements[name].y) for name in ("a", "b")] == [
        (1.0, 2.0),
        (30.0, -4.5),
    ]


def test_the_circuit_itself_is_not_moved_by_reading_a_placement_file(
    benchmarks_package: Path, tmp_path: Path
) -> None:
    # the module hands out one schematic to every caller
    file = _file(tmp_path, 'circuit = "c"\n\n[place.b]\nx = 30.0\ny = -4.5\n')

    read_circuit(str(file))

    own = read_circuit("c").schematic.placements["b"]
    assert (own.x, own.y) == (3.0, 4.0)


def test_finding_a_placement_file_builds_nothing(benchmarks_package: Path, tmp_path: Path) -> None:
    (benchmarks_package / "c.py").write_text("raise RuntimeError('built')\n", encoding="utf-8")
    file = _file(tmp_path, 'circuit = "c"\n')

    source = find_circuit(str(file))

    with pytest.raises(RuntimeError, match="built"):
        source.read()


def test_a_python_file_is_named_from_where_the_placement_file_lies(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    folder = tmp_path / "work"
    (folder / "circuits").mkdir(parents=True)
    (folder / "circuits" / "mine.py").write_text(_CIRCUIT_FILE, encoding="utf-8")
    (folder / "circuits" / "mine.toml").write_text("[flags]\ncrossings = true\n", encoding="utf-8")
    relative = _file(folder, 'circuit = "circuits/mine.py"\n[place.a]\nx = 7\ny = 8\n')
    absolute = _file(
        tmp_path, f'circuit = "{folder / "circuits" / "mine.py"}"\n', "from_elsewhere.toml"
    )
    monkeypatch.chdir(tmp_path)

    by_relative = find_circuit("work/by_hand.toml")
    by_absolute = find_circuit(str(absolute))

    assert dict(by_relative.flags) == dict(by_absolute.flags) == {"crossings": "true"}
    assert by_relative.file == relative.resolve()
    placed = by_relative.read().schematic.placements["a"]
    assert (placed.x, placed.y) == (7.0, 8.0)
    assert by_absolute.read().name == "from_elsewhere"


def test_the_command_line_names_a_placement_file_by_its_stem_and_keeps_its_path(
    benchmarks_package: Path, tmp_path: Path
) -> None:
    file = _file(tmp_path, 'circuit = "c"\n')

    options = loading_options(str(file))

    assert (options.benchmark_name, options.circuit_file) == ("by_hand", file.resolve())
    assert options.source == str(file.resolve())


@pytest.mark.parametrize(
    ("text", "message"),
    [
        (
            'circuit = "c"\n\n[place.b]\nx = 1\ny = 2\n\n[place.bb]\nx = 1\ny = 2\n',
            r"by_hand\.toml:7: the circuit has no instance 'bb'; did you mean 'b'\?",
        ),
        (
            'circuit = "c"\n[place.something_else_entirely]\nx = 1\ny = 2\n',
            r"by_hand\.toml:2: the circuit has no instance 'something_else_entirely' \(it has 2\)",
        ),
        (
            '# saved by hand\ncircuit = "no_such_circuit"\n',
            r"by_hand\.toml:2: circuit 'no_such_circuit' not found: there is no benchmarks/",
        ),
    ],
)
def test_what_does_not_fit_the_circuit_is_refused_when_it_is_built(
    benchmarks_package: Path, tmp_path: Path, text: str, message: str
) -> None:
    source = find_circuit(str(_file(tmp_path, text)))

    with pytest.raises(CircuitError, match=message):
        source.read()


@pytest.mark.parametrize(
    ("text", "message"),
    [
        (
            'circuit = "other.toml"\n',
            r"by_hand\.toml:1: 'circuit' names a placement file, 'other\.toml'; it must name",
        ),
        (
            'circuit = "chip.gds"\n',
            r"by_hand\.toml:1: 'circuit' names a GDS, 'chip\.gds'; .* is not built \(issue 42\)",
        ),
        (
            'circuit = "gone/mine.py"\n',
            r"by_hand\.toml:1: circuit file '.*gone/mine\.py' not found",
        ),
    ],
)
def test_a_circuit_a_placement_file_cannot_name_is_refused_when_it_is_found(
    tmp_path: Path, text: str, message: str
) -> None:
    with pytest.raises(CircuitError, match=message):
        find_circuit(str(_file(tmp_path, text)))


def test_a_placement_file_with_the_name_of_its_circuit_is_refused(
    benchmarks_package: Path, tmp_path: Path
) -> None:
    file = _file(tmp_path, 'circuit = "c"\n', "c.toml")

    with pytest.raises(CircuitError, match=r"c\.toml: a placement file has a name of its own"):
        find_circuit(str(file))


def test_the_defaults_of_a_circuit_are_no_placement_file(tmp_path: Path) -> None:
    (tmp_path / "mine.py").write_text(_CIRCUIT_FILE, encoding="utf-8")
    without = _file(tmp_path, "[flags]\ncrossings = true\n", "mine.toml")

    with pytest.raises(CircuitError, match=r"flags and settings of the circuit 'mine\.py' beside"):
        find_circuit(str(without))

    without.write_text('circuit = "mine.py"\n', encoding="utf-8")
    with pytest.raises(CircuitError, match=r"flags and settings of the circuit 'mine\.py' beside"):
        find_circuit(str(without))
    with pytest.raises(CircuitError, match=r"mine\.toml: 'circuit' is not known"):
        find_circuit(str(tmp_path / "mine.py"))


def test_a_placement_file_that_is_not_there_is_not_found(tmp_path: Path) -> None:
    with pytest.raises(CircuitError, match=r"circuit file '.*gone\.toml' not found"):
        find_circuit(str(tmp_path / "gone.toml"))


def test_the_page_loads_a_placement_file_with_its_places(tmp_path: Path) -> None:
    file = tmp_path / "moved.toml"
    write_placement_file(file, PlacementFile(_CIRCUIT, {_MOVED: (-20.0, -60.0)}))
    own = {entry["name"]: entry for entry in Session().load(_CIRCUIT)["instances"]}

    loaded = {entry["name"]: entry for entry in Session().load(str(file))["instances"]}

    assert loaded.keys() == own.keys()
    differing = {name for name in own if own[name] != loaded[name]}
    assert differing == {_MOVED}
    assert loaded[_MOVED]["x"] - own[_MOVED]["x"] == pytest.approx(-20.0)
    assert loaded[_MOVED]["y"] - own[_MOVED]["y"] == pytest.approx(-15.0)


# --- end to end ---------------------------------------------------------


def _layout(file: Path) -> kdb.Layout:
    layout = kdb.Layout()
    layout.read(str(file))
    return layout


def _places(layout: kdb.Layout) -> dict[str, tuple[float, float]]:
    """Instance name to its place in the top cell, for the instances that carry a name."""
    return {
        str(instance.property(0)): (instance.dtrans.disp.x, instance.dtrans.disp.y)
        for instance in layout.top_cell().each_inst()
    }


def _xor_area(one: kdb.Layout, other: kdb.Layout) -> tuple[int, int]:
    """The area of the XOR of two layouts over every layer either holds, and how many those are."""
    layers = {
        (info.layer, info.datatype)
        for layout in (one, other)
        for info in (layout.get_info(index) for index in layout.layer_indexes())
    }
    area = 0
    for layer, datatype in layers:
        first = kdb.Region(one.top_cell().begin_shapes_rec(one.layer(layer, datatype)))
        second = kdb.Region(other.top_cell().begin_shapes_rec(other.layer(layer, datatype)))
        area += (first ^ second).area()
    return area, len(layers)


@pytest.fixture(scope="module")
def routed(tmp_path_factory: pytest.TempPathFactory) -> dict[str, Path]:
    """The circuit, a placement file that moves nothing and one that moves an instance, routed."""
    folder = tmp_path_factory.mktemp("placed")
    write_placement_file(folder / "unmoved.toml", PlacementFile(_CIRCUIT))
    write_placement_file(folder / "moved.toml", PlacementFile(_CIRCUIT, {_MOVED: (-20.0, -60.0)}))
    options = FlowOptions(output=OutputOptions(directory=folder / "out"))
    written = {}
    for name, source in (
        ("circuit", Path(photonic_router.__file__).parents[2] / "benchmarks" / f"{_CIRCUIT}.py"),
        ("unmoved", folder / "unmoved.toml"),
        ("moved", folder / "moved.toml"),
    ):
        result = photonic_router.run_file(source, options=options)
        assert result.ok and result.gds_file is not None, result.error
        written[name] = result.gds_file
    written["moved_source"] = folder / "moved.toml"
    return written


@pytest.mark.e2e
def test_a_placement_file_that_moves_nothing_routes_to_the_layout_of_its_circuit(routed) -> None:
    assert routed["unmoved"].name == "routed_unmoved.gds"
    assert routed["circuit"].name == f"routed_{_CIRCUIT}.gds"

    area, layers = _xor_area(_layout(routed["circuit"]), _layout(routed["unmoved"]))

    assert (area, layers > 0) == (0, True)


@pytest.mark.e2e
def test_a_moved_instance_stands_at_its_place_in_the_written_layout(routed) -> None:
    own, moved = _places(_layout(routed["circuit"])), _places(_layout(routed["moved"]))

    assert moved[_MOVED][0] - own[_MOVED][0] == pytest.approx(-20.0)
    assert moved[_MOVED][1] - own[_MOVED][1] == pytest.approx(-15.0)
    kept = [name for name in own if name != _MOVED and not name.startswith("crossing_")]
    assert len(kept) == 31
    assert all(moved[name] == own[name] for name in kept)
    assert _xor_area(_layout(routed["circuit"]), _layout(routed["moved"]))[0] > 0


@pytest.mark.e2e
def test_the_checks_of_a_written_file_take_the_placement_file_as_the_circuit(
    routed, capsys: pytest.CaptureFixture[str]
) -> None:
    source = str(routed["moved_source"])

    assert _exit_code(["connectivity", source, str(routed["moved"])]) == 0
    assert _exit_code(["lengths", source, str(routed["moved"])]) == 0
    assert "measured=40 not_measured=0" in capsys.readouterr().out.splitlines()[-1]


def _exit_code(arguments: list[str]) -> object:
    with pytest.raises(SystemExit) as ended:
        command(arguments)
    return ended.value.code


# --- the review of the page and the server (follow-up) ---------------------


@pytest.mark.parametrize("digits", [400, 5000])
def test_a_whole_number_no_place_can_be_is_refused_and_not_thrown(
    tmp_path: Path, digits: int
) -> None:
    """A whole number too large for a float, and one Python does not read at all, are no place."""
    file = _file(tmp_path, f'circuit = "c"\n\n[place.a]\nx = 1{"0" * digits}\ny = 0\n')

    with pytest.raises(CircuitError) as refused:
        read_placement_file(file)

    said = str(refused.value)
    assert "by_hand.toml" in said and len(said) < 400
    assert "must be a finite number" in said or "not valid TOML" in said


def test_a_place_too_large_for_a_float_is_not_written(tmp_path: Path) -> None:
    file = tmp_path / "saved.toml"

    with pytest.raises(CircuitError, match="x of 'a' must be a finite number") as refused:
        write_placement_file(file, PlacementFile("c", {"a": (10**400, 0.0)}))

    assert "a whole number of more than 40 digits" in str(refused.value)
    assert list(tmp_path.iterdir()) == []


def test_a_placement_is_not_saved_over_a_directory_or_through_a_link_to_another_file(
    tmp_path: Path,
) -> None:
    (tmp_path / "folder.toml").mkdir()
    flags = _file(tmp_path, "[flags]\ncrossings = true\n", "flags_of_something")
    (tmp_path / "linked.toml").symlink_to(flags)

    for name in ("folder.toml", "linked.toml"):
        with pytest.raises(CircuitError, match="not written: the file that is there"):
            write_placement_file(tmp_path / name, PlacementFile("c", {"a": (1.0, 2.0)}))

    assert (tmp_path / "folder.toml").is_dir() and (tmp_path / "linked.toml").is_symlink()
    assert flags.read_text(encoding="utf-8") == "[flags]\ncrossings = true\n"
    assert sorted(entry.name for entry in tmp_path.iterdir()) == [
        "flags_of_something",
        "folder.toml",
        "linked.toml",
    ]


def test_a_toml_that_says_circuit_and_more_is_no_placement_file_and_is_not_written_over(
    tmp_path: Path,
) -> None:
    there = 'circuit = "c"\n\n[tool]\nkeep = "this"\n'
    other = _file(tmp_path, there, "other.toml")

    with pytest.raises(CircuitError, match="'tool' is not known"):
        write_placement_file(other, PlacementFile("c", {"a": (1.0, 2.0)}))

    assert other.read_text(encoding="utf-8") == there


def test_a_write_that_fails_at_its_last_step_leaves_the_file_as_it_was_and_nothing_beside_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    file = tmp_path / "saved.toml"
    write_placement_file(file, PlacementFile("c", {"a": (1.0, 2.0)}))
    seen: list[list[str]] = []

    def fails(self: Path, target: Path) -> Path:
        seen.append(sorted(entry.name for entry in tmp_path.iterdir()))
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(Path, "replace", fails)

    with pytest.raises(CircuitError, match="cannot be written: No space left on device"):
        write_placement_file(file, PlacementFile("c", {"b": (3.0, 4.0)}))

    assert read_placement_file(file) == PlacementFile("c", {"a": (1.0, 2.0)})
    assert [entry.name for entry in tmp_path.iterdir()] == ["saved.toml"]
    # until it is whole the text lies under a name that is no placement file and is offered nowhere
    ((unfinished, whole),) = seen
    assert whole == "saved.toml"
    assert unfinished.startswith(".saved.toml.") and unfinished.endswith(".unfinished")


@pytest.mark.skipif(os.name != "posix", reason="the modes of POSIX")
def test_writing_does_not_touch_the_mask_of_the_process(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Another thread that makes a file meanwhile gets the mode it would have had."""
    mask = os.umask(0o027)
    try:

        def touched(_mask: int) -> int:
            raise AssertionError("the mask of the process was set")

        monkeypatch.setattr(os, "umask", touched)
        file = tmp_path / "saved.toml"
        write_placement_file(file, PlacementFile("c"))
        assert stat.S_IMODE(file.stat().st_mode) == 0o640
    finally:
        monkeypatch.undo()
        os.umask(mask)


@pytest.mark.parametrize("source", ["a\0b.py", "a\0b.gds", "a\0b.toml", "a\0b"])
def test_a_name_with_a_null_character_is_no_circuit(source: str) -> None:
    with pytest.raises(CircuitError, match="no name and no path holds a null character"):
        find_circuit(source)


# --- a place turns and mirrors -------------------------------------------

_TURNED = """
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic


def build_schematic() -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    schematic.add_instance(
        "a", Instance(component="straight", settings={"length": 20}), Placement(x=0, y=0)
    )
    schematic.add_instance("b", Instance(component="bend_euler"), Placement(%s))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="n0"))
    return schematic
"""


def _turned(folder: Path, name: str, placement: str) -> Path:
    return _file(folder, _TURNED % placement, name)


def _of_b(source: Path) -> dict[str, object]:
    """Where the page is told the instance `b` of the circuit `source` stands, and its ports."""
    from photonic_router.ui.circuit_data import circuit_data

    data = circuit_data(read_circuit(str(source)))
    (b,) = (instance for instance in data["instances"] if instance["name"] == "b")
    return {key: b[key] for key in ("x", "y", "angle", "mirror")}


def test_a_place_reads_its_turn_and_its_mirror(tmp_path: Path) -> None:
    file = _file(
        tmp_path,
        'circuit = "c"\n\n[place.a]\nx = 1\ny = 2\nrotation = 90\nmirror = true\n'
        "\n[place.b]\nx = 3\ny = 4\nmirror = false\n\n[place.d]\nx = 5\ny = 6\nrotation = -45.5\n",
    )

    assert read_placement_file(file).places == {
        "a": Place(1.0, 2.0, 90.0, True),
        "b": Place(3.0, 4.0, None, False),
        "d": Place(5.0, 6.0, -45.5, None),
    }


def test_a_place_with_a_turn_and_a_mirror_is_written_and_read_again_equal(tmp_path: Path) -> None:
    placement = PlacementFile(
        "c",
        {
            "a": Place(1.0, 2.0, 270.0, True),
            "b": Place(3.0, 4.0, 0.0, False),  # said, and so not "as the circuit has it"
            "d": (5.0, 6.0),
        },
    )
    file = tmp_path / "saved.toml"

    write_placement_file(file, placement)

    assert read_placement_file(file) == placement
    assert file.read_text(encoding="utf-8") == (
        'circuit = "c"\n\n[place.a]\nx = 1.0\ny = 2.0\nrotation = 270.0\nmirror = true\n'
        "\n[place.b]\nx = 3.0\ny = 4.0\nrotation = 0.0\nmirror = false\n"
        "\n[place.d]\nx = 5.0\ny = 6.0\n"
    )


@pytest.mark.parametrize(
    ("line", "message"),
    [
        ('rotation = "90"', "by_hand.toml:3: rotation of 'a' must be a finite number in degrees"),
        ("rotation = inf", "rotation of 'a' must be a finite number in degrees, it is inf"),
        ("rotation = true", "rotation of 'a' must be a finite number in degrees, it is true"),
        ("rotation = 1" + "0" * 400, "it is a whole number of more than 40 digits"),
        ('mirror = "o1"', "mirror of 'a' must be true or false, it is 'o1'; a mirror at a port"),
        ("mirror = 1", "mirror of 'a' must be true or false, it is 1"),
        ("mirror = 12.5", "mirror of 'a' must be true or false, it is 12.5"),
        (
            "angle = 90",
            (
                "'angle' is not known in the place of 'a'; a place holds x and y in "
                "micrometres, and may hold rotation in degrees and mirror (true or false)"
            ),
        ),
    ],
)
def test_a_turn_that_is_no_number_and_a_mirror_that_is_no_truth_value_are_refused(
    tmp_path: Path, line: str, message: str
) -> None:
    file = _file(tmp_path, f'circuit = "c"\n\n[place.a]\nx = 1\ny = 2\n{line}\n')

    with pytest.raises(CircuitError) as refused:
        read_placement_file(file)

    assert message in str(refused.value)


@pytest.mark.parametrize(
    ("place", "message"),
    [
        (Place(1.0, 2.0, float("nan")), "rotation of 'a' must be a finite number in degrees"),
        (Place(1.0, 2.0, None, "o1"), "mirror of 'a' must be true or false"),
    ],
)
def test_a_place_that_cannot_be_read_again_is_not_written(
    tmp_path: Path, place: Place, message: str
) -> None:
    with pytest.raises(CircuitError, match=message):
        write_placement_file(tmp_path / "saved.toml", PlacementFile("c", {"a": place}))

    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize(
    ("said", "schematic"),
    [
        ("rotation = 90.0", "x=130, y=40, rotation=90"),
        ("rotation = 45.0", "x=130, y=40, rotation=45"),
        ("mirror = true", "x=130, y=40, mirror=True"),
        ("rotation = 270.0\nmirror = true", "x=130, y=40, rotation=270, mirror=True"),
    ],
)
def test_a_turned_place_is_the_circuit_with_that_placement_in_its_schematic(
    tmp_path: Path, said: str, schematic: str
) -> None:
    """The file says what the schematic says: the layout is the one of the circuit written so."""
    _turned(tmp_path, "mine.py", "x=120, y=60")
    written_so = _turned(tmp_path, "written_so.py", schematic)
    file = _file(tmp_path, f'circuit = "mine.py"\n\n[place.b]\nx = 130\ny = 40\n{said}\n')

    assert _of_b(file) == _of_b(written_so)
    assert _of_b(file) != _of_b(tmp_path / "mine.py")


def test_what_a_place_does_not_say_stays_as_the_circuit_has_it(tmp_path: Path) -> None:
    """A file that only moves does not turn back an instance the circuit turns and mirrors."""
    _turned(tmp_path, "mine.py", "x=120, y=60, rotation=90, mirror=True")
    written_so = _turned(tmp_path, "written_so.py", "x=130, y=40, rotation=90, mirror=True")
    back = _turned(tmp_path, "back.py", "x=130, y=40")
    moved = _file(tmp_path, 'circuit = "mine.py"\n\n[place.b]\nx = 130\ny = 40\n', "moved.toml")
    turned_back = _file(
        tmp_path,
        'circuit = "mine.py"\n\n[place.b]\nx = 130\ny = 40\nrotation = 0\nmirror = false\n',
        "turned_back.toml",
    )

    assert _of_b(moved) == _of_b(written_so)
    assert _of_b(turned_back) == _of_b(back) != _of_b(written_so)

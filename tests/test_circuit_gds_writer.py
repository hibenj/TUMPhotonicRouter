"""A circuit written as a GDS with its netlist and `.toml` (`circuits/gds_writer.py`)."""

from __future__ import annotations

import dataclasses
import os
from collections.abc import Callable
from pathlib import Path

import gdsfactory as gf
import klayout.db as kdb
import pytest
import tomllib
from gdsfactory.schematic import Instance, Net, Placement, Schematic
from photonic_router.__main__ import main as command
from photonic_router.benchmark_metadata import resolve_internal_delays_for_instances
from photonic_router.circuits import CircuitError, find_circuit, gds_writer, read_circuit
from photonic_router.circuits.gds_source import OWN_SHAPES_INSTANCE
from photonic_router.circuits.gds_writer import write_circuit
from photonic_router.circuits.reader import Circuit
from photonic_router.records.layout_from_schematic import layout_from_schematic

#: a circuit without a net, whose instances the reader derives nothing for, the Benes circuits
#: flat and of switches, an ADEPT stand-in, a circuit with a `.toml` of
#: flags and settings, and one of more than 100 instances, whose layout hands them out in
#: an order of its own
_CIRCUITS = [
    "heater_lanes_ripup",
    "benes_4x4_flat",
    "benes_8x8",
    "cascade_12_compact",
    "heater_s_mod",
    "cascade_16_compact",
]


def _written(name: str, folder: Path, file_name: str | None = None) -> Path:
    source = find_circuit(name)
    gds_file = folder / f"{file_name or Path(name).stem}.gds"
    write_circuit(gds_file, source.read(), flags=source.flags, settings=source.settings)
    return gds_file


@pytest.fixture(scope="module")
def written_once(tmp_path_factory: pytest.TempPathFactory) -> Callable[[str], Path]:
    """A public circuit written once for the module, each into a folder of its own; for
    the tests that only read what was written."""
    files: dict[str, Path] = {}

    def of(name: str) -> Path:
        if name not in files:
            files[name] = _written(name, tmp_path_factory.mktemp(name))
        return files[name]

    return of


def test_the_writer_hands_back_the_entries_it_wrote(tmp_path: Path) -> None:
    """What the writer adds to the tables is said to the caller, not only written."""
    benes, cascade = find_circuit("benes_4x4_flat"), find_circuit("cascade_12_compact")

    added = write_circuit(tmp_path / "benes.gds", benes.read(), flags=benes.flags)
    nothing = write_circuit(tmp_path / "cascade.gds", cascade.read(), flags=cascade.flags)

    assert added == ("[kinds.mmi2x2]", "internal_delay_um = 0.0")
    assert nothing == ()


def _two_mmis(net_names: tuple[str | None, ...] = ("upper",)) -> Schematic:
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="mmi2x2"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="mmi2x2"), Placement(x=300, y=0))
    for (first, second), name in zip((("a,o3", "b,o2"), ("a,o4", "b,o1")), net_names, strict=False):
        schematic.add_net(Net(p1=first, p2=second, name=name))
    return schematic


def _files(folder: Path) -> list[str]:
    return sorted(path.name for path in folder.iterdir())


@pytest.mark.parametrize("name", _CIRCUITS)
def test_a_public_circuit_is_written_and_comes_back_as_its_module_gives_it(
    name: str, written_once: Callable[[str], Path]
) -> None:
    """The writer's own comparison lets it through; what is held here besides is read from
    the files anew: the nets with their names as the module writes them, in its order and
    direction, the resolved delays, and the flags and settings of the run."""
    source = find_circuit(name)
    given = source.read()

    gds_file = written_once(name)

    assert _files(gds_file.parent) == [f"{name}.cir", f"{name}.gds", f"{name}.toml"]
    back = find_circuit(str(gds_file))
    read = back.read()
    assert [(net.name, net.p1, net.p2) for net in read.schematic.nets] == [
        (net.name, net.p1, net.p2) for net in given.schematic.nets
    ]
    assert sorted(read.schematic.netlist.instances) == sorted(given.schematic.netlist.instances)
    on_a_net = {end.split(",")[0] for net in given.schematic.nets for end in (net.p1, net.p2)}
    delays = resolve_internal_delays_for_instances(
        given.schematic, dict(given.tables.internal_delays_um)
    )
    read_delays = resolve_internal_delays_for_instances(
        read.schematic, dict(read.tables.internal_delays_um)
    )
    assert {name: read_delays[name] for name in on_a_net} == {
        name: delays[name] for name in on_a_net
    }
    assert (dict(back.flags), dict(back.settings)) == (dict(source.flags), dict(source.settings))


@pytest.mark.parametrize("name", _CIRCUITS)
def test_a_circuit_read_from_what_was_written_is_written_again(
    name: str, tmp_path: Path, written_once: Callable[[str], Path]
) -> None:
    """Issue 269 with the writer: the second file gives the nets and tables of the first."""
    first = written_once(name)

    second = _written(str(first), tmp_path, "again")

    one, other = read_circuit(str(first)), read_circuit(str(second))
    assert [(net.name, net.p1, net.p2) for net in other.schematic.nets] == [
        (net.name, net.p1, net.p2) for net in one.schematic.nets
    ]
    assert other.tables.node_types == one.tables.node_types
    assert other.tables.internal_delays_um == one.tables.internal_delays_um


def test_a_delay_the_module_gives_as_auto_is_written_as_the_number_it_resolves_to(
    written_once: Callable[[str], Path],
) -> None:
    """Issue 270, `benes_4x4_flat`: the module says "auto" for its 2x2 couplers, which say no
    length of themselves and so resolve to 0; the reader would take 25.5 um by the rule of the
    kind. The writer finds that by reading back and writes the one entry that is needed."""
    gds_file = written_once("benes_4x4_flat")

    written = tomllib.loads(gds_file.with_suffix(".toml").read_text(encoding="utf-8"))

    assert written["kinds"] == {"mmi2x2": {"internal_delay_um": 0.0}}
    assert "instances" not in written
    assert len(written["nets"]["order"]) == 40


def test_a_circuit_the_reader_derives_whole_gets_no_entry(
    written_once: Callable[[str], Path],
) -> None:
    gds_file = written_once("cascade_12_compact")

    written = tomllib.loads(gds_file.with_suffix(".toml").read_text(encoding="utf-8"))

    assert sorted(written) == ["flags", "nets"]


def test_a_net_without_a_name_is_written_under_a_name(tmp_path: Path) -> None:
    """gdsfactory names a net that is made without a name; one whose name was taken away
    afterwards has none."""
    gds_file = tmp_path / "pair.gds"
    schematic = _two_mmis(("upper", "Lower"))
    schematic.nets[0].name = None

    write_circuit(gds_file, Circuit(name="pair", schematic=schematic))

    assert [net.name for net in read_circuit(str(gds_file)).schematic.nets] == ["net_0", "Lower"]


def test_flags_and_settings_come_back_as_the_text_they_were(tmp_path: Path) -> None:
    gds_file = tmp_path / "pair.gds"
    flags = {"path-length-matching": "false", "seed": "7", "a flag": 'quoted "so"'}
    settings = {"grid.pitch_um": "0.5", "search.limit": "12"}

    write_circuit(
        gds_file, Circuit(name="pair", schematic=_two_mmis()), flags=flags, settings=settings
    )

    back = find_circuit(str(gds_file))
    assert (dict(back.flags), dict(back.settings)) == (flags, settings)


# --- what is refused, and that nothing is left -----------------------------


@pytest.mark.parametrize(
    ("file_name", "said"),
    [
        ("pair.oas", "a circuit is written as a file that ends in .gds"),
        ("a pair.gds", "the name of a circuit is letters, digits and '_', which 'a pair' is not"),
        ("pair-2.gds", "the name of a circuit is letters, digits and '_', which 'pair-2' is not"),
    ],
)
def test_a_name_that_is_no_name_of_a_circuit_is_refused(
    file_name: str, said: str, tmp_path: Path
) -> None:
    with pytest.raises(CircuitError, match=said):
        write_circuit(tmp_path / file_name, Circuit(name="pair", schematic=_two_mmis()))

    assert _files(tmp_path) == []


@pytest.mark.parametrize("ending", [".gds", ".cir", ".toml", ".py"])
def test_nothing_is_written_over_a_file_that_is_there(ending: str, tmp_path: Path) -> None:
    there = tmp_path / f"pair{ending}"
    there.write_text("kept", encoding="utf-8")

    with pytest.raises(CircuitError, match=f"'pair{ending}' is there already"):
        write_circuit(tmp_path / "pair.gds", Circuit(name="pair", schematic=_two_mmis()))

    assert _files(tmp_path) == [there.name]
    assert there.read_text(encoding="utf-8") == "kept"


@pytest.mark.parametrize("second", ["upper", "Upper"])
def test_two_nets_of_one_name_are_refused_whatever_their_capitals(
    second: str, tmp_path: Path
) -> None:
    """The same name twice, and the same name in other capitals."""
    with pytest.raises(CircuitError, match=f"two nets are named 'upper' and '{second}'"):
        write_circuit(
            tmp_path / "pair.gds", Circuit(name="pair", schematic=_two_mmis(("upper", second)))
        )

    assert _files(tmp_path) == []


def test_a_cell_no_function_built_is_refused_with_the_sentence_of_the_reader(
    tmp_path: Path,
) -> None:
    """The form holds cells that say their kind; the reader says which cell does not, and it
    names the file the circuit was to be, not the unfinished one."""
    own = gf.Component("a_cell_of_no_function")
    own.add_polygon([(0, -1), (10, -1), (10, 1), (0, 1)], layer=(1, 0))
    own.add_port(name="o1", center=(0, 0), width=0.5, orientation=180, layer=(1, 0))
    own.add_port(name="o2", center=(10, 0), width=0.5, orientation=0, layer=(1, 0))
    gf.get_active_pdk().cells[own.name] = lambda: own
    gds_file = tmp_path / "own.gds"
    try:
        schematic = Schematic()
        schematic.add_instance("a", Instance(component=own.name), Placement(x=0, y=0))
        with pytest.raises(CircuitError) as refused:
            write_circuit(gds_file, Circuit(name="own", schematic=schematic))
    finally:
        del gf.get_active_pdk().cells[own.name]

    assert str(refused.value).startswith(
        f"{gds_file}: not written: the reader does not take the circuit as it is written: the cell "
    )
    assert "does not say which gdsfactory function built it" in str(refused.value)
    assert "unfinished" not in str(refused.value)
    assert _files(tmp_path) == []


def _with_shapes_of_its_own(
    folder: Path, strip: tuple[float, float, float, float] = (60, 40, 160, 40.5)
) -> Path:
    """A written circuit of four straights and two nets (`low` at y = 0, `high` at y = 80)
    into whose top cell a strip of waveguide (`strip`: left, bottom, right, top in um), a
    frame on 99/0, a path on 3/0 and a text on 66/0 are put, as a user's tool would."""
    schematic = Schematic()
    straight = Instance(component="straight", settings={"length": 20})
    for name, x, y in (("a", 0, 0), ("b", 200, 0), ("c", 0, 80), ("d", 200, 80)):
        schematic.add_instance(name, straight, Placement(x=x, y=y))
    schematic.add_net(Net(p1="a,o2", p2="b,o1", name="low"))
    schematic.add_net(Net(p1="c,o2", p2="d,o1", name="high"))
    gds_file = folder / "own.gds"
    write_circuit(gds_file, Circuit(name="own", schematic=schematic))
    layout = kdb.Layout()
    layout.read(str(gds_file))
    top = layout.top_cell()

    def dbu(*micrometres: float) -> list[int]:
        return [round(value / layout.dbu) for value in micrometres]

    top.shapes(layout.layer(1, 0)).insert(kdb.Box(*dbu(*strip)))
    top.shapes(layout.layer(99, 0)).insert(kdb.Box(*dbu(-50, -60, 270, 140)))
    top.shapes(layout.layer(3, 0)).insert(
        kdb.Path([kdb.Point(*dbu(0, 120)), kdb.Point(*dbu(220, 120))], *dbu(2))
    )
    top.shapes(layout.layer(66, 0)).insert(kdb.Text("MY CHIP", *dbu(0, 130)))
    layout.write(str(gds_file))
    return gds_file


def _drawn_by_the_top_cell(gds_file: Path) -> dict[tuple[int, int], kdb.Region]:
    """Per layer, what the top cell of `gds_file` draws itself, the cells inside left out."""
    layout = kdb.Layout()
    layout.read(str(gds_file))
    top = layout.top_cell()
    drawn = {}
    for index in layout.layer_indexes():
        region = kdb.Region(top.shapes(index))
        if not region.is_empty():
            info = layout.get_info(index)
            drawn[(info.layer, info.datatype)] = region
    return drawn


def test_what_a_top_cell_draws_itself_is_written_back_into_the_top_cell(tmp_path: Path) -> None:
    """A strip, a frame and a path on three layers: the written file draws them itself,
    where they were, and is read as the given one; they are no instance of the file and
    no line of its netlist."""
    given = _with_shapes_of_its_own(tmp_path)
    circuit = read_circuit(str(given))
    assert circuit.description is not None and circuit.description.own_shapes

    write_circuit(tmp_path / "again.gds", circuit)

    own, again = _drawn_by_the_top_cell(given), _drawn_by_the_top_cell(tmp_path / "again.gds")
    assert sorted(own) == sorted(again) == [(1, 0), (3, 0), (99, 0)]
    assert {layer: (own[layer] ^ again[layer]).area() for layer in own} == dict.fromkeys(own, 0)
    read = read_circuit(str(tmp_path / "again.gds"))
    assert sorted(read.schematic.netlist.instances) == sorted(circuit.schematic.netlist.instances)
    assert OWN_SHAPES_INSTANCE in read.schematic.netlist.instances
    assert [(str(net.name), net.p1, net.p2) for net in read.schematic.nets] == [
        ("low", "a,o2", "b,o1"),
        ("high", "c,o2", "d,o1"),
    ]
    lines = (tmp_path / "again.cir").read_text(encoding="utf-8").splitlines()
    assert [line.split()[0] for line in lines if line.startswith("X")] == ["Xa", "Xb", "Xc", "Xd"]
    stored = kdb.Layout()
    stored.read(str(tmp_path / "again.gds"))
    assert sum(1 for _ in stored.top_cell().each_inst()) == 4


def test_what_a_top_cell_draws_is_written_where_its_instance_stands(tmp_path: Path) -> None:
    """The page moves the frame like an instance: it is written 10 um to the right."""
    given = _with_shapes_of_its_own(tmp_path)
    circuit = read_circuit(str(given))
    schematic = circuit.schematic.model_copy(deep=True)
    schematic.placements[OWN_SHAPES_INSTANCE] = Placement(x=10, y=0)

    write_circuit(tmp_path / "moved.gds", dataclasses.replace(circuit, schematic=schematic))

    own, moved = _drawn_by_the_top_cell(given), _drawn_by_the_top_cell(tmp_path / "moved.gds")
    to_the_right = kdb.Trans(round(10 / 0.001), 0)
    assert {
        layer: (own[layer].transformed(to_the_right) ^ moved[layer]).area() for layer in own
    } == (dict.fromkeys(own, 0))


@pytest.mark.parametrize("lost", ["every shape", "one layer"])
def test_a_writer_that_loses_what_the_top_cell_draws_writes_nothing(
    lost: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The read-back holds the shapes: without them, or without those of one layer, the
    circuit does not come back and no file is left."""
    given = _with_shapes_of_its_own(tmp_path)
    circuit = read_circuit(str(given))
    before = _files(tmp_path)

    to_write = gds_writer._layout_to_write

    def without(schematic: Schematic) -> tuple[gf.Component, dict[tuple[int, int], kdb.Region]]:
        layout, shapes = to_write(schematic)
        if lost == "one layer":
            layout.shapes(layout.kcl.layer(99, 0)).clear()
        else:
            for index in layout.kcl.layer_indexes():
                layout.shapes(index).clear()
        return layout, shapes

    monkeypatch.setattr(gds_writer, "_layout_to_write", without)

    with pytest.raises(CircuitError) as refused:
        write_circuit(tmp_path / "again.gds", circuit)

    said = "the shapes of layer 99/0 (" if lost == "one layer" else "the instances (5 given, 4 read"
    assert "does not come back from the files as it was given" in str(refused.value)
    assert said in str(refused.value)
    assert _files(tmp_path) == before


def test_the_texts_of_a_top_cell_are_not_written_and_the_writer_says_so(tmp_path: Path) -> None:
    """The reader reads no text, so the circuit has none to write; the caller is told how
    many the file held. A circuit read from what was written holds none."""
    given = read_circuit(str(_with_shapes_of_its_own(tmp_path)))

    write_circuit(tmp_path / "again.gds", given)

    (sentence,) = gds_writer.what_is_not_kept(given)
    assert sentence == (
        "The top cell of 'own.gds' holds 1 text(s). The reader of a GDS does not read texts: "
        "the circuit that was written has none. The router reads no text."
    )
    assert gds_writer.what_is_not_kept(read_circuit(str(tmp_path / "again.gds"))) == ()


def test_a_top_cell_that_holds_texts_alone_has_no_shapes_of_its_own(tmp_path: Path) -> None:
    gds_file = _written("benes_4x4_flat", tmp_path)
    layout = kdb.Layout()
    layout.read(str(gds_file))
    for at in (0, 1000):
        layout.top_cell().shapes(layout.layer(66, 0)).insert(kdb.Text("label", at, 0))
    layout.write(str(gds_file))

    read = read_circuit(str(gds_file))

    assert read.description is not None and not read.description.own_shapes
    assert read.description.own_texts == 2
    (sentence,) = gds_writer.what_is_not_kept(read)
    assert sentence.startswith("The top cell of 'benes_4x4_flat.gds' holds 2 text(s).")


def test_a_circuit_that_does_not_come_back_is_not_written(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The second reading is what holds the writer: without the entry of `[kinds]` the 12
    couplers of `benes_4x4_flat` have another delay, and the files are taken away."""
    monkeypatch.setattr(gds_writer, "_declarations", lambda *_: "")
    source = find_circuit("benes_4x4_flat")

    with pytest.raises(CircuitError) as refused:
        write_circuit(tmp_path / "benes.gds", source.read(), flags=source.flags)

    assert (
        "not written: the circuit does not come back from the files as it was given "
        "(12 differences): the internal delay of '"
    ) in str(refused.value)
    assert "(0.0 given, 25.5 read)" in str(refused.value)
    assert _files(tmp_path) == []


@pytest.mark.parametrize(
    ("lost", "said"), [(0, "the flags of its run"), (1, "the settings of its run")]
)
def test_flags_or_settings_that_do_not_come_back_are_found(
    lost: int, said: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    text_of = gds_writer._toml

    def without_one(*given: object) -> str:
        tables = list(given)
        tables[lost] = {}
        return text_of(*tables)  # type: ignore[arg-type]

    monkeypatch.setattr(gds_writer, "_toml", without_one)

    with pytest.raises(CircuitError, match=rf"\(1 differences\): {said}$"):
        write_circuit(
            tmp_path / "pair.gds",
            Circuit(name="pair", schematic=_two_mmis()),
            flags={"seed": "7"},
            settings={"grid.pitch_um": "0.5"},
        )

    assert _files(tmp_path) == []


def test_a_net_that_comes_back_turned_is_found(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Two cells of which nothing says a side: the reader starts their net at the end the
    netlist names first, so the lines say its direction. With the lines the other way round
    the net comes back turned, and the circuit is not written."""
    schematic = Schematic()
    schematic.add_instance("a", Instance(component="bend_euler"), Placement(x=0, y=0))
    schematic.add_instance("b", Instance(component="bend_euler"), Placement(x=300, y=0))
    schematic.add_net(Net(p1="b,o1", p2="a,o2", name="back"))
    kept = tmp_path / "kept.gds"
    write_circuit(kept, Circuit(name="kept", schematic=schematic))
    assert [(net.p1, net.p2) for net in read_circuit(str(kept)).schematic.nets] == [
        ("b,o1", "a,o2")
    ]
    monkeypatch.setattr(gds_writer, "lines_along_the_nets", lambda schematic: ["a", "b"])

    with pytest.raises(CircuitError, match=r"net 1 of 1 \(\('back', 'b,o1', 'a,o2'\) given"):
        write_circuit(tmp_path / "turned.gds", Circuit(name="turned", schematic=schematic))

    assert _files(tmp_path) == ["kept.cir", "kept.gds", "kept.toml"]


def test_the_lines_of_a_netlist_follow_the_nets_and_then_the_schematic() -> None:
    schematic = Schematic()
    for index, name in enumerate(("d", "c", "b", "a", "alone")):
        schematic.add_instance(name, Instance(component="mmi2x2"), Placement(x=300 * index, y=0))
    schematic.add_net(Net(p1="a,o3", p2="c,o2", name="one"))
    schematic.add_net(Net(p1="c,o3", p2="d,o2", name="two"))

    # `b` and `alone` wait for nothing and keep their places among those that are free
    assert gds_writer.lines_along_the_nets(schematic) == ["b", "a", "c", "d", "alone"]

    schematic.add_net(Net(p1="d,o3", p2="a,o2", name="round"))

    # a circle: no order says its three nets, and its instances follow as the schematic has them
    assert gds_writer.lines_along_the_nets(schematic) == ["b", "alone", "d", "c", "a"]


def test_a_writer_that_is_stopped_leaves_no_circuit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The GDS is the last file to be put in place, and what was put before it is taken away."""
    link = os.link
    put: list[str] = []

    def stopped_at_the_gds(source: Path, target: Path) -> None:
        if Path(target).suffix == ".gds":
            raise KeyboardInterrupt
        put.append(Path(target).name)
        link(source, target)

    monkeypatch.setattr(gds_writer.os, "link", stopped_at_the_gds)

    with pytest.raises(KeyboardInterrupt):
        write_circuit(tmp_path / "pair.gds", Circuit(name="pair", schematic=_two_mmis()))

    assert put == ["pair.cir", "pair.toml"]
    assert _files(tmp_path) == []


def test_a_directory_that_cannot_be_written_is_said(tmp_path: Path) -> None:
    folder = tmp_path / "closed"
    folder.mkdir()
    folder.chmod(0o500)
    try:
        if os.access(folder, os.W_OK):
            pytest.skip("this user writes into a directory that is closed")
        with pytest.raises(CircuitError, match="cannot be written: Permission denied"):
            write_circuit(folder / "pair.gds", Circuit(name="pair", schematic=_two_mmis()))
    finally:
        folder.chmod(0o700)

    assert _files(folder) == []


# --- routed ----------------------------------------------------------------


def _shapes(layout: gf.Component) -> dict[tuple[int, int], kdb.Region]:
    inner = layout.kcl.layout
    shapes = {}
    for index in inner.layer_indexes():
        region = kdb.Region(inner.begin_shapes(layout.cell_index(), index))
        if not region.is_empty():
            info = inner.get_info(index)
            shapes[(info.layer, info.datatype)] = region
    return shapes


def _exit_code(arguments: list[str]) -> object:
    with pytest.raises(SystemExit) as ended:
        command(arguments)
    return ended.value.code


@pytest.mark.e2e
@pytest.mark.parametrize(
    ("name", "matching", "measured"),
    [("benes_4x4_flat", "true", 40), ("cascade_16_compact", "false", None)],
)
def test_a_written_circuit_routes_to_the_layout_of_its_module(
    name: str,
    matching: str,
    measured: int | None,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """Design note 0014, section 6. `benes_4x4_flat` with matching, where the entry the writer
    adds counts; `cascade_16_compact` (135 instances), whose instances come back in another
    order. The checks of the written layout take the written circuit as the circuit."""
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    gds_file = _written(name, tmp_path, f"{name}_written")
    flags = ["--path-length-matching", matching, "--electrical-routing", "false"]

    one = _shapes(cli.main([name, *flags]))
    other = _shapes(cli.main([str(gds_file), *flags]))

    unrouted = _shapes(layout_from_schematic(read_circuit(name).schematic))
    assert one[(1, 0)].area() > unrouted[(1, 0)].area()
    assert one.keys() == other.keys()
    assert {layer: (one[layer] ^ other[layer]).area() for layer in one} == dict.fromkeys(one, 0)
    (routed,) = tmp_path.rglob(f"routed_{name}_written.gds")
    assert _exit_code(["connectivity", str(gds_file), str(routed)]) == 0
    if measured is not None:
        assert _exit_code(["lengths", str(gds_file), str(routed)]) == 0
        last = capsys.readouterr().out.splitlines()[-1]
        assert f"measured={measured} not_measured=0" in last


@pytest.mark.e2e
def test_a_circuit_with_shapes_of_its_top_cell_routes_as_the_file_it_was_read_from(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The test that counts for the shapes of a top cell: the run of the file as given and
    the run of the circuit written from it give one layout, layer by layer, the strip of
    waveguide the top cell draws included."""
    from photonic_router import cli

    monkeypatch.chdir(tmp_path)
    given = _with_shapes_of_its_own(tmp_path)
    write_circuit(tmp_path / "own_2.gds", read_circuit(str(given)))
    flags = ["--electrical-routing", "false"]

    one = _shapes(cli.main([str(given), *flags]))
    other = _shapes(cli.main([str(tmp_path / "own_2.gds"), *flags]))

    unrouted = _shapes(layout_from_schematic(read_circuit(str(given)).schematic))
    assert one[(1, 0)].area() > unrouted[(1, 0)].area()
    assert sorted(one) == sorted(other) and {(1, 0), (3, 0), (99, 0)} <= set(one)
    assert {layer: (one[layer] ^ other[layer]).area() for layer in one} == dict.fromkeys(one, 0)


@pytest.mark.e2e
def test_a_strip_of_the_top_cell_across_a_net_stops_both_runs_alike(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The router keeps clear of what the top cell draws on the waveguide layer, in the
    written circuit as in the given file: a strip from y = -30 to 30 um across the net
    `low` leaves it no route, with the same ends."""
    from photonic_router import cli
    from photonic_router.routing.no_route import NoRouteError

    monkeypatch.chdir(tmp_path)
    given = _with_shapes_of_its_own(tmp_path, strip=(100, -30, 100.5, 30))
    write_circuit(tmp_path / "own_2.gds", read_circuit(str(given)))

    said = []
    for gds_file in (given, tmp_path / "own_2.gds"):
        with pytest.raises(NoRouteError) as none:
            cli.main([str(gds_file), "--electrical-routing", "false"])
        said.append(str(none.value))

    assert said[0] == said[1]
    assert said[0].startswith("No route found for low: a,o2 -> b,o1. source=(21, 25, 0)")


# --- what the form does not keep ------------------------------------------

_NOT_KEPT = (
    "The schematic names 2 port(s) of the circuit as a whole (in, out). The written form of a "
    "circuit has no place for them: the circuit that was written has none. The router reads "
    "no such port."
)


def test_the_ports_of_the_circuit_as_a_whole_are_not_written_and_the_writer_says_so(
    tmp_path: Path,
) -> None:
    """Measured for the review of pull request 302: such ports were dropped without a word.
    They still are not written, the three files have no place for them; now it is said."""
    schematic = _two_mmis()
    schematic.netlist.ports = {"in": "a,o1", "out": "b,o4"}
    given = Circuit(name="with_ports", schematic=schematic)

    assert gds_writer.what_is_not_kept(given) == (_NOT_KEPT,)

    # not a refusal: the circuit is written, and it comes back without them
    write_circuit(tmp_path / "with_ports.gds", given)
    read = read_circuit(str(tmp_path / "with_ports.gds"))
    assert dict(read.schematic.netlist.ports) == {}
    assert [(net.p1, net.p2) for net in read.schematic.nets] == [
        (net.p1, net.p2) for net in schematic.nets
    ]
    assert gds_writer.what_is_not_kept(read) == ()


def test_a_circuit_without_such_ports_loses_nothing_and_many_ports_are_counted() -> None:
    assert gds_writer.what_is_not_kept(Circuit(name="plain", schematic=_two_mmis())) == ()

    schematic = _two_mmis()
    schematic.netlist.ports = {f"p{n}": "a,o1" for n in range(7)}
    (sentence,) = gds_writer.what_is_not_kept(Circuit(name="many", schematic=schematic))
    assert sentence.startswith(
        "The schematic names 7 port(s) of the circuit as a whole (p0, p1, p2, p3, p4, and 2 more)."
    )

"""The kinds of the PDK the page adds a component of (note 0014, slice 5).

Told by named kinds, one for each way a kind is offered or left out;
how many kinds the PDK has in all is gdsfactory's and is counted in no
test here.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from gdsfactory.schematic import Placement, Schematic
from photonic_router.circuits import CircuitError, read_circuit
from photonic_router.circuits.gds_source import why_not_joined
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.ui import pdk_kinds
from photonic_router.ui.changes import Added, Changes, changed_circuit
from photonic_router.ui.pdk_kinds import (
    PdkKinds,
    instance_of,
    is_offered,
    kind_of_the_pdk,
    not_offered,
    why_not_offered,
)
from photonic_router.ui.placing import Turn

from tests import test_ui_server as server_tests
from tests.test_ui_changes import _everything_in, _nets

session = server_tests.session
page = server_tests.page


_PAD = (
    "'pad' is a kind of the PDK that is not offered: such kinds have no optical port of the "
    "router's width and layer"
)


def _added(name: str, kind: str, x: float = 300.0, y: float = 200.0, **more):
    return {"name": name, "kind": kind, "x": x, "y": y, "angle": 0.0, "mirror": False, **more}


def _ports(kind) -> list[tuple]:
    return sorted(
        (port["name"], port["x"], port["y"], port["angle"], port["not_joined"])
        for port in kind["ports"]
    )


def _instances(answer) -> dict[str, dict]:
    return {entry["name"]: entry for entry in answer.json()["circuit"]["instances"]}


# --- which kinds are offered ----------------------------------------------


@pytest.mark.parametrize(
    "kind",
    [
        "straight",  # two optical ports
        "mmi2x2",  # four
        "straight_heater_metal",  # optical ports and electrical ones beside them
        "grating_coupler_elliptical_trenches",  # one optical port in the plane and one out of it
    ],
)
def test_a_kind_with_a_port_the_router_joins_is_offered(kind) -> None:
    assert why_not_offered(kind) is None
    assert is_offered(kind)


@pytest.mark.parametrize(
    ("kind", "why"),
    [
        ("pad", "have no optical port of the router's width and layer"),  # electrical alone
        ("coupler_full", "have no optical port of the router's width and layer"),  # other widths
        ("circle", "have no port"),
        ("bbox", "cannot be built without a setting"),
        ("straight_all_angle", "are drawn at any angle and not on the grid of a layout"),
        # the writer names a component by the function of its cell: one of this is not saved
        (
            "die_frame_phix",
            "do not name the function that built them, which a saved circuit needs",
        ),
    ],
)
def test_a_kind_the_page_could_do_nothing_with_is_left_out_and_says_why(kind, why) -> None:
    assert why_not_offered(kind) == why
    assert not is_offered(kind)
    assert (
        not_offered(kind) == f"'{kind}' is a kind of the PDK that is not offered: such kinds {why}"
    )


def test_a_name_the_pdk_does_not_have_is_no_kind() -> None:
    assert not is_offered("no_such_kind")
    assert not_offered("no_such_kind") == "the PDK has no kind 'no_such_kind'"
    with pytest.raises(CircuitError, match="the PDK has no kind 'no_such_kind'"):
        kind_of_the_pdk("no_such_kind")
    with pytest.raises(CircuitError, match="'pad' is a kind of the PDK that is not offered"):
        kind_of_the_pdk("pad")


def test_the_rule_of_the_ports_is_the_readers() -> None:
    """One place says which port the router joins; the offer of kinds asks it."""
    assert why_not_joined("optical", 0.5, (1, 0)) is None
    assert why_not_joined("electrical", 0.5, (1, 0)) == "a port of the type 'electrical'"
    assert why_not_joined("optical", 0.4, (1, 0)) == "0.4 um on layer 1/0"
    assert why_not_joined("optical", 0.5, (3, 0)) == "0.5 um on layer 3/0"
    cell = layout_from_schematic_of("coupler_full")
    whys = {why_not_joined(*port) for port in pdk_kinds.ports_of(cell.kcl, cell).values()}
    # every port of it is optical, on the router's layer and of another width
    assert whys and None not in whys
    assert all(why.endswith(" um on layer 1/0") for why in whys)


def layout_from_schematic_of(kind: str):
    schematic = Schematic()
    schematic.add_instance("one", instance_of(kind), Placement(x=0, y=0))
    (instance,) = layout_from_schematic(schematic).insts
    return instance.cell


def test_the_sentence_counts_what_is_left_out_by_its_reason() -> None:
    kinds = PdkKinds(
        offered=("straight",),
        left_out={
            "cannot be built without a setting": ("bbox",),
            "have no port": ("circle", "cross"),
            "have no optical port of the router's width and layer": ("pad",),
            "do not name the function that built them, which a saved circuit needs": ("frame",),
        },
    )

    # the reason that says most of the page first
    assert kinds.not_offered == (
        "5 kinds of the PDK are not offered: 1 have no optical port of the router's width and "
        "layer, 2 have no port, 1 do not name the function that built them, which a saved "
        "circuit needs, 1 cannot be built without a setting."
    )
    assert PdkKinds(offered=("straight",), left_out={}).not_offered == ""


# --- a kind as the page draws it ------------------------------------------


@pytest.mark.parametrize("kind", ["mmi2x2", "straight_heater_metal", "mzi2x2_2x2"])
def test_a_kind_is_drawn_as_the_layout_of_a_schematic_builds_it(kind) -> None:
    """Not as the function of the PDK builds it: for `mzi2x2_2x2` that is another cell, 91 um
    long where the instance of a schematic is 81.1 um."""
    data = kind_of_the_pdk(kind)

    cell = layout_from_schematic_of(kind)
    box = cell.dbbox()
    assert data["box"] == [round(value, 3) for value in (box.left, box.bottom, box.right, box.top)]
    assert sorted(port["name"] for port in data["ports"]) == sorted(
        str(port.name) for port in cell.ports
    )


def test_the_page_is_sent_a_kind_and_refused_one_that_is_not_offered(page) -> None:
    answer = page.get("/api/kind", params={"name": "mmi2x2"})

    assert answer.status_code == 200, answer.text
    assert sorted(port["name"] for port in answer.json()["ports"]) == ["o1", "o2", "o3", "o4"]
    assert all(port["not_joined"] is None for port in answer.json()["ports"])
    # a kind a saved circuit does not keep is found when it is added, by a write of that one
    refused = page.get("/api/kind", params={"name": "ring_single_pn"})
    assert refused.status_code == 400
    assert refused.json()["error"].startswith(
        "'ring_single_pn' is a kind of the PDK that cannot be added: a circuit with one is not "
        "saved (not written: the circuit does not come back from the files as it was given "
    )
    assert pdk_kinds.why_not_saved("mmi2x2") is None
    # a kind is offered for one port the router joins; its other ports say why no net ends there
    taper = page.get("/api/kind", params={"name": "taper_w10_l100"}).json()
    assert {port["name"]: port["not_joined"] for port in taper["ports"]} == {
        "o1": None,
        "o2": "the router joins optical ports 0.5 um wide on layer 1/0 and no others, and this "
        "is 10 um on layer 1/0",
    }
    assert answer.json()["named"] == "mmi2x2"

    for name, sentence in (
        (
            "pad",
            _PAD,
        ),
        ("no_such_kind", "the PDK has no kind 'no_such_kind'"),
        ("", "the PDK has no kind ''"),
    ):
        refused = page.get("/api/kind", params={"name": name})
        assert refused.status_code == 400
        assert refused.json() == {"error": sentence, "kind": "CircuitError"}
    assert page.get("/api/kind").status_code == 400


# --- a component of a kind of the PDK is added ----------------------------


def test_the_changes_refuse_a_kind_that_is_not_offered_whoever_asks() -> None:
    """Not only the server, which asks for the kind before it has the changes applied."""
    at = Turn(x=0.0, y=900.0, angle=0.0, mirror=False, cell_left=0.0)

    with pytest.raises(CircuitError, match="'pad' is a kind of the PDK that is not offered"):
        changed_circuit("benes_4x4", Changes(added=(Added("p", "", at, kind="pad"),)), "more")

    changed = changed_circuit(
        "benes_4x4", Changes(added=(Added("m", "", at, kind="mmi2x2"),)), "more"
    )
    assert changed.schematic.netlist.instances["m"].component == "mmi2x2"
    assert "m" not in changed.tables.node_types
    assert "m" not in changed.tables.internal_delays_um


def test_a_component_of_a_kind_the_circuit_does_not_have_is_added_and_wired(page, tmp_path) -> None:
    loaded = page.post("/api/circuit", json={"path": "mine.py"})
    as_it_was = Path("mine.py").read_bytes()

    answer = page.post(
        "/api/changes",
        json={
            "name": "more",
            "added_instances": [_added("m", "mmi2x2")],
            "drawn_nets": [["m,o1", "b,o2"], ["m,o3", "a,o1"]],
        },
    )

    assert answer.status_code == 200, answer.text
    after = _instances(answer)
    assert sorted(after) == ["a", "b", "m"]
    assert (after["m"]["x"], after["m"]["y"]) == (300, 200)
    kind = answer.json()["circuit"]["kinds"][after["m"]["kind"]]
    assert kind["named"] == "mmi2x2" and kind["box"] == kind_of_the_pdk("mmi2x2")["box"]
    # along the light: a straight is left by `o2`, and is entered by `o1`
    assert _nets(answer) == [*_nets(loaded), ("net_1", "b,o2", "m,o1"), ("net_2", "m,o3", "a,o1")]
    assert Path("mine.py").read_bytes() == as_it_was
    # it has the settings the PDK gives, and the tables say nothing of it
    read = read_circuit(str(tmp_path / "more.gds"))
    assert "m" in read.schematic.netlist.instances
    assert "m" not in read.tables.node_types


@pytest.mark.parametrize("kind", ["straight_heater_metal", "mzi2x2_2x2", "mmi1x2"])
def test_a_kind_of_the_pdk_comes_back_from_the_files_as_the_page_drew_it(page, kind) -> None:
    """Kind and settings are kept in the file (issue 269), so the cell that is read is the one
    that was shown: with electrical ports beside the optical ones, and with more than two."""
    page.post("/api/circuit", json={"path": "mine.py"})
    shown = kind_of_the_pdk(kind)

    answer = page.post(
        "/api/changes",
        json={"name": "more", "added_instances": [_added("new", kind, angle=90.0, mirror=True)]},
    )

    assert answer.status_code == 200, answer.text
    new = _instances(answer)["new"]
    assert (new["x"], new["y"], new["angle"], new["mirror"]) == (300, 200, 90, True)
    read = answer.json()["circuit"]["kinds"][new["kind"]]
    assert read["box"] == shown["box"]
    assert _ports(read) == _ports(shown)

    # and it is saved again from the GDS, as a copy of itself
    again = page.post(
        "/api/changes",
        json={
            "name": "more_2",
            "added_instances": [
                {"name": "twin", "like": "new", "x": 900.0, "y": 0.0, "angle": 0.0, "mirror": False}
            ],
        },
    )
    assert again.status_code == 200, again.text
    twin = _instances(again)["twin"]
    assert again.json()["circuit"]["kinds"][twin["kind"]]["box"] == shown["box"]


@pytest.mark.parametrize(
    ("added", "sentence"),
    [
        (
            _added("p", "pad"),
            _PAD,
        ),
        (_added("p", "no_such_kind"), "the PDK has no kind 'no_such_kind'"),
        (
            _added("A", "mmi2x2"),
            "the circuit has an instance 'a' already; a netlist does not tell capitals apart",
        ),
        (
            _added("m,1", "mmi2x2"),
            "'m,1' names no instance: give a name of letters, digits and '_'",
        ),
    ],
)
def test_a_kind_that_is_not_offered_or_a_name_that_does_not_fit_is_refused(
    page, tmp_path, added, sentence
) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "other", "added_instances": [added]})

    assert answer.status_code == 400, answer.text
    assert answer.json()["error"] == sentence
    assert _everything_in(tmp_path) == before


@pytest.mark.parametrize(
    "added",
    [
        {**_added("n", "mmi2x2"), "like": "a"},  # a copy or a kind, not both
        {**_added("n", ""), "kind": ""},
        {**_added("n", "mmi2x2"), "kind": 7},
        {"name": "n", "x": 0, "y": 0, "angle": 0, "mirror": False},
        {**_added("n", "mmi2x2"), "settings": {"length_mmi": 9}},
    ],
)
def test_an_added_instance_says_a_copy_or_a_kind_and_nothing_else(page, tmp_path, added) -> None:
    page.post("/api/circuit", json={"path": "mine.py"})
    before = _everything_in(tmp_path)

    answer = page.post("/api/changes", json={"name": "other", "added_instances": [added]})

    assert answer.status_code == 400, answer.text
    assert (
        "`added_instances` (each with `name`, `like` or `kind`, `x`, `y`, `angle` and "
        in (answer.json()["error"])
    )
    assert _everything_in(tmp_path) == before

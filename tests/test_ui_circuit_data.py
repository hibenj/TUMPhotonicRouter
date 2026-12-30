"""A circuit as the page draws it (`photonic_router.ui.circuit_data`)."""

from __future__ import annotations

import json
import math

import pytest
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic
from photonic_router.circuit_error import CircuitContentError
from photonic_router.circuits import gds_source, read_circuit
from photonic_router.circuits.gds_writer import write_circuit
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.ui import circuit_data as module
from photonic_router.ui.circuit_data import circuit_data, placed_boxes

from tests.fixtures.circuits import circuit_of


def _schematic(*nets: Net, second: Placement | None = None) -> Schematic:
    get_generic_pdk().activate()
    schematic = Schematic()
    schematic.add_instance(
        "a", Instance(component="straight", settings={"length": 20}), Placement(x=0, y=0)
    )
    schematic.add_instance(
        "b",
        Instance(component="mmi2x2"),
        second or Placement(x=120, y=60, rotation=90, mirror=True),
    )
    for net in nets:
        schematic.add_net(net)
    return schematic


def _placed(instance: dict, x: float, y: float) -> tuple[float, float]:
    """Where an instance puts a point of its kind: mirrored at the x axis, turned, moved."""
    if instance["mirror"]:
        y = -y
    angle = math.radians(instance["angle"])
    return (
        instance["x"] + math.cos(angle) * x - math.sin(angle) * y,
        instance["y"] + math.sin(angle) * x + math.cos(angle) * y,
    )


def test_the_instances_name_their_component_their_kind_and_their_place():
    data = circuit_data(circuit_of(_schematic(Net(p1="a,o2", p2="b,o1", name="n0"))))

    first, second = data["instances"]
    assert (first["name"], first["component"]) == ("a", "straight")
    assert (first["x"], first["y"], first["angle"], first["mirror"]) == (0.0, 0.0, 0.0, False)
    assert (second["name"], second["component"]) == ("b", "mmi2x2")
    assert set(data["kinds"]) == {first["kind"], second["kind"]} and first["kind"] != second["kind"]
    assert data["nets"] == [{"name": "n0", "from": "a,o2", "to": "b,o1"}]
    assert data["name"] and data["warnings"] == []


def test_a_kind_has_its_box_its_outline_and_its_ports_in_the_coordinates_of_the_cell():
    data = circuit_data(circuit_of(_schematic()))

    straight = data["kinds"][data["instances"][0]["kind"]]
    assert straight["box"] == pytest.approx([0.0, -0.25, 20.0, 0.25])
    assert [(p["name"], p["x"], p["y"], p["angle"]) for p in straight["ports"]] == [
        ("o1", 0.0, 0.0, 180.0),
        ("o2", 20.0, 0.0, 0.0),
    ]
    (outline,) = straight["outline"]
    assert sorted(map(tuple, outline)) == [(0.0, -0.25), (0.0, 0.25), (20.0, -0.25), (20.0, 0.25)]


@pytest.mark.parametrize(
    "second",
    [
        Placement(x=120, y=60),
        Placement(x=120, y=60, rotation=90),
        Placement(x=120, y=60, mirror=True),
        Placement(x=-40, y=7.5, rotation=270, mirror=True),
        # no quarter turn
        Placement(x=120, y=60, rotation=30),
        Placement(x=-40, y=7.5, rotation=137.5, mirror=True),
    ],
)
def test_a_port_placed_as_the_data_say_is_where_the_layout_has_it(second):
    """The page places every port itself: the order mirror, turn, move must be the layout's."""
    schematic = _schematic(second=second)
    data = circuit_data(circuit_of(schematic))
    placed = {instance.name: instance for instance in layout_from_schematic(schematic).insts}

    if not second.mirror:  # a mirrored placement is the same place under another angle
        assert data["instances"][1]["angle"] == pytest.approx(second.rotation or 0)
    for instance in data["instances"]:
        ports = {port.name: port.center for port in placed[instance["name"]].ports}
        for port in data["kinds"][instance["kind"]]["ports"]:
            assert _placed(instance, port["x"], port["y"]) == pytest.approx(
                ports[port["name"]], abs=2e-3
            )
        box = placed[instance["name"]].dbbox()
        left, bottom, right, top = data["kinds"][instance["kind"]]["box"]
        corners = [_placed(instance, x, y) for x in (left, right) for y in (bottom, top)]
        assert min(c[0] for c in corners) == pytest.approx(box.left, abs=2e-3)
        assert max(c[1] for c in corners) == pytest.approx(box.top, abs=2e-3)


@pytest.mark.parametrize(
    "second",
    [
        Placement(x=120, y=60),
        Placement(x=120, y=60, rotation=90),
        Placement(x=120, y=60, mirror=True),
        Placement(x=-40, y=7.5, rotation=270, mirror=True),
        # no quarter turn: the layout holds such an instance with a turn of any angle
        Placement(x=120, y=60, rotation=30),
        Placement(x=-40, y=7.5, rotation=137.5, mirror=True),
    ],
)
def test_the_box_of_a_placed_instance_is_the_box_the_layout_has_for_it(second):
    schematic = _schematic(second=second)
    data = circuit_data(circuit_of(schematic))
    placed = {
        instance.name: instance.dbbox() for instance in layout_from_schematic(schematic).insts
    }

    boxes = placed_boxes(data)

    assert len(boxes) == len(data["instances"]) == 2
    for instance, box in zip(data["instances"], boxes, strict=True):
        layout = placed[instance["name"]]
        assert box == pytest.approx(
            (layout.left, layout.bottom, layout.right, layout.top), abs=2e-3
        )


@pytest.mark.parametrize("end", ["b,o9", "c,o1"])
def test_a_net_that_ends_where_the_layout_has_no_port_is_refused_as_the_run_refuses_it(end):
    broken = circuit_of(_schematic(Net(p1="a,o2", p2=end, name="n1")))

    with pytest.raises(CircuitContentError, match=f"net n1: the layout has no {end}"):
        circuit_data(broken)


def test_an_outline_with_too_many_points_is_smoothed_further_and_at_last_the_box(monkeypatch):
    plain = circuit_data(circuit_of(_schematic()))
    mmi = plain["instances"][1]["kind"]
    points = sum(len(polygon) for polygon in plain["kinds"][mmi]["outline"])
    assert points > 4

    monkeypatch.setattr(module, "MAX_OUTLINE_POINTS", 4)
    capped = circuit_data(circuit_of(_schematic()))

    (box,) = capped["kinds"][mmi]["outline"]
    left, bottom, right, top = capped["kinds"][mmi]["box"]
    assert sorted(map(tuple, box)) == sorted(
        [(left, bottom), (right, bottom), (right, top), (left, top)]
    )


def test_the_data_are_plain_json():
    data = circuit_data(circuit_of(_schematic(Net(p1="a,o2", p2="b,o1", name="n0"))))

    assert json.loads(json.dumps(data)) == data


_RULE = "the router joins optical ports 0.5 um wide on layer 1/0 and no others, and this is "


def test_a_port_says_why_no_net_ends_at_it_by_the_rule_of_the_reader():
    """The page offers no other port for a net drawn by hand (design note 0014, section 3.3):
    not one of another type, and not an optical one of another width or layer. The page was
    sent the type alone, and a net at the wide end of a taper was refused only by the save."""
    schematic = Schematic()
    schematic.add_instance("h", Instance(component="straight_heater_metal"), Placement(x=0, y=0))
    wide = Instance(component="taper", settings={"width2": 3.0})
    schematic.add_instance("t", wide, Placement(x=0, y=200))
    data = circuit_data(circuit_of(schematic))
    why = {
        instance["name"]: {
            port["name"]: port["not_joined"] for port in data["kinds"][instance["kind"]]["ports"]
        }
        for instance in data["instances"]
    }

    assert why["h"]["o1"] is None and why["h"]["o2"] is None
    assert why["h"]["l_e1"] == _RULE + "a port of the type 'electrical'"
    assert sum(said is None for said in why["h"].values()) == 2
    assert why["t"] == {"o1": None, "o2": _RULE + "3 um on layer 1/0"}
    # the words are the reader's: what it says of the nets of a GDS begins the same way
    assert _RULE.startswith(gds_source.what_the_router_joins())


def test_a_kind_says_what_its_component_is_called_also_when_it_was_read_from_a_gds(tmp_path):
    """The page lists the kinds a component can be added of by it and proposes a name from it
    (design note 0014, slice 3). The cell of a component read from a GDS has a name with keys."""
    schematic = _schematic(Net(p1="a,o2", p2="b,o1", name="n0"))
    given = circuit_of(schematic)

    assert sorted(kind["named"] for kind in circuit_data(given)["kinds"].values()) == [
        "mmi2x2",
        "straight",
    ]

    write_circuit(tmp_path / "written.gds", given)
    kinds = circuit_data(read_circuit(str(tmp_path / "written.gds")))["kinds"]
    assert sorted(kind["named"] for kind in kinds.values()) == ["mmi2x2", "straight"]
    assert not {"mmi2x2", "straight"} & set(kinds)

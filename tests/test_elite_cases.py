"""The circuits after ELITE's cases: the vendored files and what `benchmarks/elite.py` builds from them.

Design note 0010, sections 4.1 to 4.3; decision 0016. Nothing is routed
here; the states of the cases are held by `tests/test_plm_yardstick.py`.
"""

from __future__ import annotations

import hashlib
import importlib
from dataclasses import replace
from pathlib import Path

import pytest
from photonic_router.benchmark_extractor import extract_benchmark
from photonic_router.records.layout_from_schematic import layout_from_schematic
from photonic_router.run_arguments import load_benchmark_defaults
from photonic_router.static_obstacle_builder import StaticObstacleMapConfig, resolve_routable_bbox

from benchmarks import elite

ROOT = Path(__file__).resolve().parents[1]
MODULES = sorted(elite.CASES)

#: the reference line of design note 0010, section 4.3, as the note has it: nets, target with
#: sharp corners (um), bends per net, sum sharp (um), sum and spread with arcs of 5 um (um)
REFERENCE_LINE = {
    "OPA4": (4, 360, (4, 4), 1440, 1405.7, 0.0),
    "OPA9": (9, 680, (8, 8), 6120, 5965.5, 0.0),
    "OPA16": (16, 1520, (10, 10), 24320, 23976.6, 0.0),
    "ODL6": (6, 260, (8, 10), 1220, 1095.5, 4.29),
    "BBA8A": (8, 950, (5, 5), 7600, 7514.2, 0.0),
    "BBA8B": (8, 2860, (9, 9), 22880, 22725.5, 0.0),
    "BBA14": (14, 1430, (11, 11), 20020, 19689.5, 0.0),
}


def test_the_seven_cases_are_vendored_with_the_licence_and_the_commit() -> None:
    assert sorted(elite.CASES.values()) == sorted(REFERENCE_LINE)
    for case in elite.CASES.values():
        assert (elite.DATA / case / "path.yml").is_file()
        assert (elite.DATA / case / "final_paths.txt").is_file()
    licence = (elite.DATA / "LICENSE").read_text(encoding="utf-8")
    assert licence.startswith("BSD 3-Clause License")
    assert "Copyright (c) 2024, Xiaofei Yu" in licence
    assert "commit 85183b6cd63c143cd472d7677a5b074938cfab43" in (elite.DATA / "SOURCE").read_text(
        encoding="utf-8"
    )


def test_the_vendored_files_are_the_bytes_of_the_named_commit() -> None:
    """lists the 15 files as they are in ELITE's commit; none is edited here."""
    listed = dict(
        reversed(line.split()) for line in (elite.DATA / "SHA256SUMS").read_text().splitlines()
    )
    present = {
        path.relative_to(elite.DATA).as_posix()
        for path in elite.DATA.rglob("*")
        if path.is_file() and path.name not in {"SOURCE", "SHA256SUMS"}
    }

    assert len(listed) == 15
    assert present == set(listed)
    for name, digest in listed.items():
        assert hashlib.sha256((elite.DATA / name).read_bytes()).hexdigest() == digest, name


@pytest.mark.parametrize("name", MODULES)
def test_a_case_is_a_module_with_its_tables_and_its_flags(name: str) -> None:
    module = importlib.import_module(f"benchmarks.{name}")
    case = module.CASE

    assert case.name == elite.CASES[name]
    assert set(module.NODE_TYPES.values()) == {"input", "output"}
    assert len(module.NODE_TYPES) == 2 * len(case.nets) == len(module.INTERNAL_DELAYS_UM)
    flags = dict(zip(*[iter(load_benchmark_defaults(name)[0])] * 2, strict=True))
    assert flags == {
        "--allow-45-degree-turns": "false",
        "--bend-radius-um": f"{case.bend_radius_um:g}",
        "--path-length-matching": "true",
        "--path-length-match-outputs": "true",
        "--waveguide-clearance-um": f"{elite.CLEARANCE_UM:.1f}",
        "--crossings": "false",
    }


@pytest.mark.parametrize("name", MODULES)
def test_the_pins_are_at_the_grid_points_and_look_the_way_the_wire_leaves(name: str) -> None:
    module = importlib.import_module(f"benchmarks.{name}")
    case = module.CASE
    schematic = module.build_schematic()

    placed = extract_benchmark(
        layout_from_schematic(schematic), layers=(elite.WAVEGUIDE_LAYER,), as_bounding_boxes=True
    )

    ports = {port.name: port for port in placed.ports}
    degrees = {0: 90.0, 1: 0.0, 2: 270.0, 3: 180.0}
    for index, (source, target) in enumerate(case.nets):
        for instance, pin in ((f"src_{index}", source), (f"tgt_{index}", target)):
            port = ports[f"{instance},o1"]
            assert port.position == (pin.point[0] * 10.0, pin.point[1] * 10.0)
            assert port.orientation == degrees[pin.direction]
            assert port.width == case.width_um == 0.5
    assert [(net.p1, net.p2) for net in schematic.nets] == [
        (f"src_{index},o1", f"tgt_{index},o1") for index in range(len(case.nets))
    ]
    # the box of the router is ELITE's bbox grown by half a pitch: the corner markers span it
    xmin, xmax, ymin, ymax = case.bbox
    box = resolve_routable_bbox(
        placed, StaticObstacleMapConfig(obstacle_layers=(elite.WAVEGUIDE_LAYER,))
    )
    assert box == (xmin * 10.0 - 5.0, ymin * 10.0 - 5.0, xmax * 10.0 + 5.0, ymax * 10.0 + 5.0)
    assert box == case.routable_box_um


def test_an_obstacle_is_its_points_grown_so_that_a_line_half_a_pitch_away_is_refused() -> None:
    case = elite.read_case("OPA16")

    boxes = elite.obstacle_boxes_um(case)

    # [61, 63, 48, 48] of the file; 1.75 um = 5 - 3 - 0.25
    assert boxes[0] == (608.25, 478.25, 631.75, 481.75)
    assert len(boxes) == len(case.obstacles) == 16
    # a centre line keeps the clearance and half its width from the rectangle
    assert boxes[0][0] - elite.CLEARANCE_UM - case.width_um / 2 == 610.0 - case.pitch_um / 2


def test_an_obstacle_that_holds_a_pin_begins_at_the_face_of_the_pin() -> None:
    case = elite.read_case("OPA9")
    pin = next(target for _, target in case.nets if target.point == (40, 22))

    assert case.obstacles == ((40, 42, 22, 22),)
    assert pin.direction == 3  # the wire leaves to the west
    assert elite.obstacle_boxes_um(case) == [(400.0, 218.25, 421.75, 221.75)]


def test_an_obstacle_that_holds_a_pin_is_a_shape_of_the_instance_of_that_pin() -> None:
    from photonic_router.gds.instance_shapes import instance_layer_regions

    case = elite.read_case("OPA9")
    schematic = elite.build_schematic_after_elite(case)

    assert elite.pin_of_obstacle(case) == {0: (7, 1)}  # the target of net 7
    assert not [name for name in schematic.netlist.instances if name.startswith("obstacle_")]
    # the body lies where the rectangle of the obstacle lay, now owned by the pin
    regions = instance_layer_regions(layout_from_schematic(schematic), elite.WAVEGUIDE_LAYER)
    box = regions["tgt_7"].merged().bbox()
    dbu = 0.001
    assert (box.left * dbu, box.bottom * dbu, box.right * dbu, box.top * dbu) == pytest.approx(
        (400.0, 218.25, 421.75, 221.75)
    )
    # a pin without an obstacle keeps the cell of the stub alone
    stub = regions["tgt_0"].merged().bbox()
    assert (stub.width() * dbu, stub.height() * dbu) == pytest.approx((elite.PIN_STUB_UM, 0.5))


def test_an_obstacle_that_holds_two_pins_is_refused_by_name() -> None:
    case = elite.read_case("OPA9")
    (x0, x1, y0, y1) = case.obstacles[0]
    second = case.nets[6][1].point
    wide = replace(
        case,
        obstacles=(
            (min(x0, second[0]), max(x1, second[0]), min(y0, second[1]), max(y1, second[1])),
        ),
    )

    with pytest.raises(ValueError, match="obstacle that holds a pin") as refused:
        elite.build_schematic_after_elite(wide)

    message = str(refused.value)
    assert message.startswith("ELITE case OPA9: obstacle 0 holds ")
    assert "tgt_6" in message and "tgt_7" in message


def test_a_pin_in_two_obstacles_is_refused_by_name() -> None:
    case = elite.read_case("OPA9")
    twice = replace(case, obstacles=(case.obstacles[0], case.obstacles[0]))

    with pytest.raises(ValueError) as refused:
        elite.build_schematic_after_elite(twice)

    assert str(refused.value) == (
        "ELITE case OPA9: pin tgt_7 lies in 2 obstacles (0, 1); the cell of a pin holds one body"
    )


def test_the_cell_of_a_pin_on_a_body_is_named_by_its_width_and_its_body() -> None:
    narrow = elite._pin_cell_with_body(0.5, (-0.0, -1.75, 21.75, 1.75))
    wide = elite._pin_cell_with_body(0.8, (0.0, -1.75, 21.75, 1.75))

    assert narrow == "elite_pin_0p5_on_body_0p0_m1p75_21p75_1p75"
    assert wide == "elite_pin_0p8_on_body_0p0_m1p75_21p75_1p75"
    assert elite._pin_cell_with_body(0.5, (0.0, -1.75, 21.75, 1.75)) == narrow


@pytest.mark.parametrize(
    ("orientation", "expected"),
    [
        (0.0, (10.0, -1.0, 30.0, 1.0)),
        (90.0, (-1.0, -30.0, 1.0, -10.0)),
        (180.0, (-30.0, -1.0, -10.0, 1.0)),
        (270.0, (-1.0, 10.0, 1.0, 30.0)),
    ],
)
def test_a_rectangle_of_the_circuit_is_turned_into_the_frame_of_a_pin(
    orientation: float, expected: tuple[float, float, float, float]
) -> None:
    # a rectangle 10 to 30 um east of a pin at (100, 50)
    box = (110.0, 49.0, 130.0, 51.0)

    assert elite._in_the_frame_of_a_pin(box, (100.0, 50.0), orientation) == pytest.approx(expected)


def test_the_delays_of_odl6_are_the_external_lengths_by_the_place_of_the_source() -> None:
    module = importlib.import_module("benchmarks.elite_odl6")
    case = module.CASE

    by_source_y = {
        source.point[1] * 10: module.INTERNAL_DELAYS_UM[f"src_{index}"]
        for index, (source, _) in enumerate(case.nets)
    }

    assert by_source_y == {0: 100.0, 20: 80.0, 40: 80.0, 60: 40.0, 80: 40.0, 100: 0.0}
    assert all(module.INTERNAL_DELAYS_UM[f"tgt_{index}"] == 0.0 for index in range(6))
    # with them every committed path arrives at ELITE's target of 260 um, corners counted sharp
    sharp = elite.reference_lengths_um("ODL6", 0.0)
    assert [length + module.INTERNAL_DELAYS_UM[f"src_{i}"] for i, length in enumerate(sharp)] == [
        260.0
    ] * 6


@pytest.mark.parametrize("case", sorted(REFERENCE_LINE))
def test_the_committed_paths_give_the_reference_line_of_the_note(case: str) -> None:
    nets, target_um, bends, sum_sharp_um, sum_arcs_um, spread_arcs_um = REFERENCE_LINE[case]
    read = elite.read_case(case)
    paths = elite.read_final_paths(case)
    external = [grid * read.pitch_um for grid in read.external_length_grid]

    sharp = elite.reference_lengths_um(case, 0.0)
    arcs = [
        length + delay
        for length, delay in zip(elite.reference_lengths_um(case, 5.0), external, strict=True)
    ]

    assert len(paths) == nets
    assert {length + delay for length, delay in zip(sharp, external, strict=True)} == {target_um}
    counts = [elite.corners(path) for path in paths]
    assert (min(counts), max(counts)) == bends
    assert sum(sharp) == sum_sharp_um
    assert round(sum(arcs) - sum(external), 1) == sum_arcs_um
    assert round(max(arcs) - min(arcs), 2) == spread_arcs_um
    for (source, target), path in zip(read.nets, paths, strict=True):
        assert (path[0], path[-1]) == (source.point, target.point)


def test_a_file_with_a_net_outside_the_matching_group_is_refused(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    text = (elite.DATA / "OPA4" / "path.yml").read_text(encoding="utf-8")
    (tmp_path / "OPA4").mkdir()
    (tmp_path / "OPA4" / "path.yml").write_text(
        text.replace("general_groups: []", "general_groups:\n- name: other\n  endpoints: []"),
        encoding="utf-8",
    )
    monkeypatch.setattr(elite, "DATA", tmp_path)

    with pytest.raises(ValueError, match=r"path\.yml: a case is one matching group .* 1 general"):
        elite.read_case("OPA4")

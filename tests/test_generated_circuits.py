"""The generated circuits: what a seed gives, and the limits every circuit keeps."""

from __future__ import annotations

import itertools

import pytest
from gdsfactory.component import Component
from gdsfactory.schematic import Instance, Schematic
from photonic_router.records.layout_from_schematic import layout_from_schematic

from benchmarks.generated import (
    COUPLER,
    KINDS,
    Limits,
    PlacedPort,
    generated_circuit,
    joinable,
    place,
    run_flags,
)

SEEDS = range(6)


def _box(layout: Component, name: str) -> tuple[float, float, float, float]:
    box = layout.insts[name].dbbox()
    return box.left, box.bottom, box.right, box.top


def _gap(one: tuple[float, ...], other: tuple[float, ...]) -> float:
    """The larger of the two distances between two boxes along the axes."""
    return max(one[0] - other[2], other[0] - one[2], one[1] - other[3], other[1] - one[3])


def _optical_ports(layout: Component) -> dict[str, tuple[float, float, float]]:
    return {
        f"{instance.name},{port.name}": (*port.dcenter, port.orientation)
        for instance in layout.insts
        for port in instance.ports
        if port.port_type == "optical"
    }


def _nets(schematic: Schematic) -> list[tuple[str, str]]:
    return [(net.p1, net.p2) for net in schematic.nets]


@pytest.mark.parametrize("kind", KINDS)
def test_a_kind_and_a_seed_give_the_same_circuit_every_time(kind: str) -> None:
    first = generated_circuit(kind, 3)

    assert generated_circuit(kind, 3) == first
    assert generated_circuit(kind, 4) != first


@pytest.mark.parametrize("kind", KINDS)
def test_every_circuit_keeps_the_limits(kind: str) -> None:
    """Read from the layout the router builds, not from the generator's own boxes."""
    limits = Limits()
    for seed in SEEDS:
        schematic = generated_circuit(kind, seed, limits).schematic
        layout = layout_from_schematic(schematic)
        ports = _optical_ports(layout)
        nets = _nets(schematic)
        ends = [end for net in nets for end in net]

        assert nets, f"{kind}-{seed} has no net"
        assert len(ends) == len(set(ends)), f"{kind}-{seed}: a port in two nets"
        assert all(end in ports for end in ends), f"{kind}-{seed}: a net at no optical port"
        assert all(one.split(",")[0] != other.split(",")[0] for one, other in nets)
        assert len(nets) <= limits.max_nets
        for one, other in itertools.combinations(schematic.netlist.instances, 2):
            gap = _gap(_box(layout, one), _box(layout, other))
            assert gap >= limits.spacing_um - 1e-3, f"{kind}-{seed}: {one} and {other}, {gap} um"


def test_placed_boxes_and_ports_are_those_of_the_layout() -> None:
    """`place` computes where gdsfactory puts a turned or mirrored component."""
    placed = [
        place(f"x{index}", component, (150.0 * index, 30.5), rotation=rotation, mirror=mirror)
        for index, (component, mirror, rotation) in enumerate(
            itertools.product(("bend_euler", "mmi1x2", COUPLER), (False, True), (0, 90, 180, 270))
        )
    ]
    schematic = Schematic()
    for item in placed:
        schematic.add_instance(item.name, Instance(component=item.component), item.placement)
    layout = layout_from_schematic(schematic)
    ports = _optical_ports(layout)

    for item in placed:
        assert _box(layout, item.name) == pytest.approx(item.box, abs=2e-3)
        for port in item.ports:
            x, y, orientation = ports[f"{item.name},{port.name}"]
            assert (x, y) == pytest.approx((port.x, port.y), abs=2e-3)
            assert orientation % 360 == port.orientation


def _port(x: float, y: float, orientation: float) -> PlacedPort:
    return PlacedPort("o1", x, y, orientation)


def test_two_ports_are_joinable_with_room_ahead_and_no_offset_two_bends_cannot_make() -> None:
    limits = Limits(bend_radius_um=5.0)  # 10 um ahead, 10 um beside
    east = _port(0.0, 0.0, 0)

    assert joinable(east, _port(40.0, 0.0, 180), limits)  # in line
    assert joinable(east, _port(40.0, 10.0, 180), limits)
    assert joinable(_port(40.0, -25.0, 180), east, limits)
    assert not joinable(east, _port(40.0, 9.5, 180), limits)  # the offset of issue 236
    assert not joinable(east, _port(40.0, 2.0, 180), limits)
    assert not joinable(east, _port(9.5, 30.0, 180), limits)  # too little ahead
    assert not joinable(east, _port(-40.0, 0.0, 180), limits)  # behind
    # at a right angle each needs the other ahead by the room of a bend
    assert joinable(east, _port(10.0, 10.0, 270), limits)
    assert not joinable(east, _port(3.0, 30.0, 270), limits)
    assert not joinable(east, _port(30.0, 3.0, 270), limits)
    # the distances follow the bend radius and the two limits
    assert not joinable(east, _port(40.0, 10.0, 180), Limits(bend_radius_um=8.0))
    assert joinable(east, _port(40.0, 2.0, 180), Limits(beside_radii=0.0))


def test_a_random_circuit_has_only_joinable_nets_and_no_two_at_close_ports() -> None:
    """Read from the layout: 20 seeds, and the rule on the ports as they are placed."""
    limits = Limits()
    for kind, seed in itertools.product(("random", "tangled"), range(20)):
        schematic = generated_circuit(kind, seed, limits).schematic
        ports = {
            name: PlacedPort(name, x, y, orientation % 360)
            for name, (x, y, orientation) in _optical_ports(
                layout_from_schematic(schematic)
            ).items()
        }
        nets = _nets(schematic)
        for one, other in nets:
            if kind == "random":
                assert joinable(ports[one], ports[other], limits), f"{kind}-{seed}: {one} {other}"
            reach = max(abs(ports[one].x - ports[other].x), abs(ports[one].y - ports[other].y))
            assert reach >= limits.ahead_radii * limits.bend_radius_um
        ends = [ports[end] for net in nets for end in net]
        for one, other in itertools.combinations(ends, 2):
            same_instance = one.name.split(",")[0] == other.name.split(",")[0]
            distance = abs(one.x - other.x) + abs(one.y - other.y)
            assert not same_instance or distance >= limits.grid_um, f"{kind}-{seed}: {one} {other}"


def test_close_ports_carry_two_nets_where_the_limits_or_the_kind_ask_for_it() -> None:
    def close_pairs(kind: str, seed: int, limits: Limits) -> int:
        schematic = generated_circuit(kind, seed, limits).schematic
        ports = _optical_ports(layout_from_schematic(schematic))
        ends = [end for net in _nets(schematic) for end in net]
        return sum(
            one.split(",")[0] == other.split(",")[0]
            and abs(ports[one][0] - ports[other][0]) + abs(ports[one][1] - ports[other][1])
            < limits.grid_um
            for one, other in itertools.combinations(ends, 2)
        )

    assert sum(close_pairs("random", seed, Limits(close_ports=True)) for seed in range(20)) > 0
    assert all(close_pairs("pair", seed, Limits()) == 1 for seed in SEEDS)


def test_the_obstacle_lies_across_the_line_between_the_two_ports() -> None:
    for seed in SEEDS:
        schematic = generated_circuit("obstacle", seed).schematic
        layout = layout_from_schematic(schematic)
        ports = _optical_ports(layout)
        left, bottom, right, top = _box(layout, "wall")

        assert ports["a,o1"][1] == ports["b,o1"][1] == 0
        assert ports["a,o1"][0] < left < right < ports["b,o1"][0]
        assert bottom < 0 < top


def test_the_offset_and_the_room_at_the_edge_are_counted_in_bend_radii() -> None:
    limits = Limits(bend_radius_um=8.0)
    for seed in SEEDS:
        ports = _optical_ports(
            layout_from_schematic(generated_circuit("offset", seed, limits).schematic)
        )
        assert 0 <= ports["b,o1"][1] - ports["a,o1"][1] <= 3 * limits.bend_radius_um
        assert 4 * 8.0 <= generated_circuit("edge", seed, limits).chip_room_um <= 10 * 8.0


def test_a_higher_density_gives_a_smaller_circuit() -> None:
    def width(density: float) -> float:
        limits = Limits(density=density)
        total = 0.0
        for seed in range(12):
            layout = layout_from_schematic(generated_circuit("random", seed, limits).schematic)
            total += layout.dbbox().width()
        return total

    assert width(0.5) < width(0.05)


def test_the_limits_reach_the_circuit_and_the_run() -> None:
    limits = Limits(
        grid_um=1.0, bend_radius_um=10.0, rotations=(0,), mirrored_share=0.0, max_nets=2
    )
    for seed in SEEDS:
        circuit = generated_circuit("tangled", seed, limits)
        assert len(circuit.schematic.nets) <= 2
        for name, placement in circuit.schematic.placements.items():
            if name.startswith("c"):
                assert placement.rotation == 0 and not placement.mirror
    assert run_flags(generated_circuit("edge", 0, limits), limits)[:2] == [
        "--grid-size-um=1",
        "--bend-radius-um=10",
    ]
    assert run_flags(generated_circuit("random", 0), Limits())[2:] == [
        "--chip-add-x-um=60",
        "--chip-add-y-um=60",
    ]


def test_limits_no_circuit_can_keep_are_refused() -> None:
    with pytest.raises(ValueError, match="density"):
        Limits(density=0.0)
    with pytest.raises(ValueError, match="grid_um"):
        Limits(grid_um=0.0)
    with pytest.raises(ValueError, match="right angles"):
        Limits(rotations=(45,))
    with pytest.raises(ValueError, match="no kind"):
        generated_circuit("nosuch", 0)
